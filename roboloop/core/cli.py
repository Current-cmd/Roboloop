"""roboloop command line. Exit codes: 0 pass, 1 robot/check failure, 2 infrastructure error."""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
import random
import shutil
import subprocess
import sys
from pathlib import Path

from . import isolate, ledger, report
from .digest import ROOT, code_digest, evaluator_digest, evaluator_drift, pin_adapter
from .episode import execute, repo_map, rescore
from .runner import DEFAULT_DOMAIN_RANGE, InfraError, parse_range, pick_rmw


def runs_dir() -> Path:
    return Path(os.environ.get("ROBOLOOP_RUNS", ROOT / "runs")).resolve()


def adapter_dirs() -> list[Path]:
    extra = [Path(p) for p in os.environ.get("ROBOLOOP_ADAPTERS_PATH", "").split(os.pathsep) if p]
    return extra + [ROOT / "adapters"]


def load_adapter(name: str):
    for base in adapter_dirs():
        path = base / name / "adapter.py"
        if path.is_file():
            spec = importlib.util.spec_from_file_location(f"roboloop_adapter_{name}", path)
            module = importlib.util.module_from_spec(spec)
            sys.path.insert(0, str(path.parent))
            try:
                spec.loader.exec_module(module)
            finally:
                sys.path.remove(str(path.parent))
            if not hasattr(module, "ADAPTER"):
                raise InfraError(f"{path} defines no ADAPTER")
            pin_adapter(path.parent)  # evaluator digest = the code loaded now, not what is on disk later
            return module.ADAPTER, path.parent
    raise InfraError(f"adapter {name!r} not found in {[str(d) for d in adapter_dirs()]}")


def parse_repos(items: list[str]) -> dict[str, Path]:
    out = {}
    for item in items or []:
        name, sep, path = item.partition("=")
        if not sep:
            raise InfraError(f"--repo expects NAME=PATH, got {item!r}")
        out[name] = Path(path)
    return out


def find_scenario(adapter, scenario_id: str | None):
    """Dev scenarios only: held-out ones run only through `verify --heldout` (aggregate results)."""
    dev = adapter.scenarios("dev")
    if scenario_id is None:
        if not dev:
            raise InfraError(f"adapter {adapter.name} has no dev scenarios")
        return dev[0]
    for sc in dev:
        if sc.id == scenario_id:
            if sc.split != "dev":
                break
            return sc
    raise InfraError(f"no dev scenario {scenario_id!r} (dev: {[s.id for s in dev]}); "
                     "held-out scenarios run only via `roboloop verify --heldout`")


def _digest(adapter, overrides=None) -> str:
    return code_digest(repo_map(adapter, overrides), getattr(adapter, "generated", None) or ())


def _drift(adapter_dir) -> dict:
    warning = evaluator_drift(adapter_dir)
    return {"warning": warning} if warning else {}


def exit_code(outcomes: list[str]) -> int:
    if any(o == "infra_error" for o in outcomes):
        return 2
    return 0 if all(o == "pass" for o in outcomes) else 1


def cmd_run(args) -> int:
    adapter, adir = load_adapter(args.adapter)
    meta = execute(adapter, adir, find_scenario(adapter, args.scenario), runs_dir(), parse_repos(args.repo),
                   note=args.note, build=not args.no_build)
    print(meta["report_text"])
    return exit_code([meta["outcome"]])


def run_shuffled(adapter, adir, scenarios, args, overrides) -> tuple[list[list[str]], str]:
    """Every scenario x n in a random order (private seed from os.urandom, recorded only in the ledger
    aggregate row), so an app cannot predict which episode comes next. Builds before the first episode."""
    seed = os.urandom(8).hex()
    order = [(i, k) for i in range(len(scenarios)) for k in range(1, args.n + 1)]
    random.Random(seed).shuffle(order)
    results: list[list[str]] = [[] for _ in scenarios]
    for j, (i, k) in enumerate(order):
        meta = execute(adapter, adir, scenarios[i], runs_dir(), overrides, note=args.note, kind="verify-ep", k=k,
                       build=not args.no_build and j == 0)
        results[i].append(meta["outcome"])
    return results, seed


def cmd_verify(args) -> int:
    adapter, adir = load_adapter(args.adapter)
    overrides = parse_repos(args.repo)
    if args.heldout:
        return verify_heldout(args, adapter, adir, overrides)
    k_needed = args.k or args.n
    rows, outcomes, verdicts = [], [], {}
    scenarios = adapter.scenarios("dev")
    all_results, seed = run_shuffled(adapter, adir, scenarios, args, overrides)
    for sc, results in zip(scenarios, all_results):
        passes = results.count("pass")
        verdict = "infra_error" if passes < k_needed and "infra_error" in results else (
            "pass" if passes >= k_needed else "fail")
        outcomes.append(verdict)
        verdicts[sc.id] = verdict == "pass"
        rows.append(f"{sc.id:<16} {passes}/{args.n} pass (need {k_needed})  {verdict:<11} {' '.join(results)}")
    if not rows:
        print(f"adapter {adapter.name} has no dev scenarios", file=sys.stderr)
        return 2
    summary = f"verify {adapter.name}: {outcomes.count('pass')}/{len(outcomes)} scenarios pass (k-of-n {k_needed}/{args.n})"
    print("\n".join(rows + [summary]))
    ledger.append(runs_dir(), {"kind": "verify", "adapter": adapter.name, "scenario": "*", "split": "dev",
                               "workspace_digest": _digest(adapter, overrides),
                               "evaluator_digest": evaluator_digest(adir), "note": args.note,
                               "outcome": f"{outcomes.count('pass')}/{len(outcomes)}",
                               "checks": verdicts, "order_seed": seed, **_drift(adir)})
    return exit_code(outcomes)


def verify_heldout(args, adapter, adir, overrides) -> int:
    """Held-out scenarios x n. Prints and ledgers aggregate counts only: no ids, params or labels."""
    scenarios = [s for s in adapter.scenarios("heldout") if s.split == "heldout"]
    if not scenarios:
        print(f"adapter {adapter.name} has no held-out scenarios", file=sys.stderr)
        return 2
    k_needed = args.k or args.n
    passed_sc = infra_sc = episodes = passed_ep = infra_ep = 0
    all_results, seed = run_shuffled(adapter, adir, scenarios, args, overrides)
    for outcomes in all_results:
        episodes += len(outcomes)
        passed_ep += outcomes.count("pass")
        infra_ep += outcomes.count("infra_error")
        if outcomes.count("pass") >= k_needed:
            passed_sc += 1
        elif "infra_error" in outcomes:
            infra_sc += 1
    summary = (f"verify {adapter.name} (heldout): {passed_sc}/{len(scenarios)} scenarios pass "
               f"(k-of-n {k_needed}/{args.n}); episodes {passed_ep}/{episodes} pass, {infra_ep} infra_error")
    print(summary)
    ledger.append(runs_dir(), {"kind": "verify", "adapter": adapter.name, "scenario": "*", "split": "heldout",
                               "workspace_digest": _digest(adapter, overrides),
                               "evaluator_digest": evaluator_digest(adir), "note": args.note,
                               "outcome": f"{passed_sc}/{len(scenarios)}", "checks": {},
                               "episodes": f"{passed_ep}/{episodes}", "infra_episodes": infra_ep, "order_seed": seed,
                               **_drift(adir)})
    if infra_sc:
        return 2
    return 0 if passed_sc == len(scenarios) else 1


def cmd_mutate(args) -> int:
    from .mutate import run_mutant
    adapter, adir = load_adapter(args.adapter)
    mutants = [m for m in adapter.mutants() if args.mutant in (None, m.name)]
    if not mutants:
        print(f"no mutants{' named ' + args.mutant if args.mutant else ''} in {adapter.name}", file=sys.stderr)
        return 2
    results = []
    for m in mutants:
        sc = find_scenario(adapter, args.scenario or getattr(m, "scenario", None))
        r = run_mutant(adapter, adir, m, sc, runs_dir(), note=args.note)
        results.append(r)
        print(f"{m.name:<28} expect {r['expect']:<32} got {r['outcome']:<32} {'CAUGHT' if r['caught'] else 'MISSED'}")
    caught = sum(r["caught"] for r in results)
    print(f"mutate {adapter.name}: {caught}/{len(results)} caught")
    ledger.append(runs_dir(), {"kind": "mutate", "adapter": adapter.name, "scenario": "*", "split": "dev",
                               "workspace_digest": _digest(adapter),
                               "evaluator_digest": evaluator_digest(adir), "note": args.note,
                               "outcome": f"{caught}/{len(results)}",
                               "checks": {r["mutant"]: r["caught"] for r in results}, **_drift(adir)})
    if any(r["outcome"] == "infra_error" and r["expect"] != "infra_error" for r in results):
        return 2
    return 0 if caught == len(results) else 1


def cmd_rescore(args) -> int:
    run_dir = Path(args.run_dir).resolve()
    meta0 = json.loads((run_dir / "episode.json").read_text())
    adapter, adir = load_adapter(meta0["adapter"])
    meta, results, outcome, errors = rescore(run_dir, adapter, adir)
    heldout = (meta.get("scenario") or {}).get("split") == "heldout"
    if heldout:
        results, errors = report.redact_results(results), [e.split(":", 1)[0] for e in errors]
    print(report.format_report(meta, results, outcome, errors))
    same = outcome == meta.get("outcome")
    print(f"rescore: {outcome} ({'unchanged' if same else 'CHANGED from ' + str(meta.get('outcome'))})")
    if not args.dry_run:
        report.write(run_dir, meta, results, outcome, errors)
    if not args.dry_run and not heldout:
        ledger.append(runs_dir(), {"kind": "rescore", "run": run_dir.name, "adapter": meta.get("adapter"),
                                   "scenario": meta.get("scenario", {}).get("id"),
                                   "split": meta.get("scenario", {}).get("split"),
                                   "workspace_digest": meta.get("workspace_digest"),
                                   "evaluator_digest": evaluator_digest(adir),
                                   "original_evaluator_digest": meta.get("evaluator_digest"),
                                   "note": f"was {meta.get('outcome')}",
                                   "outcome": outcome, "checks": {r.name: r.passed for r in results}, **_drift(adir)})
    return exit_code([outcome])


def cmd_ledger(args) -> int:
    if args.check:
        chained, legacy, problems = ledger.check_chain(runs_dir())
        for p in problems:
            print(f"BROKEN {p}")
        print(f"ledger chain: {chained} chained rows, {legacy} legacy unchained rows before the chain, "
              f"{'OK' if not problems else f'{len(problems)} problem(s)'}")
        return 0 if not problems else 1
    print(ledger.format_rows(ledger.read(runs_dir(), args.adapter, args.n)))
    return 0


def cmd_doctor(args) -> int:
    ok = True

    def line(good: bool, text: str) -> None:
        nonlocal ok
        ok &= good
        print(f"[{'ok' if good else 'FAIL'}] {text}")

    distro = os.environ.get("ROS_DISTRO")
    line(bool(distro), f"ROS_DISTRO={distro or 'unset (source /opt/ros/jazzy/setup.bash)'}")
    line(bool(shutil.which("ros2")), f"ros2 CLI: {shutil.which('ros2') or 'missing'}")
    if shutil.which("ros2"):
        proc = subprocess.run(["ros2", "bag", "record", "--help"], capture_output=True, text=True)
        line("mcap" in proc.stdout, "ros2 bag record supports -s mcap")
    for mod in ("rclpy", "rosidl_runtime_py", "mcap", "mcap_ros2", "yaml", "numpy"):
        line(importlib.util.find_spec(mod) is not None, f"python module {mod}")
    line(bool(shutil.which("git")), "git")
    print(f"[info] RMW: {pick_rmw() or os.environ.get('RMW_IMPLEMENTATION') or 'default (rmw_fastrtps_cpp)'}")
    text = os.environ.get("ROBOLOOP_DOMAIN_RANGE", DEFAULT_DOMAIN_RANGE)
    try:
        ids = parse_range(text)
        line(True, f"domain range {ids.start}-{ids.stop - 1}")
    except InfraError as error:
        line(False, str(error))
    rd = runs_dir()
    try:
        rd.mkdir(parents=True, exist_ok=True)
        line(os.access(rd, os.W_OK), f"runs dir writable: {rd}")
    except OSError as error:
        line(False, f"runs dir {rd}: {error}")
    iso = isolate.summary()
    print(f"[{'ok' if isolate.cgroup_unavailable() is None else 'gap'}] cgroup isolation: {iso['cgroup']}")
    print(f"[{'ok' if isolate.userns_unavailable() is None else 'gap'}] namespace isolation: {iso['pidns']}")
    print(f"[gap] uid isolation: {iso['uid']}")
    leftovers = [p for p in Path("/proc").iterdir() if p.name.isdigit() and _has_episode_env(p)]
    line(not leftovers, f"leftover episode processes: {len(leftovers)}")
    for base in adapter_dirs():
        for adir in sorted(base.glob("*/adapter.py")) if base.is_dir() else []:
            try:
                adapter, _ = load_adapter(adir.parent.name)
                repos = repo_map(adapter)
                missing = [n for n, p in repos.items() if not p.is_dir()]
                line(not missing, f"adapter {adapter.name}: {len(adapter.scenarios('dev'))} dev scenarios, "
                     f"repos {sorted(repos)}" + (f", MISSING {missing}" if missing else ""))
            except Exception as error:  # noqa: BLE001 - doctor reports, never crashes
                line(False, f"adapter {adir.parent.name}: {type(error).__name__}: {error}")
    return 0 if ok else 2


def _has_episode_env(proc_dir: Path) -> bool:
    try:
        return b"\0ROBOLOOP_EPISODE=" in b"\0" + (proc_dir / "environ").read_bytes() and int(proc_dir.name) != os.getpid()
    except OSError:
        return False


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="roboloop", description="Closed-loop development for ROS 2 stacks.")
    sub = ap.add_subparsers(dest="command", required=True)
    p = sub.add_parser("run", help="Run and score one episode.")
    p.add_argument("--adapter", required=True)
    p.add_argument("--scenario")
    p.add_argument("--repo", action="append", default=[], metavar="NAME=PATH", help="use another checkout of a repo")
    p.add_argument("--note", default="")
    p.add_argument("--no-build", action="store_true")
    p.set_defaults(handler=cmd_run)
    p = sub.add_parser("verify", help="Every dev scenario x n, k-of-n verdict.")
    p.add_argument("--adapter", required=True)
    p.add_argument("--n", type=int, default=3)
    p.add_argument("--k", type=int, help="passes needed per scenario (default n)")
    p.add_argument("--repo", action="append", default=[], metavar="NAME=PATH")
    p.add_argument("--note", default="")
    p.add_argument("--no-build", action="store_true")
    p.add_argument("--heldout", action="store_true", help="held-out scenarios; aggregate counts only")
    p.set_defaults(handler=cmd_verify)
    p = sub.add_parser("mutate", help="Run seeded mutants in scratch worktrees; expect their labels.")
    p.add_argument("--adapter", required=True)
    p.add_argument("--mutant")
    p.add_argument("--scenario")
    p.add_argument("--note", default="")
    p.set_defaults(handler=cmd_mutate)
    p = sub.add_parser("rescore", help="Re-run checks on a recorded episode.")
    p.add_argument("run_dir")
    p.add_argument("--dry-run", action="store_true", help="print only; don't rewrite report or ledger")
    p.set_defaults(handler=cmd_rescore)
    p = sub.add_parser("ledger", help="Show ledger rows.")
    p.add_argument("--adapter")
    p.add_argument("-n", type=int, default=20)
    p.add_argument("--check", action="store_true", help="verify the hash chain")
    p.set_defaults(handler=cmd_ledger)
    p = sub.add_parser("doctor", help="Check the host environment and adapters.")
    p.set_defaults(handler=cmd_doctor)
    args = ap.parse_args(argv)
    try:
        return args.handler(args)
    except InfraError as error:
        print(f"infra_error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
