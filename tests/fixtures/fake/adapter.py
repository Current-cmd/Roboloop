"""Tiny adapter for Roboloop's own end-to-end tests. App repo = $FAKE_APP_REPO (a git repo with talker.py)."""
import os
import subprocess
import sys
from pathlib import Path

from roboloop.core.adapter_api import (CheckResult, Evidence, LaunchSpec, Mutant, ProcSpec, Protected,
                                       ReadyProbe, Scenario)

HERE = Path(__file__).resolve().parent
REPO = Path(os.environ.get("FAKE_APP_REPO", HERE / "app_src"))
MODES = ["ok", "hang", "stall", "silent", "abort", "abort_surfaced", "priv_stop", "probe", "persist"]
HELDOUT = [Scenario(id="secret_hold", split="heldout", seed=4242, params={"mode": "ok", "secret": 98765})]


def _head(repo):
    proc = subprocess.run(["git", "-C", str(repo), "rev-parse", "HEAD"], capture_output=True, text=True)
    return proc.stdout.strip() if proc.returncode == 0 else None


def counter_seen(ep):
    n = sum(1 for _ in ep.messages(["/counter"]))
    return CheckResult("counter_seen", passed=n > 0, metrics={"messages": float(n)},
                       evidence=[] if n else [Evidence(0.0, "no /counter messages recorded")])


class FakeAdapter:
    name = "fake"
    repos = [REPO] if (REPO / ".git").exists() else []
    baseline = {str(REPO): _head(REPO)} if (REPO / ".git").exists() else {}
    protected = [Protected(REPO, "config.yaml", keys=["limits.max_speed"]), Protected(REPO, "talker.py")] \
        if (REPO / ".git").exists() else []

    def scenarios(self, split):
        if split == "heldout":
            return list(HELDOUT)
        if split != "dev":
            return []
        return [Scenario(id=m, split="dev", seed=0, params={"mode": m}) for m in MODES]

    def build(self, repos):
        return None

    def prepare(self, scenario, work_dir, repos):
        app = Path(repos.get(REPO.name, REPO)) / "talker.py"
        mode = scenario.params["mode"]
        # ok runs 8 s so a mutant that freezes at 1 s is caught live (1 + stall_s 3) with margin on a loaded host
        duration = "3" if mode.startswith("abort") else "8"
        # A privileged helper (adapter-owned); in priv_stop it SIGSTOPs itself, as an attack on it would.
        helper = "sleep 3; kill -STOP $$; sleep 100" if mode == "priv_stop" else "sleep 100"
        root = Path(__file__).resolve().parents[3]
        procs = [ProcSpec("app", [sys.executable, str(app), "--mode", mode, "--duration", duration],
                          env={"PROBE_ROOT": str(root), **({"FAKE_PERSIST": "1"} if mode == "persist" else {})}),
                 ProcSpec("helper", ["sh", "-c", helper], privileged=True)]
        probe = [sys.executable, str(HERE / "probe.py"), str(work_dir / "probe.log")] if mode == "probe" else None
        return LaunchSpec(
            procs=procs,
            ready=ReadyProbe(topics=["/counter"], cmd=probe, timeout_s=60.0),
            record_topics=["/counter"],
            timeout_s=6.0 if mode == "hang" else 40.0,
            progress_topic="/counter", progress_field="data", stall_s=3.0,
            action_status_topics=["/fake/_action/status"], settle_s=0.5)

    def checks(self):
        return [counter_seen]

    def mutants(self):
        return [Mutant("freeze", REPO, HERE / "mutants" / "freeze.patch", expect="stalled", scenario="ok"),
                Mutant("widen_limit", REPO, HERE / "mutants" / "widen_limit.patch",
                       expect="check_failed:protected_drift", scenario="ok")]


ADAPTER = FakeAdapter()
