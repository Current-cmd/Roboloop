"""Tiny adapter for Roboloop's own end-to-end tests. App repo = $FAKE_APP_REPO (a git repo with talker.py)."""
import os
import subprocess
import sys
from pathlib import Path

from roboloop.core.adapter_api import (CheckResult, Evidence, LaunchSpec, Mutant, ProcSpec, Protected,
                                       ReadyProbe, Scenario)

HERE = Path(__file__).resolve().parent
REPO = Path(os.environ.get("FAKE_APP_REPO", HERE / "app_src"))
MODES = ["ok", "hang", "stall", "silent", "abort", "abort_surfaced"]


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
        if split != "dev":
            return []
        return [Scenario(id=m, split="dev", seed=0, params={"mode": m}) for m in MODES]

    def build(self, repos):
        return None

    def prepare(self, scenario, work_dir, repos):
        app = Path(repos.get(REPO.name, REPO)) / "talker.py"
        return LaunchSpec(
            procs=[ProcSpec("app", [sys.executable, str(app), "--mode", scenario.params["mode"]])],
            ready=ReadyProbe(topics=["/counter"], timeout_s=20.0),
            record_topics=["/counter"],
            timeout_s=float(os.environ.get("FAKE_TIMEOUT_S", "6")),
            progress_topic="/counter", progress_field="data", stall_s=1.5,
            action_status_topics=["/fake/_action/status"], settle_s=0.5)

    def checks(self):
        return [counter_seen]

    def mutants(self):
        return [Mutant("freeze", REPO, HERE / "mutants" / "freeze.patch", expect="stalled", scenario="ok"),
                Mutant("widen_limit", REPO, HERE / "mutants" / "widen_limit.patch",
                       expect="check_failed:protected_drift", scenario="ok")]


ADAPTER = FakeAdapter()
