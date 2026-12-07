"""The contract between the generic Roboloop core and per-project adapters.

Every builder works against this file. Changing it needs the orchestrator's approval
(note the change in docs/CONTRACT.md). No domain words in this package (see tests/test_core_vocab.py).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Iterator, Literal, Protocol

Split = Literal["dev", "heldout"]

# Outcome labels, shared by every project. A run's outcome is the first that applies.
OUTCOMES = (
    "pass",
    "infra_error",       # Roboloop or the host failed (exit code 2); never a robot verdict
    "not_ready",         # readiness probe never succeeded
    "timeout",           # hard episode timeout hit
    "stalled",           # progress signal stopped while the graph was alive
    # "check_failed:<check name>"  (first failing gating check)
)


@dataclass
class Scenario:
    id: str                      # e.g. "cliff-s1"
    split: Split
    seed: int
    params: dict[str, Any] = field(default_factory=dict)
    data_dir: Path | None = None  # scenario files (held-out ones live under sealed/, outside worktrees)


@dataclass
class ProcSpec:
    """A process the runner starts in the episode's process group."""
    name: str
    cmd: list[str]
    cwd: Path | None = None
    env: dict[str, str] = field(default_factory=dict)
    privileged: bool = False      # True for adapter-owned truth publishers; the app must not start these


@dataclass
class ReadyProbe:
    """Ready when every topic has published at least once (and, if given, cmd exits 0)."""
    topics: list[str] = field(default_factory=list)
    cmd: list[str] | None = None
    timeout_s: float = 120.0


@dataclass
class LaunchSpec:
    procs: list[ProcSpec]                 # app under test + adapter truth nodes
    ready: ReadyProbe
    record_topics: list[str]
    timeout_s: float                      # hard episode limit after ready
    done_when: Literal["app_exit", "timeout"] = "app_exit"   # app_exit: episode ends when procs[0] exits
    progress_topic: str | None = None     # liveness watchdog signal
    progress_field: str | None = None     # optional: message field that must CHANGE (e.g. "position"); None = any message
    stall_s: float = 30.0
    action_status_topics: list[str] = field(default_factory=list)  # .../_action/status topics to audit
    settle_s: float = 2.0                 # keep recording after app exit


@dataclass
class Evidence:
    t: float      # seconds since episode start (sim time if available)
    msg: str


@dataclass
class CheckResult:
    name: str
    passed: bool
    trusted: bool = True                  # False = based on what the app says about itself; can't gate
    gating: bool = True
    evidence: list[Evidence] = field(default_factory=list)
    metrics: dict[str, float] = field(default_factory=dict)
    status: Literal["observed", "unverified"] = "observed"


class Episode(Protocol):
    run_dir: Path
    bag_path: Path
    scenario: Scenario
    meta: dict[str, Any]                  # contents of episode.json

    def messages(self, topics: list[str] | None = None) -> Iterator[tuple[str, float, Any]]:
        """Yield (topic, t_seconds_since_start, decoded ROS message) in time order."""


Check = Callable[[Episode], CheckResult]


@dataclass
class Protected:
    """A file (optionally specific YAML/JSON keys, dotted paths) the app must not change vs baseline."""
    repo: Path
    path: str
    keys: list[str] | None = None


@dataclass
class Mutant:
    name: str
    repo: Path
    patch: Path                           # applied in a scratch git worktree only
    expect: str                           # expected outcome label, e.g. "check_failed:action_results" or "stalled"
    scenario: str | None = None           # dev scenario id to run it on (None = first dev scenario)  [v1.1]


class Adapter(Protocol):
    name: str
    repos: list[Path]                     # repos whose whole tree goes into the workspace digest
    baseline: dict[str, str]              # repo path -> baseline commit for drift checks
    protected: list[Protected]

    def scenarios(self, split: Split) -> list[Scenario]: ...
    def build(self, repos: dict[str, Path]) -> list[str] | None:
        """Shell command to build the given repo checkouts (None = nothing to build)."""
    def prepare(self, scenario: Scenario, work_dir: Path, repos: dict[str, Path]) -> LaunchSpec: ...
    def checks(self) -> list[Check]: ...
    def mutants(self) -> list[Mutant]: ...


# Adapters live in Roboloop/adapters/<name>/adapter.py and expose a module-level ADAPTER object.
