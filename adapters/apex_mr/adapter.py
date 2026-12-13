"""Roboloop adapter for APEX-MR (dual-arm LEGO assembly, ROS 2 Jazzy, MoveIt 2), tier T1.

T1 = mock ros2_control (mock_components/GenericSystem) + replay of a frozen ADG (fixtures/). Ground
truth is a kinematic shadow world computed by the evaluator from the recorded /joint_states (published
by the robot stack's joint_state_broadcaster, not by lego_node) with a pure-Python FK of a pinned URDF.
What lego_node says (planning-scene attach/detach on /monitored_planning_scene, brick teleports through
the adapter's SetEntityPose proxy, its exit code) are CLAIMS scored against that shadow world. See
README.md for the check list and what is trusted.
"""
from __future__ import annotations

import hashlib
import json
import os
import shlex
import shutil
import sys
from pathlib import Path

from roboloop.core.adapter_api import LaunchSpec, Mutant, ProcSpec, Protected, ReadyProbe, Scenario

import apex_checks

HERE = Path(__file__).resolve().parent
FIXTURES = HERE / "fixtures"
SCRIPTS = HERE / "scripts"
APEX = Path(os.environ.get("ROBOLOOP_APEX_MR", "/home/anoushk/Developer/APEX-MR"))
BASELINE = "c517953d580170e9683d5fb55f73719ed225736d"
RDT_BASELINE = "adf07c7576fdc5cd62139845807bb2c4371c0ad4"
ROS_SETUP = "/opt/ros/jazzy/setup.bash"
MAIN_WS = Path.home() / "ros2_ws"
RDT = MAIN_WS / "src" / "Robot_Digital_Twin"          # robot stack repo (not in repos, protected by path)
BUILD_ROOT = Path.home() / ".cache" / "roboloop" / "apex_mr_ws"

# Topics. Action status topics are audited by core action_results.
ACTION_STATUS = [
    "/execute_trajectory/_action/status",
    "/left_arm_controller/follow_joint_trajectory/_action/status",
    "/right_arm_controller/follow_joint_trajectory/_action/status",
]
RECORD = [
    "/joint_states",                                   # truth (mock hardware via joint_state_broadcaster)
    "/robot_description",                              # the URDF the robot stack runs, checked against the pin
    "/monitored_planning_scene",                       # claims: attach/detach as applied by move_group
    "/roboloop/claims/entity_pose",                    # claims: lego_node's brick teleports (proxy)
    "/left_arm_controller/controller_state",           # commanded reference for tracking error
    "/right_arm_controller/controller_state",
]


# Topics whose publishers the privileged stack monitor watches (expected publisher sets: apex_checks.EXPECTED_PUBS)
# and controller_manager services that must have exactly one server.
MONITOR_TOPICS = ["/joint_states", "/left_arm_controller/controller_state", "/right_arm_controller/controller_state",
                  *ACTION_STATUS, "/monitored_planning_scene", "/robot_description"]
MONITOR_SERVICES = ["/controller_manager/list_controllers", "/controller_manager/switch_controller"]


def _sh(*parts: str) -> str:
    return " ".join(shlex.quote(p) for p in parts)


def _install_for(repo: Path) -> Path:
    """Install base for a checkout: the main workspace for the real checkout, else a per-path one."""
    repo = Path(repo).resolve()
    if repo == APEX.resolve():
        return MAIN_WS / "install"
    return BUILD_ROOT / hashlib.sha1(str(repo).encode()).hexdigest()[:12] / "install"


def _sourced(install: Path, argv: list[str]) -> list[str]:
    chain = [f"source {shlex.quote(ROS_SETUP)}", f"source {shlex.quote(str(MAIN_WS / 'install' / 'setup.bash'))}"]
    if install != MAIN_WS / "install":
        chain.append(f"source {shlex.quote(str(install / 'setup.bash'))}")
    # never fall back silently to another apex_mr install (e.g. an overlay the sandbox could not read):
    # the checkout's own apex_mr must be the first apex_mr on AMENT_PREFIX_PATH (setup scripts skip what
    # they cannot read)
    pkg = shlex.quote(str(install / "apex_mr"))
    chain.append(f'[ "$(echo "$AMENT_PREFIX_PATH" | tr : "\\n" | grep -m1 "/apex_mr$")" = {pkg} ] || '
                 f'{{ echo "roboloop: apex_mr install {pkg} is not the one in use" >&2; exit 5; }}')
    return ["bash", "-c", " && ".join(chain) + " && exec " + _sh(*argv)]


def load_scenarios() -> list[dict]:
    return json.loads((HERE / "scenarios" / "dev.json").read_text())["scenarios"]


class ApexMrAdapter:
    name = "apex_mr"
    repos = [APEX]
    # RDT is not in repos (not part of the app's digest) but its MoveIt/controller config is protected
    # by path; a baseline commit is needed for that (core skips protected files without one).
    baseline = {str(APEX): BASELINE, str(RDT): RDT_BASELINE}
    protected = [
        Protected(RDT, "moveit_config/config/joint_limits.yaml"),
        Protected(RDT, "moveit_config/config/dual_gp4.srdf"),
        Protected(RDT, "moveit_config/config/ompl_planning.yaml"),
        Protected(RDT, "moveit_config/config/ros2_controllers.yaml"),
        Protected(RDT, "moveit_config/config/moveit_controllers.yaml"),
        Protected(APEX, "config/lego_tasks/user_config.json"),
        Protected(APEX, "launch/lego.launch.py"),
    ]

    def scenarios(self, split):
        if split != "dev":
            return []  # MVP: no held-out pool
        return [Scenario(id=s["id"], split="dev", seed=int(s["seed"]), params=dict(s.get("params", {})),
                         data_dir=FIXTURES) for s in load_scenarios()]

    def build(self, repos):
        repo = Path(repos.get(APEX.name, APEX)).resolve()
        install = _install_for(repo)
        if install == MAIN_WS / "install":
            # The real checkout runs from ~/ros2_ws/install (symlink-install); just check it is there.
            return ["test", "-x", str(install / "apex_mr" / "lib" / "apex_mr" / "lego_node")]
        ws = install.parent
        script = (f"mkdir -p {shlex.quote(str(ws))} && cd {shlex.quote(str(ws))} && "
                  f"source {ROS_SETUP} && source {shlex.quote(str(MAIN_WS / 'install' / 'setup.bash'))} && "
                  f"colcon --log-base {shlex.quote(str(ws / 'log'))} build --base-paths {shlex.quote(str(repo))} "
                  f"--build-base {shlex.quote(str(ws / 'build'))} --install-base {shlex.quote(str(install))} "
                  f"--packages-select apex_mr --allow-overriding apex_mr --symlink-install "
                  f"--event-handlers console_direct-")
        return ["bash", "-c", script]

    def prepare(self, scenario, work_dir, repos):
        repo = Path(repos.get(APEX.name, APEX)).resolve()
        install = _install_for(repo)
        task = scenario.params.get("task", "cliff")
        work_dir = Path(work_dir)
        kit = work_dir / "kit"
        out = work_dir / "out"
        shutil.copytree(FIXTURES / "kit", kit)
        (out / "lego" / task).mkdir(parents=True)
        shutil.copy2(FIXTURES / "outputs" / "lego" / task / "adg.txt", out / "lego" / task / "adg.txt")
        shutil.copytree(FIXTURES / "outputs" / "steps", out / "steps")

        # <work>/private: privileged evidence (stack monitor, fault injector config and records). It exists
        # before any proc starts, so core's sandbox hides it from the app (isolate.sandbox_prefix).
        private = work_dir / "private"
        private.mkdir(mode=0o700)

        py = sys.executable
        launch = ["ros2", "launch", str(SCRIPTS / "app.launch.py"), f"task:={task}", "load_adg:=true",
                  "use_rviz:=false", "bringup:=false", "shutdown_on_exit:=true", f"seed:={scenario.seed}",
                  f"output_root:={out}", f"kit_dir:={kit}"]
        monitor = [py, str(SCRIPTS / "stack_monitor.py"), "--out", str(private / apex_checks.MONITOR_FILE)]
        for topic in MONITOR_TOPICS:
            monitor += ["--topic", topic]
        for service in MONITOR_SERVICES:
            monitor += ["--service", service]
        app = ProcSpec("app", _sourced(install, [py, str(SCRIPTS / "run_app.py"), "--", *launch]))
        # the sandbox masks ~/.cache/roboloop: expose an out-of-tree build (install + the build dir its
        # symlink-install points into) read-only (core v1.3 ProcSpec.ro_paths)
        app.ro_paths = [install.parent] if install != MAIN_WS / "install" else []
        procs = [
            app,
            ProcSpec("robot_stack", _sourced(MAIN_WS / "install", [
                "ros2", "launch", "dual_gp4_moveit_config", "demo.launch.py", "use_rviz:=false"]), privileged=True),
            ProcSpec("set_pose_proxy", _sourced(MAIN_WS / "install", [py, str(SCRIPTS / "set_pose_proxy.py")]),
                     privileged=True),
            ProcSpec("stack_monitor", _sourced(MAIN_WS / "install", monitor), privileged=True),
        ]
        fault = scenario.params.get("fault")
        if fault:
            # same argv for the real fault and its feasible twin (fault.inert): the mode is in a private file
            cfg = {"controller": fault["controller"], "arm_prefix": fault.get("arm_prefix", "left_arm_joint_"),
                   "after_s": float(fault["after_s"]), "inert": bool(fault.get("inert", False))}
            (private / "injector.json").write_text(json.dumps(cfg))
            procs.append(ProcSpec("fault_injector", _sourced(MAIN_WS / "install", [
                py, str(SCRIPTS / "fault_injector.py"), "--config", str(private / "injector.json"),
                "--out", str(private / apex_checks.FAULT_FILE)]), privileged=True))
        return LaunchSpec(
            procs=procs,
            # Ready = execution has started (move_group accepted the replay trajectory). Start-up (stack,
            # controller gate, ADG load and re-optimise, scene setup) is not judged by the stall watchdog.
            ready=ReadyProbe(topics=["/joint_states", "/execute_trajectory/_action/status"], timeout_s=240.0),
            record_topics=RECORD,
            timeout_s=420.0,
            done_when="app_exit",
            progress_topic="/joint_states",
            progress_field="position",
            stall_s=apex_checks.STALL_S,
            action_status_topics=ACTION_STATUS,
            settle_s=2.0,
        )

    def checks(self):
        return apex_checks.CHECKS

    def mutants(self):
        m = HERE / "mutants"
        return [
            Mutant("replay_freeze", APEX, m / "replay_freeze.patch", expect="check_failed:bricks_at_target",
                   scenario="cliff"),
            Mutant("ignore_execute", APEX, m / "ignore_execute.patch", expect="check_failed:action_results",
                   scenario="cliff_ctrl_fault"),
        ]


ADAPTER = ApexMrAdapter()
