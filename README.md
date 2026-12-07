# Roboloop

Closed-loop development for ROS 2 robot software: a coding agent changes robot code, a
simulator runs it, a privileged evaluator scores it on dev and held-out scenarios, and every
result is tied to the exact code that produced it.

**Generic by design.** A domain-agnostic core (episode lifecycle, simulator backends, predicate-based
evaluator, scenario seeding, ledger, reports, agent CLI) with per-project **adapters** that supply
launch files, ground-truth extractors, task predicates and scenario randomizers. Any ROS 2 stack
(manipulation, mobile/Nav2, multi-robot, perception) should plug in.

Adapter #1 (validation case): APEX-MR, dual-arm LEGO assembly on ROS 2 Jazzy / MoveIt 2 /
Gazebo Harmonic (~/Developer/APEX-MR, ~/ros2_ws). A second, very different adapter proves generality.

- `plans/`: planning documents, one per angle, plus `SYNTHESIS.md`
- `reference/rah/`: snapshot of the robotics-agent-skills harness (Apache-2.0, upstream
  github.com/arpitg1304/robotics-agent-skills @ 8a39029) used as prior art
