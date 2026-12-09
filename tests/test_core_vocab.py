"""The core must stay domain-agnostic: no project or simulator words in roboloop/core."""
import re
from pathlib import Path

CORE = Path(__file__).resolve().parents[1] / "roboloop" / "core"
FORBIDDEN = re.compile(r"lego|brick|adg|mujoco|franka|panda|apex|cube|gripper|grasp|moveit|gazebo|nav2|turtlebot|urdf",
                       re.IGNORECASE)  # "goal" and "action" are generic ROS terms


def test_no_domain_words_in_core():
    hits = []
    for path in sorted(CORE.rglob("*.py")):
        for no, line in enumerate(path.read_text().splitlines(), 1):
            if FORBIDDEN.search(line):
                hits.append(f"{path.relative_to(CORE)}:{no}: {line.strip()}")
    assert not hits, "domain words in core:\n" + "\n".join(hits)
