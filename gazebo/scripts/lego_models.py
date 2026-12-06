"""Builds visual-only SDF models for the LEGO bricks and baseplates of an APEX-MR task.

The models are static (no collision, no physics) and are spawned at the origin; APEX-MR's Lego class
moves them to their real poses through ros_gz_interfaces/SetEntityPose, like the ROS 1 version did with
gazebo_msgs/SetModelState.
"""
import json
import os

COLORS = [(1.0, 0.45, 0.0), (0.1, 0.6, 0.1), (0.1, 0.3, 0.9), (0.95, 0.85, 0.1), (0.85, 0.1, 0.1),
          (0.95, 0.95, 0.95), (0.5, 0.5, 0.5), (0.5, 0.2, 0.7), (0.1, 0.1, 0.1)]


def _model(name, mesh, rgb, yaw=0.0):
    r, g, b = rgb
    return f"""<?xml version="1.0"?>
<sdf version="1.9"><model name="{name}"><static>true</static><pose>0 0 -5 0 0 0</pose>
<link name="brick"><visual name="visual"><pose>0 0 0 0 0 {yaw}</pose>
<geometry><mesh><uri>package://robot_digital_twin/meshes/lego/{mesh}</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>
<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>
</visual></link></model></sdf>"""


def task_models(apex_share, task):
    cfg = os.path.join(apex_share, "config", "lego_tasks")
    with open(os.path.join(cfg, "lego_library.json")) as f:
        library = json.load(f)
    with open(os.path.join(cfg, "plate_calibration.json")) as f:
        plates = json.load(f)
    with open(os.path.join(cfg, "env_setup", f"env_setup_{task}.json")) as f:
        env = json.load(f)

    models = []
    for name, p in plates.items():
        mesh = "base48x48.stl" if int(p.get("width", 48)) >= 48 else "base32x32.stl"
        models.append((name, _model(name, mesh, (0.2, 0.55, 0.2))))
    for i, name in enumerate(env):
        brick_type = name.split("_")[0][1:]
        lib = library.get(brick_type)
        if lib is None:
            continue
        mesh = f"b{lib['height']}x{lib['width']}.stl"
        models.append((name, _model(name, mesh, COLORS[int(brick_type) % len(COLORS)], yaw=1.5707963)))
    return models
