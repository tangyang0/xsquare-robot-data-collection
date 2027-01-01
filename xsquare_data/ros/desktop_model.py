"""Read the installed desktop model in the tools container. No ROS transport."""

import json
from pathlib import Path


def model():
    import xacro
    import yaml

    root = Path("/opt/xr/bot/desktop_moveit_config/share/desktop_moveit_config/config")
    tree = xacro.process_file(str(root / "desktop_robot.urdf.xacro"))
    planning = yaml.safe_load((root / "joint_limits.yaml").read_text())["joint_limits"]
    result = {}
    for joint in tree.documentElement.childNodes:
        if getattr(joint, "tagName", "") != "joint":
            continue
        name = joint.getAttribute("name")
        if not name.startswith(("left_arm_", "right_arm_")):
            continue
        limits = joint.getElementsByTagName("limit")
        if not limits:
            continue
        limit = limits[0]
        speed = float(limit.getAttribute("velocity"))
        acceleration = None
        if name in planning:
            spec = planning[name]
            if spec.get("has_velocity_limits"):
                speed = min(speed, float(spec["max_velocity"]))
            if spec.get("has_acceleration_limits"):
                acceleration = float(spec["max_acceleration"])
        result[name] = [
            float(limit.getAttribute("lower")),
            float(limit.getAttribute("upper")),
            speed,
            acceleration,
        ]
    return result


if __name__ == "__main__":
    print(json.dumps(model(), allow_nan=False))
