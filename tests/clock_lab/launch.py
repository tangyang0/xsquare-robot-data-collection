"""Local-only ROS 2 mock hardware. Never load the robot hardware description."""

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml
from channels import MOCK_MASTERS, MOCK_NAMES
from impedance import mock_joint, mock_params

mode = os.environ.get("CLOCK_LAB_MODE", "forward")
if mode not in ("forward", "jaws", "topics", "action"):
    raise ValueError("Unknown mock mode")

if (
    os.environ.get("ROS_DOMAIN_ID") != "181"
    or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
):
    raise RuntimeError("Use the isolated mock domain")
ns = "/clock_lab_mock"
names = MOCK_NAMES
links = ['<link name="base"/>']
controls = []
for name in names:
    joint_type = "revolute" if mode == "topics" and name in names[:12] else "continuous"
    limit = (
        '<limit lower="-3.2" upper="3.2" effort="100" velocity="5"/>'
        if joint_type == "revolute"
        else ""
    )
    links.append(
        f'<link name="{name}_link"/><joint name="{name}" type="{joint_type}"><parent link="base"/><child link="{name}_link"/><axis xyz="0 0 1"/>{limit}</joint>'
    )
    jaw = name in names[12:]
    controls.append(
        mock_joint(name, mode == "topics" or (jaw and mode in ("jaws", "action")), jaw)
    )
if mode == "action":
    for i, name in enumerate(MOCK_MASTERS):
        links.append(
            f'<link name="{name}_link"/><joint name="{name}" type="continuous"><parent link="base"/><child link="{name}_link"/><axis xyz="0 0 1"/></joint>'
        )
        controls.append(
            mock_joint(name, False, False).replace(
                ">0</param>", f">{(i + 1) / 100}</param>"
            )
        )
    controls = [
        c.replace(
            "</joint>",
            '<state_interface name="velocity"><param name="initial_value">0</param></state_interface></joint>',
        )
        if 'name="velocity"' not in c
        else c
        for c in controls
    ]
xml = (
    '<robot name="mock">'
    + "".join(links)
    + '<ros2_control name="sim" type="system"><hardware><plugin>mock_components/GenericSystem</plugin></hardware>'
    + "".join(controls)
    + "</ros2_control></robot>"
)
Path("mock.urdf").write_text(xml)
types, params = mock_params(names, mode)
if mode == "action":
    params["sim_arms"].update(
        joints=MOCK_MASTERS + names[:12],
        allow_partial_joints_goal=True,
        action_monitor_rate=20.0,
        state_interfaces=["position", "velocity"],
    )
if mode == "topics":
    # Mirror the lab machine's manager setting inside the fake hardware process.
    # Its position limiter cannot interpret the MIT mock interfaces.
    params["controller_manager"]["enforce_command_limits"] = False
cfg = {ns + "/" + k: {"ros__parameters": v} for k, v in params.items()}
Path("mock.yaml").write_text(yaml.safe_dump(cfg))
ps = []
try:
    base = "/opt/xr/ros2/controller_manager/lib/controller_manager/"
    args = ["--ros-args", "-r", "__ns:=" + ns]
    ps.append(
        subprocess.Popen(
            [base + "ros2_control_node", *args, "--params-file", "mock.yaml"]
        )
    )
    ps.append(
        subprocess.Popen(
            [
                "/opt/xr/bot/robot_state_publisher/lib/robot_state_publisher/robot_state_publisher",
                "mock.urdf",
                *args,
            ]
        )
    )
    time.sleep(1)
    subprocess.run(
        [
            base + "spawner",
            *types,
            "-c",
            ns + "/controller_manager",
            "-p",
            str(Path("mock.yaml").resolve()),
            "--controller-manager-timeout",
            "8",
        ],
        check=True,
        timeout=25,
    )
    runner = "run.py"
    if mode == "action":
        runner = (
            "client_loss.py"
            if os.environ.get("CLOCK_LAB_CASE") in ("client_loss", "guarded_loss")
            else "guard.py"
        )
    subprocess.run(
        [sys.executable, runner],
        check=True,
        timeout=80,
    )
finally:
    for p in ps:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=4)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
