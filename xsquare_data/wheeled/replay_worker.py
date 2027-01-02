"""Explicitly authorized worker. Never imported by preview or preflight."""

import json
import os
import sys
import threading
import time
from pathlib import Path

from xsquare_data.playback.motion_replay import SIDES, plan_episode, require
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.wheeled.grid import validate_plan
from xsquare_data.wheeled.quanta_motion_adapter import submit


def execute(c, plan, permit, *, home=False):
    require(not plan.blocked and permit(), "未获现场授权")
    require(
        c.hardware.get("motion_enabled") and c.hardware.get("physical_setup_confirmed"),
        "运动配置未确认",
    )
    validate_plan(plan, c.hardware)
    health = c.rpc("RobotStatus/GetRobotStatus", {}, LIMITS.timeouts_ms.health_rpc / 1000)
    if "json" in health:
        health = json.loads(health["json"])
    require(
        health["safety"]["emergency_stop_active"] is False
        and (health["execution"]["operation_mode"] == "sdk" or home and health["execution"]["operation_mode"] == "idle"),
        "需已进入 SDK 模式且急停正常",
    )
    if not home:
        check_start(c, plan)
    if plan.poses:
        require(all(side.title()+"ArmController/SetEndPose" in c.sdk.methods for side in SIDES),
                "原厂 SDK 未提供双臂末端接口")
    require(permit(), "操作确认已失效")
    token = c.claim()
    try:
        def check():
            require(permit(), "操作确认已失效")
            c.require(token)

        check()
        if home:
            c.home_dual_arms()
            wait_job(c, token, permit)
            check()
            check_start(c, plan)
        if plan.poses:
            c.set_manipulator_mode(0, check=check)
            check()
        submit(c, token, plan, permit)
        wait_job(c, token, permit)
    finally:
        c.release()


def wait_job(c, token, permit):
    job = c.job
    while job["thread"].is_alive():
        if not permit():
            job["stop"].set()
        else:
            c.keepalive(token)
        job["thread"].join(0.04)
    require(job["state"] == "succeeded", job.get("error") or "任务中断")


def check_start(c, plan):
    c.require_arm_ready(1, SIDES)
    for i, side in enumerate(SIDES):
        c.require_motion_controller((side + "_gripper_controller",), side)
        q = list(c.joints(side, wait=LIMITS.wheeled.start_joint_ms / 1000)) + [
            c.rpc(side.title() + "GripperController/GetPosition", {}, LIMITS.wheeled.start_gripper_ms / 1000)["position"]
        ]
        require(
            len(q) == 7
            and all(
                abs(x - y) <= LIMITS.tracking.initial_rad
                for x, y in zip(q, plan.points[0][7 * i : 7 * i + 7])
            ),
            "起始反馈不符，禁止运动",
        )


def verify_expected(plan, expected):
    if plan.offsets_ns:
        require(
            isinstance(expected, dict)
            and expected.get("offsets_ns") == list(plan.offsets_ns),
            "轨迹时间轴已变化",
        )
        require([list(map(list, pair)) for pair in plan.poses] == expected.get("poses", []),
                "末端轨迹已变化")
        expected = expected.get("points")
    require(
        not plan.blocked and [list(q) for q in plan.points] == expected,
        "轨迹已变化",
    )


def main():
    # Keep the buffered reader: it can prefetch the first heartbeat.
    pipe = os.fdopen(os.dup(sys.stdin.fileno()), "rb")
    expected = json.loads(pipe.readline())
    expired = threading.Event()
    last = [0.0]

    def monitor():
        while pipe.readline() == b".\n":
            last[0] = time.monotonic()
        expired.set()

    threading.Thread(target=monitor, daemon=True).start()

    def permit():
        if time.monotonic() - last[0] > LIMITS.wheeled.worker_heartbeat_ms / 1000:
            expired.set()
        return not expired.is_set()

    from xsquare_robot.paths import ROOT
    from xsquare_robot.wheeled.control import WheeledController

    folder = Path(sys.argv[1])
    hw = json.loads((ROOT / "config/wheeled.json").read_text())
    plan = plan_episode(folder, hw)
    if isinstance(expected, dict) and "poses" in expected:
        from xsquare_data.playback.poses import attach_poses
        plan = attach_poses(folder, plan, "wheeled")
    verify_expected(plan, expected)
    require(permit(), "现场授权已变化")
    c = WheeledController()
    try:
        require(c.hardware == hw, "轮式设备配置已改变")
        execute(c, plan, permit, home="--home" in sys.argv[2:])
    finally:
        c.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(str(e), flush=True)
        sys.exit(1)
