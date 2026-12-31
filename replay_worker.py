"""Explicitly authorized worker. Never imported by preview or preflight."""

import sys, json, threading, time
from pathlib import Path
from motion_replay import plan_episode, require, SIDES
from quanta_motion_adapter import submit


def execute(c, plan, permit):
    require(not plan.blocked and permit(), "未获现场授权")
    require(
        c.hardware.get("motion_enabled") and c.hardware.get("physical_setup_confirmed"),
        "运动配置未确认",
    )
    health = c.rpc("RobotStatus/GetRobotStatus", {}, 0.5)
    if "json" in health:
        health = json.loads(health["json"])
    require(
        health["safety"]["emergency_stop_active"] is False
        and health["execution"]["operation_mode"] == "sdk",
        "需已进入 SDK 模式且急停正常",
    )
    c.require_arm_ready(1, SIDES)
    for i, side in enumerate(SIDES):
        c.require_motion_controller((side + "_gripper_controller",), side)
        q = list(c.joints(side, wait=1)) + [
            c.rpc(side.title() + "GripperController/GetPosition", {}, 0.2)["position"]
        ]
        require(
            len(q) == 7
            and all(
                abs(x - y) <= 0.02 for x, y in zip(q, plan.points[0][7 * i : 7 * i + 7])
            ),
            "起始反馈不符，禁止运动",
        )
    require(permit(), "操作确认已失效")
    token = c.claim()
    try:
        c.require(token)
        require(permit(), "操作确认已失效")
        submit(c, token, plan, permit)
        job = c.job
        while job["thread"].is_alive():
            if not permit():
                job["stop"].set()
            else:
                c.keepalive(token)
            job["thread"].join(0.04)
        require(job["state"] == "succeeded", job.get("error") or "任务中断")
    finally:
        c.release()


def main():
    pipe = sys.stdin.buffer.raw
    expected = json.loads(sys.stdin.buffer.readline())
    expired = threading.Event()
    last = [0.0]

    def monitor():
        while pipe.readline() == b".\n":
            last[0] = time.monotonic()
        expired.set()

    threading.Thread(target=monitor, daemon=True).start()

    def permit():
        if time.monotonic() - last[0] > 0.25:
            expired.set()
        return not expired.is_set()

    sys.path.insert(0, str(Path.cwd()))
    from control import Console

    folder = Path(sys.argv[1])
    hw = json.loads(Path("hardware.json").read_text())
    plan = plan_episode(folder, hw)
    require(
        not plan.blocked and [list(q) for q in plan.points] == expected and permit(),
        "轨迹或现场授权已变化",
    )
    c = Console()
    try:
        execute(c, plan, permit)
    finally:
        c.close()


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(str(e), flush=True)
        sys.exit(1)
