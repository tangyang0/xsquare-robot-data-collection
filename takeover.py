"""Operator-initiated arbitration. No RPC to the previous controlling application."""

import time


def kind(s):
    if (
        not s.get("bound")
        or s.get("other")
        or not s.get("powerOK")
        or s.get("plan") == 4
    ):
        raise ValueError("绑定、主臂健康状态或急停异常，禁止接管")
    c = s.get("code") or []
    if s.get("idle") and c == [0, 1, 0]:
        return 0
    if c == [3, 3, 0] and s.get("active"):
        return 3
    if c in ([4, 3, 0], [5, 3, 0]):
        return c[0]
    raise ValueError("当前不是可接管的空闲、数采、推理或 SDK 状态，未发送指令")


def handoff(
    target,
    expected,
    current,
    send,
    robot,
    stage,
    clock=time.monotonic,
    sleep=time.sleep,
):
    if target not in ("capture", "replay"):
        raise ValueError("未知接管目标")

    def rpc(cmd):
        d = robot(cmd)
        if d.get("error"):
            raise ValueError(d["error"])
        if d.get("active", True) or d.get("physical", True):
            raise ValueError("正在录制或执行复现，禁止接管")
        return d

    def check():
        s = current()
        if (
            not s.get("bound")
            or s.get("other")
            or not s.get("powerOK")
            or s.get("plan") == 4
            or not s.get("code")
            or s["code"][2]
        ):
            raise ValueError("反馈过期或设备异常，接管中止")
        return s

    def wait_for(wanted, previous, limit):
        end = clock() + limit
        since = None
        while clock() < end:
            s = check()
            code = s["code"]
            if code == wanted and kind(s) == wanted[0]:
                if since is None:
                    since = clock()
                if clock() - since >= 0.55:
                    return
            else:
                since = None
                if code[0] not in (previous, 0, wanted[0], 6):
                    raise ValueError("出现其他任务，停止接管")
            sleep(0.08)
        raise ValueError("未收到稳定的目标状态，未接管，请检查实机")

    stage("核对当前任务")
    rpc("status")
    state = check()
    old = kind(state)
    if state["code"] != expected:
        raise ValueError("当前任务已变化，请重新核对")
    if old:
        stage("请求机器人停止当前任务")
        send({3: "disable", 4: "stopInference", 5: "stopSDK"}[old])
    stage("等待机器人确认空闲")
    wait_for([0, 1, 0], old, 24)
    stage("检查双臂静止并取得独占控制锁")
    try:
        end = clock() + 5
        while clock() < end:
            if kind(check()) != 0:
                raise ValueError("机器人已退出空闲状态，接管中止")
            d = rpc("take_wait")
            if d.get("stationary"):
                break
            sleep(0.15)
        else:
            raise ValueError("未确认双臂及底盘静止，未接管")
        if kind(check()) != 0:
            raise ValueError("任务改变，未接管")
        reserved = rpc("take_lock")
        if reserved.get("reservation") != "pending":
            raise ValueError("未获得控制锁")
        if kind(check()) != 0:
            raise ValueError("任务改变，未接管")
        if target == "replay":
            stage("进入 SDK 模式，不启动轨迹")
            send("startSDK")
            wait_for([5, 3, 0], 0, 12)
        stage("核实控制权")
        d = rpc("take_" + target)
        if d.get("reservation") != target or kind(check()) != (
            5 if target == "replay" else 0
        ):
            raise ValueError("交接状态未确认")
        return d
    except Exception:
        try:
            robot("take_release")
        except Exception:
            pass
        raise
