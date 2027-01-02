import time


def cycle(task, current, robot, send, stage, connected, *, record=True):
    if not task.strip() or len(task) > 160:
        raise ValueError("请填写任务")

    def safe():
        if not connected():
            raise ValueError("页面已断开，流程停止，请核对实机")
        s = current()
        if not s.get("powerOK"):
            raise ValueError("主臂硬件、急停或电源状态异常，请检查")
        if not s.get("bound") or s.get("other"):
            raise ValueError("绑定状态异常，流程停止")
        if not s.get("code"):
            raise ValueError("从臂任务反馈已过期")
        if s["code"][0] == 5:
            raise ValueError("机器人处于 SDK 控制任务，未切换模式")
        if s.get("plan") == 4:
            raise ValueError("主臂规划器报错，未录制")
        if s.get("code") and s["code"][2]:
            raise ValueError("机器人任务报错，未录制")
        return s

    def await_state(fn, limit, reason):
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            if fn(safe()):
                return
            time.sleep(0.1)
        raise ValueError(reason)

    s = safe()
    if not s.get("available"):
        raise ValueError("主臂状态缺失、控制器忙或状态异常")
    if not (s["idle"] or s["active"]):
        raise ValueError("当前任务不支持回零")
    stage("正在接管控制权并检查固定姿态")
    check = robot("prepare")
    if check.get("error") or check.get("active", True):
        raise ValueError(check.get("error") or "正在录制")
    latest = safe()
    if (latest["active"], latest["idle"]) != (s["active"], s["idle"]):
        raise ValueError("当前任务已变化，请重新核对")
    if latest["active"]:
        stage("结束上一轮遥操作")
        send("disable")
        await_state(lambda x: x["idle"], 25, "未进入空闲，请核对实机")
    s = safe()
    if not s["idle"]:
        raise ValueError("机器人未空闲")
    stage("主臂回零并保持，请勿移动")
    if not s["held"]:
        send("masterHome")
        await_state(
            lambda x: x["idle"] and x["held"], 20, "主臂未确认回零，未启动遥操作"
        )
    s = safe()
    if not s["held"] or not s["idle"]:
        raise ValueError("主臂未就绪")
    before = s["homing"]
    stage("主从臂回零中，请勿移动")
    send("enable")
    await_state(
        lambda x: x["homing"] > before and x["active"] and x["mode"] == 2,
        45,
        "未确认本轮回零和遥操作就绪，未录制",
    )
    stage("切换主臂重力补偿，保持零位")
    if not safe()["masterReady"]:
        send("gravity")
    await_state(
        lambda x: x["active"] and x["masterReady"] and x["zero"],
        5,
        "主臂未进入双侧重力补偿或偏离零位，未录制",
    )
    stage("核对双臂零位与固定姿态")
    deadline = time.monotonic() + 8
    while True:
        s = safe()
        if not s["active"] or s["mode"] != 2 or not s["masterReady"]:
            raise ValueError("遥操作已中断")
        data = robot("status")
        reason = (
            data.get("error") or data.get("home") or "、".join(data.get("issues", []))
        )
        if not reason:
            break
        if time.monotonic() > deadline:
            raise ValueError(reason + "，未录制")
        time.sleep(0.15)
    s = safe()
    if not (s["active"] and s["mode"] == 2 and s["masterReady"] and s["zero"]):
        raise ValueError("主臂状态改变，未录制")
    if not record:
        return data
    recorded = robot("record", task)
    if recorded.get("error"):
        raise ValueError(recorded["error"])
    if not recorded.get("active"):
        raise ValueError("机载端未确认录制")
    s = current()
    if not (
        connected() and s.get("active") and s.get("mode") == 2 and s.get("masterReady")
    ):
        robot("interrupt", recorded["episode"])
        raise ValueError("主臂控制状态变化，已停止录制并标记异常")
    return recorded
