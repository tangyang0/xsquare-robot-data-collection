"""Describe and serialize operator-initiated teaching transitions."""

import secrets
import json
import time
import socket
import subprocess
import select
import threading
import logging

from xsquare_data.paths import ROS
from xsquare_data.recording.ownership import claim


class TeachClient:
    def __init__(self, container):
        self.container = container
        self.lock = threading.Lock()
        self.process = None
        self.closed = False

    def _read(self, timeout):
        end = time.monotonic() + timeout
        stream = self.process.stdout
        while time.monotonic() < end:
            if not select.select([stream], [], [], max(0, end - time.monotonic()))[0]:
                break
            line = stream.readline()
            if not line:
                break
            if line.startswith(b"TEACH "):
                return json.loads(line[6:])
        raise ValueError("示教通信中断或超时，请核实设备状态，勿重复操作")

    def _drop(self):
        p, self.process = self.process, None
        if p:
            p.stdin.close()
            try:
                p.wait(timeout=1)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
            p.stdout.close()

    def close(self):
        with self.lock:
            self.closed = True
            self._drop()

    def call(self, action):
        with self.lock:
            if self.closed:
                raise ValueError("示教服务已关闭")
            start = time.monotonic()
            try:
                if not self.process or self.process.poll() is not None:
                    self._drop()
                    if action == "resume":
                        raise ValueError("示教进程已重启，回零确认已失效")
                    self.process = subprocess.Popen(
                        [
                            "docker",
                            "exec",
                            "-i",
                            self.container,
                            "bash",
                            "-lc",
                            'source /opt/xr/bot/setup.bash >/dev/null && exec python3 -u -c "$1" serve',
                            "teach",
                            (ROS / "desktop_teach.py").read_text(),
                        ],
                        stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE,
                        bufsize=0,
                    )
                    if not self._read(30).get("online"):
                        raise ValueError("示教节点未就绪")
                if action == "warm":
                    return
                # Never retry a command after losing the acknowledgement.
                self.process.stdin.write(
                    (json.dumps([action, time.monotonic() + 1]) + "\n").encode()
                )
                reply = self._read(4 if action == "status" else 52)
            except Exception:
                self._drop()
                raise
            print(f"teach {action} {time.monotonic() - start:.3f}s", flush=True)
            if reply.get("error"):
                raise ValueError(reply["error"])
            return reply

    def warm(self):
        try:
            self.call("warm")
        except Exception:
            logging.exception("示教节点预热失败")


def factory(container, action):
    if isinstance(container, TeachClient):
        return container.call(action)
    with_client = TeachClient(container)
    try:
        return with_client.call(action)
    finally:
        with_client.close()


def prepare(rec, motion, container):
    # Wait only for our own recently completed replay's SDK watchdog.
    deadline = getattr(motion, "released_at", 0) + 8
    while True:
        state = factory(container, "status")
        with rec.mutex:
            if rec.stopping.is_set() or not rec.running or rec.db:
                raise ValueError("采集状态已变化，未开启示教")
            if state["state"] == "ready":
                if not rec.teaching_owned:
                    raise ValueError("已有遥操作，请先结束遥操作再开始本轮")
                rec.teaching_stage = "正在退出上一轮遥操作并回位"
                break
            if state["state"] == "idle":
                rec.teaching_stage = "已接管，正在回零并开启主从遥操作"
                break
            if state.get("sdk") != 1 or time.monotonic() >= deadline:
                raise ValueError("设备仍有其他任务，未接管。请先结束其他控制会话")
            rec.teaching_stage = "正在等待上次复现释放控制权"
        if rec.stopping.wait(0.2):
            raise ValueError("服务正在退出")
    action = "start"
    if state["state"] == "ready":
        stopped = factory(container, "stop")
        if stopped.get("state") != "idle":
            raise ValueError("上一轮遥操作未结束，未开始下一条")
        if not stopped.get("homed"):
            raise ValueError("未确认本轮主从臂回零完成，未开启跟随")
        action = "resume"
    with rec.mutex:
        if rec.stopping.is_set() or rec.db or not rec.running or rec.checks():
            raise ValueError("数据流或采集状态已变化，未开始下一条")
        rec.teaching_stage = (
            "已回零，正在开启主从遥操作"
            if action == "resume"
            else "正在回零并开启主从遥操作"
        )
        rec.teaching_owned = True
    return factory(container, action)


def change(rec, motion, cfg, container, body):
    returning = body["cmd"] == "teach_return"
    recording = body["cmd"] == "teach_record"
    start = returning or recording or body["cmd"] == "teach_home"
    if (
        (not start and body["cmd"] != "teach_end")
        or body.get("confirmed") is not True
    ):
        raise ValueError("请刷新页面并明确选择示教操作")
    if not cfg.get("hostname") or cfg["hostname"] != socket.gethostname():
        raise ValueError("请先配置并核对本机 hostname")
    task = body.get("task", "").strip()
    with rec.mutex:
        if rec.db or rec.stopping.is_set() or motion.active or motion.checking:
            raise ValueError("正在录制、复现或准备中")
        if returning:
            if (not motion.resume_key or motion.resume_key != body.get("resume_key")
                    or rec.teaching_owned or not rec.capture_task):
                raise ValueError("示教会话已变化，请返回采集页核对")
            task = rec.capture_task
        if rec.capture_task and task != rec.capture_task:
            raise ValueError("采集任务已变化，请刷新页面")
        if start:
            if not rec.capture_task:
                raise ValueError("请先开始采集任务")
            if not task or len(task) > 160:
                raise ValueError("请填写示教任务")
            if recording:
                rec.storage_check()
            if not rec.running or rec.checks():
                raise ValueError("等待数据流就绪")
        motion.checking = True
        if not returning:
            motion.resume_key = ""
        motion.ticket = ""
        rec.teaching_stage = "正在接管控制权" if start else "正在结束遥操作"
    handle = None
    try:
        if not start and rec.capture_task and not rec.teaching_owned:
            # Closing a named task before its first take never touches hardware.
            with rec.mutex:
                rec.capture_task = ""
            return dict(teaching=False, task_only=True)
        handle = claim()
        result = (
            prepare(rec, motion, container) if start else factory(container, "stop")
        )
        if result.get("state") != ("ready" if start else "idle"):
            raise ValueError("原厂示教状态未确认")
        with rec.mutex:
            if rec.stopping.is_set():
                raise ValueError("服务正在退出")
            if start:
                if result.get("gravity") != [True, True] or not result.get("followers"):
                    raise ValueError("重力补偿或从臂跟随未就绪，未录制")
                if not rec.running:
                    raise ValueError("数据流中断，未录制")
                if recording:
                    rec.begin(task)
                    rec.capture_lock, handle = handle, None
            else:
                rec.capture_task = ""
                rec.teaching_owned = False
            motion.resume_key = ""
            return dict(teaching=start, gravity=result["gravity"])
    finally:
        if handle is not None:
            handle.close()
        with rec.mutex:
            motion.checking = False
            rec.teaching_stage = ""


def release_for_replay(rec, motion, guard):
    """Only the confirmed replay worker may exit this task's own teaching session."""
    if not getattr(rec, "teaching_owned", False):
        return False
    homed = False
    with claim():
        guard()
        state = factory(motion.teach_client, "status")["state"]
        if state == "ready":
            guard()
            motion.note = "正在退出本任务遥操作，主从臂可能回位"
            reply = factory(motion.teach_client, "stop")
            state = reply["state"]
            homed = reply.get("homed", False)
            if not homed:
                raise ValueError("退出遥操作后未确认回零，不重复发起回零")
        if state != "idle":
            raise ValueError("原厂未确认遥操作已退出，未接管")
        with rec.mutex:
            rec.teaching_owned = False
            motion.resume_key = secrets.token_urlsafe(24)
    return homed
