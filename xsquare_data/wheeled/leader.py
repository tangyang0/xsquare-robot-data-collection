import json, threading, subprocess, time, ssl, urllib.request, queue, secrets
from pathlib import Path
from xsquare_data.paths import ROS, WEB
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from xsquare_data.playback.replay_limits import BROWSER_MS_JSON, LIMITS
from xsquare_data.site_config import wheeled
from xsquare_data.wheeled.cycle import cycle

site = wheeled()
base_url = "https://" + site["robot_ip"] + ":18126"
LOCAL_HOSTS = {"127.0.0.1:18125", "localhost:18125"}
key = Path("secret").read_text().strip()
ctx = ssl.create_default_context(cafile="robot.crt")
opener = urllib.request.build_opener(
    urllib.request.ProxyHandler({}), urllib.request.HTTPSHandler(context=ctx)
)
token = secrets.token_hex(24)
gate = threading.Lock()
state = (0, {})
proc = None
response = None


def monitor():
    global state, proc, response
    while True:
        p = subprocess.Popen(
            [
                "docker",
                "exec",
                "-i",
                "ex001_master-teleoperation-1",
                "bash",
                "-c",
                'source setup.bash >&2 && exec python3 -u -c "$1" "$2"',
                "bridge",
                (ROS / "tele.py").read_text(),
                site["target"],
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        response = queue.Queue()
        proc = p
        for line in p.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            if m.get("reply"):
                response.put(m)
            else:
                state = (time.monotonic(), m)
        state = (0, {})
        proc = None
        time.sleep(2)


def current():
    t, s = state
    return s if time.monotonic() - t < LIMITS.wheeled.leader_age_ms / 1000 else {}


def robot(cmd, task="", *, attempt="", **fields):
    req = urllib.request.Request(
        base_url + "/api",
        data=json.dumps(
            dict(
                cmd=cmd,
                attempt=attempt,
                **fields,
                task=task,
                episode=task
                if cmd in ("save", "interrupt", "discard", "exclude")
                else "",
            )
        ).encode(),
        headers={"Authorization": key},
    )
    with opener.open(req, timeout=10) as f:
        return json.load(f)


stage_text = ""
heartbeat = 0
owner = None
cancelled = threading.Event()


def setstage(text):
    global stage_text
    stage_text = text


def send(cmd):
    if not proc or not current():
        raise ValueError("主臂通信中断")
    child, replies = proc, response
    req = dict(cmd=cmd, id=secrets.token_hex(12), until=time.monotonic() + 1)
    child.stdin.write(json.dumps(req) + chr(10))
    child.stdin.flush()
    deadline = time.monotonic() + 9
    while True:
        try:
            reply = replies.get(timeout=max(0, deadline - time.monotonic()))
        except queue.Empty:
            raise ValueError("未收到响应，请检查设备状态，勿重复操作")
        if reply.get("id") == req["id"]:
            break
    if child != proc:
        raise ValueError("主臂连接改变，流程已终止")
    if reply["error"]:
        raise ValueError(reply["error"])


unready_since = None


def inspect_recording(data):
    global unready_since
    t = current()
    if not data.get("active") or (
        t.get("active") and t.get("masterReady") and t.get("mode") == 2
    ):
        unready_since = None
    elif unready_since is None:
        unready_since = time.monotonic()
    elif time.monotonic() - unready_since > 1 and gate.acquire(False):
        try:
            s = current()
            if not (s.get("active") and s.get("masterReady") and s.get("mode") == 2):
                return robot("interrupt", data["episode"])
        finally:
            gate.release()
    return data


# Only the task that yielded teleoperation can resume it.
resume_key = resume_task = ""
handoff = None


def physical(m):
    global handoff, resume_key, resume_task
    cmd = m["cmd"]
    permitted = ("physical_check", "physical_switch", "physical_start", "physical_hold", "physical_stop")
    if cmd not in permitted:
        raise ValueError("无效指令")

    def forward():
        obj = dict(
            cmd=cmd,
            id=m.get("id", ""),
            ticket=m.get("ticket", ""),
            mode=m.get("mode", "joint_pos"),
            return_to_start=m.get("return_to_start") is True,
            confirmed=m.get("confirmed") is True,
        )
        req = urllib.request.Request(
            base_url + "/api",
            data=json.dumps(obj).encode(),
            headers={"Authorization": key},
        )
        timeout_ms = (max(LIMITS.browser_ms.desktop_check, LIMITS.wheeled.relay_check_ms) if cmd == "physical_check"
                      else LIMITS.wheeled.relay_request_ms)
        with opener.open(req, timeout=timeout_ms / 1000) as f:
            return json.load(f)

    if cmd == "physical_stop":
        if handoff and handoff[0] == m.get("ticket"):
            handoff = None
        return forward()
    if not gate.acquire(False):
        raise ValueError("采集任务正在操作")
    try:

        def ready(t):
            return (t.get("bound") and t.get("powerOK") and not t.get("other")
                    and t.get("plan") in (1, 3) and t.get("code")
                    and not t["code"][2])

        t = current()
        if not ready(t):
            raise ValueError("请确认主臂绑定、电源、急停和任务状态")
        if cmd == "physical_check":
            handoff = None
            status = robot("status")
            if status.get("active", True) or status.get("physical", True):
                raise ValueError("录制或复现中")
            task = status.get("capture_task")
            switch = bool(task and t.get("active") and t.get("masterReady"))
            if not (switch or t.get("idle") or t["code"] == [5, 3, 0]):
                raise ValueError("设备正被其他任务占用")
            result = forward()
            latest = current()
            if not ready(latest) or t["code"] != latest["code"]:
                return dict(ticket="", reasons=["主从状态已变化，请重新复现"])
            if result.get("ticket") and switch:
                handoff = (result["ticket"], task, time.monotonic())
                result["switch_teach"] = True
            return result
        if cmd == "physical_switch":
            if (not handoff or m.get("ticket") != handoff[0] or m.get("confirmed") is not True
                    or time.monotonic() - handoff[2] >= LIMITS.timeouts_ms.ticket / 1000):
                raise ValueError("复现请求过期，请重新开始")
            pending_switch = handoff
            status = robot("status")
            if (not handoff or handoff != pending_switch or status.get("active", True) or status.get("physical", True)
                    or status.get("capture_task") != handoff[1] or not t.get("active")):
                raise ValueError("采集状态已变化")
            resume_task, resume_key = handoff[1], secrets.token_hex(16)
            handoff = None
            send("disable")
            deadline = time.monotonic() + 25
            while not current().get("idle"):
                if time.monotonic() >= deadline:
                    raise ValueError("未确认遥操作退出，未启动复现")
                time.sleep(.1)
            return dict(resume_key=resume_key)
        if cmd == "physical_start" and not (t.get("idle") or t["code"] == [5, 3, 0]):
            raise ValueError("未确认已退出遥操作")
        return forward()
    finally:
        gate.release()


def command(cmd, task, page="", *, resume=""):
    global heartbeat, owner, resume_key, resume_task, handoff
    if cmd == "cancel":
        if not owner or page != owner:
            raise ValueError("没有本页发起的准备流程")
        cancelled.set()
        return robot("status")
    if cmd == "status":
        if owner == page:
            heartbeat = time.monotonic()
        return inspect_recording(robot(cmd))
    if not gate.acquire(False):
        raise ValueError("操作进行中")
    try:
        handoff = None
        if resume:
            if resume != resume_key or not resume_task or robot("status").get("capture_task") != resume_task:
                raise ValueError("采集任务已变化，未恢复遥操作")
            task = resume_task
        if cmd in ("bind", "disable", "cycle", "home", "end_task") and robot("status").get(
            "physical", True
        ):
            raise ValueError("无法确认真机复现已停止")
        if cmd in ("cycle", "home"):
            if not page:
                raise ValueError("请刷新网页后再开始")
            owner = page
            child = proc
            cancelled.clear()
            heartbeat = time.monotonic()

            def connected():
                return (
                    proc is child
                    and not cancelled.is_set()
                    and time.monotonic() - heartbeat < 5
                )

            def dispatch(action):
                if not connected():
                    raise ValueError("本轮已取消或页面离线")
                send(action)

            attempt = secrets.token_hex(16)
            preparing = False

            def onboard(action, value=""):
                nonlocal preparing
                if action == "prepare":
                    preparing = True
                answer = robot(action, task if action == "prepare" else value, attempt=attempt)
                if action == "prepare" and not answer.get("error") and answer.get("prepared") != attempt:
                    raise ValueError("机载端未确认本轮接管，请核对两端版本")
                if action == "record" and answer.get("active"):
                    preparing = False
                return answer

            try:
                if resume:
                    deadline = time.monotonic() + 25
                    while current().get("code") == [5, 3, 0] and time.monotonic() < deadline:
                        if not connected():
                            raise ValueError("页面已断开，未恢复示教")
                        time.sleep(.1)
                result = cycle(task, current, onboard, dispatch, setstage, connected, record=cmd == "cycle")
                resume_key = resume_task = ""
                return result
            finally:
                if preparing:
                    try:
                        robot("cancel_prepare", attempt=attempt)
                    except OSError:
                        # The onboard timer releases orphaned preparations.
                        pass
        if cmd == "end_task":
            status = robot("status")
            if status.get("active", True) or status.get("capture_task") not in ("", task):
                raise ValueError("任务已变化，请先核实录制状态")
            if current().get("active"):
                send("disable")
                deadline = time.monotonic() + 24
                while not current().get("idle") and time.monotonic() < deadline:
                    time.sleep(0.1)
            if not current().get("idle"):
                raise ValueError("未确认遥操作已结束，请核对设备状态")
            resume_key = resume_task = ""
            return robot("end_task", task)
        if cmd in ("bind", "disable"):
            if robot("status").get("active", True):
                raise ValueError("请先停止录制")
            send(cmd)
            time.sleep(0.4)
            return robot("status")
        if cmd not in ("save", "reset", "discard", "exclude", "retry", "start_task"):
            raise ValueError("无效操作")
        return robot(cmd, task)
    finally:
        owner = None
        setstage("")
        gate.release()


class UI(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, data, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.headers.get("Host") not in LOCAL_HOSTS:
            return self.send_error(403)
        if self.path == "/datasets":
            return self.reply((WEB / "datasets.html").read_bytes().replace(b"__TOKEN__", token.encode()), "text/html")
        if self.path == "/replay":
            if stage_text or robot("status").get("active", True):
                return self.send_error(409)
            self.send_response(200)
            self.send_header(
                "Set-Cookie",
                "review=" + token + "; HttpOnly; SameSite=Strict; Path=/review/",
            )
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.end_headers()
            self.wfile.write(
                (WEB / "replay.html").read_text(encoding="utf-8")
                .replace('id="back"', f'id="back" data-owned="0" data-resume="{resume_key}"')
                .replace("__REPLAY_BROWSER_MS__", BROWSER_MS_JSON)
                .replace("__MAX_GAP_MS__", str(LIMITS.trajectory.max_gap_ms))
                .replace("__TOKEN__", token).encode()
            )
            return
        if self.path.startswith("/review/"):
            from xsquare_data.playback.replay import proxy

            if stage_text:
                return self.send_error(409)
            return proxy(self, opener, key, token, base_url)
        if self.path != "/":
            return self.send_error(404)
        self.reply(
            (WEB / "index.html").read_bytes().replace(b"__TOKEN__", token.encode()),
            "text/html",
        )

    def do_POST(self):
        if (
            self.path not in ("/api", "/dataset-api")
            or self.headers.get("Host") not in LOCAL_HOSTS
            or self.headers.get("Origin") != "http://" + self.headers["Host"]
            or self.headers.get("X-Key") != token
        ):
            return self.send_error(403)
        m = {}
        try:
            n = int(self.headers["Content-Length"])
            if not 0 < n <= (2**21 if self.path == "/dataset-api" else 2048):
                return self.send_error(413)
            raw = self.rfile.read(n)
            if self.path == "/dataset-api":
                req = urllib.request.Request(base_url + self.path, data=raw, headers={"Authorization": key})
                with opener.open(req, timeout=30) as response:
                    return self.reply(response.read(), "application/json")
            m = json.loads(raw)
            if m["cmd"] == "review_status":
                status = command("status", "", m.get("page", ""))
                info = dict(recording=status.get("active", True), resume_key=resume_key)
                return self.reply(json.dumps(info).encode(), "application/json")
            if m["cmd"] == "teach_return":
                if not m.get("resume_key") or m.get("confirmed") is not True:
                    raise ValueError("未确认恢复示教")
                command("home", "", m.get("page", ""), resume=m["resume_key"])
                return self.reply(json.dumps(dict(teaching=bool(current().get("active")))).encode(), "application/json")
            if m["cmd"] == "set_raw":
                data = robot("set_raw", enabled=m.get("enabled"))
                data.update(tele=current(), stage=stage_text)
                return self.reply(json.dumps(data).encode(), "application/json")
            if m["cmd"].startswith("physical_"):
                data = physical(m)
                return self.reply(json.dumps(data).encode(), "application/json")
            data = command(
                m["cmd"],
                m.get("episode", "")
                if m["cmd"] in ("save", "discard", "exclude")
                else m.get("task", ""),
                m.get("page", ""),
            )
        except Exception as e:
            data = dict(error=str(e) or "设备无响应")
        data["tele"] = current()
        data["stage"] = stage_text
        data["mine"] = bool(owner and isinstance(m, dict) and owner == m.get("page"))
        self.reply(json.dumps(data).encode(), "application/json")


def main():
    threading.Thread(target=monitor, daemon=True).start()
    ThreadingHTTPServer(("127.0.0.1", 18125), UI).serve_forever()


if __name__ == "__main__":
    main()
