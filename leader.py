import json, threading, subprocess, time, ssl, urllib.request, queue, secrets
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from site_config import wheeled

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
                Path("tele.py").read_text(),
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
    return s if time.monotonic() - t < 1.5 else {}


def robot(cmd, task=""):
    req = urllib.request.Request(
        base_url + "/api",
        data=json.dumps(
            dict(
                cmd=cmd,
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


from cycle import cycle
from takeover import handoff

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


def physical(m):
    cmd = m["cmd"]
    permitted = ("physical_check", "physical_start", "physical_hold", "physical_stop")
    if cmd not in permitted:
        raise ValueError("无效指令")

    def forward():
        obj = dict(
            cmd=cmd,
            id=m.get("id", ""),
            ticket=m.get("ticket", ""),
            confirmed=m.get("confirmed") is True,
        )
        req = urllib.request.Request(
            base_url + "/api",
            data=json.dumps(obj).encode(),
            headers={"Authorization": key},
        )
        with opener.open(req, timeout=10 if cmd == "physical_check" else 1) as f:
            return json.load(f)

    if cmd == "physical_stop":
        return forward()
    if not gate.acquire(False):
        raise ValueError("采集任务正在操作")
    try:
        t = current()
        ready = (
            t.get("bound")
            and t.get("powerOK")
            and t.get("code") == [5, 3, 0]
            and not t.get("active")
        )
        if not ready and cmd != "physical_check":
            raise ValueError("控制状态变化，禁止继续复现")
        d = forward()
        if cmd == "physical_check":
            d["tele"] = current()
        if not ready and cmd == "physical_check":
            d["ticket"] = ""
            d.setdefault("reasons", []).append(
                "需确认主臂绑定和硬件状态，退出遥操作并进入 SDK 关节控制模式"
            )
        return d
    finally:
        gate.release()


def command(cmd, task, page=""):
    global heartbeat, owner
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
        if cmd in ("takeover_capture", "takeover_replay"):
            if not page:
                raise ValueError("请刷新页面")
            child = proc

            def snapshot():
                if proc is not child:
                    raise ValueError("控制端连接已变化")
                return current()

            return handoff(cmd.split("_")[1], task, snapshot, send, robot, setstage)
        if cmd == "release_reservation":
            return robot("take_release")
        if cmd in ("bind", "disable", "cycle") and robot("status").get(
            "physical", True
        ):
            raise ValueError("无法确认真机复现已停止")
        if cmd == "cycle":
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

            return cycle(task, current, robot, dispatch, setstage, connected)
        if cmd in ("bind", "disable"):
            if robot("status").get("active", True):
                raise ValueError("请先停止录制")
            send(cmd)
            time.sleep(0.4)
            return robot("status")
        if cmd not in ("save", "reset", "discard", "exclude", "retry"):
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
        if self.path == "/replay":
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
                Path("replay.html").read_bytes().replace(b"__TOKEN__", token.encode())
            )
            return
        if self.path.startswith("/review/"):
            from replay import proxy

            if stage_text:
                return self.send_error(409)
            return proxy(self, opener, key, token, base_url)
        if self.path != "/":
            return self.send_error(404)
        self.reply(
            Path("index.html").read_bytes().replace(b"__TOKEN__", token.encode()),
            "text/html",
        )

    def do_POST(self):
        if (
            self.path != "/api"
            or self.headers.get("Host") not in LOCAL_HOSTS
            or self.headers.get("Origin") != "http://" + self.headers["Host"]
            or self.headers.get("X-Key") != token
        ):
            return self.send_error(403)
        m = {}
        try:
            m = json.loads(
                self.rfile.read(min(2048, int(self.headers["Content-Length"])))
            )
            if m["cmd"].startswith("physical_"):
                data = physical(m)
                return self.reply(json.dumps(data).encode(), "application/json")
            if (
                m["cmd"] in ("takeover_capture", "takeover_replay")
                and m.get("confirmed") is not True
            ):
                raise ValueError("请先确认接管")
            data = command(
                m["cmd"],
                m.get("episode", "")
                if m["cmd"] in ("save", "discard", "exclude")
                else m.get("expected")
                if m["cmd"].startswith("takeover_")
                else m.get("task", ""),
                m.get("page", ""),
            )
        except Exception as e:
            data = dict(error=str(e) or "设备无响应")
        data["tele"] = current()
        data["stage"] = stage_text
        data["mine"] = bool(owner and isinstance(m, dict) and owner == m.get("page"))
        self.reply(json.dumps(data).encode(), "application/json")


if __name__ == "__main__":
    threading.Thread(target=monitor, daemon=True).start()
    ThreadingHTTPServer(("127.0.0.1", 18125), UI).serve_forever()
