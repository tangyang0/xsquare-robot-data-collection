"""Desktop edition. Local web recorder and player. Factory teaching and replay require explicit operator actions."""

import argparse, collections, json, os, re, secrets, signal, socket, subprocess, threading, time
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from http.cookies import SimpleCookie
from xsquare_data.recording import recorder as r
from xsquare_data.playback import replay
from xsquare_data.playback.replay_limits import BROWSER_MS_JSON, CONFIG_PATH, LIMITS
from xsquare_data.desktop.teach import change, TeachClient
from xsquare_data.tools.dataset_jobs import DatasetJobs
from xsquare_data.desktop.motion import ACTIONS, DesktopSession
from xsquare_data.recording.runstream import launch

from xsquare_data.paths import ROS, WEB
TOKEN = secrets.token_urlsafe(32)
COMMANDS = {"status", "save", "discard", "exclude", "start_task", "retry"}


def ros_path(text):
    if not isinstance(text, str) or not re.fullmatch(
        r"(/[A-Za-z_][A-Za-z0-9_]*)+", text
    ):
        raise ValueError("Check ROS topic name in desktop.local.json")
    return text


def profile(cfg):
    if cfg.get("profile", "desktop") != "desktop":
        raise ValueError("Expected desktop profile")
    if cfg.get("hostname") and cfg["hostname"] != socket.gethostname():
        raise ValueError("Wrong desktop host")
    cameras = cfg["camera_topics"]
    views = [ros_path(cameras[key]) for key in ("front", "left", "right")]
    if len(set(views)) != 3:
        raise ValueError("Three distinct camera topics required")
    streams = [
        (name, path, "CompressedImage")
        for name, path in zip(
            ("front_camera", "left_wrist_camera", "right_wrist_camera"), views
        )
    ]
    names = {}
    for prefix, key in [("", "joint_topic"), ("master_", "master_joint_topic")]:
        if prefix and not cfg.get(key):
            continue
        path = ros_path(cfg.get(key, "/joint_states"))
        for side in ("left", "right"):
            arm = prefix + side + "_arm"
            grip = prefix + side + "_gripper"
            joint_names = cfg.get("joint_names", {}).get(
                arm, [arm + "_joint" + str(i) for i in range(1, 7)]
            )
            gripper_names = cfg.get("joint_names", {}).get(grip, [arm + "_gripper"])
            if not prefix:
                joint_names = (
                    cfg.get("arms", {}).get(side, {}).get("joint_names", joint_names)
                )
            for name, values, n in [(arm, joint_names, 6), (grip, gripper_names, 1)]:
                if (
                    not isinstance(values, list)
                    or len(values) != n
                    or len(set(values)) != n
                    or not all(
                        re.fullmatch("[a-zA-Z_][a-zA-Z_0-9]*", v) for v in values
                    )
                ):
                    raise ValueError("Check joint names: " + name)
                names[name] = values
                # Some desktop controllers publish master grippers separately.
                topic = cfg.get("joint_topics", {}).get(name, path)
                streams.append((name, ros_path(topic), "JointState"))
    if cfg.get("pose_topics"):
        for side in ("left", "right"):
            streams.append(
                (side + "_arm_pose", ros_path(cfg["pose_topics"][side]), "PoseStamped")
            )
    threshold = float(cfg.get("min_camera_hz", 27))
    if not 0 < threshold <= 120:
        raise ValueError("Invalid camera threshold")
    return dict(streams=streams, names=names, threshold=threshold)


def container(cfg):
    name = cfg.get("containers", {}).get("tools")
    if not name:
        names = subprocess.check_output(
            ["docker", "ps", "--format", "{{.Names}}"], text=True, timeout=6
        ).splitlines()
        matches = [x for x in names if re.search(r"(^|[-_])tools([-_]\d+)?$", x)]
        if len(matches) != 1:
            raise ValueError("Specify containers.tools in desktop.local.json")
        name = matches[0]
    if not re.fullmatch("[A-Za-z0-9][A-Za-z0-9_.-]*", name):
        raise ValueError("Invalid tools container")
    return name


def configure(cfg, root):
    spec = profile(cfg)
    name = container(cfg)
    if not os.access(r.FFMPEG, os.X_OK):
        raise ValueError("Install FFmpeg with libx264")
    source = (ROS / "desktop_reader.py").read_text()
    cmd = [
        "docker",
        "exec",
        "-i",
        name,
        "bash",
        "-lc",
        'source /opt/xr/bot/setup.bash >&2 && exec python3 -u -c "$1" "$2"',
        "desktop",
        source,
        json.dumps(spec),
    ]
    r.profile = "desktop"
    r.topics = spec["streams"]
    r.N = len(r.topics)
    r.root = root.resolve()
    r.root.mkdir(mode=0o700, parents=True, exist_ok=True)
    r.recent = [collections.deque() for _ in r.topics]
    r.watch_indices = tuple(range(r.N))
    r.arm_ids = ()
    r.joints = {}
    r.min_camera_hz = spec["threshold"]
    r.stream = lambda: launch(cmd)
    for meta in replay.records(r.root,"*"):
        if json.loads(meta.read_text()).get("profile") != "desktop":
            raise ValueError("Use a dedicated desktop data directory")


def render_page(url, resume_key=""):
    page = (WEB / ("desktop.html" if url == "/" else "replay.html")).read_text()
    if url == "/replay":
        with r.mutex:
            owned = bool(r.teaching_owned and r.capture_task)
        page = page.replace('id="back"', f'id="back" data-resume="{resume_key}" data-owned="{int(owned)}"')
        page = (
            page.replace("__REPLAY_BROWSER_MS__", BROWSER_MS_JSON)
            .replace("__MAX_GAP_MS__", str(LIMITS.trajectory.max_gap_ms))
            .replace("Quanta · 数据回放", "桌面双臂 · 数据回放")
            .replace("请先结束遥操作、对齐起点并确认路径安全。点击真机复现会驱动双臂和夹爪，", "真机复现将先执行原厂回零，主从臂及夹爪均可能运动，随后从首帧跟踪。请清空运动范围，")
            .replace("未做碰撞仿真，", "运动中断会请求原厂急停。碰撞检查仅覆盖已建模物体，")
        )
    return page.replace("__TOKEN__", TOKEN)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def local(self):
        port = self.server.server_port
        return self.headers.get("Host") in (
            "127.0.0.1:" + str(port),
            "localhost:" + str(port),
        )

    def reply(self, data, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header(
            "Set-Cookie",
            "review=" + TOKEN + "; HttpOnly; SameSite=Strict; Path=/review/",
        )
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if not self.local():
            return self.send_error(403)
        if self.path == "/datasets":
            page = (WEB / "datasets.html").read_text().replace("__TOKEN__", TOKEN)
            return self.reply(page.encode(), "text/html")
        if self.path == "/replay":
            with r.mutex:
                recording = bool(r.db or getattr(r, "teaching_stage", ""))
            if recording:
                self.send_response(303)
                self.send_header("Location", "/")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                return
        if self.path in ("/", "/replay"):
            return self.reply(
                render_page(self.path, self.server.motion.resume_key).encode(),
                "text/html",
            )
        route = replay.route(self.path)
        cookie = SimpleCookie(self.headers.get("Cookie", ""))
        if (
            not route
            or "review" not in cookie
            or not secrets.compare_digest(cookie["review"].value, TOKEN)
        ):
            return self.send_error(403)
        if route[2] == "data":
            self.server.motion.preview(r, route[1])
        replay.read_response(
            self,
            r.root,
            route,
            lambda: bool(r.db) or r.stopping.is_set() or r.reproduction.active,
        )

    def do_POST(self):
        if (
            not self.local()
            or self.path not in ("/api", "/dataset-api")
            or self.headers.get("Origin") != "http://" + self.headers["Host"]
            or self.headers.get("X-Key") != TOKEN
        ):
            return self.send_error(403)
        try:
            n = int(self.headers["Content-Length"])
            if not 0 < n <= (2**21 if self.path == "/dataset-api" else 4096):
                raise ValueError("Invalid request size")
            body = json.loads(self.rfile.read(n))
            if self.path == "/dataset-api":
                data = self.server.datasets.handle(body)
            elif body["cmd"] == "set_raw":
                with r.mutex:
                    if type(body.get("enabled")) is not bool:
                        raise ValueError("请指定是否保留原始数据")
                    if r.db or r.teaching_stage or self.server.motion.active or self.server.motion.checking:
                        raise ValueError("请在录制和复现结束后修改")
                    r.keep_raw_data = body["enabled"]
                    data = r.request({"cmd":"status"})
            elif body["cmd"] in ("teach_record","teach_end","teach_return","teach_home"):
                result = change(r, self.server.motion, self.server.cfg, self.server.tools, body)
                data = dict(r.request({"cmd":"status"}), **result)
            elif body["cmd"] in ACTIONS:
                data = self.server.motion.handle(body, r)
                if body["cmd"] == "physical_hold" and r.capture_task:
                    r.last_seen = time.monotonic()
                data["resume_key"] = self.server.motion.resume_key
            elif body["cmd"] == "review_status":
                with r.mutex:
                    # A stale review tab must never keep an unattended recording alive.
                    if r.db:
                        data = dict(recording=True)
                    else:
                        if r.capture_task:
                            r.request({"cmd": "status"})
                        data = dict(recording=False, resume_key=self.server.motion.resume_key)
            elif body["cmd"] in COMMANDS:
                if body["cmd"] != "status" and getattr(r, "teaching_stage", ""):
                    raise ValueError("正在切换示教状态")
                data = r.request(body)
                data["stage"] = getattr(r, "teaching_stage", "")
            else:
                return self.send_error(403)
            if self.path == "/api" and "capture_task" in data:
                data["keep_raw_data"] = r.keep_raw_data
        except Exception as e:
            data = {"error": str(e) or "Request failed"}
        self.reply(json.dumps(data).encode(), "application/json")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=Path("desktop.local.json"))
    parser.add_argument(
        "--data", type=Path, default=Path.home() / "xsquare_desktop_data"
    )
    parser.add_argument("--port", type=int, default=18125)
    parser.add_argument("--keep-raw-data", action="store_true", help="同时保留对齐前的传感器 CSV 和原始 JPEG 流")
    parser.add_argument("--check", action="store_true")
    a = parser.parse_args()
    cfg = json.loads(a.config.read_text())
    print(f"Replay config={CONFIG_PATH} initial_rad={LIMITS.tracking.initial_rad} "
          f"moving_rad={LIMITS.tracking.moving_rad} "
          f"adjacent_target_rad={LIMITS.trajectory.adjacent_target_rad}", flush=True)
    r.keep_raw_data = a.keep_raw_data
    configure(cfg, a.data)
    if a.check:
        try:
            for _ in range(10):
                d = r.request({"cmd": "status"})
                if d["problem"]:
                    raise RuntimeError(d["problem"])
                if not d["issues"]:
                    break
                time.sleep(1)
            print(json.dumps(dict(zip(d["stream_names"], d["hz"])), indent=2))
            if d["issues"]:
                raise SystemExit("Check failed: " + ", ".join(d["issues"]))
        finally:
            r.stopping.set()
        return
    with ThreadingHTTPServer(("127.0.0.1", a.port), Handler) as http:
        http.cfg = cfg
        http.datasets = DatasetJobs(r.root)
        http.tools = TeachClient(container(cfg))
        http.motion = DesktopSession(device_sn=cfg.get("device_sn"))
        http.motion.teach_client = http.tools
        r.reproduction = http.motion
        r.restore()
        r.resume()
        threading.Thread(target=http.tools.warm, daemon=True).start()

        def stop(*args):
            r.stopping.set()
            threading.Thread(target=http.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, stop)
        print(f"http://127.0.0.1:{http.server_port}/", flush=True)
        try:
            http.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            r.stopping.set()
            with r.mutex:
                if r.db:
                    r.finish("服务退出，自动保存")
            if http.motion.thread:
                http.motion.cancelled.set()
                http.motion.thread.join()
            http.motion.discard_checks()
            http.tools.close()
            r.worker.shutdown(wait=True)
            if r.running:
                time.sleep(0.8)


if __name__ == "__main__":
    main()
