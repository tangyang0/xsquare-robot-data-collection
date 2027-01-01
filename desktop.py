"""Desktop edition. Local web recorder and player. Desktop motion is opt-in."""

import argparse, collections, json, os, re, secrets, signal, socket, subprocess, threading, time
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from http.cookies import SimpleCookie
import robot as r
import replay
from desktop_motion import ACTIONS, install
from runstream import launch

HERE = Path(__file__).resolve().parent
TOKEN = secrets.token_urlsafe(32)
COMMANDS = {"status", "desktop_record", "save", "discard", "exclude", "reset", "retry"}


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
                streams.append((name, path, "JointState"))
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
    source = (HERE / "desktop_reader.py").read_text()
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
    for meta in r.root.glob("20??????_??????_????/*/episode.json"):
        if json.loads(meta.read_text()).get("profile") != "desktop":
            raise ValueError("Use a dedicated desktop data directory")


def render_page(url, motion):
    page = (HERE / ("desktop.html" if url == "/" else "replay.html")).read_text()
    if url == "/replay":
        if not motion:
            page = page.replace(
                'id="physical"', 'id="physical" hidden disabled style="display:none"'
            )
        page = (
            page.replace(
                "视频回放不驱动设备",
                "桌面双臂 · 真机复现已启用" if motion else "桌面双臂 · 只读回放",
            )
            .replace("Quanta · 数据回放", "Desktop · 数据回放")
            .replace("未做碰撞仿真，", "工位检查仅覆盖已建模物体，")
            .replace("动作复现 · 离线预检", "桌面动作复现")
        )
    elif motion:
        page = page.replace("只读采集", "采集 · 复现已启用").replace(
            "录制不会接管、回零或改变姿态。",
            "录制不会接管。回放页可申请实机控制，执行前请清空工作区。",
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
        if self.path in ("/", "/replay"):
            return self.reply(
                render_page(self.path, self.server.motion is not None).encode(),
                "text/html",
            )
        route = replay.ROUTE.fullmatch(self.path)
        cookie = SimpleCookie(self.headers.get("Cookie", ""))
        if (
            not route
            or "review" not in cookie
            or not secrets.compare_digest(cookie["review"].value, TOKEN)
        ):
            return self.send_error(403)
        replay.read_response(
            self,
            r.root,
            route,
            lambda: r.db is not None or r.stopping.is_set() or r.reproduction.active,
        )

    def do_POST(self):
        if (
            not self.local()
            or self.path != "/api"
            or self.headers.get("Origin") != "http://" + self.headers["Host"]
            or self.headers.get("X-Key") != TOKEN
        ):
            return self.send_error(403)
        try:
            n = int(self.headers["Content-Length"])
            if not 0 < n <= 4096:
                raise ValueError("Invalid request size")
            body = json.loads(self.rfile.read(n))
            if body["cmd"] in ACTIONS and self.server.motion is not None:
                data = self.server.motion.handle(body, r)
            elif body["cmd"] in COMMANDS:
                data = r.request(body)
            else:
                return self.send_error(403)
        except Exception as e:
            data = {"error": str(e) or "Request failed"}
        self.reply(json.dumps(data).encode(), "application/json")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=Path("desktop.local.json"))
    parser.add_argument(
        "--data", type=Path, default=Path.home() / "xsquare_desktop_data"
    )
    parser.add_argument("--port", type=int, default=18127)
    parser.add_argument("--check", action="store_true")
    parser.add_argument(
        "--motion-console",
        type=Path,
        help="Opt in to physical replay using a trusted local xsquare-robot-console checkout",
    )
    a = parser.parse_args()
    cfg = json.loads(a.config.read_text())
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
        http.motion = install(a.motion_console) if a.motion_console else None
        if http.motion is not None:
            r.reproduction = http.motion
        r.restore()
        r.resume()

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
            if http.motion and http.motion.thread:
                http.motion.cancelled.set()
                http.motion.thread.join()
            r.worker.shutdown(wait=True)
            if r.running:
                time.sleep(0.8)


if __name__ == "__main__":
    main()
