import subprocess, select, re, signal
from topics import canonical
from concurrent.futures import ThreadPoolExecutor
from export_episode import HEADER, convert, queued, atomic_json, FFMPEG

import time, threading, struct, shutil, json, math, collections, ssl, secrets, os, traceback
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from topics import topics
from runstream import stream, close_stream
from replay_session import Session, fixed
from control_lease import Lease, stationary

control_lease = Lease()

reproduction = Session()

root = Path.home() / "quanta_data"
stopping = threading.Event()
mutex = threading.RLock()
N = len(topics)
profile = "wheeled"
watch_indices = (0, 1, 2, 3, 4, 5, 6, 14)
min_camera_hz = 27
reference = None
posture = {}
arm_ids = (6, 9, 14, 17)
joints = {i: collections.deque() for i in (*arm_ids, 3, 4, 5, 7, 15)}


def home_reason():
    for i in arm_ids:
        h = joints[i]
        if not h or time.monotonic() - h[-1][0] > 0.15 or h[-1][0] - h[0][0] < 0.25:
            return "等待主从臂新数据"
        if any(abs(v) > math.radians(2.5) for _, a in h for v in a):
            return topics[i][0] + " 关节尚未回零"
        if any(max(v) - min(v) > math.radians(0.25) for v in zip(*(a for _, a in h))):
            return "双臂尚未静止"
    return ""


def vendor_home():
    cp = subprocess.run(
        [
            "docker",
            "exec",
            "ex001-sdk_server-1",
            "bash",
            "-c",
            'source setup.bash >&2 && python3 -c "$1"',
            "verify",
            Path("homecheck.py").read_text(),
        ],
        capture_output=True,
        timeout=7,
    )
    if cp.returncode or b"HOME_OK" not in cp.stdout:
        raise ValueError("机器人未确认回零，未录制")


def storage_check():
    if not root.is_dir() or not os.access(root, os.W_OK):
        raise ValueError("录制目录不可写")
    if len(pending) >= 4:
        raise ValueError("后台已有4条待处理，请等待转换")
    if free() < 5:
        raise ValueError("剩余空间不足5 GiB")
    if not os.access(FFMPEG, os.X_OK):
        raise RuntimeError("找不到 FFmpeg")


def prepare():
    storage_check()
    global reference
    if not os.access(FFMPEG, os.X_OK):
        raise ValueError("找不到视频编码器")
    if db:
        raise ValueError("正在录制")
    bad = [x for x in checks() if not x.startswith("master_")]
    if bad or (profile == "wheeled" and len(posture) != 3):
        raise ValueError("、".join(bad) or "等待姿态")
    if not reference:
        reference = posture.copy()


recent = [collections.deque() for _ in topics]
db = None
last_seen = 0
running = False
problem = ""
result = {}
batch = ""


def free():
    return round(shutil.disk_usage(root).free / 2**30, 1)


def rates():
    t = time.monotonic()
    return [
        round((len(a) - 1) / (a[-1] - a[0]), 1)
        if len(a) > 1 and t - a[-1] < 0.65 and a[-1] - a[0] >= 0.35 and a[-1] > a[0]
        else 0
        for a in recent
    ]


def offsets():
    if profile == "desktop" or not reference or len(posture) < 3:
        return []
    h, l, b = [posture[k] for k in (3, 4, 5)]
    alerts = []
    if math.dist(b[:2], reference[5][:2]) > 0.01 or abs(
        math.remainder(b[2] - reference[5][2], 2 * math.pi)
    ) > math.radians(1):
        alerts.append("底盘偏移")
    if abs(l[0] - reference[4][0]) > 0.005:
        alerts.append("升降偏移")
    if any(abs(x - y) > math.radians(1) for x, y in zip(h, reference[3])):
        alerts.append("头部偏移")
    return alerts


def checks():
    hz = rates()
    return (
        offsets()
        + [topics[i][0] + " 无数据" for i, v in enumerate(hz) if v == 0]
        + [topics[i][0] + "帧率低" for i in range(3) if 0 < hz[i] < min_camera_hz]
        + (["空间不足"] if free() < 5 else [])
    )


worker = ThreadPoolExecutor(max_workers=1)
pending = set()
failures = {}


def export_job(tmp, dest):
    global result
    try:
        meta = canonical(json.loads((tmp / "episode.json").read_text()))
        if meta["state"] == "recording":
            meta = recovered(tmp, meta)
        meta["capture_id"] = tmp.name
        convert(queued(tmp / "samples.tmp", meta.get("recovered", False)), meta, dest)
        with mutex:
            failures.pop(str(tmp), None)
            if dest.parent.name == batch and (
                not result or result["path"] <= str(dest)
            ):
                result = json.loads((dest / "episode.json").read_text())
                result = {
                    k: result[k]
                    for k in ("path", "task", "seconds", "warnings", "stats", "state")
                }
            shutil.rmtree(tmp)
    except Exception as e:
        traceback.print_exc()
        with mutex:
            failures[str(tmp)] = str(e)
    finally:
        with mutex:
            pending.discard(tmp)


def enqueue(tmp, dest):
    pending.add(tmp)
    worker.submit(export_job, tmp, dest)


def recovered(tmp, meta):
    # Only whole, length-delimited samples survive an interrupted final write.
    st = {k: dict(count=0, first_ns=0, last_ns=0, max_gap_ms=0) for k, *_ in topics}
    t0 = t1 = None
    for i, t, recv, _ in queued(tmp / "samples.tmp", True):
        v = st[topics[i][0]]
        if v["count"]:
            v["max_gap_ms"] = max(v["max_gap_ms"], round((t - v["last_ns"]) / 1e6, 3))
        else:
            v["first_ns"] = t
        v["last_ns"] = t
        v["count"] += 1
        if t0 is None:
            t0 = recv
        t1 = recv
    if t0 is None:
        raise ValueError("异常中断，无完整样本")
    dur = max(0.001, (t1 - t0) / 1e9)
    warnings = ["异常中断，仅恢复完整样本，请人工复核"]
    for k, v in st.items():
        v["hz"] = round(v["count"] / dur, 2)
        if not v["count"]:
            warnings.append(k + " 无数据")
    m = dict(
        meta,
        state="exporting",
        recovered=True,
        warnings=warnings,
        seconds=round(dur, 3),
        stats=st,
    )
    atomic_json(tmp / "episode.json", m)
    return m


def resume():
    with mutex:
        for f in sorted(root.glob("20??????_??????_????/.pending-*/episode.json")):
            tmp = f.parent
            if tmp.is_symlink() or tmp.parent.is_symlink():
                continue
            if tmp in pending or (db and tmp == folder):
                continue
            try:
                meta = json.loads(f.read_text())
                if not re.fullmatch("episode_[0-9]{6,}", meta["name"]):
                    raise ValueError("Invalid episode")
                dest = tmp.parent / meta["name"]
                if dest.exists():
                    if (
                        json.loads((dest / "episode.json").read_text()).get(
                            "capture_id"
                        )
                        == tmp.name
                    ):
                        shutil.rmtree(tmp)
                        failures.pop(str(tmp), None)
                        continue
                    raise ValueError("目标目录已存在，保留待查数据")
                if meta["state"] not in ("exporting", "recording"):
                    raise ValueError("未知状态")
                partial = dest.with_name(".build-" + dest.name)
                if partial.exists():
                    if not (tmp / "samples.tmp").is_file():
                        raise ValueError("缺少临时数据")
                    partial.rename(
                        tmp.parent / (".interrupted-" + secrets.token_hex(8))
                    )
                failures.pop(str(tmp), None)
                enqueue(tmp, dest)
            except Exception as e:
                failures[str(tmp)] = str(e)


def begin(task):
    global db, start, folder, counts, first, prev, gaps, alerts, reference, batch, label
    storage_check()
    if db or not task or len(task) > 160:
        raise ValueError("请检查任务名或当前录制状态")
    bad = checks()
    if bad or (profile == "wheeled" and len(posture) != 3):
        raise ValueError("、".join(bad) or "等待姿态")
    if not reference:
        reference = posture.copy()
    if not batch:
        batch = time.strftime("%Y%m%d_%H%M%S") + "_" + secrets.token_hex(2)
    remember()
    if not os.access(FFMPEG, os.X_OK):
        raise RuntimeError("FFmpeg unavailable")
    global final, start_ns
    base = root / batch
    base.mkdir(exist_ok=True, mode=0o700)
    number = time.time_ns()
    folder = base / (".pending-" + str(number) + "-" + secrets.token_hex(5))
    seqfile = base / ".counter"
    seq = max(
        [0] + [int(x.name[8:]) for x in base.glob("episode_*") if x.name[8:].isdigit()]
    )
    if seqfile.exists() and seqfile.read_text().strip().isdigit():
        seq = max(seq, int(seqfile.read_text()))
    while True:
        seq += 1
        final = base / f"episode_{seq:06d}"
        if (
            not final.exists()
            and not (root / ".excluded" / batch / final.name).exists()
        ):
            break
    atomic_json(seqfile, seq)
    folder.mkdir(mode=0o700)
    label = task
    counts = [0] * N
    first = [0] * N
    prev = [0] * N
    gaps = [0] * N
    alerts = set()
    atomic_json(
        folder / "episode.json",
        dict(
            task=task,
            topics=topics,
            profile=profile,
            reference=reference,
            state="recording",
            name=final.name,
        ),
    )
    db = (folder / "samples.tmp").open("xb", buffering=1024 * 1024)
    if control_lease.mode == "capture":
        control_lease.renew("capture", 24 * 3600)
    start_ns = time.time_ns()
    start = time.monotonic()


def finish(reason=""):
    global db
    if not db:
        raise ValueError("当前未录制")
    dur = time.monotonic() - start
    if control_lease.mode == "capture":
        control_lease.renew("capture", 60)
    conn, db = db, None
    try:
        with conn:
            conn.flush()
            os.fsync(conn.fileno())
    except OSError as e:
        failures[str(folder)] = str(e)
        raise
    if not sum(counts):
        failures[str(folder)] = "没有有效样本，未计入正式记录"
        return
    if reason:
        alerts.add(reason)
    stats = {}
    for i, (k, *_) in enumerate(topics):
        hz = round(counts[i] / max(0.001, dur), 2)
        stats[k] = dict(
            count=counts[i],
            hz=hz,
            max_gap_ms=round(gaps[i] / 1e6, 2),
            first_ns=first[i],
            last_ns=prev[i],
        )
        if i < 3 and (hz < min_camera_hz or gaps[i] > 100000000):
            alerts.add(k + "帧率或间隔异常")
        if not counts[i] or (k.startswith("master") and gaps[i] > 200000000):
            alerts.add(k + " 数据缺失")
    meta = dict(
        name=final.name,
        task=label,
        topics=topics,
        profile=profile,
        reference=reference,
        seconds=round(dur, 3),
        warnings=sorted(alerts),
        stats=stats,
        state="exporting",
    )
    try:
        atomic_json(folder / "episode.json", meta)
    except OSError as e:
        failures[str(folder)] = str(e)
        raise
    enqueue(folder, final)


def discard(episode):
    global db
    if (
        not db
        or not episode
        or episode != folder.name
        or folder.parent != root / batch
        or folder.is_symlink()
    ):
        raise ValueError("录制已改变，未放弃任何数据")
    if control_lease.mode == "capture":
        control_lease.renew("capture", 60)
    conn, db = db, None
    conn.close()
    for name in ("samples.tmp", "episode.json"):
        (folder / name).unlink(missing_ok=True)
    folder.rmdir()


def exclude(episode):
    global result
    if (
        db
        or pending
        or not result
        or batch + "/" + Path(result["path"]).name != episode
    ):
        raise ValueError("最近保存记录已变化")
    src = Path(result["path"])
    if (
        src.parent != root / batch
        or src.is_symlink()
        or not src.name.startswith("episode_")
    ):
        raise ValueError("无法移出此记录")
    dest = root / ".excluded" / batch
    dest.mkdir(mode=0o700, parents=True, exist_ok=True)
    if (dest / src.name).exists():
        raise ValueError("同名记录已存在")
    src.rename(dest / src.name)
    refresh_last()


def refresh_last():
    global result
    result = {}
    if not batch:
        return
    for path in sorted((root / batch).glob("episode_*/episode.json"), reverse=True):
        try:
            m = canonical(json.loads(path.read_text()))
            if m.get("state") != "saved":
                continue
            result = {
                k: m[k] for k in ("task", "seconds", "warnings", "stats", "state")
            }
            result["path"] = str(path.parent)
            return
        except (ValueError, KeyError, TypeError, OSError):
            continue


def remember():
    atomic_json(root / ".current.json", dict(batch=batch, reference=reference))


def restore():
    global batch, reference
    state = root / ".current.json"
    if state.exists():
        saved = json.loads(state.read_text())
        if not saved["batch"]:
            batch = ""
            reference = None
            refresh_last()
            return
        if not re.fullmatch("20[0-9]{6}_[0-9]{6}_[0-9a-f]{4}", saved["batch"]):
            raise ValueError("Invalid batch")
        batch = saved["batch"]
        reference = {int(k): v for k, v in saved["reference"].items()}
    else:
        for path in sorted(
            root.glob("20??????_??????_????/*/episode.json"), reverse=True
        ):
            try:
                m = json.loads(path.read_text())
                ref = {int(k): v for k, v in m["reference"].items()}
                if profile == "wheeled" and set(ref) != {3, 4, 5}:
                    continue
                reference = ref
                batch = path.parent.parent.name
                remember()
                break
            except (ValueError, KeyError, TypeError, OSError):
                continue
    refresh_last()


def packets(pipe):
    # Dead publishers must not block the offline and capture watchdog.
    fd = pipe.fileno()
    buf = bytearray()
    last = time.monotonic()
    while not stopping.is_set():
        if not select.select([fd], [], [], 0.25)[0]:
            if time.monotonic() - last > (1.5 if db else 10):
                raise TimeoutError("所有采集流中断")
            continue
        block = os.read(fd, 262144)
        if not block:
            raise EOFError("ROS 采集进程退出")
        buf.extend(block)
        pos = 0
        while len(buf) - pos >= 25:
            i, ts, recv, x, n = struct.unpack_from("<BQQII", buf, pos)
            if i >= N or n > 16000000 or x > 64 or n < 12:
                raise ValueError("采集帧格式异常")
            end = pos + 25 + x + n
            if end > len(buf):
                break
            last = time.monotonic()
            yield (
                i,
                ts,
                recv,
                x,
                n,
                bytes(buf[pos + 25 : pos + 25 + x]),
                bytes(buf[pos + 25 + x : end]),
            )
            pos = end
        if pos:
            del buf[:pos]


def reader():
    global running, problem
    p = None
    try:
        p = stream()
        commit = time.monotonic()
        for i, ts, recv, x, n, aux, raw in packets(p.stdout):
            now = time.monotonic()
            with mutex:
                if (
                    stopping.is_set()
                    or not db
                    and now - last_seen > (48 if reproduction.ticket else 20)
                ):
                    break
                if time.time_ns() - recv > 1000000000:
                    raise TimeoutError("采集接收积压超过1秒")
                a = recent[i]
                a.append(now)
                while a and now - a[0] > 2:
                    a.popleft()
                if x:
                    vals = struct.unpack("<" + "d" * (x // 8), aux)
                    if len(vals) != {3: 2, 4: 1, 5: 3, 7: 1, 15: 1}.get(
                        i, 6
                    ) or not all(map(math.isfinite, vals)):
                        raise ValueError("姿态无效")
                    if i in joints:
                        h = joints[i]
                        if h and now - h[-1][0] > 0.12:
                            h.clear()
                        h.append((now, vals))
                        while h and now - h[0][0] > 0.36:
                            h.popleft()
                    if i in (3, 4, 5):
                        posture[i] = vals
                if db:
                    if recv < start_ns:
                        continue
                    if x and i not in arm_ids:
                        alerts.update(offsets())
                    if (
                        i in arm_ids
                        and not counts[i]
                        and any(abs(v) > math.radians(2.5) for v in vals)
                    ):
                        finish("首帧关节偏离零位，数据无效")
                        continue
                    if counts[i]:
                        gaps[i] = max(gaps[i], ts - prev[i])
                    else:
                        first[i] = ts
                    prev[i] = ts
                    counts[i] += 1
                    db.write(HEADER.pack(i, ts, recv, len(raw)))
                    db.write(raw)
                    if now - commit > 0.5:
                        db.flush()
                        commit = now
                        alerts.update(v for v in checks() if "帧率低" not in v)
                        if free() < 4:
                            finish("磁盘剩余不足4 GiB")
                        elif now - last_seen > 30:
                            finish("控制页离线超过30秒，自动保存")
                        elif any(
                            not recent[j] or now - recent[j][-1] > 1
                            for j in watch_indices
                        ):
                            finish("必要数据流中断，自动保存")
                        elif any(
                            not recent[j] or now - recent[j][-1] > 1
                            for j in range(N)
                            if topics[j][0].startswith("master")
                        ):
                            finish("主臂数据中断，自动保存")
    except Exception as e:
        traceback.print_exc()
        with mutex:
            problem = str(e) or "采集连接中断"
            if db:
                finish(problem)
    finally:
        if p:
            close_stream(p)
        with mutex:
            running = False
            for a in recent:
                a.clear()
            posture.clear()
            for h in joints.values():
                h.clear()


def motion_ready(ref, first):
    if stopping.is_set() or db or pending or not running:
        raise ValueError("录制、导出或传感器状态不允许复现")
    fixed(ref, posture, joints, recent, first, time.monotonic())


def request(body):
    global running, last_seen, problem, reference, batch, result, reproduction
    if profile == "desktop" and body["cmd"] not in (
        "status",
        "save",
        "discard",
        "reset",
        "retry",
        "exclude",
        "desktop_record",
    ):
        raise ValueError("桌面采集模式不允许机器人控制操作")
    if body["cmd"] == "take_lock":
        with mutex:
            if (
                db
                or pending
                or stopping.is_set()
                or reproduction.active
                or not stationary(joints, time.monotonic())
            ):
                raise ValueError("设备忙或尚未静止")
            reproduction.ticket = ""
        control_lease.acquire()
    if body["cmd"] == "physical_check":
        with mutex:
            if db or pending or reproduction.active:
                raise ValueError("录制、导出或复现中")
            reproduction.ticket = ""
        request({"cmd": "status"})
        candidate = Session()

        def preflight(ref, first):
            end = time.monotonic() + 3.5
            while True:
                with mutex:
                    if db or pending or reproduction.active:
                        raise ValueError("设备忙")
                    if len(posture) == 3 and all(
                        joints[i] and time.monotonic() - joints[i][0][0] > 0.25
                        for i in (6, 14)
                    ):
                        break
                if time.monotonic() > end:
                    break
                time.sleep(0.04)
            with mutex:
                motion_ready(ref, first)

        reply = candidate.check(root, body["id"], preflight)
        with mutex:
            if db or pending or reproduction.active or stopping.is_set():
                raise ValueError("设备状态已变化")
            reproduction = candidate
        return reply
    if body["cmd"] == "record":
        vendor_home()
    with mutex:
        if stopping.is_set():
            raise ValueError("服务正在退出")
        last_seen = time.monotonic()
        if not running:
            running = True
            problem = ""
            threading.Thread(target=reader, daemon=True).start()
        cmd = body["cmd"]
        if cmd.startswith("take_"):
            if db or reproduction.active or pending:
                raise ValueError("录制、导出或复现中")
            if cmd == "take_release":
                control_lease.release()
            elif cmd in ("take_replay", "take_capture"):
                if control_lease.mode != "pending" or not stationary(
                    joints, time.monotonic()
                ):
                    raise ValueError("未确认静止或锁已过期")
                control_lease.renew(cmd[5:], 60)
            elif cmd not in ("take_wait", "take_lock"):
                raise ValueError("接管指令无效")
        if cmd in (
            "physical_start",
            "physical_hold",
            "physical_stop",
        ):
            response = reproduction.command(cmd[9:], body, root, motion_ready, mutex)
            if cmd == "physical_start" and response.get("active"):
                control_lease.release()
            return response
        if (
            reproduction.active or getattr(reproduction, "checking", False)
        ) and cmd != "status":
            raise ValueError("真机复现任务未结束")
        if cmd not in ("status", "retry"):
            reproduction.ticket = ""
        if cmd == "desktop_record" and profile == "desktop":
            begin(body["task"].strip())
        elif cmd == "prepare":
            prepare()
            if control_lease.mode == "capture":
                control_lease.renew("capture", 150)
        elif cmd == "record":
            if not reference or home_reason():
                raise ValueError(home_reason() or "请先执行回零")
            begin(body["task"].strip())
        elif cmd in ("save", "interrupt"):
            if not db or body.get("episode") != folder.name:
                raise ValueError("录制已变化，未操作")
            finish("主臂未就绪，自动结束" if cmd == "interrupt" else "")
        elif cmd == "discard":
            discard(body.get("episode"))
        elif cmd == "exclude":
            exclude(body.get("episode"))
        elif cmd == "retry" and not db and not pending:
            if free() < 5:
                raise ValueError("剩余空间不足5 GiB")
            resume()
        elif cmd == "reset" and not db and not pending:
            reference = None
            batch = ""
            result = {}
            remember()
        elif cmd != "status" and not cmd.startswith("take_"):
            raise ValueError("操作无效")
        return dict(
            stationary=stationary(joints, time.monotonic()),
            reservation=control_lease.mode,
            remaining=max(
                0, math.ceil(getattr(control_lease, "until", 0) - time.monotonic())
            )
            if control_lease.mode
            else 0,
            physical=reproduction.active or getattr(reproduction, "checking", False),
            batch=batch,
            exporting=len(pending),
            exportErrors=failures.copy(),
            episode=folder.name if db else "",
            profile=profile,
            stream_names=[s[0] for s in topics],
            home=home_reason(),
            active=bool(db),
            seconds=round(time.monotonic() - start, 1) if db else 0,
            task=label if db else "",
            hz=rates(),
            free=free(),
            issues=checks(),
            alerts=sorted(alerts) if db else [],
            problem=problem,
            last=result,
            ref=bool(reference),
            count=len(list((root / batch).glob("episode_*/episode.json")))
            if batch
            else 0,
        )


class API(BaseHTTPRequestHandler):
    def do_GET(self):
        from replay import serve

        serve(
            self,
            root,
            key,
            lambda: db is not None or reproduction.active or stopping.is_set(),
        )

    def log_message(self, *a):
        pass

    def do_POST(self):
        if self.path != "/api" or not secrets.compare_digest(
            self.headers.get("Authorization", ""), key
        ):
            return self.send_error(403)
        try:
            reply = request(
                json.loads(
                    self.rfile.read(min(2048, int(self.headers["Content-Length"])))
                )
            )
        except Exception as e:
            reply = {"error": str(e)}
        data = json.dumps(reply).encode()
        self.send_response(200)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


if __name__ == "__main__":
    from site_config import wheeled

    site = wheeled()
    root.mkdir(mode=0o700, exist_ok=True)
    key = Path("secret").read_text().strip()
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain("robot.crt", "robot.key")

    class Server(ThreadingHTTPServer):
        def verify_request(self, s, addr):
            return addr[0] in (site["leader_ip"], site["robot_ip"])

        def finish_request(self, s, addr):
            s.settimeout(5)
            with ctx.wrap_socket(s, server_side=True) as tls:
                super().finish_request(tls, addr)

    with Server((site["robot_ip"], 18126), API) as server:
        restore()
        resume()

        def stop(sig, frame):
            if stopping.is_set():
                return
            stopping.set()
            threading.Thread(target=server.shutdown, daemon=True).start()

        signal.signal(signal.SIGTERM, stop)
        signal.signal(signal.SIGINT, stop)
        try:
            server.serve_forever()
        finally:
            with mutex:
                if db:
                    finish("服务停止，自动保存")
            worker.shutdown(wait=True)
