import subprocess, select, re, signal
from xsquare_data.recording.workers import CaptureWriter, export
from xsquare_data.recording.ownership import claim
from xsquare_data.recording.topics import canonical
from concurrent.futures import ThreadPoolExecutor
from xsquare_data.recording.export_episode import (
    HEADER,
    queued,
    atomic_json,
    FFMPEG,
)

import time, threading, struct, shutil, json, math, collections, ssl, secrets, os, traceback
from pathlib import Path
from xsquare_data.paths import ROS
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from xsquare_data.recording.topics import topics
from xsquare_data.recording.runstream import stream, close_stream
from xsquare_data.playback.replay_limits import LIMITS
from xsquare_data.playback.replay_session import Session, fixed
from xsquare_data.recording.layout import daily_batch, directory, next_index, records
from xsquare_data.wheeled.stationary import stationary

keep_raw_data = False
reproduction = Session()
capture_lock = None
preparing = ""
prepare_timer = None


def clear_preparation():
    global preparing, prepare_timer
    if prepare_timer is not None:
        prepare_timer.cancel()
    preparing, prepare_timer = "", None


def release_capture():
    global capture_lock
    clear_preparation()
    if capture_lock is not None:
        capture_lock.close()
        capture_lock = None


def cancel_preparation(attempt):
    with mutex:
        if preparing and attempt == preparing and not db:
            release_capture()


def reserve_capture(attempt):
    """Coordinate the two wheeled hosts before the first homing command."""
    global capture_lock, preparing, prepare_timer
    if capture_lock is not None or db:
        raise ValueError("已有录制或示教准备任务")
    if not isinstance(attempt, str) or not re.fullmatch("[0-9a-f]{32}", attempt):
        raise ValueError("请更新主臂机后重新开始")
    capture_lock = claim()
    try:
        prepare()
        preparing = attempt
        # A disconnected leader must not leave the robot reserved indefinitely.
        prepare_timer = threading.Timer(150, cancel_preparation, args=(attempt,))
        prepare_timer.daemon = True
        prepare_timer.start()
    except BaseException:
        release_capture()
        raise


def require_preparation(attempt):
    if not preparing or preparing != attempt or capture_lock is None or db:
        raise ValueError("本轮示教准备已失效，未录制")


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
            (ROS / "homecheck.py").read_text(),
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
teaching_stage = ""
capture_task = ""
teaching_owned = False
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
pending_targets = {}
final = None
failures = {}


def export_job(tmp, dest):
    global result
    try:
        meta = canonical(json.loads((tmp / "episode.json").read_text()))
        if meta["state"] == "recording":
            meta = recovered(tmp, meta)
        meta["capture_id"] = tmp.name
        export(tmp, dest, meta)
        with mutex:
            failures.pop(str(tmp), None)
            if dest.parent == root / batch and (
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
            pending_targets.pop(tmp, None)


def enqueue(tmp, dest):
    pending.add(tmp)
    pending_targets[tmp] = dest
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
        for f in sorted(records(root, ".pending-*")):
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


def next_number(task):
    return next_index(root,daily_batch(task))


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
    global result
    current = daily_batch(task)
    if not os.access(FFMPEG, os.X_OK):
        raise RuntimeError("FFmpeg unavailable")
    global final, start_ns
    base = directory(root,current,create=True)
    marker=base / ".task.json"
    if marker.is_symlink() or (marker.exists() and json.loads(marker.read_text()) != task):
        raise ValueError("任务目录冲突，未覆盖任何数据")
    seq = next_index(root,current)
    if batch != current:
        batch = current
        refresh_last()
    atomic_json(base / ".task.json", task)
    final = base / f"episode_{seq:06d}"
    if final.exists() or final.is_symlink():
        raise ValueError("任务编号冲突，未覆盖已有记录")
    remember()
    folder = base / (".pending-" + str(time.time_ns()) + "-" + secrets.token_hex(5))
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
            keep_raw_data=keep_raw_data,
            state="recording",
            task_number=seq,
            name=final.name,
        ),
    )
    db = CaptureWriter(folder / "samples.tmp")
    start_ns = time.time_ns()
    start = time.monotonic()


def finish(reason=""):
    global db
    if not db:
        raise ValueError("当前未录制")
    dur = time.monotonic() - start
    conn, db = db, None
    release_capture()
    try:
        conn.close()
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
        task_number=int(final.name[8:]),
        task=label,
        topics=topics,
        profile=profile,
        reference=reference,
        seconds=round(dur, 3),
        warnings=sorted(alerts),
        stats=stats,
        keep_raw_data=keep_raw_data,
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
    conn, db = db, None
    release_capture()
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
    hidden = root / ".excluded"
    if hidden.is_symlink():
        raise ValueError("无效移出路径")
    hidden.mkdir(mode=0o700,exist_ok=True)
    dest = directory(hidden,batch,create=True)
    target = dest / src.name
    # A reused number can be excluded again. Keep every previous copy.
    while target.exists() or target.is_symlink():
        target = dest / f"{src.name}-{secrets.token_hex(8)}"
    src.rename(target)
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
        directory(root,saved["batch"])
        batch = saved["batch"]
        reference = {int(k): v for k, v in saved["reference"].items()}
    else:
        for path in sorted(
            records(root), key=lambda f: f.stat().st_mtime_ns, reverse=True
        ):
            try:
                m = json.loads(path.read_text())
                ref = {int(k): v for k, v in m["reference"].items()}
                if profile == "wheeled" and set(ref) != {3, 4, 5}:
                    continue
                reference = ref
                batch = path.parent.parent.relative_to(root).as_posix()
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
                    and not getattr(reproduction, "checking", False)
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
                        if h and now - h[-1][0] > LIMITS.wheeled.history_reset_ms / 1000:
                            h.clear()
                        h.append((now, vals))
                        while h and now - h[0][0] > LIMITS.wheeled.history_window_ms / 1000:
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
        if stopping.is_set():
            return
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
    if stopping.is_set() or capture_lock is not None or db or not running:
        raise ValueError("录制或传感器状态不允许复现")
    if first is not None and not stationary(joints, time.monotonic()):
        raise ValueError("未确认双臂、夹爪和机身静止")
    fixed(ref, posture, joints, recent, first, time.monotonic())


def recording_progress():
    """Called under mutex. A published directory may still be in the worker queue."""
    current = batch if db or not capture_task else daily_batch(capture_task)
    base = root / current
    saved = {p.parent for p in base.glob("episode_*/episode.json")
             if re.fullmatch(r"episode_[0-9]{6,}", p.parent.name)} if current else set()
    queued = {dest for tmp, dest in pending_targets.items()
              if tmp in pending and dest.parent == base} - saved
    return dict(
        current_number=int(final.name[8:]) if db and final else None,
        submitted=len(saved) + len(queued),
        task_exporting=len(queued),
        count=len(saved),
    )


def request(body):
    global running, last_seen, problem, reference, batch, result, reproduction
    global capture_task, keep_raw_data
    if body["cmd"].startswith("take_"):
        raise ValueError("数采不提供控制权预约")
    if profile == "desktop" and body["cmd"] not in (
        "status",
        "save",
        "discard",
        "reset",
        "retry",
        "exclude",
        "desktop_record",
        "start_task",
    ):
        raise ValueError("桌面采集模式不允许机器人控制操作")
    if body["cmd"] == "physical_check":
        with mutex:
            if capture_lock is not None or db or reproduction.active:
                raise ValueError("录制或复现中")
            reproduction.ticket = ""
        request({"cmd": "status"})
        candidate = Session()

        def preflight(ref, first):
            end = time.monotonic() + LIMITS.wheeled.preflight_wait_ms / 1000
            while True:
                with mutex:
                    if capture_lock is not None or db or reproduction.active:
                        raise ValueError("设备忙")
                    if len(posture) == 3 and all(
                        joints[i] and time.monotonic() - joints[i][0][0] > LIMITS.wheeled.stationary_span_ms / 1000
                        for i in (6, 14)
                    ):
                        break
                if time.monotonic() > end:
                    break
                time.sleep(0.04)
            with mutex:
                motion_ready(ref, first)

        reply = candidate.check(root, body["id"], preflight, mode=body.get("mode", "joint_pos"),
                                home=body.get("return_to_start") is True)
        with mutex:
            if capture_lock is not None or db or reproduction.active or stopping.is_set():
                raise ValueError("设备状态已变化")
            reproduction = candidate
        return reply
    attempt = body.get("attempt")
    if body["cmd"] == "record":
        with mutex:
            require_preparation(attempt)
        try:
            vendor_home()
        except Exception:
            cancel_preparation(attempt)
            raise
    with mutex:
        if stopping.is_set():
            raise ValueError("服务正在退出")
        last_seen = time.monotonic()
        if not running:
            running = True
            problem = ""
            threading.Thread(target=reader, daemon=True).start()
        cmd = body["cmd"]
        if cmd == "cancel_prepare":
            cancel_preparation(attempt)
            return dict(active=bool(db))
        if preparing and cmd not in ("status", "record", "physical_stop"):
            raise ValueError("正在准备示教")
        if cmd in (
            "physical_start",
            "physical_hold",
            "physical_stop",
        ):
            response = reproduction.command(cmd[9:], body, root, motion_ready, mutex)
            return response
        if (
            reproduction.active or getattr(reproduction, "checking", False)
        ) and cmd != "status":
            raise ValueError("真机复现任务未结束")
        if cmd not in ("status", "retry"):
            reproduction.ticket = ""
        if cmd == "set_raw":
            if db or type(body.get("enabled")) is not bool:
                raise ValueError("请在录制结束后设置原始数据保留")
            keep_raw_data = body["enabled"]
        elif cmd == "start_task":
            task = body.get("task", "").strip()
            if not task or len(task) > 160:
                raise ValueError("请填写采集任务名称")
            if capture_task or capture_lock is not None or db or teaching_stage:
                raise ValueError("请先结束当前采集任务")
            storage_check()
            atomic_json(root / ".current.json", dict(batch="", reference=None))
            capture_task, batch, reference, result = task, "", None, {}
        elif cmd == "end_task" and profile == "wheeled":
            if db or capture_lock is not None or (capture_task and capture_task != body.get("task")):
                raise ValueError("任务已变化或正在录制")
            capture_task = ""
        elif cmd == "desktop_record" and profile == "desktop":
            begin(body["task"].strip())
        elif cmd == "prepare":
            if not capture_task or capture_task != body.get("task"):
                raise ValueError("请先开始采集任务")
            reserve_capture(attempt)
        elif cmd == "record":
            require_preparation(attempt)
            try:
                if not capture_task or capture_task != body.get("task"):
                    raise ValueError("采集任务已变化")
                reason = home_reason()
                if not reference or reason:
                    raise ValueError(reason or "请先执行回零")
                begin(body["task"].strip())
                clear_preparation()
            except Exception:
                cancel_preparation(attempt)
                raise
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
        elif cmd != "status":
            raise ValueError("操作无效")
        return dict(
            keep_raw_data=keep_raw_data,
            capture_task=capture_task,
            prepared=preparing if cmd == "prepare" else "",
            stationary=stationary(joints, time.monotonic()),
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
            last=dict(result, id=batch+"/"+Path(result["path"]).name) if result.get("path") else result,
            ref=bool(reference),
            **recording_progress(),
        )


class API(BaseHTTPRequestHandler):
    def do_GET(self):
        from xsquare_data.playback.replay import serve

        serve(
            self,
            root,
            key,
            lambda: capture_lock is not None or db is not None or reproduction.active or stopping.is_set(),
        )

    def log_message(self, *a):
        pass

    def do_POST(self):
        if self.path not in ("/api", "/dataset-api") or not secrets.compare_digest(
            self.headers.get("Authorization", ""), key
        ):
            return self.send_error(403)
        try:
            dataset = self.path == "/dataset-api"
            n = int(self.headers["Content-Length"])
            if not 0 < n <= (2**21 if dataset else 2048):
                return self.send_error(413)
            body = json.loads(self.rfile.read(n))
            reply = self.server.datasets.handle(body) if dataset else request(body)
        except Exception as e:
            reply = {"error": str(e)}
        data = json.dumps(reply).encode()
        self.send_response(200)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main():
    global site, key, keep_raw_data
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--keep-raw-data", action="store_true", help="同时保留对齐前的传感器 CSV 和原始 JPEG 流")
    keep_raw_data = parser.parse_args().keep_raw_data
    from xsquare_data.site_config import wheeled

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
        from xsquare_data.tools.dataset_jobs import DatasetJobs
        server.datasets = DatasetJobs(root, profile="wheeled")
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
                release_capture()
            worker.shutdown(wait=True)


if __name__ == "__main__":
    main()
