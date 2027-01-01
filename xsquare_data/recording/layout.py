"""One local calendar day per directory, one stable component per task."""

import hashlib
import json
import re
import time

OLD = r"20[0-9]{6}_[0-9]{6}_[0-9a-f]{4}"
DAY = r"20[0-9]{2}-[0-9]{2}-[0-9]{2}"
TASK = r"(?!\.)[^/\\\x00-\x1f\x7f]+"
BATCH = rf"(?:{OLD}|{DAY}/{TASK})"
ID = rf"{BATCH}/episode_[0-9]{{6,}}"


def task_component(task):
    task = task.strip()
    if not task or len(task) > 160:
        raise ValueError("请填写采集任务名称")
    # Keep Chinese and spaces readable. Escape separators and the escape
    # character itself so 'a/b' cannot collide with the literal 'a~2Fb'.
    value = re.sub(r"^\.|[/\\~\x00-\x1f\x7f]", lambda m: f"~{ord(m[0]):02X}", task)
    if len(value.encode()) > 240:
        prefix = value.encode()[:210].decode("utf-8", "ignore")
        value = prefix + "~h" + hashlib.sha256(task.encode()).hexdigest()[:24]
    return value


def daily_batch(task):
    return time.strftime("%Y-%m-%d") + "/" + task_component(task)


def records(root, pattern="episode_*"):
    for prefix in ("20??-??-??/*", "20??????_??????_????"):
        for f in root.glob(prefix + "/" + pattern + "/episode.json"):
            batch = f.parent.parent.relative_to(root).as_posix()
            if re.fullmatch(BATCH, batch) and f.resolve() == f.absolute():
                yield f


def directory(root, batch, *, create=False):
    if not re.fullmatch(BATCH, batch):
        raise ValueError("无效任务路径")
    p = root
    for part in batch.split("/"):
        p = p / part
        if p.is_symlink():
            raise ValueError("拒绝符号链接任务路径")
        if create:
            p.mkdir(mode=0o700, exist_ok=True)
    return p


def next_index(root, batch):
    base = directory(root, batch)
    highest = 0
    for p in base.glob("episode_*"):
        if re.fullmatch("episode_[0-9]{6,}", p.name):
            highest = max(highest, int(p.name[8:]))
    for p in base.glob(".pending-*/episode.json"):
        if p.resolve() != p.absolute():
            raise ValueError("无效待导出路径")
        try:
            info = json.loads(p.read_text())
        except FileNotFoundError:
            continue
        highest = max(highest, int(info["task_number"]))
    return highest + 1
