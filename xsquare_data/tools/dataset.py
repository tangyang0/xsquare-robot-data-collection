"""Offline, read-only collection inventory and task-level LeRobot export."""
import argparse
import csv
import json
import math
import re
from datetime import date
from pathlib import Path

from xsquare_data.playback.replay import file_at, metadata
from xsquare_data.recording.layout import ID, records

STREAMS = tuple(prefix + side + part for prefix in ("", "master_")
                for side in ("left", "right") for part in ("_arm", "_gripper"))


def select(root, profile, task=None, start=None, end=None, exclude=(), *, episodes=()):
    """Task selection follows folder order. Explicit selections keep the supplied order."""
    tasks = {task} if isinstance(task, str) else set(task or ())
    chosen = dict.fromkeys(episodes)
    if chosen and tasks:
        raise ValueError("请按任务或按 Episode 选择，不要混用")
    if chosen.keys() & set(exclude):
        raise ValueError("同一条记录不能同时选入和排除")
    found = []
    for path in sorted(records(root)):
        name = path.parent.relative_to(root).as_posix()
        if not re.fullmatch(ID, name) or name in exclude or (chosen and name not in chosen):
            continue
        day = name.split("/")[0][:10] if name.count("/") == 2 else name[:8]
        day = date.fromisoformat(day)
        if (start and day < start) or (end and day > end):
            continue
        m = metadata(path.parent)
        if m.get("profile", "wheeled") != profile or (tasks and m["task"] not in tasks):
            continue
        found.append((name, path.parent, m))
    if chosen:
        by_id = {item[0]: item for item in found}
        missing = [key for key in chosen if key not in by_id]
        if missing:
            raise ValueError("指定的记录不存在或不符合筛选条件：" + "、".join(missing))
        return [by_id[key] for key in chosen]
    missing_tasks = tasks - {item[2]["task"] for item in found}
    if missing_tasks:
        raise ValueError("以下任务没有符合条件的记录：" + "、".join(sorted(missing_tasks)))
    if not found:
        raise ValueError("没有符合机型、任务和日期的已保存记录")
    return found


def positions(folder, m, key):
    with file_at(folder, m["files"][key]["csv"]).open(encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        cols = tuple(k for k in reader.fieldnames if k.endswith("_position"))
        if len(cols) != (6 if key.endswith("_arm") else 1) or len(set(cols)) != len(cols):
            raise ValueError(key + " 位置列异常")
        for i, row in enumerate(reader):
            if int(row["frame"]) != i or int(row["source_ns"]) != m["time_origin_ns"] + (i*10**9+15)//30:
                raise ValueError(f"{key} 第 {i} 帧时间轴不符")
            if row["quality"] == "missing" or row.get("valid") == "0":
                yield cols, None
                continue
            values = tuple(float(row[col]) for col in cols)
            yield cols, values if all(map(math.isfinite, values)) else None


def summary(items, labels=None):
    labels = labels or {}
    groups = {}
    for name, folder, m in items:
        task = m["task"]
        g = groups.setdefault(task, dict(task=task, episodes=[], frames=0, seconds=0.,
                                        flagged=0, labeled=0, successes=0, positions={}))
        alignment = m.get("alignment", {})
        n = alignment.get("frames", 0)
        missing = {k:s["missing"] for k,s in m["stats"].items() if s.get("missing")}
        warnings = list(m.get("warnings", []))
        if not n or alignment.get("hz") != 30:
            warnings.append("缺少 30 Hz 对齐数据")
        else:
            for key in STREAMS:
                try:
                    count = invalid = 0
                    local = {}
                    for cols, values in positions(folder, m, key):
                        count += 1
                        if values is None:
                            invalid += 1
                            continue
                        for col, value in zip(cols, values):
                            add(local, key + "." + col, value)
                    if count != n:
                        raise ValueError(f"{key} 帧数 {count}/{n}")
                    if invalid:
                        missing[key] = invalid
                    for col, stats in local.items():
                        merge(g["positions"], col, *stats)
                except (OSError, TypeError, ValueError, KeyError, csv.Error) as exc:
                    warnings.append(f"{key} 无法统计 {exc}")
        success = labels.get(name)
        if success is not None:
            if type(success) is not bool:
                raise ValueError(name + " 成功标注必须为 true 或 false")
            g["labeled"] += 1
            g["successes"] += int(success)
        g["episodes"].append(dict(source=name, frames=n, seconds=m["seconds"],
                                  warnings=warnings, missing=missing, success=success))
        g["frames"] += n
        g["seconds"] += m["seconds"]
        g["flagged"] += int(bool(warnings or missing))
    for g in groups.values():
        g["count"] = len(g["episodes"])
        g["seconds"] = round(g["seconds"], 6)
        g["success_rate"] = g["successes"]/g["labeled"] if g["labeled"] else None
        for k, (n, mean, m2, low, high) in g["positions"].items():
            g["positions"][k] = dict(samples=n, mean=mean, std=math.sqrt(m2/n), min=low, max=high)
    return list(groups.values())


def add(bins, key, value):
    merge(bins, key, 1, value, 0., value, value)


def merge(bins, key, count, mean, m2, low, high):
    # Parallel variance: combine per-episode samples without storing the entire task.
    n, avg, total, lo, hi = bins.get(key, (0, 0., 0., low, high))
    delta = mean - avg
    bins[key] = (n+count, avg+delta*count/(n+count),
                 total+m2+delta*delta*n*count/(n+count), min(lo, low), max(hi, high))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["stats", "export"])
    parser.add_argument("root", type=Path)
    parser.add_argument("--profile", choices=["desktop", "wheeled"], required=True)
    parser.add_argument("--task", action="append", help="任务名，重复传入可合并多个任务")
    parser.add_argument("--episode", action="append", default=[], help="记录的相对目录，可重复")
    parser.add_argument("--episode-list", type=Path, help="UTF-8 文本，每行一个记录相对目录")
    parser.add_argument("--start", type=date.fromisoformat)
    parser.add_argument("--end", type=date.fromisoformat)
    parser.add_argument("--exclude", action="append", default=[], help="完整的相对 Episode 路径，可重复")
    parser.add_argument("--labels", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.episode_list:
        lines = args.episode_list.read_text(encoding="utf-8-sig").splitlines()
        args.episode.extend(line.strip() for line in lines if line.strip())
        if not args.episode:
            parser.error("Episode 清单为空")
    if args.task and args.episode:
        parser.error("--task 与自选 Episode 不能混用")
    if args.action == "export" and (not (args.task or args.episode) or not args.output or args.labels):
        parser.error("请指定任务或 Episode，并提供 --output，标注只用于统计")
    root = args.root.resolve()
    try:
        items = select(root, args.profile, args.task, args.start, args.end, args.exclude,
                       episodes=args.episode)
    except ValueError as exc:
        parser.error(str(exc))
    if args.action == "export":
        from .lerobot_export import export
        export(items, args.output.absolute(), args.profile)
        print(f"{len(items)} episodes → {args.output}")
    else:
        labels = json.loads(args.labels.read_text()) if args.labels else None
        report = summary(items, labels)
        if args.output:
            with args.output.open("x", encoding="utf8") as f:
                if args.output.suffix.lower() == ".html":
                    from .quality_html import report as render
                    f.write(render(report))
                else:
                    json.dump(report, f, ensure_ascii=False, allow_nan=False, indent=2)
        for g in report:
            print(g["task"], g["count"], "条", g["frames"], "帧", g["seconds"], "秒",
                  g["flagged"], "条有质量提示", "成功率",
                  "未标注" if not g["labeled"] else f'{g["success_rate"]:.1%}')
            for ep in g["episodes"]:
                if ep["missing"] or ep["warnings"]:
                    print("  ", ep["source"], ep["missing"], *ep["warnings"])


if __name__ == "__main__":
    main()
