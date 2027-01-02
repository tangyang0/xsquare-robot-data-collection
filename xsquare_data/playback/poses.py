import csv
import math
from dataclasses import replace

from xsquare_data.playback.motion_replay import SIDES, require
from xsquare_data.playback.replay import file_at, metadata


def attach_poses(folder, plan, profile="desktop"):
    meta = metadata(folder)
    require(meta.get("profile", "wheeled") == profile and plan.report.get("hz") == 30
            and meta.get("alignment", {}).get("frames") == len(plan.points)
            and len(plan.offsets_ns) == len(plan.points) >= 2,
            "末端复现需要已对齐的双臂记录")
    arms = []
    for side in SIDES:
        key = side + "_arm_pose"
        info = meta["files"].get(key, {})
        name = f"follower/{key}.csv"
        require(info.get("csv") == name and info.get("topic") == f"/{side}_arm/end_pose",
                f"缺少原厂末端位姿 {key}")
        poses = []
        with file_at(folder, name).open(encoding="utf-8-sig", newline="") as f:
            for i, row in enumerate(csv.DictReader(f)):
                where = f"{key} 第 {i+1} 帧"
                require(i < len(plan.points) and int(row["frame"]) == i
                        and int(row["source_ns"]) == meta["time_origin_ns"] + plan.offsets_ns[i]
                        and row["quality"] != "missing" and row.get("valid", "1") == "1",
                        where + " 缺失或时间不一致")
                require(row["frame_id"] == side + "_arm_neutral", where + " 坐标系不匹配")
                pose = tuple(float(row[k]) for k in ("x_m","y_m","z_m","qx","qy","qz","qw"))
                require(all(map(math.isfinite, pose)) and math.isclose(math.hypot(*pose[3:]), 1,
                        abs_tol=0.001), where + " 位姿无效")
                poses.append(pose)
        require(len(poses) == len(plan.points), key + " 帧数不一致")
        arms.append(poses)
    return replace(plan, poses=tuple(zip(*arms, strict=True)))
