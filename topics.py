topics = [
    ("head_camera", "/camera_head_front/color/image_raw/compressed", "CompressedImage"),
    (
        "left_wrist_camera",
        "/camera1/usb_cam1/image_raw/image_compressed",
        "CompressedImage",
    ),
    (
        "right_wrist_camera",
        "/camera3/usb_cam3/image_raw/image_compressed",
        "CompressedImage",
    ),
    ("head_joint_states", "/head/joint_states", "JointState"),
    ("lift_joint_states", "/lift/joint_states", "JointState"),
    ("odometry", "/odom", "Odometry"),
]
for s in ("left", "right"):
    for p in ("", "master_"):
        a = p + s + "_arm"
        g = p + s + "_gripper"
        topics.extend(
            [
                (a, "/" + a + "/joint_states", "JointState"),
                (g, "/" + g + "/joint_states", "JointState"),
                (a + "_pose", "/" + a + "/end_pose", "PoseStamped"),
            ]
        )
    for k in ("local", "world"):
        w = s + "_arm/wrench_ext_" + k
        topics.append((w, "/" + w, "WrenchStamped"))

# Keep original stream order and ROS paths, including pending v2 captures.
ALIASES = {
    "头部": "head_camera",
    "左腕": "left_wrist_camera",
    "右腕": "right_wrist_camera",
    "head": "head_joint_states",
    "lift": "lift_joint_states",
    "base": "odometry",
}


def canonical(meta):
    m = dict(meta)

    def rename(k):
        return ALIASES.get(k, k)

    m["topics"] = [(rename(name), path, kind) for name, path, kind in m["topics"]]
    if m.get("profile") == "desktop":
        names = [x[0] for x in m["topics"]]
        required = [
            "front_camera",
            "left_wrist_camera",
            "right_wrist_camera",
            "left_arm",
            "left_gripper",
            "right_arm",
            "right_gripper",
        ]
        expected = {
            k: t
            for k, _, t in topics
            if k.startswith(("left_", "right_", "master_")) and "/" not in k
        }
        expected["front_camera"] = "CompressedImage"
        if (
            names[:7] != required
            or len(set(names)) != len(names)
            or any(expected.get(k) != t for k, _, t in m["topics"])
        ):
            raise ValueError("Unexpected desktop streams")
    elif m["topics"] != topics:
        raise ValueError("Unexpected stream order/type")
    for field in ("stats", "files"):
        if field in m:
            values = m[field]
            m[field] = {rename(k): v for k, v in values.items()}
            if len(m[field]) != len(values):
                raise ValueError("Conflicting topic aliases")
    m["schema_revision"] = 3
    return m
