"""Offline fixtures for exercising vendor plugins on GenericSystem only."""

import numpy as np

GRIPPER_PLUGIN = "x2robot_controllers/GripperImpedanceController"
ARM_PLUGIN = "x2robot_controllers/JointImpedanceController"


def mock_joint(name, impedance, jaw):
    state = ["position"]
    command = ["position"]
    if impedance:
        state.extend(["velocity", "effort"])
        command.extend(["velocity", "effort", "mit_kp", "mit_kd", "ctrl_mode"])
        if jaw:
            command.append("control_word")
    return (
        f'<joint name="{name}">'
        + "".join(f'<command_interface name="{k}"/>' for k in command)
        + "".join(
            f'<state_interface name="{k}"><param name="initial_value">0</param>'
            f"</state_interface>"
            for k in state
        )
        + "</joint>"
    )


def mock_params(names, mode):
    types = {"sim_feedback": "joint_state_broadcaster/JointStateBroadcaster"}
    params = {}
    if mode == "topics":
        for i, label in enumerate(("sim_left_arm", "sim_right_arm")):
            types[label] = ARM_PLUGIN
            params[label] = {
                "robot_joint_names": names[6 * i : 6 * i + 6],
                "joint_stiffness": [400.0, 400.0, 400.0, 66.0, 33.0, 30.0],
                "joint_damping": [20.0, 20.0, 20.0, 0.8, 0.8, 1.0],
                "joint_position_filter_size": [5] * 6,
                "joint_velocity_filter_size": [5] * 6,
                "joint_position_input_shaper_type": "ZVD",
                "joint_position_input_shaper_dt": 0.002,
                "joint_position_input_shaper_f_n": [10.0, 5.0, 5.0, 10.0, 10.0, 10.0],
                "joint_position_input_shaper_zeta": [0.7, 0.5, 0.5, 0.7, 0.7, 0.7],
                "mit_mode": True,
            }
    else:
        types["sim_arms"] = "joint_trajectory_controller/JointTrajectoryController"
        params["sim_arms"] = {
            "joints": names[:12],
            "command_interfaces": ["position"],
            "state_interfaces": ["position"],
        }
    for i, label in enumerate(("sim_left", "sim_right")):
        if mode == "forward":
            types[label] = "forward_command_controller/ForwardCommandController"
            params[label] = {"joints": [names[12 + i]], "interface_name": "position"}
        else:
            types[label] = GRIPPER_PLUGIN
            params[label] = {
                "gripper_joint_name": names[12 + i],
                "normalize_command": False,
                "joint_position_limit_lower": 0.0,
                "joint_position_limit_upper": 1.53,
                "joint_damping": 0.15,
                "joint_stiffness": 4.0,
                "joint_integral_gain": 100.0,
                "joint_integral_limit_lower": -1.0,
                "joint_integral_limit_upper": 0.0,
                "joint_position_filter_size": 5,
                "joint_velocity_filter_size": 5,
                "joint_torque_limit": 2.5,
                "holding_torque": -1.15,
                "holding_torque_smooth_width": 0.05,
                "holding_torque_threshold": 0.05,
                "mit_mode": True,
            }
    params["controller_manager"] = dict(
        update_rate=200, **{k: {"type": v} for k, v in types.items()}
    )
    return types, params


def mock_targets(ts, raw):
    """Adjust the simulation copy. Never rewrite the recorded feedback."""
    q = np.array(raw, dtype=float, copy=True)
    if (
        q.shape != (len(ts), 14)
        or len(ts) < 3
        or not np.isfinite(q).all()
        or not np.isfinite(ts).all()
        or np.any(np.diff(ts) <= 0)
    ):
        raise ValueError("Invalid source samples")
    if np.min(q[:, 12:]) < -0.03 or np.max(q[:, 12:]) > 1.53:
        raise ValueError("Gripper feedback outside the test envelope")
    q[:, 12:] = np.maximum(q[:, 12:], 0.0)
    # Only interpolate a single held position before an isolated J3 spike.
    dt = np.diff(ts) * 1.0e-9
    j = 8  # right J3, in controller order
    limit = 4.188
    (spikes,) = np.where(np.abs(np.diff(q[:, j])) > limit * dt)
    for i in spikes:
        if (
            i < 2
            or i + 2 >= len(ts)
            or q[i, j] != q[i - 1, j]
            or dt[i - 1] > 0.01
            or dt[i] > 0.01
            or q[i - 1, j] == q[i - 2, j]
        ):
            raise ValueError("Unexplained right J3 step")
        change = q[i + 1, j] - q[i - 1, j]
        if (
            abs(change) > limit * (dt[i - 1] + dt[i])
            or change * (q[i - 1, j] - q[i - 2, j]) <= 0
            or change * (q[i + 2, j] - q[i + 1, j]) <= 0
        ):
            raise ValueError("Cannot attribute right J3 step to a repeated sample")
        q[i, j] = q[i - 1, j] + change * dt[i - 1] / (dt[i - 1] + dt[i])
    return q
