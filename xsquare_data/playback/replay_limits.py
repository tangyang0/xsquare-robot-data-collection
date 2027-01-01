"""One immutable set of replay parameters per process, independent of cwd."""

import json
import math
from typing import NamedTuple

from xsquare_data.paths import ROOT


CONFIG_PATH = ROOT / "config" / "replay_limits.json"


class Tracking(NamedTuple):
    initial_rad: float
    moving_rad: float
    final_rad: float
    closed_gripper_bias_rad: float


class Motion(NamedTuple):
    joint_speed_rad_s: float
    joint_accel_rad_s2: float
    gripper_speed_rad_s: float
    gripper_accel_rad_s2: float


class Trajectory(NamedTuple):
    max_gap_ms: int
    edge_gap_ms: int
    camera_overrun_ms: int
    fit_step_rad: float
    fit_step_ms: int
    fit_max_points: int
    joint_extrema_rad: float
    gripper_extrema_rad: float
    adjacent_target_rad: float


class Desktop(NamedTuple):
    gripper_initial_rad: float
    preflight_drift_rad: float
    collision_step_rad: float
    return_min_ms: int
    return_hold_ms: int
    arrival_window_samples: int
    arrival_min_samples: int
    arrival_min_ms: int
    arrival_span_rad: float
    feedback_future_ms: int


class Rest(NamedTuple):
    timeout_ms: int
    feedback_age_ms: int
    feedback_span_ms: int
    stable_ms: int
    speed_rad_s: float
    gripper_zero_bin_rad_s: float
    gripper_bin_epsilon_rad_s: float
    joint_span_rad: float
    gripper_span_rad: float


class TimeoutsMs(NamedTuple):
    fit: int
    device_model: int
    health_rpc: int
    first_feedback: int
    switch_mode: int
    four_ready: int
    four_discovery: int
    four_status_age: int
    four_close: int
    sdk_write: int
    segment_target: int
    segment_publish: int
    publish: int
    receipt: int
    joint_feedback: int
    health: int
    arrival_path: int
    web_heartbeat: int
    ticket: int


class BrowserMs(NamedTuple):
    heartbeat_interval: int
    desktop_check: int
    wheeled_check: int
    request: int


class Wheeled(NamedTuple):
    start_gripper_ms: int
    start_joint_ms: int
    history_reset_ms: int
    history_window_ms: int
    frame_budget_pct: int
    send_phase_pct: int
    relay_check_ms: int
    relay_request_ms: int
    leader_age_ms: int
    send_tolerance_ms: int
    worker_heartbeat_ms: int
    control_lease_ms: int
    read_gripper_ms: int
    write_ms: int
    preflight_wait_ms: int
    preflight_stable_ms: int
    stationary_age_ms: int
    stationary_span_ms: int
    stationary_joint_rad: float
    stationary_base_lift_delta: float
    posture_age_ms: int
    joint_history_ms: int
    base_position_m: float
    base_yaw_deg: float
    lift_m: float
    head_deg: float


class ReplayLimits(NamedTuple):
    tracking: Tracking
    motion: Motion
    trajectory: Trajectory
    desktop: Desktop
    rest: Rest
    timeouts_ms: TimeoutsMs
    browser_ms: BrowserMs
    wheeled: Wheeled

    @property
    def extrema_rad(self):
        return (self.trajectory.joint_extrema_rad,) * 6 + (self.trajectory.gripper_extrema_rad,)


def load_limits(path=CONFIG_PATH):
    """Report malformed settings at startup instead of defaulting individual axes."""
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(raw, dict) or raw.keys() != ReplayLimits.__annotations__.keys():
            raise ValueError(f"expected sections {ReplayLimits._fields}")
        groups = {}
        for name, section in ReplayLimits.__annotations__.items():
            values = dict(raw[name]) if isinstance(raw[name], dict) else None
            if values is None:
                raise ValueError(f"{name} must be an object")
            values.pop("_说明", None)
            group = section(**values)
            for field, kind in section.__annotations__.items():
                value = getattr(group, field)
                if (type(value) not in (int, float) or not math.isfinite(value)
                        or value <= 0 or (kind is int and type(value) is not int)):
                    raise ValueError(f"{name}.{field} must be a positive finite {kind.__name__}")
            groups[name] = group
        wheel = groups["wheeled"]
        if not wheel.send_phase_pct < wheel.frame_budget_pct <= 100:
            raise ValueError("expected send_phase_pct < frame_budget_pct <= 100")
        return ReplayLimits(**groups)
    except (OSError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{path}: {exc}") from exc


LIMITS = load_limits()
BROWSER_MS_JSON = json.dumps(LIMITS.browser_ms._asdict())
