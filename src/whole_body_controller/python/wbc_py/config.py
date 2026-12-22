"""Build the C++ configs from the same YAML files the robot's controller uses.

Defaults come from whole_body_controller/config/whole_body_params.yaml (the
generate_parameter_library definition), then each robot YAML (e.g.
go2_description/config/go2_controllers.yaml and its overlays) is applied on
top, exactly like ros2_control does. The mapping mirrors
WBC::makeCoreConfig() / makeLocomotionConfig() / the rl.* parameters in
whole_body_controller.cpp: keep the two in step.
"""

from __future__ import annotations

import copy
import os
from dataclasses import dataclass
from typing import Any, Dict, Iterable, Optional

import yaml

from . import _wbc

_HERE = os.path.dirname(os.path.abspath(__file__))


def _find_params_definition() -> str:
    candidates = [
        os.path.join(_HERE, "whole_body_params.yaml"),  # installed copy
        os.path.join(_HERE, "..", "..", "config", "whole_body_params.yaml"),
    ]
    for c in candidates:
        if os.path.exists(c):
            return os.path.abspath(c)
    raise FileNotFoundError("whole_body_params.yaml not found; pass params_definition")


def _defaults(definition: Dict[str, Any]) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for k, v in definition.items():
        if isinstance(v, dict) and "type" in v:
            out[k] = copy.deepcopy(v.get("default_value"))
        elif isinstance(v, dict):
            out[k] = _defaults(v)
    return out


def _merge(base: Dict[str, Any], over: Dict[str, Any]) -> None:
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = copy.deepcopy(v)


@dataclass
class StackConfig:
    """Everything needed to build BatchedLocomotion, plus the raw parameters."""

    core: Any
    locomotion: Any
    policy: Any
    params: Dict[str, Any]
    update_rate: float


def load_params(
    robot_yamls: Iterable[str],
    controller_name: str = "whole_body_controller",
    params_definition: Optional[str] = None,
) -> Dict[str, Any]:
    with open(params_definition or _find_params_definition()) as f:
        definition = yaml.safe_load(f)["whole_body_controller"]
    params = _defaults(definition)
    update_rate = None
    for path in robot_yamls:
        with open(path) as f:
            doc = yaml.safe_load(f) or {}
        node = doc.get(controller_name, {}).get("ros__parameters", {})
        _merge(params, node)
        cm = doc.get("controller_manager", {}).get("ros__parameters", {})
        if "update_rate" in cm:
            update_rate = float(cm["update_rate"])
    params["_update_rate"] = update_rate
    return params


def build_config(params: Dict[str, Any], control_rate: Optional[float] = None) -> StackConfig:
    p = params
    rate = float(control_rate or p.get("_update_rate") or 500.0)

    c = _wbc.CoreConfig()
    r = _wbc.RobotConfig()
    r.base_frame = p["base_frame"]
    r.foot_frames = list(p["foot_frames"])
    r.joint_names = list(p["joint_names"])
    r.nominal_joint_positions = [float(x) for x in p["nominal_joint_positions"]]
    r.nominal_height = float(p["nominal_height"])
    c.robot = r

    w = _wbc.WbicConfig()
    t, qp, jg = p["task"], p["qp"], p["joint_gains"]
    w.kp_base_lin, w.kd_base_lin = t["kp_base_lin"], t["kd_base_lin"]
    w.kp_base_ang, w.kd_base_ang = t["kp_base_ang"], t["kd_base_ang"]
    w.kp_swing, w.kd_swing = t["kp_swing"], t["kd_swing"]
    w.kp_posture, w.kd_posture = t["kp_posture"], t["kd_posture"]
    w.late_touchdown_velocity = t["late_touchdown_velocity"]
    w.mu, w.fz_min, w.fz_max = qp["mu"], qp["fz_min"], qp["fz_max"]
    w.torque_limit_scale = qp["torque_limit_scale"]
    w.weight_floating_base = qp["weight_floating_base"]
    w.weight_force = qp["weight_force"]
    w.joint_kp_stance, w.joint_kd_stance = jg["kp_stance"], jg["kd_stance"]
    w.joint_kp_swing, w.joint_kd_swing = jg["kp_swing"], jg["kd_swing"]
    w.control_dt = 1.0 / max(rate, 1.0)
    c.wbic = w

    cd = _wbc.ContactDetectionConfig()
    for k in ("enabled", "touchdown_force", "liftoff_force", "activation_grace_time",
              "stall_velocity_ratio", "stall_time", "min_stance_time",
              "early_touchdown"):
        setattr(cd, k, p["contact_detection"][k])
    c.contact = cd

    s = _wbc.SafetyConfig()
    s.max_tilt = p["safety"]["max_tilt"]
    s.hold_time = p["safety"]["hold_time"]
    s.damping_kd = p["safety"]["damping_kd"]
    c.safety = s
    c.fade_time = p["fade_time"]

    l = _wbc.LocomotionConfig()
    g = _wbc.GaitConfig()
    g.cycle_time = p["gait"]["cycle_time"]
    g.duty_factor = p["gait"]["duty_factor"]
    g.phase_offsets = [float(x) for x in p["gait"]["phase_offsets"]]
    l.gait = g
    l.step_height = p["gait"]["step_height"]
    m = _wbc.SrbdMpcConfig()
    m.horizon = int(p["mpc"]["horizon"])
    m.dt = p["mpc"]["dt"]
    m.mu = p["mpc"]["mu"]
    m.fz_max = p["mpc"]["fz_max"]
    m.state_weights = [float(x) for x in p["mpc"]["state_weights"]]
    m.force_weight = p["mpc"]["force_weight"]
    l.mpc = m
    l.foothold_feedback_gain = p["foothold"]["feedback_gain"]
    l.max_foothold_offset = p["foothold"]["max_offset"]
    cm = p["command"]
    l.max_vx, l.max_vy, l.max_wz = cm["max_vx"], cm["max_vy"], cm["max_wz"]
    l.max_lin_acc, l.max_yaw_acc = cm["max_lin_acc"], cm["max_yaw_acc"]
    l.active_threshold = cm["active_threshold"]
    l.stop_delay = cm["stop_delay"]
    l.always_walk = cm["always_walk"]
    l.push_recovery_velocity = cm["push_recovery_velocity"]
    l.body_height_offset = p["mpc"]["body_height_offset"]
    l.output_dt = p["mpc"]["output_dt"]
    l.output_horizon = p["mpc"]["output_horizon"]
    lim = _wbc.ResidualLimits()
    rl = p["rl"]
    for k in ("foothold", "body_height", "orientation", "step_height", "lin_acc",
              "ang_acc", "touchdown_height", "gait_rate"):
        setattr(lim, k, float(rl["limits"][k]))
    l.residual_limits = lim
    if rl["mode"] not in ("residual", "wbc"):
        raise ValueError(f"rl.mode must be residual or wbc, not {rl['mode']!r}")
    # The robot's controller also needs rl.enabled; here the policy always runs.
    l.use_mpc = rl["mode"] != "wbc"

    pc = _wbc.ResidualPolicyConfig()
    pc.lin_vel_scale = rl["observation"]["lin_vel_scale"]
    pc.ang_vel_scale = rl["observation"]["ang_vel_scale"]
    pc.joint_vel_scale = rl["observation"]["joint_vel_scale"]
    pc.residual_scale = 1.0  # training always uses the full residual
    return StackConfig(core=c, locomotion=l, policy=pc, params=p, update_rate=rate)


def load_config(robot_yamls: Iterable[str], control_rate: Optional[float] = None,
                **kwargs) -> StackConfig:
    return build_config(load_params(robot_yamls, **kwargs), control_rate)
