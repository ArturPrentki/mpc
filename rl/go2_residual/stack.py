"""The robot's locomotion stack inside a simulator (numpy only, no Isaac Lab).

WbcStack wraps wbc_py.BatchedLocomotion (the C++ MPC + WBC + residual-policy
observation code that runs on the robot) and adds what sits between the
controller and the physics on the real robot:

  * the state estimator: the controller and the policy get a noisy state
    (white noise + per-episode biases on velocity and tilt);
  * the drives: tau = tau_ff + kp (q_des - q) + kd (v_des - v) computed from
    the TRUE joint state at the physics rate, scaled by a per-episode motor
    strength, clamped to the URDF effort limits, optionally applied one
    control tick late;
  * the joint-order mapping between the simulator and the controller.

Simulator-side arrays use the simulator's joint order (`sim_joint_names`)
and quaternions as w, x, y, z (Isaac Lab); velocities in the base frame.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

import wbc_py


@dataclass
class NoiseCfg:
    lin_vel_noise: float = 0.02
    lin_vel_bias: float = 0.03
    ang_vel_noise: float = 0.02
    tilt_bias: float = 0.01
    joint_pos_noise: float = 0.002
    joint_vel_noise: float = 0.05
    torque_meas_noise: float = 0.3
    motor_strength_range: tuple = (0.9, 1.1)
    command_delay_prob: float = 0.5

    @staticmethod
    def none() -> "NoiseCfg":
        return NoiseCfg(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, (1.0, 1.0), 0.0)


def _quat_mul_wxyz(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    bw, bx, by, bz = b[..., 0], b[..., 1], b[..., 2], b[..., 3]
    return np.stack([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], axis=-1)


def _small_rotation_wxyz(rx: np.ndarray, ry: np.ndarray) -> np.ndarray:
    """Quaternion of a rotation by the vector (rx, ry, 0)."""
    angle = np.sqrt(rx * rx + ry * ry)
    s = np.where(angle > 1e-12, np.sin(0.5 * angle) / np.maximum(angle, 1e-12), 0.5)
    return np.stack([np.cos(0.5 * angle), rx * s, ry * s, np.zeros_like(rx)], axis=-1)


class WbcStack:
    def __init__(
        self,
        urdf_path: str,
        controller_yamls: Sequence[str],
        num_envs: int,
        sim_joint_names: Sequence[str],
        control_dt: float,
        noise: Optional[NoiseCfg] = None,
        overrides: Optional[dict] = None,
        num_threads: int = 0,
        seed: int = 0,
    ):
        params = wbc_py.load_params(controller_yamls)
        if overrides:
            wbc_py.config._merge(params, overrides)
        self.params = params
        self.config = wbc_py.build_config(params, control_rate=1.0 / control_dt)
        self.batch = wbc_py.make_batched(urdf_path, self.config, num_envs, num_threads)
        self.n = num_envs
        self.dt = control_dt
        self.noise = noise or NoiseCfg()
        self.rng = np.random.default_rng(seed)
        b = self.batch
        self.nj, self.nf = b.nj, b.nf

        sim_joint_names = list(sim_joint_names)
        missing = set(b.joint_names) - set(sim_joint_names)
        if missing:
            raise ValueError(f"simulator lacks controller joints {sorted(missing)}")
        idx = {name: i for i, name in enumerate(sim_joint_names)}
        # sim index of each Pinocchio-ordered joint / each config-ordered joint
        self.sim_from_pin = np.array([idx[j] for j in b.pinocchio_joint_names])
        self.sim_from_cfg = np.array([idx[j] for j in b.joint_names])
        self.n_sim_joints = len(sim_joint_names)

        self.effort_limit = np.asarray(b.effort_limits)  # config order
        self.time = np.zeros(num_envs)
        self.tau_applied = np.zeros((num_envs, self.nj))  # config order
        self.prev_cmd = None
        self.lin_vel_bias = np.zeros((num_envs, 3))
        self.tilt_quat = np.tile([1.0, 0.0, 0.0, 0.0], (num_envs, 1))
        self.motor_strength = np.ones((num_envs, 1))
        self.delayed = np.zeros(num_envs, dtype=bool)
        self.safety = np.zeros(num_envs, dtype=np.int8)
        self.commands = np.zeros((num_envs, 3))

    # ------------------------------------------------------------------ sizes
    @property
    def observation_size(self) -> int:
        return self.batch.observation_size

    @property
    def action_size(self) -> int:
        return self.batch.action_size

    @property
    def command_limits(self) -> np.ndarray:
        c = self.params["command"]
        return np.array([c["max_vx"], c["max_vy"], c["max_wz"]])

    def standing_pose(self, clearance: float = 0.0):
        """Base height above the ground and joint positions (sim order) of the
        controller's nominal stance."""
        q = np.asarray(self.batch.stand_configuration())
        joints = np.zeros(self.n_sim_joints)
        joints[self.sim_from_pin] = q[7:]
        return float(q[2]) + clearance, joints

    # --------------------------------------------------------------- state
    def _pin_state(self, ids, base_pos, quat_wxyz, lin_vel_b, ang_vel_b, joint_pos,
                   joint_vel, noisy: bool):
        k = len(ids)
        ns = self.noise
        quat = quat_wxyz
        lin, ang = lin_vel_b, ang_vel_b
        jp = joint_pos[:, self.sim_from_pin]
        jv = joint_vel[:, self.sim_from_pin]
        if noisy:
            r = self.rng
            quat = _quat_mul_wxyz(self.tilt_quat[ids], quat_wxyz)
            lin = lin + self.lin_vel_bias[ids] + r.normal(0, ns.lin_vel_noise, (k, 3))
            ang = ang + r.normal(0, ns.ang_vel_noise, (k, 3))
            jp = jp + r.normal(0, ns.joint_pos_noise, jp.shape)
            jv = jv + r.normal(0, ns.joint_vel_noise, jv.shape)
        q = np.concatenate([base_pos, quat[:, 1:4], quat[:, :1], jp], axis=1)
        v = np.concatenate([lin, ang, jv], axis=1)
        return q, v

    # --------------------------------------------------------------- API
    def reset(self, env_ids, base_pos, quat_wxyz, joint_pos, joint_vel=None):
        """Activates the controller of env_ids (robot standing on its feet)."""
        ids = np.asarray(env_ids, dtype=np.int64)
        k = len(ids)
        if k == 0:
            return
        ns, r = self.noise, self.rng
        self.time[ids] = 0.0
        self.tau_applied[ids] = 0.0
        self.lin_vel_bias[ids] = r.normal(0, ns.lin_vel_bias, (k, 3)) * [1, 1, 0]
        self.tilt_quat[ids] = _small_rotation_wxyz(r.normal(0, ns.tilt_bias, k),
                                                   r.normal(0, ns.tilt_bias, k))
        lo, hi = ns.motor_strength_range
        self.motor_strength[ids, 0] = r.uniform(lo, hi, k)
        self.delayed[ids] = r.random(k) < ns.command_delay_prob
        self.safety[ids] = 0
        if joint_vel is None:
            joint_vel = np.zeros_like(joint_pos)
        zeros = np.zeros((k, 3))
        q, v = self._pin_state(ids, base_pos, quat_wxyz, zeros, zeros, joint_pos,
                               joint_vel, noisy=False)
        self.batch.reset(ids, q, v)
        if self.prev_cmd is not None:
            for c in self.prev_cmd:
                c[ids] = 0.0

    def set_commands(self, commands: np.ndarray):
        self.commands = np.asarray(commands, dtype=np.float64)
        self.batch.set_commands(self.commands)

    def observe(self) -> np.ndarray:
        return self.batch.observe()

    def plan(self, actions: np.ndarray) -> np.ndarray:
        return self.batch.plan(np.asarray(actions, dtype=np.float32))

    def control(self, base_pos, quat_wxyz, lin_vel_b, ang_vel_b, joint_pos, joint_vel):
        """One WBC tick + drive model. Returns joint torques in sim order."""
        all_ids = np.arange(self.n)
        q, v = self._pin_state(all_ids, base_pos, quat_wxyz, lin_vel_b, ang_vel_b,
                               joint_pos, joint_vel, noisy=True)
        tau_meas = self.tau_applied + self.rng.normal(
            0, self.noise.torque_meas_noise, self.tau_applied.shape)
        cmd = list(self.batch.control(self.time, q, v, tau_meas))
        self.safety = cmd[5]
        cmd = cmd[:5]
        applied = cmd
        if self.prev_cmd is not None and self.delayed.any():
            d = self.delayed[:, None]
            applied = [np.where(d, p, c) for p, c in zip(self.prev_cmd, cmd)]
        self.prev_cmd = [c.copy() for c in cmd]
        tau_ff, q_des, v_des, kp, kd = applied
        # drive-side PD on the true joint state
        qj = joint_pos[:, self.sim_from_cfg]
        vj = joint_vel[:, self.sim_from_cfg]
        tau = tau_ff + kp * (q_des - qj) + kd * (v_des - vj)
        tau = np.clip(tau * self.motor_strength, -self.effort_limit, self.effort_limit)
        self.tau_applied = tau
        self.time += self.dt
        out = np.zeros((self.n, self.n_sim_joints))
        out[:, self.sim_from_cfg] = tau
        return out
