"""Isaac Lab environment: a policy around the Go2's own controller stack.

Residual tasks: corrections to the MPC. Wbc tasks (rl.mode "wbc"): the same
loop without the MPC, plan() then turns the action into the WBC's reference.

Per environment step (50 Hz, = mpc.rate):
    actions -> WbcStack.plan()          residual -> SRBD MPC (C++, CPU)
    10 x physics step (500 Hz, = controller_manager.update_rate):
        WbcStack.control()              WBC (C++, CPU) + drive model
        -> joint effort targets         PhysX (GPU)
    observation = WbcStack.observe()    same C++ code as on the robot

The controller runs on the CPU (OpenMP over environments) while PhysX runs on
the GPU; the state crosses over once per physics step (N x 37 numbers).
"""

from __future__ import annotations

import math

import numpy as np
import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.envs import DirectRLEnv
from isaaclab.sensors import ContactSensor

from .env_cfg import Go2ResidualEnvCfg
from .stack import NoiseCfg, WbcStack


def _yaw_from_quat_wxyz(q: torch.Tensor) -> torch.Tensor:
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return torch.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class Go2ResidualEnv(DirectRLEnv):
    cfg: Go2ResidualEnvCfg

    def __init__(self, cfg: Go2ResidualEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        c = self.cfg
        noise = NoiseCfg(
            lin_vel_noise=c.lin_vel_noise, lin_vel_bias=c.lin_vel_bias,
            ang_vel_noise=c.ang_vel_noise, tilt_bias=c.tilt_bias,
            joint_pos_noise=c.joint_pos_noise, joint_vel_noise=c.joint_vel_noise,
            torque_meas_noise=c.torque_meas_noise,
            motor_strength_range=tuple(c.motor_strength_range),
            command_delay_prob=c.command_delay_prob)
        self.stack = WbcStack(
            c.urdf_path, c.controller_yamls, self.num_envs, self._robot.joint_names,
            control_dt=self.physics_dt, noise=noise, overrides=c.controller_overrides,
            num_threads=c.wbc_threads, seed=c.seed if c.seed is not None else 0)
        if self.stack.observation_size != c.observation_space or \
                self.stack.action_size != c.action_space:
            raise ValueError(
                f"cfg observation_space/action_space ({c.observation_space}, "
                f"{c.action_space}) must be ({self.stack.observation_size}, "
                f"{self.stack.action_size}) for this robot")
        mpc_rate = float(self.stack.params["mpc"]["rate"])
        if abs(self.step_dt - 1.0 / mpc_rate) > 1e-9:
            raise ValueError(f"policy step {self.step_dt} s must equal 1 / mpc.rate "
                             f"({1.0 / mpc_rate} s): adjust decimation / sim_dt")

        self._stand_height, stand_joints = self.stack.standing_pose(c.spawn_clearance)
        self._stand_joints = torch.tensor(stand_joints, device=self.device,
                                          dtype=torch.float32)
        self._feet, foot_names = self._contact.find_bodies(c.foot_body_regex)
        self._fall_bodies, _ = self._contact.find_bodies(c.fall_body_regex)
        # same foot order as the contact sensor
        self._feet_robot, _ = self._robot.find_bodies(foot_names, preserve_order=True)
        assert len(self._feet) == self.stack.nf, "foot bodies not found"

        # The simulated robot must weigh what the controller thinks it does
        # (default_mass: before randomization)
        sim_mass = float(self._robot.data.default_mass[0].sum())
        wbc_mass = float(self.stack.batch.total_mass)
        print(f"[INFO] Robot mass: simulator {sim_mass:.2f} kg, controller {wbc_mass:.2f} kg")
        if abs(sim_mass - wbc_mass) > 0.02 * wbc_mass:
            text = (f"the simulated robot weighs {sim_mass:.2f} kg but the controller's "
                    f"model {wbc_mass:.2f} kg")
            if c.robot_asset == "urdf":
                raise ValueError(text)
            print(f"[WARN] {text}")

        n, na = self.num_envs, self.stack.action_size
        self._actions = torch.zeros(n, na, device=self.device)
        self._prev_actions = torch.zeros_like(self._actions)
        self._commands = torch.zeros(n, 3, device=self.device)
        self._command_timer = torch.zeros(n, device=self.device)
        # What the reward tracks: the command after the planner's acceleration
        # limit (LocomotionPlanner ramps it the same way). Tracking the raw
        # command would reward jumping off as hard as possible.
        self._ramped_commands = torch.zeros(n, 3, device=self.device)
        ramp = self.stack.params["command"]
        self._command_step = self.step_dt * torch.tensor(
            [ramp["max_lin_acc"], ramp["max_lin_acc"], ramp["max_yaw_acc"]],
            device=self.device, dtype=torch.float32)
        self._cmd_limits = torch.tensor(self.stack.command_limits, device=self.device,
                                        dtype=torch.float32)
        self._mpc_failed = torch.zeros(n, device=self.device)
        self._safety_tripped = torch.zeros(n, dtype=torch.bool, device=self.device)
        self._max_tilt = float(self.stack.params["safety"]["max_tilt"])
        self._episode_sums = {}
        self.stack.set_commands(np.zeros((n, 3)))
        self._reset_controller(torch.arange(n, device=self.device))

    # ------------------------------------------------------------------ scene
    def _setup_scene(self):
        self._robot = Articulation(self.cfg.robot)
        self.scene.articulations["robot"] = self._robot
        self._contact = ContactSensor(self.cfg.contact_sensor)
        self.scene.sensors["contact_sensor"] = self._contact
        self.cfg.terrain.num_envs = self.scene.cfg.num_envs
        self.cfg.terrain.env_spacing = self.scene.cfg.env_spacing
        self._terrain = self.cfg.terrain.class_type(self.cfg.terrain)
        self.scene.clone_environments(copy_from_source=False)
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=[self.cfg.terrain.prim_path])
        light = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75))
        light.func("/World/Light", light)

    # ---------------------------------------------------------------- helpers
    def _np(self, t: torch.Tensor) -> np.ndarray:
        return t.detach().to("cpu", torch.float64).numpy()

    def _sim_state(self):
        d = self._robot.data
        return (self._np(d.root_link_pos_w), self._np(d.root_link_quat_w),
                self._np(d.root_link_lin_vel_b), self._np(d.root_link_ang_vel_b),
                self._np(d.joint_pos), self._np(d.joint_vel))

    def _resample_commands(self, env_ids: torch.Tensor):
        k = len(env_ids)
        if k == 0:
            return
        lim = self._cmd_limits * self.cfg.command_range_scale
        cmd = (torch.rand(k, 3, device=self.device) * 2.0 - 1.0) * lim
        stand = torch.rand(k, device=self.device) < self.cfg.standing_fraction
        cmd[stand] = 0.0
        self._commands[env_ids] = cmd
        lo, hi = self.cfg.command_resample_s
        self._command_timer[env_ids] = lo + (hi - lo) * torch.rand(k, device=self.device)

    def _reset_controller(self, env_ids: torch.Tensor):
        """Places the robots standing on their feet and activates the WBC."""
        k = len(env_ids)
        if k == 0:
            return
        root = self._robot.data.default_root_state[env_ids].clone()
        root[:, :3] = self._terrain.env_origins[env_ids]
        root[:, 2] += self._stand_height
        yaw = (torch.rand(k, device=self.device) * 2.0 - 1.0) * math.pi
        root[:, 3] = torch.cos(0.5 * yaw)
        root[:, 4:6] = 0.0
        root[:, 6] = torch.sin(0.5 * yaw)
        root[:, 7:] = 0.0
        joint_pos = self._stand_joints.unsqueeze(0).repeat(k, 1)
        joint_vel = torch.zeros_like(joint_pos)
        self._robot.write_root_pose_to_sim(root[:, :7], env_ids)
        self._robot.write_root_velocity_to_sim(root[:, 7:], env_ids)
        self._robot.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)
        self.stack.reset(self._np(env_ids).astype(np.int64), self._np(root[:, :3]),
                         self._np(root[:, 3:7]), self._np(joint_pos), self._np(joint_vel))
        self._actions[env_ids] = 0.0
        self._prev_actions[env_ids] = 0.0
        self._ramped_commands[env_ids] = 0.0
        self._safety_tripped[env_ids] = False
        self._resample_commands(env_ids)
        self.stack.set_commands(self._np(self._commands))

    # --------------------------------------------------------------- stepping
    def _pre_physics_step(self, actions: torch.Tensor):
        self._prev_actions[:] = self._actions
        self._actions[:] = actions.clamp(-1.0, 1.0)
        self._command_timer -= self.step_dt
        expired = (self._command_timer <= 0.0).nonzero(as_tuple=False).flatten()
        if len(expired) > 0:
            self._resample_commands(expired)
            self.stack.set_commands(self._np(self._commands))
        self._ramped_commands += torch.clamp(self._commands - self._ramped_commands,
                                             -self._command_step, self._command_step)
        ok = self.stack.plan(self._actions.detach().cpu().numpy())
        self._mpc_failed[:] = torch.from_numpy(~ok).to(self.device, torch.float32)

    def _apply_action(self):
        tau = self.stack.control(*self._sim_state())
        self._robot.set_joint_effort_target(
            torch.from_numpy(tau).to(self.device, torch.float32))
        self._safety_tripped |= torch.from_numpy(self.stack.safety == 2).to(self.device)

    # ----------------------------------------------------------- observations
    def _get_observations(self) -> dict:
        obs = torch.from_numpy(self.stack.observe()).to(self.device)
        d = self._robot.data
        forces = self._contact.data.net_forces_w[:, self._feet, 2]
        contact = (forces > 1.0).float()
        privileged = torch.cat([
            d.root_link_lin_vel_b * 2.0,                          # true velocity
            contact,                                              # true contacts
            (d.root_link_pos_w[:, 2:3] - self._terrain.env_origins[:, 2:3]
             - self._stand_height + self.cfg.spawn_clearance) * 10.0,
            torch.from_numpy(self.stack.motor_strength).to(self.device, torch.float32),
            torch.from_numpy(self.stack.lin_vel_bias[:, :2]).to(self.device,
                                                                 torch.float32) * 10.0,
        ], dim=-1)  # 11 values
        return {"policy": obs, "critic": torch.cat([obs, privileged], dim=-1)}

    # ---------------------------------------------------------------- rewards
    def _get_rewards(self) -> torch.Tensor:
        c, d = self.cfg, self._robot.data
        yaw = _yaw_from_quat_wxyz(d.root_link_quat_w)
        vw = d.root_link_lin_vel_w
        cy, sy = torch.cos(yaw), torch.sin(yaw)
        v_yaw = torch.stack([cy * vw[:, 0] + sy * vw[:, 1],
                             -sy * vw[:, 0] + cy * vw[:, 1]], dim=-1)
        lin_err = torch.sum((self._ramped_commands[:, :2] - v_yaw) ** 2, dim=1)
        ang_err = (self._ramped_commands[:, 2] - d.root_link_ang_vel_w[:, 2]) ** 2

        forces = self._contact.data.net_forces_w[:, self._feet, 2]
        in_contact = forces > 1.0
        height_err = (d.root_link_pos_w[:, 2] - self._terrain.env_origins[:, 2]
                      - self._stand_height + c.spawn_clearance)
        foot_vel = d.body_lin_vel_w[:, self._feet_robot, :2]
        slip = torch.sum(torch.sum(foot_vel ** 2, dim=-1) * in_contact, dim=1)

        terms = {
            "track_lin_vel": c.rew_track_lin_vel * torch.exp(-lin_err / c.track_sigma),
            "track_ang_vel": c.rew_track_ang_vel * torch.exp(-ang_err / c.track_sigma_ang),
            "lin_vel_z": c.rew_lin_vel_z * d.root_link_lin_vel_b[:, 2] ** 2,
            "ang_vel_xy": c.rew_ang_vel_xy * torch.sum(d.root_link_ang_vel_b[:, :2] ** 2, 1),
            "flat_orientation": c.rew_flat_orientation * torch.sum(
                d.projected_gravity_b[:, :2] ** 2, 1),
            "action": c.rew_action * torch.sum(self._actions ** 2, 1),
            "action_rate": c.rew_action_rate * torch.sum(
                (self._actions - self._prev_actions) ** 2, 1),
            "torque": c.rew_torque * torch.sum(d.applied_torque ** 2, 1),
            "foot_slip": c.rew_foot_slip * slip,
            "base_height": c.rew_base_height * height_err ** 2,
            "no_contact": c.rew_no_contact * (~in_contact.any(dim=1)).float(),
            "mpc_failure": c.rew_mpc_failure * self._mpc_failed,
        }
        terms = {k: v * self.step_dt for k, v in terms.items()}
        terms["termination"] = c.rew_termination * self.reset_terminated.float()
        reward = sum(terms.values())
        for k, v in terms.items():
            self._episode_sums.setdefault(k, torch.zeros(self.num_envs, device=self.device))
            self._episode_sums[k] += v
        return reward

    # ------------------------------------------------------------------ dones
    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        hist = self._contact.data.net_forces_w_history[:, :, self._fall_bodies]
        fell = torch.any(torch.max(torch.norm(hist, dim=-1), dim=1)[0] > 1.0, dim=1)
        tilted = self._robot.data.projected_gravity_b[:, 2] > -math.cos(self._max_tilt)
        died = fell | tilted | self._safety_tripped
        return died, time_out

    def _reset_idx(self, env_ids: torch.Tensor | None):
        if env_ids is None or len(env_ids) == self.num_envs:
            env_ids = self._robot._ALL_INDICES
        extras = {}
        for k, v in self._episode_sums.items():
            extras[f"Episode_Reward/{k}"] = torch.mean(v[env_ids]) / self.max_episode_length_s
            v[env_ids] = 0.0
        extras["Episode_Termination/safety_trip"] = torch.count_nonzero(
            self._safety_tripped[env_ids]).item()
        self.extras["log"] = extras
        self._robot.reset(env_ids)
        super()._reset_idx(env_ids)
        if len(env_ids) == self.num_envs:
            # spread resets so that not all episodes end together
            self.episode_length_buf[:] = torch.randint_like(
                self.episode_length_buf, high=int(self.max_episode_length))
        self._reset_controller(env_ids)
