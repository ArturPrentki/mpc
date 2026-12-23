"""Configuration of the Go2 residual-RL environment (Isaac Lab, direct workflow).

The controller stack inside the environment is configured from the robot's
own ROS YAML files (go2_controllers.yaml + go2_controllers_rl.yaml), so the
trained policy sees the same planner, WBC, gains, limits and rates as on the
robot. Only training-specific settings live here.
"""

from __future__ import annotations

import os

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.envs import DirectRLEnvCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim import PhysxCfg, SimulationCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass

from .sim_urdf import simulation_urdf

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
GO2_DESCRIPTION = os.path.join(REPO, "src", "go2_description")


def go2_robot_cfg(urdf_path: str) -> ArticulationCfg:
    """Go2 from the same URDF the WBC uses (masses/inertias match its model).

    urdf_path is the output of simulation_urdf(): links on fixed joints are
    already merged into their parents, except the *_foot links, which must
    survive the import for contact sensing (merge_fixed_joints=False).
    The drives are torque-controlled: zero PhysX gains, the environment
    computes tau = tau_ff + kp (q_des - q) + kd (v_des - v) itself, like the
    Unitree drives do with the WBC's command.
    """
    return ArticulationCfg(
        prim_path="/World/envs/env_.*/Robot",
        spawn=sim_utils.UrdfFileCfg(
            asset_path=urdf_path,
            fix_base=False,
            merge_fixed_joints=False,
            make_instanceable=True,
            activate_contact_sensors=True,
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(
                    stiffness=0.0, damping=0.0)),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                # deg/s (64 rad/s). 100 here once slowed the swinging legs
                max_angular_velocity=3666.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=4,
                solver_velocity_iteration_count=1,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.35),
            joint_pos={".*_hip_joint": 0.0, ".*_thigh_joint": 0.8, ".*_calf_joint": -1.5},
        ),
        actuators={
            # Torque pass-through; limits are applied by the environment from
            # the URDF effort limits (the same the WBC uses).
            "legs": ImplicitActuatorCfg(
                joint_names_expr=[".*"],
                stiffness=0.0,
                damping=0.0,
                effort_limit_sim=100.0,
                velocity_limit_sim=30.0,
                armature=0.01,
                friction=0.0,
            ),
        },
    )


@configclass
class EventCfg:
    """Domain randomization (the reset itself is done by the environment)."""

    physics_material = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "static_friction_range": (0.4, 1.2),
            "dynamic_friction_range": (0.4, 1.0),
            "restitution_range": (0.0, 0.1),
            "num_buckets": 64,
        },
    )
    add_base_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="base"),
            # CV7 IMU, cables, payload; the WBC model does not know about it
            "mass_distribution_params": (-0.5, 2.0),
            "operation": "add",
        },
    )
    push_robot = EventTerm(
        func=mdp.push_by_setting_velocity,
        mode="interval",
        interval_range_s=(5.0, 10.0),
        params={"velocity_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5)}},
    )


@configclass
class Go2ResidualEnvCfg(DirectRLEnvCfg):
    # --- controller stack (read from the ROS configuration) -----------------
    controller_yamls: list = [
        os.path.join(GO2_DESCRIPTION, "config", "go2_controllers.yaml"),
        os.path.join(GO2_DESCRIPTION, "config", "go2_controllers_rl.yaml"),
    ]
    # Overrides of the YAML for training, e.g. {"command": {"max_vx": 0.8}}
    controller_overrides: dict = {}
    urdf_path: str = os.path.join(GO2_DESCRIPTION, "urdf", "go2_description.urdf")
    # "urdf": spawn from urdf_path (same model as the WBC, recommended);
    # "isaaclab": Isaac Lab's stock Go2 USD (fallback if the URDF import
    # causes trouble; its masses differ slightly from the WBC's model)
    robot_asset: str = "urdf"
    wbc_threads: int = 0  # 0 = all cores

    # --- timing: WBC at the robot's update_rate, policy at the MPC rate -----
    sim_dt: float = 0.002            # 500 Hz = controller_manager.update_rate
    decimation = 10                  # 50 Hz = mpc.rate
    episode_length_s = 20.0

    # Go2: 61 observations, 12 actions (checked against the C++ at start-up)
    observation_space = 61
    action_space = 12
    state_space = 61 + 11            # critic: policy obs + privileged terms

    sim: SimulationCfg = SimulationCfg(
        dt=0.002,
        render_interval=10,
        physx=PhysxCfg(bounce_threshold_velocity=0.2),
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
        ),
    )
    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
        ),
    )
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=512, env_spacing=2.5, replicate_physics=True)
    robot: ArticulationCfg = go2_robot_cfg(
        os.path.join(GO2_DESCRIPTION, "urdf", "go2_description.urdf"))
    contact_sensor: ContactSensorCfg = ContactSensorCfg(
        prim_path="/World/envs/env_.*/Robot/.*", history_length=3,
        track_air_time=True)
    events: EventCfg = EventCfg()

    foot_body_regex: str = ".*_foot"
    # Ground contact of any of these ends the episode (fall)
    fall_body_regex: str = "base|Head.*|.*_hip|.*_thigh"
    spawn_clearance: float = 0.025   # [m] feet start this far above the ground

    # --- commands --------------------------------------------------------------
    command_resample_s: tuple = (4.0, 10.0)
    standing_fraction: float = 0.15  # zero command (standing, pushes)
    # Fraction of the planner limits (command.max_*) sampled
    command_range_scale: float = 1.0

    # --- sim-to-real: estimator and drive models -----------------------------
    # The WBC and the policy get a noisy state, like the InEKF's
    lin_vel_noise: float = 0.02      # [m/s] white
    lin_vel_bias: float = 0.03       # [m/s] per episode
    ang_vel_noise: float = 0.02      # [rad/s]
    tilt_bias: float = 0.01          # [rad] per episode roll/pitch error
    joint_pos_noise: float = 0.002   # [rad]
    joint_vel_noise: float = 0.05    # [rad/s]
    torque_meas_noise: float = 0.3   # [Nm] drives' torque estimate
    motor_strength_range: tuple = (0.9, 1.1)
    command_delay_prob: float = 0.5  # P(drive applies the previous tick's command)

    # --- rewards (per second; multiplied by step_dt) -------------------------
    rew_track_lin_vel: float = 1.5
    rew_track_ang_vel: float = 0.75
    track_sigma: float = 0.25
    track_sigma_ang: float = 0.25
    rew_lin_vel_z: float = -1.0
    rew_ang_vel_xy: float = -0.05
    rew_flat_orientation: float = -1.0
    rew_action: float = -0.05        # stay close to the MPC
    rew_action_rate: float = -0.02
    rew_torque: float = -2.0e-5
    rew_foot_slip: float = -0.1
    rew_base_height: float = 0.0     # squared deviation from the nominal height [m]
    rew_no_contact: float = 0.0      # all feet off the ground
    rew_mpc_failure: float = -1.0
    rew_termination: float = -20.0   # one-off on falls / safety trips

    def __post_init__(self):
        if self.robot_asset == "isaaclab":
            from isaaclab_assets.robots.unitree import UNITREE_GO2_CFG

            self.robot = UNITREE_GO2_CFG.replace(
                prim_path="/World/envs/env_.*/Robot",
                actuators={"legs": self.robot.actuators["legs"]})
        else:
            self.robot.spawn.asset_path = simulation_urdf(self.urdf_path)
        self.sim.dt = self.sim_dt
        self.sim.render_interval = self.decimation


def _use_rough_terrain(cfg):
    """Go2-sized obstacles: low steps, mild slopes and bumps."""
    from isaaclab.terrains.config.rough import ROUGH_TERRAINS_CFG

    gen = ROUGH_TERRAINS_CFG.copy()
    gen.curriculum = False
    gen.num_rows, gen.num_cols = 8, 16
    gen.sub_terrains["pyramid_stairs"].step_height_range = (0.02, 0.08)
    gen.sub_terrains["pyramid_stairs_inv"].step_height_range = (0.02, 0.08)
    gen.sub_terrains["boxes"].grid_height_range = (0.01, 0.05)
    gen.sub_terrains["random_rough"].noise_range = (0.01, 0.04)
    cfg.terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="generator",
        terrain_generator=gen,
        max_init_terrain_level=None,
        collision_group=-1,
        physics_material=cfg.terrain.physics_material,
    )


@configclass
class Go2ResidualRoughEnvCfg(Go2ResidualEnvCfg):
    """Blind locomotion on mild rough terrain (the MPC assumes flat ground)."""

    def __post_init__(self):
        super().__post_init__()
        _use_rough_terrain(self)


@configclass
class Go2ResidualPlayEnvCfg(Go2ResidualEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 32
        self.events.push_robot = None


# --------------------------------------------------------------- RL + WBC ---
@configclass
class Go2WbcEnvCfg(Go2ResidualEnvCfg):
    """RL + WBC without the MPC (docs/rl_wbc.md).

    Same environment; rl.mode "wbc" in the YAML switches the C++ planner to
    the policy's base acceleration, footholds and step timing.
    """

    controller_yamls: list = [
        os.path.join(GO2_DESCRIPTION, "config", "go2_controllers.yaml"),
        os.path.join(GO2_DESCRIPTION, "config", "go2_controllers_rl_wbc.yaml"),
    ]
    observation_space = 76
    action_space = 23
    state_space = 76 + 11

    # The first policy (action and rate cost 0.01, no height or contact terms)
    # kept several actions at their limits and started walking by stretching
    # the legs until the feet came off. Fine in PhysX, but it tipped over in
    # check_policy.py. The trot (zero action) walks by itself, so large
    # actions must pay off.
    rew_action: float = -0.05
    rew_action_rate: float = -0.03
    rew_base_height: float = -50.0
    rew_no_contact: float = -2.0
    # With 0.25, a yaw rate error of 0.08 rad/s costs only 2.5%
    track_sigma_ang: float = 0.05


@configclass
class Go2WbcRoughEnvCfg(Go2WbcEnvCfg):
    """Blind RL + WBC on mild rough terrain."""

    rew_base_height: float = 0.0  # the ground height under the robot varies

    def __post_init__(self):
        super().__post_init__()
        _use_rough_terrain(self)


@configclass
class Go2WbcPlayEnvCfg(Go2WbcEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 32
        self.events.push_robot = None
