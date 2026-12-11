# Handover: locomotion stack (Go2 / Gardo)

State at the hand-over: the stack walks on the **real Go2** (with the external
MicroStrain CV7 IMU) and in **Mujoco**, and **Gardo** runs in **Gazebo**. The
working version is tagged on the Gitea branch `wbic`. Next goal: **RL together
with the whole-body controller** (see the last section).

The full story of how the stack was rebuilt, with every bug fixed, is in
`docs/locomotion_rework.md`.

## 1. Where the code lives

| Repository | Branch | Role |
|---|---|---|
| Gitea `git.radmor.com.pl:3000/ROBOPIES/main` | `wbic` (tagged) | **Authoritative.** What runs on the robot. Layout: `description/`, `wbc/`, `estimation/`, `hardware/`, `teleop/`, `legacy/`, `docs/`, plus `Dockerfile` and `docker-compose.yml` at the root. |
| GitHub `ArturPrentki/mpc` | `main`, `claude/confident-bardeen-ht10d3` | Where the rework was developed (layout `src/<package>`). Synced into Gitea by copying packages. **Not identical to `wbic`**, see below. |
| GitHub `ArturPrentki/ahrs` | `real-imu-inekf-setup` | Setup of the CV7 IMU on the robot's Jetson: network fix, Jetson Docker image, driver config, `docs/SETUP.md`. |

Differences between `wbic` and the GitHub branch:

- In `wbic` but **not** on GitHub: `update_rate: 500` in both robots'
  controller configs, the `fastdds.xml` whitelist change (robot network
  added, if it was committed), README edits, `.continue/` removed from
  history.
- On the GitHub branch but **not** in `wbic`: commit `32db5da` (WIP,
  untested), which uses the stiff MPC position weight only while standing
  (section 7).

**Start a new session from `wbic`** (push it to a GitHub branch if the session
works on GitHub).

## 2. Architecture

```
/vel_cmd (Twist)
   │
whole_body_controller (one ros2_control controller)
   50 Hz thread: command ramp → GaitScheduler → footholds → swing curves
                 → SrbdMpc (convex MPC, single rigid body, OSQP) → Trajectory
   control loop (500 Hz now): contact modes → Wbic (prioritized WBC)
                 → SafetySupervisor → joint torques (+ PD in drives or software)
state_estimator: ContactInEKFEstimator (IMU + leg kinematics + /foot_contacts)
hardware: hardware_unitree_sdk2 (Go2 real / Mujoco), gz_ros2_control (Gardo)
```

Main code (`wbc/whole_body_controller` in `wbic`, `src/whole_body_controller` on GitHub):

| File | What |
|---|---|
| `src/robot_model.cpp` | robot from URDF + YAML (names, joint order mapping, nominal stance, CoM, inertia) |
| `src/dynamic_system.cpp` | M, nle, Jacobians, contact force estimate + detection |
| `src/wbic.cpp` | prioritized WBC: stance > orientation > position > swing > posture, then force QP |
| `src/trajectory_interpolator.cpp` | samples the planner trajectory by time; fades to standing |
| `src/safety_supervisor.cpp` | hold last command, then latched damping; tilt check |
| `src/wbc_core.cpp` | ROS-free pipeline that ties the above together |
| `src/mpc/*` | gait scheduler, swing curves, SRBD MPC, locomotion planner |
| `src/whole_body_controller.cpp` | ros2_control wrapper, MPC thread, topics |
| `config/whole_body_params.yaml` | every parameter with defaults and descriptions |
| `test/` | 36 tests: unit tests + closed-loop sim (rigid unilateral contacts) on Go2 and Gardo |

`wbc_core` (everything except the ROS wrapper) has **no ROS dependency**. That
matters for RL (section 8).

Conventions:
- Joint arrays in messages and interfaces: `joint_names` order. Feet: `foot_frames` order. `FootContactFlags` is fl, fr, rl, rr.
- `q`, `v`: Pinocchio layout. Base twist is local; feet are in the world frame.
- ROS 2 topics go over **Fast DDS** (`rmw_fastrtps_cpp`). The Unitree link (`rt/lowcmd`) uses the Unitree SDK's own **Cyclone DDS**, independent of ROS.

## 3. Machines

| Machine | Role | Notes |
|---|---|---|
| RDRC079 | development | `~/main` = Gitea clone; build Docker here; `~/mpc-github` = GitHub clone for syncing |
| RDRC061 | robot PC | `~/gardo-locomotion` (rsync of `~/main`), container `gardo-locomotion` via `docker-compose.override.yml`: own name/image, `ROS_DOMAIN_ID=37`, `runtime: runc` and `NVIDIA_VISIBLE_DEVICES=void` (the NVIDIA driver/library mismatch on that PC; remove after a reboot fixes `nvidia-smi`) |
| Jetson `192.168.123.18` | on the robot | runs only the CV7 driver (container `state-estimator-imu`, domain 37, `/imu/data_raw` at 500 Hz) |

Other containers on RDRC061 (`gardo-brains`, `gardo-isaaclab`, ...) belong to
others. Never run two controllers on the robot at once: the Unitree link
ignores `ROS_DOMAIN_ID`.

## 4. Running

**Go2 in Mujoco:**
```bash
/root/unitree_mujoco/simulate/build/unitree_mujoco
ros2 launch go2_description launch.mujoco.py
ros2 run quadruped_teleop teleop        # switches stand_up -> whole_body_controller
```

**Gardo in Gazebo:** `ros2 launch gardo_description launch.py`, then the teleop.

**Real Go2 with the CV7.** Robot in the harness, e-stop in hand:
1. Network: robot port `192.168.123.99/24`, `ping 192.168.123.161`. IMU check: `ros2 topic hz /imu/data_raw` (about 500 Hz).
2. `ros2 run hardware_unitree_sdk2 release_sport_mode <port>` (legs go limp; needed after every robot power-up).
3. `ros2 launch go2_description launch.mujoco.py real_robot:=true network_interface:=<port> external_imu:=true rviz:=false`. Keep the robot still about 4 s until `InEKF initialised`.
4. Check `ros2 topic echo /odom --once --field pose.pose` (z about 0.3, level), lower onto the feet, then the teleop.
5. Stop: Ctrl-C the teleop, `ros2 control switch_controllers --deactivate stand_up whole_body_controller`, then Ctrl-C the launch.

Pitfalls seen:
- **`fastdds.xml` allowed only `lo`**, which blocks topics from the Jetson. It must also list the robot-network address (or unset `FASTRTPS_DEFAULT_PROFILES_FILE`), then run `ros2 daemon stop`.
- **`ros2 topic hz`** has no `--no-daemon`; use `ros2 topic list --no-daemon`.
- **Root-owned files** after builds in Docker: `sudo chown -R $USER:$USER ~/main`.

## 5. Important parameters (robot controller YAMLs)

| Parameter | Value | Note |
|---|---|---|
| `controller_manager.update_rate` | 500 | tested in sim at 500 and 1000 Hz |
| `gait.cycle_time` / `duty_factor` / `phase_offsets` | 0.5 / 0.5 / [0, .5, .5, 0] | trot, no four-leg phase; try `duty_factor: 0.6` for smoother transfer / stairs |
| `gait.step_height`, `foothold.max_offset` | Go2 0.08 / 0.12, Gardo 0.10 / 0.18 | |
| `mpc.state_weights` | x, y = **30** in `wbic` | stiff everywhere; see section 7 |
| `command.push_recovery_velocity` | 0.15 m/s | standing: start catch steps above this |
| `command.timeout` | 0 (sim) / 0.5 (real overlay) | `teleop` publishes continuously; `keyboard_teleop` does not |
| `joint_gains.*`, `safety.*` | per robot | first things to tune on hardware |
| `go2_controllers_real.yaml`, `go2_controllers_cv7.yaml` | overlays | loaded by `real_robot:=true` / `external_imu:=true` |

## 6. Decisions and why

- **Simplified-body (SRBD) convex MPC instead of the Crocoddyl full-body MPC:** 50 Hz instead of 10, hard friction/force limits, always solvable (convex), mass-normalized weights carry over between robots. Crocoddyl could return later as a C++ planner feeding `/mpc_trajectory` (`mpc.enabled: false`).
- **Prioritized WBC (WBIC) instead of one weighted QP:** no fighting between goals, torque limits, safe failure handling.
- **External planner interface kept:** `mpc.enabled: false` follows `wbc_control_msgs/MpcTrajectory`.
- **CV7 as a separate `cv7_link`:** `imu_link` stays the built-in IMU (Mujoco/default); the CV7 is upside down, which the driver's `use_enu_frame: false` handles, so the link is not rotated.
- **Sport mode is released in a separate step** (`release_sport_mode`); the hardware plugin only checks it.
- **Fast DDS kept for ROS:** Cyclone would bring network-interface config back and risks two Cyclone copies in `ros2_control_node` (the Unitree SDK has its own).

## 7. Open items / not tested

- **Stairs:** the planner assumes flat ground (footholds at the stance feet height). With the position weight 30 everywhere, simulation stairs got worse. The fix is commit `32db5da` on the GitHub branch: weight 30 only while standing, walking back to 1 (`mpc.standing_position_weight`). It was **not built or tested**. Next step: build it, run the tests, compare stairs.
- **Four-leg overlap:** none at `duty_factor: 0.5`; 0.6 not tried yet.
- **Gardo:** only Gazebo. `DownThenStand` gains (250/20) and the WBC gains for Gardo are untuned. Never run on the real Gardo.
- **Estimator:** starts while the robot still hangs, and `auto_initial_pose` puts the feet at z = 0. It works, but activating it later (robot on its feet) would be cleaner.
- **RViz config** still has "ghost" displays of the old MPC; they show nothing.
- **Push recovery / standing anchor on hardware:** tested in sim; check pushes on the real Go2 carefully.

## 8. Next: RL with the WBC

Recommendation: **build on the current WBC**, don't start from scratch.

- `wbc_core` is ROS-free, so it can be wrapped (e.g. pybind11) and run inside the training simulator. The policy is then trained with the same WBC that runs on the robot, which is the key to sim-to-real transfer.
- The planner slot is clean: the MPC produces a `wbc::Trajectory` (body pose/twist, feet, contact flags, forces). An RL planner can produce the same thing next to it (e.g. a `planner: mpc | rl` parameter), with the ONNX runtime inside the controller like the MPC thread. Safety, contacts, both robots and the hardware side stay as they are.

The first decision is **what the policy outputs**:
1. **Body velocity/pose, footholds and contact timing** (replaces the MPC). The common RL + WBC split.
2. **Residuals on the MPC** (foothold/force corrections). Lowest risk, trains fast.
3. **Joint targets, no WBC:** pure RL, a different project.

Material: the old RL code (`mpc/rl_src`: `hierarchical_wbc`, `hybrid_wbc`, `wbc_ext/batched_wbc.cpp`, `policies/policy.onnx`) was removed in the cleanup but is in the Gitea history of `wbic` before that commit (`git log --oneline -- mpc/rl_src`). It was written against the old WBC, so use it for ideas only. The ONNX runtime is still in the `Dockerfile`. Training needs a working GPU (RDRC061: reboot first).
