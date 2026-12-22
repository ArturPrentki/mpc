# Legged locomotion stack (ROS 2 Jazzy)
```
/vel_cmd (Twist)
     │
     ▼
whole_body_controller  ── one ros2_control controller ──────────────────────
  │  50 Hz thread : gait ─► footholds ─► swing ─► convex MPC (single rigid body)
  │                                                    │ body + feet + forces
  │  1 kHz loop   : contact modes ─► prioritized WBC (WBIC) ─► safety ─► joint torques
  ▼
hardware (Unitree SDK2 / Mujoco / Gazebo)      state_estimator (InEKF / cheater)
```

## Packages (`src/`)

| Package | Purpose |
|---|---|
| `whole_body_controller` | Locomotion controller: convex MPC planner + prioritized whole-body control. See its README |
| `wbc_control_msgs` | Messages: robot/target state, foot contact flags, external trajectories |
| `quadruped_estimators` | Base state estimation (contact-aided InEKF, cheater estimator for simulation) |
| `stand_up_pkg` | Stand-up controllers used before walking |
| `hardware_unitree_sdk2` | ros2_control hardware interface for Unitree robots |
| `go2_description`, `gardo_description` | URDF/xacro, controller configs and launch files |
| `quadruped_teleop` | Keyboard teleops publishing `/vel_cmd` |

Old planners are kept in `legacy/` (not built).

## Build and test

```bash
colcon build --symlink-install
```

## Run

Launch a robot; it stands up, and `whole_body_controller` is loaded inactive:

```bash
ros2 launch go2_description launch.mujoco.py   # Go2, Mujoco / real robot
```

Then start the teleop. It switches `stand_up` → `whole_body_controller` and
back on Ctrl-C; hold w/a/s/d/q/e to walk:

```bash
ros2 run quadruped_teleop teleop
```

## Real Go2

**1. Switch off sport mode.** Put the robot on a stand or lay it down with the
remote first: the motors go limp when sport mode is released, so a standing
Go2 drops.

```bash
ros2 run hardware_unitree_sdk2 release_sport_mode enx08beac225241
```

It retries for up to about 25 s and exits once the robot reports
`Sport mode is off`. Wait for the legs to be fully limp before the next step.
Sport mode stays off until the robot is restarted.

**2. Launch**, with the robot still for the first second (IMU calibration).
Keep the area clear: `stand_up` starts as soon as the controllers are up.

```bash
ros2 launch go2_description launch.mujoco.py real_robot:=true network_interface:=enx08beac225241
```

The log should show `Sport mode is off, low-level control enabled`. If sport
mode is still on, or the robot cannot be reached, the hardware refuses to
start and says why.

The port and mode can also come from the environment
(`UNITREE_NETWORK_INTERFACE=enx08beac225241`, `UNITREE_DOMAIN=0` selects the
real robot); launch arguments override them, `real_robot:=false` always runs
Mujoco on `lo`, and the launch prints which mode it picked.

**3. Walk** with the teleop (switches `stand_up` → `whole_body_controller`;
releasing the keys stops the robot, and the controller stops on its own if
commands stop for 0.5 s):

```bash
ros2 run quadruped_teleop teleop
```

Ctrl-C in the teleop switches back to `stand_up`. To stop the motors
completely, deactivate the controllers or stop the launch; the
`whole_body_controller` damps the joints when deactivated.

### External IMU (MicroStrain 3DM-CV7)

The Go2 can use a CV7 mounted on top of the trunk instead of its built-in
IMU. The CV7 is plugged into the robot's Jetson, which runs only the
MicroStrain driver (`config/microstrain.yml`; setup of the Jetson image,
network and driver: `docs/SETUP.md` on the `real-imu-inekf-setup` branch of
`ArturPrentki/ahrs`). The driver publishes `/imu/data_raw` at 500 Hz; the
estimator reads it from the topic.

- **Same ROS domain** as the Jetson (37): set `ROS_DOMAIN_ID=37` in the
  container that runs the stack. The Jetson runs nothing else, so there is no
  clash.
- **DDS must reach the network:** `fastdds.xml` only allows `lo`. If the
  container uses it (`echo $FASTRTPS_DEFAULT_PROFILES_FILE`), the IMU topic
  never arrives; unset the variable or add the port to the Jetson in
  `interfaceWhiteList`.
- Check the stream before starting: `ros2 topic hz /imu/data_raw`
  (about 500 Hz).

Launch with `external_imu:=true` (after releasing sport mode as above):

```bash
ros2 launch go2_description launch.mujoco.py real_robot:=true network_interface:=enx08beac225241 external_imu:=true
```

The estimator then uses `/imu/data_raw` and the `cv7_link` frame (x −0.05 m,
z +0.099 m from the trunk; the upside-down mounting is handled by the driver
with `use_enu_frame: false`). It calibrates for 4 s when it starts: keep the
robot completely still until `InEKF initialised` appears in the log.

## Residual RL (learned corrections on top of the MPC)

A policy trained in Isaac Lab with the robot's own MPC + WBC in the loop
corrects footholds, body height, roll/pitch and step height. Training, export,
checks and the hardware roll-out are in [`docs/rl_residual.md`](docs/rl_residual.md):

```bash
ros2 launch go2_description launch.mujoco.py rl_policy:=<policy.onnx>
```

### RL + WBC (without the MPC)

The policy can also replace the MPC and command the whole-body controller
directly (base acceleration, footholds, step timing), see
[`docs/rl_wbc.md`](docs/rl_wbc.md):

```bash
ros2 launch go2_description launch.mujoco.py rl_mode:=wbc rl_policy:=<policy.onnx>
```
