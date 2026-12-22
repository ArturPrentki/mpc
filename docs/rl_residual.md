# Residual RL on top of the MPC + WBC

(For a policy that replaces the MPC instead, see `docs/rl_wbc.md`.)

A learned policy corrects the SRBD MPC's references every planner tick
(50 Hz). The whole-body controller, the safety supervisor, the estimator and
the hardware side are unchanged. With the policy off, or its output at zero,
the robot runs the plain MPC exactly as before (unit-tested).

```
/vel_cmd ─► LocomotionPlanner ◄── residual ◄── policy (ONNX) ◄── observation
                 │  (gait, footholds, swing, SRBD MPC)                  ▲
                 ▼                                                       │
             Trajectory ─► WbcCore (WBIC, safety) ─► joint torques       │
                              state (InEKF) ────────────────────────────┘
```

## What the policy can change

Action: 12 numbers in [-1, 1] for the Go2 (2 nf + 4 in general), scaled by
`rl.limits.*`:

| Action | Effect | Limit (default) |
|---|---|---|
| foothold x, y per foot | added to the MPC's foothold (yaw frame) | 0.06 m |
| body height | added to the height reference | 0.04 m |
| body roll, pitch | orientation reference of the MPC | 0.15 rad |
| step height | added to the swing apex | 0.04 m |

The planner clamps every residual to these limits and treats NaN/Inf as
zero, whatever the network outputs. `rl.residual_scale` (0..1) scales the
residual at run time.

Observation (61 numbers for the Go2): base angular and linear velocity,
gravity direction, velocity command, joint positions and velocities, gait
phase per foot, planned contacts, walking flag, previous action. The layout
is defined in **one** place,
`whole_body_controller/include/whole_body_controller/rl/residual_policy.hpp`
(`ResidualPolicyIO`), and the same C++ builds it in training (through the
Python bindings) and on the robot. If you change it, bump
`kObservationVersion`. The controller refuses a policy whose
`rl.observation_version` or input/output sizes don't match.

## Pieces

| Path | What |
|---|---|
| `src/whole_body_controller/src/mpc/locomotion_planner.cpp` | `PlannerResidual` applied to footholds, height, roll/pitch, step height |
| `src/whole_body_controller/src/rl/residual_policy.cpp` | observation / action definition (`ResidualPolicyIO`) |
| `src/whole_body_controller/src/rl/onnx_policy.cpp` | ONNX Runtime inference (CPU, 1 thread) |
| `src/whole_body_controller/src/whole_body_controller.cpp` | runs the policy in the planner thread when `rl.enabled` |
| `src/whole_body_controller/python/` | `wbc_py`: pybind11 bindings, `BatchedLocomotion` (N robots in parallel, OpenMP) + the CPU test simulator |
| `rl/go2_residual/` | Isaac Lab task (`Isaac-Go2-Residual-v0`, `-Rough-v0`, `-Play-v0`) |
| `rl/go2_residual/stack.py` | the robot stack inside the simulator: estimator noise, drive model, joint mapping |
| `rl/scripts/` | `train.py`, `play.py` (wrap Isaac Lab's rsl_rl scripts), `check_policy.py` |
| `src/go2_description/config/go2_controllers_rl.yaml` | `rl.*` limits and scales (training and robot read the same file) |

The training environment builds its controller from
`go2_controllers.yaml` + `go2_controllers_rl.yaml`: gains, gait, MPC weights,
command limits, safety limits and the WBC rate (`update_rate`, 500 Hz) are
those of the robot. Change them there, not in the training code.

## 1. Install

Easiest: the training container in `rl/docker/` (Isaac Lab and everything
below in one image, see `rl/docker/README.md`). The rest of this section
installs into an existing Isaac Lab environment instead.

### Into an existing Isaac Lab environment

The GPU must work first (RDRC061: reboot, check `nvidia-smi`).

Same steps as `rl/docker/Dockerfile`. Pinocchio's C++ libraries go into a
separate folder, **not** into Isaac Sim's Python. Their pip packages require
NumPy >= 2 and would break Isaac Sim, which ships NumPy 1.x.

```bash
cd <repo>
./isaaclab.sh -p -c "import numpy; print('numpy==' + numpy.__version__)" | grep '^numpy==' > /tmp/constraints.txt
./isaaclab.sh -p -m pip install -c /tmp/constraints.txt pybind11 scikit-build-core pyyaml onnxruntime pytest
export WBC_DEPS_PREFIX=$HOME/wbc-deps
./isaaclab.sh -p -m pip install --target $WBC_DEPS_PREFIX libpinocchio cmeel-eigen cmeel-urdfdom-headers
./isaaclab.sh -p -m pip install -c /tmp/constraints.txt --no-build-isolation ./src/whole_body_controller/python
./isaaclab.sh -p -m pytest src/whole_body_controller/python/tests rl/tests -q
```

`isaaclab.sh` is in the Isaac Lab checkout. `WBC_DEPS_PREFIX` is needed only
while building: the module finds the libraries at that path afterwards, so
don't move the folder. The build fetches OSQP v0.6.3 and osqp-eigen from
GitHub. Outside Isaac Sim (any Python with NumPy 2), `pip install pin
cmeel-eigen cmeel-urdfdom-headers` into the same Python also works.

## 2. Train

```bash
export ISAACLAB_PATH=/workspace/isaaclab        # the Isaac Lab checkout
./isaaclab.sh -p rl/scripts/train.py --task Isaac-Go2-Residual-v0 --headless --num_envs 512
```

The MPC and WBC run on the CPU, one environment per core at a time. They
cost about 0.07 s of wall time per simulated second per environment on
4 cores. Plan for roughly 0.3 core-seconds per environment-second; for
512 environments that needs about 32 cores to keep up with real time. Use
fewer environments on smaller machines (`--num_envs 256`). The GPU is idle
most of the time, which is expected.

Logs show `Episode_Reward/*` per term. Things to watch:
- `track_lin_vel` / `track_ang_vel` rise above the plain MPC level (iteration 0 is close to the plain MPC);
- `action` stays small: a policy that saturates its residuals is fighting the MPC;
- `Episode_Termination/safety_trip` and `termination` go to ~0.

Then `Isaac-Go2-Residual-Rough-v0` (low steps, slopes, bumps), starting from
the flat policy with `--resume --load_run <run>` if wanted.

## 3. Export and check

```bash
./isaaclab.sh -p rl/scripts/play.py --task Isaac-Go2-Residual-Play-v0 --num_envs 16 --load_run <run>
#  -> logs/rsl_rl/go2_residual/<run>/exported/policy.onnx
python3 rl/scripts/check_policy.py logs/rsl_rl/go2_residual/<run>/exported/policy.onnx --out go2_policy_v1
python3 rl/scripts/check_policy.py go2_policy_v1.onnx --noisy
```

`check_policy.py` checks the sizes, then runs the policy through the robot's
C++ stack on a second simulator (the rigid-contact test simulator). It runs
standing, walking, turning and a push, next to the plain MPC, and exits
non-zero if the policy fails anywhere the MPC does not. `--out` writes
`go2_policy_v1.onnx` and a matching `go2_policy_v1.yaml` with the `rl.*`
parameters.

## 4. Mujoco (sim-to-sim with the real controller)

Build `whole_body_controller` with ONNX Runtime. CMake finds it as a package
or under `ONNXRUNTIME_ROOT`, and prints `residual RL policy enabled`. The
`Dockerfile` already installs ONNX Runtime; if CMake does not find it, pass
`--cmake-args -DONNXRUNTIME_ROOT=<prefix>`.

```bash
/root/unitree_mujoco/simulate/build/unitree_mujoco
ros2 launch go2_description launch.mujoco.py rl_policy:=<path>/go2_policy_v1.onnx
ros2 run quadruped_teleop teleop
ros2 topic echo /whole_body_controller/rl_action      # clipped actions, 50 Hz
ros2 param set /whole_body_controller rl.residual_scale 0.0   # A/B against the plain MPC
```

In Mujoco `residual_scale` defaults to 1.

## 5. Real Go2

Same procedure as `HANDOVER.md` section 4 (harness, e-stop, `release_sport_mode`,
`external_imu:=true` on the `wbic` branch), plus `rl_policy:=...`. On the
real robot `rl.residual_scale` **starts at 0**, which is the plain MPC with
the policy running and publishing.

1. Robot in the harness, standing, policy loaded, scale 0. Check
   `/whole_body_controller/rl_action` is published and finite.
2. Walk with scale 0 (plain MPC), then raise in steps while walking slowly:
   `ros2 param set /whole_body_controller rl.residual_scale 0.25`, then 0.5, then 1.0.
3. Set it back to 0 immediately if anything looks wrong. The safety supervisor
   and the tilt check stay active in every case.

## Notes and limits

- The policy is **blind**: no terrain perception. On stairs it can only
  learn generic robustness (step height, footholds, posture). Real stair
  climbing needs a height map in the observation (next version).
- The flat-ground MPC (`32db5da` on the GitHub branch, standing-only position
  weight) is independent of this. Merging it changes the MPC the policy was
  trained on, so retrain after merging.
- Gardo: the code is robot-independent (sizes come from the URDF/YAML), but
  there is no Gardo task yet. Copy `env_cfg.py` with Gardo's YAML and URDF.
- Isaac Sim gets a copy of the URDF with the fixed links merged into their
  parents (`go2_residual/sim_urdf.py`), so it has the same masses as the
  controller's model. The environment compares the two at start-up and stops
  if they differ by more than 2%.
- What is randomized: friction 0.4–1.2, base mass −0.5…+2 kg, pushes every
  5–10 s, estimator noise and biases, joint noise, motor strength ±10%, one
  tick of command delay half the time, torque-sensor noise (contact
  detection). Not randomized yet: joint friction/armature, IMU mounting,
  latency beyond one tick.
- Old RL code (`mpc/rl_src` in the Gitea history) was not reused; it targets
  the old WBC.
