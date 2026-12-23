# RL + WBC (without the MPC)

The policy replaces the MPC: every planner tick (50 Hz) it decides how the
body should accelerate, where and when the feet land, and the whole-body
controller turns that into joint torques at 500 Hz. The WBC's solver, the
safety supervisor and the estimator are the same as with the MPC.

```
/vel_cmd ─► gait, footholds, swing ◄── action ◄── policy (ONNX) ◄── observation
                 │  (no MPC)                                              ▲
                 ▼                                                         │
             Trajectory ─► WbcCore (WBIC, safety) ─► joint torques         │
                              state (InEKF) ──────────────────────────────┘
```

The residual version on top of the MPC (`docs/rl_residual.md`) is unchanged
and stays the default. `rl.mode` selects between them: `residual` or `wbc`.
Install, training container and hardware procedure are the same; this page
lists what differs.

## What the policy controls

Action: 23 numbers in [-1, 1] for the Go2 (3 nf + 11), scaled by
`rl.limits.*` in `go2_controllers_rl_wbc.yaml` and clamped by the planner:

| Action | Effect | Limit |
|---|---|---|
| foothold x, y per foot | added to the velocity-based foothold | 0.12 m |
| body height | height reference | 0.06 m |
| body roll, pitch | orientation reference | 0.3 rad |
| step height | added to the swing apex | 0.06 m |
| base linear acceleration (3) | feed-forward of the WBC's base task | 4 m/s² |
| base angular acceleration (3) | feed-forward of the WBC's base task | 15 rad/s² |
| touchdown height per foot | above/below the estimated ground | 0.05 m |
| stepping frequency | relative change, keeps each foot's phase | ±30 % |

Observation (76 numbers): as in the residual version plus the detected
contact of each foot.

## Zero action is a trot, not a fall

With the action at zero the planner still steps: velocity-based footholds,
the swing curve, and the WBC holding the body. That is where training starts
and what `rl.residual_scale` 0 gives. On the CPU test simulator (rigid
contacts, no slip) this trot walks forward, backward, sideways and turns up
to the command limits, takes a 0.5 m/s push and climbs a 4 cm step, with and
without the sensor noise model.

It needs quicker steps and stronger foothold feedback than the MPC, because
nothing plans ahead for the two-foot phases (`gait.cycle_time` 0.4,
`foothold.feedback_gain` 0.8 in `go2_controllers_rl_wbc.yaml`). With the MPC's
settings it falls after a push.

Unlike the residual version, scale 0 is **not** the controller you know from
the robot. It has not been on hardware or in Mujoco.

## Early touchdown

`contact_detection.early_touchdown` (on in this mode, off otherwise): a foot
that hits the ground during its planned swing becomes a stance foot at once.
The contact force estimate alone can't decide this, since it neglects the
leg's inertia and reports contact at the swing apex. The foot must also stop
following its descending reference for `stall_time`.

## Train, check, run

```bash
./isaaclab.sh -p rl/scripts/train.py --task Isaac-Go2-Wbc-v0 --headless --num_envs 512
./isaaclab.sh -p rl/scripts/play.py --task Isaac-Go2-Wbc-Play-v0 --num_envs 16 --load_run <run>
python3 rl/scripts/check_policy.py logs/rsl_rl/go2_wbc/<run>/exported/policy.onnx --mode wbc --out go2_wbc_v1
```

`Isaac-Go2-Wbc-Rough-v0` is the same on low steps, slopes and bumps. The
checker compares the policy with the plain MPC and with the zero-action trot:
a policy that doesn't beat the trot has learned nothing useful.

If the checker reports a failure, `rl/scripts/diagnose_policy.py <policy.onnx>`
prints a time line of the full-speed start, the success rate at each speed over
several noisy runs, and which group of actions causes the failure.

Both scripts simulate a reflected motor inertia of 0.01 kg m^2 per joint, like
Isaac Sim (`armature` in `env_cfg.py`); the controller's model has none. It
triples the inertia the knee motor sees. Try `--armature 0` and `0.02` too: the
real value isn't known exactly.

The first policy (3000 iterations, reward 40.7) tipped over there at full
speed: it started with maximum forward acceleration, step length and body
height, until the feet came off. Hence the smaller action limits, the costs on
actions, body height and flight, and a reward that tracks the speed command
after the planner's acceleration limit.

The controller stack costs about half as much CPU per environment as with the
MPC, so roughly twice as many environments fit on the same cores.

Mujoco, then the robot (`HANDOVER.md` section 4, harness first):

```bash
ros2 launch go2_description launch.mujoco.py rl_mode:=wbc rl_policy:=<path>/go2_wbc_v1.onnx
```

In Mujoco the scale defaults to 1, on the real robot to 0. Test scale 0
(the trot) in Mujoco before the robot sees it. To go back to the MPC, restart
the launch without `rl_mode`; it can't be switched while running.

## Limits

- Blind, like the residual version.
- The friction limits assume level ground. Fine for mild terrain, wrong on
  steep slopes.
- Tilting past `safety.max_tilt` latches damping, so the policy can't learn to
  get up after a fall.
- The WBC relies on the URDF's masses and on the state estimate.
- Go2 only so far. The controller code takes its sizes from the URDF/YAML, and
  Gardo stands and walks at 0.3 m/s without the MPC in the unit tests; an Isaac
  Lab task for it still has to be written.
