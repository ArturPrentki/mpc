"""Policy and plain trot in Isaac Sim and in the check simulator, side by side.

    ./isaaclab.sh -p rl/scripts/compare_sims.py <policy.onnx> [--training]

Same commands, same measurements in both: mean velocity minus command (signed,
so a steady over- or undershoot shows), rms errors, body height, and in Isaac
Sim the speed of the feet on the ground. By default without noise, pushes and
randomization; --training switches the training conditions on in Isaac Sim.
RL + WBC policies only.
"""

import argparse
import os
import subprocess
import sys

CHECK_ONLY = "--check-only"  # internal: the check simulator in its own process
if CHECK_ONLY not in sys.argv:
    from isaaclab.app import AppLauncher

ap = argparse.ArgumentParser(description=__doc__,
                             formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("policy")
ap.add_argument("--training", action="store_true",
                help="noise, delay, friction and mass randomization on (no pushes)")
ap.add_argument("--armature", type=float, default=None,
                help="joint inertia in both simulators (default: the training value)")
ap.add_argument("--friction", type=float, default=None,
                help="foot-ground friction in Isaac Sim (default 1)")
ap.add_argument("--robots", type=int, default=8, help="per command and controller")
ap.add_argument(CHECK_ONLY, action="store_true", help=argparse.SUPPRESS)
if CHECK_ONLY not in sys.argv:
    AppLauncher.add_app_launcher_args(ap)
args = ap.parse_args()
if not args.check_only:
    # Started before Isaac Sim, so that it runs in a clean environment
    cmd_line = [sys.executable, os.path.abspath(__file__), args.policy, CHECK_ONLY]
    if args.armature is not None:
        cmd_line += ["--armature", str(args.armature)]
    check_process = subprocess.Popen(cmd_line, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, encoding="utf-8",
                                     errors="replace")
    args.headless = True
    app = AppLauncher(args).app

    import gymnasium as gym  # noqa: E402
    import torch  # noqa: E402

import numpy as np  # noqa: E402
import onnxruntime as ort  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.dirname(HERE)]
import check_policy as cp  # noqa: E402
if not args.check_only:
    import go2_residual  # noqa: E402, F401
    from go2_residual.env_cfg import Go2WbcEnvCfg  # noqa: E402

TRAINING_ARMATURE = 0.01  # env_cfg.py; checked in main()

COMMANDS = [("stand", 0, 0, 0), ("forward 0.3", 0.3, 0, 0), ("forward 0.6", 0.6, 0, 0),
            ("backward 0.3", -0.3, 0, 0), ("sideways 0.2", 0, 0.2, 0),
            ("turn 0.8", 0, 0, 0.8), ("walk + turn", 0.3, 0, 0.5)]
SECONDS, SETTLE = 6.0, 2.0

sess = ort.InferenceSession(args.policy, providers=["CPUExecutionProvider"])
name = sess.get_inputs()[0].name


def policy(obs):
    # exported with batch size 1
    return np.concatenate([sess.run(None, {name: o[None]})[0]
                           for o in np.asarray(obs, np.float32)])


def make_cfg():
    cfg = Go2WbcEnvCfg()
    cfg.scene.num_envs = 2 * len(COMMANDS) * args.robots
    cfg.sim.device = args.device
    cfg.seed = 1
    cfg.command_resample_s = (1e6, 1e6)
    cfg.events.push_robot = None
    if not args.training:
        cfg.events = None
        for k in ("lin_vel_noise", "lin_vel_bias", "ang_vel_noise", "tilt_bias",
                  "joint_pos_noise", "joint_vel_noise", "torque_meas_noise",
                  "command_delay_prob"):
            setattr(cfg, k, 0.0)
        cfg.motor_strength_range = (1.0, 1.0)
    if args.armature is not None:
        cfg.robot.actuators["legs"].armature = args.armature
    if args.friction is not None:
        m = cfg.terrain.physics_material
        m.static_friction = m.dynamic_friction = args.friction
    return cfg


def run_isaac(cfg):
    env = gym.make("Isaac-Go2-Wbc-v0", cfg=cfg).unwrapped
    n, k = env.num_envs, args.robots
    cmd = torch.tensor([c[1:] for c in COMMANDS], dtype=torch.float32, device=env.device)
    # order: command, then controller (0 policy, 1 trot), then robot
    cmd = cmd.repeat_interleave(2 * k, dim=0)
    is_policy = (torch.arange(n, device=env.device) // k) % 2 == 0

    def set_commands():
        env._commands[:] = cmd
        env.stack.set_commands(env._np(cmd))

    with torch.inference_mode():
        obs, _ = env.reset()
        env.episode_length_buf[:] = 0  # reset() staggers the episodes
        set_commands()
        obs = {"policy": torch.from_numpy(env.stack.observe()).to(env.device)}
        fell = torch.zeros(n, dtype=torch.bool, device=env.device)
        rec, slip_sum, slip_n = [], torch.zeros(n, device=env.device), \
            torch.zeros(n, device=env.device)
        for i in range(int(SECONDS / env.step_dt)):
            act = torch.zeros(n, env.cfg.action_space, device=env.device)
            act[is_policy] = torch.from_numpy(
                policy(obs["policy"][is_policy].cpu().numpy())).to(env.device)
            obs, _, died, _, _ = env.step(act)
            fell |= died
            if died.any():
                set_commands()
            if i * env.step_dt < SETTLE:
                continue
            d = env._robot.data
            q, vw = d.root_link_quat_w, d.root_link_lin_vel_w
            yaw = torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]),
                              1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))
            c, s = torch.cos(yaw), torch.sin(yaw)
            rec.append(torch.stack([
                c * vw[:, 0] + s * vw[:, 1] - cmd[:, 0],
                -s * vw[:, 0] + c * vw[:, 1] - cmd[:, 1],
                d.root_link_ang_vel_w[:, 2] - cmd[:, 2],
                d.root_link_pos_w[:, 2] - env._terrain.env_origins[:, 2]], 1))
            on = env._contact.data.net_forces_w[:, env._feet, 2] > 20.0
            v = d.body_lin_vel_w[:, env._feet_robot, :2].norm(dim=-1)
            slip_sum += (v * on).sum(1)
            slip_n += on.sum(1)
        e = torch.stack(rec).cpu().numpy()  # time, env, 4
        slip = (slip_sum / slip_n.clamp(min=1)).cpu().numpy()
        fell = fell.cpu().numpy()
    out = {}
    for i, c in enumerate(COMMANDS):
        for j, who in enumerate(("policy", "trot")):
            a = (2 * i + j) * k
            ids = [x for x in range(a, a + k) if not fell[x]]
            out[c[0], who] = (e[:, ids], k - len(ids), slip[ids])
    return out


def run_check(cmd, pol, armature):
    """check_policy's simulator; velocities at 50 Hz after SETTLE."""
    rec = []
    r = cp.episode(cp.DEFAULT_URDF, cp.WBC_YAMLS, list(cmd), None, pol,
                   seconds=SECONDS, armature=armature, record=rec)
    e = np.array(rec, dtype=float).reshape(-1, 1, 4)
    return e, 0 if r["ok"] else 1


def line(label, e, fell, slip=None):
    if e.size == 0:
        return f"{label:28s} all fell"
    m, rms = e.mean((0, 1)), np.sqrt((e ** 2).mean((0, 1)))
    text = (f"{label:28s} {m[0]:+6.3f} {m[1]:+6.3f} {m[2]:+6.3f}   "
            f"{np.hypot(rms[0], rms[1]):6.3f} {rms[2]:6.3f}  {m[3]:6.3f}")
    text += f"  {slip.mean():6.3f}" if slip is not None else "       -"
    return text + (f"  {fell} fell" if fell else "")


def check_only():
    armature = TRAINING_ARMATURE if args.armature is None else args.armature
    for c in COMMANDS:
        for who, pol in (("policy", policy), ("trot", None)):
            print(line(f"{c[0]:12s} {who:6s} check", *run_check(c[1:], pol, armature)),
                  flush=True)


def main():
    cfg = make_cfg()
    armature = cfg.robot.actuators["legs"].armature
    if args.armature is None and armature != TRAINING_ARMATURE:
        sys.exit(f"update TRAINING_ARMATURE: env_cfg.py has {armature}")
    isaac = run_isaac(cfg)
    print(f"\nCOMPARISON  armature {armature}, Isaac Sim: "
          f"{'training conditions' if args.training else 'no noise, nominal robot'}, "
          f"friction {cfg.terrain.physics_material.static_friction}")
    print(f"{'':28s} {'mean - command':>20s}   {'rms error':>13s}")
    print(f"{'':28s} {'vx':>6s} {'vy':>6s} {'wz':>6s}   {'v':>6s} {'wz':>6s}  "
          f"{'height':>6s}  {'slip':>6s}")
    for c in COMMANDS:
        for who in ("policy", "trot"):
            print(line(f"{c[0]:12s} {who:6s} isaac", *isaac[c[0], who]), flush=True)
    print(check_process.communicate()[0].rstrip())
    if check_process.returncode:
        print(f"check simulator: exit code {check_process.returncode}")
    print("DONE", flush=True)


if args.check_only:
    check_only()
else:
    main()
    app.close()
