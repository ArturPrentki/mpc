"""Check an exported policy on the CPU before it goes to the robot.

    python3 rl/scripts/check_policy.py <policy.onnx> [--out go2_policy]
    python3 rl/scripts/check_policy.py <policy.onnx> --mode wbc [--out ...]

1. Verifies the ONNX input/output sizes against the controller's observation
   layout (built from go2_controllers.yaml + go2_controllers_rl.yaml, or
   go2_controllers_rl_wbc.yaml with --mode wbc).
2. Runs it in closed loop through the robot's C++ stack (planner + WBC +
   observation code, via wbc_py) on the rigid-contact test simulator, next to
   the plain MPC (and with --mode wbc the built-in trot, i.e. zero action),
   for a set of commands, a push and a step. This is a second
   simulator, not the one used for training: a cheap sim-to-sim check.
3. Copies the policy to <out>.onnx and writes <out>.yaml with the rl.*
   parameters it was trained with, for the robot's controller.

Needs: pip install onnxruntime ./src/whole_body_controller/python
"""

import argparse
import os
import shutil
import sys

import numpy as np
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "rl"))

import wbc_py  # noqa: E402
from go2_residual.stack import NoiseCfg, WbcStack  # noqa: E402

CFG = os.path.join(REPO, "src/go2_description/config")
DEFAULT_YAMLS = [os.path.join(CFG, "go2_controllers.yaml"),
                 os.path.join(CFG, "go2_controllers_rl.yaml")]
WBC_YAMLS = [os.path.join(CFG, "go2_controllers.yaml"),
             os.path.join(CFG, "go2_controllers_rl_wbc.yaml")]
DEFAULT_URDF = os.path.join(REPO, "src/go2_description/urdf/go2_description.urdf")
DT = 0.002

# name, command (vx, vy, wz), time of a push [s], height of a step up [m]
SCENARIOS = [
    ("stand", [0.0, 0.0, 0.0], None),
    ("forward 0.3", [0.3, 0.0, 0.0], None),
    ("forward max", [1.0, 0.0, 0.0], None),  # clamped to command.max_vx
    ("backward", [-0.3, 0.0, 0.0], None),
    ("sideways", [0.0, 0.2, 0.0], None),
    ("turn", [0.0, 0.0, 0.8], None),
    ("walk + turn", [0.3, 0.0, 0.5], None),
    ("stand + push", [0.0, 0.0, 0.0], 2.0),
    ("step up 4 cm", [0.3, 0.0, 0.0], None, 0.04),
]


def xyzw_to_wxyz(q):
    return np.array([q[3], q[0], q[1], q[2]])


def episode(urdf, yamls, command, push_at, policy, seconds=6.0, noise=None,
            step=None, armature=0.0, record=None):
    names = wbc_py.build_config(wbc_py.load_params(yamls)).core.robot.joint_names
    stack = WbcStack(urdf, yamls, 1, list(names), DT, noise=noise or NoiseCfg.none())
    sim = wbc_py.ContactSim(open(urdf, encoding="utf-8").read(), stack.config.core.robot)
    sim.reset(np.asarray(stack.batch.stand_configuration()))
    sim.set_armature(armature)

    if step:
        sim.set_step(0.6, step)

    def state():
        q, v = sim.q, sim.v
        jp, jv = np.zeros(stack.nj), np.zeros(stack.nj)
        jp[stack.sim_from_pin] = q[7:]
        jv[stack.sim_from_pin] = v[6:]
        return (q[None, :3], xyzw_to_wxyz(q[3:7])[None], v[None, :3], v[None, 3:6],
                jp[None], jv[None])

    s = state()
    stack.reset([0], s[0], s[1], s[4], s[5])
    stack.set_commands(np.array([command], dtype=float))
    lim = stack.command_limits
    cmd = np.clip(command, -lim, lim)
    vel_err, actions, failures, min_h = [], [], 0, 1e9
    z = np.zeros(stack.nj)
    for k in range(int(seconds / DT)):
        if k % 10 == 0:
            obs = stack.observe()
            act = policy(obs) if policy else np.zeros((1, stack.action_size), np.float32)
            actions.append(np.clip(act[0], -1, 1))
            failures += int(not stack.plan(act)[0])
        tau = stack.control(*state())
        if stack.safety[0] == 2:
            # The WBC core latches damping for two reasons
            tilt = np.arccos(np.clip(_rot(sim.q[3:7])[2, 2], -1.0, 1.0))
            why = (f"tipped over ({np.degrees(tilt):.0f} deg)"
                   if tilt > 0.95 * stack.params["safety"]["max_tilt"]
                   else "WBC solver failed")
            return dict(ok=False, reason=f"safety damping, {why}", t=k * DT)
        sim.step(tau[0, stack.sim_from_cfg], z, z, z, z, DT)
        if push_at is not None and abs(k * DT - push_at) < DT / 2:
            sim.push(np.array([0.5, 0.3, 0.0]))
        h = sim.q[2]
        min_h = min(min_h, h)
        if h < 0.5 * stack.batch.nominal_height:
            return dict(ok=False, reason="fell", t=k * DT)
        if k * DT > 2.0:
            R = sim.q[3:7]
            x, y, zq, w = R
            yaw = np.arctan2(2 * (w * zq + x * y), 1 - 2 * (y * y + zq * zq))
            # world velocity of the base -> yaw frame
            Rb = _rot(sim.q[3:7])
            vw = Rb @ sim.v[:3]
            wz = (Rb @ sim.v[3:6])[2]
            c, s_ = np.cos(yaw), np.sin(yaw)
            vy = np.array([c * vw[0] + s_ * vw[1], -s_ * vw[0] + c * vw[1], wz])
            vel_err.append(vy - cmd)
            if record is not None and k % 10 == 0:
                record.append([*(vy - cmd), h])
    e = np.array(vel_err)
    a = np.array(actions)
    return dict(ok=True, rms_vel_err=np.sqrt((e[:, :2] ** 2).sum(1).mean()),
                rms_yaw_err=np.sqrt((e[:, 2] ** 2).mean()), min_height=min_h,
                mean_abs_action=np.abs(a).mean(), max_abs_action=np.abs(a).max(),
                saturated=(np.abs(a) > 0.99).mean(), mpc_failures=failures)


def _rot(q_xyzw):
    x, y, z, w = q_xyzw
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("policy", help="exported ONNX policy")
    ap.add_argument("--mode", choices=["residual", "wbc"], default="residual",
                    help="what the policy was trained for (rl.mode)")
    ap.add_argument("--yaml", nargs="*", help="controller YAMLs instead of the mode's")
    ap.add_argument("--urdf", default=DEFAULT_URDF)
    ap.add_argument("--out", help="write <out>.onnx and <out>.yaml for the robot")
    ap.add_argument("--armature", type=float, default=0.01,
                    help="reflected motor inertia of the joints [kg m^2], which "
                         "the controller's model lacks; Isaac Sim has the same")
    ap.add_argument("--noisy", action="store_true", help="estimator/drive noise on")
    args = ap.parse_args()
    if not args.yaml:
        args.yaml = WBC_YAMLS if args.mode == "wbc" else DEFAULT_YAMLS
    # What the policy is compared with: the MPC as the robot runs it today
    base_yaml = args.yaml if args.mode == "residual" else DEFAULT_YAMLS

    import onnxruntime as ort

    sess = ort.InferenceSession(args.policy, providers=["CPUExecutionProvider"])
    inp, out = sess.get_inputs(), sess.get_outputs()
    params = wbc_py.load_params(args.yaml)
    if params["rl"]["mode"] != args.mode:
        sys.exit(f"--mode {args.mode} but the YAMLs say rl.mode {params['rl']['mode']}")
    stack = WbcStack(args.urdf, args.yaml, 1, params["joint_names"], DT)
    n_obs, n_act = stack.observation_size, stack.action_size
    print(f"controller: observation version {wbc_py.OBSERVATION_VERSION}, "
          f"{n_obs} observations, {n_act} actions")
    print(f"policy    : inputs {[(i.name, i.shape) for i in inp]}, "
          f"outputs {[(o.name, o.shape) for o in out]}")
    if len(inp) != 1 or len(out) != 1 or inp[0].shape[-1] != n_obs or \
            out[0].shape[-1] != n_act:
        sys.exit("FAIL: the policy does not match the controller (one input "
                 f"[1, {n_obs}] and one output [1, {n_act}] expected)")

    def policy(obs):
        return sess.run(None, {inp[0].name: obs.astype(np.float32)})[0]

    noise = NoiseCfg() if args.noisy else None
    print(f"\n{'scenario':14s} {'':6s} {'vel err':>8s} {'yaw err':>8s} {'min z':>6s} "
          f"{'|a| mean':>8s} {'|a| max':>7s} {'sat':>5s} {'mpc fail':>8s}")
    worse = []
    for name, cmd, push, *step in SCENARIOS:
        kw = dict(noise=noise, step=step[0] if step else None, armature=args.armature)
        base = episode(args.urdf, base_yaml, cmd, push, None, **kw)
        rl = episode(args.urdf, args.yaml, cmd, push, policy, **kw)
        runs = [("mpc", base), ("policy", rl)]
        if args.mode == "wbc":
            runs.insert(1, ("trot", episode(args.urdf, args.yaml, cmd, push, None, **kw)))
        for tag, r in runs:
            if not r["ok"]:
                print(f"{name:14s} {tag:6s} FAILED: {r['reason']} at {r['t']:.2f} s")
                continue
            print(f"{name:14s} {tag:6s} {r['rms_vel_err']:8.3f} {r['rms_yaw_err']:8.3f} "
                  f"{r['min_height']:6.3f} {r['mean_abs_action']:8.3f} "
                  f"{r['max_abs_action']:7.3f} {r['saturated']:5.2f} {r['mpc_failures']:8d}")
        if not rl["ok"] and base["ok"]:
            worse.append(f"{name}: policy {rl['reason']}, plain MPC fine")
    if worse:
        print("\nWARNING: the policy fails where the plain MPC does not:")
        for w in worse:
            print("  " + w)
    else:
        print("\nOK: no scenario fails with the policy that passes without it.")

    if args.out:
        shutil.copy(args.policy, args.out + ".onnx")
        rl = params["rl"]
        node = {"rl": {
            "enabled": True,
            "mode": rl["mode"],
            "policy_path": os.path.abspath(args.out + ".onnx"),
            "observation_version": int(wbc_py.OBSERVATION_VERSION),
            "limits": rl["limits"], "observation": rl["observation"],
            "residual_scale": 0.0}}
        if rl["mode"] == "wbc":  # also part of what the policy was trained with
            for k in ("gait", "foothold", "contact_detection"):
                node[k] = params[k]
        overlay = {"whole_body_controller": {"ros__parameters": node}}
        with open(args.out + ".yaml", "w") as f:
            f.write("# Generated by rl/scripts/check_policy.py: parameters the policy was\n"
                    "# trained with. residual_scale starts at 0 (policy off).\n")
            yaml.safe_dump(overlay, f, sort_keys=False)
        print(f"wrote {args.out}.onnx and {args.out}.yaml")
    sys.exit(1 if worse else 0)


if __name__ == "__main__":
    main()
