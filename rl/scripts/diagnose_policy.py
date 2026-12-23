"""Find out why and where a policy (RL + WBC) fails in check_policy.py's simulator.

    python3 rl/scripts/diagnose_policy.py <policy.onnx>

Prints (about a minute):
  1. a time line of the full-speed start, with the largest action per group
  2. how often it stays up at each speed, compared with the trot (action 0),
     over several runs with estimator and drive noise
  3. the same at full speed with the actions scaled down, and with one group
     of actions switched off at a time
"""

import argparse
import os
import sys
from multiprocessing import Pool

os.environ.setdefault("OMP_NUM_THREADS", "1")  # one process per run instead
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import numpy as np  # noqa: E402
import check_policy as cp  # noqa: E402
import wbc_py  # noqa: E402
from go2_residual.stack import NoiseCfg, WbcStack  # noqa: E402

# Layout: residual_policy.hpp, na = 3 nf + 11 with 4 feet
GROUPS = {
    "foothold x": [0, 2, 4, 6], "foothold y": [1, 3, 5, 7], "height": [8],
    "roll": [9], "pitch": [10], "step height": [11],
    "acc x": [12], "acc y": [13], "acc z": [14],
    "ang acc x": [15], "ang acc y": [16], "ang acc z": [17],
    "touchdown h": [18, 19, 20, 21], "gait rate": [22],
}
NA = 23
_policy = None
_armature = 0.01


def _init(path, armature):
    global _policy, _armature
    _armature = armature
    import onnxruntime as ort

    opt = ort.SessionOptions()
    opt.intra_op_num_threads = opt.inter_op_num_threads = 1
    s = ort.InferenceSession(path, opt, providers=["CPUExecutionProvider"])
    name = s.get_inputs()[0].name
    _policy = lambda obs: s.run(None, {name: obs.astype(np.float32)})[0]  # noqa: E731


def run(job):
    """job: command, seed (None: no noise), gain per action, seconds."""
    cmd, seed, gain, seconds = job
    yamls, urdf = cp.WBC_YAMLS, cp.DEFAULT_URDF
    names = wbc_py.build_config(wbc_py.load_params(yamls)).core.robot.joint_names
    noise = NoiseCfg.none() if seed is None else NoiseCfg()
    st = WbcStack(urdf, yamls, 1, list(names), cp.DT, noise=noise, num_threads=1,
                  seed=seed or 0)
    with open(urdf, encoding="utf-8") as f:
        sim = wbc_py.ContactSim(f.read(), st.config.core.robot)
    sim.reset(np.asarray(st.batch.stand_configuration()))
    sim.set_armature(_armature)

    def state():
        q, v = sim.q, sim.v
        jp, jv = np.zeros(st.nj), np.zeros(st.nj)
        jp[st.sim_from_pin], jv[st.sim_from_pin] = q[7:], v[6:]
        return (q[None, :3], cp.xyzw_to_wxyz(q[3:7])[None], v[None, :3],
                v[None, 3:6], jp[None], jv[None])

    s = state()
    st.reset([0], s[0], s[1], s[4], s[5])
    st.set_commands(np.array([cmd], dtype=float))
    gain = np.asarray(gain)
    raw, z = np.zeros(NA), np.zeros(st.nj)
    trace, holds, err, end = [], 0, [], None
    for k in range(int(seconds / cp.DT)):
        if k % 10 == 0:
            obs = st.observe()
            obs[0, -NA:] = raw  # like residual_scale: the policy sees its own output
            raw = np.clip(_policy(obs)[0], -1, 1).astype(float)
            st.plan((raw * gain)[None])
            R = cp._rot(sim.q[3:7])
            trace.append(np.concatenate([
                [k * cp.DT, sim.q[2], np.degrees(np.arctan2(R[2, 1], R[2, 2])),
                 np.degrees(np.arcsin(np.clip(-R[2, 0], -1, 1)))], sim.v[:3],
                np.asarray(sim.contacts, float), raw * gain]))
        tau = st.control(*state())
        holds += int(st.safety[0] == 1)
        R = cp._rot(sim.q[3:7])
        tilt = np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))
        if st.safety[0] == 2 or sim.q[2] < 0.5 * st.batch.nominal_height:
            limit = np.degrees(st.params["safety"]["max_tilt"])
            end = ("collapsed" if st.safety[0] != 2 else
                   "tipped" if tilt > 0.95 * limit else "WBC failed", k * cp.DT)
            break
        sim.step(tau[0, st.sim_from_cfg], z, z, z, z, cp.DT)
        if k * cp.DT > 1.5:
            err.append(sim.v[0] - cmd[0])
    return dict(end=end, holds=holds, trace=np.array(trace),
                err=float(np.sqrt(np.mean(np.square(err)))) if err else np.nan)


def summary(rs):
    bad = [r for r in rs if r["end"]]
    why = {}
    for r in bad:
        why[r["end"][0]] = why.get(r["end"][0], 0) + 1
    t = f", first at {min(r['end'][1] for r in bad):.2f} s" if bad else ""
    ok = [r["err"] for r in rs if not r["end"]]
    e = f"{np.mean(ok):.3f}" if ok else "  -  "
    return (f"{len(rs) - len(bad):2d}/{len(rs)} ok  vx err {e}  "
            f"WBC holds {sum(r['holds'] for r in rs):3d}  "
            + " ".join(f"{k} {v}" for k, v in why.items()) + t)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("policy")
    ap.add_argument("--trials", type=int, default=8)
    ap.add_argument("--armature", type=float, default=0.01,
                    help="reflected motor inertia of the joints [kg m^2]")
    args = ap.parse_args()
    limits = wbc_py.load_params(cp.WBC_YAMLS)["command"]
    top, one, zero = limits["max_vx"], np.ones(NA), np.zeros(NA)

    cases = []  # (section, label, vx, gain)
    for vx in np.linspace(0.0, top, 5):
        cases.append(("speed", f"{vx:.2f} m/s policy", vx, one))
        cases.append(("speed", f"{vx:.2f} m/s trot", vx, zero))
    for g in (0.25, 0.5, 0.75):
        cases.append(("full speed, actions scaled", f"x {g}", top, g * one))
    for name, idx in GROUPS.items():
        gain = one.copy()
        gain[idx] = 0.0
        cases.append(("full speed, one group off", f"no {name}", top, gain))
    jobs = [((top, 0.0, 0.0), None, one, 4.0)]
    jobs += [((c[2], 0.0, 0.0), s + 1, c[3], 4.0) for c in cases for s in range(args.trials)]
    with Pool(min(os.cpu_count() or 1, 16), _init, (os.path.abspath(args.policy), args.armature)) as p:
        res = p.map(run, jobs, chunksize=1)

    first = res[0]
    print(f"TIME LINE {top} m/s, no noise: "
          + ("%s at %.2f s" % first["end"] if first["end"] else "stays up"))
    names = list(GROUPS)
    print("  t     z  roll pitch    vx    vy    vz feet | "
          + " ".join(n.replace("ang acc", "aa").replace("foothold", "fh")
                     .replace("touchdown h", "td").replace("step height", "stp")
                     .replace("gait rate", "gait")[:6].rjust(6) for n in names))
    tr = first["trace"]
    for row in tr[max(0, len(tr) - 50):] if first["end"] else tr[:50]:
        a = row[11:]
        print(f"{row[0]:4.2f} {row[1]:.3f} {row[2]:5.1f} {row[3]:5.1f} "
              f"{row[4]:5.2f} {row[5]:5.2f} {row[6]:5.2f} "
              + "".join("x" if c else "." for c in row[7:11]) + " | "
              + " ".join(f"{a[i][np.argmax(np.abs(a[i]))]:6.2f}" for i in GROUPS.values()))
    section = None
    for i, c in enumerate(cases):
        if c[0] != section:
            section = c[0]
            print(f"\n{section.upper()} ({args.trials} noisy runs of 4 s each)")
        print(f"  {c[1]:18s} "
              + summary(res[1 + i * args.trials:1 + (i + 1) * args.trials]))


if __name__ == "__main__":
    main()
