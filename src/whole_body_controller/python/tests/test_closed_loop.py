"""Closed-loop checks of the Python bindings on the CPU contact simulator.

Run: python -m pytest src/whole_body_controller/python/tests -q
"""

import os
import time

import numpy as np
import pytest

import wbc_py

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
GO2_YAML = os.path.join(ROOT, "src/go2_description/config/go2_controllers.yaml")
GO2_WBC_YAML = os.path.join(ROOT, "src/go2_description/config/go2_controllers_rl_wbc.yaml")
GO2_URDF = os.path.join(ROOT, "src/whole_body_controller/test/data/go2.urdf")

DT = 0.002          # 500 Hz control, like the robot
PLAN_EVERY = 10     # 50 Hz planner / policy


def make(num_envs=1):
    stack = wbc_py.load_config([GO2_YAML], control_rate=1.0 / DT)
    batch = wbc_py.make_batched(GO2_URDF, stack, num_envs)
    return stack, batch


def run(batch, stack, seconds, command, action_fn, push_at=None):
    """Runs env 0 of `batch` on a ContactSim. Returns the trajectory of q."""
    sim = wbc_py.ContactSim(open(GO2_URDF).read(), stack.core.robot)
    q0 = batch.stand_configuration()
    sim.reset(q0)
    n = batch.num_envs
    batch.reset(np.arange(n), np.tile(q0, (n, 1)), np.zeros((n, batch.nv)))
    batch.set_commands(np.tile(command, (n, 1)))
    qs, safety = [], []
    t = 0.0
    for k in range(int(seconds / DT)):
        tt = np.full(n, t)
        if k % PLAN_EVERY == 0:
            obs = batch.observe()
            assert obs.shape == (n, batch.observation_size)
            assert np.all(np.isfinite(obs))
            ok = batch.plan(action_fn(obs).astype(np.float32))
            assert ok.all(), batch.errors()
        q = np.tile(sim.q, (n, 1))
        v = np.tile(sim.v, (n, 1))
        tau = np.tile(sim.tau, (n, 1))
        tau_ff, q_des, v_des, kp, kd, s = batch.control(tt, q, v, tau)
        safety.append(s[0])
        sim.step(tau_ff[0], q_des[0], v_des[0], kp[0], kd[0], DT)
        if push_at is not None and abs(t - push_at) < DT / 2:
            sim.push(np.array([0.4, 0.0, 0.0]))
        qs.append(sim.q.copy())
        t += DT
    return np.array(qs), np.array(safety)


def test_sizes_and_joint_maps():
    stack, batch = make()
    assert batch.nj == 12 and batch.nf == 4
    assert batch.action_size == 2 * 4 + 4
    assert batch.observation_size == 12 + 2 * 12 + 3 * 4 + 1 + batch.action_size
    assert sorted(batch.pinocchio_joint_names) == sorted(batch.joint_names)
    assert stack.update_rate == pytest.approx(500.0)


def test_zero_residual_walks_forward():
    stack, batch = make()
    zero = lambda obs: np.zeros((obs.shape[0], batch.action_size))
    qs, safety = run(batch, stack, 4.0, [0.3, 0.0, 0.0], zero)
    assert (safety == 0).all()
    assert qs[:, 2].min() > 0.2                     # did not fall
    vx = (qs[-1, 0] - qs[int(2.0 / DT), 0]) / 2.0   # last 2 s
    assert 0.2 < vx < 0.4, vx


def test_random_bounded_residual_is_safe():
    stack, batch = make()
    rng = np.random.default_rng(0)
    rand = lambda obs: rng.uniform(-0.3, 0.3, (obs.shape[0], batch.action_size))
    qs, safety = run(batch, stack, 3.0, [0.2, 0.0, 0.0], rand)
    assert (safety == 0).all()
    assert qs[:, 2].min() > 0.2


def test_body_height_residual_moves_the_body():
    stack, batch = make()
    a = np.zeros(batch.action_size)
    a[2 * 4] = 1.0  # body height, full scale
    qs, _ = run(batch, stack, 2.0, [0.0, 0.0, 0.0], lambda o: np.tile(a, (o.shape[0], 1)))
    qs0, _ = run(batch, stack, 2.0, [0.0, 0.0, 0.0],
                 lambda o: np.zeros((o.shape[0], batch.action_size)))
    dz = qs[-1, 2] - qs0[-1, 2]
    lim = stack.locomotion.residual_limits.body_height
    assert dz == pytest.approx(lim, abs=0.01), dz


def test_nan_action_falls_back_to_mpc():
    stack, batch = make()
    nan = lambda obs: np.full((obs.shape[0], batch.action_size), np.nan)
    qs, safety = run(batch, stack, 2.0, [0.2, 0.0, 0.0], nan)
    assert (safety == 0).all() and qs[:, 2].min() > 0.2


def make_wbc(num_envs=1):
    """RL + WBC: the same stack without the MPC."""
    stack = wbc_py.load_config([GO2_YAML, GO2_WBC_YAML], control_rate=1.0 / DT)
    return stack, wbc_py.make_batched(GO2_URDF, stack, num_envs)


def test_wbc_mode_sizes():
    stack, batch = make_wbc()
    assert not stack.locomotion.use_mpc
    assert batch.action_size == 3 * 4 + 11
    assert batch.observation_size == 12 + 2 * 12 + 4 * 4 + 1 + batch.action_size


@pytest.mark.parametrize("command", [[0.6, 0.0, 0.0], [0.3, 0.0, 0.5]])
def test_wbc_mode_zero_action_walks(command):
    stack, batch = make_wbc()
    qs, safety = run(batch, stack, 4.0, command,
                     lambda obs: np.zeros((obs.shape[0], batch.action_size)))
    assert (safety == 0).all() and qs[:, 2].min() > 0.2
    v = np.linalg.norm(qs[-1, :2] - qs[int(3.5 / DT), :2]) / 0.5
    assert v == pytest.approx(command[0], abs=0.1)


def test_wbc_mode_acceleration_action_drives_the_body():
    stack, batch = make_wbc()
    a = np.zeros(batch.action_size)
    a[12] = 1.0  # forward acceleration, full scale
    walk = [0.2, 0.0, 0.0]
    qs, _ = run(batch, stack, 1.5, walk, lambda o: np.tile(a, (o.shape[0], 1)))
    qs0, _ = run(batch, stack, 1.5, walk,
                 lambda o: np.zeros((o.shape[0], batch.action_size)))
    assert qs[-1, 0] - qs0[-1, 0] > 0.05


@pytest.mark.parametrize("make_batch", [make, make_wbc], ids=["mpc", "wbc"])
def test_batch_throughput(make_batch):
    """Reports the CPU cost per env; not a pass/fail criterion."""
    n = 64
    stack, batch = make_batch(n)
    q0 = batch.stand_configuration()
    batch.reset(np.arange(n), np.tile(q0, (n, 1)), np.zeros((n, batch.nv)))
    batch.set_commands(np.tile([0.3, 0.0, 0.0], (n, 1)))
    q, v, tau = np.tile(q0, (n, 1)), np.zeros((n, batch.nv)), np.zeros((n, batch.nj))
    acts = np.zeros((n, batch.action_size), np.float32)
    t0 = time.perf_counter()
    steps = 100
    for k in range(steps):
        tt = np.full(n, k * DT)
        if k % PLAN_EVERY == 0:
            batch.observe()
            batch.plan(acts)
        batch.control(tt, q, v, tau)
    el = time.perf_counter() - t0
    per_env_sim_second = el / (n * steps * DT)
    print(f"\n{n} envs, {os.cpu_count()} cores: {el / steps * 1e3:.2f} ms per control tick, "
          f"{per_env_sim_second:.3f} s wall per env per simulated second")
