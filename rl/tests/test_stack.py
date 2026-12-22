"""WbcStack (the simulator-side wrapper used by the Isaac Lab env) on the CPU
contact simulator, with a shuffled 'simulator' joint order and the full
sim-to-real noise model. No Isaac Lab needed.

Run: python -m pytest rl/tests -q
"""

import os
import re
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from go2_residual.sim_urdf import simulation_urdf  # noqa: E402
from go2_residual.stack import NoiseCfg, WbcStack  # noqa: E402

import wbc_py  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(REPO, "src/go2_description/config")
YAMLS = [os.path.join(CFG, "go2_controllers.yaml"), os.path.join(CFG, "go2_controllers_rl.yaml")]
WBC_YAMLS = [YAMLS[0], os.path.join(CFG, "go2_controllers_rl_wbc.yaml")]
URDF = os.path.join(REPO, "src/go2_description/urdf/go2_description.urdf")
DT = 0.002


def xyzw_to_wxyz(q):
    return np.array([q[3], q[0], q[1], q[2]])


class SimEnv:
    """One ContactSim behind a shuffled joint order (like a foreign simulator)."""

    def __init__(self, noise, seed=0, yamls=YAMLS):
        params = wbc_py.load_params(yamls)
        cfg = wbc_py.build_config(params)
        self.robot_cfg = cfg.core.robot
        names = list(cfg.core.robot.joint_names)
        rng = np.random.default_rng(seed)
        self.sim_names = [names[i] for i in rng.permutation(len(names))]
        self.stack = WbcStack(URDF, yamls, 1, self.sim_names, DT, noise=noise, seed=seed)
        self.sim = wbc_py.ContactSim(open(URDF).read(), self.robot_cfg)
        # Pinocchio joint order of the ContactSim state -> sim order
        self.pin_names = self.stack.batch.pinocchio_joint_names
        self.sim_from_pin = self.stack.sim_from_pin

    def sim_state(self):
        q, v = self.sim.q, self.sim.v
        jp = np.zeros(12)
        jv = np.zeros(12)
        jp[self.sim_from_pin] = q[7:]
        jv[self.sim_from_pin] = v[6:]
        return (q[None, :3], xyzw_to_wxyz(q[3:7])[None], v[None, :3], v[None, 3:6],
                jp[None], jv[None])

    def reset(self):
        q0 = np.asarray(self.stack.batch.stand_configuration())
        self.sim.reset(q0)
        pos, quat, _, _, jp, jv = self.sim_state()
        self.stack.reset([0], pos, quat, jp, jv)

    def step_torque(self, tau_sim):
        # ContactSim applies tau_ff + PD; give it the torque as feed-forward
        tau_cfg = tau_sim[0, self.stack.sim_from_cfg]
        z = np.zeros(12)
        self.sim.step(tau_cfg, z, z, z, z, DT)


def run(env, seconds, command, policy=None):
    env.reset()
    env.stack.set_commands(np.array([command]))
    qs = []
    for k in range(int(seconds / DT)):
        if k % 10 == 0:
            obs = env.stack.observe()
            act = np.zeros((1, env.stack.action_size)) if policy is None else policy(obs)
            assert env.stack.plan(act).all()
        tau = env.stack.control(*env.sim_state())
        assert env.stack.safety[0] == 0
        env.step_torque(tau)
        qs.append(env.sim.q.copy())
    return np.array(qs)


def test_joint_maps_are_consistent():
    env = SimEnv(NoiseCfg.none())
    s = env.stack
    names = s.batch.joint_names
    for k, j in enumerate(names):
        assert env.sim_names[s.sim_from_cfg[k]] == j
    h, joints = s.standing_pose()
    assert h > 0.2
    # nominal thigh angle 0.8 everywhere
    for name, val in zip(env.sim_names, joints):
        if "thigh" in name:
            assert val == pytest.approx(0.8)


@pytest.mark.parametrize("noise", [NoiseCfg.none(), NoiseCfg()], ids=["clean", "noisy"])
@pytest.mark.parametrize("yamls", [YAMLS, WBC_YAMLS], ids=["mpc", "wbc"])
def test_walks_through_the_stack(noise, yamls):
    env = SimEnv(noise, yamls=yamls)
    qs = run(env, 4.0, [0.3, 0.0, 0.0])
    assert qs[:, 2].min() > 0.2
    vx = (qs[-1, 0] - qs[int(2 / DT), 0]) / 2.0
    assert 0.2 < vx < 0.4, vx


def test_delay_and_weak_motors_still_stand():
    noise = NoiseCfg(command_delay_prob=1.0, motor_strength_range=(0.85, 0.85))
    env = SimEnv(noise)
    qs = run(env, 2.0, [0.0, 0.0, 0.0])
    assert qs[:, 2].min() > 0.2
    assert env.stack.delayed[0]


def test_wbc_mode_climbs_a_step():
    env = SimEnv(NoiseCfg(), yamls=WBC_YAMLS)
    env.sim.set_step(0.5, 0.04)
    qs = run(env, 5.0, [0.3, 0.0, 0.0])
    assert qs[-1, 0] > 1.0
    assert qs[-1, 2] > 0.04 + 0.27  # on top of the step


def test_isaac_sizes_match_the_controller():
    """env_cfg.py needs Isaac Lab to import, so read its numbers as text."""
    text = open(os.path.join(REPO, "rl/go2_residual/env_cfg.py")).read()
    for yamls, cls in ((YAMLS, "class Go2ResidualEnvCfg"), (WBC_YAMLS, "class Go2WbcEnvCfg")):
        s = SimEnv(NoiseCfg.none(), yamls=yamls).stack
        body = text[text.index(cls):]
        assert int(re.search(r"observation_space = (\d+)", body)[1]) == s.observation_size
        assert int(re.search(r"action_space = (\d+)", body)[1]) == s.action_size
        assert int(re.search(r"state_space = (\d+) \+ 11", body)[1]) == s.observation_size


def test_simulation_urdf_is_the_same_robot():
    path = simulation_urdf(URDF)
    links = re.findall(r'<link name="([^"]+)"', open(path).read())
    legs = [f"{leg}_{part}" for leg in ("FL", "FR", "RL", "RR")
            for part in ("hip", "thigh", "calf", "foot")]
    assert sorted(links) == sorted(["base"] + legs)
    assert "mesh" not in open(path).read()

    # Same mass and, through the WBC's torques in a random moving state, the
    # same mass matrix, gravity and Coriolis terms
    cfg = wbc_py.load_config(YAMLS)
    rng = np.random.default_rng(1)
    out = []
    a = wbc_py.make_batched(URDF, cfg, 8)
    b = wbc_py.make_batched(path, cfg, 8)
    assert b.total_mass == pytest.approx(a.total_mass, abs=1e-6)
    q = np.tile(a.stand_configuration(), (8, 1))
    q[:, 7:] += rng.uniform(-0.2, 0.2, (8, 12))
    v = rng.uniform(-0.5, 0.5, (8, a.nv))
    for batch in (a, b):
        batch.reset(np.arange(8), q, v)
        out.append(batch.control(np.zeros(8), q, v, np.zeros((8, 12)))[0])
    np.testing.assert_allclose(out[0], out[1], atol=0.02)
    assert np.abs(out[0]).max() > 1.0
