"""Isaac Lab tasks for the Go2's controller stack:

  Isaac-Go2-Residual-*  residual RL on top of the MPC + whole-body controller
  Isaac-Go2-Wbc-*       RL + whole-body controller, without the MPC

Importing this package only registers the gym ids (no Isaac Lab imports), so
it is safe to import before the simulation app is launched.
"""

try:
    import gymnasium as gym
except ImportError:  # stack.py alone (CPU tests) does not need gym
    gym = None

if gym is not None:
    _register = gym.register
else:
    def _register(**_kwargs):
        pass

_register(
    id="Isaac-Go2-Residual-v0",
    entry_point="go2_residual.env:Go2ResidualEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": "go2_residual.env_cfg:Go2ResidualEnvCfg",
        "rsl_rl_cfg_entry_point": "go2_residual.agents.rsl_rl_ppo_cfg:Go2ResidualPPORunnerCfg",
    },
)

_register(
    id="Isaac-Go2-Residual-Rough-v0",
    entry_point="go2_residual.env:Go2ResidualEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": "go2_residual.env_cfg:Go2ResidualRoughEnvCfg",
        "rsl_rl_cfg_entry_point": "go2_residual.agents.rsl_rl_ppo_cfg:Go2ResidualRoughPPORunnerCfg",
    },
)

_register(
    id="Isaac-Go2-Residual-Play-v0",
    entry_point="go2_residual.env:Go2ResidualEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": "go2_residual.env_cfg:Go2ResidualPlayEnvCfg",
        "rsl_rl_cfg_entry_point": "go2_residual.agents.rsl_rl_ppo_cfg:Go2ResidualPPORunnerCfg",
    },
)

_register(
    id="Isaac-Go2-Wbc-v0",
    entry_point="go2_residual.env:Go2ResidualEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": "go2_residual.env_cfg:Go2WbcEnvCfg",
        "rsl_rl_cfg_entry_point": "go2_residual.agents.rsl_rl_ppo_cfg:Go2WbcPPORunnerCfg",
    },
)

_register(
    id="Isaac-Go2-Wbc-Rough-v0",
    entry_point="go2_residual.env:Go2ResidualEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": "go2_residual.env_cfg:Go2WbcRoughEnvCfg",
        "rsl_rl_cfg_entry_point": "go2_residual.agents.rsl_rl_ppo_cfg:Go2WbcRoughPPORunnerCfg",
    },
)

_register(
    id="Isaac-Go2-Wbc-Play-v0",
    entry_point="go2_residual.env:Go2ResidualEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": "go2_residual.env_cfg:Go2WbcPlayEnvCfg",
        "rsl_rl_cfg_entry_point": "go2_residual.agents.rsl_rl_ppo_cfg:Go2WbcPPORunnerCfg",
    },
)
