"""PPO settings (rsl_rl through isaaclab_rl)."""

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import (
    RslRlOnPolicyRunnerCfg,
    RslRlPpoActorCriticCfg,
    RslRlPpoAlgorithmCfg,
)


@configclass
class Go2ResidualPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 2000
    save_interval = 100
    experiment_name = "go2_residual"
    empirical_normalization = False
    policy = RslRlPpoActorCriticCfg(
        # Residual: start close to the plain MPC (action 0) and explore little.
        init_noise_std=0.3,
        actor_hidden_dims=[256, 128, 64],
        critic_hidden_dims=[256, 128, 64],
        activation="elu",
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.003,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=5.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )


@configclass
class Go2ResidualRoughPPORunnerCfg(Go2ResidualPPORunnerCfg):
    experiment_name = "go2_residual_rough"
    max_iterations = 4000


@configclass
class Go2WbcPPORunnerCfg(Go2ResidualPPORunnerCfg):
    """RL + WBC without the MPC: more to learn, so a larger network."""

    experiment_name = "go2_wbc"
    max_iterations = 3000
    policy = RslRlPpoActorCriticCfg(
        # The built-in trot survives random actions of this size
        init_noise_std=0.5,
        actor_hidden_dims=[512, 256, 128],
        critic_hidden_dims=[512, 256, 128],
        activation="elu",
    )


@configclass
class Go2WbcRoughPPORunnerCfg(Go2WbcPPORunnerCfg):
    experiment_name = "go2_wbc_rough"
    max_iterations = 5000
