"""Python bindings of the quadruped whole-body controller (wbc_core)."""

from ._wbc import (  # noqa: F401
    OBSERVATION_VERSION,
    BatchedLocomotion,
    ContactSim,
    ContactDetectionConfig,
    CoreConfig,
    GaitConfig,
    LocomotionConfig,
    ResidualLimits,
    ResidualPolicyConfig,
    RobotConfig,
    SafetyConfig,
    SrbdMpcConfig,
    WbicConfig,
)
from .config import StackConfig, build_config, load_config, load_params  # noqa: F401


def make_batched(urdf_path: str, stack: StackConfig, num_envs: int, num_threads: int = 0):
    with open(urdf_path) as f:
        urdf = f.read()
    return BatchedLocomotion(urdf, stack.core, stack.locomotion, stack.policy,
                             num_envs, num_threads)
