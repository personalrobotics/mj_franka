"""mj_franka: Franka Panda joint-target control and batched rollouts in MuJoCo.

    import mujoco, mj_franka
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    controller = mj_franka.Controller(panda)
    controller.tick(data, q)                      # one 10 ms tick on your MjData
    pool = mj_franka.Pool(panda, workers=8)
    out = pool.rollout(parent_world, parent_controller, targets, ticks)   # one call per batch

See docs/api.md and docs/contract.md.
"""

from importlib import metadata as _metadata

import mujoco  # noqa: F401  (loads libmujoco before the extension that links it)

from ._core import (
    MOTION_FILTERED,
    MOTION_LAST,
    MOTION_LIMITED,
    MOTION_STOPPING,
    STATE_SIZE,
    TORQUE_FILTERED,
    TORQUE_LIMITED,
    TORQUE_SATURATED,
    CartesianConfig,
    CartesianMotion,
    CartesianImpedance,
    CartesianType,
    Checkpoint,
    Config,
    Controller,
    IMPEDANCE_TRACE_WIDTH,
    ImpedanceConfig,
    ImpedancePool,
    ImpedanceStep,
    InternalController,
    Motion,
    MotionConfig,
    MotionPeriod,
    MotionStatus,
    MotionType,
    Panda,
    Pool,
    RunResult,
    Stop,
    TargetMapping,
    TickResult,
    TorqueConfig,
    TorqueControl,
    TorqueStep,
    JointImpedance,
    JointImpedanceStep,
    MPC_EXHAUSTED,
    MPC_REFLEX,
    MPC_SNAPSHOT,
    MPC_SWITCH,
    MpcClock,
    MpcConfig,
    MpcEventKind,
    MpcStatus,
    MpcTiming,
    SphereMpc,
    SphereTask,
    compliance_gains,
    model_id,
)
from . import models
from .cpp import get_cmake_dir, get_include, get_library
from .mpc import sphere_scene

__all__ = [
    "MOTION_FILTERED",
    "MOTION_LAST",
    "MOTION_LIMITED",
    "MOTION_STOPPING",
    "STATE_SIZE",
    "TORQUE_FILTERED",
    "TORQUE_LIMITED",
    "TORQUE_SATURATED",
    "CartesianConfig",
    "CartesianMotion",
    "CartesianImpedance",
    "CartesianType",
    "Checkpoint",
    "Config",
    "Controller",
    "IMPEDANCE_TRACE_WIDTH",
    "ImpedanceConfig",
    "ImpedancePool",
    "ImpedanceStep",
    "InternalController",
    "Motion",
    "MotionConfig",
    "MotionPeriod",
    "MotionStatus",
    "MotionType",
    "Panda",
    "Pool",
    "RunResult",
    "Stop",
    "TargetMapping",
    "TickResult",
    "TorqueConfig",
    "TorqueControl",
    "TorqueStep",
    "JointImpedance",
    "JointImpedanceStep",
    "MPC_EXHAUSTED",
    "MPC_REFLEX",
    "MPC_SNAPSHOT",
    "MPC_SWITCH",
    "MpcClock",
    "MpcConfig",
    "MpcEventKind",
    "MpcStatus",
    "MpcTiming",
    "SphereMpc",
    "SphereTask",
    "compliance_gains",
    "model_id",
    "get_cmake_dir",
    "get_include",
    "get_library",
    "models",
    "sphere_scene",
]
# pyproject.toml is the one place the version is written (docs/releasing.md).
__version__ = _metadata.version("mj-franka")
