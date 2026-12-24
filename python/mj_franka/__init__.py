"""mj_franka: Franka Panda joint-target control and batched rollouts in MuJoCo.

    import mujoco, mj_franka
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    controller = mj_franka.Controller(panda)
    controller.tick(data, q)                      # one 10 ms tick on your MjData
    pool = mj_franka.Pool(panda, workers=8)
    batch = pool.rollout(parent, targets, periods)   # one call per batch (docs/rollout.md)

See docs/api.md and docs/contract.md.
"""

from importlib import metadata as _metadata

import mujoco  # noqa: F401  (loads libmujoco before the extension that links it)

from ._core import (
    MOTION_FILTERED,
    MOTION_GENERATOR_SKIPPED,
    MOTION_LAST,
    MOTION_LAW_SKIPPED,
    MOTION_LIMITED,
    MOTION_STOPPING,
    MOTION_TORQUE_FILTERED,
    MOTION_TORQUE_LIMITED,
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
    MotionFinish,
    MotionPeriod,
    MotionStatus,
    MotionType,
    Panda,
    Pool,
    RolloutBatch,
    RolloutStatus,
    RunResult,
    Stop,
    TargetMapping,
    TickResult,
    TorqueConfig,
    TorqueControl,
    TorquePool,
    TorqueStep,
    JointImpedance,
    JointImpedancePool,
    MotionPool,
    CartesianMotionPool,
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
    "MOTION_GENERATOR_SKIPPED",
    "MOTION_LAST",
    "MOTION_LAW_SKIPPED",
    "MOTION_LIMITED",
    "MOTION_STOPPING",
    "MOTION_TORQUE_FILTERED",
    "MOTION_TORQUE_LIMITED",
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
    "MotionFinish",
    "MotionPeriod",
    "MotionStatus",
    "MotionType",
    "Panda",
    "Pool",
    "RolloutBatch",
    "RolloutStatus",
    "RunResult",
    "Stop",
    "TargetMapping",
    "TickResult",
    "TorqueConfig",
    "TorqueControl",
    "TorquePool",
    "TorqueStep",
    "JointImpedance",
    "JointImpedancePool",
    "MotionPool",
    "CartesianMotionPool",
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
    "branchable",
    "compliance_gains",
    "model_id",
    "get_cmake_dir",
    "get_include",
    "get_library",
    "models",
    "sphere_scene",
]


def branchable(status):
    """Whether a child of this status may be branched from (docs/rollout.md): COMPLETE or JUDGE.
    Elementwise on an array of statuses; a bool for one."""
    import numpy as np

    out = np.isin(np.asarray(status), (int(RolloutStatus.COMPLETE), int(RolloutStatus.JUDGE)))
    return bool(out) if out.ndim == 0 else out


# pyproject.toml is the one place the version is written (docs/releasing.md).
__version__ = _metadata.version("mj-franka")
