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
    "make_pool",
    "models",
    "sphere_scene",
]


def branchable(status):
    """Whether a child of this status may be branched from (docs/rollout.md): COMPLETE or JUDGE.
    Elementwise on an array of statuses; a bool for one."""
    import numpy as np

    out = np.isin(np.asarray(status), (int(RolloutStatus.COMPLETE), int(RolloutStatus.JUDGE)))
    return bool(out) if out.ndim == 0 else out


def make_pool(controller, workers, pin=True):
    """The batch kernel for a configured standalone control (docs/rollout.md, D10): the kernel
    class itself, built on the control's Panda with the control's own configuration and, with an
    external torque, its law (each worker gets a copy).

        Controller          -> Pool(panda, workers, pin)
        Motion              -> MotionPool(panda, config, workers, pin, laws=law)
        CartesianMotion     -> CartesianMotionPool(panda, config, workers, pin, laws=law)
        TorqueControl       -> TorquePool(panda, config, workers, pin, check_rate)
        JointImpedance      -> JointImpedancePool(panda, workers, pin)
        CartesianImpedance  -> ImpedancePool(panda, config, workers, pin)

    Reads configuration, not state: a batch's state comes from its parent checkpoint. The
    configuration is read once, here: the pool keeps its own copy of the control's configuration
    (CartesianImpedance's gains as set_gains last set them) and of its law, so a later set_gains
    on the control or its law changes no batch of this pool; call make_pool again for a pool with
    the new gains. The pool keeps the control's Panda (and its model) alive, not the control.
    Raises TypeError for any other type, and the kernel's ValueError for a configuration it
    cannot batch (a law with state, D4, or one defined in Python)."""
    make = _POOLS.get(type(controller))
    if make is None:
        raise TypeError(
            f"make_pool takes a {', '.join(t.__name__ for t in _POOLS)}, "
            f"not a {type(controller).__name__}")
    return make(controller, workers, pin)


def _motion_pool(kernel):
    def make(c, workers, pin):
        law = c.law if c.config.external_torque else None
        return kernel(c.panda, c.config, workers, pin, laws=law)
    return make


_POOLS = {
    Controller: lambda c, workers, pin: Pool(c.panda, workers, pin),
    Motion: _motion_pool(MotionPool),
    CartesianMotion: _motion_pool(CartesianMotionPool),
    TorqueControl: lambda c, workers, pin: TorquePool(c.panda, c.config, workers, pin,
                                                      check_rate=c.check_rate),
    JointImpedance: lambda c, workers, pin: JointImpedancePool(c.panda, workers, pin),
    CartesianImpedance: lambda c, workers, pin: ImpedancePool(c.panda, c.config, workers, pin),
}


# pyproject.toml is the one place the version is written (docs/releasing.md).
__version__ = _metadata.version("mj-franka")
