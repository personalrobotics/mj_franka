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
    HandoffCheck,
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
    BodyEstimate,
    MpcEvidence,
    MpcReason,
    ObservationRecord,
    ObservationVerdict,
    PlanRequest,
    Pool,
    RequestStatus,
    RolloutBatch,
    RolloutCause,
    RolloutResult,
    RolloutStatus,
    RunResult,
    Stop,
    SubmitStatus,
    TargetMapping,
    Terminate,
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
    MpcAnswer,
    MpcClock,
    MpcConfig,
    MpcEventKind,
    MpcStatus,
    MpcTiming,
    SphereMpc,
    SphereTask,
    compliance_gains,
    model_id,
    stop_in_region,
    stop_near,
    stop_on_contact,
)
from . import models
from .cpp import get_cmake_dir, get_include, get_library
from .mpc import Mpc, ObservationModel, ObservationPolicy, estimate, sphere_scene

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
    "HandoffCheck",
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
    "BodyEstimate",
    "MpcEvidence",
    "MpcReason",
    "ObservationRecord",
    "ObservationVerdict",
    "PlanRequest",
    "Pool",
    "RequestStatus",
    "RolloutBatch",
    "RolloutCause",
    "RolloutResult",
    "RolloutStatus",
    "RunResult",
    "Stop",
    "SubmitStatus",
    "TargetMapping",
    "Terminate",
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
    "Mpc",
    "ObservationModel",
    "ObservationPolicy",
    "MpcAnswer",
    "MpcClock",
    "MpcConfig",
    "MpcEventKind",
    "MpcStatus",
    "MpcTiming",
    "SphereMpc",
    "SphereTask",
    "branchable",
    "compliance_gains",
    "estimate",
    "model_id",
    "get_cmake_dir",
    "get_include",
    "get_library",
    "make_pool",
    "models",
    "sphere_scene",
    "stop_in_region",
    "stop_near",
    "stop_on_contact",
]


def branchable(status):
    """Whether a child of this status may be branched from (docs/rollout.md): COMPLETE or JUDGE
    (never JUDGE_STEP, a stop inside Pool's tick). Elementwise on an array of statuses; a bool for one."""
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
    cannot batch (a law that leaves its state undeclared, D4, or one defined in Python)."""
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


# Selection (docs/outcomes.md, "Selection", #101): RolloutBatch's methods, over the native core.
def _eligible_mask(batch, accept):
    import numpy as np

    from . import _core

    n = len(batch)
    if accept is None:
        return _core._eligible(np.ascontiguousarray(batch.status, np.int32),
                               _core._ELIGIBLE_BY_DEFAULT)
    if not isinstance(accept, (set, frozenset)):
        mask = np.asarray(accept)
        if mask.dtype == np.bool_:
            if mask.shape != (n,):
                raise ValueError(f"accept as a mask must have one boolean per candidate ({n})")
            return np.array(mask, dtype=np.bool_)
    bits = 0
    for s in accept:
        if isinstance(s, (bool, np.bool_)):
            raise TypeError("accept must be a set of RolloutStatus values, or n booleans")
        bits |= 1 << int(RolloutStatus(int(s)))  # ValueError for a value that is no status
    return _core._eligible(np.ascontiguousarray(batch.status, np.int32), bits)


def _scores_of(batch, scores):
    import numpy as np

    a = np.asarray(scores)
    if a.dtype.kind not in "biuf":
        raise TypeError("scores must be real numbers")
    if a.shape != (len(batch),):
        raise ValueError(f"scores must have one value per candidate ({len(batch)}), "
                         f"not shape {a.shape}")
    return np.ascontiguousarray(a, np.float64)


def _ids_of(batch):
    import numpy as np

    return np.ascontiguousarray(batch.ids if batch.ids is not None else np.arange(len(batch)),
                                np.int64)


def _maximize_of(maximize):
    import numpy as np

    if not isinstance(maximize, (bool, np.bool_)):  # as the bindings' bool arguments
        raise TypeError(f"maximize must be a bool, not {type(maximize).__name__}")
    return bool(maximize)


def _batch_eligible(self, accept=None):
    """n bools: which candidates selection may return. By default complete or finished. accept
    replaces the default: a set of RolloutStatus values (for example {COMPLETE, JUDGE}), or n
    booleans (for example batch.branchable()). ValueError for a mask of another length or a value
    that is no status (docs/outcomes.md, "Selection")."""
    return _eligible_mask(self, accept)


def _batch_rank(self, scores, *, maximize=False, accept=None):
    """The eligible candidates with finite scores, best first, as int64 indices: lowest score
    first, or highest with maximize; equal scores (-0.0 equals 0.0) go to the lower id
    (batch.ids). Empty if none. scores: n real values, else ValueError (docs/outcomes.md)."""
    from . import _core

    return _core._rank(_scores_of(self, scores), _ids_of(self), _eligible_mask(self, accept),
                       _maximize_of(maximize))


def _batch_select(self, scores, *, maximize=False, accept=None):
    """rank(scores, maximize=maximize, accept=accept)[0] as an int, or None if no candidate is
    eligible with a finite score (docs/outcomes.md)."""
    from . import _core

    i = _core._select(_scores_of(self, scores), _ids_of(self), _eligible_mask(self, accept),
                      _maximize_of(maximize))
    return None if i < 0 else int(i)


def _batch_branchable(self):
    """n bools: whether each child may be branched from, continuing the same command (complete or
    judge): branchable(batch.status). Pass it as accept to select only among them."""
    import numpy as np

    return np.atleast_1d(branchable(self.status))


def _batch_series(self, group):
    """One traced group's columns (docs/outcomes.md, "Selective traces"): a view of batch.trace,
    n x T x the group's width, in its trace_columns order. ValueError for a batch without a trace
    or a group it did not trace."""
    if self.trace is None:
        raise ValueError("this batch has no trace; ask for one with trace=")
    if not isinstance(group, str):
        raise TypeError(f"group must be a group name (str), not {type(group).__name__}")
    if group not in self.groups:
        raise ValueError(f"this batch's trace has no '{group}' group; it has "
                         f"{', '.join(self.groups)}")
    offset, width = self.groups[group]
    return self.trace[:, :, offset:offset + width]


RolloutBatch.series = _batch_series
RolloutBatch.eligible = _batch_eligible
RolloutBatch.rank = _batch_rank
RolloutBatch.select = _batch_select
RolloutBatch.branchable = _batch_branchable


# pyproject.toml is the one place the version is written (docs/releasing.md).
__version__ = _metadata.version("mj-franka")
