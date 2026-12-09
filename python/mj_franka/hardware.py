"""The real Panda's command path, without libfranka (docs/hardware.md).

    from mj_franka import hardware
    session = hardware.Session(hardware.Config())
    session.submit(targets)          # n x 7 joint targets, one per 10 ms tick
    session.finish(hold_ticks=20)
    session.start(q_measured)        # REFUSED if the first target is not where the arm is
    out = hardware.run_recorded(session, observations)   # replay recorded robot observations
    trace = session.drain()          # one row per 1 ms control period

Driving a robot needs the C++ library built with libfranka (MJF_LIBFRANKA=ON); this module is the
same session without one.
"""

from ._core import hardware as _hw

HOLD = _hw.HOLD
LAST = _hw.LAST
NEW_TICK = _hw.NEW_TICK
PERIOD_GAP = _hw.PERIOD_GAP
SATURATED = _hw.SATURATED
UNDERRUN = _hw.UNDERRUN
Config = _hw.Config
Session = _hw.Session
Status = _hw.Status
run_recorded = _hw.run_recorded

__all__ = [
    "HOLD",
    "LAST",
    "NEW_TICK",
    "PERIOD_GAP",
    "SATURATED",
    "UNDERRUN",
    "Config",
    "Session",
    "Status",
    "run_recorded",
]
