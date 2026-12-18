"""The real Panda's command path, without libfranka (docs/hardware.md).

    from mj_franka import hardware
    session = hardware.Session(hardware.Config())
    session.submit(targets)          # n x 7 joint targets, one per 10 ms tick
    session.finish(hold_ticks=20)
    session.start(q_measured)        # REFUSED if the first target is not where the arm is
    out = hardware.run_recorded(session, observations)   # replay recorded robot observations
    trace = session.drain()          # one row per 1 ms control period

Joint-position and joint-velocity motions (issue #34) have their own session:

    config = hardware.MotionSessionConfig(mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION))
    session = hardware.MotionSession(config)
    session.submit(commands)         # n x 7, one per 1 ms control period
    session.finish()
    trace = hardware.run_simulated(session, mj_franka.Motion(panda, config.motion), data)

Cartesian pose and Cartesian velocity motions (issue #50) too:

    config = hardware.CartesianSessionConfig(mj_franka.CartesianConfig(...), elbow=False)
    session = hardware.CartesianSession(config)
    session.submit(poses)            # n x 4 x 4 poses or n x 6 twists (and n x 2 elbows)
    session.finish()
    trace = hardware.run_simulated(session, mj_franka.CartesianMotion(panda, config.motion), data)

Torque laws (issue #49): a native law, here libfranka's Cartesian impedance example, run once per
1 ms period from the robot's state:

    law = hardware.CartesianImpedanceLaw(stiffness, damping)   # 6 x 6 each, or the defaults
    session = hardware.TorqueSession(law, hardware.TorqueSessionConfig())
    session.submit(poses)            # n x 4 x 4 targets, one per 1 ms control period
    session.finish()
    trace = hardware.run_simulated(session, mj_franka.TorqueControl(panda, config.torque), data)

Driving a robot needs the C++ library built with libfranka (MJF_LIBFRANKA=ON); this module is the
same session without one.
"""

from ._core import hardware as _hw

FRAME_TOLERANCE = _hw.FRAME_TOLERANCE
MAX_TARGET_WIDTH = _hw.MAX_TARGET_WIDTH
HOLD = _hw.HOLD
LAST = _hw.LAST
MOTION_LAST = _hw.MOTION_LAST
MOTION_PERIOD_GAP = _hw.MOTION_PERIOD_GAP
MOTION_REST = _hw.MOTION_REST
MOTION_UNDERRUN = _hw.MOTION_UNDERRUN
NEW_TICK = _hw.NEW_TICK
PERIOD_GAP = _hw.PERIOD_GAP
SATURATED = _hw.SATURATED
UNDERRUN = _hw.UNDERRUN
CartesianImpedanceLaw = _hw.CartesianImpedanceLaw
CartesianSession = _hw.CartesianSession
CartesianSessionConfig = _hw.CartesianSessionConfig
Config = _hw.Config
JointImpedanceLaw = _hw.JointImpedanceLaw
MotionSession = _hw.MotionSession
MotionSessionConfig = _hw.MotionSessionConfig
Session = _hw.Session
Status = _hw.Status
TorqueLaw = _hw.TorqueLaw
TorqueSession = _hw.TorqueSession
TorqueSessionConfig = _hw.TorqueSessionConfig
run_recorded = _hw.run_recorded
run_simulated = _hw.run_simulated

__all__ = [
    "FRAME_TOLERANCE",
    "MAX_TARGET_WIDTH",
    "HOLD",
    "LAST",
    "MOTION_LAST",
    "MOTION_PERIOD_GAP",
    "MOTION_REST",
    "MOTION_UNDERRUN",
    "NEW_TICK",
    "PERIOD_GAP",
    "SATURATED",
    "UNDERRUN",
    "CartesianImpedanceLaw",
    "CartesianSession",
    "CartesianSessionConfig",
    "Config",
    "JointImpedanceLaw",
    "MotionSession",
    "MotionSessionConfig",
    "Session",
    "Status",
    "TorqueLaw",
    "TorqueSession",
    "TorqueSessionConfig",
    "run_recorded",
    "run_simulated",
]
