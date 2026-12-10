"""Run a hardware Session on a Panda through franky (docs/hardware.md#the-franky-frontend).

    import franky
    from mj_franka import franky_io, hardware
    session = hardware.Session(hardware.Config())
    session.submit(targets)              # n x 7 joint targets, one per 10 ms tick
    session.finish(hold_ticks=50)
    run = franky_io.FrankyRun(franky.Robot(host), session)
    status = run.run()                   # blocks; REFUSED leaves the robot's settings unchanged
    trace, cycles = session.drain(), run.cycles()

The controller is the Session: the same C++ reference ramp and torque law that the libfranka
backend (FrankaRobot) runs. Only the transport differs. FrankaRobot calls Session::step inside
libfranka's torque callback and returns its torque in the same period. franky's only per-period
torque path from Python is SimpleTorqueMotion: a callback sees each period's robot state, and a
torque published with set_torque is applied from the next period. This frontend runs the
Session in that callback, so each command reaches the robot one period after the state it was
computed from.

Who owns what on this path:
  gravity            the robot (libfranka adds it); not in tau
  Coriolis           the Session, from franky's Model.coriolis(state), which is franka::Model's;
                     SimpleTorqueMotion's compensate_coriolis is off
  low-pass filter    off: cutoff_frequency = franka::kMaxCutoffFrequency (1000 Hz), as FrankaRobot
  torque-rate limit  libfranka's (limit_rate = True), as FrankaRobot; franky's own per-period
                     limit is set to FRANKY_MAX_DELTA_TAU so that it never binds
  joint-limit repulsion, friction compensation: off (franky's defaults)
  timing             franky's 1 kHz loop; the Session's step clock follows the period franky
                     reports, and each torque applies one period after its state

franky is imported only when a FrankyRun is made without one: the package never needs it.
mj_franka.franky_offline stands in for it to run this code without a robot.
"""

import threading
import time

import numpy as np

from . import hardware

CUTOFF_FREQUENCY = 1000.0  # franka::kMaxCutoffFrequency: libfranka's low-pass filter is skipped
FRANKY_MAX_DELTA_TAU = 1e6  # N*m per period: franky's own torque-rate limit, never binding
SIGNAL_TIMEOUT = 0.05  # s, franky's default: a motion with no new torque for this long fails
POLL = 0.005  # s: how often the calling thread checks whether the session has ended


def _array(x):
    return np.ascontiguousarray(x, dtype=np.float64)


class FrankyRun:
    """One Session on one franky robot. run() mirrors FrankaRobot::run (run_session): read the
    joints; start the session (a refusal changes nothing on the robot); set the collision behavior
    to the session's reflex thresholds; run the torque motion until the session ends; then let
    franky's TorqueStopMotion bring the arm to rest. A franky error at any step ends the session
    with its message: REFLEX if the robot's last motion errors include a joint or Cartesian reflex,
    otherwise FAULT."""

    def __init__(self, robot, session, franky=None):
        if franky is None:
            import franky
        self.robot, self.session, self.franky = robot, session, franky
        self._errors = (franky.Exception, franky.TorqueSignalTimeoutException)
        n = session.config.trace_steps
        # Per callback: robot time, the torque applied in that period (franky's), the torque
        # published from it (the Session's), whether the session was running, and how long the
        # callback took (wall clock, s).
        self._time = np.zeros(n)
        self._duration = np.zeros(n)
        self._applied = np.zeros((n, 7))
        self._published = np.zeros((n, 7))
        self._running = np.zeros(n, dtype=bool)
        self._count = 0
        self._ended = threading.Event()
        self._model = None
        self._motion = None

    def torque_motion(self):
        """The SimpleTorqueMotion this frontend runs, its callback registered."""
        motion = self.franky.SimpleTorqueMotion(
            signal_timeout=SIGNAL_TIMEOUT, compensate_coriolis=False,
            max_delta_tau=FRANKY_MAX_DELTA_TAU)
        motion.register_callback(self._cycle)
        return motion

    def stop_motion(self):
        """After the session ends: franky's TorqueStopMotion, switched in at once, with the
        session's damping and the robot's Coriolis. It continues the session's own command after
        its end (no stiffness: -D dq + coriolis) until the arm is at rest, then finishes."""
        return self.franky.TorqueStopMotion(
            damping=_array(self.session.config.damping), ramp_duration=0.0,
            compensate_coriolis=True, max_delta_tau=FRANKY_MAX_DELTA_TAU)

    def _cycle(self, state, period, rel_time, abs_time, torques):
        start = time.perf_counter()
        q_ref, tau, finished = self.session.step(
            _array(state.q), _array(state.dq), _array(self._model.coriolis(state)),
            time=state.time.to_sec(), period_steps=round(period.to_msec()),
            tau_J=_array(state.tau_J), tau_J_d=_array(state.tau_J_d),
            tau_ext=_array(state.tau_ext_hat_filtered), wrench_ext=_array(state.O_F_ext_hat_K),
            robot_mode=int(state.robot_mode),
            joint_collision=bool(np.any(_array(state.joint_collision))),
            cartesian_collision=bool(np.any(_array(state.cartesian_collision))),
            success_rate=state.control_command_success_rate)
        self._motion.set_torque(tau)
        c = self._count
        if c < len(self._time):
            self._time[c] = state.time.to_sec()
            self._applied[c] = torques.tau_J
            self._published[c] = tau
            self._running[c] = not self._ended.is_set()  # this call's step wrote a trace row
            self._duration[c] = time.perf_counter() - start
            self._count = c + 1
        if finished:
            self._ended.set()

    def run(self):
        """Run the session to its end, blocking. Returns its final status."""
        s, robot, failed = self.session, self.robot, hardware.Status
        try:
            q = _array(robot.state.q)
            self._model = robot.model
        except self._errors as e:
            s.fail(failed.FAULT, str(e))
            return s.status
        if s.start(q) != failed.RUNNING:
            return s.status
        c = s.config
        try:
            robot.set_collision_behavior(_array(c.joint_reflex_nm), _array(c.joint_reflex_nm),
                                         _array(c.cartesian_reflex), _array(c.cartesian_reflex))
        except self._errors as e:
            s.fail(failed.FAULT, str(e))
            return s.status
        self._motion = self.torque_motion()
        try:
            robot.move(self._motion, asynchronous=True, limit_rate=True,
                       cutoff_frequency=CUTOFF_FREQUENCY)
            stopping = False
            while not robot.join_motion(POLL):
                if self._ended.is_set() and not stopping:
                    robot.move(self.stop_motion(), asynchronous=True, limit_rate=True,
                               cutoff_frequency=CUTOFF_FREQUENCY)
                    stopping = True
        except self._errors as e:
            reflex = False
            try:
                errors = robot.state.last_motion_errors
                reflex = bool(errors.joint_reflex or errors.cartesian_reflex)
            except self._errors:  # the error stands; its kind is unknown
                pass
            s.fail(failed.REFLEX if reflex else failed.FAULT, str(e))
        if s.status == failed.RUNNING:
            s.fail(failed.FAULT, "the torque motion ended before the session")
        return s.status

    def cycles(self):
        """One row per callback, oldest first: robot time; the torque applied in that period
        (franky's report) and the torque published from its state, applied from the next
        period; whether the session was still running (its trace has a row for it); and the
        callback's own duration, wall clock (s), up to recording it."""
        n = self._count
        return {"time": self._time[:n].copy(), "applied": self._applied[:n].copy(),
                "published": self._published[:n].copy(), "running": self._running[:n].copy(),
                "duration": self._duration[:n].copy()}
