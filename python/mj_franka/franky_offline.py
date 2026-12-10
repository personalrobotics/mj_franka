"""An in-process stand-in for the part of franky that mj_franka.franky_io uses, so that the franky
frontend runs without a robot, a network or franky (docs/hardware.md#the-franky-frontend).

    from mj_franka import franky_io, franky_offline
    robot = franky_offline.Robot(franky_offline.Replay(observations))
    run = franky_io.FrankyRun(robot, session, franky=franky_offline)

It reproduces franky 2.1.0's SimpleTorqueMotion as its source reads (src/motion/
simple_torque_motion.cpp, include/franky/motion/torque_control_utils.hpp); nothing here was
measured on a robot:
  - A torque published with set_torque is picked up at the start of the next period's command:
    the callback runs after the period's command is computed, so it applies from the period after
    the callback (initial_torque, zero, before the first). The callback sees the period's state,
    the period, and the torque applied in it.
  - Every command passes franky's rate limiter, tau = tau_J_d + clamp(tau - tau_J_d,
    +-max_delta_tau), against the robot's last desired torque tau_J_d. Here tau_J_d is the
    torque applied in the previous period (zero in the first); on a robot it is the robot's own
    report. Even when the limit never binds, the sum can differ from tau in the last bit.
  - A motion with no new torque for longer than signal_timeout fails.
  - TorqueStopMotion applies -damping * dq (+ coriolis) until every joint is slower than
    velocity_epsilon, or max_duration has passed, then finishes.
  - A motion passed to move() while another runs takes over at the next period.
  - join_motion(timeout) runs timeout's worth of periods (at least one), then returns whether
    every motion has finished, raising the error that ended one.
libfranka's own filter and torque-rate limiter are not reproduced: the robot records the settings
it was given (calls). Plants say where the observations come from: Replay (recorded) or MuJoCo
(closed loop on the external-torque path).
"""

import builtins

import numpy as np

PERIOD = 0.001  # s
_MOVE, _IDLE = 2, 1  # franka::RobotMode


class Exception(Exception):  # noqa: A001 - franky's own name, as franky_io catches it
    pass


class ControlException(Exception):
    pass


class NetworkException(Exception):
    pass


class TorqueSignalTimeoutException(builtins.Exception):  # in franky, not a franky.Exception
    pass


class Duration:
    def __init__(self, seconds):
        self._s = seconds

    def to_sec(self):
        return self._s

    def to_msec(self):
        return self._s * 1e3


class Errors:
    def __init__(self, joint_reflex=False, cartesian_reflex=False):
        self.joint_reflex, self.cartesian_reflex = joint_reflex, cartesian_reflex


class Torques:
    def __init__(self, tau_J):
        self.tau_J = np.array(tau_J, dtype=np.float64)


class RobotState:
    """The fields franky_io reads."""

    def __init__(self, obs, robot_mode, errors):
        self.q, self.dq = obs["q"], obs["dq"]
        self.time = Duration(obs["time"])
        self._coriolis = obs["coriolis"]
        z7, z6 = np.zeros(7), np.zeros(6)
        self.tau_J, self.tau_J_d = obs.get("tau_J", z7), obs.get("tau_J_d", z7)
        self.tau_ext_hat_filtered = obs.get("tau_ext", z7)
        self.O_F_ext_hat_K = obs.get("wrench_ext", z6)
        self.joint_collision = np.full(7, float(obs.get("joint_collision", False)))
        self.cartesian_collision = np.full(6, float(obs.get("cartesian_collision", False)))
        self.control_command_success_rate = obs.get("success_rate", 1.0)
        self.robot_mode = robot_mode
        self.last_motion_errors = errors


class Model:
    """Coriolis from the plant's observation. coriolis=False reports zero (a planted fault)."""

    def __init__(self, coriolis=True):
        self._on = coriolis

    def coriolis(self, state):
        return np.array(state._coriolis) if self._on else np.zeros(7)


class _Motion:
    def __init__(self):
        self._callbacks = []
        self.finished = False

    def register_callback(self, callback):
        self._callbacks.append(callback)


class SimpleTorqueMotion(_Motion):
    def __init__(self, initial_torque=None, signal_timeout=0.05, compensate_coriolis=False,
                 max_delta_tau=1.0):
        super().__init__()
        if compensate_coriolis:
            raise NotImplementedError("franky_offline reproduces compensate_coriolis=False only")
        if not np.isfinite(max_delta_tau) or max_delta_tau < 0:
            raise ValueError("safety.max_delta_tau must be finite and non-negative")
        self.signal_timeout, self.max_delta_tau = signal_timeout, max_delta_tau
        self._published = np.zeros(7) if initial_torque is None else np.array(initial_torque)
        self._new = False
        self._current = self._published.copy()
        self._last_signal = 0.0

    def set_torque(self, torque):
        torque = np.array(torque, dtype=np.float64)
        if torque.shape != (7,):
            raise TypeError("set_torque(): a 7-vector")
        if not np.all(np.isfinite(torque)):
            raise ValueError("torque must contain only finite values")
        self._published, self._new = torque, True

    def get_torque(self):
        return self._published.copy()

    def _command(self, state, rel_time):
        if self._new:
            self._current, self._new, self._last_signal = self._published, False, rel_time
        elif self.signal_timeout is not None and \
                rel_time - self._last_signal > self.signal_timeout:
            raise TorqueSignalTimeoutException("no new torque signal within the timeout")
        return saturate(self._current, np.array(state.tau_J_d), self.max_delta_tau)


def saturate(tau, tau_J_d, max_delta_tau):
    """franky's saturateTorqueRate, element by element in its order."""
    return tau_J_d + np.minimum(np.maximum(tau - tau_J_d, -max_delta_tau), max_delta_tau)


class TorqueStopMotion(_Motion):
    def __init__(self, damping=None, ramp_duration=0.2, velocity_epsilon=0.02, max_duration=2.0,
                 compensate_coriolis=True, max_delta_tau=1.0):
        super().__init__()
        if ramp_duration != 0.0:
            raise NotImplementedError("franky_offline reproduces ramp_duration=0 only")
        self.damping = np.array(damping, dtype=np.float64)
        self.velocity_epsilon, self.max_duration = velocity_epsilon, max_duration
        self.compensate_coriolis = compensate_coriolis
        self._periods = 0

    def _command(self, state, rel_time):
        tau = -self.damping * np.array(state.dq)
        if self.compensate_coriolis:
            tau = tau + np.array(state._coriolis)
        self._periods += 1
        if np.all(np.abs(state.dq) < self.velocity_epsilon) or \
                self._periods * PERIOD >= self.max_duration:
            self.finished = True
        return tau


class Replay:
    """Recorded observations, one per period: a dict of per-period arrays (q, dq, coriolis, n x 7;
    optional time and the other Observation fields). Commands do not change them. After the last
    one, the arm is reported at rest at its last position."""

    def __init__(self, observations):
        self.obs = {k: np.asarray(v) for k, v in observations.items()}
        self.n, self.i = len(self.obs["q"]), 0

    def peek(self):
        i = min(self.i, self.n - 1)
        o = {k: v[i] for k, v in self.obs.items()}
        o.setdefault("time", self.i * PERIOD)
        if self.i >= self.n:
            o["dq"] = np.zeros(7)
        return o

    def begin(self):
        return self.peek()

    def end(self, tau):
        self.i += 1


class MuJoCo:
    """Closed loop on a MuJoCo model, on the external-torque path. Each period runs mj_step1,
    reports the arm's state with Coriolis = qfrc_bias - qfrc_gravcomp (the controller's
    feedforward), applies the period's torque as qfrc_applied on the arm, and runs mj_step2.
    Gravity is the model's gravity compensation, standing in for the robot's. The arm's
    actuators are switched off (gain and bias zeroed) in the model given, which must be the
    plant's own: the applied torque is the arm's only command."""

    def __init__(self, model, data, joints=tuple(f"joint{j}" for j in range(1, 8))):
        import mujoco
        self._mj, self.m, self.d = mujoco, model, data
        ids = [model.joint(j).id for j in joints]
        self.qadr = [model.jnt_qposadr[i] for i in ids]
        self.dadr = [model.jnt_dofadr[i] for i in ids]
        for a in range(model.nu):
            if model.actuator_trnid[a, 0] in ids:
                model.actuator_gainprm[a, :] = 0.0
                model.actuator_biasprm[a, :] = 0.0
        mujoco.mj_forward(model, data)

    def peek(self):
        d = self.d
        return {"q": d.qpos[self.qadr].copy(), "dq": d.qvel[self.dadr].copy(),
                "coriolis": d.qfrc_bias[self.dadr] - d.qfrc_gravcomp[self.dadr], "time": d.time}

    def begin(self):
        self._mj.mj_step1(self.m, self.d)
        return self.peek()

    def end(self, tau):
        self.d.qfrc_applied[self.dadr] = tau
        self._mj.mj_step2(self.m, self.d)


def reflex(message="motion aborted by reflex! [\"joint_reflex\"]"):
    """An event: the robot's joint reflex ends the motion at this period."""
    def event(robot):
        robot.errors = Errors(joint_reflex=True)
        raise ControlException(message)
    return event


def fault(message="communication_constraints_violation", kind=None):
    """An event: a robot error that is not a reflex ends the motion at this period."""
    def event(robot):
        raise (kind or ControlException)(message)
    return event


class Robot:
    """A franky Robot on a plant. events maps a period index to a function called with the robot
    before that period: it may raise an error that ends the motion (reflex, fault), or act as
    another thread would (session.stop()). calls records every command the robot received."""

    def __init__(self, plant, events=None, coriolis=True, stale_state=False):
        self.plant, self.events = plant, dict(events or {})
        self.model = Model(coriolis)
        self.errors = Errors()
        self.calls = []
        self.periods = 0
        self.applied = []  # per period, the torque the plant received
        self._stale = stale_state  # hand the callback the previous period's state (planted)
        self._last = None
        self._motion = self._next = None
        self._error = None

    @property
    def state(self):
        self.calls.append(("state", {}))
        mode = _MOVE if self._motion is not None else _IDLE
        return RobotState(self.plant.peek(), mode, self.errors)

    def set_collision_behavior(self, *thresholds):
        self.calls.append(("set_collision_behavior", {"thresholds": [np.array(t) for t in
                                                                     thresholds]}))

    def move(self, motion, asynchronous=False, limit_rate=False, cutoff_frequency=100.0):
        self.calls.append(("move", {"motion": type(motion).__name__, "asynchronous": asynchronous,
                                    "limit_rate": limit_rate,
                                    "cutoff_frequency": cutoff_frequency, "period": self.periods}))
        if self._motion is None:
            self._motion, self._start = motion, self.periods
        else:
            self._next = motion
        if not asynchronous:
            while not self.join_motion(1.0):
                pass

    def _period(self):
        k = self.periods
        if k in self.events:
            self.events.pop(k)(self)
        if self._next is not None:
            self._motion, self._next, self._start = self._next, None, k
        m = self._motion
        obs = dict(self.plant.begin())
        obs["tau_J_d"] = self.applied[-1] if self.applied else np.zeros(7)
        state = RobotState(obs, _MOVE, self.errors)
        seen = state if not self._stale or self._last is None else self._last
        self._last = state
        tau = m._command(state, (k - self._start) * PERIOD)
        dt = 0.0 if k == self._start else PERIOD
        for cb in m._callbacks:
            cb(seen, Duration(dt), Duration((k - self._start) * PERIOD), Duration(k * PERIOD),
               Torques(tau))
        self.plant.end(tau)
        self.applied.append(np.array(tau))
        self.periods = k + 1
        if m.finished:
            self._motion = None

    def join_motion(self, timeout=None):
        periods = 10**9 if timeout is None else max(1, round(timeout / PERIOD))
        for _ in range(periods):
            if self._motion is None:
                break
            try:
                self._period()
            except (Exception, TorqueSignalTimeoutException) as e:
                self._motion = self._next = None
                self.calls.append(("error", {"type": type(e).__name__, "message": str(e),
                                             "period": self.periods}))
                raise
        return self._motion is None
