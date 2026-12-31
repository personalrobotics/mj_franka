"""Model-predictive control while the arm moves: the sphere scene of SphereMpc (docs/mpc.md), and
Mpc, the task-independent executor with a planner in Python (docs/async_mpc.md, #102).

    task = mj_franka.SphereTask()
    model = mj_franka.sphere_scene(task)
    mpc = mj_franka.SphereMpc(mj_franka.Panda(model, mj_franka.models.config("panda")))

    mpc = mj_franka.Mpc(controller, planner=plan, lead=0.1, horizon=3.5, fallback="hold")
    mpc.start(controller.capture(data), initial)
    while not mpc.wait(0.05):
        ticks, events = mpc.ticks(), mpc.events()

Observation mode (docs/observations.md, #103): prediction="observed" with an ObservationModel
(the simulated sensor) and an ObservationPolicy; the planner then sees records only, and an
estimator(record) -> Checkpoint (usually mj_franka.estimate) supplies the unobserved state.
"""

import atexit
import threading
import time
import weakref

import mujoco
import numpy as np

from . import models
from ._core import (
    CartesianImpedance,
    CartesianMotion,
    Controller,
    HandoffCheck,
    JointImpedance,
    Motion,
    MpcClock,
    MpcFallback,
    MpcPrediction,
    MpcStatus,
    ObservationRecord,
    RequestStatus,
    _estimate,
    _ObservationModel,
    _ObservationPolicy,
    SphereTask,
    SubmitStatus,
    TorqueControl,
    _MpcCartesianImpedance,
    _MpcCartesianMotion,
    _MpcController,
    _MpcJointImpedance,
    _MpcMotion,
    _MpcTorqueControl,
)


def sphere_scene(task=None, robot="panda"):
    """The packaged robot with the task's soft sphere (contact time constant 50 ms, friction 0.1,
    taking precedence over the arm's own contact parameters), compiled. The same model as the C++
    mj_franka::sphere_scene."""
    task = SphereTask() if task is None else task
    spec = mujoco.MjSpec.from_file(str(models.path(robot)))
    g = spec.worldbody.add_geom(name="sphere", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                size=[task.radius, 0, 0], pos=list(task.center),
                                rgba=[0.85, 0.35, 0.25, 1])
    g.contype, g.conaffinity = 1, 2  # the arm's collision geoms: contype 2, conaffinity 3
    g.priority = 1
    g.solref = [0.05, 1.0]
    g.friction = [0.1, 0.005, 0.0001]
    return spec.compile()


# The native executor for each control: one instantiation each (docs/async_mpc.md, "Proposed API").
_NATIVE = {
    Controller: _MpcController,
    Motion: _MpcMotion,
    CartesianMotion: _MpcCartesianMotion,
    TorqueControl: _MpcTorqueControl,
    JointImpedance: _MpcJointImpedance,
    CartesianImpedance: _MpcCartesianImpedance,
}
_FALLBACKS = {"hold": MpcFallback.HOLD, "stop": MpcFallback.STOP}
_PREDICTIONS = {"exact": MpcPrediction.EXACT, "none": MpcPrediction.NONE,
                "observed": MpcPrediction.OBSERVED}

# Every executor not yet destroyed, and every planner= thread still running (it can outlive
# its Mpc), for the atexit hook below.
_LIVE = weakref.WeakSet()
_PLANNERS = weakref.WeakSet()


@atexit.register
def _shutdown():
    """At interpreter exit, stop and join every executor still running (docs/async_mpc.md, "A
    planner that never returns"), then give the planner= threads up to 1 s in all to return from
    plan(). The joins release the GIL; a daemon planner still running is then frozen by the
    interpreter at finalization, as every daemon thread is."""
    live = [m._native for m in list(_LIVE) if m._native.status != MpcStatus.IDLE]
    for native in live:
        native.stop()
    for native in live:
        native.wait()
    deadline = time.monotonic() + 1.0
    for thread in list(_PLANNERS):
        thread.join(max(0.0, deadline - time.monotonic()))


def _periods(name, seconds, period_s):
    """seconds as a whole number of periods (within 1e-9 s), else ValueError."""
    n = round(seconds / period_s)
    if abs(n * period_s - seconds) > 1e-9:
        raise ValueError(f"{name} must be a whole number of {period_s} s periods, not {seconds}")
    return int(n)

def _body_ids(model, bodies):
    out = []
    for b in bodies or ():
        i = b if isinstance(b, (int, np.integer)) else mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, b)
        if i < 0 or i >= model.nbody:
            raise ValueError(f"no body {b!r} in the model")
        out.append(int(i))
    return out


class ObservationModel:
    """The simulated sensor of observation mode (docs/observations.md, "The sensor"), native, on
    the executor thread. Times are seconds (whole periods); per-tick arrays are indexed by the
    measured tick, and ticks past their end take the default. It draws no random numbers: noise is
    yours, for example from a seeded numpy Generator.

        delay        an arm record's delay: one value, or one per tick
        noise        added to the arm's records: {"q": N x 7, "dq": N x 7} (either may be absent)
        drop         N bools: that tick's record never arrives
        clock        N ints: periods added to that record's source tick (a glitch, or a step)
        bodies       the bodies a camera sees (names or ids): their 13 body values, world frame
        body_period  the camera's period; frame f is measured at tick f x body_period
        body_delay   its latency (both unused, and not converted, without bodies)
        body_noise   F x len(bodies) x 13 values added to frame f
        body_drop    F bools: that frame never arrives

    ObservationModel.recorded(records) delivers observations() of an earlier run unchanged, at
    their arrivals, instead of measuring."""

    def __init__(self, *, delay=0.0, noise=None, drop=None, clock=None, bodies=None,
                 body_period=0.033, body_delay=0.05, body_noise=None, body_drop=None):
        self.delay, self.noise, self.drop, self.clock = delay, noise, drop, clock
        self.bodies, self.body_period, self.body_delay = bodies, body_period, body_delay
        self.body_noise, self.body_drop = body_noise, body_drop
        self._recorded = None

    @classmethod
    def recorded(cls, records, *, bodies=None):
        """Deliver records (ObservationRecords, as observations() returned them) at their
        arrivals, unchanged. bodies: the recording's camera bodies (for the handoff check's)."""
        m = cls(bodies=bodies)
        m._recorded = list(records)
        return m

    def _native(self, model, dt):
        n = _ObservationModel()
        n.bodies = _body_ids(model, self.bodies)
        if self._recorded is not None:
            n.recorded = self._recorded
            return n
        if np.ndim(self.delay) == 0:
            n.delay = _periods("delay", float(self.delay), dt)
        else:
            n.delays = [_periods("delay", float(x), dt) for x in self.delay]
        if self.noise is not None:
            if not isinstance(self.noise, dict) or not set(self.noise) <= {"q", "dq"}:
                raise ValueError('noise is a dict of "q" and "dq", each N x 7')
            parts = {k: np.asarray(v, dtype=np.float64) for k, v in self.noise.items()}
            N = len(next(iter(parts.values())))
            table = np.zeros((N, 14))
            for k, a in parts.items():
                if a.shape != (N, 7):
                    raise ValueError(f"noise[{k!r}] must be N x 7, with one N")
                if k == "q":
                    table[:, :7] = a
                else:
                    table[:, 7:] = a
            n.noise = table.ravel().tolist()
        if self.drop is not None:
            n.drop = np.asarray(self.drop, dtype=bool).astype(np.uint8).tolist()
        if self.clock is not None:
            n.clock = np.asarray(self.clock, dtype=np.int64).tolist()
        if n.bodies:  # without a camera body its period and delay are unused (#103)
            n.body_period = _periods("body_period", self.body_period, dt)
            n.body_delay = _periods("body_delay", self.body_delay, dt)
        if self.body_noise is not None:
            a = np.asarray(self.body_noise, dtype=np.float64)
            if a.ndim != 3 or a.shape[1:] != (len(n.bodies), 13):
                raise ValueError("body_noise must be F x len(bodies) x 13")
            n.body_noise = a.ravel().tolist()
        if self.body_drop is not None:
            n.body_drop = np.asarray(self.body_drop, dtype=bool).astype(np.uint8).tolist()
        return n


class ObservationPolicy:
    """Declared tolerances and invalidation of observation mode (docs/observations.md,
    "Predeclared tolerances and invalidation"), in seconds (whole periods):

        max_age          the oldest arm record a request or a handoff uses
        body_max_age     the oldest camera frame a handoff compares
        latency          a record's declared arrival - tick (None: the sensor's delay when it is
                         one value, else 0)
        clock_tolerance  |arrival - tick - latency| allowed (None: one period)
        max_invalid      drift refusals in a row that end the run MISMATCH
        contact          13 load thresholds of the joint-contact flag (None: the Panda's reflex
                         thresholds)"""

    def __init__(self, *, max_age=0.01, body_max_age=0.1, latency=None, clock_tolerance=None,
                 max_invalid=3, contact=None):
        self.max_age, self.body_max_age, self.latency = max_age, body_max_age, latency
        self.clock_tolerance, self.max_invalid, self.contact = clock_tolerance, max_invalid, contact

    def _native(self, dt, sensor):
        n = _ObservationPolicy()
        n.max_age = _periods("max_age", self.max_age, dt)
        n.body_max_age = _periods("body_max_age", self.body_max_age, dt)
        if self.latency is not None:
            n.latency = _periods("latency", self.latency, dt)
        elif sensor is not None and sensor._recorded is None and np.ndim(sensor.delay) == 0:
            n.latency = _periods("delay", float(sensor.delay), dt)
        n.clock_tolerance = 1 if self.clock_tolerance is None else _periods(
            "clock_tolerance", self.clock_tolerance, dt)
        n.max_invalid = int(self.max_invalid)
        if self.contact is not None:
            n.contact = [float(x) for x in self.contact]
        return n


def estimate(controller, record, *, joints=None, extra=None):
    """The estimate x~(m) (docs/observations.md, "From an observation to a checkpoint"): a
    checkpoint of the record's control from the record and your inputs alone. Its world is the
    model's defaults (qpos0, zero velocity, warm start and applied forces), then the arm's and the
    hand's joints from the record, joints={name or id: (qpos, qvel)} for the scene joints you
    estimate, and the record's time; its other blocks are the record's host blocks, with extra
    replaced when given. ValueError for a joint of the arm or the hand, a wrong size or a
    non-finite value, before anything is built."""
    model = controller.panda.model
    ids, qpos, qvel = [], [], []
    for name, (p, v) in (joints or {}).items():
        j = name if isinstance(name, (int, np.integer)) else mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if j < 0:
            raise ValueError(f"no joint {name!r} in the model")
        ids.append(int(j))
        qpos.append(np.atleast_1d(np.asarray(p, dtype=np.float64)).tolist())
        qvel.append(np.atleast_1d(np.asarray(v, dtype=np.float64)).tolist())
    extra = [] if extra is None else np.asarray(extra, dtype=np.float64).ravel().tolist()
    return _estimate(controller.panda, record, ids, qpos, qvel, extra)


# How a control's commands look in Python (the native core's commands): poses n x 4 x 4,
# joint values n x 7, twists n x 6, or JointImpedance's {"q_d": n x 7, "dq_d": n x 7}.
_POSES, _JOINTS, _TWISTS, _DESIRED = 0, 1, 2, 3


def _flat(kind, commands, name="commands"):
    """commands as the C++ layout takes them: n x command_width, C-contiguous float64 (poses
    column-major, q_d then dq_d). ValueError for a wrong shape."""
    if kind == _DESIRED:
        if not isinstance(commands, dict) or set(commands) != {"q_d", "dq_d"}:
            raise ValueError(f"{name} for JointImpedance are a dict of q_d and dq_d (n x 7 each)")
        q_d = np.asarray(commands["q_d"], dtype=np.float64)
        dq_d = np.asarray(commands["dq_d"], dtype=np.float64)
        if q_d.ndim != 2 or q_d.shape[1] != 7 or dq_d.shape != q_d.shape:
            raise ValueError(f"bad shape for {name}: q_d and dq_d are n x 7 each")
        return np.ascontiguousarray(np.concatenate([q_d, dq_d], axis=1))
    a = np.asarray(commands, dtype=np.float64)
    if kind == _POSES:
        if a.ndim != 3 or a.shape[1:] != (4, 4):
            raise ValueError(f"bad shape for {name}: n x 4 x 4 poses")
        return np.ascontiguousarray(np.swapaxes(a, 1, 2)).reshape(len(a), 16)
    width = 7 if kind == _JOINTS else 6
    if a.ndim != 2 or a.shape[1] != width:
        raise ValueError(f"bad shape for {name}: n x {width}")
    return np.ascontiguousarray(a)


class _EstimateError(Exception):
    """The estimator raised for this decision."""

    def __init__(self, decision, error):
        super().__init__(str(error))
        self.decision, self.error = decision, error


def _request(handle, estimator, timeout):
    """The next request: next_request, or in observation mode with an estimator,
    next_observation, estimator(record) and predict (docs/observations.md). (status, request);
    request None also when the estimator returned None (the decision is then declined). An
    estimator's exception is raised as _EstimateError, with its decision."""
    if estimator is None:
        return handle.next_request(timeout)  # releases the GIL while waiting
    got, request = handle.next_observation(timeout)
    if request is None:
        return got, None
    try:
        estimate = estimator(request.record)
    except Exception as e:
        raise _EstimateError(request.decision, e) from e
    if estimate is None:  # no estimate: the decision is declined (no_winner)
        handle.decline(request.decision)
        return got, None
    return handle.predict(request.decision, estimate)


def _plan(handle, planner, stop_on_error, errors, estimator=None):
    """planner='s thread: each request to plan(request), its answer to the executor. It holds only
    a handle, never the Mpc, so the Mpc can be destroyed while plan() runs; its later answers are
    then ENDED and discarded."""
    while True:
        try:
            got, request = _request(handle, estimator, 0.1)
        except _EstimateError as e:  # the decision fails, as a planner's error does
            if stop_on_error:
                errors.append(e.error)
            handle.fail(e.decision, f"{type(e.error).__name__}: {e.error}", stop_on_error)
            continue
        if got == RequestStatus.ENDED:
            return
        if request is None:
            continue
        if not request.running:  # the committed commands end in a robot stop before T
            handle.decline(request.decision)
            continue
        try:
            commands = planner(request)
            if commands is None:
                handle.decline(request.decision)
            else:
                flat = _flat(handle.commands, commands)
                while handle.submit(request.decision, flat) == SubmitStatus.BUSY:
                    time.sleep(0.001)  # never with one outstanding request; changes nothing
        except Exception as e:  # the planner's error, or commands submit refused
            if stop_on_error:
                errors.append(e)
            handle.fail(request.decision, f"{type(e).__name__}: {e}", stop_on_error)


class Mpc:
    """The native executor of docs/async_mpc.md for a configured control, with your planner.

    controller is a control make_pool takes: Controller (its period is the 10 ms tick), Motion,
    CartesianMotion, TorqueControl, JointImpedance or CartesianImpedance. Mpc reads its Panda and
    configuration, as make_pool does, and builds its own executor and predictor: your control and
    data are never touched. Times are seconds, each a whole number of the control's periods
    (ValueError otherwise):

        lead      T - k: from a request's observation to its handoff, the bound on planning time
        horizon   the longest plan (its slots are preallocated)
        period    the least time between observations; 0: as soon as the last decision resolved
        execute   the longest prefix of a plan to execute; None: all of it
        delay     DETERMINISTIC clock only: when after k each decision's plan is delivered, one
                  value or one per decision (None: one period)

    Commands have the shape the control's pool takes for one candidate: n x 4 x 4 poses
    (CartesianImpedance, and CartesianMotion's pose type), n x 6 twists (CartesianMotion's velocity
    type), n x 7 joint values (Controller's targets, Motion's commands, TorqueControl's torques),
    or a dict {"q_d": n x 7, "dq_d": n x 7} (JointImpedance). requests' committed commands have
    the same form.

    fallback ("hold" or "stop") is required: what the executor does once the active plan's
    executable commands run out. "hold" is refused (ValueError) for TorqueControl, Motion and
    CartesianMotion, and under it a JointImpedance plan, and the initial commands, must end with
    dq_d exactly zero (else submit and start raise ValueError). A Motion or CartesianMotion with
    an external torque is refused. With planner=, a daemon thread calls planner(request) for each
    request and submits what it returns (commands) or declines None. If it raises, the decision
    fails: with on_error="stop" the run then ends ERROR and wait() re-raises; with "continue" the
    run goes on. Without planner=, plan on your own thread with requests(), submit and decline.
    check is a HandoffCheck (None: q, dq and contact, exactly); prediction="none" is the stale
    baseline. terminate is a compiled callback (mj_franka.stop_near, stop_on_contact,
    stop_in_region, or your own), run on the executor after each physics step, after the robot's
    own checks: a nonzero code ends the run TERMINATED with that reason, unless the robot stopped
    at the same step. trace and bodies are the tick log's rows, as a rollout's trace= and bodies=
    (True: the control's kernel's default row; False: none; or a list of groups, with bodies
    naming the bodies group's). max_ticks and max_decisions bound the run; executor_cpu pins the
    executor thread (Linux). _faults is for the tests: (body id, force (N, world frame), from tick,
    to tick), a force on one body of the executor's world alone.

    The executor is native and never takes the GIL. stop(), wait() and destruction end it
    without the planner's cooperation; at interpreter exit an atexit hook stops and joins every
    executor still running. wait_planner(timeout) waits for planner='s thread, separately."""

    def __init__(self, controller, *, lead, horizon, fallback, period=0, execute=None,
                 planner=None, on_error="stop", check=None, prediction="exact", terminate=None,
                 trace=True, bodies=None, max_decisions=None, max_ticks=None,
                 clock=MpcClock.REAL_TIME, delay=None, executor_cpu=None, observe=None,
                 policy=None, estimator=None, observation_log=4096, _faults=None):
        native = _NATIVE.get(type(controller))
        if native is None:
            raise TypeError(f"Mpc takes a {', '.join(t.__name__ for t in _NATIVE)}, "
                            f"not a {type(controller).__name__}")
        if fallback not in _FALLBACKS:
            raise ValueError(f"fallback must be 'hold' or 'stop', not {fallback!r}")
        if prediction not in _PREDICTIONS:
            raise ValueError(
                f"prediction must be 'exact', 'none' or 'observed', not {prediction!r}")
        observing = prediction == "observed"
        if not observing and (observe is not None or policy is not None or estimator is not None):
            raise ValueError("observe=, policy= and estimator= are prediction='observed''s")
        if observing and check is None:
            raise ValueError("observation mode needs check=, with q and dq tolerances above 0 "
                             "(docs/observations.md)")
        if estimator is not None and not callable(estimator):
            raise TypeError("estimator must be callable: estimator(record) -> Checkpoint or None")
        if on_error not in ("stop", "continue"):
            raise ValueError(f"on_error must be 'stop' or 'continue', not {on_error!r}")
        if planner is not None and not callable(planner):
            raise TypeError("planner must be callable: plan(request) -> commands or None")
        dt = controller.panda.model.opt.timestep  # the period: one physics step, or the tick
        if isinstance(controller, Controller):
            dt *= controller.panda.config.substeps
        delays, default_delay = [], 1
        if delay is not None:
            if clock != MpcClock.DETERMINISTIC:
                raise ValueError("delay is the DETERMINISTIC clock's")
            if isinstance(delay, (int, float)):
                default_delay = _periods("delay", delay, dt)
            else:
                delays = [_periods("delay", d, dt) for d in delay]
        self._native = native(
            controller, lead=_periods("lead", lead, dt), period=_periods("period", period, dt),
            horizon=_periods("horizon", horizon, dt),
            execute=0 if execute is None else _periods("execute", execute, dt),
            fallback=_FALLBACKS[fallback], prediction=_PREDICTIONS[prediction],
            check=HandoffCheck() if check is None else check,
            max_decisions=0 if max_decisions is None else max_decisions,
            max_ticks=0 if max_ticks is None else max_ticks, clock=clock, delay=delays,
            default_delay=default_delay, executor_cpu=executor_cpu, terminate=terminate,
            trace=trace, bodies=bodies, faults=_faults,
            observe=(observe or ObservationModel())._native(controller.panda.model, dt)
            if observing else _ObservationModel(),
            policy=(policy or ObservationPolicy())._native(dt, observe) if observing
            else _ObservationPolicy(),
            observation_log=observation_log)
        self._estimator = estimator
        self._planner, self._stop_on_error = planner, on_error == "stop"
        self._errors = []
        self._thread = None
        _LIVE.add(self)

    def start(self, parent, initial):
        """Start the executor from parent (a running Checkpoint of the control, as
        controller.capture(data) gives) with the initial commands (in the control's form),
        decision 0. Once. terminate= is cloned here. With planner=, start its thread."""
        self._native.start(parent, _flat(self._native.commands, initial, "initial"))
        if self._planner is not None:
            self._thread = threading.Thread(
                target=_plan, args=(self._native.handle(), self._planner, self._stop_on_error,
                                    self._errors, self._estimator),
                name="mj_franka.Mpc planner", daemon=True)
            self._thread.start()
            _PLANNERS.add(self._thread)

    def stop(self):
        """End the run at the next tick boundary. Returns at once."""
        self._native.stop()

    def wait(self, timeout=None):
        """Wait for the executor to end, and join it (None: no bound; it never waits for the
        planner). True once it has ended. Releases the GIL. Re-raises the planner's exception
        if it ended the run (on_error="stop")."""
        ended = self._native.wait(timeout)
        if ended and self._errors and self._native.status == MpcStatus.ERROR:
            raise self._errors[0]
        return ended

    def wait_planner(self, timeout=None):
        """Wait for planner='s thread to return, and join it (None: no bound). True once it has
        returned, and without planner=; False at the timeout, the thread still running. It returns
        only after the run has ended and plan() has returned, so a plan() that took a request
        before the end may still be running when wait() returns. Call this before reusing
        anything plan() uses, such as a pool. Releases the GIL; stop() and wait() never wait
        for the planner."""
        if self._thread is None:
            return True
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def requests(self, timeout=0.1):
        """Without planner=: yield each PlanRequest as the executor issues it, until the run
        ends. The GIL is released while waiting. Answer each with submit or decline, from this
        one thread."""
        if self._planner is not None:
            raise RuntimeError("requests() is for a run without planner=")
        while True:
            try:
                got, request = _request(self._native, self._estimator, timeout)
            except _EstimateError as e:
                self._native.fail(e.decision, f"{type(e.error).__name__}: {e.error}", False)
                raise e.error
            if got == RequestStatus.ENDED:
                return
            if request is not None:
                yield request

    def submit(self, request, commands):
        """Answer request with commands (1 to horizon of them, in the control's form), copied:
        your array may change once this returns. Never waits. Returns a SubmitStatus: QUEUED,
        OBSOLETE (not the outstanding decision), ENDED (the run is over: discarded) or BUSY (never
        for a correct planner; nothing changed)."""
        return self._native.submit(request.decision, _flat(self._native.commands, commands))

    def decline(self, request):
        """Answer request with no plan (NO_WINNER): the active plan continues."""
        return self._native.decline(request.decision)

    @property
    def status(self):
        """The run's MpcStatus: RUNNING, then how it ended."""
        return self._native.status

    @property
    def reason(self):
        """The Terminate's code once the run has ended TERMINATED; otherwise 0."""
        return self._native.reason

    @property
    def robot_status(self):
        """The control's status at the end, as a rollout's (RolloutStatus)."""
        return self._native.robot_status

    @property
    def error(self):
        """The message of the last failed decision, or ''."""
        return self._native.error

    @property
    def period_s(self):
        return self._native.period_s

    @property
    def trace_columns(self):
        """The names of a tick's row (ticks()['row']): the control's trace row after the period,
        of trace='s groups and bodies='s bodies, as a rollout's trace_columns."""
        return self._native.trace_columns

    @property
    def dropped(self):
        """Entries dropped from full logs."""
        return self._native.dropped

    def ticks(self):
        """The ticks logged since the last call, oldest first, as arrays: tick, wall_ns (since
        start), decision (the active plan's; 0: the initial commands), index (into its commands),
        flags (MPC_*) and row (n x len(trace_columns))."""
        return self._native.ticks()

    def events(self):
        """The plan events since the last call, as arrays: kind (MpcEventKind), decision, tick
        (the executor acted on it), handoff, delivered, q_error and dq_error (at T), and with
        check.bodies the largest position_error (m) and orientation_error (rad) over the bodies,
        and velocity_error (n x 2: m/s, rad/s; 0 unless velocity is compared)."""
        return self._native.events()

    def decisions(self):
        """The decisions answered since the last call, as arrays: decision, tick (k), handoff (T),
        delivered (the deterministic clock's declared tick; 0 in real time), wall_snapshot_ns,
        wall_request_ns, wall_answer_ns, answer (MpcAnswer), length (executable commands), q, dq
        and contact (predicted at T) and running."""
        return self._native.decisions()

    def observations(self):
        """Observation mode: every ObservationRecord and camera entry (arm False, one frame in
        bodies) as it arrived since the last call, with its verdict (ACCEPTED, SUPERSEDED, CLOCK).
        ObservationModel.recorded takes them back."""
        return self._native.observations()

    def oracle(self):
        """Observation mode, once the run has ended (RuntimeError before): the executor's exact
        checkpoints, (decision, tick, Checkpoint): x(k) when each request was issued and x(T) at
        each handoff. For evaluation only (docs/observations.md, "The oracle")."""
        return self._native.oracle()

    def final_checkpoint(self):
        """Once the run has ended: the executor's state where it stopped. A parent for a new run
        when branchable(final_result().status)."""
        return self._native.final_checkpoint()

    def final_result(self):
        """Once the run has ended: its RolloutResult (status as #101's, periods attempted,
        physics steps, stop_step)."""
        return self._native.final_result()
