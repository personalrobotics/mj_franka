"""TorquePool, JointImpedancePool, MotionPool and CartesianMotionPool (docs/rollout.md, "Every
command mode", #100), and every kernel's terminal record, ids and children (docs/outcomes.md, #101),
from an installed wheel, on the Panda and the FR3.

    python tests/test_batch_kernels.py <report.json>

Each arm stands at its home keyframe above a table whose top is 1 cm below the hand's end
effector frame (contact solref 0.05 s, so that the hand can rest on it). For each kernel there are
two parents, captured from the standalone control driven toward joint targets: a free one (100
periods of a wave on joint 1) and a contact one (joint 2 forward until the hand meets the table,
then held 100 periods). TorquePool runs libfranka's defaults (filter and rate limiter on) with the
rate check on; its fault candidates run a second pool and parent with the filter and limiter off.
Candidates are T = 600 periods of commands toward joint targets from the parent's held target:
free 0.2 rad along joint 1; changing waves on joints 1 and 7; press 0.001 rad deeper on joint 2;
lift 0.1 rad up on joint 2; reflex 0.4 rad deeper on joint 2 in 50 periods; smooth a small wave on
joint 1; early (JointImpedancePool) 1.5 rad deeper at once. TorquePool's commands are the torques
of libfranka's joint impedance example's gains (with Coriolis) recorded once on the standalone
control, replayed open loop; fault is smooth with a 2 N m jump on joint 2 from period 50, early
the same jump from period 0. JointImpedancePool's q_d are the targets and dq_d their differences.
MotionPool runs four modes: joint position and joint velocity under the internal joint impedance
controller, and joint position and velocity under the internal Cartesian impedance controller (#96),
each with libfranka's defaults (filter and rate limiter on). Its commands are the joint targets
(position), or their differences per period (velocity; reflex pushes joint 2 at 0.5 rad/s
throughout). Its free parent is held 100 periods with a wave on joint 1, as above. Its fault
candidates run a second pool and parent (held, no wave) with the filter and limiter off: smooth a
cosine step of 0.05 rad on joint 1, fault the same with a jump on joint 2 (0.01 rad, or 1 rad/s) from
period 50, early the same jump from period 0. Its standalone oracle is Motion stepped with the same
commands; a MotionPeriod carries no load, so the load columns' oracle replays the run from home
(the parent's lead, then the candidate) through JointImpedance with the motion's desired states, or
under the Cartesian controller through TorqueControl (filter and limiter off, no rate check) with its
published torques, and a period that rejected its command before the physics step has zero load.
CartesianMotionPool runs six modes, each with libfranka's defaults, in the scene with the table
2 cm below the end effector: pose and twist under the internal joint impedance controller, each
without and with the elbow (start()'s elbow, held; changing also moves q3), and pose and twist
under the internal Cartesian impedance controller. Poses are n x T x 4 x 4 row-major, twists the
poses' differences per period. Its parents: contact lowers the end effector at up to 0.01 m/s
until the hand meets the table, then holds; free moves it 2 mm along y and back. Its candidates
are offsets of the end effector from the held pose, each with continuous acceleration: free 5 cm
along y; changing along x and y; press 1 mm down; lift 3 cm up; reflex down at up to 0.1 m/s;
smooth 2 cm along y; fault the same with a jump of 5 mm (or 0.2 m/s) down from period 50, early
from period 0 (filter and limiter off). Its standalone oracle is CartesianMotion run one period
at a time, with the load columns replayed as MotionPool's.
With an external torque (#97), each pool is given one native law, of which each worker runs its
own copy: MotionPool in joint position and velocity, and CartesianMotionPool in pose and in twist
with the elbow, with JointImpedanceLaw (libfranka's joint impedance example's gains, toward the
generator's desired joints). Their candidates are the same commands with law targets that differ
per candidate (a feedforward torque on one joint, reached smoothly), and every check below runs on
them, the load columns replayed through TorqueControl as under the internal Cartesian controller.
CartesianMotionPool also runs CartesianImpedanceLaw toward the commanded pose (16 values
column-major per period): free, changing and smooth.
Checks, for each arm and kernel:
  standalone   every candidate of one batch (4 workers, trace) equals the standalone control
               restored from the same parent and stepped with the same commands, bitwise: every
               trace row (t, q, the end effector's position, the arm-contact flag, the reflex's
               load), status, periods, steps, stop_step and child; steps counted from the
               standalone mjData's time and the child's simulated time the parent's plus steps
               timesteps; rows past a candidate's end are NaN and invalid. Predicted: free, changing, smooth and lift complete; press
               complete with the arm in contact in at least 5% of its periods (the hand rests on
               the table, intermittently); reflex ends in the reflex; fault ends in a fault at
               period 51 and early at period 1 (TorquePool); early ends in the reflex within 5
               periods (JointImpedancePool)
  stops        reflex stops at its last period's physics step (steps = periods, stop_step 1);
               TorquePool's and MotionPool's early rejects its first command before any physics
               step (1 period, 0 steps, stop_step 0, its one row valid with the parent's time and
               zero load, the child's world the parent's) and fault its command at period 51
               (50 steps, stop_step 0, row 51 valid with row 50's time and zero load, NaN after)
  restored     press interrupted at periods 1, 150 and 450, its child the parent of a batch that
               runs the rest: the trace rows and the final child equal the uninterrupted run's
  aba          A (press), B (lift), A on a one-worker pool, in one batch and in three: every A
               equals A on a fresh pool
  permuted     the contact batch reversed and shuffled (seeded): each candidate's outcome unchanged
  outcomes     (docs/outcomes.md, #101) the terminal record of every candidate of the standalone,
               stops and identity batches equals the child's world state bitwise (time, q, dq),
               the robot model's pose of q (and the restored control's pose(data)), and its trace's
               last valid row (load, contact), with a message exactly on a fault, the control's
               reason; a zero-period candidate's record equals batch.start, which is the parent's.
               ids permuted with the shuffled contact batch permute the results; ids are copied at
               the call (the caller's array changed afterwards) and read-only; children=False gives
               no children and terminal=False no record, everything else bitwise. Pool and
               ImpedancePool the same: Pool's presses from a parent on the table (free, contact,
               the reflex, a monitored limit, zero periods) against the standalone Controller
               restored and run; ImpedancePool's hold, slide, reflex and stop_force presses
  workers      1, 4 and 16 workers: bitwise the same
  generation   a batch from press's child equals the standalone control continued from that child
  prefix       press's and reflex's first k periods (k = 1, 200, and reflex's last), run
               standalone, reproduce the trace rows, the child of a batch with periods = k, and
               the stop decision
  early exit   a neighbor that ends in its first periods (TorquePool: early's fault at period 1;
               JointImpedancePool: early's reflex) leaves every other candidate's outcome unchanged
  identity     zero-period candidates mixed with moves: child equal to the parent, complete,
               0 periods and steps, stop_step 0, no valid row
  refusals     each refused with ValueError (TypeError for a wrong kind of argument) naming the
               cause, before any worker is touched: a parent of another model (the table 1 cm
               further along x); of another layout
               (tick, and the other kernel's); of another control configuration (TorquePool: rate
               limiter off against on, and the rate check off against on); a parent that may not be
               branched from (a reflex child; TorquePool also a fault child); a nonfinite command
               (TorquePool: torque; JointImpedancePool: q_d and dq_d); periods negative, above T or
               of the wrong length; commands of the wrong shape (JointImpedancePool: dq_d's shape
               not q_d's), or of a non-numeric dtype; missing arrays; nonfinite values in two
               items of a batch of 16 x 4096 periods, which the workers check: the lower item is
               named, with its period; ids that repeat, of the wrong length, or floats
               (TypeError). Then n = 0 and T = 0 are valid (identity), and the next
               valid batch equals a fresh kernel's bitwise. MotionPool also: a parent of another
               control configuration (the rate limiter off against on), a fault and a finished
               parent, a command nonfinite, finish of the wrong length or not booleans;
               CartesianMotionPool the same, with a pose or twist nonfinite, an elbow nonfinite
               and elbows of the wrong shape
  finish       MotionPool and CartesianMotionPool: from the free parent, rest (hold the target)
               with finish ends finished at period T, changing with finish ends in a fault at T
               (finishing while moving), each equal to the standalone motion
  checkpoint   MotionPool's Motion alone: capture at period 150 of a 300-period press, restored into
               a new motion and data, continues bitwise as the uninterrupted run (every
               MotionPeriod field, and the final capture); its layout is motion_joint_impedance
               (motion under the Cartesian controller); a tick (0.4) checkpoint, another
               control's (joint_impedance), the other controller's motion layout and another
               configuration's are refused naming the cause. CartesianMotionPool's the same
               (every period array), with the layouts cartesian_motion and
               cartesian_motion_external
  elbow        CartesianMotionPool with the elbow: changing (whose elbow moves) with its elbows
               and with None each equals the standalone motion, and the two differ (a held
               start() elbow is bitwise the same command as none)
  qualify      CartesianMotionPool: the standalone CartesianMotion's fault and early end in a
               fault named as libfranka names the robot's errors (cartesian_motion_generator_*),
               recorded in the report
  laws         with an external torque: both native laws declare no state (state_size 0); each
               worker's law is the pool's own copy (new gains on the caller's CartesianImpedanceLaw
               change no batch of the existing pool, and do change a new pool's); refused: a law
               target nonfinite (also in a batch the workers check), of the wrong shape, missing,
               or rejected by the law's check_target; law_targets without laws; laws without
               external_torque, external_torque without laws, and a Python subclass of a native law
  make_pool    for every kernel above, on its contact parent (and its filter-off variant's, on
               the free parent), and for Pool (a tick Controller pressing joint 2 onto the table)
               and ImpedancePool (CartesianImpedance lowering its target 2 cm onto it over 3 s,
               its peak reflex use under half the threshold), on both arms: make_pool on the
               configured standalone control returns the kernel class, and
               its batch equals the directly constructed kernel's, bitwise. Gains are read at
               make_pool: CartesianImpedance.set_gains (and CartesianImpedanceLaw.set_gains on a
               CartesianMotion's law) before it gives the pool of a direct kernel with those
               gains; set after it, they change no batch of the pool. A pool outlives its control,
               Panda and model (del, gc.collect()) with its batch unchanged, and holds no
               reference to the control. Refused: a Panda, a pool and None (TypeError, naming the
               supported controls), and a motion whose law is defined in Python (ValueError); a
               control's panda and law properties are the objects it was built with
Mode switch (docs/rollout.md, "Switching modes from a child"), for each arm, over 14 modes: the
12 above (MotionPool in joint position and velocity, each also under the internal Cartesian
controller, and in joint position with JointImpedanceLaw; CartesianMotionPool in pose and twist,
each also under the internal Cartesian controller, and in pose with CartesianImpedanceLaw;
TorquePool; JointImpedancePool) and Pool's and ImpedancePool's, all in the scene with the table 2 cm
below. Each mode's parent is its control started (Pool: Controller.reset with the measured
joints) at one world state in contact (JointImpedancePool's contact parent's), and its batch of 300
periods (Pool: 30 ticks) gives its children: hold (complete), push (stopped: the reflex, or for
CartesianImpedanceLaw a fault) and, for a motion, hold finished at its last period (finished). Two
different things are checked apart:
  continuation (same layout) hold split at its half, the half's child the parent of a batch that
               runs the rest, equals the uninterrupted run, bitwise. A switch is not one: the hold
               child restarted in its own mode (start() at its world) equals a fresh start there,
               has the child's world, and differs from the child, and so does its continuation:
               none of the old control's history carries over
  new parent   for every ordered pair of modes of distinct layouts (164 per arm) and every child of
               the first: the child given to the second mode's pool is refused, naming its layout,
               before any worker is touched; the switch (the child's world set on a reused
               scratch mjData, mj_forward, a new control's start(), capture) equals bitwise the
               second mode's control started from a fresh mjData given that world state; and a
               batch from it (hold and push for 100 periods, Pool: hold and a 0.01 rad press over
               10 ticks) equals its standalone continuation: child, periods and status (a Pool
               child the limit monitor stopped has every block but its status, limit, as
               Checkpoint.capture gives it)
  planted      a switch that keeps the old control's state (the second mode's control
               restored from its own hold child, then given the child's world, not started) and
               one that skips start() (a new control given the world and captured) each differ
               from the fresh start on every switch
Writes the report (digests and pass flags, no timings) and exits 1 if any check failed. Running it
twice gives the same report.
"""

import gc
import hashlib
import json
import sys
import types

import mujoco
import numpy as np

import mj_franka
import mj_franka.hardware

FAILURES = []
REPORT = {}
T = 600
SOLREF = [0.05, 1.0]  # the table's contact: soft enough that the hand rests on it
RS = mj_franka.RolloutStatus


def check(section, name, ok, detail=""):
    REPORT.setdefault(section, {})[name] = {"ok": bool(ok), "detail": detail}
    print(f"{section:24} {'ok  ' if ok else 'FAIL'} {name}{': ' + detail if detail else ''}")
    if not ok:
        FAILURES.append(f"{section}: {name}")


def digest(*arrays):
    h = hashlib.sha256()
    for a in arrays:
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()[:16]


def cp_digest(children):
    return digest(*[np.concatenate([c.world, c.controller, c.control]) for c in children])


# ---------------- the scene and its arm ----------------

class Arm:
    def __init__(self, robot, table_dx=0.0, drop=0.01):
        self.robot = robot
        path = str(mj_franka.models.path(robot))
        bare = mujoco.MjModel.from_xml_path(path)
        d = mujoco.MjData(bare)
        mujoco.mj_resetDataKeyframe(bare, d, bare.key("home").id)
        mujoco.mj_forward(bare, d)
        ee = mj_franka.CartesianImpedance(mj_franka.Panda(bare, mj_franka.models.config(robot)))
        x, y, z = ee.forward(d.qpos[:7].copy())[:3, 3]
        top = z - drop
        spec = mujoco.MjSpec.from_file(path)
        spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, top / 2], pos=[x + table_dx, y, top / 2],
                                solref=SOLREF)
        self.model = spec.compile()
        self.panda = mj_franka.Panda(self.model, mj_franka.models.config(robot))
        self.ee = mj_franka.CartesianImpedance(self.panda)
        m = self.model
        link1 = m.body("link1").id
        self.arm = np.zeros(m.nbody, bool)
        for b in range(1, m.nbody):
            a = b
            while a > 0 and a != link1:
                a = m.body_parentid[a]
            self.arm[b] = a == link1
        self.table = m.geom("table").id

    def home(self):
        d = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, d, self.model.key("home").id)
        mujoco.mj_forward(self.model, d)
        return d

    def contact(self, d):
        m = self.model
        return any(self.arm[m.geom_bodyid[c.geom1]] or self.arm[m.geom_bodyid[c.geom2]]
                   for c in d.contact[:d.ncon])

    def on_table(self, d):
        return any(self.table in (c.geom1, c.geom2) for c in d.contact[:d.ncon])

    def row(self, d, s):
        return [s.time, *s.q, *self.ee.forward(np.array(s.q))[:3, 3],
                1.0 if self.contact(d) else 0.0, *s.load]


# ---------------- the kernels, uniformly ----------------

PD_K = np.array([600.0, 600, 600, 600, 250, 150, 50])  # libfranka's joint impedance example's
PD_D = np.array([50.0, 50, 50, 20, 20, 20, 10])


def ramp(n):
    return np.minimum(1.0, np.arange(T, dtype=float) / n)


def joint_targets(qt, kind):
    """T joint targets from the parent's held target qt: the candidate's intent."""
    k = np.arange(T, dtype=float)
    q = np.repeat(qt[None], T, 0)
    if kind == "free":
        q[:, 0] += 0.2 * (1 - np.cos(np.pi * k / T)) / 2
    elif kind == "changing":
        for j, f, a in ((0, 1, 0.1), (6, 2, 0.2), (6, 5, 0.05)):
            q[:, j] += a * np.sin(2 * np.pi * f * k / T)
    elif kind == "press":
        q[:, 1] += 0.001 * ramp(100)
    elif kind == "lift":
        q[:, 1] -= 0.1 * ramp(100)
    elif kind == "reflex":
        q[:, 1] += 0.4 * ramp(50)
    elif kind == "early":
        q[:, 1] += 1.5
    elif kind in ("smooth", "fault"):
        q[:, 0] += 0.05 * np.sin(2 * np.pi * k / T)
    return q


def lead_to(arm, ctl, step, contact, wave=0.05):
    """Drive a started control from home to a parent: free, a wave (of this amplitude) on joint 1
    for 100 periods; contact, joint 2 forward until the hand meets the table, then held 100
    periods. step(qt) runs one period toward joint target qt. Returns the held target."""
    d = arm.home()
    ctl.start(d)
    q0 = d.qpos[:7].copy()
    qt = q0.copy()
    held = None
    for k in range(4000):
        if contact:
            if held is None and arm.on_table(d):
                held = k
            if held is None:
                qt[1] += 0.00002
            elif k - held >= 100:
                break
        else:
            if k >= 100:
                break
            qt[0] = q0[0] + wave * np.sin(np.pi * k / 100)
        step(d, qt)
    assert ctl.status == mj_franka.MotionStatus.RUNNING, ctl.reason
    return d, qt.copy()


class Torque:
    """TorquePool's candidates: the torques a joint PD law (with Coriolis) requests when run on the
    standalone control from the parent toward each joint target, recorded once, then replayed
    open loop. fault adds a 2 N m jump on joint 2 from period 50 (early: from period 0)."""
    name = "TorquePool"

    def __init__(self, arm, config=None, check_rate=True):
        self.arm = arm
        self.config = config or mj_franka.TorqueConfig()
        self.check_rate = check_rate

    def control(self):
        return mj_franka.TorqueControl(self.arm.panda, self.config, self.check_rate)

    def pool(self, workers):
        return mj_franka.TorquePool(self.arm.panda, self.config, workers,
                                    check_rate=self.check_rate)

    def step(self, ctl, d, cmd, k, n):
        return ctl.step(d, cmd[k])

    def rollout(self, pool, parent, cmd, periods=None, trace=True, **kw):
        return pool.rollout(parent, cmd, periods, trace=trace, **kw)

    def take(self, cmd, idx):
        return cmd[idx]

    def tail(self, cmd, k):
        return np.ascontiguousarray(cmd[:, k:])

    @staticmethod
    def pd(ctl, d, qt):
        return PD_K * (qt - d.qpos[:7]) - PD_D * d.qvel[:7] + ctl.coriolis(d)

    def parent(self, contact):
        ctl = self.control()
        d, qt = lead_to(self.arm, ctl, lambda d, q: ctl.step(d, self.pd(ctl, d, q)), contact)
        return ctl.capture(d), qt

    def commands(self, parent, qt, kinds):
        out = np.zeros((len(kinds), T, 7))
        for i, kind in enumerate(kinds):
            q = joint_targets(qt, kind)
            d, ctl = mujoco.MjData(self.arm.model), self.control()
            ctl.restore(d, parent)
            for k in range(T):
                out[i, k] = self.pd(ctl, d, q[k])
                if ctl.status == mj_franka.MotionStatus.RUNNING:
                    ctl.step(d, out[i, k])
            if kind == "fault":
                out[i, 50:, 1] += 2.0
            elif kind == "early":
                out[i, :, 1] += 2.0
        return out


class JointImp:
    """JointImpedancePool's candidates: q_d the joint targets, dq_d their differences per period."""
    name = "JointImpedancePool"

    def __init__(self, arm):
        self.arm = arm

    def control(self):
        return mj_franka.JointImpedance(self.arm.panda)

    def pool(self, workers):
        return mj_franka.JointImpedancePool(self.arm.panda, workers)

    def step(self, ctl, d, cmd, k, n):
        return ctl.step(d, cmd[0][k], cmd[1][k])

    def rollout(self, pool, parent, cmd, periods=None, trace=True, **kw):
        return pool.rollout(parent, q_d=cmd[0], dq_d=cmd[1], periods=periods, trace=trace, **kw)

    def take(self, cmd, idx):
        return (cmd[0][idx], cmd[1][idx])

    def tail(self, cmd, k):
        return (np.ascontiguousarray(cmd[0][:, k:]), np.ascontiguousarray(cmd[1][:, k:]))

    def parent(self, contact):
        ctl, zero = self.control(), np.zeros(7)
        d, qt = lead_to(self.arm, ctl, lambda d, q: ctl.step(d, q, zero), contact)
        return ctl.capture(d), qt

    def commands(self, parent, qt, kinds):
        q = np.stack([joint_targets(qt, kind) for kind in kinds])
        dq = np.zeros_like(q)
        dq[:, 1:] = (q[:, 1:] - q[:, :-1]) / 0.001
        return (q, dq)


def key(cp):
    return cp_digest([cp])


class Mot:
    """MotionPool's candidates: commands (n x T x 7) and finish flags (n), as a pair. Keeps, per
    parent, the periods from home that led to it, for the load columns' replay oracle."""

    def __init__(self, arm, label, velocity=False, cartesian=False, raw=False):
        self.arm, self.velocity, self.cartesian, self.raw = arm, velocity, cartesian, raw
        self.label, self.name = label, f"MotionPool ({label})"
        c = mj_franka.MotionConfig()
        if velocity:
            c.type = mj_franka.MotionType.JOINT_VELOCITY
        if cartesian:
            c.controller = mj_franka.InternalController.CARTESIAN_IMPEDANCE
        if raw:
            c.limit_rate, c.cutoff_frequency = False, 1000.0
        self.config = c
        self.layout = "motion" if cartesian else "motion_joint_impedance"
        self.history = {}

    def variant(self, arm=None, **kw):
        """The same kernel on another arm, or with other options."""
        args = dict(velocity=self.velocity, cartesian=self.cartesian, raw=self.raw)
        args.update(kw)
        return Mot(arm or self.arm, self.label, **args)

    def control(self):
        return mj_franka.Motion(self.arm.panda, self.config)

    def pool(self, workers):
        return mj_franka.MotionPool(self.arm.panda, self.config, workers)

    def rollout(self, pool, parent, cmd, periods=None, trace=True, **kw):
        return pool.rollout(parent, cmd[0], periods, finish=cmd[1], trace=trace, **kw)

    def take(self, cmd, idx):
        return (cmd[0][idx], cmd[1][idx])

    def tail(self, cmd, k):
        return (np.ascontiguousarray(cmd[0][:, k:]), cmd[1])

    external = False  # MotLaw: with an external torque

    @staticmethod
    def entry(d, t0, s):
        return (np.array(s.q_d), np.array(s.dq_d), np.array(s.tau_published), d.time != t0)

    def lead_step(self, ctl, d, cmd):
        return ctl.step(d, cmd)

    def advance(self, ctl, d, cmd, k, finished):
        """Candidate cmd's period k on the standalone motion."""
        return ctl.step(d, cmd[0][k], finished)

    def parent(self, contact):
        ctl, hist, last = self.control(), [], {}

        def step(d, q):
            # The first command is the measured joints (zero velocity): libfranka 0.21.3 takes a
            # position motion's first command as its reference.
            q = q if "q" in last else d.qpos[:7].copy()
            prev = last.get("q", q)
            cmd = (q - prev) / 0.001 if self.velocity else q
            last["q"] = q.copy()
            t0 = d.time
            hist.append(self.entry(d, t0, self.lead_step(ctl, d, cmd)))

        d, qt = lead_to(self.arm, ctl, step, contact, wave=0.0 if self.raw else 0.005)
        cp = ctl.capture(d)
        self.history[key(cp)] = hist
        return cp, qt

    def commands(self, parent, qt, kinds):
        out = np.zeros((len(kinds), T, 7))
        for i, kind in enumerate(kinds):
            if kind in ("smooth", "fault", "early"):
                q = np.repeat(qt[None], T, 0)
                q[:, 0] += 0.05 * (1 - np.cos(np.pi * np.arange(T) / T)) / 2
            elif kind == "rest":
                q = np.repeat(qt[None], T, 0)
            elif kind == "lift":  # as above, but smooth: a position motion's limiter overshoots
                q = np.repeat(qt[None], T, 0)
                q[:, 1] -= 0.1 * (1 - np.cos(np.pi * np.minimum(1.0, np.arange(T) / 300))) / 2
            else:
                q = joint_targets(qt, kind)
            if self.velocity:
                out[i, 1:] = (q[1:] - q[:-1]) / 0.001
                out[i, 0] = (q[0] - qt) / 0.001
                if kind == "reflex":
                    out[i, :, 1] = 0.5
            else:
                out[i] = q
            jump = 1.0 if self.velocity else 0.01
            if kind == "fault":
                out[i, 50:, 1] += jump
            elif kind == "early":
                out[i, :, 1] += jump
        return (out, np.zeros(len(kinds), bool))

    def loads(self, parent, periods):
        """The reflex's load at each of periods' physics steps, replayed from home."""
        arm = self.arm
        d = arm.home()
        if self.cartesian or self.external:
            ctl = mj_franka.TorqueControl(
                arm.panda, mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0),
                False)
        else:
            ctl = mj_franka.JointImpedance(arm.panda)
        ctl.start(d)
        out = []
        for j, (q_d, dq_d, tau, stepped) in enumerate(self.history[key(parent)] + periods):
            load = np.zeros(13)
            if stepped:
                s = ctl.step(d, tau) if self.cartesian or self.external else ctl.step(d, q_d, dq_d)
                load = np.array(s.load)
            out.append(load)
        return out[len(out) - len(periods):]

    def standalone(self, parent, cmd, n, accounting=False):
        arm = self.arm
        d, ctl = mujoco.MjData(arm.model), self.control()
        ctl.restore(d, parent)
        rows, periods = [], []
        for k in range(n):
            if ctl.status != mj_franka.MotionStatus.RUNNING:
                break
            t0 = d.time
            s = self.advance(ctl, d, cmd, k, bool(cmd[1]) and k == n - 1)
            periods.append(self.entry(d, t0, s))
            q = d.qpos[:7].copy()
            rows.append([s.time, *q, *arm.ee.forward(q)[:3, 3],
                         1.0 if arm.contact(d) else 0.0, *np.zeros(13)])
        rows = np.array(rows).reshape(-1, 25)
        if len(periods):
            rows[:, 12:] = self.loads(parent, periods)
        child = ctl.capture(d)
        if ctl.status == mj_franka.MotionStatus.RUNNING:
            self.history[key(child)] = self.history[key(parent)] + periods
        if accounting:
            stepped = bool(periods[-1][3]) if periods else False
            return rows, ctl.status, child, sum(bool(p[3]) for p in periods), stepped
        return rows, ctl.status, child

def smooth(k, n):
    """0 to 1 over n periods (k may be an array), velocity and acceleration zero at both ends."""
    u = np.clip(np.asarray(k, dtype=float) / n, 0.0, 1.0)
    return u - np.sin(2 * np.pi * u) / (2 * np.pi)


class Cart:
    """CartesianMotionPool's candidates: commands (n x T x 4 x 4 row-major poses, or n x T x 6
    twists), elbows (n x T x 2, or None) and finish flags (n), as a triple. The standalone oracle
    steps CartesianMotion one period at a time through run(); the load columns are replayed as
    Mot's."""

    def __init__(self, arm, label, velocity=False, cartesian=False, raw=False, elbow=False):
        self.arm, self.velocity, self.cartesian, self.raw, self.elbow = (arm, velocity, cartesian,
                                                                         raw, elbow)
        self.label, self.name = label, f"CartesianMotionPool ({label})"
        c = mj_franka.CartesianConfig(mj_franka.CartesianType.VELOCITY if velocity
                                      else mj_franka.CartesianType.POSE)
        if cartesian:
            c.controller = mj_franka.InternalController.CARTESIAN_IMPEDANCE
        if raw:
            c.limit_rate, c.cutoff_frequency = False, 1000.0
        self.config = c
        self.layout = "cartesian_motion_external" if cartesian else "cartesian_motion"
        self.what = "twist" if velocity else "pose"
        self.history = {}
        self.loads = Mot.loads.__get__(self)

    def variant(self, arm=None, **kw):
        args = dict(velocity=self.velocity, cartesian=self.cartesian, raw=self.raw,
                    elbow=self.elbow)
        args.update(kw)
        return Cart(arm or self.arm, self.label, **args)

    def control(self):
        return mj_franka.CartesianMotion(self.arm.panda, self.config)

    def pool(self, workers):
        return mj_franka.CartesianMotionPool(self.arm.panda, self.config, workers)

    def rollout(self, pool, parent, cmd, periods=None, trace=True, **kw):
        return pool.rollout(parent, cmd[0], periods, elbows=cmd[1], finish=cmd[2], trace=trace, **kw)

    def take(self, cmd, idx):
        return (cmd[0][idx], None if cmd[1] is None else cmd[1][idx], cmd[2][idx])

    def tail(self, cmd, k):
        return (np.ascontiguousarray(cmd[0][:, k:]),
                None if cmd[1] is None else np.ascontiguousarray(cmd[1][:, k:]), cmd[2])

    external = False  # CartLaw: with an external torque

    def law_target(self, cmd, k):
        return None

    def period(self, ctl, d, c, e, finished, target=None):
        """One period through run(): the period's arrays, and whether it stepped the physics."""
        t0 = d.time
        r = ctl.run(d, c[None], None if e is None else e[None], finished)
        return r, d.time != t0

    def entry(self, r, stepped):
        tau = r["tau_published"][0] if self.cartesian or self.external else np.zeros(7)
        return (r["q_d"][0], r["dq_d"][0], tau, stepped)

    def elbow_at_start(self, d):
        """The elbow start() gives (q3, the sign of q4), read from a scratch period."""
        m = self.arm.model
        d2 = mujoco.MjData(m)
        mujoco.mj_setState(m, d2, self.state(d), mujoco.mjtState.mjSTATE_INTEGRATION)
        mujoco.mj_forward(m, d2)
        ctl = self.control()
        ctl.start(d2)
        P = ctl.forward(d2.qpos[:7].copy())
        r, _ = self.period(ctl, d2, P if not self.velocity else np.zeros(6), None, False)
        return r["elbow_c"][0].copy()

    def state(self, d):
        m = self.arm.model
        x = np.zeros(mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(m, d, x, mujoco.mjtState.mjSTATE_INTEGRATION)
        return x

    def parent(self, contact):
        """Lead from home, every profile with continuous acceleration (the robot's joint checks
        reject less): contact, the end effector down at up to 0.01 m/s (a cosine ramp over 300
        periods) until the hand meets the table, then the same ramp down over 100 periods and held
        (at least 100 periods, until on the table); free, 2 mm along y and back (smooth) over 200
        periods, then held 20 (none for the raw kernel). Returns the checkpoint and the held pose
        and elbow."""
        arm, ctl = self.arm, self.control()
        d = arm.home()
        elbow = self.elbow_at_start(d) if self.elbow else None
        ctl.start(d)
        P0 = ctl.forward(d.qpos[:7].copy())
        P, prev = P0.copy(), P0.copy()
        hist, held = [], None
        wave = 0.0 if self.raw else 0.002
        for k in range(4000):
            if contact:
                if held is None and arm.on_table(d):
                    held = k
                if held is None:
                    v = 0.01 * (1 - np.cos(np.pi * min(1.0, k / 300))) / 2
                else:
                    v = 0.01 * (1 + np.cos(np.pi * min(1.0, (k - held) / 100))) / 2
                    if k - held >= 100 and arm.on_table(d):
                        break
                P[2, 3] -= v * 0.001
            else:
                if k >= 220:
                    break
                P[1, 3] = P0[1, 3] + wave * (smooth(k, 100) - smooth(k - 100, 100))
            c = P.copy() if not self.velocity else np.r_[(P[:3, 3] - prev[:3, 3]) / 0.001, 0, 0, 0]
            prev = P.copy()
            r, stepped = self.period(ctl, d, c, elbow, False)
            hist.append(self.entry(r, stepped))
        assert ctl.status == mj_franka.MotionStatus.RUNNING, ctl.reason
        cp = ctl.capture(d)
        self.history[key(cp)] = hist
        return cp, (P.copy(), elbow)

    def commands(self, parent, held, kinds):
        P, elbow = held
        k = np.arange(T, dtype=float)
        cmds = np.zeros((len(kinds), T, 6 if self.velocity else 4 * 4)).reshape(
            (len(kinds), T) + ((6,) if self.velocity else (4, 4)))
        elbows = None if elbow is None else np.repeat(elbow[None, None], len(kinds), 0).repeat(T, 1)
        h = T // 4
        for i, kind in enumerate(kinds):
            # The end effector's offset from the held pose (m), with continuous acceleration.
            off = np.zeros((T, 3))
            if kind == "free":
                off[:, 1] = 0.05 * smooth(k, T)
            elif kind == "changing":
                off[:, 0] = 0.02 * (smooth(k, 2 * h) - smooth(k - 2 * h, 2 * h))
                off[:, 1] = 0.01 * (smooth(k, h) - 2 * smooth(k - h, 2 * h) + smooth(k - 3 * h, h))
                if elbows is not None:
                    elbows[i, :, 0] += 0.05 * (smooth(k, 2 * h) - smooth(k - 2 * h, 2 * h))
            elif kind == "press":
                off[:, 2] = -0.001 * smooth(k, 100)
            elif kind == "lift":
                off[:, 2] = 0.03 * smooth(k, 400)
            elif kind == "reflex":  # down at up to 0.1 m/s (a cosine ramp over 100), and on
                vz = -0.1 * (1 - np.cos(np.pi * np.minimum(1.0, k / 100))) / 2
                off[:, 2] = np.cumsum(vz) * 0.001
            elif kind in ("smooth", "fault", "early"):
                off[:, 1] = 0.02 * smooth(k, T)
            if self.velocity:
                v = np.zeros((T, 6))
                v[1:, :3] = (off[1:] - off[:-1]) / 0.001
                if kind == "fault":
                    v[50:, 2] += 0.2
                elif kind == "early":
                    v[:, 2] += 0.2
                cmds[i] = v
            else:
                if kind == "fault":
                    off[50:, 2] += 0.005
                elif kind == "early":
                    off[:, 2] += 0.005
                cmds[i] = np.repeat(P[None], T, 0)
                cmds[i, :, :3, 3] += off
        return (cmds, elbows, np.zeros(len(kinds), bool))

    def standalone(self, parent, cmd, n, accounting=False):
        arm = self.arm
        d, ctl = mujoco.MjData(arm.model), self.control()
        ctl.restore(d, parent)
        rows, periods = [], []
        for k in range(n):
            if ctl.status != mj_franka.MotionStatus.RUNNING:
                break
            e = None if cmd[1] is None else cmd[1][k]
            r, stepped = self.period(ctl, d, cmd[0][k], e, bool(cmd[2]) and k == n - 1,
                                     self.law_target(cmd, k))
            periods.append(self.entry(r, stepped))
            q = d.qpos[:7].copy()
            rows.append([r["time"][0], *q, *arm.ee.forward(q)[:3, 3],
                         1.0 if arm.contact(d) else 0.0, *np.zeros(13)])
        rows = np.array(rows).reshape(-1, 25)
        if len(periods):
            rows[:, 12:] = self.loads(parent, periods)
        child = ctl.capture(d)
        if ctl.status == mj_franka.MotionStatus.RUNNING:
            self.history[key(child)] = self.history[key(parent)] + periods
        if accounting:
            stepped = bool(periods[-1][3]) if periods else False
            return rows, ctl.status, child, sum(bool(p[3]) for p in periods), stepped
        return rows, ctl.status, child


LAW_FEEDFORWARD = {  # a JointImpedanceLaw target per candidate: (joint, N m), reached smoothly
    "free": (0, 0.5), "changing": (6, 0.2), "press": (1, 0.2), "lift": (3, 0.3), "reflex": (2, 0.1),
    "smooth": (4, 0.1), "fault": (4, 0.1), "early": (4, 0.1), "rest": (5, 0.1)}


def feedforward(kinds):
    """JointImpedanceLaw targets (n x T x 7): a different feedforward torque per candidate."""
    out = np.zeros((len(kinds), T, 7))
    for i, kind in enumerate(kinds):
        j, a = LAW_FEEDFORWARD[kind]
        out[i, :, j] = a * smooth(np.arange(T, dtype=float), 300)
    return out


class MotLaw(Mot):
    """MotionPool with an external torque (#97): libfranka's joint impedance example law
    (JointImpedanceLaw) toward the generator's desired joints, one copy per worker. Candidates
    are Mot's commands, finish flags and the law's targets (feedforward torques, n x T x 7)."""
    external = True

    def __init__(self, arm, label, velocity=False, raw=False):
        super().__init__(arm, label, velocity, False, raw)
        self.config.external_torque = True
        self.layout = "motion"
        self.law = mj_franka.hardware.JointImpedanceLaw()

    def variant(self, arm=None, **kw):
        args = dict(velocity=self.velocity, raw=self.raw)
        args.update(kw)
        if args.pop("cartesian", False):  # the other controller: under the internal one
            return Mot(arm or self.arm, self.label, args["velocity"], True, args["raw"])
        return MotLaw(arm or self.arm, self.label, **args)

    def control(self):
        return mj_franka.Motion(self.arm.panda, self.config, self.law)

    def pool(self, workers):
        return mj_franka.MotionPool(self.arm.panda, self.config, workers, laws=self.law)

    def rollout(self, pool, parent, cmd, periods=None, trace=True, **kw):
        return pool.rollout(parent, cmd[0], periods, finish=cmd[1], trace=trace,
                            law_targets=cmd[2], **kw)

    def take(self, cmd, idx):
        return (cmd[0][idx], cmd[1][idx], cmd[2][idx])

    def tail(self, cmd, k):
        return (np.ascontiguousarray(cmd[0][:, k:]), cmd[1], np.ascontiguousarray(cmd[2][:, k:]))

    def lead_step(self, ctl, d, cmd):
        return ctl.step(d, cmd, False, np.zeros(7))

    def advance(self, ctl, d, cmd, k, finished):
        return ctl.step(d, cmd[0][k], finished, cmd[2][k])

    def commands(self, parent, qt, kinds):
        out, fin = super().commands(parent, qt, kinds)
        return (out, fin, feedforward(kinds))


class CartLaw(Cart):
    """CartesianMotionPool with an external torque (#97): JointImpedanceLaw toward the inverse
    kinematics' desired joints, or (law "cartesian", poses only) CartesianImpedanceLaw toward the
    commanded pose, one copy per worker. Candidates are Cart's commands, elbows and finish flags
    and the law's targets: feedforward torques (n x T x 7), or the commanded poses, 16 values
    column-major (n x T x 16)."""
    external = True

    def __init__(self, arm, label, velocity=False, raw=False, elbow=False, law="joint"):
        super().__init__(arm, label, velocity, False, raw, elbow)
        self.config.external_torque = True
        self.layout = "cartesian_motion_external"
        self.law_kind = law
        self.law = (mj_franka.hardware.CartesianImpedanceLaw() if law == "cartesian"
                    else mj_franka.hardware.JointImpedanceLaw())

    def variant(self, arm=None, **kw):
        args = dict(velocity=self.velocity, raw=self.raw, elbow=self.elbow, law=self.law_kind)
        args.update(kw)
        if args.pop("cartesian", False):
            return Cart(arm or self.arm, self.label, args["velocity"], True, args["raw"],
                        args["elbow"])
        return CartLaw(arm or self.arm, self.label, **args)

    def control(self):
        return mj_franka.CartesianMotion(self.arm.panda, self.config, self.law)

    def pool(self, workers):
        return mj_franka.CartesianMotionPool(self.arm.panda, self.config, workers, laws=self.law)

    def rollout(self, pool, parent, cmd, periods=None, trace=True, **kw):
        return pool.rollout(parent, cmd[0], periods, elbows=cmd[1], finish=cmd[2], trace=trace,
                            law_targets=cmd[3], **kw)

    def take(self, cmd, idx):
        return (cmd[0][idx], None if cmd[1] is None else cmd[1][idx], cmd[2][idx], cmd[3][idx])

    def tail(self, cmd, k):
        return (np.ascontiguousarray(cmd[0][:, k:]),
                None if cmd[1] is None else np.ascontiguousarray(cmd[1][:, k:]), cmd[2],
                np.ascontiguousarray(cmd[3][:, k:]))

    def law_target(self, cmd, k):
        return cmd[3][k]

    def target_of(self, c):
        """The law's target for command c when none is given: none (zeros), or the pose."""
        return np.ascontiguousarray(c.T).ravel() if self.law_kind == "cartesian" else np.zeros(7)

    def period(self, ctl, d, c, e, finished, target=None):
        t0 = d.time
        t = self.target_of(c) if target is None else target
        r = ctl.run(d, c[None], None if e is None else e[None], finished, t[None])
        return r, d.time != t0

    def commands(self, parent, held, kinds):
        c, e, f = super().commands(parent, held, kinds)
        if self.law_kind == "cartesian":
            lt = np.ascontiguousarray(np.swapaxes(c, 2, 3)).reshape(len(kinds), T, 16)
        else:
            lt = feedforward(kinds)
        return (c, e, f, lt)


def standalone(kernel, parent, cmd, n, accounting=False):
    """The standalone control from parent through the first n commands: (rows, status, child),
    and with accounting also (steps, stepped): the physics steps run, counted from mjData's time
    (a period that rejects its command runs none), and whether the last period ran one. A
    rejecting period's row has zero load (docs/rollout.md, "Steps and stop_step")."""
    if isinstance(kernel, (Mot, Cart)):
        return kernel.standalone(parent, cmd, n, accounting)
    arm = kernel.arm
    d, ctl = mujoco.MjData(arm.model), kernel.control()
    ctl.restore(d, parent)
    rows, steps, stepped = [], 0, False
    for k in range(n):
        if ctl.status != mj_franka.MotionStatus.RUNNING:
            break
        t0 = d.time
        s = kernel.step(ctl, d, cmd, k, n)
        stepped = d.time != t0
        steps += stepped
        row = arm.row(d, s)
        if not stepped:
            row[12:] = [0.0] * 13
        rows.append(row)
    out = np.array(rows).reshape(-1, 25), ctl.status, ctl.capture(d)
    return out + (steps, stepped) if accounting else out


def advanced(parent, steps, dt):
    """The parent's simulated time after steps physics steps, as MuJoCo advances it."""
    t = parent.world[0]
    for _ in range(steps):
        t += dt
    return t


ROLLOUT_OF = {mj_franka.MotionStatus.RUNNING: RS.COMPLETE, mj_franka.MotionStatus.REFLEX: RS.REFLEX,
              mj_franka.MotionStatus.FAULT: RS.FAULT, mj_franka.MotionStatus.FINISHED: RS.FINISHED}


TERMINAL = ["time", "q", "dq", "ee", "load", "contact"]


def world_state(arm, world):
    """(time, q, dq) of the arm in a checkpoint's world (mjSTATE_INTEGRATION: time, qpos, qvel)."""
    nq = arm.model.nq
    return world[0], world[1:8], world[1 + nq:8 + nq]


def start_ok(arm, batch, parent):
    """batch.start is the parent's record (docs/outcomes.md): its world's time, q and dq bitwise,
    the end effector's pose at q, zero load, no message, and the arm-contact flag of the parent's
    world after mj_forward."""
    s = batch.start
    t, q, dq = world_state(arm, parent.world)
    d = mujoco.MjData(arm.model)
    mujoco.mj_setState(arm.model, d, parent.world, mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(arm.model, d)
    return bool(s.time == t and np.array_equal(s.q, q) and np.array_equal(s.dq, dq)
                and np.array_equal(s.ee, arm.ee.forward(q)) and not s.load.any()
                and s.message == "" and s.contact == arm.contact(d))


def terminal_ok(kernel, batch, i, parent):
    """Candidate i's terminal record (docs/outcomes.md) is its child's state, bitwise: time, q and
    dq the child's world's; ee the robot model's kinematics at q, equal to the standalone
    control's pose() with the child restored; load and contact the last valid trace row's; a
    message exactly when it faulted. A zero-period candidate's record is batch.start."""
    arm, r = kernel.arm, batch.terminal
    n = int(batch.periods[i])
    if n == 0:
        return bool(all(np.array_equal(getattr(r, f)[i], getattr(batch.start, f)) for f in TERMINAL)
                    and r.message[i] == batch.start.message and start_ok(arm, batch, parent))
    t, q, dq = world_state(arm, batch.children[i].world)
    d, ctl = mujoco.MjData(arm.model), kernel.control()
    ctl.restore(d, batch.children[i])
    return bool(r.time[i] == t and np.array_equal(r.q[i], q) and np.array_equal(r.dq[i], dq)
                and np.array_equal(r.ee[i], arm.ee.forward(q)) and np.array_equal(r.ee[i], ctl.pose(d))
                and np.array_equal(r.load[i], batch.trace[i, n - 1, 12:])
                and r.contact[i] == (batch.trace[i, n - 1, 11] == 1.0)
                and bool(r.message[i]) == (batch.status[i] == RS.FAULT))


def equals_standalone(kernel, batch, i, parent, cmd, periods):
    rows, st, child, steps, stepped = standalone(kernel, parent, kernel.take(cmd, i), int(periods),
                                                 accounting=True)
    n = len(rows)
    rs = ROLLOUT_OF[st]
    return bool(n == batch.periods[i] and batch.steps[i] == steps and batch.status[i] == rs
                and terminal_ok(kernel, batch, i, parent)
                and batch.stop_step[i] == (0 if rs == RS.COMPLETE else int(stepped))
                and batch.children[i].world[0] == advanced(parent, steps,
                                                           kernel.arm.model.opt.timestep)
                and np.array_equal(batch.trace[i, :n], rows)
                and np.isnan(batch.trace[i, n:]).all()
                and batch.valid[i, :n].all() and not batch.valid[i, n:].any()
                and batch.children[i] == child)


def same_batch(a, b, idx=None, children=True, terminal=True):
    """Candidates idx of a and b (i of a against idx[i] of b) agree bitwise: results, children,
    trace and valid, and the terminal record (and both batches' start)."""
    idx = range(len(a)) if idx is None else idx
    fields = ["status", "reason", "periods", "steps", "stop_step"]
    ok = True
    if terminal and (a.terminal is not None or b.terminal is not None):
        ok = (a.terminal is not None and b.terminal is not None
              and all(np.array_equal(getattr(a.start, f), getattr(b.start, f)) for f in TERMINAL)
              and a.start.message == b.start.message)
    for i, j in (idx.items() if isinstance(idx, dict) else ((i, i) for i in idx)):
        ok = ok and all(getattr(a, f)[i] == getattr(b, f)[j] for f in fields)
        if children:
            ok = ok and a.children[i] == b.children[j]
        if a.trace is not None or b.trace is not None:
            ok = ok and np.array_equal(a.trace[i], b.trace[j], equal_nan=True)
            ok = ok and np.array_equal(a.valid[i], b.valid[j])
        if terminal and a.terminal is not None:
            ok = ok and all(np.array_equal(getattr(a.terminal, f)[i], getattr(b.terminal, f)[j])
                            for f in TERMINAL)
            ok = ok and a.terminal.message[i] == b.terminal.message[j]
    return bool(ok)


def refused(call, *needles, kind=ValueError):
    try:
        call()
    except kind as e:
        msg = str(e)
        return all(n in msg for n in needles), msg
    except Exception as e:  # noqa: BLE001 (the wrong exception is a finding, reported)
        return False, f"{type(e).__name__}: {e}"
    return False, "not refused"


def outcome(batch, i):
    n = int(batch.periods[i])
    return {"status": RS(int(batch.status[i])).name.lower(), "periods": n,
            "contact": round(float(batch.trace[i, :n, 11].mean()), 3) if n else 0.0,
            "trace": digest(batch.trace[i]), "child": cp_digest([batch.children[i]])}


def predicted(name, o):
    """The declared outcome of each candidate (module docstring)."""
    st, n = o["status"], o["periods"]
    if name in ("free", "changing", "lift", "smooth"):
        return st == "complete" and n == T
    if name == "press":
        return st == "complete" and n == T and o["contact"] >= 0.05
    if name == "reflex":
        return st == "reflex"
    if name == "fault":
        return st == "fault" and n == 51
    if name == "early":
        return (st == "fault" and n == 1) if o["kernel"] != "JointImpedancePool" else (
            st == "reflex" and n <= 5)
    return False


def kernel_checks(arm, other, kernel, raw):
    sec = f"{arm.robot} {kernel.name}"
    outcomes = REPORT.setdefault("outcomes", {}).setdefault(sec, {})
    free_names = ["free", "changing"]
    contact_names = ["press", "lift", "reflex"] + ([] if raw else ["early"])
    free_p, free_qt = kernel.parent(False)
    con_p, con_qt = kernel.parent(True)
    cmd_f = kernel.commands(free_p, free_qt, free_names)
    cmd_c = kernel.commands(con_p, con_qt, contact_names)
    pool4 = kernel.pool(4)
    bf = kernel.rollout(pool4, free_p, cmd_f)
    bc = kernel.rollout(pool4, con_p, cmd_c)
    groups = [(free_names, free_p, cmd_f, bf), (contact_names, con_p, cmd_c, bc)]
    if raw:
        raw_names = ["smooth", "fault", "early"]
        raw_p, raw_qt = raw.parent(False)
        cmd_r = raw.commands(raw_p, raw_qt, raw_names)
        raw_pool = raw.pool(4)
        br = raw.rollout(raw_pool, raw_p, cmd_r)
    for names, parent, cmd, b in groups:
        for i, name in enumerate(names):
            o = outcome(b, i)
            o["kernel"] = kernel.name
            ok = equals_standalone(kernel, b, i, parent, cmd, T)
            check("standalone", f"{sec}: {name}", ok and predicted(name, o),
                  f"{o['status']} at {o['periods']}, contact {o['contact']}")
            outcomes[name] = o
    if raw:
        for i, name in enumerate(raw_names):
            o = outcome(br, i)
            o["kernel"] = kernel.name
            ok = equals_standalone(raw, br, i, raw_p, cmd_r, T)
            check("standalone", f"{sec}: {name} (filter and limiter off)", ok and predicted(name, o),
                  f"{o['status']} at {o['periods']}")
            outcomes[name] = o
    press, lift, reflex = (contact_names.index(n) for n in ("press", "lift", "reflex"))

    # stops: the step accounting of a stop at a physics step, and of a fault before the first
    # physics step and after several periods (docs/rollout.md, "Steps and stop_step")
    dt = arm.model.opt.timestep
    nr = int(bc.periods[reflex])
    ok = bool(bc.status[reflex] == RS.REFLEX and bc.steps[reflex] == nr
              and bc.stop_step[reflex] == 1 and bc.valid[reflex, :nr].all()
              and not bc.valid[reflex, nr:].any()
              and bc.children[reflex].world[0] == advanced(con_p, nr, dt))
    check("stops", f"{sec}: reflex stops at its last period's physics step", ok,
          f"periods {nr}, steps {int(bc.steps[reflex])}, stop_step {int(bc.stop_step[reflex])}")
    if raw:
        fault, early = raw_names.index("fault"), raw_names.index("early")
        what = "torque" if isinstance(kernel, Torque) else "command"
        ok = bool(br.status[early] == RS.FAULT and br.periods[early] == 1
                  and br.steps[early] == 0 and br.stop_step[early] == 0
                  and br.valid[early, 0] and not br.valid[early, 1:].any()
                  and np.isnan(br.trace[early, 1:]).all() and not br.trace[early, 0, 12:].any()
                  and br.trace[early, 0, 0] == raw_p.world[0]
                  and np.array_equal(br.children[early].world, raw_p.world))
        check("stops", f"{sec}: early's fault rejects its first {what} before any physics step",
              ok, f"periods {int(br.periods[early])}, steps {int(br.steps[early])}, "
              f"stop_step {int(br.stop_step[early])}")
        ok = bool(br.status[fault] == RS.FAULT and br.periods[fault] == 51
                  and br.steps[fault] == 50 and br.stop_step[fault] == 0
                  and br.valid[fault, :51].all() and not br.valid[fault, 51:].any()
                  and np.isnan(br.trace[fault, 51:]).all() and not br.trace[fault, 50, 12:].any()
                  and br.trace[fault, 50, 0] == br.trace[fault, 49, 0]
                  and br.children[fault].world[0] == advanced(raw_p, 50, dt))
        check("stops", f"{sec}: fault rejects its {what} at period 51, after 50 physics steps",
              ok, f"periods {int(br.periods[fault])}, steps {int(br.steps[fault])}, "
              f"stop_step {int(br.stop_step[fault])}")

    # restored: press interrupted at k, continued from its child
    ok = True
    one = kernel.take(cmd_c, [press])
    for k in (1, 150, 450):
        head = kernel.rollout(pool4, con_p, one, np.array([k], np.int32))
        rest = kernel.rollout(pool4, head.children[0], kernel.tail(one, k))
        ok = ok and bool(np.array_equal(head.trace[0, :k], bc.trace[press, :k])
                         and np.array_equal(rest.trace[0], bc.trace[press, k:])
                         and rest.children[0] == bc.children[press]
                         and rest.status[0] == bc.status[press] and rest.periods[0] == T - k)
    check("restored", f"{sec}: press split at 1, 150, 450 equals the uninterrupted run", ok)

    # aba: A, B, A on one worker
    pool1 = kernel.pool(1)
    aba = kernel.rollout(pool1, con_p, kernel.take(cmd_c, [press, lift, press]))
    a1 = kernel.rollout(pool1, con_p, kernel.take(cmd_c, [press]))
    kernel.rollout(pool1, con_p, kernel.take(cmd_c, [lift]))
    a2 = kernel.rollout(pool1, con_p, kernel.take(cmd_c, [press]))
    fresh = kernel.rollout(kernel.pool(1), con_p, kernel.take(cmd_c, [press]))
    ok = (same_batch(aba, fresh, {0: 0}) and same_batch(aba, fresh, {2: 0})
          and same_batch(a1, fresh) and same_batch(a2, fresh)
          and not aba.children[0] == aba.children[1])
    check("aba", f"{sec}: press, lift, press on one worker, in one batch and in three", ok)

    # permuted
    n = len(contact_names)
    rng = np.random.default_rng(0)
    ok = True
    for order in (list(range(n))[::-1], list(rng.permutation(n))):
        bp = kernel.rollout(pool4, con_p, kernel.take(cmd_c, order))
        ok = ok and same_batch(bc, bp, {int(o): j for j, o in enumerate(order)})
    check("permuted", f"{sec}: the contact batch reversed and shuffled", ok)

    # ids, children and terminal (docs/outcomes.md, #101)
    ids = np.array([40, -7, 2**40, 3][:n], np.int64)
    order = list(rng.permutation(n))
    bp = kernel.rollout(pool4, con_p, kernel.take(cmd_c, order), ids=ids[order])
    ok = (same_batch(bc, bp, {int(o): j for j, o in enumerate(order)})
          and np.array_equal(bp.ids, ids[order]) and bp.ids.dtype == np.int64
          and np.array_equal(bc.ids, np.arange(n)))
    check("outcomes", f"{sec}: ids permuted with the candidates permute the results", ok,
          f"ids {bp.ids.tolist()}")
    caller = ids.copy()
    bd = kernel.rollout(pool4, con_p, cmd_c, ids=caller)
    caller[:] = 0
    ok, msg = refused(lambda: bd.ids.__setitem__(0, 1), "read-only")
    check("outcomes", f"{sec}: ids are copied at the call and read-only; they change no result",
          ok and np.array_equal(bd.ids, ids) and bd.ids.dtype == np.int64 and same_batch(bd, bc),
          msg)
    bn = kernel.rollout(pool4, con_p, cmd_c, children=False)
    ok = (bn.children is None and len(bn) == n and same_batch(bn, bc, children=False)
          and np.array_equal(bn.ids, bc.ids))
    check("outcomes", f"{sec}: children=False: no children, everything else bitwise", ok)
    bt = kernel.rollout(pool4, con_p, cmd_c, terminal=False)
    check("outcomes", f"{sec}: terminal=False: no record, everything else bitwise",
          bt.terminal is None and bt.start is None and same_batch(bt, bc, terminal=False))
    check("outcomes", f"{sec}: the start record is the parent's", start_ok(arm, bc, con_p))

    # workers
    ok = True
    for w in (1, 16):
        pw = kernel.pool(w)
        ok = ok and same_batch(kernel.rollout(pw, con_p, cmd_c), bc)
        ok = ok and same_batch(kernel.rollout(pw, free_p, cmd_f), bf)
    check("workers", f"{sec}: 1, 4 and 16 workers", ok)

    # generation: a batch from press's child
    child = bc.children[press]
    gen_names = ["press", "lift"]
    cmd_g = kernel.commands(child, con_qt, gen_names)
    bg = kernel.rollout(pool4, child, cmd_g)
    ok = all(equals_standalone(kernel, bg, i, child, cmd_g, T) for i in range(len(gen_names)))
    check("generation", f"{sec}: from press's child, press and lift equal the standalone "
          "continuation", ok, ", ".join(outcome(bg, i)["status"] for i in range(len(gen_names))))

    # prefix replay
    ok = True
    for c, ks in ((press, (1, 200)), (reflex, (1, int(bc.periods[reflex])))):
        for k in ks:
            rows, st, sc = standalone(kernel, con_p, kernel.take(cmd_c, c), k)
            bk = kernel.rollout(pool4, con_p, kernel.take(cmd_c, [c]), np.array([k], np.int32))
            stop = RS.COMPLETE if k < bc.periods[c] else RS(int(bc.status[c]))
            ok = ok and bool(len(rows) == min(k, bc.periods[c])
                             and np.array_equal(rows, bc.trace[c, :len(rows)])
                             and bk.children[0] == sc and ROLLOUT_OF[st] == stop
                             and bk.status[0] == stop)
    check("prefix", f"{sec}: press's first 1 and 200 periods, reflex's first 1 and all", ok)

    # early exit
    if raw:
        alone = raw.rollout(raw_pool, raw_p, raw.take(cmd_r, [0, 1]))
        mixed = raw.rollout(raw_pool, raw_p, raw.take(cmd_r, [2, 0, 2, 1]))
        ok = same_batch(alone, mixed, {0: 1, 1: 3}) and mixed.periods[0] == 1
    else:
        early = contact_names.index("early")
        keep = [i for i in range(n) if i != early]
        alone = kernel.rollout(pool4, con_p, kernel.take(cmd_c, keep))
        ok = same_batch(alone, bc, {j: i for j, i in enumerate(keep)}) and bc.periods[early] <= 5
    check("early exit", f"{sec}: a neighbor ending in its first periods changes no other outcome", ok)

    # identity
    periods = np.array([0, T] * (n // 2) + [0] * (n % 2), np.int32)
    bi = kernel.rollout(pool4, con_p, cmd_c, periods)
    zero = [i for i in range(n) if periods[i] == 0]
    ok = all(bi.children[i] == con_p and bi.status[i] == RS.COMPLETE and bi.periods[i] == 0
             and bi.steps[i] == 0 and bi.stop_step[i] == 0 and not bi.valid[i].any()
             and np.isnan(bi.trace[i]).all() and terminal_ok(kernel, bi, i, con_p) for i in zero)
    ok = ok and all(same_batch(bi, bc, {i: i}) for i in range(n) if periods[i] == T)
    check("identity", f"{sec}: zero-period candidates among moves", ok)

    # refusals
    tick = mj_franka.Checkpoint.capture(arm.panda, arm.home(), mj_franka.Controller(arm.panda))
    law = isinstance(kernel, (MotLaw, CartLaw))
    motion = isinstance(kernel, Mot) and not law
    cart = isinstance(kernel, Cart) and not law
    other_kernel = kernel.variant(other) if motion or cart or law else type(kernel)(other)
    other_p, _ = other_kernel.parent(False)
    other_layout = (JointImp(arm) if isinstance(kernel, Torque) else Torque(arm)).parent(False)[0]
    layout = (kernel.layout if motion or cart or law
              else "torque" if isinstance(kernel, Torque) else "joint_impedance")
    roll = lambda parent, cmd, periods=None: kernel.rollout(pool4, parent, cmd, periods)  # noqa
    cases = {
        "another model": (lambda: roll(other_p, cmd_c), ["another model"]),
        "tick layout": (lambda: roll(tick, cmd_c), ["tick", layout]),
        "the other kernel's layout": (lambda: roll(other_layout, cmd_c), [other_layout.layout, layout]),
        "reflex parent": (lambda: roll(bc.children[reflex], cmd_c), ["reflex", "cannot be branched from"]),
        "negative periods": (lambda: roll(con_p, cmd_c, np.array([1, -1] + [1] * (n - 2), np.int32)),
                             ["[0, T]"]),
        "periods above T": (lambda: roll(con_p, cmd_c, np.array([1, T + 1] + [1] * (n - 2), np.int32)),
                            ["[0, T]"]),
        "periods length": (lambda: roll(con_p, cmd_c, np.array([1], np.int32)), ["one entry per item"]),
        "duplicate ids": (lambda: kernel.rollout(pool4, con_p, cmd_c, ids=[5] + [9] * (n - 1)),
                          ["ids must be distinct", "9 appears more than once"]),
        "ids length": (lambda: kernel.rollout(pool4, con_p, cmd_c, ids=np.arange(n + 1)),
                       ["ids", "one entry per item"]),
    }
    if isinstance(kernel, Torque):
        bad = cmd_c.copy()
        bad[1, 5, 3] = np.nan
        big = np.repeat(cmd_c[:1, -1:], 16, 0).repeat(4096, 1).copy()
        big[9, 4000, 1], big[3, 4095, 0] = np.nan, np.inf
        noisy = Torque(arm, mj_franka.TorqueConfig(limit_rate=False))
        unchecked = Torque(arm, check_rate=False)
        cases.update({
            "nonfinite torque": (lambda: roll(con_p, bad), ["item 1's torque at period 5", "not finite"]),
            "another configuration (rate limiter off)":
                (lambda: noisy.rollout(noisy.pool(1), con_p, cmd_c), ["control configuration"]),
            "another configuration (rate check off)":
                (lambda: unchecked.rollout(unchecked.pool(1), con_p, cmd_c), ["control configuration"]),
            "fault parent": (lambda: raw.rollout(raw_pool, br.children[1], cmd_r),
                             ["fault", "cannot be branched from"]),
            "commands shape": (lambda: roll(con_p, cmd_c[..., :6]), ["commands"]),
            "nonfinite torques, checked on the workers":
                (lambda: roll(con_p, big), ["item 3's torque at period 4095", "not finite"]),
        })
        type_cases = {
            "commands of a non-numeric dtype": lambda: roll(con_p, cmd_c.astype(complex)),
            "no commands": lambda: pool4.rollout(con_p, None),
        }
        empty_n, empty_T = np.zeros((0, T, 7)), np.zeros((n, 0, 7))
    elif law:
        cases, type_cases, empty_n, empty_T = law_refusals(arm, kernel, cases, roll, pool4, con_p,
                                                           cmd_c, raw, raw_pool, br, cmd_r, n)
    elif cart:
        c, e, f = cmd_c
        tail = c.shape[2:]
        bad = c.copy()
        bad[1, 5].flat[3] = np.nan
        big = np.repeat(c[:1, -1:], 16, 0).repeat(4096, 1).copy()
        big[9, 4000].flat[1], big[3, 4095].flat[0] = np.nan, np.inf
        big_e = None if e is None else np.repeat(e[:1, -1:], 16, 0).repeat(4096, 1).copy()
        f16 = np.zeros(16, bool)
        unlimited = kernel.variant(raw=True)
        w = kernel.what
        cases.update({
            f"nonfinite {w}": (lambda: roll(con_p, (bad, e, f)), [f"item 1's {w} at period 5",
                                                                 "not finite"]),
            "another configuration (rate limiter off)":
                (lambda: unlimited.rollout(unlimited.pool(1), con_p, cmd_c), ["control configuration"]),
            "fault parent": (lambda: raw.rollout(raw_pool, br.children[1], cmd_r),
                             ["fault", "cannot be branched from"]),
            "commands shape": (lambda: roll(con_p, (c[..., :-1], e, f)), ["commands"]),
            "finish length": (lambda: roll(con_p, (c, e, f[:-1])), ["finish", "one entry per item"]),
            f"nonfinite {w}s, checked on the workers":
                (lambda: roll(con_p, (big, big_e, f16)), [f"item 3's {w} at period 4095",
                                                          "not finite"]),
        })
        if e is not None:
            bad_e = e.copy()
            bad_e[2, 7, 1] = np.nan
            cases.update({
                "nonfinite elbow": (lambda: roll(con_p, (c, bad_e, f)), ["item 2's elbow at period 7",
                                                                        "not finite"]),
                "elbows shape": (lambda: roll(con_p, (c, e[:, :-1], f)), ["elbows"]),
            })
        type_cases = {
            "commands of a non-numeric dtype": lambda: roll(con_p, (c.astype(complex), e, f)),
            "finish not booleans": lambda: roll(con_p, (c, e, f.astype(float))),
            "no commands": lambda: pool4.rollout(con_p, None),
        }
        empty_n = (np.zeros((0, T) + tail), None if e is None else np.zeros((0, T, 2)),
                   np.zeros(0, bool))
        empty_T = (np.zeros((n, 0) + tail), None if e is None else np.zeros((n, 0, 2)),
                   np.zeros(n, bool))
    elif motion:
        c, f = cmd_c
        bad = c.copy()
        bad[1, 5, 3] = np.nan
        big = np.repeat(c[:1, -1:], 16, 0).repeat(4096, 1).copy()
        big[9, 4000, 1], big[3, 4095, 0] = np.nan, np.inf
        f16 = np.zeros(16, bool)
        unlimited = kernel.variant(raw=True)
        cases.update({
            "nonfinite command": (lambda: roll(con_p, (bad, f)), ["item 1's command at period 5",
                                                                  "not finite"]),
            "another configuration (rate limiter off)":
                (lambda: unlimited.rollout(unlimited.pool(1), con_p, cmd_c), ["control configuration"]),
            "fault parent": (lambda: raw.rollout(raw_pool, br.children[1], cmd_r),
                             ["fault", "cannot be branched from"]),
            "commands shape": (lambda: roll(con_p, (c[..., :6], f)), ["commands"]),
            "finish length": (lambda: roll(con_p, (c, f[:-1])), ["finish", "one entry per item"]),
            "nonfinite commands, checked on the workers":
                (lambda: roll(con_p, (big, f16)), ["item 3's command at period 4095", "not finite"]),
        })
        type_cases = {
            "commands of a non-numeric dtype": lambda: roll(con_p, (c.astype(complex), f)),
            "finish not booleans": lambda: roll(con_p, (c, f.astype(float))),
            "no commands": lambda: pool4.rollout(con_p, None),
        }
        empty_n = (np.zeros((0, T, 7)), np.zeros(0, bool))
        empty_T = (np.zeros((n, 0, 7)), np.zeros(n, bool))
    else:
        q, dq = cmd_c
        bq, bdq = q.copy(), dq.copy()
        bq[1, 5, 3] = np.inf
        bdq[2, 7, 0] = np.nan
        bigq = np.repeat(q[:1, -1:], 16, 0).repeat(4096, 1).copy()
        bigdq = np.zeros_like(bigq)
        bigq[9, 4000, 1], bigdq[3, 4095, 0] = np.nan, np.inf
        cases.update({
            "nonfinite q_d": (lambda: roll(con_p, (bq, dq)), ["item 1's q_d at period 5", "not finite"]),
            "nonfinite dq_d": (lambda: roll(con_p, (q, bdq)), ["item 2's dq_d at period 7", "not finite"]),
            "q_d shape": (lambda: roll(con_p, (q[..., :6], dq)), ["q_d"]),
            "dq_d shape": (lambda: roll(con_p, (q, dq[:, :-1])), ["dq_d"]),
            "nonfinite desired states, checked on the workers":
                (lambda: roll(con_p, (bigq, bigdq)), ["item 3's dq_d at period 4095", "not finite"]),
        })
        type_cases = {
            "q_d of a non-numeric dtype": lambda: roll(con_p, (q.astype(complex), dq)),
            "no dq_d": lambda: pool4.rollout(con_p, q_d=q),
        }
        empty_n = (np.zeros((0, T, 7)), np.zeros((0, T, 7)))
        empty_T = (np.zeros((n, 0, 7)), np.zeros((n, 0, 7)))
    type_cases["ids of floats"] = lambda: kernel.rollout(pool4, con_p, cmd_c,
                                                         ids=np.arange(n, dtype=float))
    for name, (call, needles) in cases.items():
        ok, msg = refused(call, *needles)
        check("refusals", f"{sec}: {name}", ok, msg)
    for name, call in type_cases.items():
        ok, msg = refused(call, kind=TypeError)
        check("refusals", f"{sec}: {name}", ok, "TypeError" if ok else msg)
    b0 = kernel.rollout(pool4, con_p, empty_n)
    bT = kernel.rollout(pool4, con_p, empty_T)
    ok = (len(b0) == 0 and len(bT) == n and all(c == con_p for c in bT.children)
          and not bT.periods.any() and bT.trace.shape == (n, 0, 25))
    check("refusals", f"{sec}: n = 0 and T = 0 are valid identity batches", ok)
    after = kernel.rollout(pool4, con_p, cmd_c)
    check("refusals", f"{sec}: the next valid batch equals a fresh kernel's",
          same_batch(after, kernel.rollout(kernel.pool(4), con_p, cmd_c)) and same_batch(after, bc))
    made_pool(sec, kernel, pool4, con_p, cmd_c, bc, "the contact parent")
    if raw:
        made_pool(f"{sec} (filter and limiter off)", raw, raw_pool, raw_p, cmd_r, br,
                  "the free parent")
    if motion:
        motion_checks(arm, kernel, sec, outcomes, pool4, free_p, free_qt, con_p, cmd_c, tick)
    if law:
        law_checks(arm, kernel, sec, outcomes, pool4, free_p, free_qt, cmd_c)
    if cart:
        cart_checks(arm, kernel, sec, outcomes, pool4, free_p, free_qt, con_p, cmd_c, tick, raw)


def made_pool(sec, kernel, pool4, parent, cmd, batch, what):
    """make_pool (D10) on the kernel's configured standalone control returns the kernel class, and
    its batch equals the directly constructed kernel's (batch, on pool4), bitwise."""
    made = mj_franka.make_pool(kernel.control(), workers=4)
    ok = (type(made) is type(pool4) and made.workers == 4
          and same_batch(kernel.rollout(made, parent, cmd), batch))
    check("make_pool", f"{sec}: the kernel class, and its batch from {what} the kernel's", ok,
          type(made).__name__)


def make_pool_refusals(arm):
    """make_pool refuses a type it does not know (TypeError, naming it and the supported controls)
    and a control whose law a batch cannot run (ValueError, before any worker): a law defined in
    Python. The controls' panda and law are the objects they were built with."""
    sec = arm.robot
    for name, obj in (("a Panda", arm.panda), ("a pool", mj_franka.TorquePool(
            arm.panda, mj_franka.TorqueConfig(), 1)), ("None", None)):
        ok, msg = refused(lambda: mj_franka.make_pool(obj, workers=2), "make_pool takes a",
                          "Controller", "CartesianImpedance", "not a", kind=TypeError)
        check("make_pool", f"{sec}: {name} is refused", ok, msg)

    class PyLaw(mj_franka.hardware.JointImpedanceLaw):
        pass

    config = mj_franka.MotionConfig()
    config.external_torque = True
    law = PyLaw()
    motion = mj_franka.Motion(arm.panda, config, law)
    ok, msg = refused(lambda: mj_franka.make_pool(motion, workers=2), "native law")
    check("make_pool", f"{sec}: a motion whose law is defined in Python is refused", ok, msg)
    native = mj_franka.hardware.JointImpedanceLaw()
    with_law = mj_franka.Motion(arm.panda, config, native)
    plain = mj_franka.CartesianMotion(arm.panda, mj_franka.CartesianConfig())
    check("make_pool", f"{sec}: a control's panda and law are the objects it was built with",
          with_law.panda is arm.panda and with_law.law is native and plain.law is None
          and plain.panda is arm.panda and mj_franka.Controller(arm.panda).panda is arm.panda)


def tick_parent(arm):
    """Pool's parent: the tick Controller pressing joint 2 forward until the hand meets the table,
    then 20 ticks held. Returns it and the held joint targets."""
    d, ctl = arm.home(), mj_franka.Controller(arm.panda)
    q = d.qpos[:7].copy()
    ctl.reset(q)
    while not arm.on_table(d):
        q[1] += 0.0002
        ctl.tick(d, q)
        ctl.limit_use(d)
    for _ in range(20):
        ctl.tick(d, q)
        ctl.limit_use(d)
    return mj_franka.Checkpoint.capture(arm.panda, d, ctl), q


def presses(q, depths, ticks=60):
    out = np.repeat(q[None, None], len(depths), 0).repeat(ticks, 1).copy()
    for i, z in enumerate(depths):
        out[i, :, 1] += z * np.minimum(1.0, np.arange(1, ticks + 1) / (ticks // 2))
    return out


def impedance_parent(arm, ci):
    """ImpedancePool's parent: ci lowering its target 2 cm over 3000 periods (a cosine ramp) onto
    the table 1 cm below the end effector, then holding it 1000 periods. Returns it and that
    target, and the peak reflex use over the run. The slow descent keeps the hand's impact on the table far from the reflex: its peak
    reflex use is 0.36 (Panda) and 0.14 (FR3). Over 1000 periods the impact peaks at 0.70 and
    0.68, and a 1.3 cm descent trips the reflex on one arm or the other. Each of these loads is the
    fingers' contact with the table; no run makes a self-contact (not #146's FR3 hulls)."""
    d = arm.home()
    ci.start(d)
    pose = ci.forward(d.qpos[:7].copy())
    peak = 0.0
    for k in range(4000):
        target = pose.copy()
        target[2, 3] -= 0.02 * (1 - np.cos(np.pi * min(1.0, (k + 1) / 3000))) / 2
        peak = max(peak, ci.step(d, target).torque.reflex_use)
    assert arm.on_table(d)
    return ci.capture(d), target, peak


def slides(pose, moves, periods=400):
    out = np.repeat(pose[None, None], len(moves), 0).repeat(periods, 1).copy()
    for i, m in enumerate(moves):
        out[i, :, :3, 3] += np.minimum(1.0, np.arange(1, periods + 1) / 200)[:, None] * m
    return out


def gains(k, d):
    return np.diag([k] * 3 + [k / 10] * 3), np.diag([d] * 3 + [d / 10] * 3)


def tick_and_impedance_make_pool(arm):
    """make_pool for Controller and CartesianImpedance on this arm: Pool and ImpedancePool, each
    batch from a parent on the table bitwise the directly built kernel's. CartesianImpedance's
    gains (set_gains) and configuration are read when make_pool is called: gains set before it
    are the pool's, gains set after it change none of its batches (the pool keeps its own copy).
    A pool outlives its control, and its control's Panda and model: after del and gc.collect()
    its batch is unchanged, and it holds no reference to the control."""
    sec = arm.robot
    parent, q = tick_parent(arm)
    targets = presses(q, [0.0, 0.006, 0.012, 0.018])
    want = mj_franka.Pool(arm.panda, 4).rollout(parent, targets)
    made = mj_franka.make_pool(mj_franka.Controller(arm.panda), workers=4)
    check("make_pool", f"{sec} Pool: the kernel class, and its batch from the parent on the table "
          "the kernel's", type(made) is mj_franka.Pool and same_batch(made.rollout(parent, targets),
                                                                    want))
    config = mj_franka.ImpedanceConfig()
    ci = mj_franka.CartesianImpedance(arm.panda, config)
    cp, pose, peak = impedance_parent(arm, ci)
    check("make_pool", f"{sec} ImpedancePool: the parent's descent stays under half the reflex's "
          "threshold", peak < 0.5, f"peak reflex use {peak:.3f}")
    ctargets = slides(pose, [(0, 0, 0), (0.01, 0, 0), (0, 0.01, 0), (0, 0, -0.005)])
    direct = mj_franka.ImpedancePool(arm.panda, config, 4)
    want = direct.rollout(cp, ctargets, trace=True)
    made = mj_franka.make_pool(ci, workers=4)
    check("make_pool", f"{sec} ImpedancePool: the kernel class, and its batch from the pressing "
          "parent the kernel's", type(made) is mj_franka.ImpedancePool
          and same_batch(made.rollout(cp, ctargets, trace=True), want))
    # set_gains before make_pool: the pool's gains; after: no change to the pool
    K, D = gains(400.0, 40.0)
    ci.set_gains(K, D)
    soft = mj_franka.make_pool(ci, workers=4)
    config2 = mj_franka.ImpedanceConfig()
    config2.stiffness, config2.damping = K, D
    want_soft = mj_franka.ImpedancePool(arm.panda, config2, 4).rollout(cp, ctargets, trace=True)
    check("make_pool", f"{sec} ImpedancePool: gains set before make_pool are the pool's",
          same_batch(soft.rollout(cp, ctargets, trace=True), want_soft)
          and not same_batch(want_soft, want))
    ci.set_gains(*gains(1500.0, 70.0))
    check("make_pool", f"{sec} ImpedancePool: gains set after make_pool change no batch of the "
          "pool (it keeps the gains of its construction)",
          same_batch(soft.rollout(cp, ctargets, trace=True), want_soft)
          and same_batch(made.rollout(cp, ctargets, trace=True), want))
    # lifetime: the control, then the control's own Panda and model, go out of scope
    jarm = Arm(arm.robot)
    ctl = mj_franka.JointImpedance(jarm.panda)
    refs = sys.getrefcount(ctl)
    jp = mj_franka.make_pool(ctl, workers=4)
    holds = sys.getrefcount(ctl) != refs
    kernel = JointImp(jarm)
    jparent, jqt = kernel.parent(True)
    cmd = kernel.commands(jparent, jqt, ["press", "lift", "free"])
    want = kernel.rollout(jp, jparent, cmd)
    del ctl, kernel, jarm
    gc.collect()
    after = jp.rollout(jparent, q_d=cmd[0], dq_d=cmd[1], trace=True)
    check("make_pool", f"{sec} JointImpedancePool: a pool outlives its control, Panda and model "
          "(del, gc.collect()), and holds no reference to the control",
          same_batch(after, want) and not holds, f"holds the control: {holds}")


def ids_and_children_ok(roll, base, n):
    """The outcomes section's ids, children and terminal checks for a kernel without a wrapper:
    roll(order, **kw) runs the candidates of base (roll(range(n))) in that order. Returns ok and a
    detail."""
    ids = np.array([40, -7, 2**40, 3, 11][:n], np.int64)
    order = list(np.random.default_rng(0).permutation(n))
    bp = roll(order, ids=ids[order])
    ok = (same_batch(base, bp, {int(o): j for j, o in enumerate(order)})
          and np.array_equal(bp.ids, ids[order]) and np.array_equal(base.ids, np.arange(n)))
    caller = ids.copy()
    bd = roll(range(n), ids=caller)
    caller[:] = 0
    copied, msg = refused(lambda: bd.ids.__setitem__(0, 1), "read-only")
    ok = ok and copied and np.array_equal(bd.ids, ids) and same_batch(bd, base)
    bn = roll(range(n), children=False)
    ok = ok and bn.children is None and same_batch(bn, base, children=False)
    bt = roll(range(n), terminal=False)
    ok = ok and bt.terminal is None and bt.start is None and same_batch(bt, base, terminal=False)
    dup, dmsg = refused(lambda: roll(range(n), ids=[5] + [9] * (n - 1)), "ids must be distinct")
    return bool(ok and dup), f"{msg}; {dmsg}"


def tick_and_impedance_outcomes(arm):
    """Pool's and ImpedancePool's terminal records (docs/outcomes.md) on this arm, each candidate's
    its child's state bitwise. Pool, from the parent on the table (tick_parent): presses 0, 6 mm,
    2 cm (the reflex) and 12 cm deep (a monitored limit), and a zero-period one; each record
    equals the standalone
    Controller restored from the parent and run on the same targets: mjData's time, q and dq, the
    last tick's load, the arm-contact flag and Controller.pose. ImpedancePool, from its pressing
    parent: a hold, a 1 cm slide, a press 15 cm down (the reflex), and with stop_force 5 N a press
    3 cm down (stop_force); each record against its child and trace (terminal_ok)."""
    sec = arm.robot
    parent, q = tick_parent(arm)
    targets = presses(q, [0.0, 0.006, 0.02, 0.12, 0.0])
    periods = np.array([60, 60, 60, 60, 0], np.int32)
    b = mj_franka.Pool(arm.panda, 4).rollout(parent, targets, periods)
    ok = b.status.tolist() == [RS.COMPLETE, RS.COMPLETE, RS.REFLEX, RS.LIMIT, RS.COMPLETE]
    for i in range(4):
        d, ctl = mujoco.MjData(arm.model), mj_franka.Controller(arm.panda)
        parent.restore(arm.panda, d, ctl)
        ctl.run(d, targets[i, :b.periods[i]])
        t, qc, dqc = world_state(arm, b.children[i].world)
        r = b.terminal
        ok = ok and bool(r.time[i] == d.time == t and np.array_equal(r.q[i], d.qpos[:7])
                         and np.array_equal(r.q[i], qc) and np.array_equal(r.dq[i], d.qvel[:7])
                         and np.array_equal(r.dq[i], dqc)
                         and np.array_equal(r.load[i], ctl.last_tick.load)
                         and r.contact[i] == arm.contact(d) and np.array_equal(r.ee[i], ctl.pose(d))
                         and np.array_equal(r.ee[i], arm.ee.forward(qc)) and r.message[i] == "")
    ok = ok and bool(all(np.array_equal(getattr(b.terminal, f)[4], getattr(b.start, f))
                         for f in TERMINAL) and start_ok(arm, b, parent))
    check("outcomes", f"{sec} Pool: each record is the standalone Controller's state (free, "
          "contact, reflex, limit, zero periods)", ok, ", ".join(RS(int(s)).name.lower() for s in b.status))
    pool = mj_franka.Pool(arm.panda, 4)
    ok, msg = ids_and_children_ok(
        lambda order, **kw: pool.rollout(parent, targets[list(order)], periods[list(order)], **kw),
        pool.rollout(parent, targets, periods), len(periods))
    check("outcomes", f"{sec} Pool: permuted ids permute the results; ids copied; children=False "
          "and terminal=False change nothing else; duplicate ids refused", ok, msg)
    config = mj_franka.ImpedanceConfig()
    cp, pose, _ = impedance_parent(arm, mj_franka.CartesianImpedance(arm.panda, config))
    stopping = mj_franka.ImpedanceConfig()
    stopping.stop_force = 5.0
    ok = True
    statuses = []
    for c, moves, want in ((config, [(0, 0, 0), (0.01, 0, 0), (0, 0, -0.15)],
                            [RS.COMPLETE, RS.COMPLETE, RS.REFLEX]),
                           (stopping, [(0, 0, -0.03)], [RS.STOP_FORCE])):
        bi = mj_franka.ImpedancePool(arm.panda, c, 4).rollout(cp, slides(pose, moves), trace=True)
        kernel = types.SimpleNamespace(
            arm=arm, control=lambda c=c: mj_franka.CartesianImpedance(arm.panda, c))
        ok = ok and bi.status.tolist() == want and start_ok(arm, bi, cp)
        ok = ok and all(terminal_ok(kernel, bi, i, cp) for i in range(len(moves)))
        statuses += [RS(int(s)).name.lower() for s in bi.status]
    moves = [(0, 0, 0), (0.01, 0, 0), (0, 0, -0.15)]
    ipool = mj_franka.ImpedancePool(arm.panda, config, 4)
    good, msg = ids_and_children_ok(
        lambda order, **kw: ipool.rollout(cp, slides(pose, [moves[i] for i in order]), trace=True,
                                          **kw),
        ipool.rollout(cp, slides(pose, moves), trace=True), len(moves))
    check("outcomes", f"{sec} ImpedancePool: permuted ids permute the results; ids copied; "
          "children=False and terminal=False change nothing else; duplicate ids refused", good, msg)
    check("outcomes", f"{sec} ImpedancePool: each record is its child's state and its trace's "
          "last row (free, contact, reflex, stop_force)", ok, ", ".join(statuses))


def law_gains_make_pool(arm):
    """make_pool for a CartesianMotion with CartesianImpedanceLaw: the law's gains at make_pool
    are the pool's copies' (equal to a direct pool's with a law of those gains); gains set on the
    law after make_pool change none of the pool's batches."""
    kernel = CartLaw(arm, "pose, CartesianImpedanceLaw", law="cartesian")
    sec = f"{arm.robot} {kernel.name}"
    parent, held = kernel.parent(False)
    cmd = kernel.commands(parent, held, ["free", "changing"])
    ctl = kernel.control()
    K, D = gains(400.0, 40.0)
    kernel.law.set_gains(K, D)
    made = mj_franka.make_pool(ctl, workers=4)
    other = mj_franka.hardware.CartesianImpedanceLaw()
    other.set_gains(K, D)
    want = mj_franka.CartesianMotionPool(arm.panda, kernel.config, 4, laws=other)
    want = kernel.rollout(want, parent, cmd)
    first = kernel.rollout(made, parent, cmd)
    kernel.law.set_gains(*gains(1500.0, 70.0))
    check("make_pool", f"{sec}: the law's gains at make_pool are the pool's; gains set after it "
          "change no batch", same_batch(first, want)
          and same_batch(kernel.rollout(made, parent, cmd), want)
          and not same_batch(want, kernel.rollout(kernel.pool(4), parent, cmd)))


def swap(cmd, i, v):
    """cmd with its element i replaced by v."""
    return tuple(v if j == i else x for j, x in enumerate(cmd))


def law_refusals(arm, kernel, cases, roll, pool4, con_p, cmd_c, raw, raw_pool, br, cmd_r, n):
    """The refusals of a kernel with laws: its commands' and its law targets'."""
    c, lt = cmd_c[0], cmd_c[-1]
    w = kernel.what if isinstance(kernel, Cart) else "command"
    bad = c.copy()
    bad[1, 5].flat[3] = np.nan
    bad_t = lt.copy()
    bad_t[2, 7, 1] = np.nan
    big = np.repeat(c[:1, -1:], 16, 0).repeat(4096, 1).copy()
    big_t = np.repeat(lt[:1, -1:], 16, 0).repeat(4096, 1).copy()
    big_t[9, 4000, 1], big_t[3, 4095, 0] = np.nan, np.inf
    big_cmd = tuple(np.repeat(x[:1, -1:], 16, 0).repeat(4096, 1).copy() if x is not None
                    and x.ndim >= 3 else (np.zeros(16, bool) if x is not None else None)
                    for x in cmd_c)
    big_cmd = swap(swap(big_cmd, 0, big), len(cmd_c) - 1, big_t)
    unlimited = kernel.variant(raw=True)
    plain = kernel.variant(cartesian=True)  # the same motion without laws
    no_ext = (mj_franka.MotionConfig() if isinstance(kernel, Mot)
              else mj_franka.CartesianConfig(kernel.config.type))
    Pool = mj_franka.MotionPool if isinstance(kernel, Mot) else mj_franka.CartesianMotionPool
    config_name = "MotionConfig" if isinstance(kernel, Mot) else "CartesianConfig"

    try:
        class PythonLaw(type(kernel.law)):
            pass
        python_law = PythonLaw
    except TypeError:  # the bindings allow no Python law
        python_law = None

    cases = dict(cases)
    cases.update({
        f"nonfinite {w}": (lambda: roll(con_p, swap(cmd_c, 0, bad)), [f"item 1's {w} at period 5",
                                                                       "not finite"]),
        "nonfinite law target": (lambda: roll(con_p, swap(cmd_c, len(cmd_c) - 1, bad_t)),
                                 ["item 2's law target at period 7", "not finite"]),
        "law_targets shape": (lambda: roll(con_p, swap(cmd_c, len(cmd_c) - 1, lt[..., :-1])),
                              ["law_targets"]),
        "no law targets": (lambda: roll(con_p, swap(cmd_c, len(cmd_c) - 1, None)),
                           ["needs law targets"]),
        "law targets without laws": (
            lambda: plain.pool(1).rollout(con_p, c, law_targets=lt), ["law_targets", "with laws"]),
        "another configuration (rate limiter off)":
            (lambda: unlimited.rollout(unlimited.pool(1), con_p, cmd_c), ["control configuration"]),
        "fault parent": (lambda: raw.rollout(raw_pool, br.children[1], cmd_r),
                         ["fault", "cannot be branched from"]),
        "commands shape": (lambda: roll(con_p, swap(cmd_c, 0, c[..., :-1])), ["commands"]),
        "finish length": (lambda: roll(con_p, swap(cmd_c, len(cmd_c) - 2, cmd_c[-2][:-1])),
                          ["finish", "one entry per item"]),
        "nonfinite law targets, checked on the workers":
            (lambda: roll(con_p, big_cmd), ["item 3's law target at period 4095", "not finite"]),
        "laws without external_torque":
            (lambda: Pool(arm.panda, no_ext, 2, laws=kernel.law),
             [f"laws need {config_name}.external_torque"]),
        "external_torque without laws": (lambda: Pool(arm.panda, kernel.config, 2),
                                         ["external torque needs a torque law"]),
    })
    if python_law is not None:
        cases["a law defined in Python (a subclass of a native law)"] = (
            lambda: Pool(arm.panda, kernel.config, 2, laws=python_law()), ["not one defined in Python"])
    type_cases = {
        "commands of a non-numeric dtype": lambda: roll(con_p, swap(cmd_c, 0, c.astype(complex))),
        "law targets of a non-numeric dtype":
            lambda: roll(con_p, swap(cmd_c, len(cmd_c) - 1, lt.astype(complex))),
        "laws not a law": lambda: Pool(arm.panda, kernel.config, 2, laws="a law"),
        "no commands": lambda: pool4.rollout(con_p, None),
    }
    empty = lambda n_, T_: tuple(  # noqa
        None if x is None else np.zeros((n_,) if x.ndim == 1 else (n_, T_) + x.shape[2:], x.dtype)
        for x in cmd_c)
    return cases, type_cases, empty(0, T), empty(n, 0)


def law_checks(arm, kernel, sec, outcomes, pool4, free_p, free_qt, cmd_c):
    """A kernel with laws: finishing candidates (finish finishes the generator), and its laws'
    independence: each worker's copy is taken at construction (changing the law afterwards
    changes no batch), and the declaration D4 reads."""
    names = ["rest", "changing"]
    cmd = kernel.commands(free_p, free_qt, names)
    cmd = swap(cmd, len(cmd) - 2, np.ones(len(names), bool))
    b = kernel.rollout(pool4, free_p, cmd)
    want = {"rest": ("finished", T), "changing": ("fault", T)}
    for i, name in enumerate(names):
        o = outcome(b, i)
        o["kernel"] = kernel.name
        ok = equals_standalone(kernel, b, i, free_p, cmd, T)
        st, n = want[name]
        check("finish", f"{sec}: {name} with finish", ok and o["status"] == st and o["periods"] == n,
              f"{o['status']} at {o['periods']}")
        outcomes[f"{name} with finish"] = o
    ok, msg = refused(lambda: kernel.rollout(pool4, b.children[0], cmd_c),
                      "finished", "cannot be branched from")
    check("refusals", f"{sec}: finished parent", ok, msg)
    check("laws", f"{sec}: the law declares no state (state_size 0)", kernel.law.state_size == 0,
          str(kernel.law.state_size))


def cartesian_law_checks(arm):
    """CartesianMotionPool with CartesianImpedanceLaw toward the commanded pose: free candidates
    equal the standalone motion on 1, 4 and 16 workers; the pool's copies are its own (new gains
    on the caller's law change no batch of the pool, but do change a new pool's); a target the
    law's check_target rejects is refused."""
    kernel = CartLaw(arm, "pose, CartesianImpedanceLaw", law="cartesian")
    sec = f"{arm.robot} {kernel.name}"
    parent, held = kernel.parent(False)
    names = ["free", "changing", "smooth"]
    cmd = kernel.commands(parent, held, names)
    pool4 = kernel.pool(4)
    b = kernel.rollout(pool4, parent, cmd)
    for i, name in enumerate(names):
        o = outcome(b, i)
        check("standalone", f"{sec}: {name}", equals_standalone(kernel, b, i, parent, cmd, T)
              and o["status"] == "complete", f"{o['status']} at {o['periods']}")
    ok = all(same_batch(kernel.rollout(kernel.pool(w), parent, cmd), b) for w in (1, 16))
    check("workers", f"{sec}: 1, 4 and 16 workers", ok)
    made_pool(sec, kernel, pool4, parent, cmd, b, "the free parent")
    K, D = kernel.law.stiffness.copy(), kernel.law.damping.copy()
    kernel.law.set_gains(2 * K, D)
    same = same_batch(kernel.rollout(pool4, parent, cmd), b)
    differs = not same_batch(kernel.rollout(kernel.pool(4), parent, cmd), b)
    kernel.law.set_gains(K, D)
    check("laws", f"{sec}: each worker's law is the pool's own copy: new gains on the caller's "
          "law change no batch of the pool, and do change a new pool's", same and differs)
    bad = cmd[3].copy()
    bad[2, 7, 0] = 2.0  # a rotation's column no longer a unit vector
    ok, msg = refused(lambda: kernel.rollout(pool4, parent, swap(cmd, 3, bad)),
                      "item 2's law target at period 7", "rejected by its law", "homogeneous")
    check("refusals", f"{sec}: a target the law's check_target rejects", ok, msg)


def cart_checks(arm, kernel, sec, outcomes, pool4, free_p, free_held, con_p, cmd_c, tick, raw):
    """CartesianMotionPool's finishing candidates, CartesianMotion's own checkpoints, and the
    standalone CartesianMotion's fault names."""
    # qualify: the standalone motion's faults are named as libfranka names the robot's errors
    raw_p, raw_held = raw.parent(False)
    names = ["fault", "early"]
    cmd = raw.commands(raw_p, raw_held, names)
    for i, name in enumerate(names):
        d, ctl = mujoco.MjData(arm.model), raw.control()
        ctl.restore(d, raw_p)
        ctl.run(d, cmd[0][i], None if cmd[1] is None else cmd[1][i], False)
        ok = (ctl.status == mj_franka.MotionStatus.FAULT
              and ctl.reason.startswith("cartesian_motion_generator_"))
        check("qualify", f"{sec}: {name}'s fault has libfranka's name", ok, ctl.reason)
        outcomes[name]["reason"] = ctl.reason

    # elbow: a held start() elbow is the same command as none, bitwise, so only changing's
    # moving elbow tells them apart: with its elbows and with None, each equals the standalone
    # motion's, and the two differ
    if kernel.elbow:
        cmd = kernel.commands(free_p, free_held, ["changing"])
        none = (cmd[0], None, cmd[2])
        bg, bn = kernel.rollout(pool4, free_p, cmd), kernel.rollout(pool4, free_p, none)
        ok = (equals_standalone(kernel, bg, 0, free_p, cmd, T)
              and equals_standalone(kernel, bn, 0, free_p, none, T)
              and not np.array_equal(bg.trace[0], bn.trace[0])
              and not bg.children[0] == bn.children[0])
        check("elbow", f"{sec}: changing with its elbows and with None: each the standalone "
              "motion's, and they differ", ok)
    names = ["rest", "changing"]
    cmd = kernel.commands(free_p, free_held, names)
    cmd = (cmd[0], cmd[1], np.ones(len(names), bool))
    b = kernel.rollout(pool4, free_p, cmd)
    want = {"rest": ("finished", T, "finished"), "changing": ("fault", T, "finished_while_moving")}
    for i, name in enumerate(names):
        o = outcome(b, i)
        o["kernel"] = kernel.name
        ok = equals_standalone(kernel, b, i, free_p, cmd, T)
        d, ctl = mujoco.MjData(arm.model), kernel.control()
        ctl.restore(d, free_p)
        e = None if cmd[1] is None else cmd[1][i]
        ctl.run(d, cmd[0][i], e, True)
        st, n, reason = want[name]
        check("finish", f"{sec}: {name} with finish", ok and o["status"] == st and o["periods"] == n
              and ctl.reason.endswith(reason), f"{o['status']} at {o['periods']}, {ctl.reason}")
        outcomes[f"{name} with finish"] = o
    ok, msg = refused(lambda: kernel.rollout(pool4, b.children[0], cmd_c),
                      "finished", "cannot be branched from")
    check("refusals", f"{sec}: finished parent", ok, msg)

    # checkpoint: CartesianMotion alone, captured at 150 of a 300-period press and continued
    c, e = cmd_c[0][0, :300], None if cmd_c[1] is None else cmd_c[1][0, :300]
    d, ctl = mujoco.MjData(arm.model), kernel.control()
    ctl.restore(d, con_p)
    whole = ctl.run(d, c, e, False)
    end = ctl.capture(d)
    d, ctl = mujoco.MjData(arm.model), kernel.control()
    ctl.restore(d, con_p)
    ctl.run(d, c[:150], None if e is None else e[:150], False)
    mid = ctl.capture(d)
    d2, ctl2 = mujoco.MjData(arm.model), kernel.control()
    ctl2.restore(d2, mid)
    rest = ctl2.run(d2, np.ascontiguousarray(c[150:]),
                    None if e is None else np.ascontiguousarray(e[150:]), False)
    ok = sorted(whole) == sorted(rest) and all(
        np.array_equal(np.asarray(whole[f])[150:], np.asarray(rest[f])) for f in whole)
    ok = ok and ctl2.capture(d2) == end and mid.layout == kernel.layout
    check("checkpoint", f"{sec}: captured at 150 of 300, restored into a new motion, continues "
          f"bitwise (every period array); layout {mid.layout}", ok)
    other_motion = kernel.variant(cartesian=not kernel.cartesian)
    unlimited = kernel.variant(raw=True)
    ji = JointImp(arm).parent(False)[0]
    om = other_motion.control().capture(arm.home())
    cases = {
        "a tick (0.4) checkpoint": (tick, kernel.control(),
                                    ["a tick checkpoint", f"not a {kernel.layout} one"]),
        "a joint_impedance checkpoint": (ji, kernel.control(),
                                         ["a joint_impedance checkpoint", f"not a {kernel.layout} one"]),
        f"the other controller's ({om.layout})": (om, kernel.control(),
                                                 [f"a {om.layout} checkpoint", f"not a {kernel.layout}"]),
        "another configuration": (mid, unlimited.control(), ["another", "configuration"]),
    }
    for name, (cp, target, needles) in cases.items():
        ok, msg = refused(lambda: target.restore(mujoco.MjData(arm.model), cp), *needles)
        check("checkpoint", f"{sec}: refuses {name}", ok, msg)


def motion_checks(arm, kernel, sec, outcomes, pool4, free_p, free_qt, con_p, cmd_c, tick):
    """MotionPool's finishing candidates, and Motion's own checkpoints."""
    names = ["rest", "changing"]
    cmd = kernel.commands(free_p, free_qt, names)
    cmd = (cmd[0], np.ones(len(names), bool))
    b = kernel.rollout(pool4, free_p, cmd)
    want = {"rest": ("finished", T, "finished"), "changing": ("fault", T, "motion_finished_while_moving")}
    for i, name in enumerate(names):
        o = outcome(b, i)
        o["kernel"] = kernel.name
        ok = equals_standalone(kernel, b, i, free_p, cmd, T)
        d, ctl = mujoco.MjData(arm.model), kernel.control()
        ctl.restore(d, free_p)
        for k in range(T):
            if ctl.status == mj_franka.MotionStatus.RUNNING:
                ctl.step(d, cmd[0][i, k], k == T - 1)
        st, n, reason = want[name]
        check("finish", f"{sec}: {name} with finish", ok and o["status"] == st and o["periods"] == n
              and ctl.reason == reason, f"{o['status']} at {o['periods']}, {ctl.reason}")
        outcomes[f"{name} with finish"] = o
    ok, msg = refused(lambda: kernel.rollout(pool4, b.children[0], cmd_c),
                      "finished", "cannot be branched from")
    check("refusals", f"{sec}: finished parent", ok, msg)

    # checkpoint: Motion alone, captured at 150 of a 300-period press and continued
    press = cmd_c[0][0, :300]
    d, ctl = mujoco.MjData(arm.model), kernel.control()
    ctl.restore(d, con_p)
    whole = [ctl.step(d, press[k]) for k in range(300)]
    end = ctl.capture(d)
    d, ctl = mujoco.MjData(arm.model), kernel.control()
    ctl.restore(d, con_p)
    for k in range(150):
        ctl.step(d, press[k])
    mid = ctl.capture(d)
    d2, ctl2 = mujoco.MjData(arm.model), kernel.control()
    ctl2.restore(d2, mid)
    rest = [ctl2.step(d2, press[k]) for k in range(150, 300)]
    fields = ["period", "time", "flags", "status", "command", "published", "q_d", "dq_d", "ddq_d",
              "q", "dq", "tau", "tau_task", "tau_requested", "tau_published", "coriolis"]
    ok = all(np.array_equal(np.asarray(getattr(a, f)), np.asarray(getattr(r, f)))
             for a, r in zip(whole[150:], rest) for f in fields)
    ok = ok and ctl2.capture(d2) == end and mid.layout == kernel.layout
    check("checkpoint", f"{sec}: captured at 150 of 300, restored into a new motion, continues "
          f"bitwise; layout {mid.layout}", ok)
    other_motion = kernel.variant(cartesian=not kernel.cartesian)
    unlimited = kernel.variant(raw=True)
    ji = JointImp(arm).parent(False)[0]
    om = other_motion.control().capture(arm.home())
    cases = {
        "a tick (0.4) checkpoint": (tick, kernel.control(),
                                    ["a tick checkpoint", f"not a {kernel.layout} one"]),
        "a joint_impedance checkpoint": (ji, kernel.control(),
                                         ["a joint_impedance checkpoint", f"not a {kernel.layout} one"]),
        f"the other controller's ({om.layout})": (om, kernel.control(),
                                                 [f"a {om.layout} checkpoint", f"not a {kernel.layout}"]),
        "another configuration": (mid, unlimited.control(), ["another", "configuration"]),
    }
    for name, (cp, target, needles) in cases.items():
        ok, msg = refused(lambda: target.restore(mujoco.MjData(arm.model), cp), *needles)
        check("checkpoint", f"{sec}: refuses {name}", ok, msg)


# ---------------- mode switch (docs/rollout.md, "Switching modes from a child") ----------------

SW_N, SW_L = 300, 100  # periods of a source batch, of a continuation (Pool: a tenth, in ticks)


def ramp_to(k, n):
    return np.minimum(1.0, np.asarray(k, dtype=float) / n)


class SwitchMode:
    """One of the 14 modes, uniformly, for the mode switch: its control, kernel and the commands
    of two candidates from any parent (hold, and push, which drives the hand into the table),
    which give a complete and a stopped child; a motion's third candidate holds and finishes."""

    def __init__(self, arm, name, layout, kind, config=None, law=None):
        self.arm, self.name, self.layout, self.kind = arm, name, layout, kind
        self.config, self.law = config, law
        self.finishes = kind in ("joint", "velocity", "pose", "twist")
        self.tick = kind == "tick"

    def control(self):
        p, c = self.arm.panda, self.config
        k = self.kind
        if k == "tick":
            return mj_franka.Controller(p)
        if k == "impedance":
            return mj_franka.CartesianImpedance(p, c)
        if k == "torque":
            return mj_franka.TorqueControl(p, c)
        if k == "joint_impedance":
            return mj_franka.JointImpedance(p)
        if k in ("joint", "velocity"):
            return mj_franka.Motion(p, c, self.law) if self.law else mj_franka.Motion(p, c)
        return (mj_franka.CartesianMotion(p, c, self.law) if self.law
                else mj_franka.CartesianMotion(p, c))

    def pool(self, workers):
        p, c, k = self.arm.panda, self.config, self.kind
        if k == "tick":
            return mj_franka.Pool(p, workers)
        if k == "impedance":
            return mj_franka.ImpedancePool(p, c, workers)
        if k == "torque":
            return mj_franka.TorquePool(p, c, workers)
        if k == "joint_impedance":
            return mj_franka.JointImpedancePool(p, workers)
        if k in ("joint", "velocity"):
            return mj_franka.MotionPool(p, c, workers, laws=self.law)
        return mj_franka.CartesianMotionPool(p, c, workers, laws=self.law)

    def start(self, ctl, d):
        """start(), or for the tick Controller reset with the measured joints."""
        if self.tick:
            ctl.reset(d.qpos[:7].copy())
        else:
            ctl.start(d)

    def capture(self, ctl, d):
        return mj_franka.Checkpoint.capture(self.arm.panda, d, ctl) if self.tick else ctl.capture(d)

    def restore(self, ctl, d, cp):
        if self.tick:
            cp.restore(self.arm.panda, d, ctl)
        else:
            ctl.restore(d, cp)

    def commands(self, cp, names, n):
        """Per candidate name (hold, push, finish) n periods from parent cp: (commands, extra), the
        extra being dq_d, law targets or None. finish is hold, finished at its last period."""
        q = world_q(self.arm, cp)
        k = np.arange(n, dtype=float)
        rows, extra = [], []
        for name in names:
            push = name == "push"
            kind = self.kind
            if kind in ("tick", "joint", "joint_impedance") or kind == "velocity":
                qs = np.repeat(q[None], n, 0)
                if push:
                    qs[:, 1] += 0.4 * ramp_to(k + 1, 5 if kind == "tick" else 50)
                elif name == "press":  # Pool's continuation: within the limit monitor's limits
                    qs[:, 1] += 0.01 * (1 - np.cos(np.pi * ramp_to(k + 1, 10))) / 2
                if kind == "velocity":
                    v = np.zeros((n, 7))
                    if push:
                        v[:, 1] = 0.5
                    rows.append(v)
                elif kind == "joint_impedance":
                    dq = np.diff(np.vstack([q[None], qs]), axis=0) / 0.001
                    rows.append(qs)
                    extra.append(dq)
                else:
                    rows.append(qs)
                if self.law is not None:
                    extra.append(np.zeros((n, 7)))
            elif kind == "torque":
                tau = np.zeros((n, 7))
                if push:
                    tau[:, 1] = 20.0 * ramp_to(k, 50)
                rows.append(tau)
            else:  # impedance, pose, twist: the end effector down at up to 0.1 m/s
                P = self.arm.ee.forward(q)
                # ImpedancePool and CartesianImpedanceLaw comply: they push at up to 0.5 m/s
                top = 1.0 if kind == "impedance" else 0.5 if self.law is not None else 0.1
                vz = -top * (1 - np.cos(np.pi * ramp_to(k, 100))) / 2 if push else np.zeros(n)
                if kind == "twist":
                    v = np.zeros((n, 6))
                    v[:, 2] = vz
                    rows.append(v)
                else:
                    poses = np.repeat(P[None], n, 0)
                    poses[:, 2, 3] += np.cumsum(vz) * 0.001
                    rows.append(poses)
                    if self.law is not None:
                        extra.append(np.ascontiguousarray(np.swapaxes(poses, 1, 2)).reshape(n, 16))
        cmd = np.ascontiguousarray(np.stack(rows))
        ext = np.ascontiguousarray(np.stack(extra)) if extra else None
        finish = np.array([name == "finish" for name in names])
        return cmd, ext, finish

    def rollout(self, pool, cp, cmds, periods=None):
        cmd, ext, finish = cmds
        k = self.kind
        if k == "tick":
            return pool.rollout(cp, cmd, periods)
        if k == "impedance":
            return pool.rollout(cp, cmd, periods)
        if k == "torque":
            return pool.rollout(cp, cmd, periods)
        if k == "joint_impedance":
            return pool.rollout(cp, q_d=cmd, dq_d=ext, periods=periods)
        if k in ("joint", "velocity"):
            return pool.rollout(cp, cmd, periods, finish=finish, law_targets=ext)
        return pool.rollout(cp, cmd, periods, finish=finish, law_targets=ext)

    def standalone(self, cp, cmds, i, n):
        """Candidate i's n periods run alone from cp: (child, periods, status)."""
        cmd, ext, finish = cmds
        d, ctl = mujoco.MjData(self.arm.model), self.control()
        self.restore(ctl, d, cp)
        k = self.kind
        if k == "tick":
            for t in range(n):
                r = ctl.tick(d, cmd[i, t])
                use = ctl.limit_use(d)
                if r.reflex:
                    return self.capture(ctl, d), t + 1, RS.REFLEX
                if use > 1.0:
                    return self.capture(ctl, d), t + 1, RS.LIMIT
            return self.capture(ctl, d), n, RS.COMPLETE
        t = 0
        while t < n and ctl.status == mj_franka.MotionStatus.RUNNING:
            fin = bool(finish[i]) and t == n - 1
            if k in ("impedance", "torque"):
                ctl.step(d, cmd[i, t])
            elif k == "joint_impedance":
                ctl.step(d, cmd[i, t], ext[i, t])
            elif k in ("joint", "velocity"):
                if ext is None:
                    ctl.step(d, cmd[i, t], fin)
                else:
                    ctl.step(d, cmd[i, t], fin, ext[i, t])
            elif ext is None:
                ctl.step(d, cmd[i, t], None, fin)
            else:
                ctl.step(d, cmd[i, t], None, fin, ext[i, t])
            t += 1
        return self.capture(ctl, d), t, ROLLOUT_OF[ctl.status]


def same_child(child, alone, status):
    """child (a batch's) equals alone (the standalone capture), bitwise. A Pool child stopped by
    the limit monitor records that status in its control block, which Checkpoint.capture cannot
    give: there every other block is compared, and the status is limit."""
    if child.layout == "tick" and status == RS.LIMIT:
        return (all(getattr(child, f).tobytes() == getattr(alone, f).tobytes()
                    for f in ("world", "controller", "extra"))
                and child.control.tobytes() == np.array([float(RS.LIMIT)]).tobytes())
    return child == alone


def world_q(arm, cp):
    """The joints of a checkpoint's world state."""
    d = mujoco.MjData(arm.model)
    mujoco.mj_setState(arm.model, d, cp.world, mujoco.mjtState.mjSTATE_INTEGRATION)
    return d.qpos[:7].copy()


def set_world(arm, d, world):
    mujoco.mj_setState(arm.model, d, world, mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(arm.model, d)


def switch_modes(arm):
    """The 14 modes: the 12 of #100 and Pool's and ImpedancePool's."""
    mc = mj_franka.MotionConfig
    cc = mj_franka.CartesianConfig
    IC = mj_franka.InternalController.CARTESIAN_IMPEDANCE

    def motion(velocity=False, internal=False, external=False):
        c = mc()
        if velocity:
            c.type = mj_franka.MotionType.JOINT_VELOCITY
        if internal:
            c.controller = IC
        c.external_torque = external
        return c

    def cart(twist=False, internal=False, external=False):
        c = cc(mj_franka.CartesianType.VELOCITY if twist else mj_franka.CartesianType.POSE)
        if internal:
            c.controller = IC
        c.external_torque = external
        return c

    hw = mj_franka.hardware
    return [
        SwitchMode(arm, "Pool", "tick", "tick"),
        SwitchMode(arm, "ImpedancePool", "torque", "impedance", mj_franka.ImpedanceConfig()),
        SwitchMode(arm, "TorquePool", "torque", "torque", mj_franka.TorqueConfig()),
        SwitchMode(arm, "JointImpedancePool", "joint_impedance", "joint_impedance"),
        SwitchMode(arm, "MotionPool (joint position)", "motion_joint_impedance", "joint", motion()),
        SwitchMode(arm, "MotionPool (joint velocity)", "motion_joint_impedance", "velocity",
                   motion(velocity=True)),
        SwitchMode(arm, "MotionPool (joint position, internal Cartesian)", "motion", "joint",
                   motion(internal=True)),
        SwitchMode(arm, "MotionPool (joint velocity, internal Cartesian)", "motion", "velocity",
                   motion(velocity=True, internal=True)),
        SwitchMode(arm, "MotionPool (joint position, JointImpedanceLaw)", "motion", "joint",
                   motion(external=True), hw.JointImpedanceLaw()),
        SwitchMode(arm, "CartesianMotionPool (pose)", "cartesian_motion", "pose", cart()),
        SwitchMode(arm, "CartesianMotionPool (twist)", "cartesian_motion", "twist", cart(True)),
        SwitchMode(arm, "CartesianMotionPool (pose, internal Cartesian)",
                   "cartesian_motion_external", "pose", cart(internal=True)),
        SwitchMode(arm, "CartesianMotionPool (twist, internal Cartesian)",
                   "cartesian_motion_external", "twist", cart(True, internal=True)),
        SwitchMode(arm, "CartesianMotionPool (pose, CartesianImpedanceLaw)",
                   "cartesian_motion_external", "pose", cart(external=True),
                   hw.CartesianImpedanceLaw()),
    ]


def switch(mode, child, ctl, d):
    """docs/rollout.md's switch: a running parent of mode's layout from child's world state."""
    set_world(mode.arm, d, child.world)
    mode.start(ctl, d)
    return mode.capture(ctl, d)


def switch_checks(robot):
    """Two different things, checked apart. A continuation stays in one layout: a child restored
    continues bitwise as the uninterrupted run. A switch is not a continuation: it initializes a
    control at the child's physical state, as a fresh standalone start() there, with none of the
    old control's history; and a child is never a parent of another layout."""
    arm = Arm(robot, drop=0.02)
    sec, cont_sec, plant_sec = "mode switch: new parent", "mode switch: continuation", \
        "mode switch: planted"
    world0 = JointImp(arm).parent(True)[0].world  # a parent in contact: the hand on the table
    modes = switch_modes(arm)
    scratch = mujoco.MjData(arm.model)  # the switch's data, reused throughout
    for m in modes:
        m.pool2 = m.pool(2)
        m.periods = SW_N // 10 if m.tick else SW_N
        d = mujoco.MjData(arm.model)
        set_world(arm, d, world0)
        ctl = m.control()
        m.start(ctl, d)
        m.parent = m.capture(ctl, d)
        names = ["hold", "push"] + (["finish"] if m.finishes else [])
        b = m.rollout(m.pool2, m.parent, m.commands(m.parent, names, m.periods))
        m.children = [(names[i], RS(int(b.status[i])).name.lower(), b.children[i])
                      for i in range(len(names))]
        got = {name: st for name, st, _ in m.children}
        want = {"hold": "complete", "push": "reflex", "finish": "finished"}
        check(sec, f"{robot}: {m.name}'s children from the contact parent",
              all(got[x] == want[x] or x == "push" and got[x] == "fault" for x in got),
              ", ".join(f"{x} {got[x]}" for x in names))
        # continuation, same layout: hold split at half its periods, the half's child restored by
        # the kernel and run on, equals the uninterrupted run, bitwise
        hold = m.commands(m.parent, ["hold"], m.periods)
        half = m.periods // 2
        head = m.rollout(m.pool2, m.parent, hold, np.array([half], np.int32))
        tail = (np.ascontiguousarray(hold[0][:, half:]),
                None if hold[1] is None else np.ascontiguousarray(hold[1][:, half:]), hold[2])
        rest = m.rollout(m.pool2, head.children[0], tail)
        ok = bool(rest.children[0] == b.children[0] and rest.status[0] == b.status[0]
                  and head.periods[0] + rest.periods[0] == b.periods[0])
        check(cont_sec, f"{robot}: {m.name}: hold split at {half} and continued from its child "
              "equals the uninterrupted run", ok)
        # a switch into the same mode is still not a continuation: start() at the hold child's
        # world gives a fresh start's parent, the same world, and none of the child's history
        child = m.children[0][2]
        new = switch(m, child, m.control(), scratch)
        d = mujoco.MjData(arm.model)
        set_world(arm, d, child.world)
        fresh = m.control()
        m.start(fresh, d)
        again = m.commands(child, ["hold"], SW_L // 10 if m.tick else SW_L)
        ok = bool(new == m.capture(fresh, d) and new.world.tobytes() == child.world.tobytes()
                  and not new == child
                  and not (m.rollout(m.pool2, new, again).children[0]
                           == m.rollout(m.pool2, child, again).children[0]))
        check(cont_sec, f"{robot}: {m.name}: restarted at its hold child's world, a fresh start's "
              "parent with the child's world, not a continuation: its blocks and its "
              "continuation differ from the child's", ok)
    plants = {"keeps the old control's state": 0, "skips start()": 0}
    switches = pairs = 0
    for a in modes:
        for b in modes:
            if a.layout == b.layout:
                continue
            ok, detail = True, []
            for cname, cstatus, child in a.children:
                L = SW_L // 10 if b.tick else SW_L
                cmds = b.commands(child, ["hold", "press" if b.tick else "push"], L)
                # refused before any worker is touched: the pool's next batch is checked below
                r_ok, msg = refused(lambda: b.rollout(b.pool2, child, cmds),
                                    f"a {a.layout} checkpoint", f"not a {b.layout}")
                new = switch(b, child, b.control(), scratch)
                d = mujoco.MjData(arm.model)
                set_world(arm, d, child.world)
                fresh = b.control()
                b.start(fresh, d)
                oracle = b.capture(fresh, d)
                p_ok = new == oracle and new.layout == b.layout
                # planted: the target control restored from its own hold child (its filter,
                # limiter, previous command and desired state after 300 periods), given the
                # world, not started
                d = mujoco.MjData(arm.model)
                old = b.control()
                b.restore(old, d, b.children[0][2])
                set_world(arm, d, child.world)
                plants["keeps the old control's state"] += not b.capture(old, d) == oracle
                # planted: start() skipped
                d = mujoco.MjData(arm.model)
                set_world(arm, d, child.world)
                plants["skips start()"] += not b.capture(b.control(), d) == oracle
                switches += 1
                cont = b.rollout(b.pool2, new, cmds)
                c_ok = True
                outs = []
                for i in range(2):
                    sc, n, st = b.standalone(new, cmds, i, L)
                    c_ok = c_ok and bool(same_child(cont.children[i], sc, st)
                                         and cont.periods[i] == n
                                         and cont.status[i] == st)
                    outs.append(RS(int(cont.status[i])).name.lower())
                ok = ok and r_ok and p_ok and c_ok
                detail.append(f"{cname} ({cstatus}): refused {r_ok}, parent {p_ok}, "
                              f"continuation {c_ok} ({'/'.join(outs)})")
                if not r_ok:
                    detail.append(msg)
            check(sec, f"{robot}: {a.name} -> {b.name}", ok, "; ".join(detail))
            pairs += 1
    check(sec, f"{robot}: every ordered pair of distinct layouts",
          pairs == 164 and len(modes) == 14,
          f"{pairs} pairs of {len(modes)} modes")
    for name, caught in plants.items():
        check(plant_sec, f"{robot}: a switch that {name} fails every switch",
              caught == switches, f"{caught} of {switches}")


def main():
    for robot in ("panda", "fr3"):
        arm, other = Arm(robot), Arm(robot, table_dx=0.01)
        raw = Torque(arm, mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0))
        pool = mj_franka.TorquePool(arm.panda, mj_franka.TorqueConfig(), 2)
        jpool = mj_franka.JointImpedancePool(arm.panda, 2)
        check("shape", f"{robot}: period, steps and trace columns are ImpedancePool's",
              all(p.period_s == 0.001 and p.steps_per_period == 1 and p.trace_columns ==
                  mj_franka.ImpedancePool(arm.panda, mj_franka.ImpedanceConfig(), 1).trace_columns
                  for p in (pool, jpool)) and pool.check_rate and pool.workers == 2)
        kernel_checks(arm, other, Torque(arm), raw)
        kernel_checks(arm, other, JointImp(arm), None)
        mot = mj_franka.MotionPool(arm.panda, mj_franka.MotionConfig(), 2)
        check("shape", f"{robot}: MotionPool's period, steps and trace columns are ImpedancePool's",
              mot.period_s == 0.001 and mot.steps_per_period == 1 and mot.workers == 2
              and mot.trace_columns == pool.trace_columns)
        # Under the internal Cartesian impedance controller a finger tilts toward the table: its
        # scenes have the table 2 cm below the end effector.
        low, low_other = Arm(robot, drop=0.02), Arm(robot, table_dx=0.01, drop=0.02)
        for label, velocity, cartesian in (("joint position", False, False),
                                           ("joint velocity", True, False),
                                           ("joint position, internal Cartesian", False, True),
                                           ("joint velocity, internal Cartesian", True, True)):
            a, o = (low, low_other) if cartesian else (arm, other)
            k = Mot(a, label, velocity, cartesian)
            kernel_checks(a, o, k, k.variant(raw=True))
        cpool = mj_franka.CartesianMotionPool(arm.panda, mj_franka.CartesianConfig(), 2)
        check("shape", f"{robot}: CartesianMotionPool's period, steps and trace columns are "
              "ImpedancePool's", cpool.period_s == 0.001 and cpool.steps_per_period == 1
              and cpool.workers == 2 and cpool.trace_columns == pool.trace_columns)
        for label, velocity, cartesian, elbow in (
                ("pose", False, False, False), ("pose with the elbow", False, False, True),
                ("twist", True, False, False), ("twist with the elbow", True, False, True),
                ("pose, internal Cartesian", False, True, False),
                ("twist, internal Cartesian", True, True, False)):
            # Every Cartesian kernel's scene has the table 2 cm below: a moving hand tilts.
            k = Cart(low, label, velocity, cartesian, elbow=elbow)
            kernel_checks(low, low_other, k, k.variant(raw=True))
        # With an external torque (#97): libfranka's joint impedance example law, one copy per
        # worker, and (CartesianMotionPool, free) CartesianImpedanceLaw.
        check("laws", f"{robot}: JointImpedanceLaw and CartesianImpedanceLaw declare no state",
              mj_franka.hardware.JointImpedanceLaw().state_size == 0
              and mj_franka.hardware.CartesianImpedanceLaw().state_size == 0)
        for label, velocity in (("joint position, JointImpedanceLaw", False),
                                ("joint velocity, JointImpedanceLaw", True)):
            k = MotLaw(arm, label, velocity)
            kernel_checks(arm, other, k, k.variant(raw=True))
        for label, velocity, elbow in (("pose, JointImpedanceLaw", False, False),
                                       ("twist with the elbow, JointImpedanceLaw", True, True)):
            k = CartLaw(low, label, velocity, elbow=elbow)
            kernel_checks(low, low_other, k, k.variant(raw=True))
        cartesian_law_checks(low)
        make_pool_refusals(arm)
        tick_and_impedance_make_pool(arm)
        tick_and_impedance_outcomes(arm)
        law_gains_make_pool(low)
        switch_checks(robot)

    REPORT["failures"] = FAILURES
    REPORT["mujoco"] = mujoco.__version__
    with open(sys.argv[1], "w") as f:
        json.dump(REPORT, f, indent=1, sort_keys=True)
        f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
