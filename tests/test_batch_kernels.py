"""TorquePool, JointImpedancePool, MotionPool and CartesianMotionPool (docs/rollout.md, "Every
command mode", #100), and every kernel's terminal record, ids and children (docs/outcomes.md, #101),
from an installed wheel, on the Panda and the FR3.

    python tests/test_batch_kernels.py <report.json> --terminate-module <dir>

<dir> holds examples/downstream's terminate_example module (examples/downstream/terminate.cpp),
built with CMake against the same installed mj_franka.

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
  trace groups (docs/outcomes.md, "Selective traces", #101) the contact batch and the filter-off
               batch again with every group the kernel has (desired: the motions only) and
               bodies= (hand and left_finger by name, link4 by id): t, q, ee, contact and load
               equal trace=True's columns, and dq (mjData's qvel), ee_rotation (the control's
               pose(data)), tau, command and desired the standalone control's, period by period,
               rows past the end NaN; each body (position, quaternion w x y z, linear then angular
               velocity, world frame) equals mj_kinematics, mj_comPos, mj_comVel and
               mj_objectVelocity on a fresh mjData with the state after the period, the terminal
               record's on the child and batch.start's on the parent; children, results, ids and
               the terminal record bitwise the same with every group, the defaults, bodies alone
               and no trace; the default groups as a list are trace=True bitwise, and a list in
               another order gives the fixed order; elapsed time is steps timesteps (the terminal
               time the parent's advanced by steps, the last row's t), zero-step faults included.
               Pool (new trace: every group but tau and desired) against the Controller run one
               tick at a time, and ImpedancePool (every group but desired) against
               CartesianImpedance, on the outcomes section's batches; Pool's reflex stops inside
               its last tick and adds only the steps it ran. Refused before any worker, naming the
               cause: an unknown group, an empty list, a group the kernel has not, the bodies
               group without bodies, an unknown body name, an id out of range; TypeError for a
               str trace or bodies, a non-str group, a bool or float body; series without a trace,
               of a group not traced (ValueError) or of a non-name (TypeError); the next batch
               equals a fresh pool's. The reference point, from rigid-body kinematics, not
               MuJoCo's velocity functions: a rotor on a vertical hinge (its body origin 0.11 m off
               the axis, its center of mass 0.25 m off the origin; a body added to the test scene)
               spun at 3 rad/s through a TorquePool batch with bodies=["rotor"]: every row's and
               the terminal record's and batch.start's position, quaternion and velocity are the
               body frame's, the linear velocity w axis x (origin - p_axis) and the angular w
               axis, to 1e-12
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
  laws         with an external torque: both native laws declare no state (state_size 0,
               state_id 0), so the parent and every child have no law block (Checkpoint.law
               empty, law_id 0; docs/outcomes.md, "Stateful native laws"); each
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
  terminate    (docs/outcomes.md, "Application termination", #101) on every kernel above, Pool
               and ImpedancePool: a callback that never stops (stop_in_region on a box no body
               reaches, which reads the post-integration pose every step), per step and per
               period, with and without the bodies group, leaves everything bitwise unchanged;
               one built for another model is refused before any worker. On both arms: a ball
               passing a gate (a contact detected without force, margin = gap) for 4 physics steps
               inside one Pool tick stops Pool with judge_step at the first of them, its child the
               state after that step (the standalone Controller through the embedding path), not
               branchable; checked only at each tick's end it is missed, bitwise; JointImpedancePool
               stops with judge at that period, and its child continues exactly. stop_in_region on
               MotionPool stops at the first period whose integrated pose is past a plane, one
               before mjData's stale xpos would. stop_near with radius 0 at the traced end
               effector of a period stops MotionPool at that period. A reflex and the callback at the same step (the
               downstream callback's step budget set to the reflex's step): the reflex's status,
               the callback's code in app_reason (Pool, inside a tick, and JointImpedancePool); one
               step earlier the callback stops. The downstream ForbiddenContact on Pool: distinct
               success, rejection and budget codes, unaffected siblings, each candidate as if
               alone, 1, 4 and 16 workers, permuted with ids (and without them the budget follows
               the id); on JointImpedancePool, rejection and success. Refused: an object that is
               no callback, a capsule of another name or version or without a callback, and the
               built-ins' bad arguments; an object with __mj_franka_terminate__ is accepted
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

import copy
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
RC = mj_franka.RolloutCause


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

GATE_X, BALL_SPEED, BALL_ENTRY = 0.2, 4.0, 0.0225  # the ball scene: m, m/s, s after home


class Arm:
    def __init__(self, robot, table_dx=0.0, drop=0.01, pendulum=False, ball=False):
        self.robot = robot
        self.ball = ball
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
        if pendulum:  # body_reference_point's rotor, behind the base, touching nothing
            rotor = spec.worldbody.add_body(name="rotor", pos=ROTOR_POS)
            rotor.add_joint(name="rotor", type=mujoco.mjtJoint.mjJNT_HINGE, pos=ROTOR_JOINT,
                            axis=ROTOR_AXIS)
            rotor.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.02], pos=ROTOR_COM,
                           contype=0, conaffinity=0, mass=0.5)
            for key in spec.keys:
                key.qpos = list(key.qpos) + [0.0]
        if ball:  # a free ball (gravity compensated) flying past a gate it only touches
            b = spec.worldbody.add_body(name="ball", pos=[0, 1, 0.5], gravcomp=1)
            b.add_freejoint(name="ball_free")
            b.add_geom(name="ball_geom", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.005, 0, 0],
                       mass=0.01, contype=8, conaffinity=8)
            # margin = gap: the contact is detected within 0.5 mm and applies no force
            spec.worldbody.add_geom(name="gate", type=mujoco.mjtGeom.mjGEOM_BOX,
                                    size=[0.001, 0.05, 0.05], pos=[GATE_X, 1, 0.5], contype=8,
                                    conaffinity=8, margin=0.0005, gap=0.0005)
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
        if self.ball:  # its contact begins BALL_ENTRY after home: 13 mm wide, 3.25 ms at 4 m/s
            a = self.model.jnt_qposadr[self.model.joint("ball_free").id]
            v = self.model.jnt_dofadr[self.model.joint("ball_free").id]
            d.qpos[a:a + 7] = [GATE_X - 0.0065 - BALL_SPEED * BALL_ENTRY, 1, 0.5, 1, 0, 0, 0]
            d.qvel[v] = BALL_SPEED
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


# A body on a hinge whose axis misses the body's origin, and whose center of mass is off both.
ROTOR_POS, ROTOR_JOINT, ROTOR_AXIS = [-0.6, 0.0, 0.5], [0.1, 0.05, 0.0], [0.0, 0.0, 1.0]
ROTOR_COM = [-0.2, 0.15, 0.03]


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


TERMINAL = ["time", "q", "dq", "ee", "load", "contact", "cause", "cause_index", "cause_value"]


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
                and s.message == "" and s.contact == arm.contact(d)
                and s.cause == RC.NONE and s.cause_index == -1 and s.cause_value == 0.0)


LIMIT_CAUSES = {RC.LIMIT_REFERENCE_VELOCITY, RC.LIMIT_REFERENCE_ACCELERATION,
                RC.LIMIT_REFERENCE_JERK, RC.LIMIT_TORQUE, RC.LIMIT_TORQUE_RATE,
                RC.LIMIT_MEASURED_VELOCITY}


def cause_ok(batch, i):
    """Candidate i's cause fields agree with its status (docs/api.md, "The terminal record"):
    none for complete and finished (index -1, value 0); application for judge and judge_step
    (index -1, value 0); for a reflex a load channel 0-12 past its threshold (|value| > 1); for a
    limit a LimitUse group, a joint and a use above 1; stop_force; and for a fault one of the
    fault causes. The planted scenarios (cause_checks, the raw faults) name which one."""
    st, r = RS(int(batch.status[i])), batch.terminal
    c, k, v = RC(int(r.cause[i])), int(r.cause_index[i]), float(r.cause_value[i])
    if st in (RS.COMPLETE, RS.FINISHED):
        return c == RC.NONE and k == -1 and v == 0.0
    if st in (RS.JUDGE, RS.JUDGE_STEP):
        return c == RC.APPLICATION and k == -1 and v == 0.0
    if st == RS.REFLEX:
        return c == RC.REFLEX and 0 <= k < 13 and abs(v) > 1.0
    if st == RS.LIMIT:
        return c in LIMIT_CAUSES and 0 <= k < 7 and v > 1.0
    if st == RS.STOP_FORCE:
        return c == RC.STOP_FORCE
    return c.name.startswith("FAULT_")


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
                and bool(r.message[i]) == (batch.status[i] == RS.FAULT) and cause_ok(batch, i))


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


# ---------------- selective traces and bodies (docs/outcomes.md, "Selective traces", #101) ------

GROUPS = ["t", "q", "dq", "ee", "ee_rotation", "contact", "load", "tau", "command", "desired",
          "bodies"]
DEFAULT = ["t", "q", "ee", "contact", "load"]
# The default trace's groups, as the columns of the 25 (t, q, x y z, contact, load).
DEFAULT_COLUMNS = {"t": slice(0, 1), "q": slice(1, 8), "ee": slice(8, 11),
                   "contact": slice(11, 12), "load": slice(12, 25)}


def observed(arm):
    """The bodies a batch observes: the hand and a finger by name, link4 by id."""
    return ["hand", "left_finger", arm.model.body("link4").id]


def body_ids(arm):
    return [b if isinstance(b, int) else arm.model.body(b).id for b in observed(arm)]


def body_values(m, d, ids):
    """The bodies' oracle at d's state: mj_kinematics, mj_comPos and mj_comVel on a fresh mjData
    holding d's qpos, qvel and mocap, then each body's world position, quaternion, and
    mj_objectVelocity's world-frame velocity as linear then angular (k x 13)."""
    k = mujoco.MjData(m)
    k.qpos[:], k.qvel[:] = d.qpos, d.qvel
    k.mocap_pos[:], k.mocap_quat[:] = d.mocap_pos, d.mocap_quat
    mujoco.mj_kinematics(m, k)
    mujoco.mj_comPos(m, k)
    mujoco.mj_comVel(m, k)
    out = np.zeros((len(ids), 13))
    for j, b in enumerate(ids):
        v = np.zeros(6)
        mujoco.mj_objectVelocity(m, k, mujoco.mjtObj.mjOBJ_XBODY, b, v, 0)
        out[j] = [*k.xpos[b], *k.xquat[b], *v[3:], *v[:3]]
    return out


def kernel_groups(kernel):
    """The groups the kernel traces: every one but desired, which only the motions have."""
    return [g for g in GROUPS if g != "desired" or isinstance(kernel, (Mot, Cart))]


def group_rows(kernel, parent, cmd, n):
    """The standalone control from parent through cmd's first n periods, as the trace groups the
    default trace does not hold: dq (mjData's qvel), ee_rotation (pose(data)'s, row-major), tau,
    command (the period's input as given), desired, and the bodies (body_values) after each
    period. Returns them (each periods x width) and the control and data at the end."""
    arm = kernel.arm
    ids = body_ids(arm)
    d, ctl = mujoco.MjData(arm.model), kernel.control()
    ctl.restore(d, parent)
    rows = {g: [] for g in ("dq", "ee_rotation", "tau", "command", "desired", "bodies")}
    for k in range(n):
        if ctl.status != mj_franka.MotionStatus.RUNNING:
            break
        desired = []
        if isinstance(kernel, Cart):
            e = None if cmd[1] is None else cmd[1][k]
            r, _ = kernel.period(ctl, d, cmd[0][k], e, bool(cmd[2]) and k == n - 1,
                                 kernel.law_target(cmd, k))
            tau, command = r["tau"][0], cmd[0][k].reshape(-1)
            desired = np.r_[r["O_T_EE_c"][0].reshape(-1), r["O_dP_EE_c"][0], r["O_ddP_EE_c"][0]]
        elif isinstance(kernel, Mot):
            s = kernel.advance(ctl, d, cmd, k, bool(cmd[1]) and k == n - 1)
            tau, command, desired = s.tau, cmd[0][k], np.r_[s.q_d, s.dq_d, s.ddq_d]
        elif isinstance(kernel, Torque):
            s = kernel.step(ctl, d, cmd, k, n)
            tau, command = s.applied, cmd[k]
        else:
            s = kernel.step(ctl, d, cmd, k, n)
            tau, command = s.tau, np.r_[cmd[0][k], cmd[1][k]]
        rows["dq"].append(d.qvel[:7].copy())
        rows["ee_rotation"].append(ctl.pose(d)[:3, :3].reshape(-1))
        rows["tau"].append(np.array(tau))
        rows["command"].append(np.array(command))
        rows["desired"].append(np.array(desired))
        rows["bodies"].append(body_values(arm.model, d, ids).reshape(-1))
    return {g: np.array(v).reshape(len(v), -1) for g, v in rows.items()}, ctl, d


def same_physics(a, b):
    """a and b agree bitwise in everything but the trace: results, children, ids, terminal
    record and start."""
    n = len(a)
    fields = ["status", "reason", "periods", "steps", "stop_step", "ids"]
    return bool(len(b) == n and all(np.array_equal(getattr(a, f), getattr(b, f)) for f in fields)
                and all(a.children[i] == b.children[i] for i in range(n))
                and all(np.array_equal(getattr(a.terminal, f), getattr(b.terminal, f))
                        for f in TERMINAL) and a.terminal.message == b.terminal.message
                and all(np.array_equal(getattr(a.start, f), getattr(b.start, f))
                        for f in TERMINAL))


def bitwise(a, b):
    return a is not None and b is not None and a.shape == b.shape and a.tobytes() == b.tobytes()


def bodies_equal(rec, i, values):
    """Record rec's body block (candidate i, or batch.start's with i None) equals values (k x 13)."""
    pos, quat, vel = ((x if i is None else x[i]) for x in (rec.bodies.pos, rec.bodies.quat,
                                                          rec.bodies.vel))
    return bool(np.array_equal(pos, values[:, :3]) and np.array_equal(quat, values[:, 3:7])
                and np.array_equal(vel, values[:, 7:]))


def layout_ok(batch, groups, nbodies):
    """The batch's groups are the fixed order's, contiguous, and its columns name each column."""
    order = [g for g in GROUPS if g in groups]
    at, ok = 0, list(batch.groups) == order
    for g in order:
        off, w = batch.groups[g]
        ok = ok and off == at and batch.series(g).shape == batch.trace.shape[:2] + (w,)
        at += w
    if "bodies" in order:
        ok = ok and batch.groups["bodies"][1] == 13 * nbodies
    return bool(ok and at == batch.trace.shape[2] == len(batch.trace_columns))


def elapsed_ok(batch, parent, dt):
    """Elapsed time is steps timesteps (docs/outcomes.md, "Timestamps and elapsed time"): the
    terminal time is the parent's advanced by steps, and the last valid row's t is it."""
    ok = True
    for i in range(len(batch)):
        n = int(batch.periods[i])
        t = batch.terminal.time[i]
        ok = ok and t == advanced(parent, int(batch.steps[i]), dt)
        if n:
            ok = ok and batch.series("t")[i, n - 1, 0] == t
    return bool(ok and batch.start.time == parent.world[0])


def trace_group_checks(kernel, pool, parent, cmd, base, label):
    """For one batch (base, trace=True, already the standalone's): every group the kernel has,
    with bodies, against the standalone control; physics unchanged with the trace on or off;
    the default groups as a list are trace=True bitwise; the bodies of the terminal record and
    of batch.start against body_values on the child and the parent."""
    arm = kernel.arm
    sec = f"{arm.robot} {kernel.name}"
    m, dt = arm.model, arm.model.opt.timestep
    have = kernel_groups(kernel)
    b = kernel.rollout(pool, parent, cmd, trace=have, bodies=observed(arm))
    rev = kernel.rollout(pool, parent, cmd, trace=list(reversed(have)), bodies=observed(arm))
    off = kernel.rollout(pool, parent, cmd, trace=False, bodies=observed(arm))
    dflt = kernel.rollout(pool, parent, cmd, trace=DEFAULT)
    plain = kernel.rollout(pool, parent, cmd, trace=False)
    ok = (same_physics(b, base) and same_physics(off, base) and same_physics(dflt, base)
          and same_physics(plain, base) and off.trace is None and off.trace_columns is None
          and plain.terminal.bodies is None and plain.start.bodies is None)
    check("trace groups", f"{sec} ({label}): physics bitwise the same with every group and "
          "bodies, with the default groups, with bodies alone and with no trace", ok)
    ok = (bitwise(dflt.trace, base.trace) and bitwise(dflt.valid, base.valid)
          and dflt.trace_columns == base.trace_columns == pool.trace_columns
          and list(base.groups) == DEFAULT and bitwise(rev.trace, b.trace))
    check("trace groups", f"{sec} ({label}): the default groups as a list are trace=True "
          "bitwise; a list in another order gives the fixed order", ok)
    ok = layout_ok(b, have, len(observed(arm))) and bitwise(b.valid, base.valid)
    ids = body_ids(arm)
    for i in range(len(b)):
        n = int(b.periods[i])
        rows, ctl, d = group_rows(kernel, parent, kernel.take(cmd, i), n)
        ok = ok and all(rows[g].shape[0] == n for g in rows)
        for g in have:
            s = b.series(g)[i]
            want = base.trace[i, :n, DEFAULT_COLUMNS[g]] if g in DEFAULT_COLUMNS else rows[g]
            ok = ok and np.array_equal(s[:n], want) and np.isnan(s[n:]).all()
        dc, cc = mujoco.MjData(m), kernel.control()
        cc.restore(dc, b.children[i])
        child = body_values(m, dc, ids)
        ok = ok and bodies_equal(b.terminal, i, child) and bodies_equal(off.terminal, i, child)
        ok = ok and np.array_equal(b.terminal.bodies.ids, ids)
        if n:
            ok = ok and np.array_equal(b.series("bodies")[i, n - 1].reshape(-1, 13), child)
    dp, cp = mujoco.MjData(m), kernel.control()
    cp.restore(dp, parent)
    ok = ok and bodies_equal(b.start, None, body_values(m, dp, ids))
    ok = ok and bodies_equal(off.start, None, body_values(m, dp, ids))
    check("trace groups", f"{sec} ({label}): every group ({', '.join(have)}) equals the "
          "standalone control's; the bodies, the terminal record's and batch.start's equal "
          "mj_kinematics on the state", ok, f"trace {digest(b.trace)}, bodies "
          f"{digest(b.terminal.bodies.pos, b.terminal.bodies.quat, b.terminal.bodies.vel)}")
    check("trace groups", f"{sec} ({label}): elapsed time is steps timesteps",
          elapsed_ok(b, parent, dt), ", ".join(f"{int(p)}/{int(s)}"
                                             for p, s in zip(b.periods, b.steps)))
    return b


def planted_fault(kernel):
    """The check the raw candidates' planted jump fails (the commands() above), on joint 2 (index
    1) or the translation (axis 0), and the checked value it gives: a torque's 2 N m in 1 ms (fault
    only: early's first torque also holds its 1.5 rad step's PD torque), a
    position's 0.01 rad in 1 ms, a velocity's 1 rad/s in 1 ms; a pose's 5 mm in 1 ms, a twist's
    0.2 m/s in 1 ms."""
    if isinstance(kernel, Torque):
        return RC.FAULT_TORQUE_RATE, 1, 2.0 / 0.001
    if isinstance(kernel, Cart):
        return ((RC.FAULT_CARTESIAN_ACCELERATION, 0, 0.2 / 0.001) if kernel.velocity
                else (RC.FAULT_CARTESIAN_VELOCITY, 0, 0.005 / 0.001))
    return ((RC.FAULT_JOINT_ACCELERATION, 1, 1.0 / 0.001) if kernel.velocity
            else (RC.FAULT_JOINT_VELOCITY, 1, 0.01 / 0.001))


def finished_while_moving_ok(b, i):
    r = b.terminal
    return bool(r.cause[i] == RC.FAULT_FINISHED_WHILE_MOVING and r.cause_index[i] == -1
                and r.cause_value[i] == 0.0)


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
    trace_group_checks(kernel, pool4, parent=con_p, cmd=cmd_c, base=bc, label="contact")
    if raw:
        trace_group_checks(raw, raw_pool, parent=raw_p, cmd=cmd_r, base=br,
                           label="filter and limiter off")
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
        # cause: the planted jump's check, joint (or axis) and size (docs/api.md), at either period
        want, index, size = planted_fault(kernel)
        r = br.terminal
        # TorquePool's early also carries the PD torque of its 1.5 rad step: only past the limit
        sized = (fault,) if isinstance(kernel, Torque) else (fault, early)
        ok = all(RC(int(r.cause[i])) == want and r.cause_index[i] == index
                 and (abs(r.cause_value[i] - size) < 0.1 * size if i in sized
                      else r.cause_value[i] > arm.panda.config.max_torque_rate)
                 for i in (fault, early))
        check("cause", f"{sec}: fault and early name the planted check, {want.name} on "
              f"{'axis' if isinstance(kernel, Cart) else 'joint'} {index}, about {size:g}", ok,
              ", ".join(f"{RC(int(r.cause[i])).name} {int(r.cause_index[i])} "
                        f"{float(r.cause_value[i]):.6g}" for i in (fault, early)))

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
    check("terminate", f"{sec}: a never-stopping callback, per step and per period, leaves the "
          "batch bitwise unchanged",
          never_stops_ok(arm, lambda **kw: kernel.rollout(pool4, con_p, cmd_c, **kw), bc))
    ok, msg = other_model_refused(other, lambda **kw: kernel.rollout(pool4, con_p, cmd_c, **kw),
                                  lambda: kernel.rollout(pool4, con_p, cmd_c), bc)
    check("terminate", f"{sec}: a callback built for another model is refused", ok, msg)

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
    roll = lambda **kw: pool.rollout(parent, targets, periods, **kw)  # noqa: E731
    base = roll(trace=True)
    check("terminate", f"{sec} Pool: a never-stopping callback, per step and per period, leaves "
          "the batch bitwise unchanged", never_stops_ok(arm, lambda **kw: roll(**{"trace": True, **kw}),
                                                       base))
    ok, msg = other_model_refused(Arm(arm.robot, table_dx=0.01), roll, lambda: roll(trace=True),
                                  base)
    check("terminate", f"{sec} Pool: a callback built for another model is refused", ok, msg)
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
    iroll = lambda **kw: ipool.rollout(cp, slides(pose, moves), **{"trace": True, **kw})  # noqa
    ibase = iroll()
    check("terminate", f"{sec} ImpedancePool: a never-stopping callback, per step and per period, "
          "leaves the batch bitwise unchanged", never_stops_ok(arm, iroll, ibase))
    ok, msg = other_model_refused(Arm(arm.robot, table_dx=0.01), iroll, iroll, ibase)
    check("terminate", f"{sec} ImpedancePool: a callback built for another model is refused", ok,
          msg)
    check("outcomes", f"{sec} ImpedancePool: each record is its child's state and its trace's "
          "last row (free, contact, reflex, stop_force)", ok, ", ".join(statuses))


def tick_rows(arm, parent, targets, n, ids):
    """The standalone Controller restored from parent and run one tick at a time on targets' first
    n, until it stops: each tick's groups (t, q, dq, ee, ee_rotation, contact, load, command,
    bodies) after the tick, and the data at the end."""
    d, ctl = mujoco.MjData(arm.model), mj_franka.Controller(arm.panda)
    parent.restore(arm.panda, d, ctl)
    rows = []
    for k in range(n):
        r = ctl.run(d, targets[k:k + 1])
        P = ctl.pose(d)
        rows.append({"t": [d.time], "q": d.qpos[:7].copy(), "dq": d.qvel[:7].copy(),
                     "ee": P[:3, 3], "ee_rotation": P[:3, :3].reshape(-1),
                     "contact": [1.0 if arm.contact(d) else 0.0],
                     "load": np.array(ctl.last_tick.load), "command": targets[k],
                     "bodies": body_values(arm.model, d, ids).reshape(-1)})
        if r.stop != mj_franka.Stop.NONE:
            break
    return rows, d


def impedance_rows(arm, config, parent, targets, n, ids):
    """The standalone CartesianImpedance restored from parent and stepped on targets' first n,
    while it runs: each period's groups, and the data at the end."""
    d, ci = mujoco.MjData(arm.model), mj_franka.CartesianImpedance(arm.panda, config)
    ci.restore(d, parent)
    rows = []
    for k in range(n):
        if ci.status != mj_franka.MotionStatus.RUNNING:
            break
        s = ci.step(d, targets[k])
        P = ci.pose(d)
        rows.append({"t": [s.torque.time], "q": np.array(s.torque.q), "dq": d.qvel[:7].copy(),
                     "ee": P[:3, 3], "ee_rotation": P[:3, :3].reshape(-1),
                     "contact": [1.0 if arm.contact(d) else 0.0],
                     "load": np.array(s.torque.load), "tau": np.array(s.torque.applied),
                     "command": targets[k].reshape(-1),
                     "bodies": body_values(arm.model, d, ids).reshape(-1)})
    return rows, d


def rows_ok(batch, i, rows, groups, child_d, ids, m):
    n = int(batch.periods[i])
    ok = len(rows) == n
    for g in groups:
        s = batch.series(g)[i]
        want = np.array([r[g] for r in rows], dtype=float).reshape(n, s.shape[1])
        ok = ok and np.array_equal(s[:n], want) and np.isnan(s[n:]).all()
    child = body_values(m, child_d, ids)
    ok = ok and bodies_equal(batch.terminal, i, child)
    if n:
        ok = ok and np.array_equal(batch.series("bodies")[i, n - 1].reshape(-1, 13), child)
    return bool(ok)


def tick_and_impedance_groups(arm):
    """Pool's trace (new) and ImpedancePool's groups (docs/outcomes.md, "Selective traces"), on
    the outcomes section's batches: every group each has, with bodies, equals the standalone
    control run one tick (or period) at a time; Pool's trace=True has the 25 default columns
    (pool.trace_columns); traces on or off leave physics bitwise unchanged; the bodies of the
    terminal record and of batch.start equal mj_kinematics on the child and the parent. Pool's
    reflex stops inside its last tick: its elapsed time is its steps (not a multiple of the
    tick's 10), and its last row's t the terminal time."""
    sec, m, dt = arm.robot, arm.model, arm.model.opt.timestep
    ids, names = body_ids(arm), observed(arm)
    parent, q = tick_parent(arm)
    targets = presses(q, [0.0, 0.006, 0.02, 0.12, 0.0])
    periods = np.array([60, 60, 60, 60, 0], np.int32)
    pool = mj_franka.Pool(arm.panda, 4)
    have = [g for g in GROUPS if g not in ("tau", "desired")]
    base = pool.rollout(parent, targets, periods)
    b = pool.rollout(parent, targets, periods, trace=have, bodies=names)
    dflt = pool.rollout(parent, targets, periods, trace=True)
    off = pool.rollout(parent, targets, periods, bodies=names)
    ok = (same_physics(b, base) and same_physics(dflt, base) and same_physics(off, base)
          and base.trace is None and base.terminal.bodies is None
          and dflt.trace_columns == pool.trace_columns and len(pool.trace_columns) == 25
          and list(dflt.groups) == DEFAULT and layout_ok(b, have, len(ids))
          and all(bitwise(dflt.series(g), b.series(g)) for g in DEFAULT))
    for i in range(len(periods)):
        rows, d = tick_rows(arm, parent, targets[i], int(periods[i]), ids)
        if periods[i] == 0:
            d, c = mujoco.MjData(m), mj_franka.Controller(arm.panda)
            parent.restore(arm.panda, d, c)
        ok = ok and rows_ok(b, i, rows, have, d, ids, m) and bodies_equal(off.terminal, i,
                                                                         body_values(m, d, ids))
    d, c = mujoco.MjData(m), mj_franka.Controller(arm.panda)
    parent.restore(arm.panda, d, c)
    ok = ok and bodies_equal(b.start, None, body_values(m, d, ids))
    reflex = 2
    partial = bool(b.status[reflex] == RS.REFLEX and b.steps[reflex] % 10 != 0
                   and b.steps[reflex] == 10 * (b.periods[reflex] - 1) + b.stop_step[reflex])
    check("trace groups", f"{sec} Pool: every group ({', '.join(have)}) equals the standalone "
          "Controller's tick by tick; trace=True is the 25 defaults; physics unchanged; bodies "
          "equal mj_kinematics on the child and the parent", ok,
          f"trace {digest(b.trace)}, bodies {digest(b.terminal.bodies.pos, b.terminal.bodies.vel)}")
    check("trace groups", f"{sec} Pool: the reflex's partial tick adds its steps only; elapsed "
          "time is steps timesteps", partial and elapsed_ok(b, parent, dt),
          f"reflex {int(b.periods[reflex])} ticks, {int(b.steps[reflex])} steps, stop_step "
          f"{int(b.stop_step[reflex])}")
    config = mj_franka.ImpedanceConfig()
    cp, pose, _ = impedance_parent(arm, mj_franka.CartesianImpedance(arm.panda, config))
    moves = slides(pose, [(0, 0, 0), (0.01, 0, 0), (0, 0, -0.15)])
    ipool = mj_franka.ImpedancePool(arm.panda, config, 4)
    have = [g for g in GROUPS if g != "desired"]
    base = ipool.rollout(cp, moves, trace=True)
    b = ipool.rollout(cp, moves, trace=have, bodies=names)
    dflt = ipool.rollout(cp, moves, trace=DEFAULT)
    off = ipool.rollout(cp, moves, bodies=names)
    ok = (same_physics(b, base) and same_physics(dflt, base) and same_physics(off, base)
          and bitwise(dflt.trace, base.trace) and base.trace_columns == ipool.trace_columns
          and layout_ok(b, have, len(ids)))
    for i in range(len(moves)):
        rows, d = impedance_rows(arm, config, cp, moves[i], int(b.periods[i]), ids)
        ok = ok and rows_ok(b, i, rows, have, d, ids, m)
    d, ci = mujoco.MjData(m), mj_franka.CartesianImpedance(arm.panda, config)
    ci.restore(d, cp)
    ok = ok and bodies_equal(b.start, None, body_values(m, d, ids))
    check("trace groups", f"{sec} ImpedancePool: every group ({', '.join(have)}) equals the "
          "standalone CartesianImpedance's; the defaults as a list are trace=True bitwise; "
          "physics unchanged; bodies equal mj_kinematics on the child and the parent",
          ok and elapsed_ok(b, cp, dt), f"trace {digest(b.trace)}, "
          f"{', '.join(RS(int(s)).name.lower() for s in b.status)}")


def body_reference_point(robot):
    """The bodies' reference point (docs/outcomes.md, PR 3's amendment 6), from rigid-body
    kinematics rather than MuJoCo's velocity functions: a rotor on a vertical hinge through
    p_axis (the body's origin is 0.11 m off the axis, its center of mass 0.25 m off the origin)
    spins at 3 rad/s through a TorquePool batch with bodies=["rotor"]. After each period, from
    the standalone control's hinge angle theta and rate w: the position is p_axis + R(theta)
    (origin - p_axis), the quaternion (cos theta/2, 0, 0, sin theta/2), the angular velocity w
    times the axis, and the linear velocity at the body's origin w axis x (p - p_axis), all to
    1e-12; the terminal record's bodies are the child's the same way."""
    arm = Arm(robot, pendulum=True)
    m = arm.model
    j = m.joint("rotor")
    qa, va = m.jnt_qposadr[j.id], m.jnt_dofadr[j.id]
    axis = np.array(ROTOR_AXIS)
    origin0 = np.array(ROTOR_POS)
    p_axis = origin0 + np.array(ROTOR_JOINT)
    kernel = Torque(arm)
    d = arm.home()
    ctl = kernel.control()
    ctl.start(d)
    d.qvel[va] = 3.0
    zero = np.zeros(7)
    for _ in range(20):
        ctl.step(d, zero)
    parent = ctl.capture(d)
    cmd = np.zeros((2, 200, 7))
    b = kernel.pool(2).rollout(parent, cmd, np.array([200, 0], np.int32),
                               trace=["t", "bodies"], bodies=["rotor"])

    def expected(theta, w):
        c, s_ = np.cos(theta), np.sin(theta)
        R = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        p = p_axis + R @ (origin0 - p_axis)
        return np.r_[p, np.cos(theta / 2), 0, 0, np.sin(theta / 2), w * np.cross(axis, p - p_axis),
                     w * axis]

    dd, cc = mujoco.MjData(m), kernel.control()
    cc.restore(dd, parent)
    rows = []
    for k in range(200):
        cc.step(dd, zero)
        rows.append(expected(dd.qpos[qa], dd.qvel[va]))
    rows = np.array(rows)
    got = b.series("bodies")[0]
    tol = 1e-12
    ok = bool(np.abs(got - rows).max() < tol and np.abs(rows[:, 7:10]).max() > 0.3)
    for i, cp in ((0, b.children[0]), (1, parent)):
        dc, c2 = mujoco.MjData(m), kernel.control()
        c2.restore(dc, cp)
        want = expected(dc.qpos[qa], dc.qvel[va])
        rec = np.r_[b.terminal.bodies.pos[i, 0], b.terminal.bodies.quat[i, 0],
                    b.terminal.bodies.vel[i, 0]]
        ok = ok and bool(np.abs(rec - want).max() < tol)
    start = np.r_[b.start.bodies.pos[0], b.start.bodies.quat[0], b.start.bodies.vel[0]]
    dc, c2 = mujoco.MjData(m), kernel.control()
    c2.restore(dc, parent)
    ok = ok and bool(np.abs(start - expected(dc.qpos[qa], dc.qvel[va])).max() < tol)
    check("trace groups", f"{robot}: a body's position, orientation and velocity are its frame's: "
          "the linear velocity at its origin and the angular velocity of its hinge, from "
          "rigid-body kinematics (bodies group, terminal record and start)", ok,
          "within 1e-12")


def trace_refusals(arm):
    """trace= and bodies= refused before any worker is touched, naming the cause (ValueError, or
    TypeError for a wrong kind of argument), on TorquePool and Pool; then batch.series refused on
    a batch without a trace, for a group it lacks and for a non-name; then the next batch equals
    a fresh pool's bitwise."""
    kernel = Torque(arm)
    parent, qt = kernel.parent(False)
    cmd = kernel.commands(parent, qt, ["free"])
    pool = kernel.pool(2)
    tp, tq = tick_parent(arm)
    tt = presses(tq, [0.006])
    tick = mj_franka.Pool(arm.panda, 2)
    roll = lambda **kw: pool.rollout(parent, cmd, **kw)  # noqa: E731
    cases = [
        ("an unknown group", lambda: roll(trace=["t", "pose"]), ("unknown trace group 'pose'",)),
        ("an empty list", lambda: roll(trace=[]), ("names no group",)),
        ("a group the kernel has not (TorquePool's desired)", lambda: roll(trace=["desired"]),
         ("TorquePool's trace has no desired group",)),
        ("Pool's tau", lambda: tick.rollout(tp, tt, trace=["t", "tau"]),
         ("Pool's trace has no tau group",)),
        ("Pool's desired", lambda: tick.rollout(tp, tt, trace=["desired"]),
         ("Pool's trace has no desired group",)),
        ("the bodies group without bodies", lambda: roll(trace=["bodies"]),
         ("the bodies group needs bodies",)),
        ("an unknown body", lambda: roll(bodies=["hand", "tee0"]), ("no body named 'tee0'",)),
        ("Pool: an unknown body", lambda: tick.rollout(tp, tt, bodies=["tee0"]),
         ("no body named 'tee0'",)),
        ("a body id out of range", lambda: roll(bodies=[arm.model.nbody]),
         (f"body {arm.model.nbody} is not a body of the model",)),
        ("a negative body id", lambda: roll(bodies=[-1]), ("body -1 is not a body",)),
    ]
    type_cases = [
        ("trace a str", lambda: roll(trace="ee"), ("trace must be a bool or a list",)),
        ("a group not a str", lambda: roll(trace=["t", 3]), ("groups must be names",)),
        ("bodies a str", lambda: roll(bodies="hand"), ("bodies must be a list",)),
        ("a body a bool", lambda: roll(bodies=[True]), ("body names (str) or ids (int)",)),
        ("a body a float", lambda: roll(bodies=[1.0]), ("body names (str) or ids (int)",)),
    ]
    ok, msgs = True, []
    for what, call, needles in cases:
        good, msg = refused(call, *needles)
        ok = ok and good
        msgs.append(f"{what}: {msg}")
    for what, call, needles in type_cases:
        good, msg = refused(call, *needles, kind=TypeError)
        ok = ok and good
        msgs.append(f"{what}: {msg}")
    b = roll(trace=["ee"])
    for what, call, needles, kind in (
            ("series without a trace", lambda: roll().series("ee"), ("has no trace",), ValueError),
            ("series of a group not traced", lambda: b.series("load"), ("has no 'load' group",),
             ValueError),
            ("series of a non-name", lambda: b.series(0), ("group must be a group name",),
             TypeError)):
        good, msg = refused(call, *needles, kind=kind)
        ok = ok and good
        msgs.append(f"{what}: {msg}")
    after = roll(trace=["ee", "load"], bodies=observed(arm))
    fresh = kernel.pool(2).rollout(parent, cmd, trace=["ee", "load"], bodies=observed(arm))
    ok = ok and same_physics(after, fresh) and bitwise(after.trace, fresh.trace)
    ok = ok and bitwise(after.terminal.bodies.vel, fresh.terminal.bodies.vel)
    after = tick.rollout(tp, tt, trace=True, bodies=observed(arm))
    fresh = mj_franka.Pool(arm.panda, 2).rollout(tp, tt, trace=True, bodies=observed(arm))
    ok = ok and same_physics(after, fresh) and bitwise(after.trace, fresh.trace)
    check("trace groups", f"{arm.robot}: trace= and bodies= refusals, before any worker; series "
          "refusals; the next batch is a fresh pool's", ok, "; ".join(msgs))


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
    check("cause", f"{sec}: changing with finish, while moving: FAULT_FINISHED_WHILE_MOVING, "
          "index -1, value 0", finished_while_moving_ok(b, names.index("changing")),
          f"{RC(int(b.terminal.cause[1])).name} {int(b.terminal.cause_index[1])}")
    check("laws", f"{sec}: the law declares no state (state_size 0)", kernel.law.state_size == 0,
          str(kernel.law.state_size))
    blocks = [free_p] + [c for c in b.children]
    check("laws", f"{sec}: no law block in the parent or any child (law empty, law_id 0)",
          all(c.law.shape == (0,) and c.law_id == 0 for c in blocks),
          str(sorted({(c.law.shape, c.law_id) for c in blocks})))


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
    check("cause", f"{sec}: changing with finish, while moving: FAULT_FINISHED_WHILE_MOVING, "
          "index -1, value 0", finished_while_moving_ok(b, names.index("changing")),
          f"{RC(int(b.terminal.cause[1])).name} {int(b.terminal.cause_index[1])}")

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
    check("cause", f"{sec}: changing with finish, while moving: FAULT_FINISHED_WHILE_MOVING, "
          "index -1, value 0", finished_while_moving_ok(b, names.index("changing")),
          f"{RC(int(b.terminal.cause[1])).name} {int(b.terminal.cause_index[1])}")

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


# ---------------- the terminal record's cause (docs/api.md, "The terminal record", #101) -------


def planted(arm, **config):
    """arm with its Panda built from a configuration with config's fields replaced."""
    c = mj_franka.models.config(arm.robot)
    for k, v in config.items():
        setattr(c, k, v)
    a = copy.copy(arm)
    a.panda = mj_franka.Panda(arm.model, c)
    return a


def reflex_planted(arm, channel):
    """Thresholds out of reach (1e9) on every load channel but channel, which keeps the default
    20: only that channel can stop the robot."""
    th = np.full(13, 1e9)
    th[channel] = 20.0
    return planted(arm, reflex_thresholds=th, limits=False)


def cause_reflex_ok(b, i, channel):
    r = b.terminal
    return bool(b.status[i] == RS.REFLEX and r.cause[i] == RC.REFLEX
                and r.cause_index[i] == channel and abs(r.cause_value[i]) > 1.0
                and r.cause_value[i] == r.load[i, channel] / 20.0)


def cause_checks(arm):
    """The cause fields against planted scenarios whose answer is known in advance:
    - a reflex on one channel: Pool pressing 12 cm into the table and JointImpedancePool's reflex
      press, with every other channel's threshold out of reach, report that channel and its
      load / threshold;
    - a limit on one joint: Pool with joint 5's jerk limit 100 rad/s^3 and a 1 mrad step of joint
      5's target, reference jerk 1000 rad/s^3, reports LIMIT_REFERENCE_JERK on joint 5 (index 4)
      with use 10;
    - stop_force: ImpedancePool's 3 cm press with stop_force 5 N reports the force's norm, above
      5 N;
    - Pool's default scenarios (free, contact, reflex, limit, zero periods) agree with their
      statuses (cause_ok)."""
    sec = arm.robot
    for channel in (9, 1, 3):
        a = reflex_planted(arm, channel)
        parent, q = tick_parent(a)
        b = mj_franka.Pool(a.panda, 4).rollout(parent, presses(q, [0.12]),
                                               np.array([60], np.int32))
        check("cause", f"{sec} Pool: a reflex only channel {channel} can trip reports channel "
              f"{channel} and its load / threshold", cause_reflex_ok(b, 0, channel),
              f"{RS(int(b.status[0])).name.lower()}, {RC(int(b.terminal.cause[0])).name} "
              f"{int(b.terminal.cause_index[0])} {float(b.terminal.cause_value[0]):.6g}")
    a = reflex_planted(arm, 1)
    kernel = JointImp(a)
    jparent, jqt = kernel.parent(True)
    b = kernel.rollout(kernel.pool(4), jparent, kernel.commands(jparent, jqt, ["reflex"]))
    check("cause", f"{sec} JointImpedancePool: a reflex only channel 1 can trip reports channel 1",
          cause_reflex_ok(b, 0, 1),
          f"{RS(int(b.status[0])).name.lower()}, {RC(int(b.terminal.cause[0])).name} "
          f"{int(b.terminal.cause_index[0])} {float(b.terminal.cause_value[0]):.6g}")
    jerk = np.array(mj_franka.models.config(arm.robot).max_jerk)
    jerk[4] = 100.0
    a = planted(arm, max_jerk=jerk)
    parent, q = tick_parent(a)
    targets = np.repeat(q[None, None], 1, 0).repeat(10, 1)
    targets[0, :, 4] += 0.001
    b = mj_franka.Pool(a.panda, 4).rollout(parent, targets, np.array([10], np.int32))
    r = b.terminal
    ok = bool(b.status[0] == RS.LIMIT and b.periods[0] == 1
              and r.cause[0] == RC.LIMIT_REFERENCE_JERK and r.cause_index[0] == 4
              and abs(r.cause_value[0] - 10.0) < 1e-6)
    check("cause", f"{sec} Pool: joint 5's planted jerk limit reports LIMIT_REFERENCE_JERK on "
          "joint index 4 with use 10", ok,
          f"{RS(int(b.status[0])).name.lower()} at {int(b.periods[0])}, "
          f"{RC(int(r.cause[0])).name} {int(r.cause_index[0])} {float(r.cause_value[0]):.9g}")
    parent, q = tick_parent(arm)
    b = mj_franka.Pool(arm.panda, 4).rollout(parent, presses(q, [0.0, 0.006, 0.02, 0.12, 0.0]),
                                             np.array([60, 60, 60, 60, 0], np.int32))
    check("cause", f"{sec} Pool: the default scenarios' causes agree with their statuses",
          all(cause_ok(b, i) for i in range(5)),
          ", ".join(f"{RC(int(c)).name} {int(k)}" for c, k in
                    zip(b.terminal.cause, b.terminal.cause_index)))
    stopping = mj_franka.ImpedanceConfig()
    stopping.stop_force = 5.0
    cp, pose, _ = impedance_parent(arm, mj_franka.CartesianImpedance(arm.panda,
                                                                     mj_franka.ImpedanceConfig()))
    b = mj_franka.ImpedancePool(arm.panda, stopping, 4).rollout(cp, slides(pose, [(0, 0, -0.03)]))
    r = b.terminal
    f = r.load[0, 7:10]
    ok = bool(b.status[0] == RS.STOP_FORCE and r.cause[0] == RC.STOP_FORCE
              and r.cause_index[0] == -1 and r.cause_value[0] > 5.0
              and r.cause_value[0] == np.sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]))
    check("cause", f"{sec} ImpedancePool: stop_force 5 N reports the force's norm (N)", ok,
          f"{RS(int(b.status[0])).name.lower()}, {RC(int(r.cause[0])).name} "
          f"{float(r.cause_value[0]):.6g}")


def fault_named(b, i, want, index):
    r = b.terminal
    return bool(b.status[i] == RS.FAULT and r.cause[i] == want and r.cause_index[i] == index)


def cause_text(b, i):
    r = b.terminal
    return (f"{RS(int(b.status[i])).name.lower()} at {int(b.periods[i])}, "
            f"{RC(int(r.cause[i])).name} {int(r.cause_index[i])} {float(r.cause_value[i]):.6g}")


def fault_cause_checks(arm, low):
    """The fault causes the raw candidates do not plant (docs/api.md, the fault causes), each
    with its answer known in advance, through a batch where the batch API reaches it:
    - joint 1's position target walked smoothly 5 cm past its upper limit over 3000 periods (raw
      joint position): FAULT_JOINT_POSITION on joint index 0, value the target past the limit;
    - joint 2's position target stepped by 0.8 a_max dt^2 at period 50 (raw): its acceleration
      0.8 a_max is inside the limit, its jerk 0.8 a_max / dt is past it: FAULT_JOINT_JERK on
      index 1 with that jerk;
    - a twist stepped by 0.8 a_max dt along z at period 50 (raw twist): FAULT_CARTESIAN_JERK on
      the translation (0) with jerk 0.8 a_max / dt;
    - with the elbow (raw pose): the elbow stepped 0.01 rad (FAULT_ELBOW, velocity 0, 10 rad/s);
      the rotation scaled by 1.01, no transformation (FAULT_INVALID_COMMAND); the elbow's sign 0.5
      (FAULT_INVALID_COMMAND); the elbow's sign flipped (FAULT_ELBOW_SIGN on q4, index 3, the
      solution's q4);
    - a torque law with infinite stiffness (MotionPool, JointImpedanceLaw): its torque is not
      finite: FAULT_NON_FINITE, -1, 0.
    And where only a standalone control reaches it (fault_cause):
    - a non-finite torque (TorqueControl: FAULT_NON_FINITE, -1), joint 3's desired position NaN
      (JointImpedance: index 2, the NaN) and joint 4's command inf (Motion: index 3, inf): every
      batch refuses non-finite inputs before any worker is touched, so a batch's FAULT_NON_FINITE
      is only a law's torque;
    - Motion.stop() with max_stop_periods 1 while moving: FAULT_STOP_NOT_AT_REST (no kernel calls
      stop());
    and restore() clears fault_cause (a checkpoint does not hold it)."""
    sec, pc, T_ = arm.robot, arm.panda.config, T
    raw = Mot(arm, "joint position").variant(raw=True)
    cp, qt = raw.parent(False)
    n = 3000
    hi = arm.model.jnt_range[:7, 1]
    q = np.repeat(qt[None, None], 1, 0).repeat(n, 1).copy()
    q[0, :, 0] = qt[0] + (hi[0] + 0.05 - qt[0]) * smooth(np.arange(n), n)
    b = raw.pool(2).rollout(cp, q, np.array([n], np.int32))
    check("cause", f"{sec} MotionPool (joint position): joint 1 walked past its limit: "
          "FAULT_JOINT_POSITION on index 0, past the limit", fault_named(b, 0, RC.FAULT_JOINT_POSITION, 0)
          and b.terminal.cause_value[0] > hi[0], cause_text(b, 0))
    j = 1
    q = np.repeat(qt[None, None], 1, 0).repeat(T_, 1).copy()
    q[0, 50:, j] += 0.8 * pc.max_acceleration[j] * 1e-6
    jerk = 0.8 * pc.max_acceleration[j] * 1e3
    b = raw.pool(2).rollout(cp, q, np.full(1, T_, np.int32))
    check("cause", f"{sec} MotionPool (joint position): an acceleration inside the limit whose "
          "jerk is past it: FAULT_JOINT_JERK on index 1", jerk > pc.max_jerk[j]
          and fault_named(b, 0, RC.FAULT_JOINT_JERK, j) and b.periods[0] == 51
          and abs(b.terminal.cause_value[0] - jerk) < 1e-3 * jerk, cause_text(b, 0))
    twist = Cart(low, "twist", True).variant(raw=True)
    tcp, held = twist.parent(False)
    cmds, elbows, finish = twist.commands(tcp, held, ["smooth"])
    cmds = np.zeros_like(cmds)
    acc = 13.0 if arm.robot == "panda" else 9.0  # generator_checks.hpp's translational limits
    cmds[0, 50:, 2] += 0.8 * acc * 1e-3
    b = twist.rollout(twist.pool(2), tcp, (cmds, elbows, finish))
    check("cause", f"{sec} CartesianMotionPool (twist): an acceleration inside the limit whose "
          "jerk is past it: FAULT_CARTESIAN_JERK on the translation",
          fault_named(b, 0, RC.FAULT_CARTESIAN_JERK, 0) and b.periods[0] == 51
          and abs(b.terminal.cause_value[0] - 0.8 * acc * 1e3) < 1e-3 * acc * 1e3, cause_text(b, 0))
    pose = Cart(low, "pose with the elbow", False, elbow=True).variant(raw=True)
    pcp, (P0, e0) = pose.parent(False)
    m = 4
    cm = np.repeat(P0[None, None], m, 0).repeat(T_, 1).copy()
    els = np.repeat(e0[None, None], m, 0).repeat(T_, 1).copy()
    els[0, 50:, 0] += 0.01
    cm[1, 50:, :3, :3] *= 1.01
    els[2, 50:, 1] = 0.5
    els[3, 50:, 1] = -els[3, 50:, 1]
    b = pose.rollout(pose.pool(2), pcp, (cm, els, np.zeros(m, bool)))
    r = b.terminal
    ok = (fault_named(b, 0, RC.FAULT_ELBOW, 0) and abs(r.cause_value[0] - 10.0) < 0.01
          and fault_named(b, 1, RC.FAULT_INVALID_COMMAND, -1) and r.cause_value[1] == 0.0
          and fault_named(b, 2, RC.FAULT_INVALID_COMMAND, -1)
          and fault_named(b, 3, RC.FAULT_ELBOW_SIGN, 3) and abs(r.cause_value[3] - r.q[3, 3]) < 0.01
          and all(b.periods == 51))
    check("cause", f"{sec} CartesianMotionPool (pose with the elbow): an elbow jump, a pose that "
          "is no transformation, an elbow sign 0.5 and a flipped one: FAULT_ELBOW (velocity), "
          "FAULT_INVALID_COMMAND twice, FAULT_ELBOW_SIGN on q4", ok,
          "; ".join(cause_text(b, i) for i in range(m)))
    law = MotLaw(arm, "joint position")
    lp, lqt = law.parent(False)
    infinite = mj_franka.hardware.JointImpedanceLaw(stiffness=np.full(7, np.inf))
    b = law.rollout(mj_franka.MotionPool(arm.panda, law.config, 2, laws=infinite), lp,
                    law.commands(lp, lqt, ["free"]))
    check("cause", f"{sec} MotionPool with a JointImpedanceLaw of infinite stiffness: the law's "
          "torque is not finite: FAULT_NON_FINITE, -1, 0 at the first period",
          fault_named(b, 0, RC.FAULT_NON_FINITE, -1) and b.terminal.cause_value[0] == 0.0
          and b.periods[0] == 1, cause_text(b, 0))

    nan = np.full(7, np.nan)
    d = arm.home()
    tc = mj_franka.TorqueControl(arm.panda, mj_franka.TorqueConfig())
    tc.start(d)
    tc.step(d, nan)
    ji = mj_franka.JointImpedance(arm.panda)
    d = arm.home()
    ji.start(d)
    qd = d.qpos[:7].copy()
    qd[2] = np.nan
    ji.step(d, qd, np.zeros(7))
    mo = mj_franka.Motion(arm.panda, mj_franka.MotionConfig())
    d = arm.home()
    mo.start(d)
    qd = d.qpos[:7].copy()
    qd[3] = np.inf
    mo.step(d, qd)
    c1, c2, c3 = tc.fault_cause, ji.fault_cause, mo.fault_cause
    ok = (c1 == (RC.FAULT_NON_FINITE, -1, 0.0) and c2[:2] == (RC.FAULT_NON_FINITE, 2)
          and np.isnan(c2[2]) and c3 == (RC.FAULT_NON_FINITE, 3, np.inf))
    check("cause", f"{sec} standalone: a non-finite torque, desired position and command: "
          "FAULT_NON_FINITE (-1; joint 3, NaN; joint 4, inf)", ok, f"{c1} {c2} {c3}")
    config = mj_franka.MotionConfig()
    config.max_stop_periods = 1
    mo = mj_franka.Motion(arm.panda, config)
    d = arm.home()
    mo.start(d)
    qd = d.qpos[:7].copy()
    for k in range(200):
        qd[0] += 0.0005 * min(1.0, k / 100)
        mo.step(d, qd)
    mo.stop()
    for _ in range(5):
        if mo.status == mj_franka.MotionStatus.RUNNING:
            mo.step(d, qd)
    faulted = mo.fault_cause
    restored = mj_franka.Motion(arm.panda, config)
    restored.restore(mujoco.MjData(arm.model), mo.capture(d))
    ok = (faulted == (RC.FAULT_STOP_NOT_AT_REST, -1, 0.0)
          and restored.status == mj_franka.MotionStatus.FAULT
          and restored.reason == "fault" and mo.reason != "fault"
          and restored.fault_cause == (RC.NONE, -1, 0.0))
    check("cause", f"{sec} standalone Motion: stop() not at rest within max_stop_periods: "
          "FAULT_STOP_NOT_AT_REST; restoring its checkpoint keeps the fault status and clears "
          "fault_cause", ok, f"{faulted}, restored {restored.status} {restored.reason!r} "
          f"{restored.fault_cause}")


# ---------------- application termination (docs/outcomes.md, PR 4 of #101) ----------------

NEVER = dict(lower=[100.0] * 3, upper=[101.0] * 3)  # a box no body reaches


def never_stops_ok(arm, roll, base):
    """A callback that never stops (stop_in_region on a box no body reaches, which reads the
    post-integration pose every step), per step and per period, leaves the batch bitwise equal to
    base (roll() without it): results, children, trace and terminal record, app_reason 0; and the
    same with the bodies group and terminal bodies, whose scratch the callback shares."""
    ok = True
    bodies = dict(trace=["q", "contact", "bodies"], bodies=["hand", "link4"])
    based = roll(**bodies)
    for each in (True, False):
        t = mj_franka.stop_in_region(arm.model, "hand", every_step=each, **NEVER)
        b = roll(terminate=t)
        ok = ok and same_batch(b, base) and not b.terminal.app_reason.any()
        bb = roll(terminate=t, **bodies)
        ok = ok and same_batch(bb, based) and bitwise(bb.terminal.bodies.pos, based.terminal.bodies.pos)
        ok = ok and bitwise(bb.terminal.bodies.vel, based.terminal.bodies.vel)
    return bool(ok)


def other_model_refused(other, roll, again, base):
    """A callback built for another model is refused before any worker, and the next batch equals
    base."""
    t = mj_franka.stop_in_region(other.model, "hand", **NEVER)
    ok, msg = refused(lambda: roll(terminate=t), "another model")
    return bool(ok and same_batch(again(), base)), msg


def ball_contact_steps(arm, step_period, steps_per_period, periods):
    """The (period, step) pairs (0-based period, 1-based step) at which mjData's contact list after
    the step holds the ball-gate contact, run by step_period(k) which yields after each step."""
    m = arm.model
    pair = {m.geom("ball_geom").id, m.geom("gate").id}
    seen = []
    for k in range(periods):
        for s, d in enumerate(step_period(k), 1):
            if any({c.geom1, c.geom2} == pair for c in d.contact[:d.ncon]):
                seen.append((k, s))
    return seen


def world_of(m, d):
    w = np.zeros(mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(m, d, w, mujoco.mjtState.mjSTATE_INTEGRATION)
    return w


def transient_checks(robot):
    """The transient contact (docs/outcomes.md, "Robot termination"): a ball flies past a gate it
    only touches (margin = gap, no force), in contact for a few physics steps inside Pool's third
    tick. stop_on_contact(ball, gate) stops Pool there with judge_step: the child is the state
    after the first step whose contact list holds it (the standalone Controller's, stepped through
    the embedding path), stop_step that step, not branchable and refused as a parent. Checked only
    after each tick's last step (every_step=False), the same callback misses it, bitwise. The 1 ms
    JointImpedancePool, one step per period, stops with judge at the period whose step sees it,
    stop_step 1; its child is branchable and continues exactly as the run without a callback."""
    sec = f"{robot}"
    arm = Arm(robot, ball=True)
    m = arm.model
    d = arm.home()
    q = d.qpos[:7].copy()
    ctl = mj_franka.Controller(arm.panda)
    ctl.reset(q)
    parent = mj_franka.Checkpoint.capture(arm.panda, d, ctl)
    od, oc = mujoco.MjData(m), mj_franka.Controller(arm.panda)
    parent.restore(arm.panda, od, oc)
    S = arm.panda.config.substeps
    stop_state = {}  # (tick, step): the world after that step

    def tick(k):
        oc.begin_tick(od, q)
        for s in range(S):
            mujoco.mj_step1(m, od)
            oc.after_step1(od)
            mujoco.mj_step2(m, od)
            oc.after_step2(od)
            stop_state[(k, s + 1)] = world_of(m, od)
            yield od
        mujoco.mj_forward(m, od)
        oc.limit_use(od)

    seen = ball_contact_steps(arm, tick, S, 6)
    inside = bool(seen) and len({k for k, _ in seen}) == 1 and seen[0][1] > 1 and seen[-1][1] < S
    check("terminate", f"{sec}: the ball's contact begins and ends inside one Pool tick", inside,
          f"(tick, step) {seen}")
    k0, s0 = seen[0]
    pool = mj_franka.Pool(arm.panda, 4)
    targets = np.repeat(q[None, None], 3, 0).repeat(6, 1)
    periods = np.array([6, 2, 0], np.int32)  # one meets the ball; one ends before it; identity
    stop = mj_franka.stop_on_contact(m, "ball", "gate", reason=5)
    base = pool.rollout(parent, targets, periods, trace=True)
    b = pool.rollout(parent, targets, periods, trace=True, terminate=stop)
    child = b.children[0]
    ok = bool(b.status[0] == RS.JUDGE_STEP and b.reason[0] == 5 and b.periods[0] == k0 + 1
              and b.stop_step[0] == s0 and b.steps[0] == S * k0 + s0
              and np.array_equal(child.world, stop_state[(k0, s0)])
              and b.terminal.time[0] == child.world[0] == b.trace[0, k0, 0]
              and b.terminal.app_reason[0] == 5 and not b.branchable()[0]
              and b.valid[0, :k0 + 1].all() and not b.valid[0, k0 + 1:].any()
              and np.array_equal(b.trace[0, :k0], base.trace[0, :k0])
              and same_batch(b, base, [1, 2]))
    check("terminate", f"{sec} Pool: a transient contact inside a tick stops it with judge_step at "
          "that step; the child is the state after it; the siblings are unchanged", ok,
          f"status {RS(int(b.status[0])).name}, periods {int(b.periods[0])}, stop_step "
          f"{int(b.stop_step[0])}, steps {int(b.steps[0])}")
    ok, msg = refused(lambda: pool.rollout(child, targets), "judge_step", "cannot be branched")
    check("terminate", f"{sec} Pool: a judge_step child is not a parent", ok, msg)
    per_tick = mj_franka.stop_on_contact(m, "ball", "gate", reason=5, every_step=False)
    bt = pool.rollout(parent, targets, periods, trace=True, terminate=per_tick)
    check("terminate", f"{sec} Pool: checked only at each tick's end, the callback misses the "
          "transient contact, bitwise the run without it", same_batch(bt, base)
          and not bt.terminal.app_reason.any(), f"status {RS(int(bt.status[0])).name}")
    # The 1 ms kernel: judge at a period boundary, continued exactly
    ji = mj_franka.JointImpedance(arm.panda)
    d = arm.home()
    ji.start(d)
    jparent = ji.capture(d)
    jd, jc = mujoco.MjData(m), mj_franka.JointImpedance(arm.panda)
    jc.restore(jd, jparent)
    zero = np.zeros(7)

    def period(k):
        jc.step(jd, q, zero)
        yield jd

    P = 60
    jseen = ball_contact_steps(arm, period, 1, P)
    jpool = mj_franka.JointImpedancePool(arm.panda, 4)
    qd, dqd = np.repeat(q[None, None], 2, 0).repeat(P, 1), np.zeros((2, P, 7))
    jbase = jpool.rollout(jparent, q_d=qd, dq_d=dqd, trace=True)
    jb = jpool.rollout(jparent, q_d=qd, dq_d=dqd, trace=True, terminate=stop,
                       periods=np.array([P, jseen[0][0]], np.int32))
    kj = jseen[0][0]
    rest = jpool.rollout(jb.children[0], q_d=np.ascontiguousarray(qd[:1, kj + 1:]),
                         dq_d=np.ascontiguousarray(dqd[:1, kj + 1:]), trace=True)
    ok = bool(jseen and jb.status[0] == RS.JUDGE and jb.reason[0] == 5
              and jb.periods[0] == kj + 1 and jb.stop_step[0] == 1 and jb.steps[0] == kj + 1
              and jb.branchable()[0] and jb.terminal.app_reason[0] == 5
              and np.array_equal(jb.trace[0, :kj + 1], jbase.trace[0, :kj + 1])
              and jb.status[1] == RS.COMPLETE and jb.periods[1] == kj
              and np.array_equal(rest.trace[0], jbase.trace[0, kj + 1:])
              and rest.children[0] == jbase.children[0])
    check("terminate", f"{sec} JointImpedancePool: one step per period, so the same callback stops "
          "with judge at the period whose step sees the contact; its child continues exactly as "
          "the run without the callback", ok,
          f"periods {int(jb.periods[0])} (contact at periods {[k for k, _ in jseen]})")


def region_checks(arm):
    """stop_in_region reads the post-integration pose: on MotionPool (joint position), whose
    mjData's xpos after a period still describes the step's start, the hand lifting across a plane
    stops at the first period whose integrated pose is past it, where the stale xpos would cross
    one period later (both computed on the standalone Motion)."""
    sec = f"{arm.robot} MotionPool (joint position)"
    kernel = Mot(arm, "joint position")
    parent, qt = kernel.parent(False)
    cmd = kernel.commands(parent, qt, ["lift"])
    m = arm.model
    hand = m.body("hand").id
    d, ctl = mujoco.MjData(m), kernel.control()
    ctl.restore(d, parent)
    scratch = mujoco.MjData(m)
    z_int, z_stale = [], []
    for k in range(300):
        kernel.advance(ctl, d, kernel.take(cmd, 0), k, False)
        scratch.qpos[:] = d.qpos
        mujoco.mj_kinematics(m, scratch)
        z_int.append(scratch.xpos[hand, 2])
        z_stale.append(d.xpos[hand, 2])
    plane = (z_int[149] + z_int[150]) / 2
    k_int = next(k for k, z in enumerate(z_int) if z >= plane)
    k_stale = next(k for k, z in enumerate(z_stale) if z >= plane)
    pool = kernel.pool(4)
    stop = mj_franka.stop_in_region(m, "hand", [-np.inf, -np.inf, plane], [np.inf] * 3, reason=2)
    b = kernel.rollout(pool, parent, cmd, terminate=stop)
    base = kernel.rollout(pool, parent, cmd)
    ok = bool(k_stale == k_int + 1 and b.status[0] == RS.JUDGE and b.reason[0] == 2
              and b.periods[0] == k_int + 1 and b.stop_step[0] == 1
              and np.array_equal(b.trace[0, :k_int + 1], base.trace[0, :k_int + 1])
              and b.terminal.app_reason[0] == 2)
    check("terminate", f"{sec}: a region callback stops at the first period whose "
          "post-integration pose is past the plane, one before the stale xpos would", ok,
          f"stops after period {int(b.periods[0])}; integrated crosses at {k_int + 1}, xpos at "
          f"{k_stale + 1}")


def near_checks(arm):
    """stop_near (docs/async_mpc.md, decision 10) reads the control's end effector as its pool's
    ee trace does: with radius 0 around the traced end effector at period 150 of the lift, it stops
    MotionPool at that period exactly (judge, its code), the trace before it unchanged. Refused:
    a Panda (TypeError) and a negative radius (ValueError)."""
    sec = f"{arm.robot} MotionPool (joint position)"
    kernel = Mot(arm, "joint position")
    parent, qt = kernel.parent(False)
    cmd = kernel.commands(parent, qt, ["lift"])
    pool = kernel.pool(4)
    base = kernel.rollout(pool, parent, cmd, trace=["ee"])
    point = base.series("ee")[0, 150].copy()
    stop = mj_franka.stop_near(kernel.control(), point, 0.0, reason=3)
    b = kernel.rollout(pool, parent, cmd, trace=["ee"], terminate=stop)
    refused_type, _ = refused(lambda: mj_franka.stop_near(arm.panda, point, 0.0), "stop_near takes",
                              kind=TypeError)
    refused_radius, _ = refused(lambda: mj_franka.stop_near(kernel.control(), point, -1.0),
                                "radius")
    ok = bool(b.status[0] == RS.JUDGE and b.reason[0] == 3 and b.periods[0] == 151
              and np.array_equal(b.trace[0, :151], base.trace[0, :151])
              and stop.kind == "stop_near" and refused_type and refused_radius)
    check("terminate", f"{sec}: stop_near with radius 0 at the traced end effector of period 150 "
          "stops at that period; a Panda and a negative radius are refused", ok,
          f"stops after period {int(b.periods[0])}, status {int(b.status[0])}")


def precedence_checks(arm, te):
    """A robot stop and the callback at the same step: the robot's status wins, and the callback's
    code is terminal.app_reason. The downstream callback's step budget (code 3) is set to the
    step at which the reflex stops a deep press: Pool (inside a tick) and JointImpedancePool. With
    the budget one step shorter the callback stops first, with its own status. On that same step
    the cause fields are the robot's, as without the callback, for the reflex (Pool and
    JointImpedancePool) and Pool's planted jerk limit; a fault rejects its period's command
    before any step, so the callback is not consulted on a faulting period."""
    m = arm.model
    nothing = dict(goal_body=m.body("hand").id, goal_lower=[100.0] * 3, goal_upper=[101.0] * 3,
                   forbidden_a=[arm.table], forbidden_b=[arm.table])  # never: a geom and itself
    parent, q = tick_parent(arm)
    targets = presses(q, [0.02])
    pool = mj_franka.Pool(arm.panda, 4)
    base = pool.rollout(parent, targets, trace=True)
    S = int(base.steps[0])
    same = pool.rollout(parent, targets, trace=True,
                        terminate=te.forbidden_contact(m, budgets={0: S}, **nothing))
    early = pool.rollout(parent, targets, trace=True,
                         terminate=te.forbidden_contact(m, budgets={0: S - 1}, **nothing))
    ok = bool(base.status[0] == RS.REFLEX and same.status[0] == RS.REFLEX and same.reason[0] == 0
              and same.terminal.app_reason[0] == 3 and same_batch(same, base)
              and early.status[0] in (RS.JUDGE, RS.JUDGE_STEP) and early.reason[0] == 3
              and early.steps[0] == S - 1)
    check("terminate", f"{arm.robot} Pool: the reflex and the callback at the same step: reflex, "
          "with the callback's code as app_reason; one step earlier the callback stops", ok,
          f"reflex at step {S} (stop_step {int(base.stop_step[0])}); one earlier: "
          f"{RS(int(early.status[0])).name}")
    kernel = JointImp(arm)
    jp, jqt = kernel.parent(True)
    cmd = kernel.commands(jp, jqt, ["reflex"])
    jpool = kernel.pool(4)
    jbase = kernel.rollout(jpool, jp, cmd)
    S = int(jbase.steps[0])
    jsame = kernel.rollout(jpool, jp, cmd, terminate=te.forbidden_contact(m, budgets={0: S},
                                                                          **nothing))
    jearly = kernel.rollout(jpool, jp, cmd, terminate=te.forbidden_contact(m, budgets={0: S - 1},
                                                                           **nothing))
    ok = bool(jbase.status[0] == RS.REFLEX and jsame.status[0] == RS.REFLEX
              and jsame.terminal.app_reason[0] == 3 and same_batch(jsame, jbase)
              and jearly.status[0] == RS.JUDGE and jearly.reason[0] == 3
              and jearly.periods[0] == S - 1)
    check("terminate", f"{arm.robot} JointImpedancePool: the reflex and the callback at the same "
          "step: reflex, with the callback's code as app_reason", ok, f"reflex at period {S}")
    check("cause", f"{arm.robot} Pool and JointImpedancePool: the reflex and the callback at the "
          "same step: the cause fields are the reflex's, app_reason the callback's",
          robot_cause_wins(base, same, RC.REFLEX) and robot_cause_wins(jbase, jsame, RC.REFLEX),
          f"{cause_text(same, 0)}; {cause_text(jsame, 0)}")
    a = planted(arm, max_jerk=np.where(np.arange(7) == 4, 100.0,
                                       mj_franka.models.config(arm.robot).max_jerk))
    parent, q = tick_parent(a)
    targets = np.repeat(q[None, None], 1, 0).repeat(10, 1)
    targets[0, :, 4] += 0.001
    lpool, ticks = mj_franka.Pool(a.panda, 4), np.array([10], np.int32)
    lbase = lpool.rollout(parent, targets, ticks)
    lsame = lpool.rollout(parent, targets, ticks, terminate=te.forbidden_contact(
        m, budgets={0: int(lbase.steps[0])}, **nothing))
    raw = Mot(arm, "joint position").variant(raw=True)
    cp, qt = raw.parent(False)
    q = np.repeat(qt[None, None], 1, 0).repeat(T, 1).copy()
    q[0, 50:, 1] += 0.8 * arm.panda.config.max_acceleration[1] * 1e-6
    fpool, n = raw.pool(2), np.full(1, T, np.int32)
    fbase = fpool.rollout(cp, q, n)
    fsame = fpool.rollout(cp, q, n, terminate=te.forbidden_contact(
        m, budgets={0: int(fbase.periods[0])}, **nothing))
    check("cause", f"{arm.robot} Pool: the planted jerk limit and the callback at the tick's last "
          "step: the limit's cause fields, app_reason the callback's",
          robot_cause_wins(lbase, lsame, RC.LIMIT_REFERENCE_JERK), cause_text(lsame, 0))
    check("cause", f"{arm.robot} MotionPool (joint position): a raw jerk fault and the callback's "
          "budget at its period: the faulting period runs no step, so the callback is never "
          "consulted there: the batch is the fault's, app_reason 0",
          bool(fbase.terminal.cause[0] == RC.FAULT_JOINT_JERK and same_batch(fsame, fbase)
               and fsame.terminal.app_reason[0] == 0), cause_text(fsame, 0))

def robot_cause_wins(base, same, cause):
    """same is base with the callback stopping candidate 0 on the robot's own stopping step: the
    robot's status and cause fields (cause, its index and value: base's, which has no callback),
    and the callback's code 3 as app_reason (docs/api.md, the terminal record)."""
    r, s = base.terminal, same.terminal
    return bool(r.cause[0] == cause and r.app_reason[0] == 0 and s.app_reason[0] == 3
                and same.status[0] == base.status[0] and same.reason[0] == base.reason[0]
                and s.cause[0] == r.cause[0] and s.cause_index[0] == r.cause_index[0]
                and np.array_equal(s.cause_value[0], r.cause_value[0]))


def downstream_checks(arm, te):
    """The downstream ForbiddenContact (examples/downstream/terminate.cpp), from Python through
    its capsule, on Pool from home (the hand 1 cm above the table): hold completes; a press that
    touches the table with the hand or fingers is rejected (2); a lift whose hand reaches 5 mm
    higher succeeds (1); a hold whose id has a 150-step budget stops at it (3); a zero-period one
    is the parent. Each stopped candidate's rows before its stop are the run without the
    callback's, and every other candidate is that run's bitwise (an unaffected sibling); each
    equals itself run alone. 1, 4 and 16 workers give the same batch; the candidates permuted with
    their ids permute it, while permuting the candidates without their ids moves the budget to
    another candidate (ids reach the callback)."""
    sec = f"{arm.robot} Pool, downstream ForbiddenContact"
    m = arm.model
    d = arm.home()
    q = d.qpos[:7].copy()
    ctl = mj_franka.Controller(arm.panda)
    ctl.reset(q)
    parent = mj_franka.Checkpoint.capture(arm.panda, d, ctl)
    z0 = d.xpos[m.body("hand").id, 2]
    hand = [g for g in range(m.ngeom)
            if m.body(m.geom_bodyid[g]).name in ("hand", "left_finger", "right_finger")]

    def stop():
        return te.forbidden_contact(m, m.body("hand").id, [-np.inf, -np.inf, z0 + 0.005],
                                    [np.inf] * 3, hand, [arm.table], budgets={40: 150})

    targets = presses(q, [0.0, 0.02, -0.02, 0.0, 0.0])
    periods = np.array([60, 60, 60, 60, 0], np.int32)
    ids = np.array([10, 20, 30, 40, 50], np.int64)
    pool = mj_franka.Pool(arm.panda, 4)
    base = pool.rollout(parent, targets, periods, ids=ids, trace=True)
    b = pool.rollout(parent, targets, periods, ids=ids, trace=True, terminate=stop())
    codes = b.reason.tolist()
    ok = codes == [0, 2, 1, 3, 0] and b.status[0] == RS.COMPLETE and b.status[4] == RS.COMPLETE
    ok = ok and all(b.status[i] in (RS.JUDGE, RS.JUDGE_STEP) for i in (1, 2, 3))
    ok = ok and int(b.steps[3]) == 150 and b.terminal.app_reason.tolist() == codes
    ok = ok and b.terminal.cause.tolist() == [RC.NONE, RC.APPLICATION, RC.APPLICATION,
                                              RC.APPLICATION, RC.NONE]
    ok = ok and b.terminal.cause_index.tolist() == [-1] * 5 and not b.terminal.cause_value.any()
    ok = ok and same_batch(b, base, [0, 4])
    for i in (1, 2, 3):
        n = int(b.periods[i])
        ok = ok and np.array_equal(b.trace[i, :n - 1], base.trace[i, :n - 1])
    alone = all(same_batch(pool.rollout(parent, targets[i:i + 1], periods[i:i + 1],
                                        ids=ids[i:i + 1], trace=True, terminate=stop()),
                           b, {0: i}) for i in range(5))
    check("terminate", f"{sec}: distinct success (1), rejection (2) and budget (3) codes; an "
          "unaffected sibling; each candidate as if alone", bool(ok and alone),
          ", ".join(f"{RS(int(s)).name.lower()} {r}" for s, r in zip(b.status, b.reason)))
    ok = all(same_batch(mj_franka.Pool(arm.panda, w).rollout(parent, targets, periods, ids=ids,
                                                           trace=True, terminate=stop()), b)
             for w in (1, 16))
    check("terminate", f"{sec}: 1, 4 and 16 workers", ok)
    order = [3, 0, 4, 2, 1]
    bp = pool.rollout(parent, targets[order], periods[order], ids=ids[order], trace=True,
                      terminate=stop())
    moved = pool.rollout(parent, targets[order], periods[order], ids=ids, trace=True,
                         terminate=stop())
    ok = same_batch(b, bp, {o: j for j, o in enumerate(order)})
    check("terminate", f"{sec}: permuted with their ids, permuted results; permuted without them, "
          "the budget follows the id", bool(ok and moved.reason[ids.tolist().index(40)] == 3
                                            and moved.reason[0] != 3),
          f"without ids: {moved.reason.tolist()}")
    # The same callback on a 1 ms kernel: success and rejection there too
    kernel = JointImp(arm)
    jparent, jqt = kernel.parent(False)
    cmd = kernel.commands(jparent, jqt, ["free", "reflex", "lift"])
    jpool = kernel.pool(4)
    jb = kernel.rollout(jpool, jparent, cmd, terminate=stop())
    jbase = kernel.rollout(jpool, jparent, cmd)
    ok = (jb.reason.tolist()[1:] == [2, 1] and jb.status[0] == jbase.status[0]
          and same_batch(jb, jbase, [0]) and all(jb.status[1:] == RS.JUDGE)
          and same_batch(kernel.rollout(kernel.pool(1), jparent, cmd, terminate=stop()), jb))
    check("terminate", f"{arm.robot} JointImpedancePool, downstream ForbiddenContact: rejection "
          "and success with judge; the untouched sibling bitwise; 1 and 4 workers", bool(ok),
          ", ".join(f"{RS(int(s)).name.lower()} {r}" for s, r in zip(jb.status, jb.reason)))
    # ids reach a 1 ms kernel's callback: id 40 gives the free candidate its 150-period budget
    jids = kernel.rollout(jpool, jparent, cmd, ids=np.array([40, 41, 42], np.int64),
                          terminate=stop())
    ok = (int(jids.reason[0]) == 3 and int(jids.periods[0]) == 150 and jids.status[0] == RS.JUDGE
          and np.array_equal(jids.trace[0, :149], jbase.trace[0, :149])
          and same_batch(jids, jb, [1, 2]))
    check("terminate", f"{arm.robot} JointImpedancePool, downstream ForbiddenContact: ids reach "
          "the callback (the budget follows id 40)", bool(ok),
          f"{RS(int(jids.status[0])).name.lower()} {int(jids.reason[0])} after "
          f"{int(jids.periods[0])} periods")


def capsule(name, version, pointer=None):
    """A capsule built in Python (ctypes) holding a TerminateHandle {version, terminate}."""
    import ctypes

    class Handle(ctypes.Structure):
        _fields_ = [("version", ctypes.c_char_p), ("terminate", ctypes.c_void_p)]

    h = Handle(version, pointer)
    new = ctypes.pythonapi.PyCapsule_New
    new.restype, new.argtypes = ctypes.py_object, [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_void_p]
    cap = new(ctypes.addressof(h), name, None)
    return cap, h


def terminate_refusals(arm, te):
    """terminate= refusals, before any worker is touched: TypeError for an object that is no
    callback, a capsule of another name, or __mj_franka_terminate__ returning no capsule; ValueError
    for a capsule of another mj_franka version or holding no callback, and for a built-in's
    unknown body or geom, reason below 1, a NaN bound or lower above upper. The next batch equals
    a fresh pool's."""
    m = arm.model
    parent, q = tick_parent(arm)
    targets = presses(q, [0.0, 0.006])
    pool = mj_franka.Pool(arm.panda, 4)
    roll = lambda t: pool.rollout(parent, targets, terminate=t)  # noqa: E731
    real = te.forbidden_contact(m, 0, [100.0] * 3, [101.0] * 3, [0], [0])  # never stops
    good = types.SimpleNamespace(__mj_franka_terminate__=lambda: real)
    bad = types.SimpleNamespace(__mj_franka_terminate__=lambda: 7)
    wrong, _h1 = capsule(b"something.else", b"0")
    old, _h2 = capsule(b"mj_franka.terminate.v1", b"0.0.1")
    empty, _h3 = capsule(b"mj_franka.terminate.v1", None)
    # The version the library writes into its own capsules (MJF_VERSION, CMake's 0.5.0 for a
    # 0.5.0rc1 package), read from a built-in's capsule rather than the package metadata.
    import ctypes
    get = ctypes.pythonapi.PyCapsule_GetPointer
    get.restype, get.argtypes = ctypes.c_void_p, [ctypes.py_object, ctypes.c_char_p]
    own = mj_franka.stop_on_contact(m, "hand", "link1").__mj_franka_terminate__()
    current = ctypes.c_char_p.from_address(get(own, b"mj_franka.terminate.v1")).value
    null, _h4 = capsule(b"mj_franka.terminate.v1", current)
    cases = [("an int", lambda: roll(3), TypeError, "terminate must be"),
             ("a capsule of another name", lambda: roll(wrong), TypeError, "something.else"),
             ("__mj_franka_terminate__ returning no capsule", lambda: roll(bad), TypeError,
              "must return"),
             ("a capsule of another version", lambda: roll(old), ValueError, "0.0.1"),
             ("a capsule with no version", lambda: roll(empty), ValueError, "(none)"),
             ("a capsule with no callback", lambda: roll(null), ValueError, "no callback"),
             ("an unknown body or geom", lambda: mj_franka.stop_on_contact(m, "nothing", "hand"),
              ValueError, "nothing"),
             ("a reason below 1", lambda: mj_franka.stop_on_contact(m, "hand", "link1", reason=0),
              ValueError, "at least 1"),
             ("a NaN bound", lambda: mj_franka.stop_in_region(m, "hand", [np.nan, 0, 0],
                                                              [1, 1, 1]), ValueError, "NaN"),
             ("lower above upper", lambda: mj_franka.stop_in_region(m, "hand", [1, 0, 0],
                                                                    [0, 1, 1]), ValueError,
              "lower bound")]
    ok_all, msgs = True, []
    for name, call, kind, needle in cases:
        ok, msg = refused(call, needle, kind=kind)
        ok_all = ok_all and ok
        msgs.append(f"{name}: {msg}")
    fresh = mj_franka.Pool(arm.panda, 4).rollout(parent, targets)
    via = pool.rollout(parent, targets, terminate=good)
    ok_all = ok_all and same_batch(pool.rollout(parent, targets), fresh) and same_batch(via, fresh)
    check("terminate", f"{arm.robot}: terminate= refusals before any worker; an object with "
          "__mj_franka_terminate__ is accepted; the next batch equals a fresh pool's", ok_all,
          "; ".join(msgs))


def cp_bytes(cp):
    """The checkpoint's blocks as bytes (its controller block holds NaN while the robot runs)."""
    return [np.asarray(x).tobytes() for x in (cp.world, cp.controller, cp.control, cp.extra)]


def clone_failure_checks(arm, te):
    """A callback whose clone() throws partway through a batch's per-worker copies (the downstream
    module's clones=2, on 4 workers: two copies made, the third throws). The batch raises; the
    parent's bytes are unchanged; the kernel keeps no copy: the next batch, without a callback and
    with a working one, equals a fresh kernel's bitwise. Every candidate presses the hand into
    the table, which the callback rejects (code 2), so a copy left on any worker would stop the
    candidates it runs. On Pool and JointImpedancePool."""
    m = arm.model
    hand = [g for g in range(m.ngeom)
            if m.body(m.geom_bodyid[g]).name in ("hand", "left_finger", "right_finger")]

    def stop(**kw):
        return te.forbidden_contact(m, m.body("hand").id, [100.0] * 3, [101.0] * 3, hand,
                                    [arm.table], **kw)

    d = arm.home()
    ctl = mj_franka.Controller(arm.panda)
    ctl.reset(d.qpos[:7].copy())
    parent = mj_franka.Checkpoint.capture(arm.panda, d, ctl)
    targets = presses(d.qpos[:7].copy(), [0.02] * 8)
    periods = np.full(8, 60, np.int32)
    kernel = JointImp(arm)
    jparent, jqt = kernel.parent(False)
    jcmd = kernel.commands(jparent, jqt, ["reflex"] * 8)
    cases = [
        ("Pool", parent, lambda w: mj_franka.Pool(arm.panda, w),
         lambda pool, **kw: pool.rollout(parent, targets, periods, trace=True, **kw)),
        ("JointImpedancePool", jparent, kernel.pool,
         lambda pool, **kw: kernel.rollout(pool, jparent, jcmd, **kw)),
    ]
    for name, cp, make, roll in cases:
        before = cp_bytes(cp)
        pool = make(4)
        ok, msg = refused(lambda: roll(pool, terminate=stop(clones=2)), "clone() failed",
                          kind=RuntimeError)
        ok = ok and before == cp_bytes(cp)
        without, fresh = roll(pool), roll(make(4))
        stopped = roll(make(4), terminate=stop())
        ok = ok and same_batch(without, fresh) and bool((stopped.status != fresh.status).any())
        ok = ok and same_batch(roll(pool, terminate=stop()), stopped)
        check("terminate", f"{arm.robot} {name}: a clone() that throws after two of four copies "
              "raises, leaves the parent's bytes and every worker as they were: the next batch "
              "without a callback and with one equal a fresh kernel's", ok, msg)


def terminate_checks(arm, te):
    transient_checks(arm.robot)
    region_checks(arm)
    near_checks(arm)
    precedence_checks(arm, te)
    downstream_checks(arm, te)
    clone_failure_checks(arm, te)
    terminate_refusals(arm, te)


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
    import argparse
    import importlib

    ap = argparse.ArgumentParser()
    ap.add_argument("report")
    ap.add_argument("--terminate-module", required=True,
                    help="the directory of examples/downstream's built terminate_example module")
    args = ap.parse_args()
    sys.path.insert(0, args.terminate_module)
    te = importlib.import_module("terminate_example")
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
        check("laws", f"{robot}: JointImpedanceLaw and CartesianImpedanceLaw have state_id 0",
              mj_franka.hardware.JointImpedanceLaw().state_id == 0
              and mj_franka.hardware.CartesianImpedanceLaw().state_id == 0)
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
        tick_and_impedance_groups(arm)
        trace_refusals(arm)
        body_reference_point(robot)
        law_gains_make_pool(low)
        terminate_checks(arm, te)
        cause_checks(arm)
        fault_cause_checks(arm, Arm(robot, drop=0.02))
        switch_checks(robot)

    REPORT["failures"] = FAILURES
    REPORT["mujoco"] = mujoco.__version__
    with open(args.report, "w") as f:
        json.dump(REPORT, f, indent=1, sort_keys=True)
        f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
