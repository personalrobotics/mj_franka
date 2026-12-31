"""The common corpus (#98, acceptance item 3): free space, contact, the reflex and recovery,
served to a libfranka client and run natively, on both arms with the Hand, the bare flange and a
mounted tool, under three separate criteria. The protocol, declared on #98 before the first
run, is below with its amendments and results.

    python tests/test_fci_corpus.py <report.json> [--robot panda <client>]

Needs what tests/test_fci_feedback.py needs (Linux x86-64; tests/requirements-fci-franky-sim.txt,
or for the Panda tests/requirements-fci-franky-sim-panda.txt and <client>, the libfranka 0.9.2
client built by tests/build_fci_libfranka092_client.sh), whose scenario, server and checks it
reuses: setCollisionBehavior, the offset and rotated setEE, a joint position swing of joints 1
and 7, then a torque press onto the table through first contact; under R's thresholds the press
ends in the reflex, then automaticErrorRecovery and a lift.

Cases, served one after another to the client:
  C-hand    #25's A: the Hand, thresholds 5 / 200 N m and 5 / 300 N, the table top at 0.49 m
  R-hand    #25's R: R's thresholds (upper 20 N m, 20 N), 9000 press steps
  C-flange  the bare flange (fci_franky_sim.Server(hand=False)), the table raised TABLE["flange"]
  R-flange  the same under R's thresholds
  C-tool    examples/mounted_tool.py's pusher, the reflex's wrench at its tip, the table raised
            TABLE["pusher"]
  R-tool    the same under R's thresholds
The raises bring each attachment's lowest point at home to about the Hand's clearance: Hand
2.16 cm; flange 2.25 cm (FR3) and 2.07 cm (Panda); tool 2.15 cm (MuJoCo's mj_geomDistance). On
the table #25 uses, the flange and the tool stop 13.5 and 5.5 cm short of it.

Legs, for each case:
  served  the client against fci_franky_sim, as #25 runs it; the test also records every
          fci.Arm method the server calls, in order (commands, settings, begin, recover, finish,
          step), and for each state sent how many calls preceded it
  Arm     a fresh mj_franka.fci.Arm on the same scene, given that call stream, in process, with
          no server
  native  mj_franka's primitives alone, on one MjData through the whole session: each joint
          position Move a Motion (JOINT_POSITION, no filter or rate limiter) fed the client's
          q_c, its finishing command with finished set; each torque Move a TorqueControl (no
          filter or limiter) fed the client's torques; the reflex detected by that control,
          after which the robot's reflex hold is a JointImpedance on the unarmed profile at the
          joints where it stopped, until recovery re-arms it. Profiles from models.config with
          setCollisionBehavior's upper thresholds and, since #131, the reflex's wrench at K = EE
          once setEE is set (PandaConfig.reflex_offset; a change of K starts a fresh control). Its segments start at the Moves and at the
          recovery; it is not told when the reflex comes.

Criteria, each with its own oracle and reported separately. Declared before the first run:
  1 repeatability (bitwise, every period)
      native   two native runs, each on a freshly compiled scene, are equal
      served   native equals the served Arm's log: q, dq, the applied torque, and the published
               torque and load where the primitive reports them (TorqueControl, JointImpedance);
               in Motion periods q_d and dq_d; the segment kind; the same number of periods (so
               the reflex at the same period)
      Arm      the in-process Arm equals the served Arm's log: every row (command, tag, q, dq,
               applied, published, load), the segment kinds and their start states
  2 feedback (the protocol-rounded state, exactly)
      #25      every check tests/test_fci_feedback.py's compare() makes: client, transport,
               mapping, constant, totals, sequence, frame, wrench frames, end effector and model;
               for C-hand also distinct and contact; for the R cases reflex, recovery and next
      in process  every state the client read equals the in-process Arm's state after the same
               number of calls, cast to the wire's type (float32 for the FR3, v10; float64 for
               the Panda, v5), for every field #25's mapping covers
      sign     for every attachment, in the C cases: a contact flag is raised in the press, no
               reflex, and O_F_ext_hat_K z at the press's end is below -1 N (the robot pushes
               down: libfranka's sign)
  3 tracking (the model's, from the served run, float64, every period)
      free       the swing: max |q - q_d| (q after the step, q_d the step's desired), and the
                 pose error at q against q_d
      contact    the press, to its end or the reflex: max |q - goal|, goal the client's press
                 target for the state the step's command answered (rebuilt from the states the
                 client read, by the client's rule), and the pose error at q against goal
      recovered  (R cases) the lift after recovery, as free
      The pose is MuJoCo's link7 moved to the flange, times F_T_EE; position error in m,
      orientation error the spectral norm of the rotations' difference. Bounds (BOUNDS: joints
      rad, position m, orientation rad): free 1e-2, 1e-2, 1e-2; contact 5e-2, 3e-2, 5e-2;
      recovered 2e-2, 2e-2, 2e-2. Run 1 on siddh records every value as a regression reference
      (TRACKING); each later run must match within 1e-10 (TRACKING_TOL), as #97.
A case fails a criterion if any of its checks fails. Planted defects (run and reported on #98,
not committed), each to fail its own criterion and only that one: P1 the native leg applies each
command one period late (repeatability); P2 the feedback oracle casts to the wrong wire type
(feedback); P3 joints 1 and 2's position servos 0.8 times as stiff and damped, in the scene for
every leg (tracking).

The report holds no message ID or wall-clock value, and two runs on one host give the same bytes.
Across hosts only the tracking values are compared, with the references, within 1e-10: #25's
orientation and wrench figures have differed in their last digit between hosted runners.

Run 1 (siddh, runs/20261219T160924Z-i98-corpus-run1, the uncommitted test on main's library):
every check passed on both arms but the regression references, which did not exist yet; its
values are TRACKING. Every case: native twice, native against served and Arm against served
equal bitwise, the reflex at the same period (FR3 R-hand 7495, R-flange 8098, R-tool 7702; Panda
7433, 7663, 7632); every state read equal to the in-process Arm's after the wire's cast. The
flange and the tool reached the table: O_F_ext_hat_K z at the press's end -14.9 and -18.8 N
(FR3), -16.7 and -19.2 N (Panda); the Hand -20.0 and -20.4 N. Tracking, over both arms and the
three attachments: free 3.7e-3 to 4.5e-3 rad, 2.7 to 4.0 mm, 4.9e-3 to 5.9e-3 rad; contact
2.3e-2 to 2.8e-2 rad, 17.7 to 21.3 mm, 2.3e-2 to 4.0e-2 rad (the flange's orientation the
largest); recovered 6.4e-3 to 7.1e-3 rad, 4.2 to 5.1 mm, 7.4e-3 to 1.03e-2 rad. After run 1 the
report dropped two counts that depend on the wall clock (the calls recorded, which include the
server's holds while idle, and the states read), so that two runs give the same bytes; no check
changed. An earlier attempt (20261219T160857Z) ran nothing: the test files had not been copied.
Run 2 (siddh, runs/20261219T161246Z-i98-corpus-run2, 876aa73 built from a bundle): every check
passed on both arms, twice, with byte-identical reports; test_fci_feedback.py's reports at main
and at 876aa73 byte-identical on both arms (C8). P2 failed feedback alone (28 checks per arm:
#25's mapping, constant, frame and end effector, and in process); P3 failed tracking alone (the
15 references per arm; every bound still held). P1 stopped the test: its late finishing
command made the native Motion fault, and the native leg raised. A native control that ends
otherwise than running, finished or on the reflex now ends the native session and fails
repeatability, as any other difference does; no check changed.
Run 3 (runs/20261219T162254Z-i98-corpus-run3, 2145aef): every check passed on both arms, twice,
byte-identical; each planted defect failed its own criterion alone, on both arms: P1 the
six cases' repeatability, P2 feedback (28 checks), P3 the 15 references. In P1's R cases the
first difference was given as the session's length (where the native Motion faulted at the late
finishing command), not at period 1 where it is; the period count is now compared after the
periods, so the first difference is the earliest.
"""

import copy
import hashlib
import json
import sys
import threading
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fci_feedback_libfranka_client as client  # noqa: E402  (the press's rule)
import test_fci_feedback as fb  # noqa: E402  (the scenario, the served run, #25's checks)

import mj_franka  # noqa: E402
from mj_franka import fci  # noqa: E402

CASES = (("C-hand", "hand", False), ("R-hand", "hand", True), ("C-flange", "flange", False),
         ("R-flange", "flange", True), ("C-tool", "pusher", False), ("R-tool", "pusher", True))
TABLE = {"hand": 0.0, "flange": 0.114, "pusher": 0.033}  # m, the table's raise
BOUNDS = {"free": (1e-2, 1e-2, 1e-2), "contact": (5e-2, 3e-2, 5e-2),
          "recovered": (2e-2, 2e-2, 2e-2)}  # |q - target| rad, position m, orientation rad
# Each case's tracking, (max |q - target|, position, orientation), as run 1 measured it: the
# regression references. The Panda's were re-recorded under #134's amendment 8, once its client's
# press went through libfranka's rate limiter (R-flange recovered moved 1.3e-8, the rest < 1e-13).
# Both arms' were re-recorded under MuJoCo 4.2.0 (#158), on CI's Linux runner. The hand's cases
# moved by at most 3.8e-15. The flange's and the tool's contact and recovered phases moved, up to
# 3.7e-7 rad for the tool and the FR3's flange, and 6.6e-5 rad for the Panda's flange, whose
# R-flange reflex comes 5 periods earlier (7658, was 7663): their contacts with the table changed
# (the link7 mesh's and the tool cylinder's against the box: MuJoCo 3.15, 4.0 and 4.1 generate
# other contact points there).
TRACKING = {
    ("panda", "C-hand", "free"):
        (0.004134889364631383, 0.003958054422182948, 0.005915208742932151),
    ("panda", "C-hand", "contact"):
        (0.024316552537201698, 0.018073509338222302, 0.023769274741163648),
    ("panda", "R-hand", "free"):
        (0.004134889364631383, 0.003958054422182948, 0.005915208742932151),
    ("panda", "R-hand", "contact"):
        (0.023808571605097258, 0.017692434551595148, 0.02326553135514746),
    ("panda", "R-hand", "recovered"):
        (0.006913277827948566, 0.0050543391094812476, 0.010307264732610243),
    ("panda", "C-flange", "free"):
        (0.003659859221054218, 0.0034007309680080533, 0.0048670242363723195),
    ("panda", "C-flange", "contact"):
        (0.023950865765070446, 0.019766897127542874, 0.03789744849399813),
    ("panda", "R-flange", "free"):
        (0.003659859221054218, 0.0034007309680080533, 0.0048670242363723195),
    ("panda", "R-flange", "contact"):
        (0.025021919350264495, 0.020657407664938995, 0.039606485726696054),
    ("panda", "R-flange", "recovered"):
        (0.006362275674794677, 0.004882932389989049, 0.009264623966731533),
    ("panda", "C-tool", "free"):
        (0.0038821555462650384, 0.0036812006916026267, 0.0053548383046657655),
    ("panda", "C-tool", "contact"):
        (0.02476887608372958, 0.01924377265641386, 0.02420860472700665),
    ("panda", "R-tool", "free"):
        (0.0038821555462650384, 0.0036812006916026267, 0.0053548383046657655),
    ("panda", "R-tool", "contact"):
        (0.025769471218654555, 0.02002488373034886, 0.0251650224160622),
    ("panda", "R-tool", "recovered"):
        (0.006611203975608196, 0.005091381051836759, 0.009731522915262513),
    ("fr3", "C-hand", "free"):
        (0.004527585437346918, 0.00313463966515915, 0.005912366221221031),
    ("fr3", "C-hand", "contact"):
        (0.025868575135311933, 0.01805289235617513, 0.02563508219834223),
    ("fr3", "R-hand", "free"):
        (0.004527585437346918, 0.00313463966515915, 0.005912366221221031),
    ("fr3", "R-hand", "contact"):
        (0.025823879653612936, 0.018019318034261794, 0.025590178438847297),
    ("fr3", "R-hand", "recovered"):
        (0.007058591835035374, 0.004293917707072135, 0.008170034476664813),
    ("fr3", "C-flange", "free"):
        (0.004082760966257535, 0.002707520105728434, 0.005022818586585492),
    ("fr3", "C-flange", "contact"):
        (0.023275689419287426, 0.017935992093863425, 0.03370976057003526),
    ("fr3", "R-flange", "free"):
        (0.004082760966257535, 0.002707520105728434, 0.005022818586585492),
    ("fr3", "R-flange", "contact"):
        (0.02736789264315142, 0.021323342339824414, 0.040230609806544915),
    ("fr3", "R-flange", "recovered"):
        (0.0065704113887807, 0.0042384625037546805, 0.007385130867599162),
    ("fr3", "C-tool", "free"):
        (0.004290199954525557, 0.0029177127343227314, 0.005430331653671331),
    ("fr3", "C-tool", "contact"):
        (0.026132137655210483, 0.01924508764306539, 0.02652048153561857),
    ("fr3", "R-tool", "free"):
        (0.004290199954525557, 0.0029177127343227314, 0.005430331653671331),
    ("fr3", "R-tool", "contact"):
        (0.02765975276896293, 0.020440291803269922, 0.0280096422275921),
    ("fr3", "R-tool", "recovered"):
        (0.00679077223268805, 0.004405912632813456, 0.007736827068662535),
}
TRACKING_TOL = 1e-10
# The fci.Arm methods a server calls; the served run records each call.
CALLS = ("hold", "hold_desired", "track", "position", "velocity", "cartesian_pose",
         "cartesian_velocity", "begin", "torque", "combined", "refuse", "set_collision_behavior",
         "set_ee", "set_load", "set_joint_impedance", "set_k", "set_cartesian_impedance",
         "recover", "step", "finish")
FIELDS = ("q", "dq", "applied", "published", "load")
failures = {"repeatability": [], "feedback": [], "tracking": []}


def check(criterion, ok, what):
    print(("ok    " if ok else "FAIL  ") + f"[{criterion}] {what}")
    if not ok:
        failures[criterion].append(what)
    return bool(ok)


class Calls:
    """The served Arm's method calls, in order, and for each message ID sent the number of calls
    made before it was serialized. One lock orders every call and serialization."""

    def __init__(self):
        self.calls, self.at, self.lock = [], {}, threading.RLock()

    def __call__(self, server, capture):
        arm = server.arm
        for name in CALLS:
            setattr(arm, name, self._wrap(name, getattr(arm, name)))
        rs = server._server
        serialize = rs._get_state_bytes  # the Capture's

        def wrapped():
            with self.lock:
                self.at[rs._FrankaServer__message_id] = len(self.calls)
                return serialize()

        rs._get_state_bytes = wrapped

    def _wrap(self, name, method):
        def call(*args, **kwargs):
            with self.lock:
                self.calls.append((name, copy.deepcopy(args), copy.deepcopy(kwargs)))
                return method(*args, **kwargs)
        return call


def arm_leg(attachment, calls, needed):
    """A fresh Arm on the scene, given the calls; its state after each needed number of
    calls."""
    arm = fci.Arm(fb.ROBOT, model=fb.scene(attachment, TABLE[attachment]),
                  **fb.ATTACH[attachment])
    states = {0: arm.state()} if 0 in needed else {}
    for i, (name, args, kwargs) in enumerate(calls, 1):
        getattr(arm, name)(*args, **kwargs)
        if i in needed:
            states[i] = arm.state()
    return arm, states


def native_leg(attachment, calls):
    """The session with Motion, TorqueControl and JointImpedance alone (see the docstring).
    Returns one row per period: kind, q, dq, applied, published, load (None in a Motion
    period), q_d and dq_d (None in a torque period); and, if a control ended other than running,
    finished or on the reflex, how (the session stops there: a repeatability failure)."""
    robot, hand = fb.ROBOT, attachment == "hand"
    site = fb.ATTACH[attachment].get("reflex_site")
    model = fb.scene(attachment, TABLE[attachment])
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)

    def profile(upper, armed):
        config = mj_franka.models.config(robot, hand)
        if site is not None:
            config.reflex_site = site
        config.reflex_thresholds = [float(x) for x in upper]
        config.reflex = armed
        config.reflex_offset = [float(x) for x in offset]
        return mj_franka.Panda(model, config)

    def k_offset(ne_t_ee):
        """setEE moves K = EE (#131): its origin in the reflex site's frame, from the robot
        model's kinematics (CartesianMotion.forward) and MuJoCo's site pose at the arm's joints."""
        if np.array_equal(ne_t_ee, np.eye(4)):
            return np.zeros(3)
        config = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)
        if not hand:
            config.F_T_NE = np.eye(4)
        config.NE_T_EE = np.ascontiguousarray(ne_t_ee)
        o_t_ee = np.asarray(mj_franka.CartesianMotion(profile(upper, True), config).forward(
            data.qpos[:7].copy()))
        scratch = mujoco.MjData(model)
        scratch.qpos[:] = data.qpos
        mujoco.mj_kinematics(model, scratch)
        sid = model.site(site or mj_franka.models.config(robot, hand).reflex_site).id
        return scratch.site_xmat[sid].reshape(3, 3).T @ (o_t_ee[:3, 3] - scratch.site_xpos[sid])

    offset = np.zeros(3)

    upper = list(mj_franka.models.config(robot, hand).reflex_thresholds)
    # The finishing command is the last step before a finish().
    finishing = set()
    last = None
    for i, (name, _, _) in enumerate(calls):
        if name == "step":
            last = i
        elif name == "finish" and last is not None:
            finishing.add(last)
    zero = np.zeros(7)
    command = ("hold", data.qpos[:7].copy())
    control, kind, restart, in_reflex, held = None, None, True, False, None
    rows = []
    for i, (name, args, kwargs) in enumerate(calls):
        if name == "set_collision_behavior":
            upper = list(args[1]) + list(args[3])
            restart = True
        elif name == "begin":
            restart = True
        elif name == "position":
            command = ("position", np.array(args[0], dtype=float))
        elif name == "torque":
            # The tau_J_d the client read: the robot's rate check starts from it (#134).
            basis = args[1] if len(args) > 1 else kwargs.get("tau_J_d")
            command = ("torque", np.array(args[0], dtype=float), basis)
        elif name == "hold":
            q = args[0] if args else kwargs.get("q")
            command = ("hold", data.qpos[:7].copy() if q is None else np.array(q, dtype=float))
        elif name == "recover":
            in_reflex, restart = False, True
            command = ("hold", data.qpos[:7].copy())
        elif name == "set_ee":
            # Kinematics, and K for the thresholds (#131): a change of K starts a fresh control.
            moved = k_offset(fci._matrix(args[0]))
            if not np.array_equal(moved, offset):
                offset, restart = moved, True
        elif name == "finish":
            pass  # the Arm's finish check: no effect on the physics
        elif name != "step":
            raise ValueError(f"the native leg does not take {name}")
        if name != "step":
            continue
        want = "reflex" if in_reflex else command[0]
        if control is None or restart or want != kind:
            if want == "reflex":
                control, held = mj_franka.JointImpedance(profile(upper, False)), data.qpos[:7].copy()
            elif want == "hold":
                control = mj_franka.JointImpedance(profile(upper, True))
            elif want == "position":
                config = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION)
                config.cutoff_frequency, config.limit_rate = 1000.0, False
                control = mj_franka.Motion(profile(upper, True), config)
            else:
                control = mj_franka.TorqueControl(profile(upper, True), mj_franka.TorqueConfig(
                    limit_rate=False, cutoff_frequency=1000.0))
            if want == "torque":
                control.start(data, command[2])
            else:
                control.start(data)
            kind, restart = want, False
        if want == "position":
            p = control.step(data, command[1], i in finishing)
            row = (p.q, p.dq, p.tau, p.tau, None, p.q_d, p.dq_d)
        elif want == "torque":
            p = control.step(data, command[1])
            row = (p.q, p.dq, p.applied, p.published, p.load, None, None)
        else:
            target = held if want == "reflex" else command[1]
            p = control.step(data, target, zero)
            row = (p.q, p.dq, p.tau, p.tau, p.load, p.q_d, p.dq_d)
        rows.append((want, *(None if v is None else np.array(v, dtype=float) for v in row)))
        if p.status == mj_franka.MotionStatus.REFLEX:
            in_reflex = True
        elif p.status not in (mj_franka.MotionStatus.RUNNING, mj_franka.MotionStatus.FINISHED):
            return rows, f"native {want} period {len(rows) - 1}: {p.status.name}"
    return rows, None


def native_digest(rows):
    h = hashlib.sha256()
    for row in rows:
        h.update(row[0].encode())
        for v in row[1:]:
            h.update(b"-" if v is None else v.tobytes())
    return h.hexdigest()


def served_rows(log):
    """The served log, one row per period: kind, and each logged field."""
    out = []
    for seg in log["segments"]:
        kind = seg["kind"]
        rows = seg["rows"]
        for k in range(len(rows["q"])):
            out.append((kind, {f: np.asarray(rows[f][k]) for f in (*FIELDS, "command", "tag")}))
    return out


KINDS = {"position": fci.JOINT, "hold": fci.JOINT, "torque": fci.TORQUE, "reflex": fci.REFLEX}


def native_vs_served(native, served):
    """The first (period, field) where native differs from the served log, or None."""
    for k, (row, (kind, s)) in enumerate(zip(native, served)):
        want, q, dq, applied, published, load, q_d, dq_d = row
        if KINDS[want] != kind:
            return (k, f"kind {want} vs {kind}")
        pairs = [("q", q, s["q"]), ("dq", dq, s["dq"]), ("applied", applied, s["applied"]),
                 ("published", published, s["published"])]
        if load is not None:
            pairs.append(("load", load, s["load"]))
        if q_d is not None:
            pairs += [("q_d", q_d, s["command"][:7]), ("dq_d", dq_d, s["command"][7:])]
        for field, a, b in pairs:
            if not np.array_equal(a, b):
                return (k, field)
    if len(native) != len(served):
        return (min(len(native), len(served)), f"periods {len(native)} vs {len(served)}")
    return None


def arm_vs_served(arm_log, log):
    """The first difference between the in-process Arm's log and the served one, or None."""
    a, b = arm_log["segments"], log["segments"]
    if len(a) != len(b):
        return ("segments", len(a), len(b))
    for i, (x, y) in enumerate(zip(a, b)):
        if x["kind"] != y["kind"]:
            return (i, "kind")
        if not np.array_equal(x["start"], y["start"]):
            return (i, "start")
        for f in (*FIELDS, "command", "tag"):
            if not np.array_equal(np.array(x["rows"][f]), np.array(y["rows"][f])):
                return (i, f)
    return None


def in_process(kept, calls, states):
    """Every state the client read against the in-process Arm's, cast to the wire's type."""
    wire, capture = kept["wire"], kept["capture"]
    _, mids, read = kept["client"]
    first, n = fb.First(), 0
    for i, mid in enumerate(mids):
        mid = int(mid)
        if mid not in capture.sent:
            continue
        s = states[calls.at[mid]]
        n += 1
        for f in fb.ARM:
            first.add(mid, f, read[f][i], wire.cast(np.ravel(s[f])))
        if s["_desired"] is not None:
            for f, v in zip(fb.DESIRED, s["_desired"]):
                first.add(mid, f, read[f][i], wire.cast(v))
    return n, first


def poses(model, qs, f_t_ee):
    return [p @ f_t_ee for p in fb.flange_poses(model, qs)]


def errors(model, q, target, f_t_ee):
    """max |q - target|, position and orientation errors of the pose, over the periods."""
    a, b = poses(model, q, f_t_ee), poses(model, target, f_t_ee)
    return (float(np.max(np.abs(np.asarray(q) - np.asarray(target)))),
            max(float(np.linalg.norm(x[:3, 3] - y[:3, 3])) for x, y in zip(a, b)),
            max(fb.rotation_error(x[:3, :3], y[:3, :3]) for x, y in zip(a, b)))


def press_goals(meta, mids, read, steps):
    """The client's press target for each state it read in the press, by message ID: the rule
    of tests/fci_feedback_libfranka_client.py's press() (the C++ client's is the same)."""
    offset = np.array(client.PRESS)
    goals, start, counted = {}, None, 0
    for i in np.flatnonzero(np.array(meta["phase"]) == "press"):
        if counted >= steps:
            break
        q = read["q"][i]
        if start is None:
            start = q
        if counted or not np.array_equal(q, start):
            counted += 1
        goals[int(mids[i])] = start + offset * min(
            1.0, (counted + 1) * 1e-3 * client.RATE / np.max(np.abs(offset)))
    return goals


def tracking(kept, reflex):
    """Per phase: (max |q - target|, position, orientation) and the number of periods."""
    server, model = kept["server"], kept["model"]
    meta, mids, read = kept["client"]
    f_t_ee = fb.mat(server.arm.state()["F_T_EE"])
    goals = press_goals(meta, mids, read, fb.REFLEX_STEPS if reflex else fb.STEPS)
    out, after_reflex = {}, False
    for seg in server.arm.log["segments"]:
        rows = seg["rows"]
        q = np.array(rows["q"])
        if seg["kind"] == fci.JOINT and seg.get("generator") == fci.POSITION:
            phase = "recovered" if after_reflex else "free"
            target = np.array(rows["command"])[:, :7]
        elif seg["kind"] == fci.TORQUE:
            phase = "contact"
            keep = [k for k, t in enumerate(rows["tag"]) if int(t) in goals]
            q, target = q[keep], np.array([goals[int(rows["tag"][k])] for k in keep])
        else:
            after_reflex |= seg["kind"] == fci.REFLEX
            continue
        if phase in out or not len(q):
            raise RuntimeError(f"phase {phase} twice, or empty")
        out[phase] = (*errors(model, q, target, f_t_ee), len(q))
    return out


def run(name, attachment, reflex):
    calls, kept = Calls(), {}
    before = len(fb.failures)
    result = fb.compare(name, attachment=attachment, reflex=reflex, table=TABLE[attachment],
                        on_serve=calls, keep=kept)
    compare_failed = fb.failures[before:]
    # Not the number of calls or of states read: the paused states read, and the server's holds
    # while idle, depend on the wall clock.
    out = {"attachment": attachment, "table_raise": TABLE[attachment],
           "periods": int(kept["server"].counts["steps"])}
    if kept["client"] is None:
        check("feedback", False, f"{name}: no client report")
        return out
    log = kept["server"].arm.log

    # 1 repeatability
    native, ended = native_leg(attachment, calls.calls)
    again, _ = native_leg(attachment, calls.calls)
    digest = native_digest(native)
    served = served_rows(log)
    first_native = native_vs_served(native, served)
    arm, states = arm_leg(attachment, calls.calls, set(calls.at.values()))
    first_arm = arm_vs_served(arm.log, log)
    reflexes = [k for k, (kind, _) in enumerate(served) if kind == fci.REFLEX][:1]
    out["repeatability"] = {
        "native_digest": digest, "native_runs_equal": digest == native_digest(again),
        "native_ended": ended, "native_vs_served_first": first_native,
        "arm_vs_served_first": first_arm,
        "served_digest": fb.digest(fb.rows_of(log)), "first_reflex_period": reflexes}
    check("repeatability", digest == native_digest(again),
          f"{name} native: two runs equal ({len(native)} periods)")
    check("repeatability", first_native is None and ended is None,
          f"{name} served: native equals the served Arm's log; first difference {first_native}"
          + ("" if ended is None else f"; {ended}"))
    check("repeatability", first_arm is None,
          f"{name} Arm: the in-process Arm equals the served Arm's log; first difference "
          f"{first_arm}")

    # 2 feedback
    n, first = in_process(kept, calls, states)
    out["feedback"] = {"compare_failed": compare_failed,
                       # the field only: a message ID depends on the wall clock
                       "in_process_first": None if first.first is None else first.first[1],
                       "in_process_max": {k: v for k, v in sorted(first.max.items())},
                       "contact": result.get("contact"), "reflex": result.get("reflex"),
                       "press_end_O_F_z": result.get("press_end_O_F_z"),
                       "max_q_d_minus_q": result.get("max_q_d_minus_q"),
                       "model_passes": result.get("model", {}).get("passes")}
    if compare_failed:
        failures["feedback"].extend(compare_failed)
    check("feedback", first.first is None,
          f"{name} in process: {n} states read equal the in-process Arm's, cast to the wire; "
          f"first mismatch {first.first}")
    if not reflex:
        fz = result.get("press_end_O_F_z")
        check("feedback", result.get("contact") and not result.get("reflex")
              and fz is not None and fz < -1.0,
              f"{name} sign ({attachment}): contact flag {result.get('contact')}, reflex "
              f"{result.get('reflex')}, O_F_ext_hat_K z at the press's end {fz} N")

    # 3 tracking
    phases = tracking(kept, reflex)
    want = ("free", "contact", "recovered") if reflex else ("free", "contact")
    check("tracking", sorted(phases) == sorted(want), f"{name} phases: {sorted(phases)}")
    out["tracking"] = {}
    for phase, (e_q, e_p, e_r, periods) in phases.items():
        bound = BOUNDS[phase]
        out["tracking"][phase] = {"periods": periods, "q": e_q, "position": e_p,
                                  "orientation": e_r}
        check("tracking", e_q <= bound[0] and e_p <= bound[1] and e_r <= bound[2],
              f"{name} {phase}: max |q - target| {e_q:.3e} rad, position {e_p:.3e} m, "
              f"orientation {e_r:.3e} rad ({periods} periods; bounds {bound})")
        ref = TRACKING.get((fb.ROBOT, name, phase))
        if ref is None:
            check("tracking", False, f"{name} {phase}: no regression reference")
        else:
            diff = max(abs(a - b) for a, b in zip((e_q, e_p, e_r), ref))
            check("tracking", diff <= TRACKING_TOL,
                  f"{name} {phase}: within {TRACKING_TOL} of the reference")
    return out


def main():
    if len(sys.argv) not in (2, 5) or (len(sys.argv) == 5 and sys.argv[2:4] != ["--robot",
                                                                               "panda"]):
        sys.exit(__doc__)
    if len(sys.argv) == 5:
        fb.ROBOT, fb.CLIENT = "panda", sys.argv[4]
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "robot": fb.ROBOT, "protocol": fb.fs.PROTOCOLS[fb.ROBOT], "cases": {}}
    s = fci.Arm(fb.ROBOT).state()
    fb.HAND_EE.update({f: np.ravel(s[f]).astype(float) for f in ("m_ee", "F_x_Cee", "I_ee",
                                                                  "F_T_NE")})
    for name, attachment, reflex in CASES:
        report["cases"][name] = run(name, attachment, reflex)
    report["criteria"] = {k: not v for k, v in failures.items()}
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"criteria {report['criteria']}; {sum(map(len, failures.values()))} failures")
    sys.exit(1 if any(failures.values()) else 0)


if __name__ == "__main__":
    main()
