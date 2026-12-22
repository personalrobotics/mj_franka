"""Contact flags and the collision reflex at the stiffness frame K (#131), on fci.Arm, both arms.

    python tests/test_fci_stiffness_frame.py <report.json>

Needs only the installed package (and examples/mounted_tool.py for the pusher). No FCI server:
the test plays the server's part, as tests/test_fci_core.py does.

The robot (libfranka 0.21.3, robot_state.h): cartesian_contact and cartesian_collision are
"derived from the estimated external wrench" and the setCollisionBehavior thresholds, with
"@see RobotState::O_F_ext_hat_K for the underlying wrench estimate": the wrench at K, in the base
frame's axes. K is O_T_EE EE_T_K (setK), and EE is O_T_F F_T_NE NE_T_EE (setEE). So only K's
origin matters to the thresholds, not its orientation.

The press: tests/test_fci_core.py's table and its client's torque law (K 600, D 50, plus
Coriolis), lowering joint 2's target at 0.01 rad/s from period 500, until the reflex or 12000
periods. Thresholds: joints and forces 1e3 (lower and upper), so neither trips; moments lower
LOWER_M and upper UPPER_M (N m). EE_T_K: K 10 cm along EE's x, 2 cm along its y, -5 cm along
its z, turned 90 degrees about its z.

Cases, on each arm:
  H    the hand; setK
  HE   the hand; setEE (NE_T_EE: 1, -2, 5 cm, turned 30 degrees about z then 20 about x), setK
  T    examples/mounted_tool.py's pusher on the bare flange (reflex_site "wrench_ref"); setEE
       to its TCP; setK
  I    the hand, no setK or setEE, then setK with the identity: the default
Planted defects, each an Arm whose offset is wrong in one way, on H, HE and T:
  P1   the site: no offset (the thresholds at the reflex site, as before #131)
  P2   sign: the offset negated
  P3   frame: the offset given in world axes, not the site's
  P5   setEE ignored: K taken as EE_T_K from the site, as if the site were EE

The oracle: a native TorqueControl on the profile's own config (the wrench at the reflex site,
the estimator every earlier report checks), thresholds out of reach, fed the subject's logged
torques from the segment's start state: per period its wrench at the site, and the site's pose
the step used. K's origin is computed apart from the Arm: MuJoCo's link7 pose, 0.107 m along
its z to the flange, then F_T_NE (the Arm's published, libfranka's constant), NE_T_EE and
EE_T_K. The predicted wrench at K: the site's force, and its moment less r x f, r from the site
to K. The physics does not depend on where the wrench is taken, so the oracle's steps are the
subject's until the subject's reflex.

Declared on #131 before the first run:
  offset     the Arm's offset (in the site's frame) puts K where the oracle's kinematics does,
             within 1e-12 m
  wrench     every period of the press, the wrench the thresholds see (the logged load) equals
             the predicted wrench at K: force and moment within 1e-9 x max(1, |f|), the
             joint torques bitwise
  contact    every published cartesian_contact equals |predicted| > LOWER_M (moments) and 0
             (forces), except at periods within 1e-9 x max(1, |f|) of a threshold (counted,
             reported)
  reflex     the press ends on the reflex at the first period where a predicted moment
             exceeds UPPER_M, with cartesian_collision set on exactly those channels
  discriminates  the same prediction at the site, and with the moment in K's axes (the
             K_F_ext_hat_K hypothesis), each gives a different contact sequence or reflex period
             from the one at K
  native     a native TorqueControl whose PandaConfig.reflex_offset is the Arm's, fed the logged
             torques, gives the subject's q, dq, applied torque and load bitwise and stops on
             the reflex at the same period
  replay     fci.replay(log) bitwise
  defects    P1, P2, P3 and P5 each fail `wrench` in H, HE and T
  default    I: every segment's offset is zero; a checkpoint on the profile is compatible with
             an explicit zero offset and refused by a 1 mm one (config_id); the trace equals a
             native TorqueControl's on the profile's config, bitwise; setK with the identity
             afterwards leaves the offset zero and starts no segment
  segments   after setK, a joint hold, a torque segment, a combined segment (#97) and a joint
             generator under the internal Cartesian impedance controller (#96) each run with
             the Arm's offset; the #96 segment's stiffness frame is the same EE_T_K
  repeat     two runs give the same report byte for byte (the CI compares them)

Writes the report (deterministic) and exits 1 on any failure.
"""

import hashlib
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "examples"))
import mounted_tool as tool  # noqa: E402  (the pusher)

KP, KD = 600.0, 50.0
LOWER_M, UPPER_M = 0.5, 1.5
BIG = 1e3
PERIODS = 12000
TOL = 1e-9


def transform(r, p):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, p
    return t


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


EE_T_K = transform(rz(np.pi / 2), [0.10, 0.02, -0.05])
NE_T_EE = transform(rz(np.radians(30)) @ rx(np.radians(20)), [0.01, -0.02, 0.05])
TCP = transform(tool.TCP_ROT, tool.TCP_POS)
DEFECTS = ("P1", "P2", "P3", "P5")

failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what, flush=True)
    if not ok:
        failures.append(what)
    return ok


def scene(robot, hand):
    if hand:
        spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
    else:
        spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot, hand=False)))
        flange = spec.site("flange")
        body = spec.body("link7").add_body(
            name="pusher", pos=flange.pos, quat=flange.quat, gravcomp=1, explicitinertial=True,
            mass=tool.MASS, ipos=tool.COM, inertia=tool.INERTIA)
        body.add_geom(name="pusher", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                      size=[tool.RADIUS, tool.LENGTH / 2, 0], pos=[0, 0, tool.LENGTH / 2],
                      contype=2, conaffinity=1)
        body.add_site(name="wrench_ref", pos=tool.WRENCH_POS, size=[0.002] * 3)
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
    return spec.compile()


class Defective(fci.Arm):
    """An Arm whose K offset is wrong in one planted way."""

    def __init__(self, defect, *args, **kwargs):
        self._defect = defect
        super().__init__(*args, **kwargs)

    def _move_k(self):
        super()._move_k()
        if not np.any(self._reflex_offset):
            return
        o = self._reflex_offset
        if self._defect == "P1":
            o = np.zeros(3)
        elif self._defect == "P2":
            o = -o
        elif self._defect == "P3":
            o = site_pose(self.model, self.data.qpos, self._site())[0] @ o
        elif self._defect == "P5":
            o = self._ee_t_k[:3, 3].copy()
        self._reflex_offset = o
        self._restart = True

    def _site(self):
        return fci._config(self.robot, self._hand_model, self._reflex_site).reflex_site


def site_pose(model, qpos, site):
    data = mujoco.MjData(model)
    data.qpos[:] = qpos
    mujoco.mj_kinematics(model, data)
    i = model.site(site).id
    return data.site_xmat[i].reshape(3, 3).copy(), data.site_xpos[i].copy()


def k_offset(arm, site, ne_t_ee, ee_t_k):
    """K's origin in the site's frame, from MuJoCo's link7 and the published F_T_NE."""
    m = arm.model
    data = mujoco.MjData(m)
    data.qpos[:] = arm.data.qpos
    mujoco.mj_kinematics(m, data)
    b = m.body("link7").id
    rot = data.xmat[b].reshape(3, 3)
    o_t_f = transform(rot, data.xpos[b] + 0.107 * rot[:, 2])
    o_t_k = o_t_f @ fci._matrix(arm.state()["F_T_NE"]) @ ne_t_ee @ ee_t_k
    i = m.site(site).id
    return data.site_xmat[i].reshape(3, 3).T @ (o_t_k[:3, 3] - data.site_xpos[i])


def k_rotation(arm, site, ne_t_ee, ee_t_k):
    """K's axes in the site's frame, as k_offset computes K's origin."""
    m = arm.model
    data = mujoco.MjData(m)
    data.qpos[:] = arm.data.qpos
    mujoco.mj_kinematics(m, data)
    b = m.body("link7").id
    o_t_f = transform(data.xmat[b].reshape(3, 3), data.xpos[b])
    o_r_k = (o_t_f @ fci._matrix(arm.state()["F_T_NE"]) @ ne_t_ee @ ee_t_k)[:3, :3]
    return data.site_xmat[m.site(site).id].reshape(3, 3).T @ o_r_k


def press(arm, ne_t_ee=None, ee_t_k=None):
    """The press on arm, after the settings: its published flags, per period."""
    lower = [BIG] * 7, [BIG] * 3 + [LOWER_M] * 3
    upper = [BIG] * 7, [BIG] * 3 + [UPPER_M] * 3
    arm.set_collision_behavior(lower[0], upper[0], lower[1], upper[1])
    if ne_t_ee is not None:
        arm.set_ee(fci._cols(ne_t_ee))
    if ee_t_k is not None:
        arm.set_k(fci._cols(ee_t_k))
    target = arm.state()["q"].copy()
    flags = []
    for k in range(PERIODS):
        if k >= 500:
            target[1] += 1e-5
        s = arm.state()
        arm.torque(KP * (target - s["q"]) - KD * s["dq"]
                   + arm.data.qfrc_bias[:7] - arm.data.qfrc_gravcomp[:7])
        s = arm.step(k)
        flags.append((s["cartesian_contact"].copy(), s["cartesian_collision"].copy(),
                      s["joint_contact"].copy(), s["_reflex"]))
        if s["_reflex"]:
            break
    return flags


def oracle(arm, segment, config):
    """The segment's logged torques through a native TorqueControl on config (thresholds out
    of reach): per period the 13 loads and the site's pose that step used."""
    model = arm.model
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], fci._STATE)
    mujoco.mj_forward(model, data)
    config.reflex_thresholds = [1e12] * 13
    control = mj_franka.TorqueControl(
        mj_franka.Panda(model, config),
        mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0))
    control.start(data)
    sid = model.site(config.reflex_site).id
    loads, rots = [], []
    for command in np.array(segment["rows"]["command"]):
        rots.append(data.site_xmat[sid].reshape(3, 3).copy())
        loads.append(np.array(control.step(data, command[:7]).load))
    return np.array(loads), np.array(rots)


def predict(loads, rots, offset):
    """The site's loads with the moment taken about offset (site frame): m - (R o) x f."""
    r = rots @ offset
    out = loads.copy()
    out[:, 10:13] = loads[:, 10:13] - np.cross(r, loads[:, 7:10])
    return out


def in_k_axes(pred, rot_k):
    """The K_F hypothesis: the wrench at K in K's axes (rot_k: O_R_K per period)."""
    out = pred.copy()
    out[:, 7:10] = np.einsum("nji,nj->ni", rot_k, pred[:, 7:10])
    out[:, 10:13] = np.einsum("nji,nj->ni", rot_k, pred[:, 10:13])
    return out


def outcome(pred):
    """(contact per period over the six wrench channels, first period over upper, channels)."""
    lower = np.array([BIG] * 3 + [LOWER_M] * 3)
    upper = np.array([BIG] * 7 + [BIG] * 3 + [UPPER_M] * 3)
    contact = np.abs(pred[:, 7:]) > lower
    over = np.abs(pred) > upper
    hit = np.nonzero(np.any(over, axis=1))[0]
    first = int(hit[0]) if len(hit) else None
    return contact, first, (np.nonzero(over[first])[0].tolist() if first is not None else [])


def native(arm, segment, offset):
    """A native TorqueControl with reflex_offset = offset and the segment's thresholds, fed the
    logged torques: (bitwise equal, steps run, stopped on the reflex)."""
    model = arm.model
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], fci._STATE)
    config = fci._config(arm.robot, arm._hand_model, arm._reflex_site)
    config.reflex_thresholds = [float(x) for x in segment["upper"]]
    config.reflex_offset = [float(x) for x in offset]
    control = mj_franka.TorqueControl(
        mj_franka.Panda(model, config),
        mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0))
    control.start(data)
    rows = segment["rows"]
    n = 0
    for k, command in enumerate(rows["command"]):
        r = control.step(data, command[:7])
        n += 1
        for field, value in (("q", r.q), ("dq", r.dq), ("applied", r.applied),
                             ("load", r.load)):
            if not np.array_equal(np.asarray(value), rows[field][k]):
                return False, n, False
        if control.status != mj_franka.MotionStatus.RUNNING:
            break
    return True, n, control.status == mj_franka.MotionStatus.REFLEX


def digest(arm):
    h = hashlib.sha256()
    for seg in arm.log["segments"]:
        for field in ("command", "q", "dq", "applied", "load"):
            h.update(np.ascontiguousarray(np.array(seg["rows"][field])).tobytes())
    return h.hexdigest()


def case(robot, name, report):
    hand = name != "T"
    model = scene(robot, hand)
    site = "grasp" if hand else "wrench_ref"
    ne_t_ee = {"H": None, "HE": NE_T_EE, "T": TCP}[name]

    def make(defect=None):
        kwargs = {} if hand else {"hand": False, "reflex_site": "wrench_ref"}
        if defect:
            return Defective(defect, robot, model=model, **kwargs)
        return fci.Arm(robot, model=model, **kwargs)

    arm = make()
    flags = press(arm, ne_t_ee, EE_T_K)
    tag = f"{robot} {name}"
    seg = arm.log["segments"][-2] if arm.log["segments"][-1]["kind"] == fci.REFLEX \
        else arm.log["segments"][-1]
    want_o = k_offset(arm, site, np.eye(4) if ne_t_ee is None else ne_t_ee, EE_T_K)
    got_o = np.array(seg["reflex_offset"])
    err_o = float(np.abs(got_o - want_o).max())
    check(err_o <= 1e-12 and np.array_equal(
        np.array(seg["panda"].config.reflex_offset), got_o),
        f"{tag} offset: {np.round(got_o, 6).tolist()} m, {err_o:.1e} from the oracle's")

    config = fci._config(robot, hand, None if hand else "wrench_ref")
    loads, rots = oracle(arm, seg, config)
    rows = np.array(seg["rows"]["load"])
    n = len(rows)
    pred = predict(loads[:n], rots[:n], want_o)
    scale = np.maximum(1.0, np.linalg.norm(pred[:, 7:10], axis=1))
    werr = float((np.abs(rows[:, 7:] - pred[:, 7:]).max(axis=1) / scale).max())
    joints = np.array_equal(rows[:, :7], loads[:n, :7])
    check(werr <= TOL and joints,
          f"{tag} wrench: {n} periods, at K within {werr:.1e} x max(1, |f|); joint torques "
          f"bitwise {joints}; peak |m| at K {np.abs(pred[:, 10:]).max():.3f} N m, |f| "
          f"{np.linalg.norm(pred[:, 7:10], axis=1).max():.2f} N")

    contact, first, channels = outcome(pred)
    lower = np.array([BIG] * 3 + [LOWER_M] * 3)
    near = np.any(np.abs(np.abs(pred[:, 7:]) - lower) <= TOL * scale[:, None], axis=1)
    seen = np.array([f[0] for f in flags[:n]]) != 0
    agree = np.all(seen[~near] == contact[~near])
    first_seen = next((k for k, f in enumerate(seen) if f.any()), None)
    check(bool(agree), f"{tag} contact: published flags equal the prediction at {n - near.sum()}"
          f" periods ({int(near.sum())} within tolerance of a threshold); first at {first_seen}")

    reflexed = flags[-1][3]
    collision = [7 + int(i) for i in np.nonzero(flags[-1][1])[0]]
    check(reflexed and first == n - 1 and collision == channels,
          f"{tag} reflex: at period {n - 1 if reflexed else None} (predicted {first}), "
          f"cartesian_collision on {collision} (predicted {channels})")

    site_pred = predict(loads[:n], rots[:n], np.zeros(3))
    s_contact, s_first, _ = outcome(site_pred)
    # O_R_K per period: the site's rotation that step, times site_R_K (rigid on link7).
    site_r_k = k_rotation(arm, site, np.eye(4) if ne_t_ee is None else ne_t_ee, EE_T_K)
    rot_k = rots[:n] @ site_r_k
    k_contact, k_first, _ = outcome(in_k_axes(pred, rot_k))
    differs_site = s_first != first or not np.array_equal(s_contact, contact)
    differs_k = k_first != first or not np.array_equal(k_contact, contact)
    check(differs_site and differs_k,
          f"{tag} discriminates: at the site the reflex at {s_first}, first contact at "
          f"{first_contact(s_contact)}; in K's axes {k_first}, {first_contact(k_contact)}; "
          f"at K {first}, {first_contact(contact)}")

    equal, steps, stopped = native(arm, seg, got_o)
    check(equal and stopped and steps == n,
          f"{tag} native: reflex_offset {'bitwise' if equal else 'differs'}, {steps} steps, "
          f"reflex {stopped}")
    equal, where = fci.replay(arm.log, model)
    check(equal, f"{tag} replay: {'bitwise' if equal else where}")

    detected = {}
    for defect in DEFECTS:
        bad = make(defect)
        press(bad, ne_t_ee, EE_T_K)
        bseg = bad.log["segments"][-2] if bad.log["segments"][-1]["kind"] == fci.REFLEX \
            else bad.log["segments"][-1]
        brows = np.array(bseg["rows"]["load"])
        bl, br = oracle(bad, bseg, fci._config(robot, hand, None if hand else "wrench_ref"))
        m = len(brows)
        bpred = predict(bl[:m], br[:m], want_o)
        bscale = np.maximum(1.0, np.linalg.norm(bpred[:, 7:10], axis=1))
        berr = float((np.abs(brows[:, 7:] - bpred[:, 7:]).max(axis=1) / bscale).max())
        detected[defect] = berr > TOL
        check(berr > TOL, f"{tag} defect {defect}: wrench fails, {berr:.2e} x max(1, |f|) "
              f"(reflex at {m - 1 if bad.state()['_reflex'] else None})")
    report[robot][name] = {
        "offset": [round(x, 12) for x in got_o.tolist()], "periods": n, "reflex_period": first,
        "collision": channels, "first_contact": first_seen, "near_threshold": int(near.sum()),
        "site": {"reflex_period": s_first, "first_contact": first_contact(s_contact)},
        "k_axes": {"reflex_period": k_first, "first_contact": first_contact(k_contact)},
        "defects_detected": detected, "trace_sha256": digest(arm)}


def first_contact(contact):
    hit = np.nonzero(np.any(contact, axis=1))[0]
    return int(hit[0]) if len(hit) else None


def default(robot, report):
    model = scene(robot, True)
    arm = fci.Arm(robot, model=model)
    press(arm)
    segs = arm.log["segments"]
    zero = all(not np.any(s["reflex_offset"]) for s in segs)
    # Identity: a checkpoint under the profile is restored by a zero offset, refused under K.
    profile = mj_franka.Panda(model, fci._config(robot, True, None))
    ckpt = mj_franka.Checkpoint.from_state(
        profile, fci._world(arm.model, arm.data), np.zeros(36))
    zeroed, moved = fci._config(robot, True, None), fci._config(robot, True, None)
    zeroed.reflex_offset = [0.0, 0.0, 0.0]
    moved.reflex_offset = [0.0, 0.0, 1e-3]
    same_id = (ckpt.compatible(mj_franka.Panda(model, zeroed))
               and not ckpt.compatible(mj_franka.Panda(model, moved)))
    torque = next(s for s in segs if s["kind"] == fci.TORQUE)
    config = fci._config(robot, True, None)
    config.reflex_thresholds = [float(x) for x in torque["upper"]]
    model2 = arm.model
    data = mujoco.MjData(model2)
    mujoco.mj_setState(model2, data, torque["start"], fci._STATE)
    control = mj_franka.TorqueControl(
        mj_franka.Panda(model2, config),
        mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0))
    control.start(data)
    bitwise = True
    for k, command in enumerate(torque["rows"]["command"]):
        r = control.step(data, command[:7])
        for field, value in (("q", r.q), ("dq", r.dq), ("applied", r.applied),
                             ("load", r.load)):
            bitwise &= np.array_equal(np.asarray(value), torque["rows"][field][k])
    n = len(segs)
    arm.set_k(fci._cols(np.eye(4)))
    unchanged = not np.any(arm._reflex_offset) and not arm._restart
    check(zero and same_id and bitwise and unchanged,
          f"{robot} default: offsets zero {zero}; a checkpoint's config_id takes a zero offset "
          f"and refuses one of 1 mm {same_id} ({ckpt.config_id:016x}); native on the profile's "
          f"config bitwise {bitwise}; "
          f"setK(identity) restarts nothing {unchanged} ({n} segments)")
    report[robot]["I"] = {"trace_sha256": digest(arm), "segments": n}


def segments(robot, report):
    """After setK, each segment kind runs with the Arm's offset (#96, #97)."""
    arm = fci.Arm(robot)
    arm.set_k(fci._cols(EE_T_K))
    q = arm.state()["q"].copy()
    for _ in range(5):
        arm.step()
    arm.torque(np.zeros(7))
    for _ in range(5):
        arm.step()
    arm.begin()
    for _ in range(5):
        arm.combined(fci.POSITION, q, None, np.zeros(7))
        arm.step()
    arm.begin(cartesian_impedance=True)
    for _ in range(5):
        arm.position(q)
        arm.step()
    kinds = [s["kind"] for s in arm.log["segments"]]
    offsets = [np.array_equal(np.array(s["panda"].config.reflex_offset), arm._reflex_offset)
               for s in arm.log["segments"]]
    ci = [s for s in arm.log["segments"] if s["kind"] == fci.CARTESIAN_IMPEDANCE]
    frame = bool(ci) and all(np.array_equal(s["ee_t_k"], EE_T_K) for s in ci)
    equal, _ = fci.replay(arm.log, arm._base)
    check(kinds == [fci.JOINT, fci.TORQUE, fci.COMBINED, fci.CARTESIAN_IMPEDANCE]
          and all(offsets) and np.any(arm._reflex_offset) and frame and equal,
          f"{robot} segments: {kinds}, each with the Arm's offset {offsets}; the #96 segment's "
          f"stiffness frame is EE_T_K {frame}; replay {'bitwise' if equal else 'differs'}")
    report[robot]["segments"] = kinds


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__}
    for robot in ("panda", "fr3"):
        report[robot] = {}
        for name in ("H", "HE", "T"):
            case(robot, name, report)
        default(robot, report)
        segments(robot, report)
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
