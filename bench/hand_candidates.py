"""The Franka Hand candidates of #112, against the criteria declared before they were run
(issue #112, "protocol, declared before any candidate is run").

    python bench/hand_candidates.py OUT.json

Candidates, MjSpec edits on the packaged hand models (both robots):
  P   packaged; each finger motor gets the full grasp force F (the meaning before #112): the
      negative control
  A   the finger limits as stiff as the hand's contacts (solreflimit 0.004 1, solimplimit
      0.99 0.999 0.0005 0.5 2); each finger gets f = F/2
  B   A, and the finger drive's force-speed curve: force = command - 700 N s/m x velocity
      (70 N total, 35 N per finger, at Franka's 50 mm/s per finger)
  B2  B, and the finger coupling (equality) as stiff as the limits
  C   B2 with finger armature 0.3 in place of 0.1 (added after run 4, predictions declared on
      #112 before it ran: at armature 0.1, b = 700 holds the fingers in a limit cycle)
  D   C with finger armature 1.5 (run 6; C cycled in one-sided contact), and the 700 N s/m term
      placed as finger-joint damping, the motors plain force motors: the shipped form
Physics is stepped at 1 ms and observed every step; the arm servos hold the home keyframe.
Scenarios (F in 30, 60, 70 N): empty close; opening to the upper limit; a 0.1 kg box 10, 40
and 70 mm wide, floating at the grasp site until grasped, then held under gravity for 5 s; a
fixed box 10 mm off centre (one-sided contact); release and reopening from the 40 mm grasp; a
MuJoCo state restore A/B/A while holding; bench/self_collision.py's table workload with the
finger command 0. Writes every metric and each criterion's verdict; exits 0 whatever they are.

Amendments after run 1 (harness only; the candidates and criteria are unchanged), run 1's record
kept: (1) the A/B/A restore used mjSTATE_FULLPHYSICS, which leaves out the solver's warm start,
so it failed on every candidate including P; it now uses mjSTATE_INTEGRATION. (2) The one-sided
box (20 mm wide, 10 mm off centre) reached the centre line, and the far finger's angled box
touched it (1.5 to 24 N); it now sits 5 to 25 mm off centre. (3) Run 2: fixed to the world, the
box took the touching finger's force through the arm, whose servos yield, so the hand moved
sideways and the far finger reached the box too (9 to 39 N). Fixed to the hand body instead, the
box was part of the hand's weld body, and MuJoCo's parent filter dropped its contacts with the
fingers (run 3: no contact). The box is in the world again and the seven arm joints are locked at
home by joint equalities as stiff as the hand's contacts, so the test loads the fingers alone.
"""

import json
import sys

import mujoco
import numpy as np
from mj_franka import models

FORCES = (30.0, 60.0, 70.0)
WIDTHS = (0.010, 0.040, 0.070)
B = 700.0  # N s/m per finger: 35 N at 0.05 m/s
STIFF_REF = [0.004, 1.0]
STIFF_IMP = [0.99, 0.999, 0.0005, 0.5, 2.0]
ARMATURE_C = 0.3
ARMATURE_D = 1.5
CANDIDATES = ("P", "A", "B", "B2", "C", "D")


def spec(robot, cand):
    s = models.spec(robot)
    if cand != "P":
        for n in ("finger_joint1", "finger_joint2"):
            s.joint(n).solref_limit, s.joint(n).solimp_limit = STIFF_REF, STIFF_IMP
    if cand in ("B", "B2", "C"):
        for n in ("finger1", "finger2"):
            a = s.actuator(n)
            a.biastype = mujoco.mjtBias.mjBIAS_AFFINE
            a.biasprm = [0, 0, -B] + [0] * 7
    if cand == "D":
        for n in ("finger_joint1", "finger_joint2"):
            s.joint(n).damping = [B, 0, 0]
            s.joint(n).armature = ARMATURE_D
    if cand in ("B2", "C", "D"):
        s.equalities[0].solref, s.equalities[0].solimp = STIFF_REF, STIFF_IMP
    if cand == "C":
        for n in ("finger_joint1", "finger_joint2"):
            s.joint(n).armature = ARMATURE_C
    return s


def per_finger(cand, force):
    return force if cand == "P" else force / 2


def grasp_frame(m):
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    return d.site("grasp").xpos.copy(), d.site("grasp").xmat.reshape(3, 3).copy()


def add_box(s, pos, mat, width, fixed=False, offset=0.0):
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, mat.flatten())
    centre = pos + mat[:, 1] * offset  # hand y: the fingers' closing axis
    if fixed:
        body = s.worldbody.add_body(name="box", pos=centre, quat=quat)
    else:
        body = s.worldbody.add_body(name="box", pos=centre, quat=quat, gravcomp=1)
        body.add_freejoint()
        key = s.key("home")
        key.qpos = list(key.qpos) + list(centre) + list(quat)  # the box's free joint
    body.add_geom(name="box", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.01, width / 2, 0.01],
                  mass=0.1, friction=[0.75, 0.005, 0.0001], solref=STIFF_REF, solimp=STIFF_IMP)


class Run:
    def __init__(self, m):
        self.m, self.d = m, mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, self.d, m.key("home").id)
        mujoco.mj_forward(m, self.d)
        self.home = m.key("home").ctrl.copy()
        self.q = [m.joint(n).qposadr[0] for n in ("finger_joint1", "finger_joint2")]
        self.v = [m.joint(n).dofadr[0] for n in ("finger_joint1", "finger_joint2")]
        self.fa = [m.actuator(n).id for n in ("finger1", "finger2")]
        self.t, self.qs, self.vs = [], [], []

    def step(self, f, n):
        """n steps with each finger commanded f (negative closes)."""
        for _ in range(n):
            self.d.ctrl[:] = self.home
            self.d.ctrl[self.fa] = f
            mujoco.mj_step(self.m, self.d)
            self.t.append(self.d.time)
            self.qs.append(self.d.qpos[self.q].copy())
            self.vs.append(self.d.qvel[self.v].copy())

    def finite(self):
        return bool(np.all(np.isfinite(self.d.qpos)) and np.all(np.isfinite(self.d.qvel))
                    and sum(w.number for w in self.d.warning) == 0)

    def box_contacts(self):
        """Normal force and deepest penetration of the box against each finger."""
        out = {"left_finger": [0.0, 0.0], "right_finger": [0.0, 0.0]}
        box = self.m.geom("box").id
        f6 = np.zeros(6)
        for i, c in enumerate(self.d.contact[:self.d.ncon]):
            if box not in (c.geom1, c.geom2):
                continue
            other = c.geom2 if c.geom1 == box else c.geom1
            name = self.m.body(self.m.geom_bodyid[other]).name
            if name in out:
                mujoco.mj_contactForce(self.m, self.d, i, f6)
                out[name][0] += float(f6[0])
                out[name][1] = max(out[name][1], float(-c.dist))
        return out


def limit_metrics(qs, vs, lo, start, settled_window=100):
    """Penetration past a limit (lo True: below 0; else above 0.04) from step start on."""
    q = np.asarray(qs)[start:]
    v = np.asarray(vs)[start:]
    pen = -q.min(axis=1) if lo else q.max(axis=1) - 0.04
    settled = float(pen[-settled_window:].mean())
    touched = np.flatnonzero(pen > 0)
    if not len(touched):
        return {"settled_mm": settled * 1e3, "peak_mm": float(pen.max()) * 1e3, "settle_ms": None}
    t0 = touched[0]
    bad = np.flatnonzero((np.abs(v).max(axis=1) >= 1e-4) | (np.abs(pen - settled) > 1e-5))
    bad = bad[bad >= t0]
    settle = (bad[-1] + 1 - t0) if len(bad) else 0
    return {"settled_mm": settled * 1e3, "peak_mm": float(pen.max()) * 1e3,
            "settle_ms": float(settle), "first_contact_ms": float(start + t0)}


def free_speed(qs, vs):
    q = np.asarray(qs)[:, 0]
    v = np.abs(np.asarray(vs)[:, 0])
    mid = (q > 0.01) & (q < 0.03)
    return float(np.median(v[mid])) if mid.any() else None


def empty(robot, cand, force):
    f = per_finger(cand, force)
    r = Run(spec(robot, cand).compile())
    r.step(-f, 3000)
    close = limit_metrics(r.qs, r.vs, True, 0)
    close["speed_mm_s"] = free_speed(r.qs, r.vs) * 1e3 if free_speed(r.qs, r.vs) else None
    n = len(r.qs)
    r.step(+f, 3000)
    opened = limit_metrics(r.qs, r.vs, False, n)
    return {"close": close, "open": opened, "finite": r.finite()}


def boxes(robot, cand, force):
    f = per_finger(cand, force)
    out = {}
    for w in WIDTHS:
        s = spec(robot, cand)
        pos, mat = grasp_frame(s.copy().compile())
        add_box(s, pos, mat, w)
        m = s.compile()
        r = Run(m)
        r.step(-f, 3000)
        c = r.box_contacts()
        q = r.d.qpos[r.q]
        hand = m.body("hand").id
        def rel(r=r, hand=hand):
            return r.d.xmat[hand].reshape(3, 3).T @ (r.d.body("box").xpos - r.d.xpos[hand])

        before = rel()
        res = {"normal_N": [c["left_finger"][0], c["right_finger"][0]],
               "penetration_mm": max(c["left_finger"][1], c["right_finger"][1]) * 1e3,
               "q_mm": (q * 1e3).tolist(), "asym_mm": float(abs(q[0] - q[1])) * 1e3}
        m.body_gravcomp[m.body("box").id] = 0.0  # gravity on the box
        r.step(-f, 5000)
        res["held_drift_mm"] = float(np.linalg.norm(rel() - before)) * 1e3
        res["held_normal_N"] = [x[0] for x in r.box_contacts().values()]
        if w == 0.040:  # A/B/A, then release and reopening
            kind = mujoco.mjtState.mjSTATE_INTEGRATION  # with the warm start (amendment 1)
            state = np.zeros(mujoco.mj_stateSize(m, kind))
            mujoco.mj_getState(m, r.d, state, kind)
            digests = []
            for extra in (0.0, 0.2, 0.0):
                mujoco.mj_setState(m, r.d, state, kind)
                r2 = Run.__new__(Run)
                r2.__dict__.update(r.__dict__)
                r2.qs, r2.vs, r2.t = [], [], []
                r2.step(-f * (1 + extra), 200)
                digests.append(r2.d.qpos.tobytes() + r2.d.qvel.tobytes())
            res["restore_ABA"] = digests[0] == digests[2] and digests[1] != digests[0]
            mujoco.mj_setState(m, r.d, state, kind)
            m.body_gravcomp[m.body("box").id] = 1.0  # the box floats while the hand opens
            n0 = len(r.qs)
            q_grasp = float(r.d.qpos[r.q[0]])
            r.step(+f, 4000)
            q = np.asarray(r.qs)[n0:, 0]
            reached = np.flatnonzero(q >= 0.04 - 1e-4)
            res["release"] = {
                "time_ms": float(reached[0] + 1) if len(reached) else None,
                "predicted_ms": None if cand in ("P", "A") else (0.04 - q_grasp) / (f / B) * 1e3,
                "contact_after": sum(x[0] for x in r.box_contacts().values())}
        res["finite"] = r.finite()
        out[f"{w * 1e3:.0f}mm"] = res
    return out


def one_sided(robot, cand, force):
    f = per_finger(cand, force)
    s = spec(robot, cand)
    pos, mat = grasp_frame(s.copy().compile())
    add_box(s, pos, mat, 0.020, fixed=True, offset=0.015)  # 5 to 25 mm off centre (amendment 2)
    home = s.key("home").qpos
    for j in range(1, 8):  # the arm locked at home, so only the fingers take the load (amendment 3)
        s.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT,
                       name1=f"joint{j}", data=[home[j - 1]] + [0] * 10,
                       solref=STIFF_REF, solimp=STIFF_IMP)
    r = Run(s.compile())
    r.step(-f, 3000)
    c = r.box_contacts()
    q = r.d.qpos[r.q]
    return {"normal_N": [c["left_finger"][0], c["right_finger"][0]],
            "asym_mm": float(abs(q[0] - q[1])) * 1e3, "finite": r.finite()}


def table(robot, cand):
    """bench/self_collision.py's table workload, finger command 0."""
    s = spec(robot, cand)
    s.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.2, 0.2, 0.245],
                         pos=[0.55, 0, 0.245])
    m = s.compile()
    d = mujoco.MjData(m)
    home = m.key("home").qpos
    q = [m.joint(n).qposadr[0] for n in ("finger_joint1", "finger_joint2")]
    below, ok = 0.0, True
    for k in range(8):
        mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
        for i in range(2000):
            t = i * m.opt.timestep
            d.ctrl[:] = m.key("home").ctrl
            for j in range(7):
                d.ctrl[j] = home[j] + 0.4 * np.sin(2 * np.pi * 0.5 * t + k * np.pi / 4 + j)
            mujoco.mj_step(m, d)
            below = max(below, -float(d.qpos[q].min()))
        ok &= bool(np.all(np.isfinite(d.qpos))) and sum(w.number for w in d.warning) == 0
    return {"below_limit_mm": below * 1e3, "finite": ok}


def verdicts(r, cand):
    v = {}
    for F, e in r["empty"].items():
        f = per_finger(cand, float(F))
        c, o = e["close"], e["open"]
        speed_ok = cand in ("P", "A") or (
            c["speed_mm_s"] is not None and abs(c["speed_mm_s"] - f / B * 1e3) <= 0.05 * f / B * 1e3)
        v[f"1 empty close F={F}"] = bool(c["settled_mm"] <= 0.1 and c["peak_mm"] <= 0.5
                                         and c["settle_ms"] is not None and c["settle_ms"] <= 100
                                         and speed_ok)
        v[f"2 opening F={F}"] = bool(o["settled_mm"] <= 0.1 and o["peak_mm"] <= 0.5)
        bx = r["boxes"][F]
        v[f"3 boxes F={F}"] = all(abs(n - f) <= 0.01 * f for b in bx.values() for n in b["normal_N"])\
            and all(b["penetration_mm"] <= 0.5 and b["asym_mm"] <= 0.05 for b in bx.values())
        v[f"4 sustained F={F}"] = all(b["held_drift_mm"] <= 0.1 for b in bx.values())
        os_ = r["one_sided"][F]
        v[f"5 one-sided F={F}"] = bool(abs(os_["normal_N"][0] - 2 * f) <= 0.02 * f
                                       and os_["asym_mm"] <= 0.1)
        rel = bx["40mm"]["release"]
        v[f"7 release F={F}"] = bool(rel["time_ms"] is not None and rel["contact_after"] == 0
                                     and (rel["predicted_ms"] is None
                                          or abs(rel["time_ms"] - rel["predicted_ms"])
                                          <= 0.1 * rel["predicted_ms"]))
        v[f"8 restore A/B/A F={F}"] = bool(bx["40mm"]["restore_ABA"])
        v[f"10 finite F={F}"] = bool(e["finite"] and os_["finite"]
                                     and all(b["finite"] for b in bx.values()))
    v["6 table"] = bool(r["table"]["below_limit_mm"] <= 0.1 and r["table"]["finite"])
    return v


def main():
    out = {"mujoco": mujoco.__version__, "results": {}}
    for robot in models.ROBOTS:
        for cand in CANDIDATES:
            r = {"empty": {}, "boxes": {}, "one_sided": {}}
            for F in FORCES:
                key = f"{F:.0f}"
                r["empty"][key] = empty(robot, cand, F)
                r["boxes"][key] = boxes(robot, cand, F)
                r["one_sided"][key] = one_sided(robot, cand, F)
            r["table"] = table(robot, cand)
            r["verdicts"] = verdicts(r, cand)
            out["results"][f"{robot}/{cand}"] = r
            fails = [k for k, ok in r["verdicts"].items() if not ok]
            e60 = r["empty"]["60"]["close"]
            print(f"{robot}/{cand}: empty 60 N settled {e60['settled_mm']:.4f} mm, peak "
                  f"{e60['peak_mm']:.4f} mm, speed {e60['speed_mm_s']}, settle "
                  f"{e60['settle_ms']} ms; table {r['table']['below_limit_mm']:.4f} mm; "
                  f"one-sided 60 N asym {r['one_sided']['60']['asym_mm']:.4f} mm; "
                  f"fails {fails}", flush=True)
    with open(sys.argv[1], "w") as fh:
        json.dump(out, fh, indent=1, sort_keys=True)


if __name__ == "__main__":
    main()
