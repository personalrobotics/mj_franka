"""The feedback a libfranka client reads, per message ID, against the bytes the server sent and
the simulated arm (#25, part P2 of the protocol posted on #25).

    python tests/test_fci_feedback.py <report.json> [--robot panda <client>]

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt (franky-sim, pylibfranka 0.21.3:
the FR3, robot protocol v10). With --robot panda: tests/requirements-fci-franky-sim-panda.txt
and <client>, tests/fci_libfranka092_client.cpp built by tests/build_fci_libfranka092_client.sh
(libfranka 0.9.2: the Panda, v5). The server runs in this process (mj_franka.fci_franky_sim,
loopback, realtime off) with tests/test_fci_franky_sim_contact.py's table under the hand. The
client, tests/fci_feedback_libfranka_client.py or the C++ client's feedback mode, runs in a
subprocess, imports nothing from mj_franka and records every RobotState field it reads.

Three levels are compared, for every state the client read, matched by message ID (libfranka
sets RobotState::time from it, in ms):
- native: the Arm's state (mj_franka.fci.Arm.state()) when the server serialized it;
- sent: the bytes the server sent, decoded with franky-sim's layout for the protocol;
- read: what the client read.

The client: setCollisionBehavior with lower thresholds 5 (N m, N) and upper 200 N m and
300 N, so contact is flagged without a reflex; setEE with an offset and rotated NE_T_EE
(NE_T_EE below); a joint position motion (joints 1 and 7 by 0.05 rad, raised cosine over
400 ms, then 100 ms at the goal), where the desired and measured joints differ; then a torque
press onto the table (tests/fci_contact_libfranka_client.py's law at 0.01 rad/s, 7000 steps),
through first contact.

Cases:
  A   the client as above
  A2  A again
  R   A with tests/test_fci_franky_sim_contact.py's low thresholds (upper 20 N m and 20 N)
      and 9000 press steps, so the press ends in a reflex; the client then recovers
      (automaticErrorRecovery) and lifts the hand off the table (joint 2 back 0.05 rad, the
      same raised cosine)
  F   A on the hand-less arm: the bare flange (fci_franky_sim.Server(hand=False))
  T   A with examples/mounted_tool.py's pusher (0.35 kg) on the bare flange, the reflex's
      wrench at its tip (Server(hand=False, reflex_site="wrench_ref"))
Negative controls, each a deliberate defect the checks must flag at its first sample:
  N1  stale: once the arm has stepped 200 times, the next state sent repeats the previous
      state's bytes under the new message ID
  N2  wrong TCP: from the same point on, the F_T_EE sent is moved 1 mm along the TCP's x
      axis and rotated 1 degree about its z axis
  N3  T, with the Hand's m_ee, F_x_Cee and I_ee sent from the same point on
  N4  T, with the pusher sent as a setLoad payload (m_load, F_x_Cload, I_load) and the end
      effector fields zero, from the same point on
  N5  (Panda) A, with the served model library built from a URDF whose links carry the
      rotor inertia (each link's izz raised by its joint's armature)

Declared before the first run. For A and A2:
  client     the client exits 0; both motions complete
  transport  every field the client read equals the field sent for that message ID, exactly
             (v10 sends float32, which the client widens; v5 sends float64), for every state
             it read; the robot mode it read equals the mode sent
  mapping    every field the server takes from the Arm equals the Arm's value cast to the
             wire's type, exactly, for every state sent: q, dq, tau_J, the external torque
             and wrenches, the contact and collision flags, every transform, the end effector
             and load, the Cartesian desired and commanded values, the elbows, and, while the
             Arm has a desired joint state, q_d, dq_d, ddq_d
  constant   the fields franky-sim fills and nothing simulates, for every state sent: theta and
             dtheta are 0; control_command_success_rate is 1; O_ddP_O is (0, 0, -9.81); EE_T_K
             is the identity
  totals     the client's m_total, F_x_Ctotal and I_total equal the end effector's (no load
             is set), to 1e-15
  sequence   within each motion, the message IDs the client read increase; after the arm
             first moves they are consecutive (no state skipped, none read twice)
  frame      at every state read in a motion, NE_T_EE equals the one set (cast to the wire's
             type); at every state read: F_T_EE equals F_T_NE NE_T_EE to 1e-6; O_T_EE equals MuJoCo's link7 pose at the
             Arm's q, moved 0.107 m to the flange, times F_T_EE: position within 1e-5 m and
             orientation within 1e-5 rad (the float32 wire, and Franka's published kinematics
             against the model's)
  wrench     K_F_ext_hat_K equals O_F_ext_hat_K rotated into O_T_EE's axes to 1e-5 (times
             max(1, |F|)); at the press's end the hand pushes down: O_F_ext_hat_K z < -1 N
             (the hand only: F and T need not reach the table)
  end effector  in every state read, the end effector is the attachment's and the load zero:
             A, the Hand's (m_ee, F_x_Cee, I_ee and F_T_NE as the Arm with the hand
             publishes them); F, none (all zero, and F_T_NE the identity: the bare flange
             does not inherit the Hand's mass or its frame); T, the pusher's mass exactly, its
             centre of mass within 1e-6 m and inertia within 1e-9 kg m^2 of
             examples/mounted_tool.py's constants (computed from MuJoCo's poses against
             Franka's published flange), F_T_NE the identity
  distinct   in the motion, max |q_d - q| > 1e-4 rad; in the press, max |tau_J - tau_J_d| >
             1 N m: the comparison sees measured and commanded values as separate fields
  contact    a contact flag is raised in the press; the robot mode is never Reflex (the hand
             only)
  repeat     A and A2: the server's trace (commands, q, dq, published and applied torque,
             load) is bitwise equal, and every per-field maximum error is equal
  model      (P3) at the state read after the press and at 20 seeded joint states (q uniform
             in the joint ranges, dq uniform in +-1 rad/s, seed 25), libfranka's Model with the
             state's end effector totals: the Panda's against the plant's rigid body (the arm
             block of mj_fullM with the fingers at the home keyframe, less diag(dof_armature);
             qfrc_bias at zero velocity; its change with dq; mj_jac at the end effector):
             mass, Coriolis and gravity to 1e-10, the zero Jacobian to 1e-12. The FR3's
             against libfranka 0.21.3's RobotModel recomputed with pinocchio on the URDF it
             was served (franky-sim's), to the same tolerances; its difference from the plant
             is reported, not checked: a different model. For both, the rotor inertia the
             client leaves out is reported: dof_armature over the plant's diagonal, and
             ||M_client^-1 M_plant - I||_2, the relative error in the accelerations a torque
             produces (#25's contract: the client's model is rigid-body). Checked for A, F
             and T; on the FR3 also the plant's gravity within 1e-4 N m, which flags an end
             effector counted twice or not at all (the pusher's 0.35 kg, tens of cm from the shoulder
             and elbow axes, is of order 1 N m) and
             passes the model difference (run 3: 2.2e-6 N m with the hand)
For R, the checks above (but contact, distinct and the wrench's sign), and:
  reflex     the press ends with libfranka's reflex exception; the client reads mode Reflex,
             with joint_reflex or cartesian_reflex in current_errors and last_motion_errors;
             a contact flag was read before it; the collision flags are set in that state;
             the server sent as many error bits as the client read names
  recovery   after automaticErrorRecovery the client reads Idle with no current error
  next       the lift after recovery completes, read in mode Move, never Reflex
For N1 and N2:
  detected   mapping fails, and its first mismatch is at the message the defect was put in:
             N1 at a field that changes every period (q, or an earlier field in the layout),
             N2 at F_T_EE; transport still passes (the client read what was sent, so the
             comparison places the defect in the server's mapping, not on the wire)
  N2 frame   the frame check fails, first at the same message
For N3 and N4:
  detected   mapping's first mismatch is m_ee at the defect's message; the end effector check
             fails; transport passes. N3: the model check fails (the client's gravity counts
             the Hand, not the pusher). N4: the model check passes: libfranka's totals combine
             end effector and load the same, so only the fields show it
For N5:
  detected   the model check fails; mapping passes (the defect is in the model, not the state)

Run 1 (siddh, runs/20261218T005513Z-i25-fb): the Panda passed every check and its two reports
were byte-identical. The FR3 failed frame in A and A2, and N2's frame check fired before the
defect; both were the oracle's, and the checks were amended, not the thresholds:
- Orientation was measured as arccos((trace(Ra^T Rb) - 1) / 2). float32's rounding leaves a
  rotation slightly off orthonormal, the trace about 6e-8 low, and arccos made that 3.4e-4 rad
  (the Panda's float64 gave 7.9e-8 rad the same way); position agreed to 3e-8 m. Orientation
  is now the spectral norm of the difference.
- In one FR3 run, NE_T_EE was the identity in the idle state read straight after setEE:
  libfranka returns the newest state it has, which can predate the server applying setEE.
  NE_T_EE is now checked in the motions' states, which follow it. That read also made the
  two FR3 reports differ.
Run 2 (runs/20261218T005730Z-i25-fb): every check passed on both arms; each arm's two
reports byte-identical. FR3: transport and mapping exact; O_T_EE against MuJoCo 3.0e-8 m and
6.6e-8 rad; the wrench frames 1.2e-7. Panda: the same, with 8.9e-16 m and 2.4e-15 rad.
P3's model check was added after run 2.
Run 3 (runs/20261218T005933Z-i25-fb): every check passed on both arms; each arm's two reports
byte-identical. The Panda's model against the plant's rigid body: mass 6.2e-15, Coriolis
9.8e-15, gravity 5.7e-14, Jacobian 3.6e-15. The FR3's against its served URDF: mass and
gravity 0, Coriolis 2.4e-14, Jacobian 1.8e-16; against the plant (reported): gravity 2.2e-6,
mass 6.7e-9. Armature over the plant's diagonal, joint 7: 0.97 on both;
||M_client^-1 M_plant - I||_2 median 39 (FR3) and 33 (Panda).
Run 4 (runs/20261218T010443Z-i25-fb), with F, T and N3-N5 added: every check passed on both
arms; each arm's two reports byte-identical. F served no end effector and F_T_NE the identity
(fixed in fci.Arm for this: before, the hand-less arm published the Hand's F_T_NE); T served
the pusher within 3e-16 of its constants. N3 and N4 were flagged at m_ee at the defect's
message; N3's model check failed and N4's passed, as declared; N5's failed by 1.4 in mass.
R was added after run 4.
Run 5 (runs/20261218T010900Z-i25-fb): R failed on both arms, the same way twice. The joint
motion then moved joints 1, 4 and 7; joint 4 lowers the hand about 2 cm, onto the table 2.3 cm
below the fingertips, and under R's low thresholds that tripped a reflex in the motion itself
(joint_reflex), before the press. In R transport, mapping, the frames, the end effector and the
model passed. The motion now moves joints 1 and 7 only (a turn about the vertical and a wrist
roll), which leave the hand's height; every case was rerun.
Run 6 (runs/20261218T011235Z-i25-fb): every case but R passed on both arms. In R the press now
ended in the reflex, read as declared, and recovery passed; the declared next motion, the
swing again, was refused by a second cartesian_reflex: after recovery the hand still rests on
the table at the threshold, and turning in contact trips it. The next motion is now a lift,
as tests/test_fci_franky_sim_contact.py's after its reflex.
Run 7 (runs/20261218T011631Z-i25-fb): every check passed on both arms; each arm's two reports
byte-identical. R: contact flagged, then Reflex (cartesian_reflex) with the collision flags
and one error bit, Idle after recovery, and the lift completed.

Declared on #131 before its first run, for A, A2, R, F and T (the report adds no field for it;
its wrench and trace figures move, as the thresholds now see the wrench at EE once setEE is set):
  K          every segment that starts after setEE takes the contact and reflex thresholds'
             wrench at K = EE (EE_T_K is the identity): its reflex_offset puts K where MuJoCo's
             link7, the flange (0.107 m along its z), F_T_NE and NE_T_EE do, within 1e-12 m;
             every segment before it takes it at the reflex site (a zero offset)

The report holds no message ID or wall-clock value: how many paused states the client reads
before a motion's first step depends on the wall clock. It holds, per case, the checks, the
number of steps, the per-field maximum errors at each level, and for A a short trace around
first contact (fields of the states read, by step). Two runs give the same bytes.
"""

import hashlib
import json
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
from franky_sim.franka_robot_protocol import ROBOT_PROTOCOL_VERSIONS
from franky_sim.franka_robot_state import _state_fields, _state_struct

import mj_franka
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "examples"))
import mounted_tool as tool  # noqa: E402  (the pusher's dimensions and inertia)

HOST = "127.0.0.1"
HERE = Path(__file__).resolve().parent
ROWS = ("command", "q", "dq", "applied", "published", "load")
THRESHOLDS = [[5.0] * 7, [200.0] * 7, [5.0] * 6, [300.0] * 6]
STEPS = 7000
# R: tests/test_fci_franky_sim_contact.py's low thresholds and press length, so it ends in a
# reflex (there after 6916 commands on the Panda).
REFLEX_THRESHOLDS, REFLEX_STEPS = [[5.0] * 7, [20.0] * 7, [5.0] * 6, [20.0] * 6], 9000
INJECT_AT = 200  # steps
N_MODEL, MODEL_SEED = 20, 25
MODEL_TOL = {"mass": 1e-10, "coriolis": 1e-10, "gravity": 1e-10, "zero_jacobian": 1e-12}
GRAVITY_ONCE = 1e-4  # N m: the FR3 client's gravity against the plant's (see the docstring)
MODES = {0: "Other", 1: "Idle", 2: "Move", 3: "Guiding", 4: "Reflex", 5: "UserStopped",
         6: "AutomaticErrorRecovery"}
# The fields the server takes from the Arm, under the same names. q_d, dq_d and ddq_d too,
# while the Arm has a desired joint state.
ARM = ("O_T_EE", "O_T_EE_d", "F_T_EE", "F_T_NE", "NE_T_EE", "EE_T_K", "m_ee", "I_ee",
       "F_x_Cee", "m_load", "I_load", "F_x_Cload", "elbow", "elbow_d", "elbow_c", "delbow_c",
       "ddelbow_c", "tau_J", "q", "dq", "joint_contact", "cartesian_contact",
       "joint_collision", "cartesian_collision", "tau_ext_hat_filtered", "O_F_ext_hat_K",
       "K_F_ext_hat_K", "O_dP_EE_d", "O_T_EE_c", "O_dP_EE_c", "O_ddP_EE_c")
DESIRED = ("q_d", "dq_d", "ddq_d")
DERIVED = ("m_total", "I_total", "F_x_Ctotal")  # computed by the client, not sent


def transform(rot, pos):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rot, pos
    return t


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


# setEE's NE_T_EE: offset 1, -2 and 5 cm, rotated 30 degrees about z then 20 about x.
NE_T_EE = transform(rz(np.radians(30)) @ rx(np.radians(20)), [0.01, -0.02, 0.05])
# N2's error, applied on the TCP's side of F_T_EE.
WRONG_TCP = transform(rz(np.radians(1)), [0.001, 0.0, 0.0])

ROBOT, CLIENT = "fr3", None  # main() sets the Panda's from the command line
# The pusher's centre of mass and inertia, as published, against examples/mounted_tool.py's
# constants: the Arm computes them from MuJoCo's body poses relative to Franka's published
# flange, which agree to the model's rounding (examples/mounted_tool.py's flange check, 1e-6).
EE_TOL = {"F_x_Cee": 1e-6, "I_ee": 1e-9}
HAND_EE = {}  # the hand's end effector and F_T_NE, as the Arm with the hand publishes them
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return bool(ok)


def cols(t):
    return np.asarray(t).reshape(-1, order="F")


def mat(v):
    return np.asarray(v, dtype=float).reshape(4, 4, order="F")


def scene(attachment="hand", table=0.0):
    """The table under the hand, as tests/test_fci_franky_sim_contact.py's; on the hand-less
    arm for the bare flange, and with examples/mounted_tool.py's pusher for the pusher. table
    raises it (m; tests/test_fci_corpus.py, so the flange and the tool reach it)."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(ROBOT, attachment == "hand")))
    if attachment == "pusher":
        flange = spec.site("flange")
        body = spec.body("link7").add_body(
            name="pusher", pos=flange.pos, quat=flange.quat, gravcomp=1, explicitinertial=True,
            mass=tool.MASS, ipos=tool.COM, inertia=tool.INERTIA)
        body.add_geom(name="pusher", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                      size=[tool.RADIUS, tool.LENGTH / 2, 0], pos=[0, 0, tool.LENGTH / 2],
                      contype=2, conaffinity=1)
        body.add_site(name="wrench_ref", pos=tool.WRENCH_POS, size=[0.002] * 3)
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245 + table])
    return spec.compile()


class Wire:
    """franky-sim's state layout for the protocol: field slices into the unpacked struct."""

    def __init__(self, robot):
        self.protocol = ROBOT_PROTOCOL_VERSIONS[fs.PROTOCOLS[robot]]
        self.struct = _state_struct(self.protocol)
        self.type = np.float32 if self.protocol.float_state else np.float64
        self.slices, at = {}, 0
        n = self.protocol.num_errors
        for name, size in (*_state_fields(self.protocol), ("motion_generator_mode", 1),
                           ("controller_mode", 1), ("errors", n), ("reflex_reason", n),
                           ("robot_mode", 1), ("control_command_success_rate", 1)):
            self.slices[name] = slice(at, at + size)
            at += size

    def cast(self, v):
        return np.asarray(v, dtype=float).astype(self.type).astype(float)

    def field(self, values, name):
        return np.asarray(values[self.slices[name]], dtype=float)

    def repack(self, values, name, new):
        values = list(values)
        values[self.slices[name]] = [float(x) for x in new]
        return self.struct.pack(*values)


class Capture:
    """Records, per message ID, the bytes sent (decoded) and the Arm's state when they were
    serialized, and puts a negative control's defect into the bytes."""

    def __init__(self, server, wire, defect=None):
        self.wire, self.defect, self.sent, self.injected = wire, defect, {}, None
        self._previous = None
        rs = server._server
        serialize = rs._get_state_bytes

        def wrapped():
            mid = rs._FrankaServer__message_id
            data = serialize()
            s = server.arm.state()
            steps = server.counts["steps"]
            if self.defect is not None and steps >= INJECT_AT:
                data = self._inject(mid, data)
            self._previous = data
            native = {k: np.array(s[k], dtype=float) for k in ARM}
            native["_desired"] = (None if s["_desired"] is None
                                  else [np.array(x, dtype=float) for x in s["_desired"]])
            native["_time"] = s["_time"]
            self.sent[mid] = (wire.struct.unpack(data), native, steps)
            return data

        rs._get_state_bytes = wrapped

    def _inject(self, mid, data):
        if self.defect == "stale" and self.injected is None:
            self.injected = mid
            return self._previous
        if self.defect == "tcp":
            if self.injected is None:
                self.injected = mid
            values = self.wire.struct.unpack(data)
            wrong = mat(self.wire.field(values, "F_T_EE")) @ WRONG_TCP
            return self.wire.repack(values, "F_T_EE", cols(wrong))
        if self.defect in ("hand_params", "as_payload"):
            if self.injected is None:
                self.injected = mid
            values = self.wire.struct.unpack(data)
            ee = {f: self.wire.field(values, f) for f in ("m_ee", "F_x_Cee", "I_ee")}
            if self.defect == "hand_params":
                new = {f: HAND_EE[f] for f in ee}
            else:
                new = {"m_ee": [0.0], "F_x_Cee": np.zeros(3), "I_ee": np.zeros(9),
                       "m_load": ee["m_ee"], "F_x_Cload": ee["F_x_Cee"], "I_load": ee["I_ee"]}
            for f, v in new.items():
                values = self.wire.struct.unpack(self.wire.repack(values, f, np.ravel(v)))
            return self.wire.struct.pack(*values)
        return data


def model_samples(model):
    """N_MODEL joint states, seeded: q uniform in the joint ranges, dq uniform in +-1 rad/s."""
    rng = np.random.default_rng(MODEL_SEED)
    lo, hi = model.jnt_range[:7].T
    q = rng.uniform(lo, hi, size=(N_MODEL, 7))
    dq = rng.uniform(-1.0, 1.0, size=(N_MODEL, 7))
    return {"model_q": q.tolist(), "model_dq": dq.tolist()}


def plant_model(model, sample, f_t_ee):
    """The plant at the sample, fingers at the home keyframe and at rest (so locked): the arm
    block of mj_fullM, gravity (qfrc_bias at zero velocity), Coriolis (its change with dq) and
    the zero Jacobian at the end effector (link7, 0.107 m to the flange, then F_T_EE)."""
    d = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, d, model.key("home").id)
    d.qpos[:7], d.qvel[:] = sample["q"], 0.0
    mujoco.mj_forward(model, d)
    full = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, d, full)
    g = d.qfrc_bias[:7].copy()
    link7 = model.body("link7").id
    ee = (transform(d.xmat[link7].reshape(3, 3), d.xpos[link7])
          @ transform(np.eye(3), fci._FLANGE) @ f_t_ee)
    jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    mujoco.mj_jac(model, d, jp, jr, ee[:3, 3], link7)
    d.qvel[:7] = sample["dq"]
    mujoco.mj_forward(model, d)
    return {"mass": full[:7, :7], "gravity": g, "coriolis": d.qfrc_bias[:7] - g,
            "zero_jacobian": np.vstack([jp, jr])[:, :7]}


def urdf_model(urdf, got, sample):
    """libfranka 0.21.3's RobotModel (src/robot_model.cpp), with pinocchio, on the URDF it was
    served: the end effector's totals added to link8's joint; gravity with I_total zero and
    O_ddP_O; Coriolis as RNEA at zero acceleration less gravity (Model::coriolis(state)'s
    -9.81, which cancels); the Jacobian at link8 times F_T_EE, world-aligned."""
    import pinocchio as pin

    pm = pin.buildModelFromXML(urdf)
    assert pm.nq == 7, pm.nq
    link8 = pm.getFrameId("link8")
    joint = pm.frames[link8].parentJoint
    base = pm.inertias[joint].copy()
    placement = pm.frames[link8].placement
    com, inertia = np.array(got["F_x_Ctotal"]), mat9(got["I_total"])
    q, dq = np.array(sample["q"]), np.array(sample["dq"])

    def with_ee(rotational):
        pm.inertias[joint] = base + placement.act(pin.Inertia(got["m_total"], com, rotational))
        return pm.createData()

    data = with_ee(inertia)
    mass = pin.crba(pm, data, q)
    mass = np.triu(mass) + np.triu(mass, 1).T
    pm.gravity.linear = np.array([0.0, 0.0, -9.81])
    coriolis = pin.rnea(pm, data, q, dq, np.zeros(7)) - pin.computeGeneralizedGravity(
        pm, pm.createData(), q)
    data = with_ee(np.zeros((3, 3)))
    pm.gravity.linear = np.array(got["O_ddP_O"])
    gravity = pin.computeGeneralizedGravity(pm, data, q).copy()
    ee = pm.addFrame(pin.Frame("check_ee", joint, link8, placement * pin.SE3(mat(got["F_T_EE"])),
                               pin.FrameType.OP_FRAME))
    data = pm.createData()
    jac = pin.computeFrameJacobian(pm, data, q, ee, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    return {"mass": mass, "gravity": gravity, "coriolis": coriolis, "zero_jacobian": jac}


def mat9(v):
    return np.asarray(v, dtype=float).reshape(3, 3, order="F")


def client_model(sample):
    return {"mass": np.asarray(sample["mass"]).reshape(7, 7, order="F"),
            "gravity": np.asarray(sample["gravity"]),
            "coriolis": np.asarray(sample["coriolis"]),
            "zero_jacobian": np.asarray(sample["zero_jacobian"]).reshape(6, 7, order="F")}


def model_feedback(name, model, got):
    """P3: the client's Model against the plant (both arms) and, for the FR3, against the URDF
    it was served; and the rotor inertia the client's mass matrix leaves out."""
    arm = np.asarray(model.dof_armature[:7])
    f_t_ee = mat(got["F_T_EE"])
    plant, served = dict.fromkeys(MODEL_TOL, 0.0), dict.fromkeys(MODEL_TOL, 0.0)
    ratio, gap = [], []
    if ROBOT == "fr3":
        from franky_sim.urdf import FR3_URDF
    for sample in got["samples"]:
        c, p = client_model(sample), plant_model(model, sample, f_t_ee)
        rigid = dict(p, mass=p["mass"] - np.diag(arm))
        for k in MODEL_TOL:
            plant[k] = max(plant[k], float(np.max(np.abs(c[k] - rigid[k]))))
        if ROBOT == "fr3":
            u = urdf_model(FR3_URDF, got, sample)
            for k in MODEL_TOL:
                served[k] = max(served[k], float(np.max(np.abs(c[k] - u[k]))))
        ratio.append(arm / np.diag(p["mass"]))
        gap.append(float(np.linalg.norm(np.linalg.solve(c["mass"], p["mass"]) - np.eye(7), 2)))
    ratio = np.array(ratio)
    out = {"samples": len(got["samples"]), "client_minus_plant_rigid": plant,
           "armature": arm.tolist(),
           "armature_over_plant_diagonal_median": np.round(np.median(ratio, 0), 4).tolist(),
           "armature_over_plant_diagonal_max": np.round(ratio.max(0), 4).tolist(),
           "acceleration_gap_median": round(float(np.median(gap)), 3),
           "acceleration_gap_max": round(float(np.max(gap)), 3)}
    if ROBOT == "panda":
        out["passes"] = all(plant[k] <= MODEL_TOL[k] for k in MODEL_TOL)
        out["what"] = f"client vs the plant's rigid body {plant} (tolerances {MODEL_TOL})"
    else:
        out["client_minus_served_urdf"] = served
        out["passes"] = (all(served[k] <= MODEL_TOL[k] for k in MODEL_TOL)
                         and plant["gravity"] <= GRAVITY_ONCE)
        out["what"] = (f"client vs its served URDF {served} (tolerances {MODEL_TOL}); vs the "
                       f"plant's rigid body {plant} (gravity within {GRAVITY_ONCE})")
    print(f"{name} armature: a_i / M_ii median {out['armature_over_plant_diagonal_median']}; "
          f"||M_client^-1 M_plant - I|| median {out['acceleration_gap_median']}, max "
          f"{out['acceleration_gap_max']}")
    return out


def read_client(out):
    meta = json.loads(out.read_text())
    sizes = [size for _, size in meta["fields"]]
    rows = np.fromfile(f"{out}.bin", dtype="<f8").reshape(-1, 1 + sum(sizes))
    fields, at = {}, 1
    for name, size in meta["fields"]:
        fields[name] = rows[:, at:at + size]
        at += size
    return meta, rows[:, 0].astype(np.int64), fields


ATTACH = {"hand": {}, "flange": {"hand": False},
          "pusher": {"hand": False, "reflex_site": "wrench_ref"}}


def armature_urdf(model):
    """N5: the Panda's served URDF with each link's inertia about its joint axis (izz in the
    link frame) raised by the joint's armature: rotor inertia folded into the rigid body."""
    import xml.etree.ElementTree as ET

    root = ET.fromstring(fs.urdf(model, "panda"))
    for i in range(1, 8):
        inertia = root.find(f"link[@name='link{i}']/inertial/inertia")
        izz = float(inertia.get("izz")) + float(model.dof_armature[i - 1])
        inertia.set("izz", repr(izz))
    return ET.tostring(root, encoding="unicode")


def serve(defect=None, attachment="hand", reflex=False, table=0.0, on_serve=None):
    """on_serve(server, capture), if given, is called before the server starts."""
    model = scene(attachment, table)
    server = fs.Server(ROBOT, HOST, model=model, **ATTACH[attachment])
    # Its client steps the torque past the robot's rate (1000 N m/s) at a torque Move's first
    # command and its zero finish, which a robot refuses (controller_torque_discontinuity, #134).
    # This test checks the feedback, so the Arm's checks are off and its traces are main's; the
    # rate check is tests/test_fci_franky_sim_limits.py --torque-rate.
    server.arm.check_commands = False
    if defect == "armature":
        server._server.description = armature_urdf(server.arm.model)
    wire = Wire(ROBOT)
    capture = Capture(server, wire, defect)
    if on_serve is not None:
        on_serve(server, capture)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    case = {"thresholds": REFLEX_THRESHOLDS if reflex else THRESHOLDS,
            "NE_T_EE": cols(NE_T_EE).tolist(), "steps": REFLEX_STEPS if reflex else STEPS,
            **model_samples(model)}
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "client.json"
        command = ([CLIENT, "feedback"] if CLIENT
                   else [sys.executable, "-I", str(HERE / "fci_feedback_libfranka_client.py")])
        t0 = time.perf_counter()
        proc = subprocess.run([*command, HOST, str(out), json.dumps(case)],
                              capture_output=True, text=True, timeout=600)
        stop.set()
        thread.join()
        server.close()
        client = read_client(out) if out.exists() else None
    print(f"client exit {proc.returncode} in {time.perf_counter() - t0:.1f} s, "
          f"counts {server.counts}")
    if proc.returncode:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    return server, model, wire, capture, client, proc.returncode


class First:
    """The largest error per field and the first sample (message ID, field) that differs."""

    def __init__(self):
        self.max, self.first = {}, None

    def add(self, mid, name, a, b, tol=0.0):
        err = float(np.max(np.abs(np.asarray(a, dtype=float) - np.asarray(b, dtype=float)),
                           initial=0.0))
        self.max[name] = max(self.max.get(name, 0.0), err)
        if err > tol and (self.first is None or mid < self.first[0]):
            self.first = (mid, name)


def flange_poses(model, qs):
    data = mujoco.MjData(model)
    link7 = model.body("link7").id
    out = []
    for q in qs:
        data.qpos[:7] = q
        mujoco.mj_kinematics(model, data)
        out.append(transform(data.xmat[link7].reshape(3, 3), data.xpos[link7])
                   @ transform(np.eye(3), fci._FLANGE))
    return out


def rotation_error(a, b):
    """The angle between two rotations, for small ones: the spectral norm of their difference
    (2 sin(angle / 2)). arccos of the trace is not usable here: float32's rounding leaves a
    rotation slightly off orthonormal, and arccos turns a trace error e into sqrt(2 e)."""
    return float(np.linalg.norm(a - b, 2))


def rows_of(log):
    out = {k: [] for k in ROWS}
    for seg in log["segments"]:
        for k in out:
            out[k].extend(seg["rows"][k])
    return {k: np.array(v) for k, v in out.items()}


def digest(rows):
    h = hashlib.sha256()
    for k in ROWS:
        h.update(np.ascontiguousarray(rows[k]).tobytes())
    return h.hexdigest()


def expected_ee(attachment):
    """The end effector the server must publish, from its own source: the Arm's hand, none,
    or examples/mounted_tool.py's pusher (inertia about its centre of mass, axes along F's)."""
    if attachment == "hand":
        return dict(HAND_EE)
    zero = {"m_ee": [0.0], "F_x_Cee": np.zeros(3), "I_ee": np.zeros(9),
            "F_T_NE": np.eye(4).reshape(-1)}
    if attachment == "flange":
        return zero
    return dict(zero, m_ee=[tool.MASS], F_x_Cee=np.array(tool.COM),
                I_ee=np.diag(tool.INERTIA).reshape(-1))


def k_errors(server, attachment):
    """Per segment, how far its reflex_offset puts K from EE (after setEE) or from the reflex
    site (before it), from MuJoCo's link7 at the segment's start (m)."""
    site = {"hand": "grasp", "flange": "flange", "pusher": "wrench_ref"}[attachment]
    f_t_ne = mat(server.arm.state()["F_T_NE"])
    out = []
    for seg in server.arm.log["segments"]:
        model = seg["panda"].model
        data = mujoco.MjData(model)
        mujoco.mj_setState(model, data, seg["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
        mujoco.mj_kinematics(model, data)
        b, sid = model.body("link7").id, model.site(site).id
        rot = data.xmat[b].reshape(3, 3)
        o_t_k = transform(rot, data.xpos[b] + 0.107 * rot[:, 2]) @ f_t_ne @ seg["ne_t_ee"]
        want = (data.site_xmat[sid].reshape(3, 3).T @ (o_t_k[:3, 3] - data.site_xpos[sid])
                if not np.array_equal(seg["ne_t_ee"], np.eye(4)) else np.zeros(3))
        out.append(float(np.abs(np.array(seg["panda"].config.reflex_offset) - want).max()))
    return out


def compare(name, defect=None, attachment="hand", reflex=False, table=0.0, on_serve=None,
            keep=None):
    """keep, a dict, receives the served run (tests/test_fci_corpus.py)."""
    server, model, wire, capture, client, rc = serve(defect, attachment, reflex, table, on_serve)
    if keep is not None:
        keep.update(server=server, model=model, wire=wire, capture=capture, client=client)
    if client is None:
        check(False, f"{name} client: exits 0 and reports (exit {rc})")
        return {"client": "no report"}
    meta, mids, read = client
    sent = capture.sent
    transport, mapping, constant, frame = First(), First(), First(), First()
    identity = np.eye(4).reshape(-1)
    for mid, values in sorted((m, v) for m, v in sent.items()):
        values, native, _ = values
        for f in ARM:
            mapping.add(mid, f, wire.field(values, f), wire.cast(native[f]))
        if native["_desired"] is not None:
            for f, v in zip(DESIRED, native["_desired"]):
                mapping.add(mid, f, wire.field(values, f), wire.cast(v))
        constant.add(mid, "theta", wire.field(values, "theta"), np.zeros(7))
        constant.add(mid, "dtheta", wire.field(values, "dtheta"), np.zeros(7))
        constant.add(mid, "control_command_success_rate",
                     wire.field(values, "control_command_success_rate"), [1.0])
        constant.add(mid, "O_ddP_O", wire.field(values, "O_ddP_O"),
                     wire.cast([0.0, 0.0, -9.81]))
        constant.add(mid, "EE_T_K", wire.field(values, "EE_T_K"), identity)
    missing = [int(m) for m in mids if int(m) not in sent]
    on_wire = [f for f, _ in meta["fields"] if f not in DERIVED]
    for i, mid in enumerate(mids):
        if int(mid) not in sent:
            continue
        values = sent[int(mid)][0]
        for f in on_wire:
            transport.add(int(mid), f, read[f][i], wire.field(values, f))
    modes = [(e["time_ms"], e["mode"]) for e in meta["events"]]
    mode_ok = all(int(m) in sent and MODES[int(wire.field(sent[int(m)][0], "robot_mode")[0])]
                  == mode for m, mode in modes)
    # The client's own totals.
    totals = max(float(np.max(np.abs(read["m_total"] - read["m_ee"]))),
                 float(np.max(np.abs(read["F_x_Ctotal"] - read["F_x_Cee"]))),
                 float(np.max(np.abs(read["I_total"] - read["I_ee"]))))
    # Frames, against MuJoCo at the Arm's q for each state read.
    known = [i for i, m in enumerate(mids) if int(m) in sent]
    flanges = flange_poses(model, [sent[int(mids[i])][1]["q"] for i in known])
    ne_set = wire.cast(cols(NE_T_EE))
    in_motion = set(np.flatnonzero(np.array(meta["phase"]) != "idle").tolist())
    for i, flange in zip(known, flanges):
        mid = mids[i]
        f_t_ee, o_t_ee = mat(read["F_T_EE"][i]), mat(read["O_T_EE"][i])
        if i in in_motion:
            frame.add(int(mid), "NE_T_EE", read["NE_T_EE"][i], ne_set)
        frame.add(int(mid), "F_T_EE = F_T_NE NE_T_EE", f_t_ee,
                  mat(read["F_T_NE"][i]) @ mat(read["NE_T_EE"][i]), 1e-6)
        oracle = flange @ f_t_ee
        frame.add(int(mid), "O_T_EE position", o_t_ee[:3, 3], oracle[:3, 3], 1e-5)
        err = rotation_error(o_t_ee[:3, :3], oracle[:3, :3])
        frame.add(int(mid), "O_T_EE orientation", [err], [0.0], 1e-5)
    # Wrench frames and sign.
    wrench = 0.0
    for i in range(len(mids)):
        rot = mat(read["O_T_EE"][i])[:3, :3]
        o, k = read["O_F_ext_hat_K"][i], read["K_F_ext_hat_K"][i]
        expect = np.concatenate([rot.T @ o[:3], rot.T @ o[3:]])
        wrench = max(wrench, float(np.max(np.abs(k - expect))) / max(1.0, float(
            np.max(np.abs(o)))))
    phases = phase_rows(meta, mids)
    press_end = phases["press"][-1] if len(phases["press"]) else None
    fz = float(read["O_F_ext_hat_K"][press_end][2]) if press_end is not None else None
    sequence = {p: sequence_of(mids, read, idx) for p, idx in phases.items()}
    swing = phases["swing"]
    press = phases["press"]
    gap_q = float(np.max(np.abs(read["q_d"][swing] - read["q"][swing]), initial=0.0))
    gap_tau = float(np.max(np.abs(read["tau_J_d"][press] - read["tau_J"][press]), initial=0.0))
    contact = bool(np.any(read["cartesian_contact"][press]) or np.any(read["joint_contact"][press]))
    reflex = any(e["mode"] == "Reflex" for e in meta["events"])
    rows = rows_of(server.arm.log)
    want = expected_ee(attachment)
    ee_err = {f: float(np.max(np.abs(read[f] - wire.cast(want[f])))) for f in want}
    ee_err.update({f: float(np.max(np.abs(read[f]))) for f in ("m_load", "F_x_Cload", "I_load")})
    ee_ok = all(v <= EE_TOL.get(f, 0.0) for f, v in ee_err.items())
    result = {
        "attachment": attachment, "end_effector_error": ee_err,
        "client": {"swing": meta["swing"], "press": meta["press"]},
        "steps": int(server.counts["steps"]),
        "lost": int(server.counts["lost"]),
        "transport_max": transport.max, "mapping_max": mapping.max,
        "constant_max": constant.max, "frame_max": frame.max,
        "totals_max": totals, "wrench_max": wrench, "press_end_O_F_z": fz,
        "sequence": sequence, "max_q_d_minus_q": gap_q, "max_tau_J_d_minus_tau_J": gap_tau,
        "contact": contact, "reflex": reflex, "trace_digest": digest(rows),
    }
    firsts = {"transport": transport.first, "mapping": mapping.first,
              "constant": constant.first, "frame": frame.first}
    hand = attachment == "hand" and not reflex
    clean = defect is None
    if clean:
        pressed = ("reflex" in meta["press"] and meta.get("again") == "completed" if reflex
                   else meta["press"] == "completed")
        check(rc == 0 and meta["swing"] == "completed" and pressed
              and server.counts["lost"] == 0,
              f"{name} client: exit {rc}; swing {meta['swing'][:80]}; press "
              f"{meta['press'][:100]}; again {meta.get('again')}; {server.counts['lost']} lost")
        if reflex:
            result["reflex"] = reflex_checks(name, meta, mids, read, phases, wire, sent)
        check(transport.first is None and not missing and mode_ok,
              f"{name} transport: {len(mids)} states read, {len(missing)} not sent; first "
              f"mismatch {transport.first}; modes {'equal' if mode_ok else 'differ'}")
        check(mapping.first is None,
              f"{name} mapping: {len(sent)} states sent; first mismatch {mapping.first}")
        check(constant.first is None, f"{name} constant: first mismatch {constant.first}")
        check(totals <= 1e-15, f"{name} totals: max {totals:.1e}")
        check(all(s["increasing"] and s["skipped_after_move"] == 0 and s["repeated"] == 0
                  for s in sequence.values()), f"{name} sequence: {sequence}")
        check(frame.first is None,
              f"{name} frame: first mismatch {frame.first}; max {frame.max}")
        check(wrench <= 1e-5 and (not hand or (fz is not None and fz < -1.0)),
              f"{name} wrench: frame error {wrench:.1e}; O_F_ext_hat_K z at the press's end "
              f"{fz}")
        check(ee_ok, f"{name} end effector ({attachment}): served as declared, no load; "
              f"errors {ee_err}")
        errors = k_errors(server, attachment)
        after = sum(not np.array_equal(x["ne_t_ee"], np.eye(4)) for x in server.arm.log["segments"])
        check(after > 0 and max(errors) <= 1e-12,
              f"{name} K: {after} of {len(errors)} segments after setEE; the thresholds' wrench "
              f"at EE in those, at the site before, within {max(errors):.1e} m (#131)")
        if hand:
            check(gap_q > 1e-4 and gap_tau > 1.0,
                  f"{name} distinct: max |q_d - q| {gap_q:.2e} rad; max |tau_J_d - tau_J| "
                  f"{gap_tau:.2f} N m")
            check(contact and not reflex,
                  f"{name} contact: flag raised {contact}; reflex {reflex}")
            result["trace"] = trace(server, capture, mids, read, press)
        result["model"] = model_feedback(name, model, meta["model"])
        check(result["model"]["passes"], f"{name} model: {result['model']['what']}")
    elif defect == "armature":
        result["model"] = model_feedback(name, model, meta["model"])
        check(not result["model"]["passes"] and mapping.first is None,
              f"{name} detected: the model check fails ({result['model']['what']}); mapping "
              f"first mismatch {mapping.first}")
    elif defect in ("hand_params", "as_payload"):
        result["model"] = model_feedback(name, model, meta["model"])
        at_defect = mapping.first is not None and mapping.first[0] == capture.injected
        result["detected"] = {"mapping_first_at_defect": bool(at_defect),
                              "mapping_first_field": None if mapping.first is None
                              else mapping.first[1],
                              "end_effector_check_fails": not ee_ok,
                              "model_check_fails": not result["model"]["passes"]}
        model_ok = (not result["model"]["passes"] if defect == "hand_params"
                    else result["model"]["passes"])
        check(at_defect and mapping.first[1] == "m_ee" and not ee_ok and model_ok
              and transport.first is None,
              f"{name} detected: mapping's first mismatch {mapping.first} (defect at message "
              f"{capture.injected}); end effector check fails {not ee_ok}; model check "
              f"{'passes' if result['model']['passes'] else 'fails'} (declared: "
              f"{'fails' if defect == 'hand_params' else 'passes: the totals hide it'})")
    else:
        result["detected"] = {
            "mapping_first_at_defect": bool(mapping.first is not None
                                            and mapping.first[0] == capture.injected),
            "mapping_first_field": None if mapping.first is None else mapping.first[1],
            "transport_passes": transport.first is None,
        }
        field_ok = (mapping.first is not None and
                    (mapping.first[1] == "F_T_EE" if defect == "tcp"
                     else ARM.index(mapping.first[1]) <= ARM.index("q")
                     if mapping.first[1] in ARM else False))
        check(result["detected"]["mapping_first_at_defect"] and field_ok
              and transport.first is None,
              f"{name} detected: mapping's first mismatch {mapping.first} (defect at message "
              f"{capture.injected}); transport first mismatch {transport.first}")
        if defect == "tcp":
            result["detected"]["frame_first_at_defect"] = bool(
                frame.first is not None and frame.first[0] == capture.injected)
            check(result["detected"]["frame_first_at_defect"],
                  f"{name} frame: first mismatch {frame.first} (defect at {capture.injected})")
    print(f"{name}: {firsts}")
    return result


def reflex_checks(name, meta, mids, read, phases, wire, sent):
    """R: the reflex, recovery and the next motion, as the client read them."""
    events = meta["events"]
    hit = next((e for e in events if e["mode"] == "Reflex"), None)
    tripped = sorted(set(hit["current_errors"]) & {"joint_reflex", "cartesian_reflex"}) if hit \
        else []
    after = [e for e in events if hit and e["time_ms"] > hit["time_ms"]]
    recovered = next((e for e in after if e["mode"] == "Idle"), None)
    again = [e for e in after if e["phase"] == "again"]
    row = int(np.flatnonzero(mids == hit["time_ms"])[0]) if hit else None
    press = phases["press"]
    before = press[press < row] if row is not None else press
    contact_first = bool(np.any(read["cartesian_contact"][before])
                         or np.any(read["joint_contact"][before]))
    collision = (bool(np.any(read["cartesian_collision"][row])
                      or np.any(read["joint_collision"][row])) if row is not None else False)
    bits = (int(np.sum(wire.field(sent[int(hit["time_ms"])][0], "errors"))) if hit else 0)
    out = {"tripped": tripped, "contact_before": contact_first, "collision_at_reflex": collision,
           "error_bits_sent": bits,
           "recovered": None if recovered is None else {
               "mode": recovered["mode"], "current_errors": recovered["current_errors"]},
           "again_modes": sorted({e["mode"] for e in again})}
    check(hit is not None and tripped and set(tripped) <= set(hit["last_motion_errors"])
          and contact_first and collision and bits == len(hit["current_errors"]),
          f"{name} reflex: read in mode Reflex with {tripped} in current and last motion "
          f"errors; contact flagged first {contact_first}; collision flags at that state "
          f"{collision}; {bits} error bits sent for {len(hit['current_errors']) if hit else 0} "
          f"read")
    check(recovered is not None and not recovered["current_errors"],
          f"{name} recovery: {out['recovered']}")
    check(meta.get("again") == "completed" and "Move" in out["again_modes"]
          and "Reflex" not in out["again_modes"],
          f"{name} next: the swing after recovery {meta.get('again')}; modes read "
          f"{out['again_modes']}")
    return out


def phase_rows(meta, mids):
    """The rows of each motion, by the phase the client wrote for each row."""
    phase = np.array(meta["phase"])
    assert len(phase) == len(mids), "the client wrote a phase for every row"
    return {p: np.flatnonzero(phase == p) for p in ("swing", "press", "again")
            if p != "again" or "again" in meta}


def sequence_of(mids, read, idx):
    if len(idx) == 0:
        return {"increasing": False, "skipped_after_move": -1, "repeated": -1}
    m = mids[idx]
    q = read["q"][idx]
    moved = next((i for i in range(1, len(idx)) if not np.array_equal(q[i], q[0])), len(idx))
    after = np.diff(m[max(moved - 1, 0):])
    return {"increasing": bool(np.all(np.diff(m) > 0)),
            "skipped_after_move": int(np.sum(after > 1)),
            "repeated": int(np.sum(np.diff(m) == 0))}


def trace(server, capture, mids, read, press):
    """Ten states read on either side of the first contact flag, by the arm's step count."""
    flags = np.any(read["cartesian_contact"][press], axis=1) | np.any(
        read["joint_contact"][press], axis=1)
    if not np.any(flags):
        return []
    first = int(press[int(np.argmax(flags))])
    out = []
    for i in range(max(first - 10, 0), min(first + 10, len(mids))):
        _, native, steps = capture.sent[int(mids[i])]
        out.append({"step": steps, **{f: read[f][i].tolist() for f in (
            "q", "dq", "tau_J", "tau_J_d", "O_T_EE", "O_F_ext_hat_K", "cartesian_contact",
            "joint_contact")}, "native_q": native["q"].tolist()})
    return out


def main():
    global ROBOT, CLIENT
    if len(sys.argv) not in (2, 5) or (len(sys.argv) == 5 and sys.argv[2:4] != ["--robot",
                                                                               "panda"]):
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "robot": "fr3", "cases": {}}
    if len(sys.argv) == 5:
        ROBOT, CLIENT = "panda", sys.argv[4]
        report["robot"] = ROBOT
    report["protocol"] = fs.PROTOCOLS[ROBOT]
    s = fci.Arm(ROBOT).state()
    HAND_EE.update({f: np.ravel(s[f]).astype(float) for f in ("m_ee", "F_x_Cee", "I_ee",
                                                               "F_T_NE")})
    cases = report["cases"]
    cases["A"] = compare("A")
    cases["A2"] = compare("A2")
    a, a2 = cases["A"], cases["A2"]
    same = all(a.get(k) == a2.get(k) for k in (
        "trace_digest", "transport_max", "mapping_max", "constant_max", "frame_max",
        "totals_max", "wrench_max"))
    check(same, f"repeat: A and A2 trace {a.get('trace_digest', '')[:12]} / "
          f"{a2.get('trace_digest', '')[:12]}; per-field maxima "
          f"{'equal' if same else 'differ'}")
    cases["N1"] = compare("N1", "stale")
    cases["N2"] = compare("N2", "tcp")
    cases["R"] = compare("R", reflex=True)
    cases["F"] = compare("F", attachment="flange")
    cases["T"] = compare("T", attachment="pusher")
    cases["N3"] = compare("N3", "hand_params", "pusher")
    cases["N4"] = compare("N4", "as_payload", "pusher")
    if ROBOT == "panda":
        cases["N5"] = compare("N5", "armature")
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failures")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
