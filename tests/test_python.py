"""The Python package against the frozen reference (issue #2), from an installed wheel.

    python tests/test_python.py <scene_dir> <reference_dir> [<downstream_trace> [<state>]]

Through mj_franka's Python API on mujoco's own MjModel and MjData:
  models      the packaged Panda (mj_franka.models) has the reference scene's arm: joints,
              actuators, bodies, collision geoms and grasp site bitwise; its profile runs 10
              interpolated 1 ms steps per tick. Amended for #110: the collision geoms' conaffinity
              is 3 (self-collision), the reference's 1, and is checked as 3; every other field
              still equals the reference's. Amended for #114: each finger collides as Franka's
              four boxes (franka_description 2.9.0 franka_hand.xacro), checked against those
              boxes, with the other collision geoms' contact fields; every other body's
              collision geoms still equal the reference's
  pool        every corpus edge in one Pool.rollout call (4 workers, per-item parents) returns
              each child's world and controller state bitwise, and the reference's ticks; the
              reflex-terminated edges stop on the reflex
  controller  the reflex trace, tick by tick on an MjData through Controller.tick and through
              the embedding path (begin_tick, after_step1, after_step2), equals the
              reference's state at every tick and stops at the reflex's step; each tick's
              limit use is the largest of the terms last_limits reports
  hardware    a 1 ms interpolated run of the contact edge, recorded per physics step, replayed
              through mj_franka.hardware: the issued reference equals the simulated ctrl
              bitwise and the torque the simulated torque within 1e-12 N*m; the session
              finishes after its hold with a complete trace; a misaligned start is refused
  downstream  with <downstream_trace> (examples/downstream's output on the same model and initial
              <state>), the same hold-and-step through Controller.tick gives the same qpos bytes
              at every tick
Exits 1 on the first difference.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka

# Controller.last_limits' terms; limit_use is their largest.
LIMIT_TERMS = (
    "reference_velocity",
    "reference_acceleration",
    "reference_jerk",
    "torque",
    "torque_rate",
    "measured_velocity",
)


def library_block(node, nint):
    """mj_assembly's 48 controller scalars as the library's 36 (docs/contract.md)."""
    c = node[nint:]
    return np.concatenate([c[:7], c[19:]])


def main():
    scene, ref = Path(sys.argv[1]), Path(sys.argv[2])
    model = mujoco.MjModel.from_binary_path(str(scene / "assembly.mjb"))
    nint = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_INTEGRATION)
    panda = mj_franka.Panda(model, mj_franka.Config.assembly_m1())
    parents = np.load(ref / "parents.npy")
    targets = np.load(ref / "targets.npy")
    children = np.load(ref / "children.npy")
    corpus = json.loads((ref / "corpus.json").read_text())
    P, A, T, _ = targets.shape

    # ---- pool ----
    ticks = (~np.isnan(targets[..., 0])).sum(axis=2).reshape(-1).astype(np.int32)
    q = np.nan_to_num(targets).reshape(P * A, T, 7)
    world = np.repeat(parents[:, :nint], A, axis=0)
    ctrl = np.repeat(np.stack([library_block(p, nint) for p in parents]), A, axis=0)
    out = mj_franka.Pool(panda, 4).rollout(world, ctrl, q, ticks)
    want = children.reshape(P * A, -1)
    for i, edge in enumerate(corpus["edges"]):
        where = f"edge {i} ({edge['parent']}, action {edge['action']})"
        if out["world"][i].tobytes() != want[i, :nint].tobytes():
            sys.exit(f"FAIL pool {where}: world state differs")
        if out["controller"][i].tobytes() != library_block(want[i], nint).tobytes():
            sys.exit(f"FAIL pool {where}: controller state differs")
        if out["ticks"][i] != edge["ticks"] or out["steps"][i] != edge["physics_steps"]:
            sys.exit(f"FAIL pool {where}: ticks/steps differ")
        reflex = out["stop"][i] == int(mj_franka.Stop.REFLEX)
        if reflex != (edge["verdict"] == "reflex"):
            sys.exit(f"FAIL pool {where}: stop {out['stop'][i]}, reference {edge['verdict']}")
    print(f"pool: {P * A} edges in one call equal bitwise "
          f"({int((out['stop'] == int(mj_franka.Stop.REFLEX)).sum())} reflex stops)")

    # ---- controller, tick by tick, on an MjData ----
    trace = ref / "traces" / "reflex"
    state, tq = np.load(trace / "state.npy"), np.load(trace / "q.npy")
    substeps = np.load(trace / "substeps.npy")

    def embedded(controller, data, q):
        """One tick through the embedding path, with the caller owning the step loop."""
        controller.begin_tick(data, q)
        for _ in range(5):
            mujoco.mj_step1(model, data)
            controller.after_step1(data)
            mujoco.mj_step2(model, data)
            if controller.after_step2(data):
                break
        mujoco.mj_forward(model, data)
        return controller.last_tick

    for path, tick in (("tick", lambda c, d, q: c.tick(d, q)), ("embedding path", embedded)):
        data = mujoco.MjData(model)
        mujoco.mj_setState(model, data, state[0, :nint], mujoco.mjtState.mjSTATE_INTEGRATION)
        mujoco.mj_forward(model, data)
        controller = mj_franka.Controller(panda)
        controller.restore(library_block(state[0], nint))
        got = np.zeros(nint)
        for k in range(len(tq)):
            r = tick(controller, data, tq[k])
            use, terms = controller.limit_use(data), controller.last_limits
            if use != max(max(getattr(terms, f)) for f in LIMIT_TERMS):
                sys.exit(f"FAIL controller ({path}): limit use is not its largest term, tick {k + 1}")
            mujoco.mj_getState(model, data, got, mujoco.mjtState.mjSTATE_INTEGRATION)
            if got.tobytes() != state[k + 1, :nint].tobytes() or r.substeps != substeps[k]:
                sys.exit(f"FAIL controller ({path}): reflex trace differs at tick {k + 1}")
            if controller.save().tobytes() != library_block(state[k + 1], nint).tobytes():
                sys.exit(f"FAIL controller ({path}): controller state differs at tick {k + 1}")
        if not (r.reflex and controller.stopped and controller.reflex_time == data.time):
            sys.exit(f"FAIL controller ({path}): the reflex trace did not end on the reflex")
        print(f"controller ({path}): reflex trace, {len(tq)} ticks equal bitwise, stopped after "
              f"{r.substeps} of 5 physics steps")
    # ---- the packaged model (#13): the reference scene's arm, bitwise ----
    packaged = mj_franka.models.load("panda")
    differ = []

    def raw(view, field):
        return np.asarray(getattr(view, field)).tobytes()

    def same(kind, names, fields):
        for name in names:
            a, b = getattr(packaged, kind)(name), getattr(model, kind)(name)
            differ.extend(f"{kind} {name} {f}" for f in fields if raw(a, f) != raw(b, f))

    joints = [f"joint{j}" for j in range(1, 8)]
    same("joint", joints, ["type", "range", "armature", "damping", "frictionloss", "pos", "axis"])
    same("actuator", [f"actuator{j}" for j in range(1, 8)],
         ["trntype", "gaintype", "biastype", "gainprm", "biasprm", "forcerange", "ctrlrange",
          "gear"])
    # The finger drive departs on purpose (#112; docs/api.md, "The Franka Hand"): armature 1.5 kg,
    # damping 700 N s/m, each motor bounded to 35 N, and the limits and the finger equality as
    # stiff as the hand's contacts.
    fingers_j = ["finger_joint1", "finger_joint2"]
    same("joint", fingers_j, ["type", "range", "frictionloss", "pos", "axis"])
    same("actuator", ["finger1", "finger2"],
         ["trntype", "gaintype", "biastype", "gainprm", "biasprm", "forcerange", "gear"])
    hand_geom = next(g for g in range(packaged.ngeom) if packaged.geom_contype[g]
                     and packaged.geom_bodyid[g] == packaged.body("hand").id)
    eq = 0  # the model's one equality, finger_joint1 = finger_joint2
    for n in fingers_j:
        j = packaged.joint(n)
        if not (j.armature[0] == 1.5 and j.damping[0] == 700.0
                and raw(j, "solref") == raw(packaged.geom(hand_geom), "solref")
                and raw(j, "solimp") == raw(packaged.geom(hand_geom), "solimp")):
            differ.append(f"joint {n} is not #112's finger drive")
    for n in ("finger1", "finger2"):
        if packaged.actuator(n).ctrlrange.tolist() != [-35.0, 35.0]:
            differ.append(f"actuator {n} ctrlrange is not +-35 N")
    if not (packaged.neq == 1 and packaged.eq_solref[eq].tobytes()
            == packaged.geom_solref[hand_geom].tobytes()
            and packaged.eq_solimp[eq].tobytes() == packaged.geom_solimp[hand_geom].tobytes()):
        differ.append("the finger equality is not as stiff as the hand's contacts")
    bodies = [packaged.body(i).name for i in range(1, packaged.nbody)]
    same("body", bodies, ["mass", "inertia", "ipos", "iquat", "pos", "quat"])
    same("site", ["grasp"], ["pos", "quat"])
    for name in bodies:
        pid, rid = packaged.body(name).id, model.body(name).id
        if packaged.body_gravcomp[pid] != model.body_gravcomp[rid]:
            differ.append(f"body {name} gravcomp")

    # conaffinity departs from the reference on purpose (#110): 3 in the packaged arm, so robot
    # geoms also collide with each other, against the reference's 1.
    def collision(m, name):
        b = m.body(name).id
        fields = ("type", "size", "pos", "quat", "contype", "friction", "solref", "solimp")
        return [tuple(raw(m.geom(g), f) for f in fields)
                for g in range(m.ngeom) if m.geom_bodyid[g] == b and m.geom_contype[g]]

    fingers = ("left_finger", "right_finger")
    differ.extend(f"body {n} collision geoms" for n in bodies
                  if n not in fingers and collision(packaged, n) != collision(model, n))
    # The fingers depart on purpose (#114): Franka's four boxes per finger, (pos, quat, half
    # sizes) in the finger's frame from franka_hand.xacro (the diagonal box turned pi/6 about x),
    # with the contact fields of the hand's collision geom.
    c, s15 = np.cos(np.pi / 12), np.sin(np.pi / 12)
    boxes = [((0, 0.0185, 0.011), (1, 0, 0, 0), (0.011, 0.0075, 0.01)),
             ((0, 0.0068, 0.0022), (1, 0, 0, 0), (0.011, 0.0044, 0.0019)),
             ((0, 0.0159, 0.02835), (c, s15, 0, 0), (0.00875, 0.0035, 0.01175)),
             ((0, 0.00758, 0.04525), (1, 0, 0, 0), (0.00875, 0.0076, 0.00925))]
    hand = [g for g in range(packaged.ngeom)
            if packaged.geom_bodyid[g] == packaged.body("hand").id and packaged.geom_contype[g]]
    for n in fingers:
        geoms = [g for g in range(packaged.ngeom)
                 if packaged.geom_bodyid[g] == packaged.body(n).id and packaged.geom_contype[g]]
        fit = len(geoms) == len(boxes) and all(
            packaged.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
            and np.allclose(packaged.geom_pos[g], pos, rtol=0, atol=1e-12)
            and np.allclose(packaged.geom_quat[g], quat, rtol=0, atol=1e-12)
            and np.allclose(packaged.geom_size[g], size, rtol=0, atol=1e-12)
            and all(raw(packaged.geom(g), f) == raw(packaged.geom(hand[0]), f)
                    for f in ("contype", "conaffinity", "friction", "solref", "solimp"))
            for g, (pos, quat, size) in zip(geoms, boxes))
        if not fit:
            differ.append(f"body {n} collision geoms are not Franka's finger boxes")
    differ.extend(f"body {n} conaffinity" for n in bodies
                  for g in range(packaged.ngeom)
                  if packaged.geom_bodyid[g] == packaged.body(n).id and packaged.geom_contype[g]
                  and packaged.geom_conaffinity[g] != 3)
    if differ:
        sys.exit(f"FAIL models: the packaged Panda differs from the reference arm: {differ}")
    # grasp_force is the total (#112): up to 70 N on the packaged hand; beyond its ctrlrange, or
    # negative, or not finite, it is refused rather than clamped by MuJoCo.
    for force, accepted in ((70.0, True), (70.5, False), (-1.0, False), (float("nan"), False)):
        cfg = mj_franka.models.config("panda")
        cfg.grasp_force = force
        try:
            mj_franka.Panda(packaged, cfg)
            ok = accepted
        except ValueError:
            ok = not accepted
        if not ok:
            sys.exit(f"FAIL models: grasp_force {force} N {'refused' if accepted else 'accepted'}")
    profile = mj_franka.models.config("panda")
    if (packaged.opt.timestep != 0.001 or profile.substeps != 10 or not profile.interpolate
            or profile.tick != 0.01):
        sys.exit("FAIL models: the panda profile is not 10 interpolated 1 ms steps per 10 ms tick")
    print(f"models: the packaged Panda's {len(joints)} joints, 9 actuators, {len(bodies)} bodies, "
          f"collision geoms (the fingers' Franka's boxes) and grasp site equal the reference "
          f"arm bitwise; its profile is 10 "
          f"interpolated 1 ms steps per tick")

    # ---- the affine mapping on unlimited joints and controls ----
    # A position servo with gain kp and bias (0, -kp, 0) holds ctrl = q, so the affine mapping
    # must give back the target. Unlimited ranges are [0, 0] in the model and must not clamp.
    def chain(joint_range, ctrl_range, kp):
        bodies = "".join(
            f'<body pos="0 0 .1"><joint name="j{i}" axis="0 0 1" {joint_range}/>'
            f'<geom size=".02" mass="1"/>' for i in range(7)) + "</body>" * 7
        acts = "".join(
            f'<general name="a{i}" joint="j{i}" gainprm="{kp}" biasprm="0 -{kp} 0" {ctrl_range}/>'
            for i in range(7))
        return mujoco.MjModel.from_xml_string(
            f'<mujoco><compiler angle="radian"/><option timestep="0.002"/>'
            f'<worldbody>{bodies}</worldbody>'
            f'<actuator>{acts}</actuator></mujoco>')

    cfg = mj_franka.Config()
    cfg.joints = [f"j{i}" for i in range(7)]
    cfg.actuators = [f"a{i}" for i in range(7)]
    cfg.fingers = ["", ""]
    cfg.reflex = False
    cfg.mapping = mj_franka.TargetMapping.AFFINE
    qa = np.array([-4.0, -2.5, -1.0, 0.5, 1.5, 3.0, 5.0])
    for joint_range, ctrl_range in (
        ('limited="false"', 'ctrllimited="false"'),
        ('range="-6 6"', 'ctrllimited="false"'),
        ('limited="false"', 'ctrlrange="-6 6"'),
    ):
        m = chain(joint_range, ctrl_range, 100)
        d = mujoco.MjData(m)
        c = mj_franka.Controller(mj_franka.Panda(m, cfg))
        c.reset(qa)
        c.begin_tick(d, qa)
        if not np.allclose(d.ctrl, qa, rtol=1e-15, atol=0):
            sys.exit(f"FAIL mapping ({joint_range}, {ctrl_range}): ctrl {d.ctrl} for targets {qa}")
    try:
        mj_franka.Panda(chain('limited="false"', 'ctrllimited="false"', 0), cfg)
        sys.exit("FAIL mapping: a zero-gain servo was accepted for the affine mapping")
    except ValueError:
        pass
    print("mapping: affine targets pass unclamped through unlimited joints and controls; "
          "a zero gain is refused")

    # ---- checkpoints: split mid-run and resume on another MjData; branch through the pool ----
    cases = dict(line.split(maxsplit=1) for line in (ref / "bench_cases.txt").read_text().splitlines())
    e = int(cases["contact_edge"].split()[0])
    node, eq = parents[e // A], targets.reshape(P * A, T, 7)[e]
    n = int((~np.isnan(eq[:, 0])).sum())
    tcp = node[nint + 7:nint + 19]
    start = mj_franka.Checkpoint.from_state(panda, node[:nint], library_block(node, nint), tcp)

    def run(cp, data, ctl, qs, panda=panda):
        cp.restore(panda, data, ctl)
        out = []
        for qk in qs:
            ctl.tick(data, qk)
            ctl.limit_use(data)
            out.append(mj_franka.Checkpoint.capture(panda, data, ctl, tcp))
        return out

    whole = run(start, mujoco.MjData(model), mj_franka.Controller(panda), eq[:n])
    k = n // 2
    tail = run(whole[k - 1], mujoco.MjData(model), mj_franka.Controller(panda), eq[k:n])
    if any(not (a == b) for a, b in zip(whole[k:], tail)):
        sys.exit("FAIL checkpoint: the resumed run differs from the uninterrupted one")
    branch = mj_franka.Pool(panda, 4).rollout(start, q[e // A * A:(e // A + 1) * A],
                                              ticks[e // A * A:(e // A + 1) * A])
    for i, child in enumerate(branch["children"]):
        j = e // A * A + i
        if (child.world.tobytes() != out["world"][j].tobytes()
                or child.controller.tobytes() != out["controller"][j].tobytes()
                or child.extra.tobytes() != tcp.tobytes()):
            sys.exit(f"FAIL checkpoint: pool child {i} differs from the array pool's")
    other = mj_franka.Panda(model, mj_franka.Config.assembly_m1())
    other_cfg = mj_franka.Config.assembly_m1()
    other_cfg.grasp_force = 61.0
    try:
        start.restore(mj_franka.Panda(model, other_cfg), mujoco.MjData(model),
                      mj_franka.Controller(other))
        sys.exit("FAIL checkpoint: another configuration accepted the checkpoint")
    except ValueError:
        pass
    print(f"checkpoint: contact edge split at tick {k} of {n} resumes bitwise on another MjData; "
          f"{A} children through the pool equal the array path's; another configuration refuses it")

    # ---- target interpolation (#6): the ramp, and a resume that must not need its start ----
    icfg = mj_franka.Config.assembly_m1()
    icfg.interpolate = True
    ipanda = mj_franka.Panda(model, icfg)
    acts = [model.actuator(f"actuator{j}").id for j in range(1, 8)]
    data = mujoco.MjData(model)
    ctl = mj_franka.Controller(ipanda)
    istart = mj_franka.Checkpoint.from_state(ipanda, node[:nint], library_block(node, nint), tcp)
    istart.restore(ipanda, data, ctl)
    prev = np.array(ctl.command_q)
    for qk in eq[:n]:
        ctl.begin_tick(data, qk)
        for s in range(5):
            mujoco.mj_step1(model, data)
            ctl.after_step1(data)
            ramp = qk if s == 4 else prev + (s + 1) / 5 * (qk - prev)
            if data.ctrl[acts].tobytes() != np.asarray(ramp, dtype=float).tobytes():
                sys.exit(f"FAIL interpolation: step {s} ctrl {data.ctrl[acts]}, ramp {ramp}")
            mujoco.mj_step2(model, data)
            if ctl.after_step2(data):
                break
        mujoco.mj_forward(model, data)
        ctl.limit_use(data)
        prev = qk
    hold = [mujoco.MjData(model) for _ in range(2)]
    for p, d in zip((ipanda, panda), hold):
        c = mj_franka.Controller(p)
        mj_franka.Checkpoint.from_state(p, node[:nint], library_block(node, nint), tcp).restore(
            p, d, c)
        c.tick(d, np.array(c.command_q))
    if hold[0].qpos.tobytes() != hold[1].qpos.tobytes():
        sys.exit("FAIL interpolation: holding the current command differs from no interpolation")
    iwhole = run(istart, mujoco.MjData(model), mj_franka.Controller(ipanda), eq[:n], ipanda)
    itail = run(iwhole[k - 1], mujoco.MjData(model), mj_franka.Controller(ipanda), eq[k:n], ipanda)
    if any(not (a == b) for a, b in zip(iwhole[k:], itail)):
        sys.exit("FAIL interpolation: the resumed run differs from the uninterrupted one")
    if all(a.world.tobytes() == b.world.tobytes() for a, b in zip(iwhole, whole)):
        sys.exit("FAIL interpolation: the interpolated run equals the stepped one")
    print(f"interpolation: every step's ctrl is the ramp from the last command, ending on the "
          f"target; a hold is unchanged; split at tick {k} of {n} resumes bitwise")

    # ---- the hardware session (#6): recorded 1 ms observations through mj_franka.hardware ----
    from mj_franka import hardware
    hmodel = mujoco.MjModel.from_binary_path(str(scene / "assembly.mjb"))
    hmodel.opt.timestep = 0.001
    hcfg = mj_franka.Config.assembly_m1()
    hcfg.substeps, hcfg.interpolate, hcfg.reflex = 10, True, False
    hpanda = mj_franka.Panda(hmodel, hcfg)
    qadr = [hmodel.joint(f"joint{j}").qposadr[0] for j in range(1, 8)]
    dadr = [hmodel.joint(f"joint{j}").dofadr[0] for j in range(1, 8)]
    hacts = [hmodel.actuator(f"actuator{j}").id for j in range(1, 8)]
    hold = 20
    data = mujoco.MjData(hmodel)
    mujoco.mj_setState(hmodel, data, node[:nint], mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(hmodel, data)
    ctl = mj_franka.Controller(hpanda)
    q0 = data.qpos[qadr].copy()
    ctl.reset(q0)
    obs = {k: [] for k in ("q", "dq", "coriolis")}
    sim_ref, sim_tau = [], []
    for k in range(n + hold + 1):
        ctl.begin_tick(data, eq[min(k, n - 1)])
        for _ in range(10):
            mujoco.mj_step1(hmodel, data)
            obs["q"].append(data.qpos[qadr].copy())
            obs["dq"].append(data.qvel[dadr].copy())
            obs["coriolis"].append(data.qfrc_bias[dadr] - data.qfrc_gravcomp[dadr])
            ctl.after_step1(data)
            sim_ref.append(data.ctrl[hacts].copy())
            mujoco.mj_step2(hmodel, data)
            ctl.after_step2(data)
            sim_tau.append(data.actuator_force[hacts] + data.qfrc_applied[dadr])
        ctl.limit_use(data)
        mujoco.mj_forward(hmodel, data)
    obs = {k: np.array(v) for k, v in obs.items()}
    session = hardware.Session(hardware.Config())
    if not session.submit(np.ascontiguousarray(eq[:n])):
        sys.exit("FAIL hardware: the targets were not queued")
    session.finish(hold)
    if session.start(q0) != hardware.Status.RUNNING:
        sys.exit(f"FAIL hardware: start refused: {session.refusal}")
    out = hardware.run_recorded(session, obs)
    trace = session.drain()
    # The session ends one period after the hold's last tick; that last command (finished) is
    # the robot's, not the simulation's.
    steps = (n + hold) * 10 + 1
    if out["q_ref"].shape != (steps, 7) or not out["finished"][-1] or out["finished"][:-1].any():
        sys.exit(f"FAIL hardware: {len(out['q_ref'])} commands, expected {steps}")
    got_ref, want_ref = out["q_ref"][:-1], np.array(sim_ref[:steps - 1])
    if got_ref.tobytes() != want_ref.tobytes():
        first = np.flatnonzero((got_ref != want_ref).any(axis=1))[0]
        sys.exit(f"FAIL hardware: q_ref differs from the simulated ctrl at period {first}")
    tau_err = np.abs(out["tau"][:-1] - np.array(sim_tau[:steps - 1])).max()
    if tau_err > 1e-12:
        sys.exit(f"FAIL hardware: tau differs from the simulated torque by {tau_err}")
    if session.status != hardware.Status.FINISHED or len(trace["step"]) != steps \
            or trace["q"].tobytes() != obs["q"][:steps].tobytes() \
            or trace["tau"].tobytes() != out["tau"].tobytes() \
            or not trace["flags"][-1] & hardware.LAST:
        sys.exit(f"FAIL hardware: status {session.status}, {len(trace['step'])} trace rows")
    refused = hardware.Session()
    off = eq[0].copy()
    off[3] += 0.1
    refused.submit(off[None])
    if refused.start(q0) != hardware.Status.REFUSED or len(refused.drain()["step"]):
        sys.exit("FAIL hardware: a first target 0.1 rad off was not refused before any command")
    print(f"hardware: {steps} recorded 1 ms periods replayed through a Session: q_ref equals the "
          f"simulated ctrl bitwise, tau within {tau_err:.1e} N*m, finished after the "
          f"{hold}-tick hold, trace complete; a misaligned start is refused")

    if len(sys.argv) > 3:
        want = np.fromfile(sys.argv[3]).reshape(-1, model.nq)
        data = mujoco.MjData(model)
        if len(sys.argv) > 4:
            mujoco.mj_setState(model, data, np.fromfile(sys.argv[4]),
                               mujoco.mjtState.mjSTATE_INTEGRATION)
        mujoco.mj_forward(model, data)
        controller = mj_franka.Controller(panda)
        arm = [model.joint(f"joint{j}").qposadr[0] for j in range(1, 8)]
        q = data.qpos[arm].copy()
        controller.reset(q)
        for k in range(len(want)):
            if k == 50:
                q[6] += 0.1
            controller.tick(data, q)
            controller.limit_use(data)
            if data.qpos.tobytes() != want[k].tobytes():
                sys.exit(f"FAIL downstream: qpos differs at tick {k + 1}")
        print(f"downstream: the C++ example's {len(want)}-tick trace reproduced bitwise")
    print("PASS")


if __name__ == "__main__":
    main()
