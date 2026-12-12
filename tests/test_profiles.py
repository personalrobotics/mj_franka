"""The Panda and FR3 profiles through the same API, from the installed package (#17, docs/fr3.md).

    python tests/test_profiles.py <report.json>

For each robot profile (mj_franka.models.ROBOTS), on its packaged model, declared before the first
run:
  quickstart  python -m mj_franka.quickstart --robot <robot> exits 0: no reflex, and the worst
              limit use at most 1 over the smooth move.
  contact     the fingertips pressed on a table (examples/press.py's approach) are in contact with
              it at each of the 20 ticks before the split.
  siblings    25 presses deeper than the split (joint 2, 0.002 to 0.050 rad) in one Pool.rollout
              call: at least one holds to its end and at least one stops on the reflex. The same
              call with 1 worker instead of 4 gives every child byte for byte.
  replay      the deepest press that held, replayed from the checkpoint library-stepped and
              caller-stepped, ends in its batch child byte for byte (world and controller); the
              shallowest reflex stop, replayed tick by tick, stops at the batch's tick and step.
Across profiles:
  identity    Config.fr3().robot is "fr3", Config.panda().robot "panda", and their config_ids
              differ.
  refused     the FR3 model with the Panda profile raises ValueError (the model names its robot);
              a Panda checkpoint restored into an FR3 controller raises ValueError.
The report holds, per profile, the quickstart output's digest, the split, every sibling's stop and
a digest of its child; two runs on one host must write it byte for byte. Exits 1 on any failure.
"""

import contextlib
import hashlib
import io
import json
import math
import sys

import mujoco
import numpy as np

import mj_franka
from mj_franka import quickstart

DEPTHS = [0.002 * (i + 1) for i in range(25)]
PRESS, HOLD = 50, 50
SPLIT_TICKS = 20

failures = []


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def scene(robot):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
    return spec.compile()


def world(model, data):
    out = np.empty(mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(model, data, out, mujoco.mjtState.mjSTATE_INTEGRATION)
    return out


def digest(cp):
    return hashlib.sha256(cp.world.tobytes() + cp.controller.tobytes()).hexdigest()


def split(robot):
    """The press approach: the model, profile, checkpoint and joint targets at the split."""
    model = scene(robot)
    panda = mj_franka.Panda(model, mj_franka.models.config(robot))
    table = model.geom("table").id
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    controller = mj_franka.Controller(panda)
    q = data.qpos[:7].copy()
    controller.reset(q)

    def tick():
        result = controller.tick(data, q)
        controller.limit_use(data)
        return not result.reflex

    def touching():
        return any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon])

    ok = True
    for _ in range(35):
        q[1] += 0.001
        ok &= tick()
    for _ in range(30):
        ok &= tick()
    while not touching():
        q[1] += 0.0001
        ok &= tick()
    held = 0
    for _ in range(SPLIT_TICKS):
        ok &= tick()
        held += touching()
    check(ok, f"{robot} contact: the approach ran without a reflex")
    check(held == SPLIT_TICKS, f"{robot} contact: in contact at {held} of the {SPLIT_TICKS} ticks "
          "before the split")
    return model, panda, mj_franka.Checkpoint.capture(panda, data, controller), q.copy(), data.time


def profile(robot):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = quickstart.main(["--robot", robot])
    check(code == 0, f"{robot} quickstart: exit {code}")
    report = {"quickstart_sha256": hashlib.sha256(out.getvalue().encode()).hexdigest()}

    model, panda, cp, contact, t = split(robot)
    report["split"] = {"time": round(t, 6), "joint2_target": contact[1].hex()}
    ticks = PRESS + HOLD
    targets = np.repeat(contact[None, None, :], len(DEPTHS), axis=0).repeat(ticks, axis=1)
    for i, depth in enumerate(DEPTHS):
        for k in range(ticks):
            s = min(1.0, (k + 1) / PRESS)
            targets[i, k, 1] = contact[1] + depth * (1.0 - math.cos(math.pi * s)) / 2.0
    n = np.full(len(DEPTHS), ticks, np.int32)
    batch = mj_franka.Pool(panda, workers=4).rollout(cp, targets, n)
    single = mj_franka.Pool(panda, workers=1).rollout(cp, targets, n)
    stops = [int(s) for s in batch["stop"]]
    held = [i for i, s in enumerate(stops) if s == int(mj_franka.Stop.NONE)]
    stopped = [i for i, s in enumerate(stops) if s == int(mj_franka.Stop.REFLEX)]
    check(bool(held) and bool(stopped), f"{robot} siblings: {len(held)} held, {len(stopped)} "
          "stopped on the reflex")
    same = all(digest(a) == digest(b) for a, b in zip(batch["children"], single["children"]))
    check(same, f"{robot} siblings: 4 workers and 1 worker give the same {len(DEPTHS)} children")
    report["siblings"] = [
        {"depth": DEPTHS[i], "stop": stops[i], "ticks": int(batch["ticks"][i]),
         "stop_substep": int(batch["stop_substep"][i]), "child": digest(batch["children"][i])}
        for i in range(len(DEPTHS))]

    if held:
        best = max(held)
        child = batch["children"][best]
        data, controller = mujoco.MjData(model), mj_franka.Controller(panda)
        cp.restore(panda, data, controller)
        controller.run(data, targets[best])
        library = (world(model, data).tobytes() == child.world.tobytes()
                   and controller.save().tobytes() == child.controller.tobytes())
        data, controller = mujoco.MjData(model), mj_franka.Controller(panda)
        cp.restore(panda, data, controller)
        for target in targets[best]:
            controller.begin_tick(data, target)
            for _ in range(panda.config.substeps):
                mujoco.mj_step1(model, data)
                controller.after_step1(data)
                mujoco.mj_step2(model, data)
                if controller.after_step2(data):
                    break
            mujoco.mj_forward(model, data)
            controller.limit_use(data)
        caller = (world(model, data).tobytes() == child.world.tobytes()
                  and controller.save().tobytes() == child.controller.tobytes())
        check(library and caller, f"{robot} replay: depth {DEPTHS[best]:.3f} rad equals its batch "
              f"child (library-stepped {library}, caller-stepped {caller})")
        report["selected"] = best
    if stopped:
        first = min(stopped)
        data, controller = mujoco.MjData(model), mj_franka.Controller(panda)
        cp.restore(panda, data, controller)
        for k, target in enumerate(targets[first]):
            result = controller.tick(data, target, False)
            if result.reflex:
                break
            controller.limit_use(data)
        same = (result.reflex and k + 1 == batch["ticks"][first]
                and result.substeps == batch["stop_substep"][first])
        check(bool(same), f"{robot} replay: the reflex stop at depth {DEPTHS[first]:.3f} rad comes "
              f"at tick {k + 1}, step {result.substeps} (batch: tick {int(batch['ticks'][first])}, "
              f"step {int(batch['stop_substep'][first])})")
    return report, (model, panda, cp)


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    report = {"mujoco": mujoco.__version__, "robots": {}}
    made = {}
    for robot in mj_franka.models.ROBOTS:
        report["robots"][robot], made[robot] = profile(robot)

    p, f = mj_franka.models.config("panda"), mj_franka.models.config("fr3")
    check(p.robot == "panda" and f.robot == "fr3", "identity: the profiles name their robots")
    fr3_model, fr3_panda, _ = made["fr3"]
    panda_cp = made["panda"][2]
    untagged = mj_franka.models.load("panda")  # names no robot: takes either profile

    def config_id(config):
        panda = mj_franka.Panda(untagged, config)
        data = mujoco.MjData(untagged)
        return mj_franka.Checkpoint.capture(panda, data, mj_franka.Controller(panda)).config_id

    check(config_id(p) != config_id(f), "identity: the Panda and FR3 profiles' config_ids differ")
    try:
        mj_franka.Panda(fr3_model, p)
        check(False, "refused: the FR3 model with the Panda profile was accepted")
    except ValueError as e:
        check(True, f"refused: the FR3 model with the Panda profile ({e})")
    try:
        panda_cp.restore(fr3_panda, mujoco.MjData(fr3_model), mj_franka.Controller(fr3_panda))
        check(False, "refused: a Panda checkpoint restored into an FR3 controller")
    except ValueError as e:
        check(True, f"refused: a Panda checkpoint into an FR3 controller ({e})")

    with open(sys.argv[1], "w") as out:
        json.dump(report, out, indent=1, sort_keys=True)
        out.write("\n")
    print(f"{'FAILED: ' + str(len(failures)) if failures else 'all checks passed'}; "
          f"report {sys.argv[1]}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
