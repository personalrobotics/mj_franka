"""Press the Panda's fingertips on a table: a contact checkpoint, sibling presses in one batch,
the selected press replayed two ways, and a reflex stop read back (docs/guide.md).

    python examples/press.py

Needs only the installed package. Exits 1 if a replay differs from the batch's result.
"""

import math
import sys

import mujoco
import numpy as np

import mj_franka

DEPTHS = [0.006 * (i + 1) for i in range(8)]  # rad past contact on joint 2, one per sibling
PRESS, HOLD = 50, 50  # ticks: a cosine ramp to the depth, then holding it
STOPS = {int(s): s.name for s in (mj_franka.Stop.NONE, mj_franka.Stop.REFLEX,
                                  mj_franka.Stop.TASK, mj_franka.Stop.LIMIT)}
LOADS = [f"joint {j} torque" for j in range(1, 8)] + [
    f"{a} {c} at the grasp site" for a in ("force", "moment") for c in "xyz"]


def scene():
    """The packaged Panda and a table whose top is 1.2 cm below the fingertips at home."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
    return spec.compile()


def world(model, data):
    """The world state a checkpoint holds: mjSTATE_INTEGRATION."""
    out = np.empty(mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(model, data, out, mujoco.mjtState.mjSTATE_INTEGRATION)
    return out


def main():
    model = scene()
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    table = model.geom("table").id

    # ---- approach: move joint 2 down quickly, then creep until the fingertips touch ----
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    controller = mj_franka.Controller(panda)
    q = data.qpos[:7].copy()
    controller.reset(q)

    def tick():
        result = controller.tick(data, q)
        controller.limit_use(data)
        if result.reflex:
            sys.exit("FAIL: the reflex stopped the approach")

    def touching():
        return any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon])

    for _ in range(35):
        q[1] += 0.001
        tick()
    for _ in range(30):
        tick()
    while not touching():  # 0.1 mrad per tick: about 0.6 mm/s at the fingertips
        q[1] += 0.0001
        tick()
    for _ in range(20):
        tick()
    contact = q.copy()
    cp = mj_franka.Checkpoint.capture(panda, data, controller)
    print(f"contact checkpoint at t = {data.time:.3f} s, joint 2 target {contact[1]:+.4f} rad")

    # ---- siblings: one batch call, one press depth each, from the same checkpoint ----
    ticks = PRESS + HOLD
    targets = np.repeat(contact[None, None, :], len(DEPTHS), axis=0).repeat(ticks, axis=1)
    for i, depth in enumerate(DEPTHS):
        for k in range(ticks):
            s = min(1.0, (k + 1) / PRESS)
            targets[i, k, 1] = contact[1] + depth * (1.0 - math.cos(math.pi * s)) / 2.0
    pool = mj_franka.Pool(panda, workers=4)
    out = pool.rollout(cp, targets, np.full(len(DEPTHS), ticks, np.int32))
    print(f"{len(DEPTHS)} siblings in one Pool.rollout call:")
    print(f"{'depth [rad]':>12} {'stop':>7} {'ticks':>6} {'joint 2 [rad]':>14}")
    for i, depth in enumerate(DEPTHS):
        child = mujoco.MjData(model)
        out["children"][i].restore(panda, child, mj_franka.Controller(panda))
        print(f"{depth:12.3f} {STOPS[int(out['stop'][i])]:>7} {int(out['ticks'][i]):6d} "
              f"{child.qpos[1]:14.4f}")

    # ---- select the deepest press that held, and replay it from the checkpoint twice ----
    held = [i for i in range(len(DEPTHS)) if out["stop"][i] == mj_franka.Stop.NONE]
    best = max(held, key=lambda i: DEPTHS[i])
    child = out["children"][best]

    data, controller = mujoco.MjData(model), mj_franka.Controller(panda)
    cp.restore(panda, data, controller)
    controller.run(data, targets[best])  # library-stepped: the controller steps physics
    library = world(model, data).tobytes() == child.world.tobytes() and \
        controller.save().tobytes() == child.controller.tobytes()

    data, controller = mujoco.MjData(model), mj_franka.Controller(panda)
    cp.restore(panda, data, controller)
    for target in targets[best]:  # caller-stepped: you step physics, the controller hooks in
        controller.begin_tick(data, target)
        for _ in range(panda.config.substeps):
            mujoco.mj_step1(model, data)
            controller.after_step1(data)
            mujoco.mj_step2(model, data)
            if controller.after_step2(data):
                break
        mujoco.mj_forward(model, data)
        controller.limit_use(data)
    caller = world(model, data).tobytes() == child.world.tobytes() and \
        controller.save().tobytes() == child.controller.tobytes()
    print(f"selected depth {DEPTHS[best]:.3f} rad; replayed from the checkpoint, the batch's "
          f"child equals: library-stepped {library}, caller-stepped {caller}")

    # ---- read the shallowest stopped press back: requested, measured, the reflex event ----
    stopped = min((i for i in range(len(DEPTHS)) if out["stop"][i] == mj_franka.Stop.REFLEX),
                  key=lambda i: DEPTHS[i], default=None)
    if stopped is None:
        sys.exit("FAIL: no press reached the reflex")
    data, controller = mujoco.MjData(model), mj_franka.Controller(panda)
    cp.restore(panda, data, controller)
    for k, target in enumerate(targets[stopped]):
        result = controller.tick(data, target, False)  # stop where the reflex stopped it
        if result.reflex:
            break
        controller.limit_use(data)
    use = np.abs(result.load) / np.asarray(panda.config.reflex_thresholds)
    worst = int(np.argmax(use))
    print(f"depth {DEPTHS[stopped]:.3f} rad stopped on the reflex in tick {k + 1}, physics step "
          f"{result.substeps} of {panda.config.substeps} (batch: tick {int(out['ticks'][stopped])}, "
          f"step {int(out['stop_substep'][stopped])})")
    print(f"  requested joint 2 {target[1]:+.4f} rad, measured {data.qpos[1]:+.4f} rad")
    print(f"  reflex use {result.reflex_use:.3f}: {LOADS[worst]} {result.load[worst]:+.2f} "
          f"against its threshold {panda.config.reflex_thresholds[worst]:.0f}")
    same = (k + 1 == out["ticks"][stopped] and result.substeps == out["stop_substep"][stopped])
    return 0 if library and caller and same else 1


if __name__ == "__main__":
    raise SystemExit(main())
