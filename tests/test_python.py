"""The Python package against the frozen reference (issue #2), from an installed wheel.

    python tests/test_python.py <scene_dir> <reference_dir> [<downstream_trace> [<state>]]

Through mj_franka's Python API on mujoco's own MjModel and MjData:
  pool        every corpus edge in one Pool.rollout call (4 workers, per-item parents) returns
              each child's world and controller state bitwise, and the reference's ticks; the
              reflex-terminated edges stop on the reflex
  controller  the reflex trace, tick by tick through Controller.tick on an MjData, equals the
              reference's state at every tick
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
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, state[0, :nint], mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    controller = mj_franka.Controller(panda)
    controller.restore(library_block(state[0], nint))
    got = np.zeros(nint)
    for k in range(len(tq)):
        r = controller.tick(data, tq[k])
        controller.limit_use(data)
        mujoco.mj_getState(model, data, got, mujoco.mjtState.mjSTATE_INTEGRATION)
        if got.tobytes() != state[k + 1, :nint].tobytes() or r.substeps != substeps[k]:
            sys.exit(f"FAIL controller: reflex trace differs at tick {k + 1}")
        if controller.save().tobytes() != library_block(state[k + 1], nint).tobytes():
            sys.exit(f"FAIL controller: controller state differs at tick {k + 1}")
    if not (r.reflex and controller.stopped):
        sys.exit("FAIL controller: the reflex trace did not end on the reflex")
    print(f"controller: reflex trace, {len(tq)} ticks equal bitwise, stopped after "
          f"{r.substeps} of 5 physics steps")
    # ---- checkpoints: split mid-run and resume on another MjData; branch through the pool ----
    cases = dict(line.split(maxsplit=1) for line in (ref / "bench_cases.txt").read_text().splitlines())
    e = int(cases["contact_edge"].split()[0])
    node, eq = parents[e // A], targets.reshape(P * A, T, 7)[e]
    n = int((~np.isnan(eq[:, 0])).sum())
    tcp = node[nint + 7:nint + 19]
    start = mj_franka.Checkpoint.from_state(panda, node[:nint], library_block(node, nint), tcp)

    def run(cp, data, ctl, qs):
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
