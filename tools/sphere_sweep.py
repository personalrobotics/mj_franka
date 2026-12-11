"""Where does one decision of the sphere demo show all three behaviors? (docs/mpc.md, issue #38)

    python tools/sphere_sweep.py <out.json>

For each reach heading, reference speed and translational stiffness, it runs mj_franka.SphereMpc
(the deterministic clock) until its first decision: every candidate branched from the state at the
end of the approach to the start, one gain setting. It counts the candidates by behavior: stop (by
cause), slide, touch, clear. A configuration qualifies when at least one candidate ends in the
collision reflex, one slides and one clears. The scene, candidates, horizon and classification are
the demo's (examples/mpc_sphere.py).
"""

import itertools
import json
import sys
from pathlib import Path

import numpy as np

import mj_franka as mf

HEADINGS = (30, 45, 60, 75, 90, 105, 120)  # degrees from +x
SPEEDS = (0.04, 0.08, 0.10, 0.12)  # m/s
STIFFNESSES = (100.0, 200.0, 300.0, 400.0)  # N/m
BEHAVIORS = ("stop", "slide", "touch", "clear")


def first_decision(heading, speed, k):
    c = mf.MpcConfig()
    c.task.heading, c.task.speed = np.radians(heading), speed
    c.impedance.stiffness, c.impedance.damping = mf.compliance_gains([k] * 3, [10.0] * 3)
    c.timing.max_decisions = 1
    mpc = mf.SphereMpc(mf.Panda(mf.sphere_scene(c.task), mf.models.config("panda")), c)
    mpc.start()
    decisions = []
    while not decisions and not mpc.wait(0.01):
        decisions += mpc.decisions()
    mpc.stop()
    mpc.wait()
    decisions += mpc.decisions()
    return (decisions[0] if decisions else None), mpc.status


def main():
    rows = []
    for heading, speed, k in itertools.product(HEADINGS, SPEEDS, STIFFNESSES):
        d, status = first_decision(heading, speed, k)
        if d is None:
            rows.append(dict(heading=heading, speed=speed, stiffness=k,
                             error=f"no decision: {status.name.lower()}"))
            print(f"heading {heading:3d}, speed {speed:.2f}, K {k:3.0f}: {rows[-1]['error']}")
            continue
        behaviors = [BEHAVIORS[b] for b in d["behavior"]]
        count = {b: behaviors.count(b) for b in BEHAVIORS}
        count["reflex"] = int(sum(s == int(mf.MotionStatus.REFLEX) for s in d["status"]))
        ok = count["reflex"] > 0 and count["slide"] > 0 and count["clear"] > 0
        w = int(d["winner"])
        rows.append(dict(heading=heading, speed=speed, stiffness=k, qualifies=ok, **count,
                         selected=w if w >= 0 else None,
                         selected_behavior=behaviors[w] if w >= 0 else None,
                         behaviors=behaviors))
        print(f"heading {heading:3d}, speed {speed:.2f}, K {k:3.0f}: {count['reflex']} reflex, "
              f"{count['stop'] - count['reflex']} other stop, {count['slide']} slide, "
              f"{count['touch']} touch, {count['clear']} clear"
              f"{'  qualifies' if ok else ''}; selected {rows[-1]['selected_behavior']}")
    Path(sys.argv[1]).write_text(json.dumps(rows, indent=1) + "\n")
    print(f"{sum(r.get('qualifies', False) for r in rows)} of {len(rows)} configurations qualify")


if __name__ == "__main__":
    main()
