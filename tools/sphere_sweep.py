"""Where does one decision of the sphere demo show all three behaviors? (docs/mpc.md, issue #38)

    python tools/sphere_sweep.py <out.json>

For each reach heading, reference speed and translational stiffness, it builds the demo's start
checkpoint (examples/mpc_sphere.py), runs its first decision's batch (every candidate from that
one checkpoint, one gain setting), and counts the candidates by behavior: stop (by cause), slide,
touch, clear. A configuration qualifies when at least one candidate ends in the collision reflex,
one slides and one clears. The scene, candidates, horizon and classification are the demo's.
"""

import itertools
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))
import mpc_sphere as demo  # noqa: E402

HEADINGS = (30, 45, 60, 75, 90, 105, 120)  # degrees from +x
SPEEDS = (0.04, 0.08, 0.10, 0.12)  # m/s
STIFFNESSES = (100.0, 200.0, 300.0, 400.0)  # N/m


def main():
    rows = []
    for heading, speed, k in itertools.product(HEADINGS, SPEEDS, STIFFNESSES):
        d = demo.Demo(k, np.radians(heading), speed)
        try:
            checkpoint = d.start()
        except RuntimeError as e:
            rows.append(dict(heading=heading, speed=speed, stiffness=k, error=str(e)))
            print(f"heading {heading:3d}, speed {speed:.2f}, K {k:3.0f}: {e}")
            continue
        ee = d.control.forward(d.d.qpos[:7].copy())[:3, 3]
        _, _, judged, winner, _ = d.decide(checkpoint, ee)
        count = {b: sum(j["behavior"] == b for j in judged)
                 for b in ("stop", "slide", "touch", "clear")}
        count["reflex"] = sum(j["status"] == "reflex" for j in judged)
        ok = count["reflex"] > 0 and count["slide"] > 0 and count["clear"] > 0
        rows.append(dict(heading=heading, speed=speed, stiffness=k, qualifies=ok, **count,
                         selected=winner,
                         selected_behavior=None if winner is None
                         else judged[winner]["behavior"],
                         behaviors=[j["behavior"] for j in judged]))
        print(f"heading {heading:3d}, speed {speed:.2f}, K {k:3.0f}: {count['reflex']} reflex, "
              f"{count['stop'] - count['reflex']} other stop, {count['slide']} slide, "
              f"{count['touch']} touch, {count['clear']} clear"
              f"{'  qualifies' if ok else ''}; selected {rows[-1]['selected_behavior']}")
    Path(sys.argv[1]).write_text(json.dumps(rows, indent=1) + "\n")
    print(f"{sum(r.get('qualifies', False) for r in rows)} of {len(rows)} configurations qualify")


if __name__ == "__main__":
    main()
