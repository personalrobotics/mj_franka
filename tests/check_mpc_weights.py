"""#38's reference applied to examples/mpc_weights.py's candidates (docs/outcomes.md, PR 6's
acceptance: the sphere's recorded candidates reproduce the pinned reference's rejection reasons and
winners).

    python examples/mpc_weights.py report.json --traces traces.npz
    python tests/check_mpc_weights.py report.json traces.npz

tests/mpc_reference.py (#38's numpy rule, commit 39ddc32) judges every candidate's recorded trace;
its behavior, rejection and winner must equal the example's, for both contact weights the example
reproduces (the demo's and 100 times it). Exits 1 on a difference.
"""

import json
import sys
from pathlib import Path

import numpy as np

import mj_franka as mf

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mpc_reference as ref  # noqa: E402


def main():
    report = json.loads(Path(sys.argv[1]).read_text())
    z = np.load(sys.argv[2])
    names = {0.05: "demo (w_contact 0.05)", 5.0: "contact x100 (w_contact 5)"}
    failures = []
    for w_contact in z["w_contact"]:
        task = mf.SphereTask()
        task.w_contact = float(w_contact)
        verdicts = []
        for i, c in enumerate(report["candidates"]):
            # The reference reads 0.4's MotionStatus: RUNNING for a candidate that ran its horizon.
            status = (mf.MotionStatus.RUNNING if z["status"][i] == mf.RolloutStatus.COMPLETE
                      else mf.MotionStatus.REFLEX)
            v = ref.judge(z["trace"][i], int(status), int(z["periods"][i]), z["start"].copy(), task)
            verdicts.append(v)
            if v["behavior"] != c["behavior"] or v["rejected"] != c["rejected"]:
                failures.append(f"w_contact {w_contact}: candidate {i}: the reference gives "
                                f"{v['behavior']}, rejected {v['rejected']}; the example "
                                f"{c['behavior']}, rejected {c['rejected']}")
        w = ref.winner(verdicts)
        mine = report["selected"][names[round(float(w_contact), 6)]]["winner"]
        if w != mine:
            failures.append(f"w_contact {w_contact}: the reference selects {w}, the example {mine}")
        at = "every candidate rejected" if w is None else f"offset {z['offsets'][w]:+.2f} m"
        print(f"w_contact {w_contact}: reference winner {w} ({at}), "
              f"rejections {[v['rejected'] for v in verdicts].count('stop')} stop, "
              f"{[v['rejected'] for v in verdicts].count('stall')} stall")
    for f in failures:
        print("FAIL", f)
    print("FAIL" if failures else "PASS: the reference's behaviors, rejections and winners")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
