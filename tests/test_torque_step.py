"""The public torque step against #29's reference (docs/torque.md, issue #29), from an installed
wheel. The predictions and tolerances below were declared before the first run.

    python tests/test_torque_step.py <report.json>

examples/impedance_press.py writes libfranka's Cartesian impedance example against
mj_franka.TorqueControl, as a user would: the controller computes the task torque from the MjData,
adds TorqueControl.coriolis, and calls step(), with libfranka's filter and limiter off (#29's
reference applied its torque unfiltered). tests/test_impedance_axis.py, #29's reference, applies
the same law through the Controller's embedding path, each servo's target set so that it outputs
the task torque and the Coriolis feedforward in qfrc_applied. Both run here, in this process, on
the same build. The two paths add the same torques in a different order, so they agree to
rounding, not bitwise.

  scene        the example's scene and the reference's compile to the same model, byte for byte
  torque       d5 and reflex: every period's task torque within 1e-9 N m of the reference's; the
               same number of periods
  equilibrium  d5: the plate force over the final 500 periods (mean) within 1e-6 N of the
               reference's, each component; the mean offset z - z_d within 1e-9 m
  reflex       reflex: the collision reflex at the same period as the reference's (73.167 s),
               tripped by the same channel, F_z
  reference    the reference's own checks pass in both cases
  defaults     reported, not judged: d5 with libfranka's defaults (100 Hz filter, rate limiter)
The checkpoint and its replay are the example's own case (bitwise; doc_check runs it). Writes the
report and exits 1 if any check failed.
"""

import importlib.util
import json
import platform
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
import test_impedance_axis as axis  # noqa: E402

spec = importlib.util.spec_from_file_location("impedance_press",
                                              ROOT / "examples" / "impedance_press.py")
example = importlib.util.module_from_spec(spec)
spec.loader.exec_module(example)

FAILURES = []


def check(ok, what):
    if not ok:
        FAILURES.append(what)
        print(f"  FAIL {what}")


def model_bytes(m):
    buf = np.zeros(mujoco.mj_sizeModel(m), np.uint8)
    mujoco.mj_saveModel(m, None, buf)
    return buf


def main():
    report_path = Path(sys.argv[1])
    report = {"kind": "simulation reference", "mujoco": mujoco.__version__,
              "platform": f"{platform.system()} {platform.machine()}", "cases": {}}
    home_z = float(example.home_ee()[2, 3])
    surface = home_z - example.RADIUS - example.GAP
    m = example.scene(surface)
    same_scene = bool(np.array_equal(model_bytes(m), model_bytes(axis.build(surface))))
    check(same_scene, "scene: the example's model differs from the reference's")
    report["same_scene"] = same_scene
    raw = mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0)

    for name, past in (("d5", 0.05), ("reflex", 0.15)):
        ref, rt = axis.run(name, home_z)
        p = example.Press(m, 150.0, raw)
        t = p.run(example.profile(past))
        n = min(len(t["tau_task"]), len(rt["tau"]))
        tau_err = float(np.abs(t["tau_task"][:n] - rt["tau"][:n]).max())
        out = {"periods": len(t["z"]), "reference_periods": ref["steps"],
               "max_task_torque_diff_Nm": tau_err, "status": p.torque.status.name.lower()}
        check(out["periods"] == out["reference_periods"],
              f"torque {name}: {out['periods']} periods, reference {out['reference_periods']}")
        check(tau_err <= 1e-9, f"torque {name}: task torque differs by {tau_err:.3g} N m")
        if name == "d5":
            F, offset = example.window(t)
            ref_offset = ref["z"] - ref["z_d"]
            out.update(F=F.tolist(), reference_F=ref["F"], offset_m=offset,
                       reference_offset_m=ref_offset,
                       F_diff_N=float(np.abs(F - np.array(ref["F"])).max()),
                       offset_diff_m=abs(offset - ref_offset))
            check(p.torque.status == mj_franka.MotionStatus.RUNNING, f"equilibrium {name}: "
                  f"{out['status']}")
            check(out["F_diff_N"] <= 1e-6, f"equilibrium {name}: plate force differs by "
                  f"{out['F_diff_N']:.3g} N")
            check(out["offset_diff_m"] <= 1e-9, f"equilibrium {name}: z - z_d differs by "
                  f"{out['offset_diff_m']:.3g} m")
            print(f"{name}: {out['periods']} periods; task torque within {tau_err:.2g} N m of the "
                  f"reference; plate F_z {F[2]:.6g} N (reference {ref['F'][2]:.6g}), z - z_d "
                  f"{offset * 1000:.6g} mm (reference {ref_offset * 1000:.6g})")
        else:
            channels = axis.CHANNELS
            by = channels[int(np.argmax(np.abs(t["load"][-1]) / 20.0))]
            out.update(reflex_s=len(t["z"]) * example.DT, tripped_by=by,
                       reference_reflex_s=ref["reflex"]["time_s"],
                       reference_tripped_by=ref["reflex"]["tripped_by"],
                       plate_F_z_N=float(t["F"][-1][2]))
            check(p.torque.status == mj_franka.MotionStatus.REFLEX,
                  f"reflex {name}: {out['status']}")
            check(by == out["reference_tripped_by"], f"reflex {name}: tripped by {by}, reference "
                  f"{out['reference_tripped_by']}")
            print(f"{name}: reflex at {out['reflex_s']:.3f} s (reference "
                  f"{out['reference_reflex_s']:.3f}), tripped by {by} (reference "
                  f"{out['reference_tripped_by']}); task torque within {tau_err:.2g} N m")
        report["cases"][name] = out

    p = example.Press(m, 150.0, mj_franka.TorqueConfig())
    t = p.run(example.profile(0.05))
    F, offset = example.window(t)
    report["cases"]["d5_defaults"] = {"periods": len(t["z"]), "F": F.tolist(), "offset_m": offset,
                                      "status": p.torque.status.name.lower()}
    print(f"d5 with libfranka's defaults: plate F_z {F[2]:.6g} N, z - z_d {offset * 1000:.6g} mm")

    check(not axis.FAILURES, f"reference: its own checks failed: {axis.FAILURES}")
    report["failures"] = FAILURES
    report_path.write_text(json.dumps(report, indent=1) + "\n")
    print(f"{'FAIL' if FAILURES else 'PASS'}: {len(FAILURES)} failed checks; report "
          f"{report_path.name}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
