"""A rotated compliance frame: two unequal translational stiffnesses take turns along the plate
normal (docs/impedance.md, "Compliance frame", issue #29), from an installed wheel. Every
trajectory is a simulation reference. The cases, predictions and tolerances below were declared
and committed before the first run.

    python tests/test_impedance_frame.py <report.json> [--trace FILE.npz]

Everything is tests/test_impedance_axis.py's and fixed across the cases:
- the controller (libfranka 0.9.2's cartesian_impedance_control example, no nullspace term);
- the torque path, the posture (home), the tool and the probe;
- the plate (normal +z), the 1 ms timestep and the 20 N reflex;
- the approach-and-press protocol (approach to 5 mm above touching, settle 3 s, press at 2 mm/s,
  hold 9 s), and the scoring (the means over the hold's final 500 samples).
Only the compliance frame C changes. In C the translational stiffness is
K_C = diag(600, 600, 150) N/m (stiff along x_C and y_C, soft along z_C), with rotational
stiffness 10 N m/rad and D_C = 2 sqrt(K_C), the example's formula, axis by axis. The controller
uses K = R K_C R^T and D = R D_C R^T in the base frame O, where R = O_R_C:
  c0     R = I: the soft axis z_C along the plate normal
  c90    R = R_y(90 deg) = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], exact: x_C (stiff) along -z, the
         plate normal's axis, and z_C (soft) along +x
  neg90  the negative control: declared as c90, but the controller ignores R and uses K_C, D_C
         as if C were O (a deliberate frame-convention error)
The target goes delta = 20 mm past the touching height in every case.

Predictions, with K_n = n^T K n the stiffness along the plate normal n = +z:
  c0     K_n = 150 N/m: F = 150 * 0.020 = 3 N
  c90    K_n = 600 N/m: F = 600 * 0.020 = 12 N
  ratio  F(c90) / F(c0) = 4
Both equilibria are below the 20 N reflex threshold. So is the first-contact force, about 7 N
(estimated in test_impedance_axis.py; reported, not judged).

Checks in c0 and c90 (tolerances as test_impedance_axis.py's):
  controller  F_z equals K_n (z - z_d), the measured deflection: 1e-3 relative + 1e-3 N
  contact     |F_z - K_n delta| <= K_n * 1 mm + 1e-3 K_n delta; penetration <= 1 mm
  frame       lateral force <= 1e-3 N, |e_x|, |e_y| <= 1e-5 m, orientation error <= 1e-4 rad, the
              wrench estimate equals the plate force (1e-3 relative + 1e-3 N), the EE matches
              CartesianMotion.forward within 1e-12
  reflex      the peak normal force stays below 20 N; no reflex (separate predictions)
  ratio       F(c90) / F(c0) = 4 within 1%; and the measured stiffnesses F_z / (z - z_d) give 4
              within 1e-3
  torque path every step, as test_impedance_axis.py's
neg90 passes if, and only if, its comparison fails where a frame error must show: its controller
and contact checks against K_n = 600 N/m fail, and all of its other checks pass. Its measured
F_z / (K_n (z - z_d)) is reported; about 0.25 is expected.

Limitation of c90, declared: a 90 deg rotation about y maps the diagonal K_C to the same K for
+90 and -90 deg, and for R and R^T, so c90 cannot tell those apart. The oblique cases below,
declared and committed after c90's results and before their own first run, can:
  o45      R = R_y(+45 deg) (cos and sin of pi/4): x_C = (c, 0, -s), z_C = (s, 0, c). In O,
           K_xz = [[375, -225], [-225, 375]] N/m, K_yy = 600. The frictionless plate pushes
           along z only, so the static balance K e = (0, 0, F_n) gives, with delta_m = z - z_d
           the measured deflection:
             e_x = +0.6 delta_m: the tool rests 0.6 delta_m on the +x side of its target
             e_y = 0
             F_n = 240 delta_m (1 / (K^-1)_zz), about 4.8 N at 20 mm
           Scored with the checks above, with K_n = 240 N/m and the lateral check replaced by
           |e_x - 0.6 delta_m|, |e_y| <= 1e-5 m (the same tolerance).
  neg45T   the negative control: declared as o45, but the controller is given R^T = R_y(-45 deg).
           Predicted: e_x = -0.6 delta_m, with the same F_n = 240 delta_m. It passes if, and only
           if, exactly its lateral-displacement check fails: the normal force alone cannot tell R
           from R^T, and the signed lateral displacement can.
Writes the report and exits 1 if any check failed.
"""

import json
import platform
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_impedance_axis as axis  # noqa: E402

DELTA = 0.020  # m past the touching height
K_C = np.array([600.0, 600.0, 150.0])  # N/m along x_C, y_C, z_C
K_ROT = 10.0
R_Y90 = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])  # O_R_C, exact
C45 = np.cos(np.pi / 4)
R_Y45 = np.array([[C45, 0.0, C45], [0.0, 1.0, 0.0], [-C45, 0.0, C45]])  # O_R_C, R_y(+45 deg)
CASES = {  # name: (R the controller uses, R the case is scored against)
    "c0": (np.eye(3), np.eye(3)),
    "c90": (R_Y90, R_Y90),
    "neg90": (np.eye(3), R_Y90),
    "o45": (R_Y45, R_Y45),
    "neg45T": (R_Y45.T, R_Y45),
}
OBLIQUE = ("o45", "neg45T")


def gains(R):
    """The controller's 6 x 6 K and D in O for compliance frame O_R_C = R."""
    K, D = np.zeros((6, 6)), np.zeros((6, 6))
    K[:3, :3] = R @ np.diag(K_C) @ R.T
    D[:3, :3] = R @ np.diag(2.0 * np.sqrt(K_C)) @ R.T
    K[3:, 3:] = np.diag([K_ROT] * 3)
    D[3:, 3:] = np.diag([2.0 * np.sqrt(K_ROT)] * 3)
    return K, D


def normal_stiffness(R):
    n = np.array([0.0, 0.0, 1.0])
    return float(n @ (R @ np.diag(K_C) @ R.T) @ n)


def plate_response(R):
    """On a frictionless plate (force along z only): the normal stiffness 1 / (K^-1)_zz, and the
    lateral displacement (e_x, e_y) per metre of deflection, (K^-1)_xz / (K^-1)_zz."""
    C = np.linalg.inv(R @ np.diag(K_C) @ R.T)
    return float(1.0 / C[2, 2]), (float(C[0, 2] / C[2, 2]), float(C[1, 2] / C[2, 2]))


def main():
    report_path = Path(sys.argv[1])
    trace_path = sys.argv[sys.argv.index("--trace") + 1] if "--trace" in sys.argv else None
    report = {"kind": "simulation reference", "mujoco": mujoco.__version__,
              "platform": f"{platform.system()} {platform.machine()}", "cases": {}}
    traces = {}
    m = axis.build(None)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    home = report["home_ee_z"] = float(axis.ee_pose(m, d, m.body("link7").id)[2, 3])
    K45, lateral45 = plate_response(R_Y45)  # the analysis above: 240 N/m, (+0.6, 0)
    axis.check(abs(K45 - 240.0) <= 1e-9 and abs(lateral45[0] - 0.6) <= 1e-12
               and abs(lateral45[1]) <= 1e-12,
               f"analysis: R_y(45) gives {K45} N/m and {lateral45}, not 240 and (0.6, 0)")
    for name, (R_ctl, R_scored) in CASES.items():
        before = len(axis.FAILURES)
        if name in OBLIQUE:
            K_n, lateral = plate_response(R_scored)
            out_extra = {"lateral_per_deflection": lateral}
        else:
            K_n, lateral, out_extra = normal_stiffness(R_scored), (0.0, 0.0), {}
        try:
            out, t = axis.run(name, home, case=(K_n, DELTA, False), gains=gains(R_ctl),
                              lateral=lateral)
        except axis.Fail as f:
            report["cases"][name] = {"invalid": str(f)}
            continue
        out["K_n"], out["controller_K_n"] = K_n, normal_stiffness(R_ctl)
        out.update(out_extra)
        if "deflection_m" in out:
            out["measured_stiffness_N_per_m"] = out["F"][2] / out["deflection_m"]
        report["cases"][name] = out
        traces.update({f"{name}/{k}": v for k, v in t.items()})
        print(axis.summary(name, out))
        if name == "neg90":  # its failures are the control's evidence, not the experiment's
            failed = axis.FAILURES[before:]
            del axis.FAILURES[before:]
            out["failed_checks"] = failed
            kinds = sorted({f.split(" ", 1)[0] for f in failed})
            out["measured_over_predicted"] = out["F"][2] / out["law_N"] if "law_N" in out else None
            axis.check(kinds == ["contact", "controller"] and len(failed) == 2,
                       f"negative control neg90: failed checks {failed}, expected exactly the "
                       "controller and contact comparisons")
            print(f"neg90: the comparison fails as it must: {failed}; measured / predicted "
                  f"{out['measured_over_predicted']:.6g}")
        if name == "neg45T":
            failed = axis.FAILURES[before:]
            del axis.FAILURES[before:]
            out["failed_checks"] = failed
            axis.check(len(failed) == 1 and failed[0].startswith("frame neg45T: lateral"),
                       f"negative control neg45T: failed checks {failed}, expected exactly the "
                       "lateral displacement")
            print(f"neg45T: the transpose is caught: {failed}")
        if name in OBLIQUE and "e" in out:
            print(f"{name}: e_x {out['e'][0] * 1000:.6g} mm, predicted "
                  f"{lateral[0] * out['deflection_m'] * 1000:.6g} mm (0.6 x deflection); "
                  f"F_n {out['F'][2]:.6g} N, 240 x deflection {out['law_N']:.6g} N")
    c = report["cases"]
    if all("F" in c[k] for k in ("c0", "c90")):
        ratio = c["c90"]["F"][2] / c["c0"]["F"][2]
        stiffness = c["c90"]["measured_stiffness_N_per_m"] / c["c0"]["measured_stiffness_N_per_m"]
        report["force_ratio"], report["stiffness_ratio"] = ratio, stiffness
        axis.check(abs(ratio - 4.0) <= 0.04, f"ratio: F(c90) / F(c0) = {ratio:.6g}")
        axis.check(abs(stiffness - 4.0) <= 4e-3, f"ratio: measured stiffnesses {stiffness:.6g}")
        print(f"F(c90) / F(c0) {ratio:.6g}; measured stiffness ratio {stiffness:.6g} (predicted 4)")
    else:
        axis.check(False, "ratio: needs c0's and c90's equilibria")
    report["failures"] = axis.FAILURES
    status = 1 if axis.FAILURES else 0
    print(f"{'FAIL' if status else 'PASS'} ({len(axis.FAILURES)} failed checks)", end="")
    report_path.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"; report {report_path}")
    if trace_path:
        np.savez(trace_path, **traces)
    return status


if __name__ == "__main__":
    sys.exit(main())
