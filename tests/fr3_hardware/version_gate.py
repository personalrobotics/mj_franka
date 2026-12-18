"""The libfranka releases -DMJF_LIBFRANKA=ON accepts at configure (issue #95, decision D2).

    python tests/fr3_hardware/version_gate.py <report.json> [--python <python with mujoco 3.14.0>]

Configures this repository (configure only, no build, -DMJF_TESTS=OFF) against stand-in libfranka
CMake packages that report a chosen version and define an empty Franka::Franka target, in a
temporary directory, one fresh build directory per version.

Declared before running:
  accepted  0.9.2 and 0.21.3: the configure succeeds and prints "mj_franka_hardware: libfranka
            <version>" (the value compiled in as MJF_LIBFRANKA_VERSION).
  refused   0.17.0, 0.9.1 and 0.21.2: the configure fails, and its error names the version and
            "is not supported".
The report holds, per version, whether the configure succeeded and the relevant message with the
temporary directory replaced by <tmp>, so it is byte-identical across runs and hosts. Exits 1 at
any failed check, after writing the report.
"""

import argparse
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ACCEPTED = ["0.9.2", "0.21.3"]
REFUSED = ["0.17.0", "0.9.1", "0.21.2"]

CONFIG = "add_library(Franka::Franka INTERFACE IMPORTED)\n"
VERSION = """set(PACKAGE_VERSION "{v}")
set(PACKAGE_VERSION_COMPATIBLE TRUE)
if(PACKAGE_FIND_VERSION STREQUAL PACKAGE_VERSION)
  set(PACKAGE_VERSION_EXACT TRUE)
endif()
"""


def configure(version, tmp, python):
    pkg = tmp / f"franka-{version}"
    pkg.mkdir()
    (pkg / "FrankaConfig.cmake").write_text(CONFIG)
    (pkg / "FrankaConfigVersion.cmake").write_text(VERSION.format(v=version))
    cmd = ["cmake", "-S", str(ROOT), "-B", str(tmp / f"build-{version}"), "-DMJF_TESTS=OFF",
           "-DMJF_LIBFRANKA=ON", f"-DFranka_DIR={pkg}", f"-DMJF_PYTHON_EXECUTABLE={python}"]
    p = subprocess.run(cmd, capture_output=True, text=True)
    out = (p.stdout + p.stderr).replace(str(tmp), "<tmp>")
    # CMake wraps a FATAL_ERROR's text over indented lines; join them into one.
    m = re.search(r"CMake Error at [^\n]*:\n((?:  .*\n?)+)", out)
    error = " ".join(line.strip() for line in m.group(1).splitlines()) if m else ""
    status = re.search(r"-- (mj_franka_hardware: libfranka .*)", out)
    return p.returncode == 0, error, status.group(1) if status else "", out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("report")
    ap.add_argument("--python", default=sys.executable)
    args = ap.parse_args()
    cases, failures = [], []
    with tempfile.TemporaryDirectory() as t:
        tmp = Path(t).resolve()
        for v in ACCEPTED + REFUSED:
            ok, error, status, out = configure(v, tmp, args.python)
            want = v in ACCEPTED
            if want:
                good = ok and status == f"mj_franka_hardware: libfranka {v}"
            else:
                good = (not ok) and f"libfranka {v} " in error and "is not supported" in error
            if not good:
                failures.append(v)
                print(out, file=sys.stderr)
            cases.append({"version": v, "expected": "accepted" if want else "refused",
                          "configured": ok, "status": status, "error": error, "pass": good})
            print(f"{v:8} {'accepted' if ok else 'refused ':8} {status or error}")
    report = {"test": "version_gate", "issue": 95, "accepted": ACCEPTED, "refused": REFUSED,
              "cases": cases, "pass": not failures}
    Path(args.report).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print("PASS" if not failures else f"FAIL {failures}")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
