"""Inspect the release artifacts before anyone installs them (issue #15).

    python tests/inspect_dist.py <dist_dir> [--report FILE] [--partial]

<dist_dir> holds the wheels and the sdist that the release workflow built. Exits 1 with every
violation listed, else writes a JSON report (each artifact's name, size and sha256, and what was
checked) and prints PASS. Without --partial the directory must hold exactly one sdist and one wheel
for each supported CPython (3.10-3.14) on Linux x86-64 (manylinux_2_28 or older) and macOS arm64
(11.0 or older); --partial checks whatever is there (a local build of one wheel).

Every artifact: core metadata names mj-franka at pyproject's version, requires exactly
mujoco==3.14.0 and numpy>=1.24 and the two extras (no robot or server package: nothing whose name
contains franky or libfranka, such as franky-control, franky-sim or pylibfranka), carries the
license expression and files, and no shipped text contains a host path (a macOS or Linux home
directory).
Wheels: the extension, the Panda model with every mesh panda.xml names, its LICENSE and NOTICE;
the illustrative mj_franka.examples modules the README's programs import (EXAMPLES);
no vendored shared library (the extension must load the mujoco wheel's own libmujoco) and no
mention of the private research repository; the C++ package (docs/cpp.md: every public header, the
generated build_config.hpp, the static library and the CMake package), whose text names no
build-machine path; each wheel within WHEEL_BUDGET bytes.
Sdist: what the C++ library and the extension build from, and the same example modules; none of
the repository-only folders (the frozen reference, results, benchmarks, tools, CI).
"""

import argparse
import hashlib
import json
import re
import sys
import tarfile
import tomllib
import xml.etree.ElementTree as ET
import zipfile
from email.parser import HeaderParser
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
PYTHONS = ["cp310", "cp311", "cp312", "cp313", "cp314"]
PLATFORMS = {
    "linux": re.compile(r"manylinux_2_(\d+)_x86_64"),
    "macos": re.compile(r"macosx_(\d+)_(\d+)_arm64"),
}
REQUIRES = {"mujoco==3.14.0", "numpy>=1.24",
            'pyyaml<7,>=6; extra == "calibration"',
            'ssmjviser<2,>=1.3.0; python_version >= "3.11" and extra == "viewer"'}
LICENSE = "MIT AND Apache-2.0"
# The FCI server and the robot libraries (tests/requirements-fci-franky-sim.txt, docs/hardware.md)
# stay beside mj-franka, never in its requirements: a requirement whose name contains one of
# these is refused.
ROBOT_NAMES = ("franky", "libfranka")
LICENSE_FILES = {"LICENSE", "python/mj_franka/models/panda/LICENSE",
                 "python/mj_franka/models/panda/NOTICE", "python/mj_franka/models/fr3/LICENSE",
                 "python/mj_franka/models/fr3/NOTICE"}
HOST_PATHS = ("/" + "Users/", "/" + "home/")  # split, so this file does not match itself
TEXT = {".py", ".md", ".txt", ".xml", ".toml", ".cmake", ".cpp", ".hpp", ".h", ".json", ""}
SDIST_REQUIRED = ["LICENSE", "README.md", "pyproject.toml", "CMakeLists.txt", "PKG-INFO",
                  "cmake/mujoco.cmake", "python/CMakeLists.txt", "python/bindings.cpp",
                  "examples/downstream/CMakeLists.txt", "examples/downstream/timed_targets.cpp",
                  "examples/downstream/joint_motion.cpp"]
# mj_franka.examples (docs/semver_policy.md: illustrative, not public), which the README imports.
EXAMPLES = ["mj_franka/examples/__init__.py", "mj_franka/examples/sphere_reaches.py",
            "mj_franka/examples/plate.py"]
CPP = "mj_franka/cpp/"
CPP_REQUIRED = ([f"{CPP}include/mj_franka/{h.name}" for h in sorted((ROOT / "include/mj_franka").glob("*.hpp"))]
                + [f"{CPP}include/mj_franka/build_config.hpp", f"{CPP}lib/libmj_franka.a"]
                + [f"{CPP}lib/cmake/mj_franka/{f}" for f in (
                    "mj_franka-config.cmake", "mj_franka-config-version.cmake",
                    "mj_franka-targets.cmake", "mj_franka-targets-release.cmake", "mujoco.cmake")])
# Where a wheel build runs: cibuildwheel's Linux container, temporary and runner directories.
BUILD_PATHS = ("/" + "project/", "/" + "tmp/", "/" + "private/", "/" + "var/folders", "/" + "opt/")
# 0.1.0's wheels were under 0.5 MiB; the C++ package adds about 0.5 MiB, and Menagerie's visual
# meshes for both robots (#75) about 10 MiB compressed.
WHEEL_BUDGET = 16 * 2**20
VARIANTS = ("", "_flange", "_visual", "_flange_visual")  # tools/make_panda_model.py
SDIST_FORBIDDEN = ("reference", "results", "bench", "tools", ".github", ".cache", "runs", "build")


def version():
    return tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]["version"]


def check_metadata(name, text, errors):
    meta = HeaderParser().parsestr(text)
    if meta["Name"] != "mj-franka" or meta["Version"] != version():
        errors.append(f"{name}: metadata names {meta['Name']} {meta['Version']}")
    requires = set(meta.get_all("Requires-Dist") or [])
    if requires != REQUIRES:
        errors.append(f"{name}: Requires-Dist {sorted(requires)}, expected {sorted(REQUIRES)}")
    for r in sorted(requires):
        dist = re.match(r"\s*([A-Za-z0-9][A-Za-z0-9._-]*)", r)
        dist = re.sub(r"[-_.]+", "-", dist[1]).lower() if dist else r
        if any(n in dist for n in ROBOT_NAMES):
            errors.append(f"{name}: depends on {dist}")
    if meta["License-Expression"] != LICENSE:
        errors.append(f"{name}: License-Expression {meta['License-Expression']!r}")
    if set(meta.get_all("License-File") or []) != LICENSE_FILES:
        errors.append(f"{name}: License-File {meta.get_all('License-File')}")
    readme = (ROOT / "README.md").read_text(encoding="utf-8").rstrip("\n")
    if (meta["Description-Content-Type"] != "text/markdown" or not readme
            or meta.get_payload().rstrip("\n") != readme):
        errors.append(f"{name}: the README is not the long description")
    return meta


def check_text(name, path, data, errors, forbidden):
    if PurePosixPath(path).suffix not in TEXT:
        return
    text = data.decode("utf-8", "replace")
    for s in forbidden:
        if s in text:
            errors.append(f"{name}: {path} contains {s!r}")


def check_model(name, files, prefix, errors, robot="panda"):
    prefix = f"{prefix}{robot}/"
    for variant in VARIANTS:
        xml = f"{prefix}{robot}{variant}.xml"
        if xml not in files:
            errors.append(f"{name}: no {xml}")
            continue
        root = ET.fromstring(files[xml])
        compiler = root.find("compiler")
        meshdir = compiler.get("meshdir", "") if compiler is not None else ""
        for mesh in root.iter("mesh"):
            path = f"{prefix}{meshdir.rstrip('/') + '/' if meshdir else ''}{mesh.get('file')}"
            if path not in files:
                errors.append(f"{name}: {robot}{variant}.xml names {path}, which is missing")
    for f in ("LICENSE", "NOTICE"):
        if f"{prefix}{f}" not in files:
            errors.append(f"{name}: no {prefix}{f}")


def check_wheel(path, errors):
    name = path.name
    with zipfile.ZipFile(path) as z:
        files = {i.filename: z.read(i) for i in z.infolist() if not i.is_dir()}
    m = re.fullmatch(r"mj_franka-([^-]+)-(cp3\d+)-(cp3\d+)-(.+)\.whl", name)
    if not m or m[1] != version() or m[2] != m[3]:
        errors.append(f"{name}: not an mj_franka {version()} CPython wheel")
        return None
    tags = m[4].split(".")
    platform = None
    for key, pattern in PLATFORMS.items():
        hits = [pattern.fullmatch(t) for t in tags]
        if hits and all(hits):
            platform = key
            oldest = min(int(h[1]) if key == "linux" else (int(h[1]), int(h[2])) for h in hits)
            if (key == "linux" and oldest > 28) or (key == "macos" and oldest > (11, 0)):
                errors.append(f"{name}: platform tag {m[4]} is newer than supported")
    if platform is None:
        errors.append(f"{name}: unsupported platform tag {m[4]}")
    dist_info = f"mj_franka-{version()}.dist-info/"
    check_metadata(name, files.get(dist_info + "METADATA", b"").decode(), errors)
    for lic in LICENSE_FILES:
        if dist_info + "licenses/" + lic not in files:
            errors.append(f"{name}: no {dist_info}licenses/{lic}")
    if not any(re.fullmatch(r"mj_franka/_core\..*(so|pyd)", f) for f in files):
        errors.append(f"{name}: no extension module")
    for robot in ("panda", "fr3"):
        check_model(name, files, "mj_franka/models/", errors, robot)
    for f, data in files.items():
        top = f.split("/")[0]
        if top not in ("mj_franka", dist_info.rstrip("/")):
            errors.append(f"{name}: unexpected top-level entry {f}")
        if "libmujoco" in f or re.search(r"\.(so(\.\d+)*|dylib)$", f) and "/_core." not in f:
            errors.append(f"{name}: vendors a shared library {f}")
        check_text(name, f, data, errors, HOST_PATHS + ("mj_" + "assembly",)
                   + (BUILD_PATHS if f.startswith(CPP) else ()))
    for f in CPP_REQUIRED + EXAMPLES:
        if f not in files:
            errors.append(f"{name}: no {f}")
    lib = files.get(f"{CPP}lib/libmj_franka.a", b"")
    if lib and not lib.startswith(b"!<arch>\n"):
        errors.append(f"{name}: {CPP}lib/libmj_franka.a is not a static archive")
    if path.stat().st_size > WHEEL_BUDGET:
        errors.append(f"{name}: {path.stat().st_size} bytes, over the {WHEEL_BUDGET}-byte budget")
    return (m[2], platform)


def check_sdist(path, errors):
    name = path.name
    prefix = f"mj_franka-{version()}/"
    with tarfile.open(path) as t:
        files = {i.name: t.extractfile(i).read() for i in t.getmembers() if i.isfile()}
    if any(not f.startswith(prefix) for f in files):
        errors.append(f"{name}: entries outside {prefix}")
    rel = {f[len(prefix):]: d for f, d in files.items() if f.startswith(prefix)}
    check_metadata(name, rel.get("PKG-INFO", b"").decode(), errors)
    for f in SDIST_REQUIRED + sorted(LICENSE_FILES) + [f"python/{e}" for e in EXAMPLES]:
        if f not in rel:
            errors.append(f"{name}: no {f}")
    for d in ("src/", "include/mj_franka/", "python/mj_franka/"):
        if not any(f.startswith(d) for f in rel):
            errors.append(f"{name}: no {d}")
    for robot in ("panda", "fr3"):
        check_model(name, rel, "python/mj_franka/models/", errors, robot)
    for f, data in rel.items():
        if f.split("/")[0] in SDIST_FORBIDDEN:
            errors.append(f"{name}: ships the repository-only {f}")
        check_text(name, f, data, errors, HOST_PATHS)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dist", type=Path)
    ap.add_argument("--report", type=Path)
    ap.add_argument("--partial", action="store_true")
    args = ap.parse_args()
    errors, wheels, sdists, report = [], [], [], []
    for path in sorted(args.dist.iterdir()):
        if path.name.endswith(".whl"):
            wheels.append(check_wheel(path, errors))
        elif path.name.endswith(".tar.gz"):
            sdists.append(path)
            check_sdist(path, errors)
        else:
            continue
        data = path.read_bytes()
        report.append({"name": path.name, "bytes": len(data),
                       "sha256": hashlib.sha256(data).hexdigest()})
    if not args.partial:
        expected = {(py, p) for py in PYTHONS for p in PLATFORMS}
        if sorted(w for w in wheels if w) != sorted(expected):
            errors.append(f"wheels {sorted(w for w in wheels if w)}, expected {sorted(expected)}")
        if len(sdists) != 1:
            errors.append(f"{len(sdists)} sdists, expected 1")
    elif not report:
        errors.append(f"no wheel or sdist in {args.dist}")
    for a in report:
        print(f"{a['sha256']}  {a['bytes']:>9}  {a['name']}")
    if errors:
        print("\n".join(f"FAIL: {e}" for e in errors))
        sys.exit(1)
    if args.report:
        args.report.write_text(json.dumps({"version": version(), "artifacts": report,
                                           "complete": not args.partial}, indent=2) + "\n")
    print(f"PASS: {len(report)} artifacts")


if __name__ == "__main__":
    main()
