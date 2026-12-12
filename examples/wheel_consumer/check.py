"""Build and run C++ against an installed mj-franka wheel only (docs/cpp.md, issue #61).

    python -I examples/wheel_consumer/check.py [--expect DIR] [--report out.json] [--work DIR]

Run it with the Python of an environment where the wheel is installed, from outside the checkout.
It uses no file of the checkout except the programs it compiles (examples/downstream/press.cpp
and this directory's consumer.cpp). Checks, in order:

1. CMake: examples/downstream built with CMAKE_PREFIX_PATH = mj_franka.get_cmake_dir() alone;
   `press` for the Panda and the FR3. With --expect, their output must equal DIR/press-cpp.txt
   and DIR/press-fr3-cpp.txt (a standalone CMake install's, from the same revision) byte for byte.
2. Without CMake: the same press.cpp compiled with only the flags docs/cpp.md lists; its output
   must equal the CMake build's.
3. In one process with Python: consumer.cpp as a shared library, loaded through ctypes after
   `import mj_franka`. The process must map exactly one libmujoco, and the extension, mj_franka's
   own _core and that one must be the same file. A fixed controller trace per robot (the
   consumer's mjf_consumer_trace) must equal the same trace through the Python API bitwise; a
   difference is reported by its first tick and field.
4. The ABI guard: the headers compile with the library's standard library ABI; under libstdc++,
   the other _GLIBCXX_USE_CXX11_ABI must stop the compile with mj_franka's message.

Exits 1 if any check fails. The report (JSON) lists every check and the files it used.
"""

import argparse
import ctypes
import hashlib
import json
import os
import platform
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

import mujoco
import mj_franka

HERE = Path(__file__).resolve().parent
PRESS = HERE.parent / "downstream" / "press.cpp"
PRESS_TICKS, HOLD_TICKS = 60, 40  # into consumer.cpp's table: contact, then the reflex
FIELDS = [f"q{j + 1}" for j in range(7)] + [f"dq{j + 1}" for j in range(7)] + ["reflex"]

results = []


def check(name, ok, **detail):
    results.append({"check": name, "ok": bool(ok), **detail})
    print(f"{'PASS' if ok else 'FAIL'} {name}" + (f": {detail['note']}" if "note" in detail else ""),
          flush=True)
    return ok


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(cmd, **kw):
    return subprocess.run([str(c) for c in cmd], check=True, capture_output=True, text=True, **kw)


def mujoco_library():
    d = Path(mujoco.__file__).resolve().parent
    libs = sorted(d.glob("libmujoco.*.dylib")) + sorted(d.glob("libmujoco.so.*"))
    if len(libs) != 1:
        sys.exit(f"expected one libmujoco in {d}, found {libs}")
    return d, libs[0]


def bare_flags(mj_dir, lib):
    """docs/cpp.md's compile and link flags for a program without CMake."""
    compile_ = ["-std=c++20", "-O2", "-ffp-contract=off", "-fno-fast-math",
                "-I", mj_franka.get_include(), "-I", mj_dir / "include"]
    link = [mj_franka.get_library(), lib, f"-Wl,-rpath,{mj_dir}", "-pthread"]
    if sys.platform.startswith("linux"):
        link.append("-ldl")
    return compile_, link


def fix_install_name(binary, lib):
    # The mujoco wheel's dylib names itself @rpath/mujoco.framework/...; point the reference at
    # the file beside the rpath, as mjf_link_mujoco does.
    if sys.platform == "darwin":
        run(["install_name_tool", "-change",
             f"@rpath/mujoco.framework/Versions/A/{lib.name}", f"@rpath/{lib.name}", binary])


def loaded_mujocos():
    """Every libmujoco file mapped into this process (realpaths)."""
    found = set()
    if sys.platform.startswith("linux"):
        for line in Path("/proc/self/maps").read_text().splitlines():
            parts = line.split()
            if len(parts) >= 6 and "libmujoco" in parts[-1]:
                found.add(os.path.realpath(parts[-1]))
    else:
        dyld = ctypes.CDLL("/usr/lib/libSystem.B.dylib")
        dyld._dyld_image_count.restype = ctypes.c_uint32
        dyld._dyld_get_image_name.restype = ctypes.c_char_p
        dyld._dyld_get_image_name.argtypes = [ctypes.c_uint32]
        for i in range(dyld._dyld_image_count()):
            name = dyld._dyld_get_image_name(i).decode()
            if "libmujoco" in name:
                found.add(os.path.realpath(name))
    return sorted(found)


def python_trace(xml, robot):
    spec = mujoco.MjSpec.from_file(str(xml))
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.2, 0.2, 0.245],
                            pos=[0.55, 0.0, 0.245])
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home"))
    mujoco.mj_forward(m, d)
    panda = mj_franka.Panda(m, mj_franka.models.config(robot))
    c = mj_franka.Controller(panda)
    q = d.qpos[:7].copy()
    c.reset(q)
    rows = []
    for k in range(PRESS_TICKS + HOLD_TICKS):
        if k < PRESS_TICKS:
            q[1] += 0.002
        reflex = c.tick(d, q).reflex
        rows.append(np.concatenate([d.qpos[:7], d.qvel[:7], [float(reflex)]]))
        if reflex:  # the controller has stopped; a further tick raises
            break
    return np.array(rows), np.asarray(c.save(), dtype=np.float64)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--expect", type=Path, help="a standalone build's press-cpp.txt, press-fr3-cpp.txt")
    ap.add_argument("--report", type=Path)
    ap.add_argument("--work", type=Path)
    args = ap.parse_args()
    work = args.work or Path(tempfile.mkdtemp(prefix="mjf-wheel-consumer-"))
    work.mkdir(parents=True, exist_ok=True)
    cxx = os.environ.get("CXX", "c++")
    mj_dir, lib = mujoco_library()
    site = Path(mj_franka.__file__).resolve().parents[1]
    files = {
        "include": mj_franka.get_include(),
        "library": mj_franka.get_library(),
        "cmake_dir": mj_franka.get_cmake_dir(),
        "library_sha256": sha256(mj_franka.get_library()),
        "mujoco_library": str(lib),
    }
    print(json.dumps(files, indent=1), flush=True)
    check("the C++ package is the installed wheel's",
          all(Path(files[k]).resolve().is_relative_to(site) for k in ("include", "library", "cmake_dir"))
          and lib.resolve().is_relative_to(site), note=str(site))
    models = {"panda": Path(mj_franka.models.path("panda")), "fr3": Path(mj_franka.models.path("fr3"))}

    # 1. CMake, from the wheel alone.
    build = work / "cmake"
    run(["cmake", "-S", HERE.parent / "downstream", "-B", build,
         f"-DCMAKE_PREFIX_PATH={files['cmake_dir']}"])
    run(["cmake", "--build", build, "--target", "press", "-j"])
    outputs = {r: run([build / "press", "--robot", r]).stdout for r in models}
    for r, out in outputs.items():
        name = "press-cpp.txt" if r == "panda" else "press-fr3-cpp.txt"
        (work / name).write_text(out)
        if args.expect:
            check(f"cmake: press --robot {r} equals the standalone build's",
                  out == (args.expect / name).read_text(), note=f"sha256 {sha256(work / name)[:16]}")
        else:
            check(f"cmake: press --robot {r} runs", True, note=f"sha256 {sha256(work / name)[:16]}")

    # 2. Without CMake: the documented flags only.
    compile_, link = bare_flags(mj_dir, lib)
    bare = work / "press-bare"
    run([cxx, *compile_, f'-DMJF_PANDA_XML="{models["panda"]}"', f'-DMJF_FR3_XML="{models["fr3"]}"',
         PRESS, *link, "-o", bare])
    fix_install_name(bare, lib)
    for r in models:
        check(f"bare compiler: press --robot {r} equals the CMake build's",
              run([bare, "--robot", r]).stdout == outputs[r])

    # 3. An extension in the same process as mj_franka's own.
    ext = work / ("consumer" + (".dylib" if sys.platform == "darwin" else ".so"))
    run([cxx, *compile_, "-fPIC", "-shared", HERE / "consumer.cpp", *link, "-o", ext])
    fix_install_name(ext, lib)
    so = ctypes.CDLL(str(ext))
    so.mjf_consumer_mujoco_library.restype = ctypes.c_char_p
    so.mjf_consumer_trace.restype = ctypes.c_int
    so.mjf_consumer_trace.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                                      ctypes.POINTER(ctypes.c_double)]
    from mj_franka import _core
    mapped = loaded_mujocos()
    paths = {
        "consumer": os.path.realpath(so.mjf_consumer_mujoco_library().decode()),
        "_core": os.path.realpath(_core._mujoco_library()),
        "mujoco wheel": os.path.realpath(lib),
    }
    check("one MuJoCo runtime: the process maps one libmujoco, and the extension, _core and the "
          "mujoco wheel use it", len(mapped) == 1 and len(set(paths.values())) == 1
          and paths["consumer"] == mapped[0], mapped=mapped, used=paths)
    n = PRESS_TICKS + HOLD_TICKS
    for r, xml in models.items():
        out = np.zeros(15 * n + mj_franka.STATE_SIZE)
        ticks = so.mjf_consumer_trace(str(xml).encode(), int(r == "fr3"), PRESS_TICKS, HOLD_TICKS,
                                      out.ctypes.data_as(ctypes.POINTER(ctypes.c_double)))
        rows, state = python_trace(xml, r)
        k = min(max(ticks, 0), len(rows))
        native = out[:15 * ticks].reshape(-1, 15) if ticks > 0 else np.zeros((0, 15))
        diff = np.argwhere(native[:k].view(np.uint64) != rows[:k].view(np.uint64))
        first = None if len(diff) == 0 else {"tick": int(diff[0][0]), "field": FIELDS[diff[0][1]],
                                              "native": native[tuple(diff[0])],
                                              "python": rows[tuple(diff[0])]}
        same_state = ticks > 0 and out[15 * ticks:15 * ticks + len(state)].tobytes() == state.tobytes()
        check(f"trace {r}: the extension's {ticks} ticks equal the Python API's {len(rows)} bitwise",
              ticks == len(rows) and first is None and same_state, first_difference=first,
              controller_state_equal=same_state,
              note=f"{int(rows[:, 14].sum())} reflex ticks" if first is None else str(first))
        check(f"trace {r}: the press reaches the reflex, so the trace covers contact and the stop",
              rows[:, 14].any(), first_reflex_tick=int(np.argmax(rows[:, 14])) if rows[:, 14].any() else None)

    # 4. The ABI guard.
    tu = work / "abi.cpp"
    tu.write_text('#include "mj_franka/config.hpp"\nint main() {}\n')
    base = [cxx, "-std=c++20", "-fsyntax-only", "-I", mj_franka.get_include(), tu]
    header = (Path(mj_franka.get_include()) / "mj_franka" / "build_config.hpp").read_text()
    built = int(header.split("MJF_BUILD_GLIBCXX_USE_CXX11_ABI")[-1].split()[0])
    ok = subprocess.run([str(c) for c in base], capture_output=True).returncode == 0
    check("abi: the headers compile with the library's standard library", ok,
          note=f"MJF_BUILD_GLIBCXX_USE_CXX11_ABI {built}")
    if built >= 0:
        bad = subprocess.run([str(c) for c in base] + [f"-D_GLIBCXX_USE_CXX11_ABI={1 - built}"],
                             capture_output=True, text=True)
        check(f"abi: _GLIBCXX_USE_CXX11_ABI={1 - built} stops the compile with mj_franka's message",
              bad.returncode != 0 and "mj_franka was built with _GLIBCXX_USE_CXX11_ABI" in bad.stderr)

    failed = [r["check"] for r in results if not r["ok"]]
    report = {"platform": platform.platform(), "python": sys.version.split()[0],
              "mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "compiler": cxx,
              "files": files, "checks": results}
    if args.report:
        args.report.write_text(json.dumps(report, indent=1, default=str) + "\n")
    print(f"{'PASS' if not failed else 'FAIL'}: {len(results) - len(failed)} of {len(results)} checks",
          flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
