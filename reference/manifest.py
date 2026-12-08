"""Write the manifest of a regenerated reference and compare it with a committed one.

    uv run --project <mj_assembly> --frozen python reference/manifest.py <out_dir> [<committed>]

<out_dir> is what regenerate.sh wrote: scene/ (export_scene.py), build/ (the baseline binary),
rollout/ (the committed plan rolled out by the baseline) and reference/ (corpus and traces).
The manifest records the identity of every input and the sha256 of every reference file, plus
whether the rollout equals mj_assembly's committed plan (plans/rim_igha.npz) bit for bit. That
plan was made on macOS arm64, so elsewhere the comparison is recorded, not required.

With <committed> (a manifest.json), exits 1 unless every reference file's digest matches.
"""

import hashlib
import json
import os
import platform
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ASM = Path(os.environ.get("MJF_CACHE", ROOT / ".cache")) / "mj_assembly"


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(*args):
    return subprocess.run(args, capture_output=True, text=True).stdout.strip()


def plan_check(asm, rollout):
    plan = np.load(Path(asm) / "plans/rim_igha.npz")
    out = {"plan_platform": str(plan["platform"])}
    fields = (("joint_targets", "plan_q"), ("qpos", "plan_qpos"), ("qvel", "plan_qvel"),
              ("peg", "plan_peg"))
    if not (rollout / "plan_q.npy").exists():
        out["bitwise_equal"] = False
        out["first_difference"] = "the baseline rolled no plan (an action was rejected)"
        return out
    first = None
    for key, name in fields:
        a, b = plan[key], np.load(rollout / f"{name}.npy")
        if a.shape != b.shape:
            first = first or {"field": key, "shape": [list(a.shape), list(b.shape)]}
            continue
        rows = np.flatnonzero((a != b).any(axis=1))
        if len(rows) and (first is None or rows[0] < first.get("tick", 1 << 30)):
            first = {"field": key, "tick": int(rows[0]) + 1}
    out["bitwise_equal"] = first is None
    out["first_difference"] = first
    return out


def main():
    out = Path(sys.argv[1]).resolve()
    meta = json.loads((out / "scene/meta.json").read_text())
    pin = json.loads((ROOT / "reference/pin.json").read_text())
    binary = out / "build/baseline"
    files = sorted(p for p in (out / "reference").rglob("*") if p.is_file())
    manifest = {
        "mj_franka_commit": run("git", "-C", str(ROOT), "rev-parse", "HEAD"),
        "mj_franka_dirty": bool(run("git", "-C", str(ROOT), "status", "--porcelain")),
        "host": platform.node().split(".")[0],
        "pin": pin,
        "scene": meta,
        "build": {
            "compiler": run(os.environ.get("CXX", "c++"), "--version").splitlines()[0],
            "flags": pin["flags"],
            "openmp": platform.system() != "Darwin",
            "baseline_sha256": sha256(binary),
        },
        "plan_rollout": plan_check(ASM, out / "rollout"),
        "files": {str(p.relative_to(out / "reference")): sha256(p) for p in files},
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"{len(files)} reference files; plan rollout bitwise equal: "
          f"{manifest['plan_rollout']['bitwise_equal']}")
    if len(sys.argv) > 2 and sys.argv[2]:
        committed = json.loads(Path(sys.argv[2]).read_text())["files"]
        diff = sorted(k for k in committed.keys() | manifest["files"].keys()
                      if committed.get(k) != manifest["files"].get(k))
        if diff:
            print(f"DIFFERS from {sys.argv[2]}: {diff}")
            return 1
        print(f"MATCHES {sys.argv[2]}: all {len(committed)} reference files")
    return 0


if __name__ == "__main__":
    sys.exit(main())
