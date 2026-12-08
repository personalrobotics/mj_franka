"""Export the pinned assembly scene and the reference inputs for the baseline harness.

    uv run --project <mj_assembly> --frozen python reference/export_scene.py <mj_assembly> <out>

Runs in the pinned mj_assembly environment and uses its own code: franka.starts builds the rim
start from reset, and planner/export.export writes the compiled model (assembly.mjb), the SSIK
solver data (panda.ssik) and the scene constants (assembly.scene) exactly as the native planner
loads them. It also writes reference.txt (the action set of planner/rim.json and the committed
plan's actions, as "key v1 v2 ..." lines that the harness reads with assembly::read_lines) and
meta.json (identities).
"""

import hashlib
import json
import platform
import subprocess
import sys
from pathlib import Path

asm = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()
sys.path.insert(0, str(asm))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import ssik  # noqa: E402

import franka  # noqa: E402
from planner import export  # noqa: E402


def git(*args):
    return subprocess.run(
        ["git", "-C", str(asm), *args], capture_output=True, text=True, check=True
    ).stdout.strip()


def numbers(values):
    return " ".join(repr(float(v)) for v in np.asarray(values, dtype=float).reshape(-1))


def main():
    out.mkdir(parents=True, exist_ok=True)
    arm = franka.Arm()
    rim = franka.starts(arm)["rim"]
    ids = export.export(arm, rim, out)

    cfg_path = asm / "planner/rim.json"
    node = json.loads(cfg_path.read_text())["experiment_info_default"]["node_info"]
    plan = np.load(asm / "plans/rim_igha.npz")
    names = list(node["action_names"])
    if list(plan["action_names"]) != names:
        raise ValueError("the committed plan's action set is not planner/rim.json's")
    # baseline.cpp names these actions by index.
    for i, name in ((5, "-z fine"), (8, "+y"), (10, "+z"), (11, "-z"), (12, "+rx")):
        if names[i] != name:
            raise ValueError(f"action {i} is {names[i]}, baseline.cpp expects {name}")
    lines = {
        "action_deltas": node["actions"],
        "action_ticks": [node["action_ticks"]],
        "command_lo": node["command_lo"],
        "command_hi": node["command_hi"],
        "max_rotation": [node["max_rotation"]],
        "rotation_radius": [node["rotation_radius"]],
        "plan_actions": plan["actions"],
        "contact_force": [franka.CONTACT_FORCE],
    }
    (out / "reference.txt").write_text("".join(f"{k} {numbers(v)}\n" for k, v in lines.items()))

    state = export.read_scene(out / "assembly.scene")["state"]
    meta = {
        "mj_assembly_commit": git("rev-parse", "HEAD"),
        "mj_assembly_dirty": bool(git("status", "--porcelain", "--untracked-files=no")),
        "python": sys.version.split()[0],
        "mujoco": mujoco.__version__,
        "numpy": np.__version__,
        "ssik": ssik.__version__,
        "platform": platform.platform(),
        "machine": platform.machine(),
        **ids,
        "rim_json_sha256": hashlib.sha256(cfg_path.read_bytes()).hexdigest(),
        "action_names": names,
        "plan_actions": [names[i] for i in plan["actions"]],
        "plan_platform": str(plan["platform"]),
        # The committed plan was made on macOS arm64; another platform may rebuild the start
        # with different last bits. Recorded, not required.
        "start_equals_plan_start": state.tobytes() == plan["start_state"].tobytes(),
    }
    (out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(json.dumps({k: meta[k] for k in ("model_sha256", "start_equals_plan_start")}))


if __name__ == "__main__":
    main()
