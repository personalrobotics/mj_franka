"""Run the README's quickstart exactly as documented, from an installed mj_franka (issue #13).

    python tests/readme_check.py [README.md]

Run it with the environment's python, in which mj_franka is installed (CI installs the built
wheel into a fresh venv and activates it). The README marks its blocks with
"<!-- readme-check: NAME -->" comments on the line before each fenced block:
  command          run as written, by the shell, in an empty temporary directory; its output must
                   equal the block marked output, byte for byte
  snippet          saved to a file in an empty temporary directory and run with this python; its
                   output must equal the block marked snippet-output
Exits 1 on the first difference, with both texts.
"""

import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

BLOCK = re.compile(r"<!-- readme-check: ([\w-]+) -->\n```\w*\n(.*?)```", re.S)


def run(args, cwd, shell=False):
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    r = subprocess.run(args, cwd=cwd, shell=shell, capture_output=True, text=True, env=env)
    if r.returncode != 0:
        sys.exit(f"FAIL: {args!r} exited {r.returncode}\n{r.stdout}{r.stderr}")
    return r.stdout


def expect(name, got, want):
    if got != want:
        sys.exit(f"FAIL {name}: the output differs from the README\n--- README\n{want}"
                 f"--- got\n{got}")
    print(f"{name}: output equals the README's ({len(want.splitlines())} lines)")


def main():
    readme = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).parents[1] / "README.md")
    blocks = dict(BLOCK.findall(readme.read_text()))
    missing = {"command", "output", "snippet", "snippet-output"} - blocks.keys()
    if missing:
        sys.exit(f"FAIL: the README lacks the blocks {sorted(missing)}")
    with tempfile.TemporaryDirectory() as tmp:
        expect("command", run(blocks["command"], tmp, shell=True), blocks["output"])
    with tempfile.TemporaryDirectory() as tmp:
        script = Path(tmp) / "first_motion.py"
        script.write_text(blocks["snippet"])
        expect("snippet", run([sys.executable, "-I", str(script)], tmp), blocks["snippet-output"])
    print("PASS")


if __name__ == "__main__":
    main()
