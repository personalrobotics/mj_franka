"""Run the commands and programs that the documentation shows, from an installed mj_franka, and
require the documented output (issues #13, #14).

    python tests/doc_check.py <file.md>... [--output NAME=FILE]...

Run it with the environment's python, in which mj_franka is installed (CI installs the built
wheel into a fresh venv and activates it). A comment on the line before a fenced block marks it:
  <!-- check: run NAME -->         a shell command, run as written in an empty temporary
                                   directory; with "repo" after NAME, in this repository's root
                                   (for files of the checkout, such as examples/)
  <!-- check: python NAME -->      a program, saved to an empty temporary directory and run with
                                   this python there; with "repo" after NAME, run in this
                                   repository's root (to import a helper from examples/)
  <!-- check: output NAME -->      what NAME must print, byte for byte
--output NAME=FILE compares FILE, made outside (the C++ example's output), with output NAME.
Every output must have exactly one source. Exits 1 on the first difference, with both texts.
"""

import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BLOCK = re.compile(r"<!-- check: (run|python|output) ([\w-]+)( repo)? -->\n```\w*\n(.*?)```", re.S)


def run(args, cwd, shell=False):
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    r = subprocess.run(args, cwd=cwd, shell=shell, capture_output=True, text=True, env=env)
    if r.returncode != 0:
        sys.exit(f"FAIL: {args!r} exited {r.returncode}\n{r.stdout}{r.stderr}")
    return r.stdout


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("docs", nargs="+", type=Path)
    ap.add_argument("--output", action="append", default=[], metavar="NAME=FILE")
    args = ap.parse_args()
    sources, outputs = {}, {}
    for doc in args.docs:
        for kind, name, repo, body in BLOCK.findall(doc.read_text()):
            table = outputs if kind == "output" else sources
            if name in table:
                sys.exit(f"FAIL: {doc}: block {name!r} is defined twice")
            table[name] = (kind, bool(repo), body, doc)
    made = dict(item.split("=", 1) for item in args.output)
    for name in made:
        if name in sources:
            sys.exit(f"FAIL: output {name!r} has a source in the documents and --output")
    if set(sources) | set(made) != set(outputs):
        sys.exit(f"FAIL: sources {sorted(set(sources) | set(made))} and outputs "
                 f"{sorted(outputs)} do not match")
    for name, (_, _, want, doc) in sorted(outputs.items()):
        if name in made:
            got = Path(made[name]).read_text()
        else:
            kind, repo, body, _ = sources[name]
            with tempfile.TemporaryDirectory() as tmp:
                if kind == "run":
                    got = run(body, ROOT if repo else tmp, shell=True)
                else:
                    script = Path(tmp) / f"{name}.py"
                    script.write_text(body)
                    got = run([sys.executable, "-I", str(script)], ROOT if repo else tmp)
        if got != want:
            sys.exit(f"FAIL {name} ({doc}): the output differs from the document\n"
                     f"--- document\n{want}--- got\n{got}")
        print(f"{name}: output equals {doc.name}'s ({len(want.splitlines())} lines)")
    print("PASS")


if __name__ == "__main__":
    main()
