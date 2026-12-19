"""Check that every test docs/matrix.md names exists and is run by the CI job it names (#98).

    python tests/check_matrix.py [matrix.md] [--workflows DIR]

The matrix's tables name tests as `path::check` (`job`, ...), or `path` (`job`), or with
"(siddh only)" in place of the jobs. For each reference:
  exists     the file exists in this repository; a check name, where given, appears in it
  run        each named job exists in a workflow under .github/workflows and invokes the file:
             the job's text, outside comments, contains its path, or for a C or C++ source the
             directory that is built (cmake -S tests/motion_libfranka, examples/downstream)
And for each row of a table with a "Test" column:
  covered    the row names at least one test, unless its status is "not offered" or
             "untested", or it is a refusal (which always needs one)
  pending    "pending: PR 2 (#98)" is accepted only in the table of settings accepted with no
             effect; anywhere else it fails
  dangling   no backticked test path is left without its jobs
Prints PASS, or every failure and exits 1. Uses the standard library only.
"""

import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REF = re.compile(r"`((?:tests|examples|bench|tools)/[^`:\s]+)(?:::([^`]+))?`\s*\(([^()]*)\)")
PATH = re.compile(r"`((?:tests|examples|bench|tools)/[^`:\s]+)(?:::[^`]+)?`")
JOB = re.compile(r"`([\w-]+)`")
PENDING = "pending: PR 2 (#98)"
PENDING_TABLE = "Settings accepted with no effect"
NO_TEST = ("not offered", "untested")


def jobs(workflows):
    """{job name: its text with comments removed}, from every workflow's top-level jobs."""
    found = {}
    for wf in sorted(workflows.glob("*.yml")):
        lines = wf.read_text().splitlines()
        in_jobs, name = False, None
        for line in lines:
            code = re.sub(r"(^|\s)#.*$", "", line)
            if re.match(r"^jobs:\s*$", code):
                in_jobs = True
                continue
            if in_jobs and re.match(r"^\S", code):
                in_jobs, name = False, None
            m = re.match(r"^  ([\w-]+):\s*$", code) if in_jobs else None
            if m:
                name = m.group(1)
                if name in found:
                    sys.exit(f"FAIL: job {name!r} is defined twice")
                found[name] = ""
            elif name:
                found[name] += code + "\n"
    return found


def tables(text):
    """(heading, header cells, row cells, line number) for every Markdown table row."""
    heading, header = "", None
    for n, line in enumerate(text.splitlines(), 1):
        if re.match(r"#+ ", line):
            heading, header = line.lstrip("#").strip(), None
        elif line.startswith("|"):
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if header is None:
                header = cells
            elif not all(re.fullmatch(r":?-+:?", c) for c in cells):
                yield heading, header, cells, n
        else:
            header = None


def invoked(path, text):
    if path in text:
        return True
    if Path(path).suffix in (".cpp", ".hpp", ".c", ".h"):
        return str(Path(path).parent) in text
    return False


def check(matrix, workflows):
    found, errors, nrefs = jobs(workflows), [], 0
    rows = list(tables(matrix.read_text()))
    if not rows:
        return ["no tables"], 0, 0
    for heading, header, cells, n in rows:
        if "Test (job)" not in header:
            continue
        where = f"{matrix.name}:{n}"
        row = dict(zip(header, cells))
        cell = row.get("Test (job)", "")
        refs = REF.findall(cell)
        nrefs += len(refs)
        if len(PATH.findall(cell)) != len(refs):
            errors.append(f"{where}: a test with no job: {cell}")
        if PENDING in cell and not heading.startswith(PENDING_TABLE):
            errors.append(f"{where}: {PENDING!r} outside the table of settings with no effect")
        status = row.get("Status", "").lower()
        refusal = heading == "Refusals"
        if not refs and PENDING not in cell and (refusal or not status.startswith(NO_TEST)):
            errors.append(f"{where}: no test for a row whose status is {status or 'a refusal'!r}")
        for path, name, run in refs:
            f = ROOT / path
            if not f.is_file():
                errors.append(f"{where}: {path} does not exist")
                continue
            if name and name not in f.read_text():
                errors.append(f"{where}: {path} has no check {name!r}")
            if run.strip() == "siddh only":
                continue
            names = JOB.findall(run)
            if not names or JOB.sub("", run).strip(" ,"):
                errors.append(f"{where}: {path}: jobs must be backticked names: ({run})")
            for job in names:
                if job not in found:
                    errors.append(f"{where}: {path}: no CI job {job!r}")
                elif not invoked(path, found[job]):
                    errors.append(f"{where}: {path}: job {job!r} does not run it")
    return errors, len(rows), nrefs


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("matrix", nargs="?", type=Path, default=ROOT / "docs" / "matrix.md")
    ap.add_argument("--workflows", type=Path, default=ROOT / ".github" / "workflows")
    args = ap.parse_args()
    errors, nrows, nrefs = check(args.matrix, args.workflows)
    for e in errors:
        print(f"FAIL: {e}", file=sys.stderr)
    print(f"{nrows} rows, {nrefs} test references", file=sys.stderr)
    if errors:
        sys.exit(1)
    print("PASS")


if __name__ == "__main__":
    main()
