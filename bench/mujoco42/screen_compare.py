"""#154: compare the two engines' screen reports (screen.sh) leaf by leaf.

    python -I screen_compare.py <screenA> <screenB> <out.json>

For every check: both exit codes, and for each JSON report both engines wrote, every leaf that
differs. Booleans, strings, nulls and list lengths that differ are listed in full (behavioural);
numbers are summarized by count and the largest absolute and relative difference, with the five
largest named. Leaves that merely time something (keys containing "seconds", "_s", "ms", "wall",
"elapsed", "rate_hz" or "time") are left out of the numeric summary and counted separately.
"""

import json
import re
import sys
from pathlib import Path

TIMED = re.compile(r"seconds|_s$|_ms$|\bms\b|wall|elapsed|rate_hz|time")


def leaves(x, path=""):
    if isinstance(x, dict):
        for k, v in x.items():
            yield from leaves(v, f"{path}/{k}")
    elif isinstance(x, list):
        yield f"{path}#len", len(x)
        for i, v in enumerate(x):
            yield from leaves(v, f"{path}[{i}]")
    else:
        yield path, x


def compare(fa, fb):
    a, b = dict(leaves(json.loads(fa.read_text()))), dict(leaves(json.loads(fb.read_text())))
    behavioural, numeric, timed = [], [], 0
    for k in sorted(set(a) | set(b)):
        va, vb = a.get(k, "<absent>"), b.get(k, "<absent>")
        if va == vb:
            continue
        num = all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in (va, vb))
        if num and not k.endswith("#len"):
            if TIMED.search(k.lower()):
                timed += 1
                continue
            d = abs(va - vb)
            numeric.append((k, va, vb, d, d / max(abs(va), abs(vb), 1e-300)))
        else:
            behavioural.append({"leaf": k, "A": va, "B": vb})
    numeric.sort(key=lambda r: -r[4])
    return {"behavioural": behavioural, "numeric_count": len(numeric), "timed_differences": timed,
            "max_abs": max((r[3] for r in numeric), default=0.0), "max_rel": max((r[4] for r in numeric), default=0.0),
            "largest_rel": [{"leaf": r[0], "A": r[1], "B": r[2], "rel": r[4]} for r in numeric[:5]]}


def main(da, db, out):
    da, db = Path(da), Path(db)
    rc = {}
    for d, x in ((da, "A"), (db, "B")):
        for line in (d / "rc.txt").read_text().split("\n"):
            if " rc=" in line:
                n, c = line.split(" rc=")
                rc.setdefault(n, {})[x] = int(c)
    res = {"rc": rc, "reports": {}}
    for fa in sorted(da.glob("*.json")):
        fb = db / fa.name
        if fb.exists():
            res["reports"][fa.stem] = compare(fa, fb)
    Path(out).write_text(json.dumps(res, indent=1, default=str) + "\n")
    for n, r in res["reports"].items():
        print(f"{n}: rc {rc.get(n, {})}; behavioural {len(r['behavioural'])}; numeric {r['numeric_count']} "
              f"(max rel {r['max_rel']:.3g}); timed {r['timed_differences']}")
        for b in r["behavioural"][:6]:
            print(f"    {b['leaf']}: {str(b['A'])[:80]} | {str(b['B'])[:80]}")


if __name__ == "__main__":
    main(*sys.argv[1:4])
