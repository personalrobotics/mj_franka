"""Selection over a batch (docs/outcomes.md, "Selection", #101), from an installed wheel, against
the native mj_franka::eligible, rank and select through examples/downstream/select_cases.

    python tests/test_selection.py <report.json> --cpp <select_cases>

The batch: MotionPool (the packaged Panda, filter and rate limiter off) from a parent held at
home, six candidates of 30 periods with ids [30, 10, 20, 40, 5, 25]: rest (complete), rest
finishing (finished), a 1 cm jump on joint 2 at period 10 (fault), zero periods (complete), rest
(complete) and rest finishing (finished). The expected values below follow the table, by hand.
Checks:
  table        each row of the table: the direction (lowest first; maximize reverses the scores'
               order only); default eligibility (complete or finished: the fault never selected,
               even with the best score); accept as a set ({COMPLETE}, {FAULT}, all three) and as
               a mask (batch.branchable(), and a hand-written one); non-finite scores (nan, inf,
               -inf) never selected, minimizing or maximizing; ties to the lowest id, -0.0 equal
               to 0.0 in either order, and maximize keeping the lowest id first; nothing eligible
               (all nan, accept=set()) and n = 0: select None, rank an empty int64 array
  refusals     scores of another length or shape (ValueError), not numbers (TypeError); a mask
               of another length and a value that is no status (ValueError); maximize not a bool
               (TypeError)
  branchable   batch.branchable() is mj_franka.branchable(batch.status): complete and judge
  ids          selection reads the batch's own ids: changing the caller's array after the call
               changes no rank
  permuted     the candidates and their ids permuted (reversed and shuffled, seeded) with their
               scores: the ranked ids are the same
  properties   300 seeded cases (scores from {-1, -0.0, 0.0, 1, 2, nan, inf, -inf}, maximize,
               accept None, a random set or mask, on the batch and on one with default ids): rank
               holds exactly the eligible candidates with finite scores, ordered by score then
               id, and select is its first or None
  native       the same 300 cases and the table's, and every status alone under the default,
               through select_cases: its eligible, rank and select equal Python's, line for line;
               the default accepts complete and finished only
Writes the report (each case's results, no timings) and exits 1 if any check failed. Running it
twice gives the same report.
"""

import argparse
import hashlib
import json
import subprocess
import sys

import mujoco
import numpy as np

import mj_franka

RS = mj_franka.RolloutStatus
FAILURES = []
REPORT = {}
IDS = np.array([30, 10, 20, 40, 5, 25], np.int64)


def check(section, name, ok, detail=""):
    REPORT.setdefault(section, {})[name] = {"ok": bool(ok), "detail": detail}
    print(f"{section:11} {'ok  ' if ok else 'FAIL'} {name}{': ' + detail if detail else ''}")
    if not ok:
        FAILURES.append(f"{section}: {name}")


def batches():
    """The batch above (ids IDS), the same with default ids, its pool, parent and commands."""
    m = mujoco.MjModel.from_xml_path(str(mj_franka.models.path("panda")))
    panda = mj_franka.Panda(m, mj_franka.models.config("panda"))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    config = mj_franka.MotionConfig()
    config.limit_rate, config.cutoff_frequency = False, 1000.0
    motion = mj_franka.Motion(panda, config)
    q0 = d.qpos[:7].copy()
    motion.start(d)
    for _ in range(20):
        motion.step(d, q0)
    parent = motion.capture(d)
    T = 30
    q = np.repeat(q0[None, None], 6, 0).repeat(T, 1).copy()
    q[2, 10:, 1] += 0.01
    finish = np.array([False, True, False, False, False, True])
    periods = np.array([T, T, T, 0, T, T], np.int32)
    pool = mj_franka.MotionPool(panda, config, 2)

    def roll(order, ids):
        order = list(order)
        return pool.rollout(parent, q[order], periods[order], finish=finish[order], ids=ids)

    return roll(range(6), IDS), roll(range(6), None), roll, pool, parent, q


def empty_rank(r):
    return isinstance(r, np.ndarray) and r.dtype == np.int64 and r.shape == (0,)


def table(b, b0):
    want = [RS.COMPLETE, RS.FINISHED, RS.FAULT, RS.COMPLETE, RS.COMPLETE, RS.FINISHED]
    ok = b.status.tolist() == [int(s) for s in want]
    check("table", "the batch: complete, finished, fault, complete (0 periods), complete, "
          "finished", ok, " ".join(RS(int(s)).name.lower() for s in b.status))
    if not ok:
        return
    cases = {}

    def case(section, name, got, expect):
        cases[name] = got.tolist() if isinstance(got, np.ndarray) else got
        if isinstance(expect, list):
            ok = isinstance(got, np.ndarray) and got.dtype == np.int64 and got.tolist() == expect
        else:
            ok = got == expect and (got is None or type(got) is int)
        check(section, name, ok, str(cases[name]))

    s = [5.0, 4.0, 0.0, 3.0, 2.0, 1.0]
    case("table", "direction: lowest first", b.rank(s), [5, 4, 3, 1, 0])
    case("table", "direction: select is rank's first", b.select(s), 5)
    case("table", "direction: maximize reverses the order", b.rank(s, maximize=True),
         [0, 1, 3, 4, 5])
    case("table", "direction: maximize's select", b.select(s, maximize=True), 0)
    check("table", "default eligibility: complete or finished",
          b.eligible().tolist() == [True, True, False, True, True, True]
          and b.eligible().dtype == np.bool_)
    case("table", "accept {COMPLETE}", b.rank(s, accept={RS.COMPLETE}), [4, 3, 0])
    case("table", "accept {FAULT}", b.rank(s, accept={RS.FAULT}), [2])
    case("table", "accept {COMPLETE, FINISHED, FAULT}",
         b.rank(s, accept={RS.COMPLETE, RS.FINISHED, RS.FAULT}), [2, 5, 4, 3, 1, 0])
    case("table", "accept=batch.branchable()", b.rank(s, accept=b.branchable()), [4, 3, 0])
    mask = np.array([False, True, True, False, False, False])
    case("table", "accept a mask", b.rank(s, accept=mask), [2, 1])
    check("table", "eligible(accept) is the set's membership or the mask",
          b.eligible({RS.FINISHED}).tolist() == [False, True, False, False, False, True]
          and b.eligible(mask).tolist() == mask.tolist())
    nf = [np.nan, -np.inf, 0.0, np.inf, 1.0, 2.0]
    case("table", "non-finite: never selected, minimizing", b.rank(nf), [4, 5])
    case("table", "non-finite: never selected, maximizing", b.rank(nf, maximize=True), [5, 4])
    case("table", "non-finite: with the fault accepted",
         b.rank(nf, accept={RS.COMPLETE, RS.FINISHED, RS.FAULT}), [2, 4, 5])
    ones = [1.0] * 6
    case("table", "ties: lowest id first (ids 30, 10, 20, 40, 5, 25)", b.rank(ones),
         [4, 1, 5, 0, 3])
    case("table", "ties: maximize keeps the lowest id first", b.rank(ones, maximize=True),
         [4, 1, 5, 0, 3])
    case("table", "ties: default ids are the indices", b0.rank(ones), [0, 1, 3, 4, 5])
    z = [0.0, 7.0, 7.0, 7.0, -0.0, 7.0]
    case("table", "ties: 0.0 (id 30) and -0.0 (id 5) are equal", b.rank(z)[:2], [4, 0])
    z = [-0.0, 7.0, 7.0, 7.0, 0.0, 7.0]
    case("table", "ties: -0.0 (id 30) and 0.0 (id 5) are equal", b.rank(z)[:2], [4, 0])
    case("table", "ties: -0.0 and 0.0 maximized", b.select([-0.0, -1, -1, -1, 0.0, -1],
                                                          maximize=True), 4)
    allnan = [np.nan] * 6
    case("table", "none eligible: all nan, select", b.select(allnan), None)
    check("table", "none eligible: all nan, rank empty int64", empty_rank(b.rank(allnan)))
    case("table", "none eligible: accept=set(), select", b.select(s, accept=set()), None)
    check("table", "none eligible: accept=set(), rank empty int64",
          empty_rank(b.rank(s, accept=set())))
    REPORT["table cases"] = cases


def zero_n(roll, pool, parent, q):
    e = pool.rollout(parent, q[:0], np.zeros(0, np.int32), finish=np.zeros(0, bool))
    ok = (len(e) == 0 and e.select([]) is None and empty_rank(e.rank([]))
          and e.eligible().shape == (0,) and e.branchable().shape == (0,))
    check("table", "n = 0: select None, rank empty int64, eligible and branchable empty", ok)


def refused(call, kind, *needles):
    try:
        call()
    except kind as e:
        return all(n in str(e) for n in needles), str(e)
    except Exception as e:  # noqa: BLE001 (the wrong exception is a finding, reported)
        return False, f"{type(e).__name__}: {e}"
    return False, "not refused"


def refusals(b):
    s = [1.0] * 6
    for name, call, kind, needles in (
            ("scores of another length", lambda: b.rank(s[:5]), ValueError,
             ["one value per candidate (6)"]),
            ("scores of another shape", lambda: b.select(np.ones((6, 1))), ValueError,
             ["one value per candidate"]),
            ("scores not numbers", lambda: b.rank(["a"] * 6), TypeError, ["real numbers"]),
            ("complex scores", lambda: b.select(np.ones(6, complex)), TypeError,
             ["real numbers"]),
            ("a mask of another length", lambda: b.rank(s, accept=np.ones(5, bool)), ValueError,
             ["one boolean per candidate (6)"]),
            ("a value that is no status", lambda: b.eligible({99}), ValueError, ["99"]),
            ("maximize not a bool", lambda: b.select(s, maximize=1), TypeError,
             ["maximize must be a bool"])):
        ok, msg = refused(call, kind, *needles)
        check("refusals", name, ok, msg)


def ids_copy(roll):
    caller = IDS.copy()
    b = roll(range(6), caller)
    before = b.rank([1.0] * 6).tolist()
    caller[:] = caller[::-1].copy()
    check("ids", "selection reads the batch's copy: the caller's ids changed after the call",
          b.rank([1.0] * 6).tolist() == before == [4, 1, 5, 0, 3], str(before))


def branchable(b):
    check("branchable", "batch.branchable() is mj_franka.branchable(status): complete and judge",
          b.branchable().tolist() == mj_franka.branchable(b.status).tolist()
          == [True, False, False, True, True, False])


def permuted(b, roll):
    rng = np.random.default_rng(7)
    score_sets = [[5.0, 4.0, 0.0, 3.0, 2.0, 1.0], [1.0] * 6, [0.0, 7.0, 7.0, 7.0, -0.0, 7.0],
                  [np.nan, -np.inf, 0.0, np.inf, 1.0, 1.0]]
    ok = True
    for order in (list(range(6))[::-1], list(rng.permutation(6)), list(rng.permutation(6))):
        bp = roll(order, IDS[order])
        for s in score_sets:
            sp = np.asarray(s)[order]
            for mx in (False, True):
                ok = ok and (bp.ids[bp.rank(sp, maximize=mx)].tolist()
                             == b.ids[b.rank(s, maximize=mx)].tolist())
                ok = ok and ((bp.select(sp, maximize=mx) is None) == (b.select(s, maximize=mx)
                                                                       is None))
    check("permuted", "the candidates and ids permuted with their scores rank the same ids", ok)


POOL = [-1.0, -0.0, 0.0, 1.0, 2.0, np.nan, np.inf, -np.inf]


def random_cases(b, b0):
    rng = np.random.default_rng(101)
    cases = []
    for k in range(300):
        batch = b if k % 2 == 0 else b0
        scores = np.array([POOL[i] for i in rng.integers(0, len(POOL), 6)])
        maximize = bool(rng.integers(0, 2))
        form = int(rng.integers(0, 3))
        if form == 0:
            accept = None
        elif form == 1:
            accept = {RS(int(s)) for s in range(7) if rng.integers(0, 2)}
        else:
            accept = rng.integers(0, 2, 6).astype(bool)
        cases.append((batch, scores, maximize, accept))
    return cases


def ordered(batch, scores, maximize, r):
    for a, c in zip(r[:-1], r[1:]):
        sa, sc = scores[a], scores[c]
        if sa == sc:
            if not batch.ids[a] < batch.ids[c]:
                return False
        elif (sa < sc) == maximize:
            return False
    return True


def properties(cases):
    ok = True
    for batch, scores, maximize, accept in cases:
        r = batch.rank(scores, maximize=maximize, accept=accept)
        e = batch.eligible(accept)
        want = {i for i in range(len(batch)) if e[i] and np.isfinite(scores[i])}
        sel = batch.select(scores, maximize=maximize, accept=accept)
        ok = ok and set(r.tolist()) == want and len(r) == len(want)
        ok = ok and ordered(batch, scores, maximize, r)
        ok = ok and sel == (int(r[0]) if len(r) else None)
    check("properties", f"{len(cases)} seeded cases: rank is the eligible finite candidates by "
          "score then id; select its first", ok)


def line_of(batch, scores, maximize, accept):
    n = len(batch)
    if accept is None:
        kind = "D"
    elif isinstance(accept, (set, frozenset)):
        kind = f"S {sum(1 << int(s) for s in accept)}"
    else:
        kind = "M " + " ".join(str(int(x)) for x in accept)
    return " ".join([str(n), str(int(maximize)), kind] + [str(int(s)) for s in batch.status]
                    + [str(int(i)) for i in batch.ids] + [float(s).hex() for s in scores])


def python_line(batch, scores, maximize, accept):
    e = batch.eligible(accept)
    r = batch.rank(scores, maximize=maximize, accept=accept)
    sel = batch.select(scores, maximize=maximize, accept=accept)
    return " ".join(["eligible"] + [str(int(x)) for x in e] + ["rank"] + [str(int(i)) for i in r]
                    + ["select", str(-1 if sel is None else sel)])


def native(cases, b, cpp):
    fixed = [(b, s, mx, acc) for s in ([5.0, 4.0, 0.0, 3.0, 2.0, 1.0], [1.0] * 6,
                                       [0.0, 7.0, 7.0, 7.0, -0.0, 7.0],
                                       [np.nan, -np.inf, 0.0, np.inf, 1.0, 2.0])
             for mx in (False, True)
             for acc in (None, {RS.COMPLETE}, {RS.FAULT}, set(), b.branchable())]
    all_cases = fixed + cases
    lines = [line_of(*c) for c in all_cases]
    # Every status alone, under the default: only complete and finished are eligible.
    statuses = [f"1 0 D {s} 0 0x0p+0" for s in range(7)]
    out = subprocess.run([cpp], input="\n".join(lines + statuses) + "\n", capture_output=True,
                         text=True, check=True).stdout.splitlines()
    want = [python_line(*c) for c in all_cases]
    agree = out[:len(lines)] == want
    first = next((i for i, (a, w) in enumerate(zip(out, want)) if a != w), None)
    check("native", f"{len(all_cases)} cases: select_cases's eligible, rank and select equal "
          "Python's", agree, "" if first is None else f"case {first}: {out[first]} != {want[first]}")
    default = [line.split()[1] for line in out[len(lines):]]
    check("native", "the default accepts complete and finished only (statuses 0-6 alone)",
          default == ["1", "1", "0", "0", "0", "0", "0"], " ".join(default))
    REPORT["native digest"] = {"cases": len(all_cases),
                               "lines": hashlib.sha256("\n".join(out).encode()).hexdigest()}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    ap.add_argument("--cpp", required=True, help="examples/downstream's select_cases")
    args = ap.parse_args()
    b, b0, roll, pool, parent, q = batches()
    table(b, b0)
    zero_n(roll, pool, parent, q)
    refusals(b)
    ids_copy(roll)
    branchable(b)
    permuted(b, roll)
    cases = random_cases(b, b0)
    properties(cases)
    native(cases, b, args.cpp)
    REPORT["failures"] = FAILURES
    REPORT["mujoco"] = mujoco.__version__
    with open(args.report, "w") as f:
        json.dump(REPORT, f, indent=1, sort_keys=True)
        f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
