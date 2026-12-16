"""Where collision detection's time goes, by geom-pair class (issue #106, docs/benchmark.md).

    python bench/collision_classes.py corpus --robot R --scene S --out DIR
    python bench/collision_classes.py variants --model M.mjb --out DIR --class NAME=PREFIX ...
    python bench/collision_classes.py masks --model M.mjb --out V.mjb --set PREFIX=CT,CA ...
    python bench/collision_classes.py run --binary B --corpus DIR --variants DIR --rounds N
                                          --out J [--build P] [--cpu 2] [--warmup 3] [--reps 10]
    python bench/collision_classes.py analyze J [--out SUMMARY]

corpus writes one of mj_franka's packaged scenes as a step_profile corpus, build "<R>-<S>":
bench/second_geom.py's scene (bare, world-table or body-table) and workload (8 rollouts of 2000
steps of sinusoidal joint targets from home), replayed as step_profile replays: mj_step1, the
targets, mj_step2. Its export lists one case, "workload", all 8 rollouts.

masks writes the model with the collision bits (contype CT, conaffinity CA) of every geom whose
body's name starts with PREFIX set (--set may repeat; the first match wins) and the body bits
recomputed: a variant with other pairs enabled, such as arm self-collision (#110). Its physics equals the model's only
if no newly allowed pair ever touches, which step_profile's bitwise replay decides.

variants assigns every collidable geom a class by its body's name (the first PREFIX that the
name starts with; --class may repeat; a collidable geom left unassigned is an error). Geoms are
grouped by class and original bits, and each group gets its own collision bit, with conaffinity
set so that exactly the group pairs MuJoCo's bitmask test allowed are allowed again ("remap").
The body bits are each body's geoms' OR, as MuJoCo's compiler sets them, which is checked on the
input first. From remap it writes, for each class pair with an allowed group pair:
  without-A-B   remap with that class pair's group pairs disallowed
  only-A-B      only that class pair's group pairs allowed
and "none" (no pair allowed), plus "base" (the input, unchanged). A class pair's cost is
remap - without (what removing it saves) and only - none (what it costs alone); the two differ by
interactions such as the broad phase's body pairs.

run replays the corpus cases, the export's "cases" if it lists them, else batch-free and
batch-contact (bench/step_profile.py's selection), with bench/collision_profile, one process per
(variant, case) per round, the variants in an order rotated per round, pinned to --cpu on Linux.
Before the rounds, one counting process per case on remap records the per-pair counts. base and
remap must reproduce the replay's contacts at every step. The JSON is rewritten atomically after
every round, "complete": false until the last.

analyze reports per case and variant the median over rounds of each process's median repetition,
in µs per position, and per class pair its cost both ways, as percentile bootstrap intervals of
the median paired difference over rounds (10,000 resamples, seed 0), with the pairs offered, the
pairs passing the bitmask and the contacts per position.
"""

import argparse
import hashlib
import itertools
import json
import os
import platform
import statistics
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from step_profile import bootstrap, log, selection, write

CASES = ("batch-free", "batch-contact")
STATE = mujoco.mjtState.mjSTATE_INTEGRATION


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def classes_of(m, prefixes):
    """Each collidable geom's class, or a SystemExit naming the unassigned geoms."""
    out, missing = {}, []
    for g in range(m.ngeom):
        if not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        body = m.body(m.geom_bodyid[g]).name
        name = next((c for c, p in prefixes if body.startswith(p)), None)
        if name is None:
            missing.append(f"{g} ({body})")
        out[g] = name
    if missing:
        sys.exit(f"collidable geoms with no class: {', '.join(missing)}")
    return out


def allowed(ct1, ca1, ct2, ca2):
    return bool((ct1 & ca2) or (ct2 & ca1))


def masks(a):
    sets = []
    for s in a.set:
        prefix, _, bits = s.partition("=")
        ct, ca = (int(x) for x in bits.split(","))
        sets.append((prefix, ct, ca))
    if Path(a.out).exists():
        sys.exit(f"{a.out} exists")
    m = mujoco.MjModel.from_binary_path(a.model)
    changed = 0
    for g in range(m.ngeom):
        if not (m.geom_contype[g] or m.geom_conaffinity[g]):
            continue
        body = m.body(m.geom_bodyid[g]).name
        hit = next(((ct, ca) for p, ct, ca in sets if body.startswith(p)), None)
        if hit:
            m.geom_contype[g], m.geom_conaffinity[g] = hit
            changed += 1
    for b in range(m.nbody):
        gs = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
        m.body_contype[b] = int(np.bitwise_or.reduce(m.geom_contype[gs])) if gs else 0
        m.body_conaffinity[b] = int(np.bitwise_or.reduce(m.geom_conaffinity[gs])) if gs else 0
    mujoco.mj_saveModel(m, a.out, None)
    print(f"{a.out}: {changed} geoms")


def variants(a):
    prefixes = [tuple(s.split("=", 1)) for s in a.cls]
    m = mujoco.MjModel.from_binary_path(a.model)
    for b in range(m.nbody):
        gs = [g for g in range(m.ngeom) if m.geom_bodyid[g] == b]
        ct = int(np.bitwise_or.reduce(m.geom_contype[gs])) if gs else 0
        ca = int(np.bitwise_or.reduce(m.geom_conaffinity[gs])) if gs else 0
        if (ct, ca) != (m.body_contype[b], m.body_conaffinity[b]):
            sys.exit(f"body {m.body(b).name}: its bits are not its geoms' OR")
    cls = classes_of(m, prefixes)
    groups = sorted({(cls[g], int(m.geom_contype[g]), int(m.geom_conaffinity[g])) for g in cls})
    if len(groups) > 31:
        sys.exit(f"{len(groups)} groups; at most 31 bits")
    gid = {g: groups.index((cls[g], int(m.geom_contype[g]), int(m.geom_conaffinity[g])))
           for g in cls}
    allow = {(i, j) for i, j in itertools.combinations_with_replacement(range(len(groups)), 2)
             if allowed(groups[i][1], groups[i][2], groups[j][1], groups[j][2])}

    def pair_class(i, j):
        return tuple(sorted((groups[i][0], groups[j][0])))

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=False)

    def save(name, keep):
        """keep: the allowed group pairs (i <= j). Group i: contype bit i; conaffinity the bits
        of the groups j <= i it may touch, so (i, j) passes exactly when it is kept."""
        v = mujoco.MjModel.from_binary_path(a.model)
        for g, i in gid.items():
            v.geom_contype[g] = 1 << i
            v.geom_conaffinity[g] = sum(1 << j for j in range(i + 1) if (j, i) in keep)
        for b in range(v.nbody):
            gs = [g for g in range(v.ngeom) if v.geom_bodyid[g] == b]
            v.body_contype[b] = int(np.bitwise_or.reduce(v.geom_contype[gs])) if gs else 0
            v.body_conaffinity[b] = int(np.bitwise_or.reduce(v.geom_conaffinity[gs])) if gs else 0
        for g1, g2 in itertools.combinations(sorted(gid), 2):
            i, j = sorted((gid[g1], gid[g2]))
            got = allowed(v.geom_contype[g1], v.geom_conaffinity[g1], v.geom_contype[g2],
                          v.geom_conaffinity[g2])
            assert got == ((i, j) in keep), (name, g1, g2)
        mujoco.mj_saveModel(v, str(out / f"{name}.mjb"), None)

    pairs = sorted({pair_class(i, j) for i, j in allow})
    (out / "base.mjb").write_bytes(Path(a.model).read_bytes())
    save("remap", allow)
    save("none", set())
    names = ["base", "remap", "none"]
    for p in pairs:
        tag = "-".join(p)
        save(f"without-{tag}", {x for x in allow if pair_class(*x) != p})
        save(f"only-{tag}", {x for x in allow if pair_class(*x) == p})
        names += [f"without-{tag}", f"only-{tag}"]
    manifest = {
        "model": str(Path(a.model).resolve()), "model_sha256": sha(a.model),
        "classes": dict(prefixes), "geom_class": {str(g): c for g, c in cls.items()},
        "groups": groups, "class_pairs": [list(p) for p in pairs], "variants": names,
        "variant_sha256": {n: sha(out / f"{n}.mjb") for n in names},
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    print(f"{len(names)} variants, class pairs: {', '.join('-'.join(p) for p in pairs)}")


def corpus(a):
    import second_geom

    build = f"{a.robot}-{a.scene}"
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    mjb, phys = out / f"{build}-b0.mjb", out / f"{build}-b0.phys"
    if mjb.exists() or phys.exists():
        sys.exit(f"{build} exists in {out}")
    mujoco.mj_saveModel(second_geom.model(a.robot, a.scene, False), str(mjb), None)
    m = mujoco.MjModel.from_binary_path(str(mjb))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    parent = np.empty(mujoco.mj_stateSize(m, STATE))
    mujoco.mj_getState(m, d, parent, STATE)
    _, ctrl = second_geom.workload(m)
    n, t = ctrl.shape[:2]
    final = np.empty_like(parent)
    with open(phys, "wb") as f:
        f.write(b"MJFPHYS1" + np.array([parent.size, m.nu, m.nv, n], "<i4").tobytes())
        f.write(np.full(n, t, "<i8").tobytes() + parent.astype("<f8").tobytes())
        for k in range(n):
            mujoco.mj_resetData(m, d)
            mujoco.mj_setState(m, d, parent, STATE)
            for s in range(t):
                mujoco.mj_step1(m, d)
                d.ctrl[:] = ctrl[k, s]
                mujoco.mj_step2(m, d)
            mujoco.mj_getState(m, d, final, STATE)
            f.write(ctrl[k].astype("<f8").tobytes() + np.zeros((t, m.nv), "<f8").tobytes())
            f.write(final.astype("<f8").tobytes())
    export = {"cases": {"workload": [0, list(range(n))]}, "corpus_sha256": sha(phys),
              "arm_model_sha256": sha(mjb),
              "provenance": {"mujoco": mujoco.__version__, "host": platform.node(),
                             "workload": "bench/second_geom.py", "scene": a.scene}}
    (out / f"{build}-export.json").write_text(json.dumps(export, indent=1) + "\n")
    print(f"{build}: {n} x {t} steps")


def run(a):
    corpus, vdir = Path(a.corpus), Path(a.variants)
    manifest = json.loads((vdir / "manifest.json").read_text())
    export = json.loads((corpus / f"{a.build}-export.json").read_text())
    sel = export["cases"] if "cases" in export else selection(export)
    cases = list(export["cases"]) if "cases" in export else list(CASES)
    out = Path(a.out)
    if out.exists():
        sys.exit(f"{out} exists; runs are never overwritten")
    names = manifest["variants"]
    for n in names:
        if sha(vdir / f"{n}.mjb") != manifest["variant_sha256"][n]:
            sys.exit(f"variant {n} differs from its manifest")
    data = {"complete": False, "host": platform.node(), "cpu": a.cpu, "build": a.build,
            "binary": str(Path(a.binary).resolve()), "binary_sha256": sha(a.binary),
            "warmup": a.warmup, "reps": a.reps, "manifest": manifest,
            "selection": {c: sel[c] for c in cases},
            "export": {k: export[k] for k in ("corpus_sha256", "arm_model_sha256", "provenance")},
            "counts": {}, "rounds": []}
    pin = ["taskset", "-c", str(a.cpu)] if sys.platform == "linux" else []

    def once(case, variant, extra=()):
        k, idx = sel[case]
        cmd = [*pin, a.binary, str(corpus / f"{a.build}-b{k}.mjb"),
               str(corpus / f"{a.build}-b{k}.phys"), ",".join(map(str, idx)),
               str(vdir / f"{variant}.mjb"), str(a.warmup), str(a.reps), *extra]
        load = os.getloadavg()[0]
        p = subprocess.run(cmd, check=False, capture_output=True, text=True,
                           env={**os.environ, "OMP_NUM_THREADS": "1"})
        if p.returncode:
            write(out, {**data, "failure": {"cmd": cmd, "stderr": p.stderr}})
            sys.exit(f"{variant} {case}: {p.stderr.strip()}")
        t = {**json.loads(p.stdout), "variant": variant, "case": case, "load": load}
        if variant in ("base", "remap") and not t["contacts_equal"]:
            write(out, {**data, "failure": {"cmd": cmd, "trial": t}})
            sys.exit(f"{variant} {case}: contacts differ from the replay's")
        return t

    for case in cases:
        data["counts"][case] = once(case, "remap", ("count",))
    write(out, data)
    for r in range(a.rounds):
        order = names[r % len(names):] + names[: r % len(names)]
        data["rounds"].append([once(case, v) for v in order for case in cases])
        write(out, data)
        log(f"round {r + 1}/{a.rounds} done, load {os.getloadavg()[0]:.2f}")
    data["complete"] = True
    write(out, data)
    log(f"complete: {out}")


def analyze(a):
    d = json.loads(Path(a.json).read_text())
    man, rounds = d["manifest"], d["rounds"]
    geom_class = {int(g): c for g, c in man["geom_class"].items()}
    out = {"complete": d["complete"], "rounds": len(rounds), "build": d["build"], "cases": {}}
    for case in d["selection"]:
        t = {v: [next(x for x in r if x["variant"] == v and x["case"] == case) for r in rounds]
             for v in man["variants"]}
        n = t["base"][0]["positions"]

        def us(x):
            return statistics.median(x["collision_s"]) / x["positions"] * 1e6

        c = out["cases"][case] = {
            "positions": n,
            "final_digest_consistent": len({x["final_digest"] for v in t.values() for x in v}) == 1,
            "contact_digest_consistent": all(len({x["contact_digest"] for x in v}) == 1
                                             for v in t.values()),
            "us_per_position": {v: statistics.median(us(x) for x in xs) for v, xs in t.items()},
            "remap_over_base": bootstrap([us(r) / us(b) for r, b in zip(t["remap"], t["base"])]),
            "class_pairs": {},
        }
        counts = {}
        for g1, g2, offered, passed, contacts in d["counts"][case]["pairs"]:
            key = "-".join(sorted((geom_class.get(g1, "?"), geom_class.get(g2, "?"))))
            s = counts.setdefault(key, [0, 0, 0])
            s[0], s[1], s[2] = s[0] + offered, s[1] + passed, s[2] + contacts
        for p in man["class_pairs"]:
            tag = "-".join(p)
            s = counts.get(tag, [0, 0, 0])
            c["class_pairs"][tag] = {
                "saved_by_removing_us": bootstrap(
                    [us(r) - us(w) for r, w in zip(t["remap"], t[f"without-{tag}"])]),
                "alone_us": bootstrap([us(o) - us(z) for o, z in zip(t[f"only-{tag}"], t["none"])]),
                "offered_per_position": s[0] / n, "passed_per_position": s[1] / n,
                "contacts_per_position": s[2] / n,
            }
    text = json.dumps(out, indent=1, sort_keys=True) + "\n"
    if a.out:
        Path(a.out).write_text(text)
    print(text)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("corpus")
    c.add_argument("--robot", required=True, choices=("panda", "fr3"))
    c.add_argument("--scene", required=True, choices=("bare", "world-table", "body-table"))
    c.add_argument("--out", required=True)
    k = sub.add_parser("masks")
    k.add_argument("--model", required=True)
    k.add_argument("--out", required=True)
    k.add_argument("--set", action="append", required=True, metavar="PREFIX=CT,CA")
    v = sub.add_parser("variants")
    v.add_argument("--model", required=True)
    v.add_argument("--out", required=True)
    v.add_argument("--class", dest="cls", action="append", required=True, metavar="NAME=PREFIX")
    r = sub.add_parser("run")
    r.add_argument("--binary", required=True)
    r.add_argument("--corpus", required=True)
    r.add_argument("--variants", required=True)
    r.add_argument("--rounds", type=int, required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--build", default="P")
    r.add_argument("--cpu", type=int, default=2)
    r.add_argument("--warmup", type=int, default=3)
    r.add_argument("--reps", type=int, default=10)
    z = sub.add_parser("analyze")
    z.add_argument("json")
    z.add_argument("--out")
    a = ap.parse_args()
    commands = {"corpus": corpus, "masks": masks, "variants": variants, "run": run,
                "analyze": analyze}
    commands[a.cmd](a)


if __name__ == "__main__":
    main()
