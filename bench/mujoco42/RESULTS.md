# MuJoCo 3.14.0 against 4.2.0 on siddh: results (#154)

The protocol in `PROTOCOL.md` was frozen before any timing comparison. This file reports the
gated run against it, without editing it. Machine-readable data: `results/mujoco42_siddh.json`.

- **Run:** `20261224T020734Z-i154` on siddh, `EXIT=0`. T1 ran 02:12–03:03 UTC and T2 03:03–03:27,
  40 paired AB/BA rounds each, on CPUs 0–15. Each process ran 3 warmups and 10 repetitions;
  statistics are process medians with a 10,000-resample bootstrap (seed 0).
- **Builds:** A = `ae6bb01` with MuJoCo 3.14.0; B = `5fe4eb5` with 4.2.0. The study ran at
  `ecd15d7`, and `port.patch` (sha256 `99aa729a…`) matched B's diff.
- **Speedup** = time(3.14.0) / time(4.2.0): above 1 means 4.2.0 is faster.

## Answer

| | Result |
|---|---|
| Primary native workloads | median 1.335; range 1.197 to 1.464 over 16 units |
| Guidance band | **consider for 0.5** (1.20 to 1.40) |
| #105's scenes, both robots, free and contact | T1–T4 hold. Same stops, contacts and channels; differences are round-off (≤ 2.4e-15 rad) |
| Sphere MPC, both robots | T6 holds. Same winner in all 54 and 62 decisions, same goal tick |
| Push-T | T5 fails, as predicted (P6). Edge-end T poses differ by up to 36.8 px. The open-loop plan meets all 3 T goals under 3.14 (reproducing the plan to 1.5e-5 px) and none under 4.2, where the reflex trips at tick 761 |
| Within each engine | every repeat, batch, continuation and prefix check passes bitwise in both |
| Cause of the Push-T divergence | two MuJoCo collision fixes for cylinder against box (3.16.0, and 4.0.1's `409f981ab`). 4.2 agrees with the exact geometry; 3.14 does not |

**Recommendation: adopt 4.2 as a separate migration right after 0.5, not inside 0.5.**
- **Why it is worth doing.** The speedup is real and broad: 1.27–1.46× on every native rollout
  workload, with tight intervals. Porting the source is trivial: two files, no source changes.
- **Why not inside 0.5.**
  - 0.5's acceptance gates are measured against #105's frozen 3.14 baseline.
  - The upgrade invalidates every golden reference and the C++ suite's assembly MJB.
  - It needs a shared pin with the planning stack, which is on 4.0.1: sscbirrt and ssrobot would release
    again on 4.2. It also needs a full re-plan of mj_pusht's committed plans.
  - None of that is engine risk, but doing it mid-release would move the release's own yardstick.
- **If 0.5's schedule can absorb the reference work**, the band permits doing it inside 0.5.
  The fidelity evidence does not block it either: mj_franka's own scenes agree within every
  tolerance, and Push-T's change is a correctness fix.

## Timings: native (T1)

Process medians over 40 pairs, in ms per unit (one repetition).

| Unit | 3.14.0 | 4.2.0 | Speedup [95% CI] | Steps (or operations) |
|---|---|---|---|---|
| `pool-free:panda:1` | 166.55 | 121.86 | 1.367 [1.366, 1.370] | 32000 |
| `pool-free:panda:16` | 12.72 | 10.01 | 1.266 [1.260, 1.276] | 32000 |
| `pool-free:fr3:1` | 189.80 | 139.31 | 1.362 [1.357, 1.368] | 32000 |
| `pool-free:fr3:16` | 14.20 | 10.82 | 1.314 [1.307, 1.320] | 32000 |
| `pool-contact:panda:1` | 159.08 | 114.58 | 1.388 [1.386, 1.393] | 28120 |
| `pool-contact:panda:16` | 13.65 | 10.44 | 1.306 [1.294, 1.324] | 28120 |
| `pool-contact:fr3:1` | 178.29 | 132.17 | 1.353 [1.346, 1.360] | 27923 |
| `pool-contact:fr3:16` | 15.11 | 11.46 | 1.321 [1.311, 1.344] | 27923 |
| `impedance-free:panda:1` | 174.69 | 131.54 | 1.330 [1.325, 1.332] | 32000 |
| `impedance-free:panda:16` | 13.08 | 9.99 | 1.304 [1.300, 1.318] | 32000 |
| `impedance-free:fr3:1` | 196.61 | 149.05 | 1.320 [1.315, 1.325] | 32000 |
| `impedance-free:fr3:16` | 14.60 | 11.43 | 1.280 [1.273, 1.296] | 32000 |
| `impedance-contact:panda:1` | 167.45 | 124.06 | 1.350 [1.347, 1.356] | 28162 |
| `impedance-contact:panda:16` | 14.05 | 10.35 | 1.359 [1.345, 1.379] | 28162 |
| `impedance-contact:fr3:1` | 186.82 | 139.85 | 1.337 [1.330, 1.340] | 28188 |
| `impedance-contact:fr3:16` | 15.58 | 11.94 | 1.310 [1.298, 1.316] | 28188 |
| `impedance-free-trace:panda:1` | 180.20 | 137.70 | 1.312 [1.308, 1.317] | 32000 |
| `impedance-free-trace:panda:16` | 13.53 | 10.43 | 1.296 [1.290, 1.305] | 32000 |
| `impedance-free-trace:fr3:1` | 202.90 | 154.73 | 1.311 [1.310, 1.313] | 32000 |
| `impedance-free-trace:fr3:16` | 15.05 | 11.92 | 1.262 [1.258, 1.273] | 32000 |
| `impedance-contact-trace:panda:1` | 172.73 | 129.56 | 1.332 [1.328, 1.337] | 28162 |
| `impedance-contact-trace:panda:16` | 14.50 | 10.75 | 1.349 [1.339, 1.356] | 28162 |
| `impedance-contact-trace:fr3:1` | 191.92 | 145.38 | 1.321 [1.317, 1.324] | 28188 |
| `impedance-contact-trace:fr3:16` | 16.04 | 12.36 | 1.299 [1.296, 1.313] | 28188 |
| `sphere-mpc:panda:1` | 316.36 | 237.24 | 1.334 [1.331, 1.336] | 46470 |
| `sphere-mpc:panda:16` | 28.98 | 22.05 | 1.308 [1.290, 1.328] | 46470 |
| `sphere-mpc:fr3:1` | 339.67 | 252.07 | 1.348 [1.346, 1.351] | 44411 |
| `sphere-mpc:fr3:16` | 30.96 | 23.18 | 1.329 [1.317, 1.339] | 44411 |
| `pusht-free:panda:1` | 30.88 | 25.83 | 1.197 [1.191, 1.200] | 3300 |
| `pusht-free:panda:16` | 3.78 | 3.07 | 1.216 [1.192, 1.256] | 3300 |
| `pusht-contact:panda:1` | 46.73 | 33.11 | 1.412 [1.409, 1.416] | 2640 |
| `pusht-contact:panda:16` | 7.85 | 5.39 | 1.464 [1.442, 1.484] | 2640 |
| `capture-joint:panda:1` | 0.093 | 0.107 | 0.869 [0.859, 0.880] | 1000 captures |
| `capture-torque:panda:1` | 0.097 | 0.111 | 0.869 [0.863, 0.873] | 1000 captures |
| `restore-joint:panda:1` | 6.00 | 4.62 | 1.300 [1.289, 1.304] | 1000 restores |
| `restore-torque:panda:1` | 5.99 | 4.62 | 1.288 [1.279, 1.304] | 1000 restores |

One repetition of a capture or restore unit is 1000 operations (`kCaptures` in `rollout_bench.cpp`; `items` = 1000 in every record). Per operation:

| | 3.14.0 | 4.2.0 | Difference |
|---|---|---|---|
| Capture, joint | 93.1 ns | 107.1 ns | +14.0 ns |
| Capture, torque | 97.0 ns | 111.3 ns | +14.2 ns |
| Restore, joint | 6.00 µs | 4.62 µs | −1.38 µs |
| Restore, torque | 5.99 µs | 4.62 µs | −1.37 µs |

Every unit ran the same steps and the same early exits in both engines (fixed work). Each unit
gave one output digest across its 40 pairs in each engine. Throughput examples:
- `pool-contact:panda:1`: 177k steps/s under 3.14 and 245k under 4.2;
- `sphere-mpc:panda:16`: 1.60M and 2.11M;
- `pusht-contact:panda:16`: 336k and 489k.

## Timings: Python (T2)

Panda units, in ms per unit.

| Unit | 3.14.0 | 4.2.0 | Speedup [95% CI] | Python / native speedup |
|---|---|---|---|---|
| `pool-free:panda:1` | 182.91 | 145.14 | 1.260 [1.255, 1.264] | 0.922 |
| `pool-free:panda:16` | 13.73 | 11.37 | 1.214 [1.198, 1.226] | 0.960 |
| `pool-contact:panda:1` | 172.51 | 135.01 | 1.278 [1.276, 1.280] | 0.920 |
| `pool-contact:panda:16` | 14.66 | 11.84 | 1.245 [1.228, 1.252] | 0.954 |
| `impedance-free:panda:1` | 191.47 | 155.01 | 1.236 [1.232, 1.239] | 0.930 |
| `impedance-free:panda:16` | 15.54 | 13.07 | 1.187 [1.180, 1.200] | 0.910 |
| `impedance-contact:panda:1` | 180.72 | 144.62 | 1.249 [1.247, 1.252] | 0.926 |
| `impedance-contact:panda:16` | 16.33 | 13.49 | 1.216 [1.204, 1.223] | 0.895 |
| `impedance-free-trace:panda:1` | 198.39 | 161.01 | 1.233 [1.230, 1.236] | 0.939 |
| `impedance-free-trace:panda:16` | 16.54 | 14.20 | 1.163 [1.158, 1.170] | 0.897 |
| `impedance-contact-trace:panda:1` | 186.50 | 150.47 | 1.240 [1.237, 1.244] | 0.931 |
| `impedance-contact-trace:panda:16` | 17.18 | 14.46 | 1.184 [1.176, 1.199] | 0.878 |

The Python speedups are smaller than the native ones, by 4–12%. The time Python adds on top of
the native unit grows under 4.2. In `pool-free:panda:1`, for example, it goes from 16.4 ms
(182.9 − 166.6) to 23.3 ms (145.1 − 121.9). This study does not localize that cost.

## Predictions

| | Prediction | Outcome |
|---|---|---|
| P1 | Primary native units 1.15–1.45, with contact ≥ free | **Mostly holds.** 15 of 16 lie in range. `pusht-contact:panda:16` is above it, at 1.464 [1.442, 1.484]. Contact ≥ free everywhere except `pool:fr3:1`: 1.353 against 1.362, with overlapping intervals |
| P2 | Capture within 3% of 1.0; restore 1.05–1.30 | **Capture fails:** 0.869, i.e. 4.2 is slower by about 14 ns per capture (93 → 107 ns). Restore holds: 1.288 and 1.300 |
| P3 | Python within 3% of native | **Fails:** Python/native is 0.878 to 0.960 |
| P4 | Traces and workers change the speedup by ≤ 5% | Traces hold (−0.6% to −1.4%). **Workers fail** for `pool-free:panda` (−7.4%) and `pool-contact:panda` (−6.0%); the other units are within 5% |
| P5 | #105's scenes pass T1–T4 | **Holds** |
| P6 | Push-T fails T5 | **Holds** (it fails) |
| P7 | Sphere MPC holds T6 | **Holds** |

## Fidelity

### Within each engine

All within-engine checks pass bitwise in both engines:
- repeat (8 cases);
- pool_batch (4 scenes × {1, 16} workers × {forward, reversed});
- continuation (impedance and controller checkpoints, both robots);
- prefix (both robots).

### #105's scenes (T1–T4)

32 candidates each in 8 sets: {ImpedancePool, Controller} × {Panda, FR3} × {free, contact}.

| | Result |
|---|---|
| T1, stops | Every candidate has the same stop, tick or period, and channel. ImpedancePool contact: 10 Panda and 11 FR3 reflex stops, on the same period, all on channel 7 |
| T2, contact | The same candidates touch, at the same first period. No tick has a different contact count |
| T3, free motion | Largest joint difference 2.4e-15 rad and end-effector difference 9.6e-16 m, against 1e-6 |
| T4, contact | End-effector end difference ≤ 3.5e-16 m; peak reflex use agrees within 1.5e-12 (relative) |
| Gripper | Finger joints differ by at most 2e-18 m. The fingers end at the same width in both engines (0.006664 m when grasping in the FR3 contact scene; −3.2e-6 m closed elsewhere) |

### Sphere MPC (T6)

| Robot | Decisions | Winners | Goal tick | Decision 1 |
|---|---|---|---|---|
| Panda | 54 | identical in every decision | 8717 in both | same 15 behaviours and statuses; reflex periods equal |
| FR3 | 62 | identical in every decision | 9583 in both | same 15 behaviours and statuses; reflex periods equal |

Candidate scores differ by at most 2.4e-6 (relative, Panda) and 2.4e-10 (FR3). The executed
trajectory is bitwise equal to its log in each engine.

### Push-T (T5; mj_pusht's Linux `swap_three` corpus, 58 edges)

| | 3.14 against 4.2 | Tolerance |
|---|---|---|
| Edge kinds | 10 free, 8 contact, 40 mixed | |
| Same stop | 58 of 58 | all |
| Edge-end T pose | 50 of 58 within 1 px and 1°; at worst 36.8 px and 13.5° | all |
| Edge-end tool | at worst 3.5 px | 1 px |
| Free edges | equal to 6e-14 px | |
| Per-step tool–T contact agreement | 26 edges ≥ 99%; at worst 21.8% | ≥ 99% |
| Peak tool force within 10% | 40 of 58 | all |
| Arm contact with the scene | none in either engine | |
| Open-loop plan, pose goals | A `[T, T, T]`; B `[F, F, F]` (corrected; see below) | same |
| Open-loop plan, stop | A runs all 1914 ticks; B's reflex stops it at tick 761 (load 1.03× threshold) | |

The first divergence was localized before timing (`diverge.py`, `collision_probe.py`):
- **Corpus and mechanism.** The corpus states are shared, so every edge starts identically. The
  edges part at the first tool–T contact step.
- **Probe.** At identical positions, collision detection alone gives different tool–box contacts.
  We compared each engine's contacts with the exact disk-against-rectangle normal, since both
  axes are vertical.
- **Bisection over MuJoCo releases** finds two fixes:

| Case | 3.14.0 | Fixed in | After the fix |
|---|---|---|---|
| Linux edge 35, step 1 (the worst edge): the tool's bottom edge on a box corner | reversed normal, 178.5° from exact | between 3.15.0 and 3.16.0 (no changelog entry) | 1.0–1.5° |
| Mac edge 9, step 243: the tool's side on a box corner | 2 contacts, 49.4° off | 4.0.1, commit `409f981ab` ("single-shot multicontact for cylinder edge collisions", #3748, #3752); 4.0.0 is still off at 7× shallower depth | 1 contact, 0.3° |

**Why the plan stops under 4.2** (`plan_stop_probe.py`, run after the timing stages). At tick 761
the diverged Ts have been pushed into each other: T–T contacts carry 3–10 N, and the tool presses
about 18 N on the jammed T. The flange load exceeds the reflex threshold (1.03×). Under 3.14 the
same tick carries only sub-newton contacts.

This is a consequence of the corrected contacts: mj_pusht's plans were searched under 3.14's
contacts, which were wrong. It is not a defect of 4.2.

### The standalone checks and examples, in both engines (`screen.sh`, `screen_compare.py`)

- **Exit codes.** Every check passes in both engines except two in B. `test_motion.py` and
  `test_cartesian.py` fail only on their version-pinned references ("pinned with mujoco 3.14.0").
  Every behavioural check in them passes.
- **Digests.** Trace and model digests differ in both engines' reports wherever they hash floats,
  as expected.
- **Behavioural differences**, with digests and round-off excluded:

| Check | 3.14 | 4.2 | Reading |
|---|---|---|---|
| `test_self_collision` into (Panda) | contact `link1-right_finger` at tick 176, reflex at tick 176, substep 3; normal forces [137.3, 399.4] N | same contact, tick and reflex; forces [399.4, 137.3] N | the two contact points are reported in the other order |
| `test_self_collision` into (FR3) | tick 175, reflex at substep 10; forces [436.2, 0.0] N; wrench estimate 698.0 N | same tick and reflex; forces [0.0, 439.6] N; 691.2 N | the force moves to the other contact point; the load is within 1% |
| `test_self_collision`, every other case (clear, starts, gripper, tool, batch, through, limits, identity) | PASS | PASS, same ticks and stops | — |
| `test_models` FR3 flange visual press | 58 ticks, 2 box contacts | 58 ticks, 1 box contact | the 4.0.1 cylinder-against-box multicontact fix again. Same duration and outcome |
| `test_fci_stiffness_frame` Panda T | published contact flags first at period 10523 (in K's axes 10553) | 10507 (10569) | ±16 periods, within the test's own check. Same reflex, 11769 periods in both |
| `test_torque_step` d5 and reflex | largest difference from the frozen reference 9.72e-10 N m, period 11373 | 9.28e-10 N m, period 11447 | the reference comparison passes in both. Reflex at 73.167 s in both |

Every other numeric difference is round-off: the largest absolute differences are at most
2.2e-4 in `payload` and 1.8e-6 in sphere scores. The large relative differences are between
values near 1e-15.

### Compiled models (audit)

The physics values compiled from identical sources are equal. The differences are:
- convex-hull polygon data (`mesh_poly*`) is reordered;
- `bvh_aabb` differs by at most 9.5e-7;
- `geom_solmix` is removed; every value in A was 1, which equals 4.x's default
  `opt.solmix = average`;
- `opt.fricmix = max` equals 3.14's rule;
- the flex and plasticity fields are added or removed (none of these models has a flex);
- the arena is smaller under 4.2.

## Migration effort

**Source:** none. The port (`mujoco-4.2-port`, `5fe4eb5`, `port.patch`) touches two files:
- `cmake/mujoco.cmake`: the engine pin.
- `pyproject.toml`:
  - `mujoco==4.2.0`;
  - `requires-python >= 3.11` (MuJoCo 4 has no Python 3.10 wheels);
  - the 3.10 classifier and cibuildwheel's cp310 removed.

The library, bindings, tests and examples compile against 4.2's headers with no warnings under
Apple clang 21. On siddh (g++ 13.3) the native benches build with 0 warnings, and the wheel
build's log shows none.

**Packaging:** PyPI `mujoco==4.2.0` is a meta-package over `mujoco-core` and `mujoco-studio`.
- `mujoco-core` installs `libmujoco.so.4.2.0` and `include/` where 3.14's wheel did. It also
  installs `libmujoco_filament`, which the `libmujoco.*` globs do not match.
- `mujoco-4.2.0.dist-info` exists, so `cmake/mujoco.cmake`'s discovery works unchanged.

**Release work this study did not do** (left out on purpose: no release pin or golden reference
changes):
- `tests/inspect_dist.py`'s `REQUIRES` (`mujoco==3.14.0`);
- `.github/workflows/release.yml`'s 3.10 matrix entries;
- the `MUJOCO` pins in `tools/make_panda_model.py` and `tools/make_fr3_model.py`;
- README and docs, which say "MuJoCo 3.14.0";
- re-recording every version-pinned golden reference (`test_motion`, `test_cartesian` and the
  others that hash traces);
- the C++ ctest suite's `reference/out/siddh/scene/assembly.mjb`: it is exported by mj_assembly
  pinned to 3.14, so it must be re-exported under 4.2;
- #105's frozen baseline: a 0.5 gate run against it on 4.2 would compare engines, not candidates.
  The baseline would have to be re-frozen on 4.2.

## Downstream implications

**mj_pusht:**
- pins `mujoco==3.14.0` and requires Python 3.14.
- `planar/build.py` links the wheel's libmujoco, and its glob still finds 4.2's.
- Every committed plan and CI fixture would have to be re-planned and re-recorded under 4.2.
  Contacts change at the first tool–T contact, and the model hash changes.
- The plans' outcomes change: in `swap_three`, open loop, all three goals are met under 3.14 and none
  under 4.2, where the reflex trips. Under 4.2 the planner would be searching against correct
  cylinder–box contacts.
- Its native Push-T edges speed up 1.20–1.46×.

**ssrobot and sscbirrt** (corrected 2026-12-24; the run reported mj_pusht's locked ssrobot):
- **Pins.** ssrobot's releases (0.1.2, 0.1.3) and `main` already pin `mujoco==4.0.1` and
  `sscbirrt[mujoco]==4.0.0`, following robot-code#205 (ssrobot#254, sscbirrt#290).
  `mujoco==3.14.0` with `sscbirrt[mujoco]==3.16.0` is the ssrobot commit mj_pusht locks
  (`9c78eae`), which mj_pusht keeps only because mj_franka pins 3.14.
- **Exact pin.** sscbirrt's native adapter refuses any MuJoCo but its own, and mj_pusht installs
  mj_franka and `ssrobot[mujoco]` in one environment, so the two families must share one pin.
- **What that means for 4.2.** Moving to 4.2 means:
  - mj_franka, mj_assembly and mj_pusht move from 3.14 to 4.2;
  - sscbirrt, then ssrobot and the rest of the 4.0.1 stack, move from 4.0.1 to 4.2.
- `compile_world` attaches the scene spec with an empty prefix, and 4.2 warns that "Attaching a
  spec with an empty prefix may prevent the model from being saved correctly". Compiling still
  works, and `build_pusht.py` reproduces it in both engines. Saving such a model to XML should
  be checked before release.

## Remaining qualification before adoption

1. **Re-record the golden references under 4.2**, then re-run the full ctest and pytest suites
   with the 4.2 assembly MJB.
2. **Re-freeze #105's baseline on 4.2**, if 0.5's gates must run on 4.2.
3. **Re-plan mj_pusht's committed plans** and confirm the Push-T results under 4.2: solved count
   and plan quality.
4. **Release sscbirrt and ssrobot on 4.2** (they are on 4.0.1), and check the empty-prefix save.
5. **Optional:** localize the extra Python-side cost under 4.2 (P3). It is 7 ms on
   `pool-free:panda:1`.

## Disclosures

- **Seen before the freeze:** the Mac smoke run, as listed in PROTOCOL.md.
- **The `rsync` during T1.** An `rsync` copying the smoke's screen outputs from siddh overlapped
  roughly the first 1–2 minutes of T1, i.e. pair 0. Pair 0's per-unit speedups deviate from their
  unit medians by a median 1.2%, against 0.8% for later pairs. The largest deviation is in
  `capture-joint` (13%), a 0.1 ms unit (1000 captures of about 93 ns) that also deviates 9% in pair 2. The medians over 40 pairs
  are not sensitive to one pair.
- **Other work on the host during setup.** Another session's smoke run (`mjf-g3-smoke`) and a
  `rollout_memory` process ran on other CPUs during the setup stages. The quiet gate found no
  benchmark process at the start of T1 or of T2.
- **Work on CPUs 24–31.** The divergence localization ran there before T1, and the plan-stop
  probe ran there after T2 had finished.
- **The CPU governor** was `powersave` for both arms; the pairing controls for it.
- **Job hash:** the job's `sha256sum` of its own copy failed (a relative path after `cd`). The
  study commit, the `port.patch` hash and every binary hash are logged.
- **Post-run analysis tools,** written after the run and not part of the frozen protocol:
  `score.py` (scores P1–P7 and T1–T6 from the run's outputs), `plan_stop_probe.py` and
  `screen_compare.py`. No threshold was set after seeing the data.
- **Correction, 2026-12-24, after the run: the open-loop plan verdict.** The run's `fidelity.json` reported
  A `[F, T, T]`. That came from `fidelity_compare.py`'s goal test, which used a Euclidean distance
  (≤ 20 px). mj_pusht's planner instead tests each axis separately (|dx|, |dy| < 20 px, |dyaw| < 0.349 rad;
  `tests/check_plan.py` `verdicts`). T0 ends at (+17.8, −11.9) px from its goal: inside the
  per-axis box, but 21.4 px away in Euclidean distance. The plan, the controller
  configuration and the harness's dynamics were all correct:
  - `plan_vs_harness.py` shows the harness's 3.14 replay equals the plan's own rows within
    1.5258e-05 px at every one of 1914 ticks. That is the same maximum mj_pusht's `check_plan.py` reports.
  - `check_plan.py` on siddh (run `20261224T035654Z-i154-checkplan`, rc 0) is bitwise in
    float32 and meets the goal at action 57 and after the 50-tick hold.
  `fidelity_compare.py` now uses the planner's test. Re-scoring the run's stored outputs
  (run `20261224T035749Z-i154-verdict`) changes only `pusht_plan.pose_goal`, to A `[T, T, T]`
  and B `[F, F, F]`; every other field is equal. T5 still fails. An earlier re-score,
  `20261224T035716Z-i154-verdict`, ran the unfixed script by mistake and reproduced the original
  output exactly; it is kept as a control.
  - Under 4.2 the replay departs from the plan by more than 1e-3 px from tick 90, by up to 7.0 px
    before the stop.
  - At the stop (tick 761) the Ts are mid-plan, so B's verdict there says nothing about a
    completed plan.
