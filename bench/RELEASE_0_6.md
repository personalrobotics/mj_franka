# 0.6.0 qualification on siddh (#158)

0.6.0 is the MuJoCo 4.2.0 release. Its rollout gates G1–G3 ran against the 4.2.0 baseline
`20261229T061617Z-i105-baseline-42` ([RELEASE_0_5.md](RELEASE_0_5.md#re-frozen-on-mujoco-420-158-step-1-declared-2026-12-29-before-running)),
with #105's units, statistics, limits and controls unchanged. The real-time qualification is
[docs/releasing.md](../docs/releasing.md#real-time-qualification)'s.

## The scripts

The committed gate jobs, `siddh-rollout-candidate.sh` and `siddh-g3-memory.sh`, are written for the
3.14.0 baseline, so the 0.6 runs used adapted copies. They are committed here byte for byte as they
ran, so their sha256 values equal the ones the run logs record:

| Script | Adapted from | sha256 |
|---|---|---|
| `siddh-rollout-candidate-42.sh` | `siddh-rollout-candidate.sh` | `f610526e…837a9b` |
| `siddh-g3-memory-42.sh` | `siddh-g3-memory.sh` | `4298b325…36d` |
| `siddh-qualify-0-6.sh` | (the chain that ran them) | `d2681071…286f` |

Each script's header lists its changes, and each run's log repeats that header before timing. In
short:
- they use the 4.2.0 baseline's venvs and paths, with mujoco 4.2.0 and numpy 2.5.5, and its 30-pair
  rule;
- the candidate side uses its own instrument, #225's port off the 0.4 result forms. The frozen
  instrument no longer builds against 0.6 (10 errors, such as `ImpedanceResult`), and the baseline
  side stays the frozen binaries;
- the candidate venv pins the baseline wheel venv's packages except mj-franka itself.

The chain names the rc1 candidate's commit and wheel; a later release passes its own.

## Results (2027-01-01)

On the 0.6.0rc1 candidate: commit 88a5ff8, and the manylinux cp312 wheel from release run
52991394445 (sha256 `d6f7bff8…10f2`, equal to its `report-inspect`). The host was quiet, and each
run held the shared timing lock.

| Gate | Run | Result |
|---|---|---|
| G1, native time (28 units) | `20270101T010457Z-i105-rc1` | **passes**: every output equal; median ratios 0.991–1.012; largest upper bound 1.037 |
| G2, Python overhead (12 units) | same | **passes**: d −0.073 to −0.056; every upper bound at most −0.045 |
| G3, alloc | same | **passes** (ctest `alloc`) |
| G3, peak-RSS memory per worker (reported) | same | fails on `pool-free:fr3`, 1.148 against 1.10; the other 11 are 0.188–1.097 |
| G3 amended, byte count (12 units) | `20270101T015759Z-g3-memory` | **passes**: every ratio 1.0000; controls valid |

- **The peak-RSS figure.** It fails on the same unit, and for the same reason, as 0.5's original G3
  ([RELEASE_0_5.md](RELEASE_0_5.md), "G3 fails"): peak resident memory cannot resolve Pool's memory
  per worker. The amended byte count is the gate, as it was for 0.5.
- **The amended G3's controls:**
  - an identical build is within −2.1 to +1.1 B per worker, against a 64 B tolerance;
  - a planted +15% fails all 12 units;
  - a planted +5% passes all 12.
- **Stored results:** [release_0_6_gates.json](../results/release_0_6_gates.json) and
  [release_0_6_g3_memory.json](../results/release_0_6_g3_memory.json).
- **The smoke runs are not results:** `20261231T191617Z-i105-rc1-smoke` (exit 1: the mj-franka pin
  conflict the header describes), `20270101T005945Z-i105-rc1-smoke2` and
  `20270101T010159Z-g3-memory`.

**Real time.** Run `20261231T191416Z-mpc-realtime`, by `siddh-mpc-realtime-job.sh` unchanged, on
the same wheel, exited 0 with 0 failed checks:
- `gil.max_gap_ms` 1.028 (limit ≤ 50);
- `gil.switches_inside` 2 (limit ≥ 1);
- `late.on_time` true (required).

The maintainer released 0.6.0 on this pass without rerunning it on the final wheel. That wheel's
commit differs from the candidate's only in `version` (#229).
