# External Cartesian impedance (#29)

**Kind of evidence: client-computed external torque, simulation reference. Physical evidence:
none (#7).** This is not the robot's internal Cartesian impedance controller, which `Motion`
and `CartesianMotion` model separately ([motion.md](motion.md#under-the-internal-cartesian-impedance-controller), #96).

The package ships an **external Cartesian impedance controller**: libfranka 0.9.2's
`examples/cartesian_impedance_control.cpp`, computed natively each 1 ms period from the arm's own
state, sending torques through [`TorqueControl`](torque.md) as the example sends them to a robot.
`ImpedancePool` runs batches of candidate target sequences from one checkpoint. This page
documents the controller first, then the reference experiments it is checked against.

On a robot, the same law runs as `CartesianImpedanceLaw` in a `TorqueSession` through libfranka's
torque control ([hardware.md](hardware.md#torque-laws-on-a-robot), #49). Both call one function
(`src/impedance_law.hpp`), and on #29's contact trace the session requests the native
controller's torque bitwise. No torque law has run on a robot yet.

## The controller

```python
import mujoco, numpy as np, mj_franka

model = mj_franka.models.load("panda")                       # 1 ms timestep
panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)

config = mj_franka.ImpedanceConfig()      # the example's gains; libfranka's filter and limiter on
control = mj_franka.CartesianImpedance(panda, config)
control.start(data)
target = control.forward(data.qpos[:7])   # O_T_EE_d, 4 x 4: hold where the arm is
row = control.step(data, target)          # one period; row.O_T_EE, row.tau_task, row.torque
```

- **The law.** Per period, on the state the period begins with:
  - `e = [p − p_d ; −R · vec(q⁻¹ ⊗ q_d)]` in the base frame O;
  - `τ = Jᵀ(−K e − D J dq) + coriolis`, with no nullspace term, as the example.

  The pose and Jacobian come from the robot model's kinematics (what `franka::Model` gives the
  example), the same as `CartesianMotion.forward`. Coriolis comes from `TorqueControl.coriolis`.
  The sum goes through `TorqueControl.step`: libfranka's filter and limiter, the torque limits,
  one physics step and the reflex ([torque.md](torque.md)).
- **Gains.** `ImpedanceConfig.stiffness` and `damping` are 6 × 6 in O. The default is the
  example's: 150 N/m, 10 N·m/rad, D = 2√K. `mj_franka.compliance_gains(translational,
  rotational, O_R_C)` returns K = R K_C Rᵀ and D = R 2√K_C Rᵀ for diagonal stiffness in a
  compliance frame C. `set_gains` changes them between periods; a checkpoint does not hold them.
- **End effector.** `F_T_NE` (the Franka Hand's by default) and `NE_T_EE`, as `CartesianConfig`.
- **A declared stop.** `stop_force` (N, off by default) ends the control after the first period
  whose estimated external force exceeds it. It is the caller's stop, not the robot's.
- **Open loop and checkpoints.** `run(data, targets)` steps through `n × 4 × 4` targets until the
  control ends. `capture` and `restore` are `TorqueControl`'s.
- **Batches.** `ImpedancePool(panda, config, workers)` runs one candidate per item from one
  checkpoint:

  ```python
  pool = mj_franka.ImpedancePool(panda, config, workers=8)
  batch = pool.rollout(control.capture(data), targets)   # targets: n x T x 4 x 4
  # optional: periods (n, int32), stiffness and damping (n x 6 x 6 each), trace=True
  ```

  Each item restores the checkpoint and computes its own feedback from its own state, period by
  period, so candidates that meet an obstacle at different times each respond to their own
  contact. `batch` is a `RolloutBatch` ([rollout.md](rollout.md)): each item's `status`,
  `periods` run and child checkpoint. With `trace=True`, `batch.trace` is `n × T × 25`, whose
  columns `pool.trace_columns` names: time, q (7), the end effector's position after the period
  (3), whether a contact touches the arm, and the reflex's load (13). `batch.valid` (`n × T`)
  marks the rows an item ran; rows past an item's end are NaN. An item's result does not depend on the worker that ran it or on the other items.
  The call releases the GIL.

## What has been checked

`tests/test_impedance_native.py` runs the native controller against the reference experiments
below (`tests/test_impedance_axis.py`, `tests/test_impedance_frame.py`), in the same process, with
libfranka's filter and limiter off as in the reference. Its docstring is the protocol, declared
before the first run (0b197f1).

**Run 1 (0b197f1, macOS arm64) stopped on a binding error before any closed-loop check:**
`ImpedanceStep.O_T_EE` could not be returned (`reference_internal policy cannot be applied`). The
gains and same-state checks had passed. The fix (returning the matrix by move) changes no
computation. **Run 2: every check passes, on macOS arm64 (bd5cbed) and Linux x86-64 (eb1f484,
which adds only the benchmark)**, MuJoCo 3.14.0; each platform's report repeats byte for byte.

| Check (declared) | macOS arm64 | Linux x86-64 |
|---|---|---|
| gains: `compliance_gains` equals the frame test's within 1e-9 | pass: 1.8e-15 | pass: 1.8e-15 |
| same state (d5, c90, o45): the native law on every period's state of the reference run, within 1e-9 N·m | pass: 1.4e-13, 2.4e-13, 2.4e-13 N·m | pass: 1.5e-13, 2.3e-13, 2.4e-13 N·m |
| closed loop (d1, d2, d5, d10, k300, c0, c90, o45): same periods; plate force within 1e-6 N; z − z_d within 1e-9 m; o45's slide within 1e-9 m | pass: largest 3.3e-10 N, 5.3e-14 m; slide 1.8e-14 m | pass: largest 4.1e-10 N, 5.5e-14 m; slide 8.4e-15 m |
| closed loop, reflex: same period, same channel | pass: 73.167 s, F_z | pass: 73.167 s, F_z |
| batch from a contact checkpoint (d5, 4 s into the hold): 8 continuations, each equal to a standalone run bitwise (every period's time, joints, end effector, load; status; child) | pass, all 8 | pass, all 8 |
| batch on 1 worker and on 4: bitwise the same | pass | pass |
| predicted outcomes: 15 cm deeper ends in the reflex; 6 cm up leaves contact; the other 6 run 3000 periods in contact | pass: reflex after 536 periods | pass: reflex after 536 periods |
| prefix: the selected item (3 cm along +x, in contact throughout) for 500 periods, standalone, equals the batch's rows and the child of a 500-period batch, bitwise | pass | pass |

## Cost

`bench/impedance_bench.cpp` times one batch of 32 candidates of 1000 periods (1 s), from the
home keyframe, with the default configuration and tracing off: the end effector's target moves
0.30 m along +x with lateral offsets from −0.30 to +0.30 m. It runs two scenes: free space, and a
5 cm sphere 20 cm ahead, which 10 candidates hit (each ends in the reflex) and 22 clear. The
baseline is `Pool` joint-target rollouts of each candidate's own path (its joints every 10 ms),
which run the same physics steps through the joint impedance controller.

siddh (Linux x86-64, 64 cores), eb1f484, one process, CPUs 0–15, 30 repetitions after 3
warm-ups (`runs/20261210T200711Z-native-impedance`). Load average 1.8 at the start, left over from
the build that preceded it. Median and p95:

| Scene | Workers | Impedance batch (ms) | ns per step | Joint batch (ms) | ns per step | Ratio (median ns per step) |
|---|---|---|---|---|---|---|
| free | 1 | 175.5, 175.9 | 5484, 5498 | 170.8, 171.1 | 5338, 5348 | 1.03 |
| free | 16 | 13.1, 14.3 | 411, 446 | 12.6, 13.0 | 395, 408 | 1.04 |
| sphere | 1 | 176.5, 177.1 | 6266, 6289 | 159.7, 159.9 | 5679, 5688 | 1.10 |
| sphere | 16 | 14.3, 15.3 | 508, 544 | 13.9, 14.8 | 493, 528 | 1.03 |

The controller adds 3–10% to a physics step; the step itself (MuJoCo, and the contacts against
the sphere) is most of the cost. A batch of 32 one-second candidates takes about 14 ms on 16
workers. Steps are counted as run, so candidates that stop early count only their own steps.
Timing results belong to the host that measured them.

## The reference: one axis against a surface

The question: when the tool meets a surface before reaching its target, does an external
Cartesian impedance controller produce the expected relationship between displacement and contact
force? `tests/test_impedance_axis.py` answers it for one translational axis. Its docstring is the
protocol, with the cases, predictions, tolerances and scoring.

## Setup
- **Controller:** libfranka 0.9.2's `examples/cartesian_impedance_control.cpp`, ported operation
  for operation, with no nullspace term:
  - `e = [p − p_d ; −R · vec(q⁻¹ ⊗ q_d)]` in the base frame O;
  - `τ = Jᵀ(−K e − D J dq) + coriolis`.

  The gains are K = diag(600, 600, 150) N/m and 10 N·m/rad; D = 2√K, the example's formula.
- **Torque path:**
  - the Controller's embedding path, as is: its Coriolis feedforward, and its collision reflex at
    20 N, 20 N·m;
  - each arm servo's target is set so that its force equals the task torque;
  - every physics step, the applied servo force must match the task torque within 1e-9 N·m,
    with no clamp.
- **Frames:**
  - EE = F · `F_T_NE` (the Franka Hand's, exact) · `NE_T_EE` (30° about (1, 1, 1), then
    (2, −3, 5) cm). F is link7 plus 0.107 m;
  - the packaged `hand` body's quaternion is rounded to 7 digits. Through it the EE is off by
    3.2e-8, so the EE is built from link7.
  - **Wrench sign:** the reflex's wrench estimate is world-aligned at the `grasp` site, and is
    positive for the environment acting on the robot. libfranka's `O_F_ext_hat_K` is positive for
    the robot acting on the environment, so it is the negative.
- **Contact:**
  - a frictionless 1 cm sphere centred at the EE, against a plate whose top face is normal to +z;
  - the plate sits 3 cm below the sphere at home;
  - the packaged contact parameters.

## Results (protocol of record item 4, f450e23)

macOS arm64, MuJoCo 3.14.0. **All checks pass.** A repeat run gives a byte-identical report.
Linux x86-64 (siddh, main at 5928dcf, `runs/20261210T165814Z-impedance`): all checks pass, and
a repeat there is byte-identical too. The reports differ between the platforms only in
rounding-level terms, such as the window's 1e-14 m variation.
`python tests/test_impedance_axis.py report.json --trace trace.npz` reproduces it.

**Once the tool rests on the plate, the restoring force is K_z times the deflection.** Window:
the hold's final 500 samples. Δ is the commanded depth past the touching height, and the
deflection is the measured probe-to-target distance z − z_d.

| Case | Δ | Deflection | Predicted K_z·Δ | Measured F_z | Residual vs K_z·Δ | K_z·deflection | Residual vs K_z·deflection | Penetration |
|---|---|---|---|---|---|---|---|---|
| d1 | 10 mm | 9.99998 mm | 1.5 N | 1.499997 N | −3.0e-6 N | 1.499997 N | −1.0e-10 N | 2.0e-8 m |
| d2 | 20 mm | 19.99996 mm | 3 N | 2.999994 N | −6.0e-6 N | 2.999994 N | −2.2e-10 N | 4.0e-8 m |
| d5 | 50 mm | 49.99990 mm | 7.5 N | 7.499985 N | −1.5e-5 N | 7.499985 N | −5.7e-12 N | 1.0e-7 m |
| d10 | 100 mm | 99.99980 mm | 15 N | 14.99997 N | −3.0e-5 N | 14.99997 N | −1.4e-11 N | 2.0e-7 m |
| k300 (K_z 300) | 50 mm | 49.99980 mm | 15 N | 14.99994 N | −6.0e-5 N | 14.99994 N | −1.2e-11 N | 2.0e-7 m |

- **Slope** of F_z over Δ (d1–d10): 149.9997 N/m, against K_z = 150 (tolerance 1%). k300 / d5 =
  1.999996 (tolerance 1%).
- **Where the residual comes from.** The residual against commanded depth is exactly the plate's
  penetration times K_z, about 2e-7 N/mm of depth: the contact's static compliance. Against the
  measured deflection it is at most 2.2e-10 N. That is the controller's law at equilibrium, with
  the contact force passing through the end effector.
- **Settling across the window:** tool height 3.6e-14 to 8.9e-14 m peak to peak, normal force
  2.1e-7 to 2.7e-7 N peak to peak, speed at most 1.8e-11 m/s.
- **Frames:**
  - lateral contact force 0;
  - lateral pose error ≤ 5.4e-13 m and orientation error ≤ 1.3e-10 rad;
  - the reflex's wrench estimate equals the plate force within 8.9e-15 N;
  - the EE matches `CartesianMotion.forward` within 1.1e-15;
  - the packaged hand body is 3.2e-8 off, as recorded.
- **Torque path:** servo force against task torque within 2.3e-13 N·m, every step, never
  clamped.
- **Free space:** ends 3.6e-10 m from its target.

**First contact** (estimate 7 N, reported, not judged). The plate force never reached 20 N in
these cases.

| Case | First contact | Normal velocity just before | First-step F_z | Peak F_z, whole run | Peak reflex use |
|---|---|---|---|---|---|
| d1, d2, d5, d10 | 6.658 s | 1.986 mm/s | 6.734 N | 6.734, 6.734, 7.5, 15 N | 0.34, 0.34, 0.38, 0.75 |
| k300 | 6.614 s | 1.999 mm/s | 6.782 N | 15 N | 0.75 |

For d1 and d2 the peak force is the contact arrest, not the press: 6.7 N against static forces of
1.5 and 3 N.

**The reflex case,** reported apart from the equilibria. The quasistatic prediction was 20 N at
133.3 mm of deflection, 73.2 s from the trial's start. The trip:
- **when:** 73.167 s, 66.5 s after first contact; tripped by sustained load, not the impact;
- **target:** 133.334 mm past the touching height;
- **deflection:** 133.334 mm;
- **plate force:** 20.00006 N;
- **channels:** the only one over its threshold was the estimated wrench's F_z, at 20.00006 N
  against 20.

The estimate's moments at the trip, 0.40 and 0.60 N·m, are that force times the tool's 2 cm and
3 cm lateral offsets from the `grasp` site, where the estimate is computed.

## Compliance frame: two stiffnesses taking turns along the normal

`tests/test_impedance_frame.py`; its docstring is the protocol. Declared and committed before
the first run.

- **Fixed:** everything in the one-axis experiment: the controller, the torque path, the posture,
  the tool, the plate normal (+z), the approach-and-press protocol, the 20 N reflex, the
  tolerances and the scoring. Δ is 20 mm past the touching height in every case.
- **Varied:** only the compliance frame C. In C, `K_C = diag(600, 600, 150)` N/m and
  `D_C = 2√K_C` axis by axis. The controller uses `K = R K_C Rᵀ` and `D = R D_C Rᵀ` in O, where
  `R = O_R_C`.

| Case | R the controller uses | Stiffness along the normal | Predicted F_z |
|---|---|---|---|
| c0 | I: the soft axis z_C along the normal | 150 N/m | 3 N |
| c90 | R_y(90°), exact: the stiff axis x_C along the normal, the soft axis along +x | 600 N/m | 12 N |
| neg90 (negative control) | I, while the case is scored as c90: the rotation deliberately ignored | 150 N/m | scored against 12 N; must fail |

- **Predicted ratio:** F(c90) / F(c0) = 4, judged within 1%. The measured stiffnesses,
  F_z / (z − z_d), must give 4 within 1e-3.
- **Reflex margin:** both equilibria are below the 20 N threshold, and so is the first-contact
  force, about 7 N.
- **Scoring:** both cases are scored against the measured deflection, with the one-axis
  tolerances.
- **The negative control passes only if** its comparisons against 600 N/m fail, both the measured
  deflection one and the commanded depth one, and every other check passes. Its measured force
  over the prediction is reported; about 0.25 is expected.
- **Limitation:** for a diagonal `K_C`, a 90° rotation about y gives the same K whether it is
  +90° or −90°, and whether it is R or Rᵀ. This experiment cannot detect those errors. An angle
  that is not a multiple of 90° would.

### Results (a726c90)

**All checks pass** on macOS arm64 and on Linux x86-64 (siddh,
`runs/20261210T170059Z-impedance-frame`). A repeat is byte-identical on each. On siddh, the
one-axis experiment's report also stays byte-identical to main's after `run()` gained its case
and gains arguments. Window: the hold's final 500 samples.

| Case | Normal stiffness the controller uses | Deflection | Predicted F_z (K_n·Δ) | Measured F_z | Residual vs K_n·deflection | Measured stiffness F_z / deflection |
|---|---|---|---|---|---|---|
| c0 | 150 N/m | 19.99996 mm | 3 N | 2.999994 N | −2.2e-10 N | 150.0000 N/m |
| c90 | 600 N/m | 19.99984 mm | 12 N | 11.99990 N | −6.0e-10 N | 600.0000 N/m |

- **Ratios:** F(c90) / F(c0) = 3.99998, and the measured stiffnesses give 4.00000; predicted 4 in
  both.
- **Residual against commanded depth:** −6.0e-6 N in c0 and −9.6e-5 N in c90. In each case that
  is the plate's penetration (4.0e-8 m and 1.6e-7 m) times K_n.
- **Peak forces:** the first contact is 6.73 N in c0 and 6.88 N in c90. The peak over the run is
  6.73 N in c0 and 12.0 N in c90. No reflex; peak reflex use 0.34 and 0.60.
- **Frames:**
  - lateral force 0;
  - lateral pose error ≤ 9.3e-12 m, including along c90's soft axis (+x);
  - orientation error ≤ 3.2e-11 rad;
  - the wrench estimate equals the plate force within 5.3e-15 N.
- **Negative control (neg90):** the controller ignored the rotation, so it ran c0's gains. Its
  trajectory is c0's, bitwise. Scored against c90's 600 N/m, exactly the two declared comparisons
  failed, and every other check passed:

  ```text
  FAIL controller neg90: F_z 2.99999 N, K_z (z - z_d) 12 N
  FAIL contact neg90: F_z 2.99999 N vs K_z delta 12 N
  ```

  Measured over predicted is 0.25. The experiment therefore detects a compliance frame left
  unrotated. It cannot detect the ±90° or R/Rᵀ confusions declared above.

### The oblique frame: telling R from Rᵀ

Declared and committed after c90's results, before the oblique cases' first run. The c90
limitation is resolved by an angle that is not a multiple of 90°, R = R_y(+45°). For
`K_C = diag(600, 600, 150)`, the stiffness in O has
`K_xz = [[375, −225], [−225, 375]]` N/m. The frictionless plate pushes only along z, so the
static balance `K e = (0, 0, F_n)` gives, with δ the measured deflection z − z_d:

| Case | Controller's R | Predicted e_x | Predicted e_y | Predicted F_n | Passes if |
|---|---|---|---|---|---|
| o45 | R_y(+45°) | **+0.6 δ** (about +12 mm at 20 mm) | 0 | 240 δ (about 4.8 N) | every check passes |
| neg45T (negative control) | Rᵀ = R_y(−45°), scored as o45 | −0.6 δ actually | 0 | 240 δ, the same | exactly its lateral-displacement check fails |

- **Tolerances:**
  - the lateral check becomes |e_x − 0.6 δ| and |e_y| ≤ 1e-5 m, the same tolerance as before;
  - the controller check is F_n = 240 δ (1e-3 relative + 1e-3 N);
  - all other checks and tolerances are unchanged.
- **Analysis check:** the test first confirms numerically that R_y(45°) gives 240 N/m and
  (0.6, 0).
- **What the negative control shows:** the normal force alone cannot tell R from Rᵀ. The signed
  sideways slide on the plate can.

#### Results (a9a4072)

**All checks pass** on macOS arm64 and on Linux x86-64 (siddh,
`runs/20261210T174657Z-impedance-oblique`). A repeat is byte-identical on each. c0, c90 and neg90
are unchanged from a726c90, and the one-axis report from main's. Window: the hold's final 500
samples, with δ = 19.99994 mm in both oblique cases.

| Case | e_x measured | e_x predicted (0.6 δ) | Residual | e_y | F_n measured | 240 δ | Residual |
|---|---|---|---|---|---|---|---|
| o45 | +11.999962 mm | +11.999962 mm | −1.2e-10 m | 1.5e-11 m | 4.799985 N | 4.799985 N | 4.1e-8 N |
| neg45T (controller given Rᵀ) | **−11.999961 mm** | +11.999962 mm | **−0.024 m: fails** | −1.6e-11 m | 4.799985 N | 4.799985 N | 5.2e-8 N |

- **Every other check in both cases** passes:
  - lateral contact force 0;
  - orientation error ≤ 1.0e-8 rad;
  - the wrench estimate equals the plate force within 1.8e-15 N;
  - peak force 7.0 N in o45 and 7.3 N in neg45T, both at first contact;
  - no reflex.
- **The negative control** failed exactly its lateral-displacement check, as it must:

  ```text
  FAIL frame neg45T: lateral displacement [-1.19999610e-02 -1.61315959e-11], predicted [0.01199996 0.        ]
  ```

  The two normal forces agree to 1e-8 N. The signed slide is the only thing that tells R from Rᵀ,
  and the experiment now checks it.

## Protocol record
Amendments are made before the cases they affect are run, and are recorded here with the evidence
that prompted them. A failure under the current protocol is kept, not followed by another change.

1. **The end effector's construction** (at dc122aa, before any case ran).
   - The first run's frame check failed: the EE built through the `hand` body was 3.2e-8 from
     `CartesianMotion.forward`, against the declared 1e-12.
   - The cause is the scene: the hand body's rounded quaternion. #28's tests had already measured
     it at 2.5e-8.
   - The EE and the probe are now built from link7 by libfranka's exact chain. The tolerance is
     unchanged, and the hand body's deviation is reported in each case.
2. **The hold: 3 s → 9 s** (decided after the free-space case failed at dc122aa; no contact case
   had run).
   - Under the original protocol (a 1 s ramp, a 3 s hold, statics over the last 0.5 s), the free
     case failed its declared check:

     ```text
     FAIL controller free: ends 0.000121 m from the target
     ```
   - Diagnostic: the same free case, with the hold lengthened to 12 s, its checks recorded
     instead of raised.

     | t (s) | z − z_d (m) | max \|e_x\|, \|e_y\| (m) | max \|e_rot\| (rad) |
     |---|---|---|---|
     | 1 | 4.53e-03 | 1.07e-03 | 7.91e-03 |
     | 2 | −1.08e-03 | 8.63e-04 | 4.07e-03 |
     | 3 | 1.40e-04 | 9.72e-05 | 2.41e-03 |
     | 4 | 7.43e-05 | 4.11e-05 | 4.13e-04 |
     | 6 | 5.96e-07 | 3.97e-07 | 1.36e-05 |
     | 8 | 8.87e-08 | 4.84e-08 | 7.68e-07 |
     | 10 | 2.89e-09 | 1.62e-09 | 4.99e-08 |
     | 13 | 3.75e-11 | 1.76e-11 | 3.65e-09 |

     In the original window (3.5–4 s), the mean z − z_d is 1.21e-4 m and z varies by 9.3e-5 m
     peak to peak.
   - **Reading:** the error decays with no static offset. The orientation error shrinks by about
     5.8× per second (a time constant of about 0.6 s), and through the 6 cm tool offset it is
     coupled into z.
   - **Why:** the example's damping D = 2√K is critical only for a unit mass. With the hand's
     small rotational inertia the rotation is heavily overdamped and slow. The 3 s hold was too
     short for the declared 1e-5 m; the control law itself was not the problem.
   - **Amendment:**
     - every case holds 9 s (10,000 physics steps), and statics are scored over its final 0.5 s,
       as the test's docstring defines;
     - the window's peak-to-peak tool height and normal force, and its largest speed, are
       reported, so settling can be judged;
     - every check is now evaluated in every case and each failure recorded, rather than
       stopping at the first;
     - the gains, tolerances and force predictions are unchanged.

   Reproduce the original failure: check out dc122aa and run
   `python tests/test_impedance_axis.py report.json`.
3. **Result under the amended protocol** (bbe6738, macOS arm64, MuJoCo 3.14.0). The free case
   passed. Every contact case ended in the collision reflex **on its first step of contact**,
   before any equilibrium, so no static prediction could be scored:

   ```text
   free: window z p-p 3.57e-09 m, F_z p-p 0 N, max |dz/dt| 1.1e-08 m/s; z - z_d 4.4e-09 m
   FAIL reflex d1: reflex at step 934 (force 217 N, use 10.9)
   FAIL reflex d2: reflex at step 842 (force 300 N, use 15)
   FAIL reflex d5: reflex at step 700 (force 452 N, use 22.6)
   FAIL reflex d10: reflex at step 592 (force 587 N, use 29.4)
   FAIL reflex k300: reflex at step 606 (force 496 N, use 24.8)
   reflex: reflex at 0.533 s, contact force 671.5 N, load/threshold 33.57 (component 9)
   FAIL contact: slope and k300 / d5 need every contact case's equilibrium
   ```

   - **Free case:** ends 4.4e-9 m from its target, varying 3.6e-9 m across the window, at zero
     force.
   - **Contact cases:** from the trace, each reached the plate during the ramp and tripped the
     reflex in its first step of contact. Component 9 is the wrench estimate's force along z.

     | Case | First contact (s) | Tool speed there (m/s) | Target already past the surface (mm) | Contact force at that step (N) | Penetration (mm) |
     |---|---|---|---|---|---|
     | d1 | 0.934 | 0.064 | 9.6 | 217.4 | 0.006 |
     | d2 | 0.842 | 0.083 | 17.0 | 300.3 | 0.049 |
     | d5 | 0.700 | 0.119 | 33.5 | 451.8 | 0.113 |
     | d10 | 0.592 | 0.155 | 53.5 | 587.4 | 0.136 |
     | k300 | 0.606 | 0.132 | 23.1 | 496.2 | 0.114 |
     | reflex | 0.533 | 0.180 | 69.3 | 671.5 | 0.130 |
   - **Reading:** the tool trails its target and meets the plate still moving. The stiff contact
     stops it in about one 1 ms step, an impact of roughly m·v/Δt, with an effective mass near
     3.4 kg (217 N × 1 ms / 0.064 m/s). That is 10–34× the 20 N reflex threshold.
   - **What this does and does not show:**
     - the protocol's ramp produces an impact, not a quasi-static contact;
     - it says nothing yet about the controller, the frames or the contact's static stiffness;
     - the reflex case did end in the reflex, as declared, but by this impact, not by the
       22.5 N static force it was meant to test.
4. **Approach and press** (declared after item 3, before any case ran under it).

   The question is narrowed to this: once the tool rests against the plate, does increasing the
   target displacement produce the predicted restoring force? The first-contact failures of item 3
   stay as evidence about the sin² ramp: a tool meeting the plate at 6 cm/s or more trips the
   reflex on impact.

   **Unchanged:** the 20 N reflex, the gains, the 1 ms timestep, every equilibrium tolerance, and
   the force predictions against commanded depth (1.5 N at 10 mm through 15 N at 100 mm).

   **The target's profile** (z only). The trial clock starts at the approach, so the press
   starts at 4 s.

   | Phase | Motion |
   |---|---|
   | approach | sin² over 1 s, to 5 mm above the touching height (the sphere on the plate) |
   | settle | held 3 s |
   | press | down at a constant 2 mm/s to Δ past the touching height (free space: 30 mm below home, as before) |
   | hold | 9 s, scored over the final 500 samples, as in item 2 |

   **First contact.** 7 N is an **estimate**, reported and not judged. It assumes the effective
   mass (3.4 kg) and one-step arrest inferred from item 3's faster impacts, from about 2 mm/s.
   Recorded per case:
   - the tool's normal velocity in the step before first contact;
   - the normal force in the first contact step;
   - the peak normal force over the whole run.

   **Separate predictions for d1–d10 and k300.** They are kept apart because the reflex acts on
   the estimated wrench and the joint torques, not on the plate force:
   - **peak normal force:** the plate's normal force stays below 20 N over the whole run;
   - **no reflex:** the case ends without one.

   **Static force: two predictions over the same 500-sample window.**
   - **Against commanded depth (judged, as declared):** K_z·Δ.
   - **Against measured deflection (judged as the controller check):** K_z·(z − z_d), where
     z − z_d is the measured normal distance between the probe and the target.
   - **Their difference** is the plate penetration's share of any force residual.

   **The reflex case (K_z = 150 N/m, Δ = 150 mm):**
   - **Quasistatic prediction:** the plate force reaches 20 N at 133.3 mm of spring deflection.
     Starting 5 mm above the touching height and descending at 2 mm/s, that is 69.2 s into the
     press, 73.2 s from the trial's start.
   - **Reported, not judged:** the trigger time and depth.
   - **Pass/fail:** the case ends in the reflex, at least 1 s after its first contact, so that
     sustained load trips it, not the impact.
   - **Recorded at the trip:**
     - the target's depth past the touching height;
     - the measured deflection;
     - the plate force;
     - the estimated wrench;
     - every channel over its threshold, with its value.

   **If a case still trips at first contact,** its trace is preserved and every channel that
   crossed its threshold in that step is reported. The reflex is checked every physics step, so
   the channels that crossed first are those over threshold in the trip step.
5. **Result under item 4** (f450e23): every check passes. See "Results" above.
