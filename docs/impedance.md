# External Cartesian impedance: one axis against a surface (#29)

**Kind of evidence: client-computed external torque, simulation reference. Physical evidence:
none (#7).** This is not the robot's internal Cartesian impedance controller, which
`Motion` and `CartesianMotion` refuse.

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
