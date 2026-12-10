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
