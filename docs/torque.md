# External torque control

`mj_franka.TorqueControl` (C++ `mj_franka::TorqueControl`, `include/mj_franka/torque.hpp`) runs
the Panda's external torque control in native MuJoCo (#29). A libfranka program returns
`franka::Torques` from its control callback, once per 1 ms period. A `TorqueControl` takes the
same seven torques per period and advances the simulation by one physics step.

**What is reference and what is model.**
- **libfranka 0.9.2 (reference).** It turns each torque into the published torque the robot
  receives (`tau_J_d`): its low-pass filter, then its torque rate limiter, against the last
  published torque. A `TorqueControl` reproduces this bitwise. The FR3 profile follows libfranka
  0.21.3, whose torque path is the same ([fr3.md](fr3.md#rate-limiting-libfranka-0213)).
- **The robot (simulation model).** It checks the published torque's rate, applies it,
  compensates gravity and runs the collision reflex. The arm's response to the torque is a simulation model, and so is every
  trajectory a torque controller produces here. None has been compared with a Panda (#7).

A torque with a motion generator in the same Move (libfranka's `control(torque_callback,
motion_callback)`) is a `Motion` or `CartesianMotion` with an external torque
([motion.md](motion.md#with-an-external-torque)); it applies the torque with this page's step and
runs the same torque rate check, after the generator's checks.

## Who supplies what

The torque is libfranka's: **link-side joint torque without gravity**, in N m, one per arm joint.

| Term | Who supplies it | In mj_franka |
|---|---|---|
| Gravity | the robot | the packaged model's gravity compensation (`gravcomp`) |
| Coriolis and centrifugal | the caller, as libfranka's examples add `model.coriolis(state)` | `coriolis(data)`: `qfrc_bias - qfrc_gravcomp` on the arm, at `data`'s state |
| Everything else (the task torque) | the caller | |

So a controller computes `tau = tau_task + control.coriolis(data)` and calls `step(data, tau)`.
Nothing is added to it.

A law written in C++ as a `TorqueLaw` runs the same way on a robot, in a `TorqueSession` through
libfranka's torque control ([hardware.md](hardware.md#torque-laws-on-a-robot), #49). The session
adds the robot's Coriolis (`franka::Model`), and the robot adds gravity.

## What happens to a torque

Each period, in order:
1. **Requested.** The caller's seven torques. If one is not finite, the control faults with
   libfranka's message, `Commanding value is infinite or NaN.`, before any physics step.
2. **Published (reference, bitwise).** libfranka 0.9.2's `ControlLoop<Torques>::spinControl`,
   with `control()`'s arguments as `TorqueConfig`:
   - `lowpassFilter` against the last published torque, when `cutoff_frequency` is below 1000 Hz
     (default 100 Hz);
   - then `limitRate(kMaxTorqueRate, ...)` against the same, when `limit_rate` (default on):
     at most 1000 − 10⁻³ N m/s per joint.

   The published torque becomes `tau_J_d`. Before the first period, `tau_J_d` is zero (model),
   or the value given to `start(data, tau_J_d)`: the `tau_J_d` the robot last reported, which
   libfranka's filter and limiter start from.
3. **Checked (model, #134).** The robot refuses a published torque that changes faster than the
   profile's `max_torque_rate` (1000 N m/s) on any joint: |published − `tau_J_d`| / 1 ms. The
   control faults with libfranka's error name, `controller_torque_discontinuity`, before any
   physics step: `data` and `tau_J_d` are unchanged. Both torques are commanded torques without
   gravity; the measured torque plays no part.
   - **With libfranka's limiter on** (`limit_rate`, the default) the check cannot fire: the
     limiter keeps every change within 1000 − 10⁻³ N m/s.
   - **With it off** a torque step of more than 1 N m in one period faults, as on the robot.
     libfranka 0.21.3's `startTorqueControl` (pylibfranka's `start_torque_control`) has no
     limiter at all.
   - **`check_rate=False`** (`TorqueControl(panda, config, check_rate=False)`,
     `ImpedanceConfig.check_rate`) turns it off. The robot's own controllers use it (the
     internal Cartesian impedance controller's torque is not checked), and so do the tests that
     compare libfranka's arithmetic, or #29's reference, on torques stepped past the rate on
     purpose. `rate_error(tau)` runs the check alone.

   libfranka documents the error ("the torque set by the external controller is
   discontinuous"), not the robot's threshold; the threshold here is the rate libfranka's limiter
   keeps to.
4. **Applied (model).** The published torque, clamped per joint to the Panda's torque limits (the
   model's actuator `forcerange`, 87 N m for joints 1–4 and 12 N m for joints 5–7). A clamp sets
   the period's `saturated` flag. MuJoCo applies exactly this torque for one 1 ms physics step,
   plus its own gravity compensation:
   - each arm servo's target is set so that its force is the torque;
   - where the servo's control range cannot carry it (next to a joint limit), the rest goes into
     `qfrc_applied`.

   The arm receives the clamped torque to rounding (10⁻⁹ N m, checked).
5. **The reflex (model).** The Controller's collision reflex, unchanged: the external load
   (tau_ext, then the wrench estimate) against its thresholds, 20 N and 20 N m by default. A
   reflex ends the control with status `reflex`. tau_ext leaves out joint-limit forces, at both
   limits: pressing a joint into a limit with nothing touching the arm does not trip it.
   Before [#42](https://github.com/personalrobotics/mj_franka/issues/42) was fixed, an upper
   limit's reaction was counted twice and could trip it falsely.
6. **The next state.** MuJoCo's position and velocity stages run for the new state (`mj_step1`),
   so between periods `data` is current: kinematics, Jacobians and `qfrc_bias` describe the arm
   the next torque will act on.

Other robot errors are not modeled. A torque control has no motion generator, so libfranka's
joint and Cartesian motion-generator checks do not apply.

## Use

```python
import mujoco, numpy as np, mj_franka

model = mj_franka.models.load("panda")                       # 1 ms timestep
panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)

control = mj_franka.TorqueControl(panda)  # TorqueConfig(): libfranka's defaults
control.start(data)                       # tau_J_d = 0; data made current
for k in range(n):
    tau_task = my_controller(model, data) # from data's state: positions, velocities, Jacobians
    row = control.step(data, tau_task + control.coriolis(data))
    if control.status != mj_franka.MotionStatus.RUNNING:
        break                             # reflex, or a refused torque (fault)
```

- **Configuration.** `TorqueConfig(limit_rate=False, cutoff_frequency=1000.0)` turns
  libfranka's filter and limiter off, as `control(..., false, 1000)` does.
- **Open loop.** `run(data, taus)` steps through `n × 7` torques computed in advance, until the
  control ends.
- **Branching.** `capture(data)` and `restore(data, checkpoint)` save and restore the world, the
  reflex's state and `tau_J_d`. Continuing from a restored checkpoint is bitwise the same as
  continuing from the captured state; restore leaves `data` current.
- **Changing `data`.** If you change `data` between periods, call `mj_forward` before the next
  `step`.

The model must have a 1 ms timestep and the direct target mapping, as for the motion generators.

Each period returns a row, and `run` returns the rows as arrays:
- **torques:** `requested`, `published` (`tau_J_d`), `applied` (actuator force plus
  `qfrc_applied`), and `coriolis` at the period's start;
- **measured after the step:** `q`, `dq`;
- **the reflex:** `load` (7 + 6) and `reflex_use`;
- **bookkeeping:** `period`, `time`, `status`, and `flags` (`TORQUE_FILTERED`, `TORQUE_LIMITED`,
  `TORQUE_SATURATED`).

## What has been checked

- **libfranka's torque path, bitwise.** `tests/motion_libfranka` checks every published torque
  against libfranka 0.9.2's own `lowpassFilter` and `limitRate`, compiled from its release
  sources. It also checks every applied torque against the published one clamped to its limit,
  within 10⁻⁹ N m. It runs six cases on the installed package in CI, on Linux and macOS:
  - filter on and off;
  - limiter on and off;
  - torque pulses beyond the rate limit and beyond the wrist joints' 12 N m;
  - a joint pressed into its lower limit and one into its upper limit, beyond the servo's control
    range, with the reflex's tau_ext within 1e-9 N m and no reflex (#42).
- **The torque rate check (#134).** `tests/test_torque_step.py` (`rate`) runs it on both arms:
  a 1.01 N m step with the limiter off faults in its period with the data unchanged; 0.99 N m,
  a 5 N m step with the limiter on, a ramp past joint 7's torque limit (the commanded torque is
  checked, not the applied one) and a start from a reported `tau_J_d` all run. Planted defects
  must show: the check against the applied torque, one period late, and ignoring the reported
  `tau_J_d`. The check skipped when the limiter is on cannot show, as the limiter keeps every
  torque inside it. `tests/test_torque_session.py` (`rate`) finds that a `TorqueSession` with the
  limiter off faults on its stop and its underrun, where the law's torque jumps to the rest
  target's ([hardware.md](hardware.md#torque-laws-on-a-robot)).
- **Against #29's reference.** [examples/impedance_press.py](../examples/impedance_press.py)
  writes libfranka's Cartesian impedance example against `TorqueControl`, as a user would.
  `tests/test_torque_step.py` runs it against #29's reference, which applied the same law through
  the Controller's embedding path ([impedance.md](impedance.md)). The results are below.

### Results

**Run 1 (2b85bcf, macOS arm64, MuJoCo 3.14.0): one declared check failed.**

| Check (declared) | Result |
|---|---|
| scene: same compiled model as the reference | pass, byte for byte |
| d5, reflex: same number of periods | pass: 40500, and 73167 |
| d5, reflex: every period's task torque within 1e-9 N m of the reference's | **fail: 1.05e-9 and 1.08e-9 N m** |
| d5: plate force over the last 0.5 s within 1e-6 N | pass: 7.49999 N, both |
| d5: z − z_d within 1e-9 m | pass: 49.9999 mm, both |
| reflex: same period, same channel | pass: 73.167 s, F_z, both |

Diagnosis, before any change:
- **The difference grows from rounding.** In free space the two runs' torques agree to 10⁻¹³ N m.
  From first contact (6.657 s) the stiff contact amplifies it to 10⁻⁹ N m, on torques of about
  4 N m (3 × 10⁻¹⁰ relative), while the tool heights stay within 10⁻¹³ m.
- **The cause is the order of addition.** The reference's servo carries the task torque, and its
  Controller adds Coriolis in `qfrc_applied`. `TorqueControl`'s servo carries the caller's sum.
  A variant of the reference whose servo carries `tau_task + coriolis`, summed as the example
  sums it, with the feedforward off, **equals the native run bitwise**: every period's task
  torque, over all 40500 periods.

**Run 2 (53bde66, amended checks): every check passes, on macOS arm64 and Linux x86-64**
(siddh, `runs/20261210T183155Z-torque-step-run2`), MuJoCo 3.14.0. Each platform's report repeats
byte for byte.

| Check (declared) | macOS arm64 | Linux x86-64 |
|---|---|---|
| scene: same compiled model as the reference | pass | pass |
| exact: order-matched reference, bitwise | pass: 40500 and 73167 periods | pass: 40500 and 73167 periods |
| torque: frozen reference within 1e-8 N m (largest difference: joint, period) | pass: d5 1.05e-9 N m (joint 4, period 35878); reflex 1.08e-9 N m (joint 4, period 72342) | pass: d5 1.05e-9 N m (joint 4, period 22973); reflex 1.05e-9 N m (joint 4, period 22973) |
| d5: plate force over the last 0.5 s within 1e-6 N; z − z_d within 1e-9 m | pass: 7.49999 N, 49.9999 mm | pass: 7.49999 N, 49.9999 mm |
| reflex: same period, same channel | pass: 73.167 s, F_z | pass: 73.167 s, F_z |
| the reference's own checks | pass | pass |

On Linux, the same commit's four C++ suites (`ctest`: equivalence, alloc, branching, hardware)
passed against the committed frozen reference, which was retired after 3c17027
([contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)).

### Protocol record

1. **Amendment after run 1, committed before run 2.** The torque check became two checks:
   - **exact:** an order-matched copy of the reference loop, independent of `TorqueControl` and of
     the example, gives bitwise the same task torque as the example in every period, over all of
     d5's 40500 periods and the reflex case's. Its one change from #29's loop: the Controller's
     feedforward is off, and each servo carries `tau_task + (qfrc_bias - qfrc_gravcomp)`, as the
     torque step applies Coriolis.
   - **torque:** against the frozen #29 reference, the largest per-joint, per-period task-torque
     difference is at most **1e-8 N m**, reported with its joint and period. This is a regression
     tolerance chosen after diagnosing run 1's 1.05e-9 N m discrepancy above: 2.5e-9 relative to
     task torques of about 4 N m.

   The contact-force, reflex-period and checkpoint criteria are unchanged. Run 1's failed check
   stays in the record above.
