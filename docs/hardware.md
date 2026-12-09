# The hardware boundary

This page covers how mj_franka's joint-target contract ([contract.md](contract.md)) reaches a real
Panda: the 1 kHz torque command, the session that produces it, what is traced, and how a session
ends. Simulation and hardware share one control law and one reference ramp. A trace from either
can be compared row by row.

**Status.** No robot has run any of this yet. The supported robot, firmware and libfranka pair is
not yet identified. See [What has been checked](#what-has-been-checked).

## Two pieces

| Piece | Built | Needs libfranka | What it is |
|---|---|---|---|
| `Session` ([hardware.hpp](../include/mj_franka/hardware.hpp)), `mj_franka.hardware` | always, and in the wheel | no | turns 10 ms targets into 1 ms torque commands; traces every period |
| `FrankaRobot` ([franka_io.hpp](../include/mj_franka/franka_io.hpp)), library `mj_franka_hardware` | only with `-DMJF_LIBFRANKA=ON` | yes, 0.9 or later | runs a session as libfranka's torque callback |

```sh
cmake -S . -B build -DMJF_LIBFRANKA=ON -DFranka_DIR=<libfranka>/lib/cmake/Franka
```

The Python wheel never builds `FrankaRobot`. In Python, `mj_franka.hardware` replays recorded
observations through a session (`run_recorded`). Driving a robot is C++ only for now.

These hardware commands are deliberately not part of the simulation quickstart. Nothing in
`Controller`, `Pool` or `Checkpoint` talks to a robot.

## The command, per 1 ms control period

```
q_ref = the tick's interpolated target
tau   = clamp(K q_ref + (0 + -K q + -D dq), ±max_servo_torque) + coriolis
```

| Term | On the robot | In simulation |
|---|---|---|
| `q_ref` | `from + (s+1)/N (target − from)`, the last step exactly `target`. `N = steps_per_tick = 10`. | the same function (`src/ramp.hpp`) with `PandaConfig::interpolate` |
| `K`, `D`, `max_servo_torque` | `HardwareConfig` defaults | the model's position servos: `gainprm`, `biasprm`, `forcerange` (checked equal by the `hardware` ctest) |
| `q`, `dq` | `RobotState::q`, `dq` | `qpos`, `qvel` after `mj_step1` |
| `coriolis` | `franka::Model::coriolis(state)` | `qfrc_bias − qfrc_gravcomp` (the Coriolis feedforward) |
| gravity | added by the robot; not in `tau` | `qfrc_gravcomp` |

Only the servo part is clamped, like the simulated servo's forcerange. The Coriolis term is not
clamped. The law is written with MuJoCo's own operation order (gain·ctrl + (bias0 + bias1·length +
bias2·velocity)) and compiled with `-ffp-contract=off`. On recorded simulation observations, the
issued torque then equals the simulated actuator force plus feedforward bit for bit (macOS arm64).

**Not established.** Two Coriolis terms are used: the robot's comes from Franka's dynamics model,
the simulation's from the MuJoCo model. How far apart they are on a real arm has not been measured.

## libfranka settings

```cpp
q = robot.readOnce().q;                    // then session.start(q): a refusal stops here
robot.setCollisionBehavior(joint_reflex_nm, joint_reflex_nm, cartesian_reflex, cartesian_reflex);
robot.control(callback /* -> franka::Torques */, /*limit_rate=*/true, franka::kMaxCutoffFrequency);
```

`FrankaRobot::run` performs these steps in this order through `run_session`
([hardware.hpp](../include/mj_franka/hardware.hpp)). A refused session therefore leaves the
robot's settings unchanged. An exception at any step ends the session with a status (see
[How a session ends](#how-a-session-ends)).

- **Pure torque control.** There is no motion generator. libfranka 0.9.2's torque path checks
  only the torque rate. It does not check reference acceleration or jerk, which mj_franka
  reports as reference-smoothness channels ([contract.md](contract.md#limit-channels)).
- **`kMaxCutoffFrequency`** skips libfranka's low-pass filter, so the robot receives the
  computed `tau`.
- **`limit_rate = true`** keeps libfranka's torque-rate limiter as a guard. On simulated traces
  it never engaged.
- **Reflex thresholds.** The lower and upper collision thresholds are both the session's reflex
  thresholds (20 N·m per joint, 20 N or N·m Cartesian), which mirrors the simulated reflex.

These settings were checked against libfranka 0.9.2's source: the filter runs first, then the
rate limiter, both against `tau_J_d`. Whether the lab's libfranka behaves the same is unverified
until its version is known. `FrankaRobot::info()` records the libfranka version it was built
against and the robot's `serverVersion()` at connect.

## A session

1. **Queue targets** with `submit(targets)`: n × 7 joint targets, one per 10 ms tick, in tick
   order. It returns false, and queues nothing, if the queue (`max_targets`) lacks room. A
   non-finite target is an error. More targets can be submitted while the session runs.
2. **End mode.** `finish(hold_ticks)` means: after the queued targets, hold the last one for
   `hold_ticks` ticks, then end. Without `finish`, the session runs until `stop()`.
3. **Start** with `start(q_measured)`. `FrankaRobot::run` calls it with one `readOnce()`. The start
   is **refused**, before any command or robot setting changes, if no target is queued, if a
   measured joint is not finite, or if the first target is more than `alignment_tolerance`
   (0.01 rad) from the measured joints on any joint. Moving the arm
   to a start pose is a separate joint motion; it is not part of a torque session.
4. **Run.** The backend calls `step(observation)` once per control period. `step` never
   allocates, locks or throws.

**Timing.**
- Period k belongs to tick `k / steps_per_tick`.
- The step counter follows robot time: it advances by the `period` libfranka reports, and by
  one if the report is 0.
- After lost packets (period > 1 ms), the reference stays on the step clock. Every tick that
  started during the gap is consumed in order. The row is flagged `PERIOD_GAP`.
- The first tick ramps from the measured joints, as the simulated controller's `reset(q)` does.

**Underrun.** If no target is queued when a tick starts, and `finish` has not been called, the
session holds the last target exactly. This is the contract's terminal hold. The row is flagged
`UNDERRUN`.

## How a session ends

| Status | Cause | Last command | Trace |
|---|---|---|---|
| `refused` | `start` rejected the first target or a non-finite joint reading, or none was queued | none; the robot's settings are unchanged | empty; `refusal` says why |
| `finished` | the hold after `finish(hold_ticks)` ran out | `MotionFinished`, one period after the hold's last tick: `(ticks + hold_ticks) × 10 + 1` periods in all | every period; the last flagged `LAST` |
| `stopped` | `stop()` from another thread | `MotionFinished` at the next period, holding the current reference | every period; the last flagged `LAST` |
| `reflex` | libfranka threw and the robot's `last_motion_errors` has `joint_reflex` or `cartesian_reflex` | none after the error | every period up to the error; `refusal` holds libfranka's message |
| `fault` | an exception reading the joints or setting the collision behavior (before any command), or any other libfranka exception in the control loop (communication, other limit violations) | none after the error | every period up to the error; `refusal` holds libfranka's message |

`reflex` corresponds to the simulation's `Stop.REFLEX`. `fault` exists only on hardware. A
trial that was refused, or that ended in `reflex` or `fault`, is a rejected trial: its trace and
status are kept as recorded and not counted as a completed rollout.

## The trace

The session writes one row per control period into a preallocated ring (`trace_steps` rows). A
thread outside the loop drains it with `drain`, which in Python returns one array per field.
Rows that do not fit because the ring was not drained in time are dropped and counted in
`dropped_rows`; a trace with dropped rows is incomplete.

| Field | Shape | Meaning |
|---|---|---|
| `time` | n | robot time, s |
| `step`, `tick` | n | control period index, tick index |
| `period_steps` | n | periods since the previous call (0 first, 1 normally) |
| `flags` | n | `UNDERRUN`, `PERIOD_GAP`, `NEW_TICK`, `SATURATED` (servo torque clamped), `HOLD` (finish's hold), `LAST` |
| `target_tick` | n | the tick whose submitted target is active (−1: none yet) |
| `target` | n × 7 | requested: the active target |
| `q_ref`, `tau` | n × 7 | issued: interpolated reference, commanded torque (without gravity) |
| `q`, `dq`, `coriolis` | n × 7 | measured: joints, velocities, the model's Coriolis |
| `tau_J`, `tau_J_d`, `tau_ext` | n × 7 | measured torque, the previous desired torque, `tau_ext_hat_filtered` |
| `wrench_ext` | n × 6 | `O_F_ext_hat_K` |
| `robot_mode` | n | `franka::RobotMode` |
| `joint_collision`, `cartesian_collision` | n | any joint or Cartesian collision flag |
| `success_rate` | n | `control_command_success_rate` |

The trace separates what was requested (`target`) from what was issued (`q_ref`, `tau`) and what
was measured (`q`, `tau_J`, the collision flags). In simulation, the same quantities come from
`ctrl`, the actuator force plus feedforward, and `qpos`. `tests/test_python.py` builds such a
simulated recording.

## What has been checked

| Claim | Robot | Versions | Evidence |
|---|---|---|---|
| The session's `q_ref` equals the simulated `ctrl` bitwise, and `tau` equals the simulated torque (bitwise observed; the tolerance is 1e-12 N·m), on the reference contact and free edges, 1 ms, 10 steps per tick | simulated | MuJoCo 3.14.0, macOS arm64 | `hardware` ctest; `tests/test_python.py` |
| Period gaps, underrun hold, finish, stop, reflex, refused starts (including a non-finite joint reading), allocation-free `step` | simulated, scripted | as above | `hardware` ctest, report JSON |
| `run_session` order: no setting changes on a refusal; setup and control-loop errors become `fault` or `reflex` with the robot's message | a fake robot | none | `hardware` ctest, case `setup` |
| `mj_franka_hardware` builds and a program using `FrankaRobot` links and loads | none (never connected) | libfranka 0.9.2, Poco 1.12.5p2, Linux x86_64 gcc 13.3 | siddh runs `20261209T040017Z-libfranka`, `20261209T040116Z-libfranka-probe` |
| Commands on a physical Panda | **untested on hardware** | robot, firmware and libfranka unknown | trials are #7 |

Out of scope here: the gripper (follow-up under #7), FR3 profiles, and moving the arm to a start
pose beyond the alignment check.
