# The hardware boundary

This page covers how mj_franka's joint-target contract ([contract.md](contract.md)) reaches a real
Panda: the 1 kHz torque command, the session that produces it, what is traced, and how a session
ends. Simulation and hardware share one control law and one reference ramp. A trace from either
can be compared row by row.

**Status.** No robot has run any of this yet. The Panda's robot, firmware and libfranka pair is
not yet identified; the FR3's is declared from libfranka's compatibility matrix but not observed
([below](#the-fr3-libfranka-0213), #18). See [What has been checked](#what-has-been-checked), and
[matrix.md](matrix.md) for every session type, frontend and client in one place.

## Three pieces

| Piece | Built | Needs libfranka | What it is |
|---|---|---|---|
| `Session` ([hardware.hpp](../include/mj_franka/hardware.hpp)), `mj_franka.hardware` | always, and in the wheel | no | turns 10 ms targets into 1 ms torque commands; traces every period |
| `FrankaRobot` ([franka_io.hpp](../include/mj_franka/franka_io.hpp)), library `mj_franka_hardware` | only with `-DMJF_LIBFRANKA=ON` | yes, exactly 0.9.2 (the Panda) or 0.21.3 (the FR3) ([below](#the-fr3-libfranka-0213)) | runs a session as libfranka's torque callback |
| `FrankyRun` ([franky_io.py](../python/mj_franka/franky_io.py)), `mj_franka.franky_io` | in the wheel | through franky, only when run | runs a session in franky's torque-motion callback ([below](#the-franky-frontend)) |
| `MotionSession` ([motion_session.hpp](../include/mj_franka/motion_session.hpp)), `mj_franka.hardware` | always, and in the wheel | no; `FrankaRobot` runs it | hands 1 ms joint positions or velocities to libfranka's motion generators ([below](#joint-motion-generators-on-a-robot)) |
| `CartesianSession` ([cartesian_session.hpp](../include/mj_franka/cartesian_session.hpp)), `mj_franka.hardware` | always, and in the wheel | no; `FrankaRobot` runs it | hands 1 ms poses or twists to libfranka's Cartesian motion generators ([below](#cartesian-motion-generators-on-a-robot)) |
| `TorqueSession` ([torque_session.hpp](../include/mj_franka/torque_session.hpp)), `mj_franka.hardware` | always, and in the wheel | no; `FrankaRobot` runs it | runs a native `TorqueLaw`, such as Cartesian impedance, in libfranka's torque control ([below](#torque-laws-on-a-robot)) |

```sh
cmake -S . -B build -DMJF_LIBFRANKA=ON -DFranka_DIR=<libfranka>/lib/cmake/Franka
```

The Python wheel never builds `FrankaRobot`. In Python, `mj_franka.hardware` replays recorded
observations through a session (`run_recorded`), and `mj_franka.franky_io` drives a robot through
franky. Neither needs libfranka or franky to import.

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
`ctrl`, the actuator force plus feedforward, and `qpos`. The `hardware` ctest (`tests/hardware.cpp`)
records such a simulation of the packaged Panda pressing on a table, and drives a `Session` with
it.

## The franky frontend

`mj_franka.franky_io.FrankyRun` runs the same `Session` on a Panda through
[franky](https://github.com/TimSchneider42/franky) (#26). It is verified against recorded
observations and native simulation; physical Panda validation is pending (#7). It is optional: the wheel never needs
franky, and the libfranka backend above is unchanged. Both frontends call the same
`Session::step` (in Python, `Session.step`), so the reference ramp, the history between periods,
the torque law, the servo limits and the Coriolis term are the shipped C++ code in both.
[examples/franky_panda.py](../examples/franky_panda.py) runs one target sequence and one
configuration natively and through this frontend.

```sh
python examples/franky_panda.py                   # offline: native MuJoCo vs the frontend, no franky
python examples/franky_panda.py --hardware HOST   # the Panda at HOST: moves the arm
python tests/test_franky.py report.json           # the offline qualification below
```

**Installing franky for a Panda.** The default `pip install franky-control` wheel bundles
libfranka 0.21.3, which serves robot server version 10 (FR3 only). A Panda on system version
4.2.1 or later runs server version 5, which needs franky built against libfranka 0.9.2, the
version the C++ backend targets:

```sh
pip install "franky-control==2.1.0+libfranka.0.9.2" \
  --extra-index-url https://timschneider42.github.io/franky/whl/by-robot-server-version/5/
```

### What each frontend does per 1 ms period

| | `FrankaRobot` (libfranka, C++) | `FrankyRun` (franky, Python) |
|---|---|---|
| Observation | `franka::RobotState`: `q`, `dq` (rad, rad/s), `tau_J`, `tau_J_d`, `tau_ext_hat_filtered`, `O_F_ext_hat_K`, mode, collision flags, success rate | the same fields of franky's `RobotState` |
| Coriolis | `franka::Model::coriolis(state)` | franky's `Model.coriolis(state)`, the same `franka::Model` |
| Target and control periods | 10 ms targets, 10 periods of 1 ms each; the step clock follows libfranka's reported period | the same; the period franky reports to its callback |
| Gravity | added by the robot; not in `tau` | the same |
| When `tau` applies | the period whose state it was computed from | **one period later**: franky applies a torque published with `set_torque` from the next period (`SimpleTorqueMotion`) |
| Low-pass filter | off: `cutoff_frequency = kMaxCutoffFrequency` | off: `cutoff_frequency = 1000` (`kMaxCutoffFrequency`) |
| Torque-rate limit | libfranka's (`limit_rate = true`) | libfranka's (`limit_rate = True`), plus franky's own, set to 1e6 N·m per period so that it never binds |
| Other franky terms | none | Coriolis compensation, friction compensation and joint-limit repulsion are all off |
| Collision behavior | `setCollisionBehavior`, lower = upper = the session's thresholds, after a start that is not refused | `set_collision_behavior` with the same four arguments, at the same point (`franky.Robot` first sets its own defaults, 20 N·m and 30 N, when it connects) |
| End of a session | the last command returns `MotionFinished` | the session's last command is published; from then on the callback publishes the session's post-end command (no stiffness: `−D dq + coriolis`) until franky's `TorqueStopMotion` with the session's damping takes over, then finishes once the arm is at rest |
| Robot errors | `reflex` or `fault` by `last_motion_errors` | the same, from franky's exception and `robot.state.last_motion_errors` |

**Differences from the libfranka backend that a trace can show.**
- **The one-period delay.** Each torque reaches the robot one period after the state it was
  computed from. Every command is therefore one period stale against the native simulation,
  where the servo acts on the current state.
- **franky's rate limiter cannot be bypassed.** It always computes
  `tau_J_d + clamp(tau − tau_J_d, ±max_delta_tau)` against the robot's last desired torque. With
  the limit at 1e6 N·m it never binds, but the sum can change the last bit of `tau`. libfranka's
  own limiter, used by both frontends, has the same form.
- **The end.** The robot keeps a damping command for a few periods while franky switches
  motions, instead of finishing in the session's last period.
- **The callback is Python.** It holds the interpreter lock for the period's work. Whether that
  fits in 1 ms beside franky's loop has not been measured on a robot.

### Offline qualification

`mj_franka.franky_offline` stands in for the part of franky that `FrankyRun` uses, so the actual
frontend runs without a robot, a network or franky. It reproduces franky 2.1.0's torque path as
its source reads (`SimpleTorqueMotion::nextCommandImpl`, `saturateTorqueRate`): when a published
torque is picked up, the signal watchdog, the rate limiter against `tau_J_d`, and the motion
handover. In the stand-in, `tau_J_d` is the torque applied in the previous period. It does not
reproduce libfranka's filter or rate limiter. Instead it records the settings it was given, and
the test reports the peak torque rate so that one can see the limiter would not engage.
Observations come from a recording (`Replay`) or from a closed loop on a MuJoCo model, where the
arm's actuators are switched off and the torque is applied as `qfrc_applied` (`MuJoCo`).

`tests/test_franky.py` checks, from an installed wheel, using the example's sequence and the
packaged Panda:

| Check | Result |
|---|---|
| Before transport, 2,500 periods: the frontend's reference and torque against native MuJoCo (`ctrl`; actuator force + Coriolis feedforward) | reference bitwise; torque within 1e-12 N·m: 0.0 on Linux x86-64, 2.3e-13 on macOS arm64 |
| The same, against the libfranka backend's session path (`run_recorded`) | bitwise, every period |
| Planted faults, each reported with its first differing field and period | Coriolis omitted: `tau`, period 1; reference one tick stale: `q_ref`, period 0; observation one period stale: `tau`, period 1 |
| Closed loop on the external-torque path: the torque each period receives and the joint positions | bitwise equal to an independent rollout that applies each torque one period after its state, through franky's limiter |
| The delay's cost against the same rollout without it | 4.8e-5 rad, 0.039 N·m |
| Peak torque rate, against libfranka's 1000 N·m/s | 0.034 |
| Which observation drove which command | in every callback, the torque applied is the previous callback's, through franky's limiter (zero in the first): 2,505 callbacks |
| finish, `stop()`, reflex, fault, signal timeout | `finished` after 2,501 periods (`TorqueStopMotion` 4 periods later); `stopped` at the next period; `reflex`, `fault`, `fault`, each with the robot's message and a trace up to the error |
| A refused start; an error reading the joints | `refused` and `fault`; in both cases the robot's state was read and nothing was sent |
| With franky installed: the motions the frontend builds | the declared settings, on franky-control 2.1.0+libfranka.0.9.2 |

The report is byte-identical between runs on one host. On macOS arm64, MuJoCo 3.14.0's wheel
evaluates the servo's affine bias with fused multiply-adds, while the session is compiled without
them (`-ffp-contract=off`). That is the source of the 2.3e-13 N·m; Linux x86-64 agrees bitwise.

**The frozen three_tees edge.** This is a planner's verified 1 ms contact edge: 330 periods, the
affine target mapping, and its reference trace from `runs/20261209T200137Z-franky4` on siddh.
- Current main reproduces the edge's joint trace bitwise.
- The libfranka session path and the frontend issue identical commands. Both match native once
  the native controller starts, as a session does, from the measured joints: torque bitwise,
  reference within one ulp (the affine mapping's rounding).
- With the planner's own start, from the plan's stored `q0` (4.7e-12 rad from the measured joints),
  the first tick differs by up to 7e-10 N·m.
- In closed loop, the frontend equals the one-period-delay rollout bitwise. Contact begins at
  physics step 254, against 255 without the delay and on the native servo path.

`Session` sends the interpolated target itself as `q_ref`. In a scene with the affine mapping,
the simulated `ctrl` is the mapped and clamped target. For targets inside the joint and control
ranges, the two differ by at most one ulp.

### What needs the robot

Only the physical Panda can settle these questions. They belong to the #7 trials, and the
recorded fields answer them: the session trace and `FrankyRun.cycles()`.
1. **Versions.** The robot's system version, its server version, and the franky and libfranka
   build that connected (`pip list | grep franky`).
2. **The delay, live.** franky reports to the callback the torque applied in each period
   (`cycles()["applied"]`). It should equal the previous callback's published torque, through
   the limiter, in every period. This also shows any period that franky skipped or repeated.
3. **franky's limiter reference.** The stand-in assumes that the robot's `tau_J_d` is the torque
   applied in the previous period. The trace records `tau_J_d` against `applied`.
4. **Timing.** The callback's duration (`cycles()["duration"]`), `success_rate`, `PERIOD_GAP`
   rows, and any `communication_constraints_violation`. The Python callback must fit in 1 ms
   beside franky's loop. Offline, `tests/test_franky.py` prints the frontend callback's own
   duration on the host it runs on.
5. **libfranka's limiter and filter stay idle.** Offline, the peak torque rate is 0.034 of the
   limit, and the filter is off by setting.
6. **Coriolis.** How far `franka::Model`'s Coriolis is from MuJoCo's, on the arm.
7. **The end.** How long `TorqueStopMotion` takes to take over, and the arm's motion meanwhile.
   Also, how a real reflex and a real fault arrive (exception type, message, `last_motion_errors`).

## Joint motion generators on a robot

A `MotionSession` ([motion_session.hpp](../include/mj_franka/motion_session.hpp), #34) takes the
1 ms joint-position or joint-velocity commands of [motion.md](motion.md) to a Panda through
libfranka. On the robot, libfranka itself filters and rate-limits each command, and the robot's
internal joint impedance controller tracks it. The session does no control arithmetic. It decides
which command each period gets and when the motion ends, and it records what the robot reports.

```cpp
mj_franka::MotionSessionConfig config;               // motion.type, limit_rate, cutoff_frequency
config.motion.type = mj_franka::MotionType::kJointVelocity;
mj_franka::MotionSession session(config);
session.submit(commands.data(), n);                  // n x 7, one per 1 ms period
session.finish();                                    // after the queue, end at rest
mj_franka::FrankaRobot robot(host, "panda");
mj_franka::SessionStatus status = robot.run(session);
```

**The libfranka call.** `FrankaRobot::run(MotionSession&)` uses `run_motion_session`, in the same
order as a torque session:
1. it reads the joints and starts the session; a refused start changes nothing on the robot;
2. it calls `setCollisionBehavior` with `joint_reflex_nm` and `cartesian_reflex`;
3. it calls `setJointImpedance(joint_impedance)`. The default is the packaged servo's stiffness,
   (600, 600, 600, 600, 250, 150, 50) N·m/rad, the K that `Motion` simulates;
4. it runs `robot.control(callback, ControllerMode::kJointImpedance, limit_rate,
   cutoff_frequency)`, and the callback returns `franka::JointPositions` or
   `franka::JointVelocities`.

A libfranka exception ends the session with `reflex` or `fault` and its message, as for a torque
session. A session's own fault stands over a robot error that follows from it.

**Constructing.** `MotionSession` throws `std::invalid_argument` (Python: `ValueError`) for the
internal Cartesian impedance controller or an external torque (`external_torque`): neither is
offered on a robot. `CartesianSession` does the same.

**Starting.** A session refuses to start with no command queued, with a non-finite joint reading,
or with a position motion whose first command is more than `alignment_tolerance` (0.01 rad) from
the measured joints. A velocity motion needs no alignment.

**How a motion session ends.** Each period sends the next queued command, until one of these:
- **finish:** the queue runs out after `finish()`;
- **stop:** `stop()` is called;
- **underrun:** the queue runs out without `finish()`. These periods carry the `MOTION_UNDERRUN`
  flag.

From then on the session sends the rest command: the robot's desired position `q_d` (position
motions) or zero (velocity motions). libfranka's filter and rate limiter bring the desired state
to rest within its limits. The session returns `franka::MotionFinished` in the first period whose
`|dq_d|` is at most `rest_velocity`. That makes the status `finished`, or `stopped` after a stop
or an underrun. It ends with `fault` ("the arm did not reach rest") if rest takes more than
`max_stop_periods`. `Motion.stop()` sends the same rest command, so a stop is the same
computation in simulation and on the robot.

**The trace.** Each period gives one row (`drain()`):
- **sent:** `values` (the command), and `index`, the queued command, or -1 for the rest command;
- **reported by the robot:** `q`, `dq`, `q_d`, `dq_d`, `ddq_d`, `tau_J`, `tau_ext`
  (`tau_ext_hat_filtered`), `wrench_ext`, `robot_mode`, the collision flags, and
  `success_rate`;
- **flags:** `MOTION_REST`, `MOTION_UNDERRUN`, `MOTION_PERIOD_GAP`, `MOTION_LAST`.

**Offline.** `hardware.run_simulated(session, motion, data)` (C++ `run_simulated`) stands in for
libfranka and the robot. Each period it asks the session for a command, with the observation
taken from `data` and the motion's desired state, and hands the command to `Motion.step`, which
is libfranka's pipeline plus the simulated robot. `tests/test_motion_session.py` checks every
case of [examples/joint_motion.py](../examples/joint_motion.py) this way. It runs natively and
through a session from the same state, and the published command, `q_d`, `q` and `dq` must be
equal bitwise in every native period. The session ends one period later than `Motion.run`,
because it ends a motion in the first period that starts at rest. The test also checks underrun,
a refused start, finishing while moving, the rest limit, robot errors and trace drops.
[examples/downstream/joint_motion.cpp](../examples/downstream/joint_motion.cpp) checks the same
agreement in C++. Built with `-DMJF_LIBFRANKA=ON` it is also `joint_motion_franka`, which runs
`--hardware HOST --case position|velocity` on a robot.

**franky: not supported.** franky 2.1.0+libfranka.0.9.2 has no per-period joint-position or
joint-velocity path from Python. Its `BaseJointPositionMotion` and `BaseJointVelocityMotion`
have no constructor and cannot be subclassed, and its joint motions plan their own trajectories
(Ruckig waypoints). `FrankyRun` therefore runs only torque sessions.

**What needs the robot (#7).** How closely the robot's desired state follows libfranka's
published command (the `Motion` model differentiates or integrates it), how its joint impedance
controller tracks it, how long a stop takes, and how errors arrive. The trace records
`q_d`, `dq_d` and `ddq_d` as the robot reports them, against the command sent, for that
comparison.

## Cartesian motion generators on a robot

A `CartesianSession` ([cartesian_session.hpp](../include/mj_franka/cartesian_session.hpp), #50)
takes the 1 ms Cartesian pose or Cartesian velocity commands of [cartesian.md](cartesian.md) to a
Panda through libfranka, with the same command sequence, period and optional elbow as
`CartesianMotion`. On the robot, libfranka filters and rate-limits each command, and the robot
solves its inverse kinematics and tracks the result with its internal joint impedance controller.
The session chooses each period's command, runs the stop, ends the motion and records what the
robot reports.

```cpp
mj_franka::CartesianSessionConfig config;            // motion: type, limit_rate, cutoff, tool
config.motion.type = mj_franka::CartesianType::kPose;
config.motion.NE_T_EE = tool;                        // set on the robot with setEE
mj_franka::CartesianSession session(config);
session.submit(poses.data(), nullptr, n);            // n x 16 column-major (or n x 6 twists)
session.finish();
mj_franka::FrankaRobot robot(host, "panda");
mj_franka::SessionStatus status = robot.run(session);
```

**Frames and units** are `CartesianMotion`'s:
- O is the robot base and F the flange; the end effector is EE = F · `F_T_NE` · `NE_T_EE`;
- a pose is `O_T_EE`, 16 values, column-major, in metres;
- a twist is [v; ω] of the EE origin in O, in m/s and rad/s;
- an elbow is [q3 in rad, the sign of q4 − q_elbow_flip]. With `config.elbow`, every queued
  command carries one; without it, none does.

**Who owns what.**
- **The end effector:** `F_T_NE` is set in Desk. The session refuses to start if the robot's
  differs from `config.motion.F_T_NE` by more than 1e-9 in any element (or from its float32
  rounding: the FR3 sends its state as float32). `NE_T_EE` is the
  session's: `run_cartesian_session` sets it with `setEE` before control.
- **Filtering and rate limiting:** libfranka's, from `limit_rate` and `cutoff_frequency`, as
  `CartesianMotion` models them bitwise.
- **The robot:** inverse kinematics, its checks, and the joint impedance controller, with stiffness
  `joint_impedance`. These are simulation models in `CartesianMotion`.
- **The stop:** the session's (below).

**The libfranka call.** `FrankaRobot::run(CartesianSession&)` uses `run_cartesian_session`:
1. it reads the robot's state and starts the session; a refused start changes nothing on the
   robot;
2. it calls `setCollisionBehavior` with `joint_reflex_nm` and `cartesian_reflex`, then
   `setJointImpedance(joint_impedance)`, then `setEE(motion.NE_T_EE)`;
3. it runs `robot.control(callback, ControllerMode::kJointImpedance, limit_rate,
   cutoff_frequency)`. The callback returns `franka::CartesianPose` or
   `franka::CartesianVelocities`, with the elbow when the command carries one.

A libfranka exception ends the session with `reflex` or `fault` and its message, as for the other
sessions.

**Starting.** A session refuses to start:
- with no command queued;
- with a non-finite measured state;
- when the robot's `F_T_NE` is not the session's;
- for a pose motion, when the first command is more than `alignment_translation` (1 cm) or
  `alignment_rotation` (0.01 rad) from the measured end effector pose. The measured pose is taken
  under the session's `NE_T_EE`, since `setEE` comes after the start.

`submit` refuses, queueing nothing: a non-finite value, a pose that is not a homogeneous
transform, an elbow sign other than ±1, and elbows given or missing against `config.elbow`. On a
robot, libfranka would only find these inside the control loop.

**Ending.** Each period sends the next queued command until `stop()` is called or the queue runs
out, with or without `finish()`. From then on the session runs `CartesianMotion::stop()`'s ramp
([cartesian.md](cartesian.md#stopping-mj_frankas-policy)). Both classes call one implementation,
fed from the robot's reported desired twist `O_dP_EE_c`, elbow `elbow_c` and its rate `delbow_c`,
and from the last command sent. A stop is therefore the same computation in simulation and on the
robot:
- the session returns `franka::MotionFinished` in the first period whose reported desired state
  is at rest (`rest_velocity`);
- the status is `finished` after `finish()`, or `stopped` after `stop()` or an underrun
  (`MOTION_UNDERRUN`);
- it ends with `fault` ("the stop did not reach rest") if rest takes more than
  `max_stop_periods` after the ramp;
- a queue that ends at rest gives an empty ramp: the motion finishes one period later.

Unlike `CartesianMotion.run(..., finish=True)`, which faults when its last command leaves the arm
moving, a session stops a moving arm and then finishes.

The stop commands the elbow, continuing the desired one, even in a motion that commanded none, as
`CartesianMotion::stop()` does. libfranka 0.9.2 accepts an elbow per message (`valid_elbow`); how
the robot treats one appearing mid-motion is a question for #7.

**The trace.** Each period gives one row (`drain()`):
- **sent:** `values` (a pose, or a twist in the first 6), `elbow` and `has_elbow`, and `index`,
  the queued command, or -1 for a stop's command;
- **reported by the robot:** `q`, `dq`, `q_d`, `dq_d`, `O_T_EE`, `O_T_EE_c`, `O_dP_EE_c`,
  `elbow_c`, `delbow_c`, `tau_J`, `tau_ext`, `wrench_ext`, `robot_mode`, the collision flags and
  `success_rate`;
- **flags:** `MOTION_REST` (a stop's command), `MOTION_UNDERRUN`, `MOTION_PERIOD_GAP`,
  `MOTION_LAST`.

**Offline.** `hardware.run_simulated(session, cartesian_motion, data)` (C++ `run_simulated`)
stands in for libfranka and the robot, as for joint motions.
[tests/test_cartesian_session.py](../tests/test_cartesian_session.py) runs each case natively and
through a session from the same state. In every native period the command, published command,
published elbow, `O_T_EE_c`, `q_d`, `q` and `dq` must be equal bitwise; a mismatch names the
first differing field and period. Cases:
- pose and velocity, translation and rotation, with the tool translated and rotated;
- a twist and its reverse;
- an elbow sweep;
- stops followed by a second motion;
- underrun and finishing while moving, each equal to a native stop at that period;
- refusals, the rest limit, invalid input, a robot fault and trace drops.

[tests/franka_adapters](../tests/franka_adapters/main.cpp) runs the code `FrankaRobot` runs each
period ([src/franka_adapters.hpp](../src/franka_adapters.hpp)) against libfranka 0.9.2's own
`RobotState`, `CartesianPose` and `CartesianVelocities`, compiled from the release tarball:
- every period's simulated state is written into a `RobotState`, read back, and each command
  built into libfranka's type;
- the motion and the session's trace must equal `run_simulated`'s bitwise (time within 1e-9 s);
- every pose passes libfranka's `isHomogeneousTransformation` and every elbow its
  `isValidElbow`;
- start refusals and `run_cartesian_session`'s order and error handling are checked on a fake
  robot.

[examples/downstream/cartesian_motion.cpp](../examples/downstream/cartesian_motion.cpp) checks the
agreement in C++. Built with `-DMJF_LIBFRANKA=ON`, it is also `cartesian_motion_franka`, which
runs `--hardware HOST --case pose|velocity` on a robot.

**What needs the robot (#7):**
- the robot's own `O_T_EE` and inverse kinematics against the model's;
- how its joint impedance controller tracks the desired joints;
- how long a stop takes;
- how an elbow appearing in a stop is treated;
- how errors arrive.

## Torque laws on a robot

A `TorqueSession` ([torque_session.hpp](../include/mj_franka/torque_session.hpp), #49) runs a
native torque law on a Panda through libfranka's torque control. A `TorqueLaw`
([torque_law.hpp](../include/mj_franka/torque_law.hpp)) is the entry point for your own law: it
maps one period's observation and one period's target to a task torque. The shipped
`CartesianImpedanceLaw` is libfranka 0.9.2's Cartesian impedance example, the same function that
`CartesianImpedance` ([impedance.md](impedance.md)) runs in simulation.

```cpp
mj_franka::CartesianImpedanceLaw law(mj_franka::compliance_gains({600, 600, 150}, {10, 10, 10}));
mj_franka::TorqueSessionConfig config;               // libfranka's filter and limiter on
config.NE_T_EE = tool;                               // set on the robot with setEE
mj_franka::TorqueSession session(law, config);
session.submit(targets.data(), 16, n);               // n targets O_T_EE_d, 16 column-major each
session.finish();
mj_franka::FrankaRobot robot(host, "panda");
mj_franka::SessionStatus status = robot.run(session);
```

**Writing a law.** Derive from `TorqueLaw`:
- `target_width()`: the doubles in one period's target, 1 to 32;
- `torque(observation, target, tau)`: the task torque, 7 values in N m. It runs inside the
  real-time loop once per period, so it must not allocate, lock, throw, call Python or block;
- optionally `rest_target` (what to hold while ending; by default the last target),
  `check_target` (rejects a target at `submit`) and `check_start` (refuses the start).

[examples/downstream/torque_law.cpp](../examples/downstream/torque_law.cpp) defines
`JointHoldLaw`, a joint-space PD law with libfranka's joint impedance example's gains. A Python program can configure and queue targets for a C++ law, but cannot be the law:
the law runs in libfranka's real-time loop, where Python cannot.

**The observation**, the same in simulation and on a robot. Frames are `CartesianMotion`'s: O is
the base and EE = F · `F_T_NE` · `NE_T_EE`. Matrices are column-major.

| Field | Meaning | On a robot | In simulation (`run_simulated`) |
|---|---|---|---|
| `q`, `dq` | measured joints (rad, rad/s) | `RobotState` | the arm's state |
| `O_T_EE` | the end effector pose | `RobotState::O_T_EE` | the robot model's kinematics (`src/panda_kinematics.hpp`) |
| `O_J_EE` | the zero Jacobian, 6 × 7: rows [v; ω], at the EE origin, in O | `Model::zeroJacobian(Frame::kEndEffector)` | the same kinematics |
| `coriolis` | Coriolis and centrifugal torque (N m) | `Model::coriolis` | `TorqueControl::coriolis` |
| `tau_J`, `tau_J_d`, `tau_ext` | measured, last published, external torque, without gravity | `RobotState` | `TorqueControl`'s applied and published torque, the reflex's load |
| `wrench_ext` | the external wrench estimate | `O_F_ext_hat_K` | the reflex's load |
| `q_d`, `dq_d`, `O_T_EE_d` | the desired state the robot reports | `RobotState` | with a motion generator (a `Motion` or `CartesianMotion` with an external torque, [motion.md](motion.md#with-an-external-torque)), its desired state after the last period; zero in a `TorqueSession`'s `run_simulated` |

**Who adds what.**
- **Gravity:** the robot. In simulation, the model's gravity compensation ([torque.md](torque.md)).
- **Coriolis:** the session adds `observation.coriolis` to the law's torque when `add_coriolis`
  (the default), as libfranka's examples do.
- **Payload:** the robot's, set in Desk or with `setLoad`. The session does not set it.
- **Filtering and rate limiting:** libfranka's, from `config.torque.limit_rate` and
  `cutoff_frequency` (its defaults: on, 100 Hz), passed to `robot.control`. `TorqueControl` models
  them bitwise ([torque.md](torque.md)).
- **Keep the limiter on.** The robot refuses a torque that changes by more than 1 N m in one
  period (`controller_torque_discontinuity`, [torque.md](torque.md), #134). With the limiter
  off, a stop or an underrun can make the law's torque jump to the rest target's: on #29's
  Cartesian impedance trace in free space, a stop after 300 periods of a 10 cm move jumps by
  2.05 N m and an underrun by 1.05 N m, and both end the session with `fault`
  (`tests/test_torque_session.py`, `rate`). With the limiter on, both end `stopped`.

There are three torques:
- **requested:** what `step` returns, the law's torque plus Coriolis;
- **published:** libfranka's filter and limiter output, which the robot reports as `tau_J_d` the
  next period;
- **applied:** what the robot's joints produce, measured as `tau_J`.

**The libfranka call.** `FrankaRobot::run(TorqueSession&)` uses `run_torque_session`:
1. it reads the robot's state and starts the session; a refused start changes nothing on the
   robot;
2. it calls `setCollisionBehavior` with `joint_reflex_nm` and `cartesian_reflex`, then
   `setEE(NE_T_EE)`;
3. it runs `robot.control(callback, limit_rate, cutoff_frequency)`, the callback returning
   `franka::Torques`. Each period it builds the observation from `RobotState` and `franka::Model`.

A libfranka exception ends the session with `reflex` or `fault` and its message, as for the other
sessions.

**Starting.** A session refuses to start:
- with no target queued;
- with a non-finite observation;
- when the robot's `F_T_NE` differs from `config.F_T_NE` by more than 1e-9 in any element (or
  from its float32 rounding: the FR3 sends its state as float32);
- when the law's `check_start` refuses. It sees the observation with `O_T_EE` taken under the
  session's `NE_T_EE`, since `setEE` comes after the start. `CartesianImpedanceLaw` refuses a
  first target more than `alignment_translation` (1 cm) or `alignment_rotation` (0.01 rad) from
  the measured pose; `JointHoldLaw` refuses one more than 0.05 rad from a measured joint.

`submit` refuses, queueing nothing: a width other than the law's, a non-finite value, and a target
the law's `check_target` rejects (for `CartesianImpedanceLaw`, one that is not a homogeneous
transform).

**Ending.** Each period uses the next queued target until `stop()` is called or the queue runs
out, with or without `finish()`. From then on the session holds the law's rest target, computed
once in that period. For `CartesianImpedanceLaw` that is the measured pose; by default it is the
last target.
- the session returns `franka::MotionFinished` in the first period in which every measured joint
  speed is at most `rest_velocity` (0.01 rad/s);
- the status is `finished` after `finish()`, or `stopped` after `stop()` or an underrun
  (`MOTION_UNDERRUN`);
- it ends with `fault` ("the stop did not reach rest") if rest takes more than
  `max_stop_periods` (3000);
- a non-finite torque from the law ends it at once with `fault` ("the law's torque is not
  finite"). The last command repeats the previous finite torque, since libfranka rejects a
  non-finite one.

**The trace.** Each period gives one row (`drain()`):
- **sent:** `target` (the first `target_width` values), `index` (the queued target, or -1 for the
  rest target), `tau_task` (the law's) and `tau` (requested);
- **reported by the robot:** `q`, `dq`, `coriolis`, `tau_J`, `tau_J_d`, `tau_ext`, `O_T_EE`,
  `wrench_ext`, `robot_mode`, the collision flags and `success_rate`;
- **flags:** `MOTION_REST` (the rest target), `MOTION_UNDERRUN`, `MOTION_PERIOD_GAP`,
  `MOTION_LAST`.

**Offline.** `hardware.run_simulated(session, torque_control, data)` (C++ `run_simulated`)
stands in for libfranka and the robot. [tests/test_torque_session.py](../tests/test_torque_session.py)
runs #29's frozen contact trace natively with `CartesianImpedance` and through a session of
`CartesianImpedanceLaw` from the same state:
- cases: d5 (5 cm past the plate), o45 (the oblique compliance frame) and the reflex case, with
  #29's tool and with libfranka's filter and limiter off as in its reference; d5 again with
  libfranka's defaults;
- the requested torque must agree within 1e-12 N·m on all seven joints in every period; it is
  bitwise equal;
- published and applied torque, `q`, `dq` and the reflex's load must be equal bitwise;
- lifecycle checks: finish, stop, underrun, the rest limit, refusals, invalid input, a mismatched
  filter and trace drops.

[tests/franka_adapters](../tests/franka_adapters/main.cpp) runs the code `FrankaRobot` runs each
period against libfranka 0.9.2's own `RobotState` and `Torques`, with `franka::Model` replaced by
the robot model's kinematics and the simulation's Coriolis (`franka::Model` needs a robot's model
library):
- the control and the session's trace must equal `run_simulated`'s bitwise, for Cartesian
  impedance (finished, and stopped) and for a law that turns NaN (fault);
- the observation, `step` and the command make no C++ allocation in any period;
- start refusals and `run_torque_session`'s order and error handling are checked on a fake robot.

[examples/downstream/torque_law.cpp](../examples/downstream/torque_law.cpp) checks `JointHoldLaw`
natively and through a session in C++. Built with `-DMJF_LIBFRANKA=ON`, it is also
`torque_law_franka`, which runs `--hardware HOST` on a robot.

**What needs the robot (#7):**
- the robot's `O_T_EE`, Jacobian and Coriolis against the model's;
- how the arm responds to the applied torque, and the payload;
- how long the end at rest takes;
- how errors arrive.

## The FR3 (libfranka 0.21.3)

`mj_franka_hardware` builds against exactly two libfranka releases (#95). Configuring
`-DMJF_LIBFRANKA=ON` against any other fails, naming the version found
(`tests/fr3_hardware/version_gate.py` checks 0.9.2 and 0.21.3 accepted, 0.17.0, 0.9.1 and 0.21.2
refused).

`FrankaRobot(host, robot, enforce_realtime)` names the robot, `"panda"` or `"fr3"`. Before
connecting, it throws `std::invalid_argument` for another name, or when the build's libfranka is
not that robot's. After connecting, before any command or setting, it throws
`std::runtime_error` if the robot's server version is not the robot's (5 for the Panda, 10 for the
FR3) or, with libfranka 0.21.3, if the URDF the robot serves does not name it `fr3`
(`FrankaInfo::served_robot`). The session types are the same for both robots. `recover()` runs
libfranka's `automaticErrorRecovery`, so that a session can follow a reflex on the same
connection. `callback_ns()` holds each control callback's duration from the last run.

| Robot | libfranka | Robot server (protocol) | Robot system |
|---|---|---|---|
| Panda (FER) | 0.9.2 | 5 | not recorded here (#7) |
| FR3 | 0.21.3 | 10 | 5.9.0 or later |

**The FR3's pin.**

| Item | Value |
|---|---|
| libfranka | 0.21.3, tag commit `85912fe02258d8cb811d3eff1f11e52ce89e3217`; source tarball sha256 `6c89ecae9809afb5d4fe932a54bc24c8c9ce673c4c85186bd8d56e7ce1ebf4c0` (the pin `tests/motion_libfranka` already uses) |
| libfranka-common (`research_interface`) | `2e090a65e51c94a98f9fc82b6ec3d1aa54d0f85f`; the source tarball leaves `common/` empty |
| Binary | the release's `libfranka_0.21.3_noble_amd64.deb`, sha256 `3d7669eba43a8fe628dd6e85c28ea9da799f78850c873770a874c06774558d72`. It depends on `libpoco-dev`, `libfmt-dev` and `libeigen3-dev`; `libfranka.so.0.21.3` needs Ubuntu 24.04's Poco (soname 80) and fmt 9, and links Pinocchio statically. Its CMake package needs `fmt`. |
| Protocol | robot server 10 (`research_interface::robot::kVersion`), gripper server 3. A server of another version answers `kIncompatibleLibraryVersion`, and libfranka throws `IncompatibleVersionException`. |
| Robot identity | at connect, libfranka fetches the robot's URDF (`Robot::getRobotModel()`); libfranka's `test/fr3.urdf` and franky-sim's served URDF name the robot `fr3`. |
| Offline model | `franka::Model(urdf)` (libfranka marks it internal) builds the dynamics model with no robot. Used only in tests. |
| Torque shaping | the low-pass filter (when the cutoff is below 1000 Hz), then `limitRate` against `tau_J_d`, as in 0.9.2 |

**Assumed, not observed.** The protocol (server 10) and the system version (5.9.0 or later) come
from libfranka 0.21.3's `docs/compatibility_matrix.rst`. No FR3 has been connected: the served
URDF name, the system version and `serverVersion()` on the lab's robot are pending (#18).

| Observed on a robot | Value |
|---|---|
| `serverVersion()` | pending (#18) |
| Robot system version | pending (#18) |
| Served URDF `<robot name>` | pending (#18) |

**Offline qualification.** `tests/franka_adapters/fr3.cpp` runs every session type on the FR3
model through libfranka 0.21.3's own types (`control_types`, `duration`, `errors`,
`rate_limiting`, `lowpass_filter`) and compares each period with `run_simulated` or
`run_recorded`. It also writes two fixtures (`tests/data/fr3_hw`, Linux x86-64 bytes, regenerated
and checked by `tools/make_fr3_hw_fixtures.py`). `tests/fr3_hardware/model.cpp` replays them with
libfranka's own `franka::Model` built from `test/fr3.urdf`.

- The stand-in model's Coriolis moves the fingers; `franka::Model` treats the hand as rigid. Against
  MuJoCo's rigid-hand Coriolis (fixture column `coriolis_rigid`), `franka::Model` agrees within
  2.5e-14; against the stand-in's, it differs by up to 1.1e-4 N·m.
- mj_franka's own code in the callback allocates nothing; this is gated, with the Model's calls
  counted apart. libfranka 0.21.3's `franka::Model` itself allocates inside the callback:
  `coriolis` once per call and `zeroJacobian` 130 times per call (Pinocchio, linked into
  `libfranka.so`). This is a known property of that libfranka release, measured and reported by
  `tests/fr3_hardware/model.cpp`, not gated: every torque session on the FR3 calls both each period.
- On the FR3, a joint position motion stopped at period 300 of the test case faults with
  `motion_finished_while_moving` in both paths; the test stops it at 700.

**End to end against the served FR3.** `tests/fr3_hardware/e2e.py` runs `fr3_e2e` (C++,
`FrankaRobot` with libfranka 0.21.3, no Python in the process) against `mj_franka.fci_franky_sim`
in lockstep, realtime off. Cases: timed targets to the finish, a `stop()` from another thread, a
press onto a table ending in the reflex, then `recover()` and a second session on the same
connection, joint position and velocity, Cartesian pose and velocity, and Cartesian impedance.
In each, every state the session read equals the served state rounded to float32; for the
torque sessions, every command the server received is libfranka's rate limiting of the session's
torque and nothing else, and the server shapes nothing; the timed sessions' traces replay through
`run_recorded` bitwise; `fci.replay` repeats every served run bitwise. A Panda `FrankaRobot`, and
an FR3 serving a URDF named `ur5`, are refused with no Move and no setting. Planted defects
(gravity added in the server, a second filter in the server, a stale state) are each detected.
This run found that a session's `F_T_NE` check refused every Cartesian and torque session on the
FR3, whose float32 state carries the Hand's `F_T_NE` 1.2e-8 off; the check now also accepts the
float32 rounding. Callback durations, success rates and period gaps are recorded per run but
not gated: lockstep on a hosted runner says nothing about 1 kHz on a robot.

## What has been checked

| Claim | Robot | Versions | Evidence |
|---|---|---|---|
| The session's `q_ref` equals the simulated `ctrl` bitwise, and `tau` equals the simulated torque (bitwise observed; the tolerance is 1e-12 N·m), on the packaged Panda's contact and free edges on a table, 1 ms, 10 steps per tick (on the frozen reference's edges until 3c17027) | simulated | MuJoCo 3.14.0: Linux x86-64 and macOS arm64 | `hardware` ctest |
| The same on the packaged Panda, on the example's sequence | simulated | MuJoCo 3.14.0: Linux x86-64 bitwise; macOS arm64 within 2.3e-13 N·m (the wheel fuses the servo bias's multiply-adds) | `tests/test_franky.py` |
| Period gaps, underrun hold, finish, stop, reflex, refused starts (including a non-finite joint reading), allocation-free `step` | simulated, scripted | as above | `hardware` ctest, report JSON |
| `run_session` order: no setting changes on a refusal; setup and control-loop errors become `fault` or `reflex` with the robot's message | a fake robot | none | `hardware` ctest, case `setup` |
| `mj_franka_hardware` builds and a program using `FrankaRobot` links and loads | none (never connected) | libfranka 0.9.2, Poco 1.12.5p2, Linux x86_64 gcc 13.3 | siddh runs `20261209T040017Z-libfranka`, `20261209T040116Z-libfranka-probe` |
| The franky frontend issues the session path's commands bitwise, agrees with native MuJoCo before transport, and in closed loop equals a one-period-delay rollout bitwise; finish, stop, reflex, fault and refusal | offline stand-in for franky (`franky_offline`), recorded and simulated observations | MuJoCo 3.14.0, Python 3.12; macOS arm64 and Linux x86-64 | `tests/test_franky.py` ([above](#offline-qualification)); siddh run `20261210T011137Z-franky-frontend`; its reports are byte-identical to those of the earlier runs `20261210T010602Z` and `20261210T010906Z` |
| The motions the franky frontend builds have its declared settings | none (no robot connected) | franky-control 2.1.0+libfranka.0.9.2, Linux x86-64 | `tests/test_franky.py`, `franky` section |
| A `MotionSession` hands each command to libfranka unchanged, and run with `run_simulated` agrees bitwise with the native `Motion` on every case; underrun, refused start, finishing while moving, rest limit, robot errors and trace drops | simulated | MuJoCo 3.14.0, macOS arm64 and Linux x86-64 | `tests/test_motion_session.py`; `examples/downstream/joint_motion.cpp` |
| The motion session's libfranka backend (`FrankaRobot::run(MotionSession&)`) builds, and `joint_motion_franka` links, loads and runs its offline path | none (never connected) | libfranka 0.9.2, Poco 1.12.5p2, Linux x86_64 gcc 13.3 | siddh run `20261210T024832Z-motion-session` |
| A `CartesianSession` hands each command to libfranka unchanged, and run with `run_simulated` agrees bitwise with the native `CartesianMotion` on every case, including the tool, the elbow, stops, a second motion, underrun and finishing while moving; refusals, the rest limit, invalid input, robot errors and trace drops | simulated | MuJoCo 3.14.0, macOS arm64 and Linux x86-64 | `tests/test_cartesian_session.py`; `examples/downstream/cartesian_motion.cpp` |
| The Cartesian backend's per-period code (`src/franka_adapters.hpp`) carries state and commands through libfranka's own types bitwise; start refusals; `run_cartesian_session`'s order and errors | a fake robot, libfranka 0.9.2's types | libfranka 0.9.2 sources (control_types, duration, errors), macOS arm64 and Linux x86-64 | `tests/franka_adapters` |
| The Cartesian backend (`FrankaRobot::run(CartesianSession&)`) builds, and `cartesian_motion_franka` links, loads and runs its offline path | none (never connected) | libfranka 0.9.2, Poco 1.12.5p2, Linux x86_64 gcc 13.3 | siddh run `20261211T055839Z-cartesian-session` |
| A `TorqueSession` of `CartesianImpedanceLaw`, run with `run_simulated`, requests the native `CartesianImpedance`'s torque bitwise (tolerance 1e-12 N·m) on #29's contact trace with its tool, the oblique compliance frame and the reflex, filter and limiter off and on; published and applied torque, `q`, `dq` bitwise; finish, stop, underrun, the rest limit, refusals, invalid input and trace drops | simulated | MuJoCo 3.14.0, macOS arm64 and Linux x86-64 | `tests/test_torque_session.py`; `examples/downstream/torque_law.cpp` (`JointHoldLaw`) |
| The torque backend's per-period code (`src/franka_adapters.hpp`) carries state, the model's Jacobian and Coriolis, and the torque through libfranka's own types bitwise, with no allocation; start refusals; `run_torque_session`'s order and errors | a fake robot and model, libfranka 0.9.2's types | libfranka 0.9.2 sources (control_types, duration, errors), macOS arm64 and Linux x86-64 | `tests/franka_adapters` |
| The torque backend (`FrankaRobot::run(TorqueSession&)`) builds, and `torque_law_franka` links, loads and runs its offline path | none (never connected) | libfranka 0.9.2, Poco 1.12.5p2, Linux x86_64 gcc 13.3 | siddh run `20261211T061650Z-torque-law` |
| `mj_franka_hardware` configures only against libfranka 0.9.2 or 0.21.3, and an installed build is found with `find_package(mj_franka COMPONENTS hardware)`; `FrankaRobot(host, "fr3")` refuses `"panda"` and unknown names before connecting, and the wheel needs no libfranka, Poco or fmt | none (never connected) | libfranka 0.21.3 `.deb`, Ubuntu 24.04 x86-64 | `tests/fr3_hardware/version_gate.py`, `consumer.cpp`; CI job `fr3-libfranka` (run 50196228250) |
| Every session type on the FR3 carries state and commands through libfranka 0.21.3's types bitwise against `run_simulated` or `run_recorded`, with the torque shaping as libfranka applies it; planted defects (Coriolis omitted, stale state, filter on, wrong `F_T_NE`, allocation) detected | simulated | libfranka 0.21.3 sources, MuJoCo 3.14.0, macOS arm64 and Linux x86-64 | `tests/franka_adapters/fr3.cpp`; CI job `fr3-libfranka`; siddh run `20261218T012135Z-i95-fixtures` |
| `franka::Model` (0.21.3, `test/fr3.urdf`) matches MuJoCo's FR3: Jacobian within 1.03e-15, rigid-hand Coriolis within 2.5e-14, task torque within 9.1e-15; a law that subtracts gravity computed with the earth vector is detected | none (offline model) | libfranka 0.21.3 `.deb`, Ubuntu 24.04 x86-64 | `tests/fr3_hardware/model.cpp`; CI run 50200888624 |
| mj_franka's code in the FR3 callback allocates nothing, `franka::Model`'s calls excluded; a planted allocation is detected | none (offline model) | libfranka 0.21.3 `.deb`, Ubuntu 24.04 x86-64 | `tests/fr3_hardware/model.cpp`; CI run 50217144950 |
| `FrankaRobot` with libfranka 0.21.3 runs every session type against a served FR3: states equal the served ones rounded to float32, libfranka's limiter is the only torque shaping, recorded and native replays are bitwise, reflex then `recover()` then a second session, a stop; a Panda profile and a wrong served robot are refused before any command; three planted defects detected | served (mj_franka.fci_franky_sim, lockstep, realtime off) | libfranka 0.21.3 `.deb`, franky-sim `3b2423f`, Ubuntu 24.04 x86-64 | `tests/fr3_hardware/e2e.py`; CI run 50238923360 |
| `franka::Model` (0.21.3) allocates nothing in the callback | **refuted**: once per `coriolis` call, 130 times per `zeroJacobian` call (measured, not gated) | libfranka 0.21.3 `.deb` | `tests/fr3_hardware/model.cpp`; CI runs 50200888624, 50217144950 |
| Commands on a physical Panda, through either frontend | **untested on hardware** | robot, firmware and libfranka unknown | trials are #7 |

Out of scope here: the gripper (follow-up under #7) and moving the arm to a start pose beyond
the alignment check. The FR3 is covered [above](#the-fr3-libfranka-0213).
