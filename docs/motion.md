# Joint motion generators

`mj_franka.Motion` (C++ `mj_franka::Motion`, `include/mj_franka/motion.hpp`) runs the Panda's
joint-position and joint-velocity motion generators in native MuJoCo (#27). A libfranka program
returns `franka::JointPositions` or `franka::JointVelocities` from its control callback, once per
1 ms period. A `Motion` takes the same command per period.

**What is reference and what is model.**
- **libfranka 0.9.2 (reference).** It turns each command into the published command the robot
  receives. A `Motion` reproduces this bitwise. The FR3 profile follows libfranka 0.21.3 instead,
  with position-based velocity limits ([fr3.md](fr3.md#rate-limiting-libfranka-0213)).
- **The robot (simulation model).** Its firmware decides how the desired state follows that
  command, which checks it applies, how its internal controller tracks the desired state, and how
  it stops. It is closed. Everything below that the robot does is a simulation model, chosen to
  be plausible and declared here. It has not been compared with a Panda (#7).

Torque mode (`Controller`, `Session`) is unchanged and independent of this page.

## Use

```python
import mujoco, numpy as np, mj_franka

model = mj_franka.models.load("panda")                       # 1 ms timestep
panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

motion = mj_franka.Motion(panda, mj_franka.MotionConfig(mj_franka.MotionType.JOINT_VELOCITY))
motion.start(data)                        # desired state: the measured joints, at rest
period = motion.step(data, np.full(7, 0.1))   # one 1 ms period: command, then one physics step
trace = motion.run(data, commands)        # n x 7 commands; the last one finishes the motion
motion.stop()                             # interrupt: the next periods bring the arm to rest
```

`run` returns per-period arrays: `period`, `time`, `flags`, `status`, `command`, `published`,
`q_d`, `dq_d`, `ddq_d`, `q`, `dq`, `tau`. [examples/joint_motion.py](../examples/joint_motion.py)
runs recorded sequences of both kinds, an interrupted motion and a switch between motions
([guide](guide.md#joint-position-and-velocity-commands)).

## Supported combinations

| Motion generator | Joint impedance controller | Cartesian impedance controller | With an external torque | On a robot ([hardware](hardware.md#joint-motion-generators-on-a-robot)) |
|---|---|---|---|---|
| Joint position | supported (simulation model) | refused | not offered | libfranka: `MotionSession`, never run on a robot (#7); franky: not supported |
| Joint velocity | supported (simulation model) | refused | not offered | libfranka: `MotionSession`, never run on a robot (#7); franky: not supported |
| Cartesian pose or velocity ([cartesian.md](cartesian.md)) | supported, `CartesianMotion` (simulation model) | refused | not offered | not offered |
| None (torque mode) | `Controller` and `Session`, unchanged | | | `Session` |

"Refused": the constructor throws `std::invalid_argument` (Python: `ValueError`). "Not offered":
there is no API for it. A `Motion` also refuses a model whose timestep is not 1 ms (libfranka's
period) and the affine target mapping.

## One period

Units: rad, rad/s, rad/s², N·m. Δt = 1 ms.

1. **The published command (libfranka 0.9.2, reference).** This is `ControlLoop::convertMotion`
   for `JointPositions` and `JointVelocities`:
   - **Filter:** `lowpassFilter(Δt, command, last, cutoff_frequency)` per joint, where `last` is
     `q_d` (position) or `dq_d` (velocity). It runs only when `cutoff_frequency` is below 1000 Hz;
     the default is 100 Hz.
   - **Rate limiter:** with `limit_rate` (the default), `limitRate(kMaxJointVelocity,
     kMaxJointAcceleration, kMaxJointJerk, ...)` against `q_d`, `dq_d` and `ddq_d`.
   - **The limits** are the nominal Panda limits less `kLimitEps` = 1e-3. The velocity limit is
     reduced further by three periods of maximum acceleration.
   - **A non-finite command** ends the motion with status fault: "the command is infinite or
     NaN". libfranka would throw.

   [src/franka_rate.hpp](../src/franka_rate.hpp) is libfranka's code, ported (Apache-2.0).
2. **The desired state (model).**
   - **Position:** `q_d = q_c`, `dq_d = (q_c − q_d⁻)/Δt`.
   - **Velocity:** `dq_d = dq_c`, `q_d = q_d⁻ + dq_c·Δt` (explicit Euler).
   - **Both:** `ddq_d = (dq_d − dq_d⁻)/Δt`.
3. **The robot's checks (model).** These are the nominal Panda limits (`Config.max_velocity`,
   `max_acceleration`, `max_jerk`) and the joint range. A violation ends the motion with status
   fault, before any physics step, and the reason is libfranka's error name:

   | Check | Reason |
   |---|---|
   | `q_d` outside the joint range | `joint_motion_generator_position_limits_violation` |
   | `dq_d` over the velocity limit | `joint_motion_generator_velocity_limits_violation` |
   | `ddq_d` over the acceleration limit | `joint_motion_generator_velocity_discontinuity` |
   | the jerk `(ddq_d − ddq_d⁻)/Δt` over the jerk limit | `joint_motion_generator_acceleration_discontinuity` |

   With the rate limiter on, a published command stays within these. With it off, a jump faults,
   as it would on the robot.
4. **The internal joint impedance controller (model).**
   - The packaged Panda's position servo is driven at `q_d + (D/K)·dq_d`. It therefore applies
     `clamp(K(q_d − q) + D(dq_d − dq), forcerange)`, using the shipped stiffness K, damping D and
     torque limits.
   - The Coriolis feedforward is added, as in torque mode.
   - MuJoCo clamps the servo's ctrl to the joint range. Near a joint limit, this can only reduce
     the push toward it.
   - The robot's own internal gains and law are not public.
   - One physics step runs. Then comes the collision reflex, exactly torque mode's (thresholds in
     `Config.reflex_thresholds`): status reflex.
   - `JointImpedance` runs this step alone, on a desired state the caller supplies
     (`tests/test_joint_impedance.py` checks that Motion's desired states give Motion's arm
     bitwise, on both robots, through contact to the reflex).
5. **Finishing (model).** `step(..., finished=True)`, or the last command of `run`, ends the
   motion:
   - **finished**, if every `|dq_d|` is at or below `rest_velocity` (default 1e-3 rad/s);
   - otherwise **fault**, `motion_finished_while_moving`.
6. **Stopping (model).** After `stop()`, commands are ignored. Each period sends libfranka the
   rest command, which takes the ordinary path of step 1 (filter, then rate limiter):
   - **position:** the desired position held;
   - **velocity:** zero velocity.

   This is the command a `MotionSession` sends a robot to end a motion, so a stop is the same
   computation in simulation and on the robot. With `limit_rate` off nothing decelerates the
   arm: a stop while moving is the robot's discontinuity fault.

   The motion ends **stopped** once every `|dq_d|` is at or below `rest_velocity`. If that takes
   more than `max_stop_periods` (default 1000), it ends with **fault**. In the example, a stop
   from 0.31 rad/s takes 31 periods.

**Switching between motions.** As in libfranka, a motion's kind cannot change while it runs.
Finish or stop it, then `start` the next one, on the same or another `Motion`, from the current
state. Starting after a reflex is the simulated error recovery.

The period's flags: `MOTION_FILTERED` (the filter ran), `MOTION_LIMITED` (the rate limiter changed
the command's velocity), `MOTION_STOPPING` (stop's period), `MOTION_LAST`.

## Evidence

| Claim | Check | Tolerance |
|---|---|---|
| The published command equals libfranka 0.9.2's | `tests/motion_libfranka` builds libfranka's own `rate_limiting.cpp` and `lowpass_filter.cpp` from the 0.9.2 release (SHA-256 pinned), runs 17,231 periods (the example's cases and seeded sequences that saturate the limiter, filter on and off), and compares every one; CI on Linux x86-64 and macOS arm64 | bitwise |
| Velocity integration | `tests/test_motion.py`: `q_d` is the running sum of the published velocity; the displacement equals the raw commands' integral | bitwise; 1e-9 rad |
| Position passthrough | with the filter off, inside the limits, `q_d` equals the command | 1e-14 rad |
| Continuity | the desired state's velocity, acceleration and jerk, in every case | the nominal Panda limits |
| Tracking | the max \|q_d − q\| is reported; a finished motion ends within it | 1e-3 rad |
| Stop | the interrupted motion ends stopped and at rest | 1e-3 rad/s |
| The motion session hands each command over unchanged | `tests/test_motion_session.py`: every case natively and through a `MotionSession` with `run_simulated` ([hardware](hardware.md#joint-motion-generators-on-a-robot)) | bitwise |
| Refusals and faults | Cartesian impedance, a 2 ms timestep, a jump with the limiter off, NaN, finishing while moving | the declared reason |
| Pinned trace | `tests/data/motion_reference.json`, written on Linux x86-64: the published command, `q_d`, `q` and `dq` of every case, and how it ended | Linux: bitwise (SHA-256). macOS: command and `q_d` 1e-12, q 1e-9 rad, dq 1e-7 rad/s |

**Physical evidence: none.** No motion generator has run on a Panda. The libfranka frontend
(#34) is build-tested and agrees with this page's model offline; its trials, by robot and system
version, are #7. franky has no frontend for these modes
([hardware](hardware.md#joint-motion-generators-on-a-robot)).
