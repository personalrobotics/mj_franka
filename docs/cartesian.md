# Cartesian motion generators

`mj_franka.CartesianMotion` (C++ `mj_franka::CartesianMotion`,
`include/mj_franka/cartesian_motion.hpp`) runs the Panda's Cartesian-pose and Cartesian-velocity
motion generators in native MuJoCo (#28). A libfranka program returns `franka::CartesianPose` or
`franka::CartesianVelocities` from its control callback, once per 1 ms period, optionally with an
elbow. A `CartesianMotion` takes the same command per period.

**What is reference and what is model.** This is the split of the
[joint motion generators](motion.md), with one more modeled part:
- **libfranka 0.9.2 (reference).** It turns each command into the published command the robot
  receives: its Cartesian low-pass filter and rate limiter. A `CartesianMotion` reproduces this
  bitwise. The FR3 profile follows libfranka 0.21.3 instead
  ([fr3.md](fr3.md#rate-limiting-libfranka-0213)).
- **The robot (simulation model).** Its firmware turns the published pose into desired joints with
  its own inverse kinematics, checks them, tracks them with its internal controller, and stops.
  All of that is closed. Everything below that the robot does is a simulation model, chosen to be
  plausible and declared here. It has not been compared with a Panda (#7). Every trajectory these
  motions produce is a **simulation reference**.

**Three different things.** This page is the first:
- **Cartesian pose tracking:** a Cartesian motion generator, the robot's inverse kinematics, and
  its joint impedance controller. That is `CartesianMotion`.
- **Cartesian impedance:** the robot's internal Cartesian impedance controller, under a
  Cartesian (or joint) motion generator. A declared model (#96):
  [motion.md](motion.md#under-the-internal-cartesian-impedance-controller).
- **Client-side inverse kinematics:** your own IK, sending joint positions. That is a joint
  motion ([motion.md](motion.md)); the robot never sees a pose.

A `CartesianMotion` can also run with an external torque law instead of the internal controller
(`CartesianConfig.external_torque`), as libfranka's `joint_impedance_control` example does:
[motion.md](motion.md#with-an-external-torque).

## Use

```python
import mujoco, numpy as np, mj_franka

model = mj_franka.models.load("panda")                       # 1 ms timestep
panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

config = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)
config.NE_T_EE = tool                     # 4 x 4; libfranka's setEE (identity by default)
motion = mj_franka.CartesianMotion(panda, config)
motion.start(data)                        # desired state: the measured pose, at rest
O_T_EE = motion.forward(data.qpos[:7])    # 4 x 4, the robot model's kinematics
trace = motion.run(data, poses)           # n x 4 x 4 poses; the last one finishes the motion
trace = motion.run(data, poses, elbows)   # with n x 2 elbows [q3, sign]
motion.stop()                             # interrupt: the next periods bring the arm to rest
```

A velocity motion (`CartesianType.VELOCITY`) takes `n × 6` twists instead. `step(data, command,
elbow=None, finished=False)` runs one period. `capture(data)` and `restore(data, checkpoint)` save
and restore the world, the internal controller and the motion's whole state; continuing from a
restored checkpoint is bitwise the same as continuing from the captured state. In C++,
`capture_into` reuses a checkpoint's buffer. `CartesianMotionPool` runs batches from one
([rollout.md](rollout.md), #100).

`run` returns per-period arrays. Poses are `n × 4 × 4`, row-major as NumPy reads them; twists are
`n × 6`:
- **published commands:** `command`, `published`, `elbow` (an elbow was commanded),
  `elbow_command`, `elbow_published`;
- **the desired state:** `O_T_EE_c`, `O_dP_EE_c`, `O_ddP_EE_c`, `elbow_c`, `delbow_c`,
  `ddelbow_c`, and from the inverse kinematics `q_d`, `dq_d`, `ddq_d`, `ik_iterations`,
  `ik_residual`;
- **measured:** `q`, `dq`, `tau`, and `O_T_EE`, the end effector of the measured joints;
- **termination:** `period`, `time`, `flags`, `status`; `motion.status()` and `motion.reason()`.

[examples/cartesian_motion.py](../examples/cartesian_motion.py) runs recorded sequences of both
kinds ([guide](guide.md#cartesian-pose-and-velocity-commands)).

## Frames and units

libfranka's, in metres, radians and seconds:
- **O**, the robot base: the `link0` frame, which is the packaged model's world origin.
- **F**, the flange: after joint 7, 0.107 m along its z axis (Franka's DH table).
- **NE**, the nominal end effector: `F_T_NE`, set in Desk on a robot. The default is the Franka
  Hand's: −π/4 about z, then 0.1034 m along z. The packaged model's `hand` body has that rotation.
- **EE**, the end effector: `NE · NE_T_EE`, where `NE_T_EE` is libfranka's `Robot::setEE`,
  identity by default.

`F_T_NE` and `NE_T_EE` are `CartesianConfig` fields: 4 × 4 in Python, 16 column-major values in
C++, as in libfranka. A transform that is not homogeneous is refused.

- **Pose command `O_T_EE`:** the EE frame in O, a homogeneous 4 × 4 transform.
- **Velocity command `O_dP_EE`:** `[vx, vy, vz, ωx, ωy, ωz]`: the velocity of the EE origin (m/s)
  and the angular velocity (rad/s), both expressed in O.
- **Elbow (optional, per period):** `[q3, sign]`. q3 is joint 3's position (rad); the sign is +1
  or −1 for q4 above or below the Panda's `q_elbow-flip` = −0.467002423653011 rad. Without an
  elbow the robot keeps its current one.

## One period

Δt = 1 ms. The robot's desired state before the period is `O_T_EE_c`, `O_dP_EE_c`, `O_ddP_EE_c`,
`elbow_c`, `delbow_c`, `ddelbow_c` (libfranka's `RobotState` names) and `q_d`, `dq_d`, `ddq_d`.

1. **The published command (libfranka 0.9.2, reference).** This is `ControlLoop::convertMotion`
   for `CartesianPose` and `CartesianVelocities`, against the desired state above:
   - **Pose:** `cartesianLowpassFilter` (translation blended, rotation slerped), when
     `cutoff_frequency` is below 1000 Hz (default 100); then, with `limit_rate` (default on),
     `limitRate` for poses: the twist from the last desired pose, limited in translation and in
     rotation (velocity, acceleration, jerk; the rotation limits scaled by 0.99), integrated back
     into a pose.
   - **Velocity:** `lowpassFilter` per component, then `limitRate` for twists.
   - **Elbow:** the scalar filter and limiter on q3 against `elbow_c`, `delbow_c`, `ddelbow_c`.
   - **The limits** are libfranka's: translation 2 m/s, 13 m/s², 6500 m/s³; rotation 2.5 rad/s,
     25 rad/s², 12500 rad/s³; elbow 2.175 rad/s, 10 rad/s², 5000 rad/s³; each less 1e-3, the
     velocities less three periods of maximum acceleration as well. libfranka's translational
     velocity cap is therefore about 1.96 m/s, above the robot's 1.7 m/s.
   - **An invalid command** ends the motion with status fault and libfranka's message, where
     libfranka would throw: a non-finite command, a pose that is not a homogeneous transform, an
     elbow sign other than ±1.

   [src/franka_rate.hpp](../src/franka_rate.hpp) is libfranka's code, ported (Apache-2.0).
2. **The desired Cartesian state (model).**
   - **Pose:** `O_T_EE_c` is the published pose. `O_dP_EE_c` is its twist from the last pose,
     with libfranka's own formula (the translation difference over Δt; the angle-axis of
     `R_c R⁻ᵀ` over Δt).
   - **Velocity:** `O_dP_EE_c` is the published twist; `O_T_EE_c` is the last pose moved by it,
     integrated as libfranka's limiter integrates (translation `v Δt`; rotation `exp(ω Δt)` by
     Rodrigues).
   - `O_ddP_EE_c`, `delbow_c` and `ddelbow_c` are differences over Δt. `elbow_c` is the published
     elbow, or the last one.
3. **The robot's Cartesian checks (model),** at Franka's documented Panda limits. The norms of the
   twist's translation and rotation and the elbow's rate:

   | Check | Reason |
   |---|---|
   | velocity over 1.7 m/s or 2.5 rad/s | `cartesian_motion_generator_velocity_limits_violation` |
   | acceleration over 13 m/s² or 25 rad/s² | `cartesian_motion_generator_velocity_discontinuity` |
   | jerk over 6500 m/s³ or 12500 rad/s³ | `cartesian_motion_generator_acceleration_discontinuity` |
   | elbow over 2.175 rad/s, 10 rad/s² or 5000 rad/s³ | `cartesian_motion_generator_elbow_limit_violation` |
4. **The robot's inverse kinematics (model).** The robot's own IK is closed. The model finds
   `q_d` with `FK(q_d) = O_T_EE_c` and `q_d[2] = elbow_c[0]`:
   - **Kinematics:** Franka's DH parameters, then `F_T_NE · NE_T_EE`. They are independent of
     MuJoCo's arithmetic; `tests/test_cartesian.py` checks them against MuJoCo's frames.
   - **Solver:** Newton's method on the six joints other than q3, started from the last `q_d`,
     each step a column-pivoting QR least-squares solve of the 6 × 6 Jacobian. It stops when the
     pose error is at most 1e-12 (m and rad, max-norm); after 20 steps without that it is a
     fault, "no inverse kinematics solution near the desired joints (model)". In the examples it
     takes at most 3 steps.
   - **Branch continuity.** The redundancy is fixed by the elbow (q3). Every solve starts from the
     previous period's solution, and a period moves the pose at most about 2 mm and 2.5 mrad, so
     Newton stays on the same branch. A jump to another branch would be a joint velocity or
     acceleration far over the limits, which the next check catches. The elbow's sign must stay
     the commanded one: q4 against `q_elbow-flip`, otherwise
     `cartesian_motion_generator_elbow_sign_inconsistent`.
   - `dq_d` and `ddq_d` are differences over Δt.
5. **The robot's joint checks (model),** at the nominal Panda limits, as for a joint motion:

   | Check | Reason |
   |---|---|
   | `q_d` outside the joint range | `cartesian_motion_generator_joint_position_limits_violation` |
   | `dq_d` over the velocity limit | `cartesian_motion_generator_joint_velocity_limits_violation` |
   | `ddq_d` over the acceleration limit | `cartesian_motion_generator_joint_velocity_discontinuity` |

   Franka lists q, dq and ddq as the conditions on a Cartesian motion's IK; the joint jerk is
   reported, not checked.
6. **Tracking (model):** the joint motions' internal joint impedance controller on `q_d` and
   `dq_d`, unchanged ([motion.md](motion.md#one-period), step 4), one physics step, then the
   collision reflex. `O_T_EE` is the forward kinematics of the measured joints.
7. **Finishing (model).** `step(..., finished=True)`, or the last command of `run`, ends the
   motion **finished** if the twist's norms, `|delbow_c|` and every `|dq_d|` are at or below
   `rest_velocity` (default 1e-3); otherwise **fault**, `motion_finished_while_moving`.

Checks 1 to 5 run before the physics step: a period that fails one records the measured state as
it was and applies no torque.

**Start.** `start` sets `q_d` to the measured joints, `O_T_EE_c` to their forward kinematics, the
elbow to (q3, the sign of q4), and every rate to zero.

### Stopping (mj_franka's policy)

The joint motions stop by sending libfranka the rest command, whose rate limiter then decelerates
at the joint limits. For Cartesian motions that does not work: libfranka would decelerate the
pose at the full Cartesian limits (13 m/s², 24.75 rad/s²), and through the inverse kinematics that
exceeds the Panda's joint acceleration limits. A pose held at once faults with
`cartesian_motion_generator_joint_velocity_discontinuity` in its first stopping period.

So `stop()` is mj_franka's client-side stop policy, not libfranka's or the robot's:
- from the next period, the last command's twist and elbow rate are scaled by `cos²(π k / 2N)`,
  k = 1 … N; in pose mode the poses are that twist integrated by libfranka's formula;
- N is the shortest ramp whose peak deceleration, (π/2)·speed/(N Δt), stays within
  `stop_deceleration` (default 1 m/s², 2 rad/s², elbow 2 rad/s²);
- every stopping command takes the ordinary path above (filter, rate limiter, checks);
- after the ramp the motion holds the pose (zero twist) and ends **stopped** once at rest. If
  that takes more than `max_stop_periods` (default 1000) after the ramp, it ends with **fault**.

A robot program would have to do the same: libfranka has no stop of its own for a Cartesian
motion beyond its rate limiter.

### Unreachable and near-limit requests

Nothing special. The rate limiter slows the request; the first check it then fails ends the
motion with that check's reason, and the arm stays within its joint range. In the example, a pose
0.8 m beyond reach ends with `cartesian_motion_generator_joint_velocity_limits_violation` as the
arm straightens. A twist of 1.85 m/s passes libfranka's limiter (cap 1.96 m/s) and ends with
`cartesian_motion_generator_velocity_limits_violation` at the robot's 1.7 m/s.

### Not modeled

- the robot's start-pose check (`cartesian_position_motion_generator_start_pose_invalid`): the
  motion starts from the measured pose;
- torque-based checks.

On a robot, a `CartesianSession` sends the same commands through libfranka
([hardware.md](hardware.md#cartesian-motion-generators-on-a-robot), #50). No Cartesian motion has
run on a Panda (#7).

The flags are the joint motions' (`MOTION_FILTERED`, `MOTION_LIMITED`, `MOTION_STOPPING`,
`MOTION_LAST`). `MOTION_LIMITED` means libfranka's rate limiter changed the twist.

## Evidence

Every trajectory is a simulation reference. The tolerances were declared before the comparisons.

| Claim | Check | Tolerance |
|---|---|---|
| The published command equals libfranka 0.9.2's | `tests/motion_libfranka` builds libfranka's own `rate_limiting.cpp` and `lowpass_filter.cpp` from the 0.9.2 release (SHA-256 pinned) and compares every published pose, twist and elbow: 20,549 periods in 12 Cartesian motions (the example's cases, and spins that hold the rotational limiter at its cap), filter on and off; CI on Linux x86-64 and macOS arm64 | bitwise |
| Frames | the robot model's flange equals MuJoCo's `link7` plus 0.107 m over 1000 random joint vectors | 1e-12 (observed 1.8e-15) |
| A tool frame mistake would show | with the tool turned 30° and offset 6 cm, a pose turned about the EE origin and a twist with ω only keep the EE origin in place | 1e-12 m in `O_T_EE_c`, 1e-11 m in `FK(q_d)` |
| The inverse kinematics solves the desired pose | every period: Newton residual and `FK(q_d)` against `O_T_EE_c`; q3 equals the elbow exactly | 1e-12; 1e-11 |
| Elbow continuity | the pose held while the elbow sweeps q3 ±0.3 rad: the pose stays, `q_d` continuous within the joint limits, the elbow sign constant | 1e-11; the Panda's limits |
| Continuity | joint velocity and acceleration, Cartesian velocity and acceleration, every committed period | the Panda's limits |
| Stop | both stops end stopped and at rest, within the limits | 1e-3 |
| Unreachable, near-limit | the declared fault; the measured joints inside their range | the declared reason |
| Refusals | Cartesian impedance with an external torque, a 2 ms timestep, a non-homogeneous tool; NaN, a non-homogeneous pose, a bad or inconsistent elbow sign, finishing while moving | libfranka's message or error name |
| Tracking | a finished motion ends near `O_T_EE_c` | 1e-3 m, 1e-2 rad |
| Checkpoint | the velocity case captured at period 500; restored siblings A, B, A against the uninterrupted continuation | A: bitwise, every array; B differs |
| Pinned simulation reference | `tests/data/cartesian_reference.json`, written on Linux x86-64: SHA-256 of the published commands, desired state, q_d, q, dq and measured `O_T_EE` of every case, every 10th period, and how it ended | Linux: bitwise. macOS: published and Cartesian desired state 1e-11, `q_d` 1e-10 rad, q 1e-9 rad, dq 1e-7 rad/s, `O_T_EE` 1e-9 |
| The joint motions are unchanged | `tests/test_motion.py`'s pinned trace, `tests/test_motion_session.py`, `motion_libfranka`'s joint cases | bitwise |

**Libfranka's behavior, found while checking it.** A step in the commanded pose or twist is
shaped by libfranka at the full Cartesian limits, which the joint limits cannot follow: it faults
in the first period. With the filter on, libfranka accepts a pose that is not homogeneous, because
its filter re-orthonormalizes it; with the filter off it throws.

**Cost.** `bench/motion_bench.cpp` times a whole motion through `run()` on the packaged Panda at
the 1 ms physics step, one physics step per period: the pose case, the velocity case, and a joint
position motion along the pose case's `q_d`, 2500 periods each. On siddh (Linux x86-64, one
process pinned to one CPU, quiet host), median over 30 repetitions:

| Mode | ns per period (median; quartiles) | Against joint position |
|---|---|---|
| Joint position | 5,283 (5,280–5,287) | 1 |
| Cartesian pose | 8,420 (8,416–8,430) | 1.59 |
| Cartesian velocity | 6,715 (6,710–6,718) | 1.27 |

Commit 902a221, `runs/20261210T050327Z-cartesian` on siddh. The first run, at 76df6d1, gave
1.61 and 1.28.

The Cartesian overhead is the filter, the rate limiter, the inverse kinematics and the forward
kinematics of the measured joints. Timing results belong to that host.

**Physical evidence: none.** No Cartesian motion has run on a Panda, and there is no hardware
frontend for these modes. Physical trials, by robot and system version, are #7.
