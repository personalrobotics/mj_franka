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

Torque mode (`Controller`, `Session`) is unchanged and independent of this page. A motion
generator can also run with an external torque instead of the internal controller
([below](#with-an-external-torque)).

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
| Joint position | supported (simulation model) | supported, a declared model ([below](#under-the-internal-cartesian-impedance-controller)) | supported, `external_torque` ([below](#with-an-external-torque)) | libfranka: `MotionSession`, never run on a robot (#7); franky: not supported. With an external torque: refused (`MotionSession` throws) |
| Joint velocity | supported (simulation model) | supported, a declared model | supported, `external_torque` | libfranka: `MotionSession`, never run on a robot (#7); franky: not supported. With an external torque: refused (`MotionSession` throws) |
| Cartesian pose or velocity ([cartesian.md](cartesian.md)) | supported, `CartesianMotion` (simulation model) | supported, a declared model | supported, `external_torque` | libfranka: `CartesianSession` ([hardware](hardware.md#cartesian-motion-generators-on-a-robot)), never run on a robot (#7); franky: not supported. With an external torque: refused (`CartesianSession` throws) |
| None (torque mode) | `Controller` and `Session`, unchanged | | | `Session` |

"Refused": the constructor throws `std::invalid_argument` (Python: `ValueError`); the internal
Cartesian impedance controller with an external torque is refused, as libfranka offers no such
control. "Not offered": there is no API for it. On a robot, `MotionSession` and
`CartesianSession` refuse the internal Cartesian impedance controller. Every client and surface,
with its test: [matrix.md](matrix.md). A `Motion` also refuses a model whose timestep is not 1 ms (libfranka's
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

**Checkpoints.** `capture()` (or `capture_into`, which reuses a checkpoint's buffer) and
`restore()` save and restore the whole motion with the world: the internal controller's state,
the desired state, the stop state and the period. Continuing from a restored checkpoint is bitwise
the same as continuing from the captured state. Under the joint impedance controller the layout
is `motion_joint_impedance` ([rollout.md](rollout.md)); a checkpoint of another layout, model or
configuration is refused (`std::invalid_argument`, Python `ValueError`). `MotionPool` runs batches
from one ([rollout.md](rollout.md), #100).

The period's flags: `MOTION_FILTERED` (the filter ran), `MOTION_LIMITED` (the rate limiter changed
the command's velocity), `MOTION_STOPPING` (stop's period), `MOTION_LAST`.

## With an external torque

libfranka's `robot.control(torque_callback, motion_callback)` runs a motion generator and the
client's own torque in one Move: the generator makes the robot's desired state, and the torque
callback, not the internal controller, moves the arm. libfranka's `joint_impedance_control`
example is one: a Cartesian pose generator draws a circle, and its torque law
`K (q_d − q) − D dq` (plus Coriolis) tracks the desired joints the robot reports. A `Motion` or
`CartesianMotion` with `config.external_torque` runs this (#97), with a native torque law
([hardware.md](hardware.md#torque-laws-on-a-robot); `JointImpedanceLaw` is the example's).

```python
from mj_franka import hardware

config = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION)
config.external_torque = True        # also: config.torque (TorqueConfig), config.add_coriolis
motion = mj_franka.Motion(panda, config, hardware.JointImpedanceLaw())
motion.start(data)
trace = motion.run(data, commands, mj_franka.MotionFinish.GENERATOR, targets)  # n x 7 each
```

Each period, both callbacks read the same state, including the desired state after the last
period (the law's observation carries `q_d`, `dq_d` and `O_T_EE_d`):
- **The generator** runs steps 1 to 3 above (or the Cartesian ones): its published command,
  desired state and checks. The filter and limiter are `limit_rate` and `cutoff_frequency`.
- **The law** gives its torque for the period's target, plus Coriolis with `add_coriolis` (the
  default, as libfranka's examples). libfranka's torque filter and rate limiter shape it against
  the last published torque, `tau_J_d` (`config.torque`; libfranka uses one pair of arguments for
  both streams, so set them alike to match a client). A non-finite torque faults, "Commanding
  value is infinite or NaN.", before any physics step.
- **The robot's torque rate check (model).** A published torque that changes faster than
  `Config.max_torque_rate` (the nominal 1000 N·m/s) from the last one faults,
  `controller_torque_discontinuity`, before any physics step. With libfranka's limiter on it
  never trips. Torque mode alone (`TorqueControl`) does not run this check.
- **One physics step** under the published torque, with the model's gravity compensation and no
  internal controller (`TorqueControl`'s step, filters off), then the collision reflex.
- **The finish.** `MotionFinish.GENERATOR` is the motion callback's `franka::MotionFinished`,
  `MotionFinish.CONTROLLER` the torque callback's. Either finishes the motion if every `|dq_d|`
  is at rest (step 5), else faults `motion_finished_while_moving`.

**The order, from each robot's libfranka.** The two versions call the callbacks in different
orders (`src/control_loop.cpp`), and a finish skips the other one:

| | Calls | A generator finish | A law finish |
|---|---|---|---|
| Panda, libfranka 0.9.2 | the generator, then the law | the law is not called; the last torque is re-sent (`MOTION_LAW_SKIPPED`) | both new |
| FR3, libfranka 0.21.3 | the law, then the generator | both new | the generator is not called; the last motion command is re-sent (`MOTION_GENERATOR_SKIPPED`) |

The profile's `franka_rate` limits select the order. (The plan for #97 assumed the loop was the
same in both versions; the sources show it is not, and each profile follows its own.)

**Stopping.** After `stop()`, the generator sends its rest command (step 6) and the law holds its
rest target (`TorqueLaw.rest_target`; zero for `JointImpedanceLaw`) until the joints are at rest.

**Checkpoints.** `capture()` and `restore()` save and restore the whole motion, both streams and
the world: continuing from a restored checkpoint is bitwise the same. A law that declares state
(`TorqueLaw::state_size()` above 0, with a `state_id()`) has it saved into the checkpoint's law
block and restored from it; an undeclared law's state, if it has any, is the caller's
([outcomes.md](outcomes.md#stateful-native-laws), #101). `MotionPool` and `CartesianMotionPool`
run batches from one with one law per worker; each law must declare its state, 0 for none
([rollout.md](rollout.md), #100).

**What it is not.** There is no second controller: with zero task torque the arm does not follow
`q_d`. The example's law damps toward zero velocity, so a moving joint lags `q_d` by about
`D·dq_d/K` (joint 7: 0.3 rad per rad/s): the example's circle lags by up to 0.14 rad on both
robots. It is not offered on a robot (#7): a `MotionSession` or `CartesianSession` with `external_torque` set is refused (`std::invalid_argument`, Python `ValueError`). An FCI server
serves it ([fci.md](fci.md#a-motion-generator-with-an-external-torque)).

## Under the internal Cartesian impedance controller

libfranka's `robot.control(motion_callback, ControllerMode::kCartesianImpedance)` (0.21.3:
`start*Control(kCartesianImpedance)`) runs a motion generator under the robot's internal Cartesian
impedance controller, not its joint impedance controller. The generator path is unchanged (steps 1
to 3 and 5 to 6, or the Cartesian ones); only the controller differs. The robot's controller is
closed, so this is a **declared model** (#96, [src/internal_impedance.hpp](../src/internal_impedance.hpp)):

```python
config = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)   # or a MotionConfig
config.controller = mj_franka.InternalController.CARTESIAN_IMPEDANCE
config.cartesian_stiffness = [1000, 1000, 1000, 100, 100, 100]  # setCartesianImpedance's K_x
config.EE_T_K = ee_t_k                                            # setK's stiffness frame
motion = mj_franka.CartesianMotion(panda, config)
```

Each period, on the state the period begins with, toward the new desired state:
- **The desired pose** is the Cartesian generator's `O_T_EE_c`, or `FK(q_d)` for a joint
  generator. Its stiffness frame is `O_T_K_d = O_T_EE_d · EE_T_K`; the measured one is
  `O_T_K = O_T_EE · EE_T_K`. libfranka's `robot.h`: "The stiffness frame does not affect where the
  robot will move to": the end effector, not K, goes to the commanded pose.
- **The torque** is `τ = J_Kᵀ(−K e − D J_K dq) + N (K_n (q_d − q) + D_n (dq_d − dq)) +
  coriolis`. K is `K_x` (default libfranka's `setDefaultBehavior`: 3000 N/m ×3, 300 N·m/rad ×3),
  diagonal in the measured K frame; `D = 2√K_x`. e is the K frame's position and orientation
  error, the orientation as `impedance_law::task_torque` takes it (the quaternion's vector part),
  with the rotational stiffness doubled so that a small rotation θ gives `K_x θ`. `N = I − J_K⁺J_K`
  projects the packaged servo's gains `K_n`, `D_n` toward `q_d` into the null space. Gravity is
  the model's.
- **One physics step** under that torque, clamped to the joint torque limits, as torque mode
  (`TorqueControl`, filters off); no servo runs underneath. Then the collision reflex, torque
  mode's, at the reflex site.

`stop()` sends the generator's rest command, as under the joint impedance controller.
`capture()` and `restore()` work as with an external torque. With an external torque, or with a
`K_x` that is not 6 finite positive numbers or an `EE_T_K` that is not a homogeneous transform, the
constructor throws. There is no `MotionSession` for it (#7). An FCI server serves it
([fci.md](fci.md#the-internal-cartesian-impedance-controller)).

**What the model leaves out.** `D = 2√K_x` is libfranka's choice in its examples; the robot's own
damping is not published. Against the arm's effective mass (about 26 kg along base x at the
Panda's home) it is well below critical: after a release the arm rings in a mode the linearized
closed loop predicts (1.2 s period, decay 1/s on the Panda at 1000 N/m). The FR3's joint friction
(Menagerie's identification) holds a static error the controller does not remove: at rest, the
torque left unbalanced lies within the friction band. The robot's own controller may compensate
friction; this model does not. [examples/cartesian_impedance_modes.py](../examples/cartesian_impedance_modes.py)
runs one press under the external law and under this controller.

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
| Refusals and faults | Cartesian impedance with an external torque, a 2 ms timestep, a jump with the limiter off, NaN, finishing while moving | the declared reason |
| Under the internal Cartesian impedance controller | `tests/test_cartesian_impedance_internal.py`, the Panda, the FR3 and the FR3 without joint friction: free motion lag (2v/√K), presses at four stiffnesses (F = K(z − z_c), the equilibrium wrench at K), release ringing against the linearized loop, an off-axis contact, oblique anisotropic K (deflection along K⁻¹f), an offset tool and stiffness frame (signs), the reflex, `stop()`, checkpoints in contact, refusals; planted defects (ignored gains, a transposed frame) must fail. On the packaged FR3 the static checks become the friction band | 1e-3 relative and as declared in the test |
| With an external torque: both published streams, the desired state and the arm equal libfranka's own control loop | `tests/motion_libfranka`'s `combined_libfranka` and `combined_libfranka_fr3` compile libfranka's `src/control_loop.cpp` (0.9.2, and 0.21.3) with a fake robot, and compare 16 cases per robot (four generators, the filter on and off, either finish; seeded torque pulses that saturate the limiter), with libfranka's callback counts; three planted defects (a stale state, a second filter, Coriolis twice) must show | bitwise |
| With an external torque: behaviour | `tests/test_combined_motion.py`, both robots: libfranka's joint impedance example in Python and C++ (`examples/downstream/combined_motion.cpp`), the start, the finishes in each order, faults (NaN, the torque rate), the reflex and a restart, `stop()`, checkpoints in contact with siblings, and no second controller | bitwise; declared reasons |
| Pinned trace | `tests/data/motion_reference.json`, written on Linux x86-64: the published command, `q_d`, `q` and `dq` of every case, and how it ended | Linux: bitwise (SHA-256). macOS: command and `q_d` 1e-12, q 1e-9 rad, dq 1e-7 rad/s |

**Physical evidence: none.** No motion generator has run on a Panda. The libfranka frontend
(#34) is build-tested and agrees with this page's model offline; its trials, by robot and system
version, are #7. franky has no frontend for these modes
([hardware](hardware.md#joint-motion-generators-on-a-robot)).
