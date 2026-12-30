# mj_franka behind an FCI server (#58)

**Status: one server; torque control, and joint and Cartesian motion generators.**
`mj_franka.fci` is the server-neutral core of the adapter in
[design/fci_server.md](design/fci_server.md). It imports no FCI server.
[`mj_franka.fci_franky_sim`](#franky-sim) serves it through franky-sim: the FR3 over robot
protocol v10 and the Panda over v5 ([The Panda](#the-panda-24)), in torque control and with
joint position, joint velocity, Cartesian pose and Cartesian velocity motion generators, in
lockstep with the client, with contact, the collision reflex, its error bits and recovery.
- It is optional and Linux x86-64 only.
- It is checked only for the clients and modes [below](#what-the-shim-was-checked-against).
- libfranka-sim is the alternative server (design, section 8).
- #25 qualifies the fields at the client.
- [matrix.md](matrix.md) lists every client, mode and arm with its test and CI job.

## What it is

`mj_franka.fci.Arm(robot, model=None, keyframe="home", record=True, check_commands=True)` is one
simulated arm, seen from an FCI server's backend. The server owns the protocol, the desired
state it echoes, missed cycles, aborts and recovery. The Arm owns physics, the robot's internal
controller, the reflex, the motion generator checks ([below](#motion-generator-checks)) and the
state the server publishes.

| Call | Effect, from the next `step()` |
|---|---|
| `hold(q=None)` | the internal joint impedance controller holds q (default: where the arm is) |
| `track(q_d, dq_d)` | it tracks the desired state the server computed (`JointImpedance`) |
| `position(q_c)`, `velocity(dq_c)` | a joint motion generator's command, as the client sent it. The Arm derives the desired state as a native `Motion` does: position, `q_d = q_c` and `dq_d` its difference from the last period's `q_d` over 1 ms; velocity, `dq_d = dq_c` and `q_d` the last one advanced 1 ms. It tracks that with the internal joint impedance controller. A command the robot would refuse is refused ([below](#motion-generator-checks)). |
| `cartesian_pose(O_T_EE_c, elbow=None)`, `cartesian_velocity(O_dP_EE_c, elbow=None)` | a Cartesian motion generator's command (a column-major pose, or a twist in the base frame) and optional elbow `[q3, sign]`, as the client sent them. The Arm derives the desired state as a native `CartesianMotion` does, with the same compiled code: the pose, the twist that reaches it (or the pose a twist reaches), the elbow and their rates, then `q_d` by the robot model's inverse kinematics from the last `q_d`, with joint 3 at the elbow. It tracks `q_d` with the internal joint impedance controller. A command the robot would refuse is refused ([below](#motion-generator-checks)). |
| `begin()` | a fresh control from the next step, as a native `start()`: a server calls it when a Move starts. A generator's desired state starts at the arm's joints, at rest, and its Cartesian desired state at their pose and elbow, published at once |
| `torque(tau)` | the client's published torque, without gravity (`TorqueControl`, libfranka's filter and limiter off: the client applied them) |
| `combined(generator, command, elbow, tau)` | a motion generator with an external torque (#97, [below](#a-motion-generator-with-an-external-torque)): the generator's command (`POSITION`, `VELOCITY`, `CARTESIAN_POSE` or `CARTESIAN_VELOCITY`, as the calls above take it) and the client's published torque. The desired state follows from the command, checked, as above; the torque is applied as `torque()` applies it, with no internal controller |
| `set_collision_behavior(lower_torque, upper_torque, lower_force, upper_force)` | contact flags above lower; the reflex above upper |
| `set_ee(NE_T_EE)` | libfranka's setEE, column-major 4 × 4. It moves K with EE, and so where the thresholds see the wrench ([Settings](#settings-80)) |
| `set_k(EE_T_K)` | libfranka's setK, column-major 4 × 4: the stiffness frame K, at which the external wrench is published and at which the contact and reflex thresholds see it (#131, [Settings](#settings-80)). A change of K starts a fresh control at the next step |
| `set_joint_impedance(K_theta)` | libfranka's setJointImpedance, as a model ([Settings](#settings-80)): each joint's servo stiffness scaled by `K_theta / DEFAULT_K_THETA`, its damping by the square root. From the next step, a fresh control; each segment records its gains |
| `hold_desired()` | hold as the robot does after a Move (#81): a motion generator's last `q_d`, or after torque control where the arm is |
| `finish()` | a motion generator's finish, after its finishing command was stepped: refused, as a command is, if the robot could not stop from it ([below](#motion-generator-checks)). Returns the error, or `None` |
| `recover()` | clears the collision flags and any refusal, re-arms the reflex, holds where the arm is, and publishes |
| `step(tag)` | one 1 ms period under the command in force; `tag` (such as the `message_id` answered) is logged |
| `state()` | the latest state, never mutated after it is returned |

- **Commands stay in force until replaced.** A period without a new command repeats the last
  one.
- **Threads.** Every call takes one lock, so a server's network and physics threads can share an
  Arm.
- **After a reflex or a refused command,** the arm holds where it stopped, with the reflex
  disarmed, and ignores commands until `recover()`. The hold is a model; the real robot's
  behavior is not specified.

**Segments.** The Arm runs as consecutive segments, each a fresh control started on the arm as
it is:
- **joint:** a `JointImpedance`, for holds, tracking, and joint and Cartesian motion
  generators;
- **torque:** a `TorqueControl`;
- **combined:** a `TorqueControl`, with the generator's desired state derived beside it (#97);
- **reflex:** a `JointImpedance` with the reflex disarmed.

A change of kind, of thresholds, a recovery, or `begin()` starts a new segment. With `record`, the Arm logs
each segment's start world state and every period's command, measured state, published and
applied torque, and load. The published torque is TorqueControl's after its own filter and rate
limiter, which the Arm turns off; the applied torque is what MuJoCo applied, which rounds in the
servo split. That is about 0.5 kB a period, so a long-running server should turn it off.
`mj_franka.fci.replay(log, model)` repeats every segment from its start state with
`JointImpedance` and `TorqueControl` alone, and reports the first difference.

### Motion generator checks

With `check_commands` (the default), the Arm runs the robot's motion generator checks (#79), with
the same compiled code as a native `Motion` or `CartesianMotion` (`src/generator_checks.hpp`), at
the profile's nominal limits, in the order the robot makes them:
- **joint generators:** the desired joint position, velocity, acceleration and jerk
  (`joint_motion_generator_position_limits_violation`, `_velocity_limits_violation`,
  `_velocity_discontinuity`, `_acceleration_discontinuity`);
- **Cartesian generators:** the desired twist, its rate and jerk, and the elbow's rates
  (`cartesian_motion_generator_velocity_limits_violation`, `_velocity_discontinuity`,
  `_acceleration_discontinuity`, `_elbow_limit_violation`); then the inverse kinematics: a pose
  it cannot reach, the elbow's sign, and the joints' position, velocity and acceleration
  (`_elbow_sign_inconsistent`, `_joint_position_limits_violation`,
  `_joint_velocity_limits_violation`, `_joint_velocity_discontinuity`).

A refused command is not applied. The arm stops as on a reflex: it holds where it is from that
period, `state()` shows `_reflex` and names the check in `_error`, and commands are ignored until
`recover()`. The log records the refused command, and `replay` stays bitwise. A pose the inverse
kinematics cannot reach has no libfranka error bit; its `_error` is the model's reason, "no
inverse kinematics solution near the desired joints (model)", and no bit is set.

**Finishing while moving.** libfranka documents the refusal ("Motion finished commanded, but the
robot is still moving!"), not its threshold. The Arm's rule is the stop the finish implies:
after the finishing command, the robot holds `q_d` with `dq_d` = 0 (and, in a Cartesian motion, a
zero twist and elbow rate). `finish()` checks that implied period as any command is checked, so a
finish is refused when stopping in one period would break the acceleration or jerk limits. From a
steady velocity v, that is when v / (1 ms)² exceeds the jerk limit: above 7.5e-3 rad/s on the
Panda's joint 1 and 5e-3 rad/s on the FR3's. libfranka's own `generate_joint_position_motion`
finishes at 1.3e-3 rad/s and is accepted. A native `Motion` uses a different rule, a rest
threshold of 1e-3 rad/s on the desired velocity, which would refuse that example.

**One checker.** A server that runs these checks itself, such as libfranka-sim with
`--enforce-motion-limits`, constructs the Arm with `check_commands=False`, so a command is never
judged twice.

**The torque rate (#134).** A torque command, alone or with a motion generator (#97), is checked
as `TorqueControl` checks it ([torque.md](torque.md), `controller_torque_discontinuity`), after
the generator's checks: a torque that changes by more than `max_torque_rate` × 1 ms from the last
published torque on any joint is refused before it is applied, as a generator command is. The
last published torque is the `tau_J_d` of the state the command answers, which libfranka's
limiter starts from: franky-sim passes the one it published, at the precision the client read it
(float32 under protocol v10). Holding between Moves (`idle="hold"`), that is the hold's torque,
not zero. So a client with libfranka's limiter on is never refused. pylibfranka's
`start_torque_control` has no limiter: its torques are sent as computed, and a step of more than
1 N m in one period is refused, as the robot refuses it. libfranka 0.21.3's `Robot::control` also
defaults `limit_rate` to false (0.9.2's to true). The served tests' torque clients apply
libfranka's limiter or ramp their torques, so every served test runs with this check on.
`check_commands=False` turns this check off too.

[tests/test_fci_checks.py](../tests/test_fci_checks.py) checks the Arm against native `Motion`
and `CartesianMotion` on both robots: each check with a command sequence just beyond its limit
and one just inside, refused at the same period with the same error, or accepted;
recovery; the finish at 1.01 and 0.99 of the implied-stop threshold; and `replay`. It needs no
server and runs in CI on Linux and macOS.

[tests/test_fci_franky_sim_limits.py](../tests/test_fci_franky_sim_limits.py) serves an FR3 to
[a pylibfranka 0.21.3 client](../tests/fci_limits_libfranka_client.py). Results on siddh
(`runs/20261215T175253Z-i79b`, 0d59511):

| Case | Result |
|---|---|
| beyond a limit: joint position (from a keyframe 20 mrad below joint 7's upper limit), velocity, jerk (position and velocity generators), finish while moving; Cartesian velocity, jerk, and a joint limit through the inverse kinematics | the Move raises with exactly the expected error in `last_motion_errors` (the finish with "Motion finished commanded, but the robot is still moving!"), mode Reflex, the Arm's `_error` the same; after `automaticErrorRecovery` mode Idle with no current errors and the next Move completes; one reflex abort, 0 lost; `replay` bitwise |
| just inside: joint position, velocity, jerk, finish; Cartesian velocity | completes, mode Idle, no errors; 0 lost; `replay` bitwise |

## The state

All values are models. The state is published after the period's physics step: the state a
server sends after period k results from the command applied in period k. Transforms are
column-major 4 × 4, as on the wire. The external torque and wrench take libfranka 0.21.3's
documented sign: what the robot exerts on the environment is positive, what the environment
exerts on the robot negative. Whether a real robot's estimates match in magnitude is for #25.

| Field | Source | Units, frame |
|---|---|---|
| `q`, `dq` | MuJoCo's joint positions and velocities | rad, rad/s |
| `tau_J` | the applied joint torque plus the model's gravity compensation | N m |
| `tau_ext_hat_filtered` | the reflex's external joint torque: the constraint torque less joint friction and joint limits. **Not filtered.** Negated: the torque the arm exerts on the environment. | N m |
| `O_F_ext_hat_K` | the reflex's wrench (`J J^T w = J tau_ext` at the grasp site, its moment taken about K since #131), moved to K | N, N m; base frame, about K; negated: the wrench the arm exerts on the environment |
| `K_F_ext_hat_K` | the same wrench, expressed in K | N, N m |
| `joint_contact`, `cartesian_contact` | 1.0 where the load's magnitude exceeds the lower threshold, this period | |
| `joint_collision`, `cartesian_collision` | 1.0 where it exceeded the upper threshold at the reflex; kept until `recover()` | |
| `O_T_EE` | the robot model's kinematics (`CartesianMotion.forward`) at q, with F_T_EE | m; base frame |
| `F_T_NE`, `NE_T_EE`, `F_T_EE`, `EE_T_K` | the Franka Hand's F_T_NE (libfranka's default) with the hand, the identity without it (the bare flange, or a tool whose TCP the client sets with `set_ee`; before #25 the hand-less arm published the Hand's), `set_ee`, their product, `set_k`'s (the identity until set) | |
| `m_ee`, `F_x_Cee`, `I_ee` | the end effector: every body beyond link7 (the hand and fingers, a mounted tool, or none), at the start state. A constant, as a configured end effector is: it does not follow the fingers | kg; m in the flange frame; kg m² about the centre of mass, flange frame |
| `m_load`, `F_x_Cload`, `I_load` | `set_load`'s payload, as given; zero until one is set ([Loads](#loads)) | kg; m in the flange frame; kg m² about the centre of mass, flange frame's axes, column-major |
| `_time`, `_period`, `_segment`, `_reflex`, `_reason` | not wire fields; a shim must not send them | |
| `O_T_EE_c`, `O_T_EE_d`, `O_dP_EE_c`, `O_dP_EE_d`, `O_ddP_EE_c`, `elbow_c`, `delbow_c`, `ddelbow_c` | the Cartesian desired state. In a Cartesian motion, a native `CartesianMotion`'s. At a Move's start (`begin()`), the arm's pose and elbow, at rest, as a native start. Otherwise the pose and elbow of the period's desired joints (the measured ones in torque control), at rest. The desired and commanded values are the same. | m, m/s, m/s²; rad, rad/s; base frame |
| `elbow`, `elbow_d` | q3 and the sign of q4 − q_elbow-flip (−0.467 rad), of the measured and the desired joints | rad |
| `_published`, `_desired` | not wire fields: the torque the period's control published, without gravity, and in a joint segment the desired state it tracked (`q_d`, `dq_d`, `ddq_d`). A shim may echo them as `tau_J_d`, `q_d`, `dq_d` and `ddq_d` | N m; rad, rad/s, rad/s² |

K is the stiffness frame, `set_k`'s EE_T_K: EE itself until a client sets it.

**Not provided.** The server owns `q_d`, `dq_d`, `ddq_d` and `tau_J_d`. The Arm does not
compute `dtau_J`, `theta`, `dtheta`, `O_ddP_O`, or the accelerometers. A shim leaves those to
the server. Nor does it publish `m_total`, `F_x_Ctotal` and `I_total`: libfranka's client computes
them from the end effector and load fields.

## Loads

`Arm.set_load(m_load, F_x_Cload, I_load)` is libfranka's `setLoad` (#94): a payload carried by
the flange, in addition to the end effector.

- **Units and frames, as libfranka 0.21.3's:**
  - `m_load` in kg;
  - `F_x_Cload` (3, m): from the flange to the payload's centre of mass, in the flange frame;
  - `I_load` (9, column-major, kg m²): about that centre of mass, in the flange frame's axes.
  - The flange frame is 0.107 m along link7's z axis, with link7's axes.
- **The plant carries it.** Its mass and inertia are added to link7's (parallel axis theorem) in
  the Arm's own copy of its model. Gravity compensation covers it, as the robot covers a
  configured load. `tau_J` holds its weight, and the external torque and wrench do not see it.
- **The end effector and the payload are counted once each.** The end effector is the model's
  bodies beyond link7, published as `m_ee`, `F_x_Cee` and `I_ee`. The payload is published as
  given. libfranka's client combines the two.
- **When it takes effect.** At the next step, which starts a fresh control, as
  `set_collision_behavior` does. The state carries over unchanged.
- **Replacing and clearing.** A load replaces the last one. `m_load = 0` clears it, and the Arm
  runs on the model it was given again, bitwise.
- **Refused before anything changes.** A load that is not finite, has a negative mass or the
  wrong shape, or whose inertia is asymmetric, not positive semidefinite or breaks the triangle
  inequality, raises `ValueError` naming the field. The last load stays in force.
- **Isolation.** The model passed to the Arm is never changed, so another Arm on the same model
  is unaffected.
- **Logs and checkpoints.** The log records each segment's load, and `replay` rebuilds it. A
  native checkpoint records the model it was taken on: it continues under the same load and is
  refused under another.
- **A real robot may differ.** libfranka does not document when a load takes effect or whether
  it may change during a motion. Through franky-sim, a load sent during a Move is refused ("not
  possible").

[examples/payload.py](../examples/payload.py) sets a load on a held arm from the installed
package, and checks the change in `tau_J` against the payload's weight at its moment arm.

[tests/test_payload.py](../tests/test_payload.py) compares each case with a native MuJoCo model
built independently: the payload as a separate body on link7 at the flange. It covers both
robots; the hand, the bare flange and an offset pusher; and loads zero, added, replaced and
cleared. Its checks and tolerances are declared in the file. Results (macOS arm64; the CI runs
Linux and macOS):

| Check | Tolerance | Worst, over both robots and the three plants |
|---|---|---|
| Mass matrix; gravity torque and `qfrc_bias` at a nonzero velocity, three nonvertical poses | 1e-12 kg m²; 1e-10 N m | 8.9e-16; 1.4e-14 |
| `tau_J` change against J_Fᵀ [f; r × f], holding still | 1e-9 N m | 1.2e-14 (float32 on the wire: 2.0e-6) |
| A 1000-period accelerating sweep against a native JointImpedance on the native model | 1e-9 rad, 1e-7 rad/s | 2.2e-16 rad, 2.6e-15 rad/s |
| Omitted, double-counted, and inertia rotated 90° about z: detected | ≥ 1e3 × tolerance | ≥ 3.5e9 × |
| Published fields combined by libfranka's formulas, against the native bodies beyond link7 | 1e-12 | 1.3e-16 (float32: 4.8e-8) |
| L2 after L1 equals L2 alone; cleared is the given model; its trace equals native | bitwise | pass |
| Another Arm on the same model; the model's bytes | bitwise | unchanged |
| `replay` across zero, L1, L2 and cleared; a native checkpoint under L1 | bitwise; refused under the base and L2 | pass |
| Eight invalid loads | refused, naming the field; state unchanged | pass |
| No load: `tests/test_fci_core.py` and `tests/test_fci_checks.py` reports | byte-identical to before | identical |

The hand's published `I_ee` describes its fingers at the start state, open. With the fingers
closed by the grasp force it differs by 4.5e-5 kg m² (the mass and centre of mass do not
change).

## What has been checked

[tests/test_fci_core.py](../tests/test_fci_core.py) runs on the installed wheel, in CI. It plays
the server's part on both robots, on the packaged model with a table. Each session holds, tracks
a sweep, presses with a client's torque law until the reflex, keeps sending torques during the
reflex, recovers, then tracks a second sweep. The checks are declared in the file.

| Check | Panda | FR3 (macOS arm64) |
|---|---|---|
| Importing `mj_franka.fci` imports no server | pass | pass |
| Segments | joint, torque, reflex, joint | the same |
| Reflex | period 8798, Cartesian force z (channel 9) | period 8828, the same channel |
| Contact flags before the reflex; flags cleared by `recover()` | pass | pass |
| Commands ignored during the reflex: applied = held; sending 0 instead of 5 N m changes nothing, bitwise | pass | pass |
| Subsequent sweep: joint 1 error at its end (≤ 1e-2 rad) | 3.4e-3 rad | 9.2e-4 rad |
| `replay`, from logged start states with the primitives alone | 10,298 periods, bitwise | 10,328 periods, bitwise |
| `O_T_EE` against MuJoCo's flange and F_T_EE (≤ 1e-12) | 8.9e-16 at the start, 7.8e-16 at the reflex | 8.9e-16, 1.1e-15 |
| `m_ee` | 0.76 kg | 0.76 kg |
| The hand's force on the table points down (libfranka's sign; declared as "the table's force points up" before #58 PR 4) | z −20.0 N | z −20.0 N |

Two runs write the same report byte for byte. One step with the state published costs about
48 µs from Python on macOS arm64. That is indicative, not a gate; [E7](#performance-e7)
measures the server's cycle on Linux.

## franky-sim

`mj_franka.fci_franky_sim` serves an Arm through
[franky-sim](https://github.com/TimSchneider42/franky-sim) (main at 3b2423f, unreleased). An
unchanged libfranka 0.21.3 client then connects to `127.0.0.1` as it would to a robot.

```sh
pip install mj-franka -r tests/requirements-fci-franky-sim.txt   # resolved together; Linux x86-64
python -m mj_franka.fci_franky_sim --host 127.0.0.1               # FR3, protocol v10, port 1337
```

For a Panda, install into a venv of its own (franky's libfranka 0.9.2 build cannot share one
with the FR3's clients):

```sh
pip install mj-franka -r tests/requirements-fci-franky-sim-panda.txt   # Linux x86-64
python -m mj_franka.fci_franky_sim --robot panda --host 127.0.0.1   # Panda, protocol v5
```

- **Optional.** mj_franka does not depend on franky-sim, and `import mj_franka` never imports
  the shim. A published `mj-franka[fci]` extra waits for a franky-sim release that includes
  3b2423f. Until then, the requirements file pins the commit.
- **Loopback by default.** `--host` binds the command port. franky-sim binds the UDP state
  socket on every interface, so firewall it on a shared network.
- **No realtime kernel?** libfranka's `Robot(address)` throws unless the kernel is realtime.
  On such a host the client needs `RealtimeConfig::kIgnore`, a one-line change. The shim never
  fakes the kernel's flag.

**What is served.**
- The FR3, over robot protocol v10 (libfranka 0.18 to 0.21), in torque control, alone or with a
  motion generator ([below](#a-motion-generator-with-an-external-torque)).
- The Panda, over robot protocol v5 (libfranka 0.9.x), with the Panda's own model
  ([The Panda](#the-panda-24)). A client speaking another version is refused at connect, as by a
  robot.
- Joint position and velocity motion generators, under the internal joint impedance
  controller. The Arm derives the desired state from the commands as a native `Motion` does,
  and each Move starts a fresh control, as a native `start()` does.
- Cartesian pose and velocity motion generators, with or without an elbow, under the internal
  joint impedance controller. The Arm derives the desired state as a native `CartesianMotion`
  does. The shim hands it the command as received; franky-sim's own path converts the pose to a
  quaternion, which does not round-trip bitwise.
- Joint and Cartesian motion generators under the internal Cartesian impedance controller, a
  declared model ([below](#the-internal-cartesian-impedance-controller), #96).

**Lockstep.**
- Physics advances only while a motion runs: one 1 ms step for the motion's first command, then
  one for each command that answers the latest stepped state. A run therefore does not depend on
  wall-clock time.
- While idle, and in a motion until its first command, the paused state is republished every
  millisecond, because libfranka waits for a state in the new mode before it sends a command. A
  client may answer several of these paused states, and how many depends on the wall clock.
  Commands that arrive together before the first step take one step, under the last of them. So
  a run is repeatable, bitwise, for a client whose commands depend only on the states it reads.
  A client that counts its own commands (a goal advanced per command sent, say) can differ by a
  period from run to run (#117).
- `realtime` (the default; `--no-realtime` turns it off) only spaces the steps at least 1 ms apart.
- If no answer to the latest state arrives within 0.5 s, the step runs under the command in
  force and counts as lost.

**How a motion ends.** What libfranka 0.21.3 documents, and what the shim assumes where it does
not:
- **Documented.** `MotionFinished(command)` marks "the last command to be executed before the
  motion terminates". libfranka sends it with `motion_finished` set, and keeps sending it with
  each state until the robot leaves Move (its source, `Robot::Impl::finishMotion`). Here the
  state after the finishing step still reads Move, so libfranka sends it once more; that repeat
  arrives after the Move ended and is not applied. It can arrive after the next Move has
  started; the shim then drops it, because it answers a state sent before that Move began. Any
  command that does so is dropped, and counted as `stale` (#85). If the robot is still moving, it aborts the Move, and
  libfranka raises "Motion finished commanded, but the robot is still moving!".
- **Modeled.** The finishing command is checked and applied for exactly one period, as a native
  mj_franka `Motion` applies it. How many periods a robot applies it is not documented.
  franky-sim alone ends the Move without applying it; the shim applies it first. Then the Arm
  checks the finish ([the implied stop](#motion-generator-checks)). If it holds, the Move
  succeeds. If not, or if the finishing command itself was refused, the Move is aborted with
  `kReflexAborted`, and libfranka raises "Motion finished commanded, but the robot is still
  moving!" with the error the state carries.
- **After the motion,** physics pauses (lockstep), unless the server holds the arm between
  Moves ([below](#holding-between-moves-81)). The arm stays as the last period left it,
  still moving or not, until the next Move. A real robot's internal controller keeps holding
  and converging. For example, franky's `waypoints.py` joint motion ends with its `q_d` within
  2e-7 rad of the last waypoint, but the arm lags it by up to 4.8e-3 rad (joint 7) and moves at
  up to 0.01 rad/s. That lag is the internal joint impedance controller's tracking error at
  the end of the Move. Holding natively, it shrinks to 2.7e-3 rad in 1 s and 8.4e-4 rad in 3 s.
- **The next Move** starts from the measured joints and pose, as a native `start()` does. Its
  first state carries that start (`q_d`, `O_T_EE_c`, the elbow, at rest), and libfranka and
  franky continue from it. The idle state before it still shows the last Move's desired values.
  So a chain of Moves inherits each Move's frozen lag. Between franky Cartesian Moves the
  start moved 1.0 to 1.2 mm and 5.1 to 5.3 mrad from the last desired pose, and `linear.py`'s
  forward-and-back ends 3.3 mm from where it began (#81).

#### A motion generator with an external torque

libfranka's `robot.control(torque_callback, motion_callback)` (#97) sends both streams each
period, in a Move under the external controller with the generator's mode. The shim hands both
to the Arm (`Arm.combined`): franky-sim alone applies the torque and ignores the generator's
command. The client's libfranka calls the callbacks in its own order and re-sends the stream a
finish skipped ([motion.md](motion.md#with-an-external-torque)); the Arm applies what it
receives, so a served run equals a native combined motion fed the same streams with its filters
off. The finishing command is applied for one period and the finish checked, as for a motion
generator.

| Robot | Joint position | Joint velocity | Cartesian pose | Cartesian velocity |
|---|---|---|---|---|
| FR3 (v10) | served | served | served | served |
| Panda (v5) | served | **refused** at its first velocity torque control could not send | served | served |

Under v5, libfranka 0.9.2's torque control is itself an external controller with a joint velocity
generator. That generator returns zeros, but libfranka's `convertMotion` low-pass filters them
against the published `dq_d` and rate-limits them against `dq_d` and `ddq_d`. It does so with the
client's own `cutoff_frequency` and `limit_rate`, which the server does not receive. So torque
control sends nonzero velocities whenever `dq_d` is nonzero.

**What torque control can send.** Per joint, the filter's output lies between 0 and `dq_d`,
rounding included, whatever the cutoff; with the filter off it is 0. libfranka's velocity limiter
is monotone in its input, so it maps that interval into the interval between its images of the two
ends. Every velocity a torque control can send therefore lies in the interval between 0 and
`dq_d`, or in the limiter's image of it, computed from the state the command answers with 0.9.2's
own limiter, ported bitwise (`src/v5_velocity.hpp`).

**Refused.** Any other velocity can only come from a joint velocity generator run with an
external torque, which is not served. The shim refuses the first command that carries one, before
applying it:
- That period steps the reflex hold, as for a refused generator command.
- The Move is aborted with `kInputErrorAborted`, so libfranka throws "Move command aborted: invalid
  input provided!".
- The server logs the reason (`fci_franky_sim.UNSERVED_V5_VELOCITY`), and the Arm reports it in
  `state()["_error"]`.
- `automaticErrorRecovery()` recovers, as after a reflex.

A torque control cannot trigger it. `tests/motion_libfranka`'s `v5_velocity` checks that against
libfranka 0.9.2's compiled filter and limiter.

**What remains:** a combined joint velocity Move whose velocities stay in that set cannot be told
apart from torque control, and is served as torque control, its velocities ignored. The set is
narrow, so this covers only velocities that stay within libfranka's own filtered and limited
zeros. It is declared, logged once per server at the first such Move ([Settings](#settings-80)).

pylibfranka and franky offer no combined mode; libfranka's C++ API does.

#### The internal Cartesian impedance controller

A Move under `kCartesianImpedance` (franky's `Robot(..., controller_mode=CartesianImpedance)`,
pylibfranka's `start_*_control(ControllerMode.CartesianImpedance)`, libfranka's
`control(motion_callback, kCartesianImpedance)`) runs its generator under the internal Cartesian
impedance controller's model ([motion.md](motion.md#under-the-internal-cartesian-impedance-controller)).
The shim calls `Arm.begin(cartesian_impedance=True)`; each Move is one `cartesian_impedance`
segment of its generator. The desired state is a joint segment's; the controller's torque, with
the `setCartesianImpedance` K_x and `setK` EE_T_K in force when the segment starts, is applied as
in a torque segment. So a served run equals a native `Motion` or `CartesianMotion` under the
controller, its filters off, fed the received commands. Neither franky nor pylibfranka calls
`setCartesianImpedance` by itself; until a client does, K_x is libfranka's `setDefaultBehavior`
(`fci.DEFAULT_K_X`).

#### Holding between Moves (#81)

`Server(idle="hold")`, or `--idle-hold` on the command line, keeps physics running while no Move
runs: one step per millisecond of wall-clock time, each stepped state published (so `time`
advances once per step). The arm holds as the robot's internal controller does:
- after a motion generator's Move, its last `q_d`, with `dq_d` = 0 (the stop its finish implies),
  continuing the same joint impedance control;
- after torque control, the joints where the arm is;
- after a reflex, the reflex hold, until `automaticErrorRecovery`;
- after a recovery, where the arm is.

A Move still pauses physics from its start until its first command, then runs in lockstep, and
it starts from the state the hold left. Every period is logged, so `replay` is bitwise. How many
idle periods pass depends on the wall clock, so a run with the hold depends on it too: two runs
of the same client can differ. The default, `idle="pause"`, keeps the paused lockstep and its
reproducibility, and every report from before #81 is unchanged byte for byte. The hold needs
`serve(realtime=True)`; `--idle-hold` with `--no-realtime` is refused.

#### Settings (#80)

| Client call | Served as | Refused (the last setting stays) |
|---|---|---|
| `setJointImpedance(K_theta)` | **Applied, as a model.** The packaged servo is taken to be the robot under libfranka's `setDefaultBehavior` K_theta (`fci.DEFAULT_K_THETA`: 3000 3000 3000 2500 2500 2000 2000 N m/rad). A client's K_theta scales each joint's stiffness K by K_theta / default and its damping D by the square root, keeping the damping ratio. The default leaves the servo as packaged. The robot's own rule, and the stiffness it holds before any call, are not documented | during a Move (`kCommandNotPossibleRejected`); not 7 finite positive numbers (`kInvalidArgumentRejected`) |
| `setK(EE_T_K)` | **Applied:** `EE_T_K` published, `O_F_ext_hat_K` and `K_F_ext_hat_K` at K, and the contact and reflex thresholds checked on the wrench at K ([below](#contact-and-reflex-thresholds-at-k-131)) | during a Move; not 16 finite numbers |
| `setCartesianImpedance(K_x)` | **Applied** (#96): the internal Cartesian impedance controller's stiffness, from the next Move under it ([above](#the-internal-cartesian-impedance-controller)); no effect under the joint impedance controller: **declared, logged** at the first such Move | during a Move; not 6 finite positive numbers |
| `setGuidingMode` | **Accepted, no effect; declared, logged:** no one guides the simulated arm by hand | never |
| `setFilters` (protocol v5) | **Accepted by franky-sim, no effect; declared, logged:** the client filters | never |
| `setCollisionBehavior`'s acceleration thresholds | **Accepted, no effect; declared, logged:** the nominal thresholds apply in every phase | as the nominal ones |

`Server.settings` lists the settings accepted, in order. libfranka's setters take no control
lock, so a client can send one during a Move; the robot's refusal reaches it as a
`CommandException`.

**Declared, logged** (#98): franky and libfranka send some of these at every connect, so they are
served, not refused. The server logs one line (INFO, `mj_franka.fci_franky_sim`) the first time
each is received, naming it and saying it has no effect in simulation
(`fci_franky_sim.NO_EFFECT`); the reply and the trace are unchanged. A Panda Move served as
torque control with its joint velocities unused
([above](#a-motion-generator-with-an-external-torque)) is declared the same way.
[tests/test_fci_declared.py](../tests/test_fci_declared.py) checks, on both robots, that each is
accepted, logged once when sent twice, and leaves the trace bitwise equal to a run without it;
that the constant feedback fields ([below](#feedback-at-the-client-25)) hold their documented
values in every state sent; and that `--idle-hold` with `--no-realtime` is refused.

[tests/test_fci_impedance.py](../tests/test_fci_impedance.py) checks them on both robots with a
franky client, on the packaged arm with a joint spring on joints 1 to 4 (100 N m/rad, a passive
torque the gravity compensation does not cancel). Its results on siddh (run `20261218T043034Z-i80-run4`; two runs of each robot give the same report
byte for byte):

| Check | FR3 (v10, float32) | Panda (v5) |
|---|---|---|
| libfranka's default K_theta, then a hold | the trace equals the hold's without it, bitwise | the same |
| Where joints 1 to 4 settle against the spring, K_theta ×1, ×4 and ×0.25: e = 0.1 K_S / (K′ + K_S) | 0.0143, 0.0040 and 0.040 rad, within the joint friction band f / (K′ + K_S) (worst 7.4e-4 rad) | to 1.8e-12, 4.5e-13 and 3.8e-10 rad |
| A native `JointImpedance` on a servo scaled by hand from the rule, with the logged commands | bitwise | bitwise |
| NaN, zero and negative K_theta, zero K_x, and K_theta sent during a Move | each a `CommandException` at the client; the trace unchanged, bitwise | the same |
| `setK` (5 cm along x, 90° about z), the hand resting on a table | `EE_T_K` echoed (7.5e-10); the wrench at K equals the EE wrench moved to K to 2.2e-7 (3.7 N) | exact; 5.6e-17 |
| The same, since #131 (CI run 50944767675): every row but the load equals DK's, bitwise; the load's torques and force bitwise, its moment DK's moved to K | to 1.1e-17; the wrench at K 2.2e-7 | to 1.1e-17; 2.8e-17 |
| I6 (#131): K 30 cm along EE's x, m_x lower threshold 0.5 N m, the hand held on the table | the client reads `cartesian_contact` on m_x only (−1.10 N m at K, 0.009 at the site); a native control with the Arm's offset bitwise over 5012 steps | the same (−1.12, −0.012) |
| I7 (#131): as I6, m_x upper threshold 1.0 N m | the reflex at the client's first step, on m_x; at the site, none | the same |
| `setCartesianImpedance`, `setGuidingMode` | succeed, recorded; the trace unchanged, bitwise | the same |

On the FR3, a gain's settled position is told apart from the default's when their friction bands do
not overlap; the bound was ten bands before run 1 (the test records the amendment).

##### Contact and reflex thresholds at K (#131)

The robot compares setCollisionBehavior's Cartesian thresholds with the wrench at the stiffness
frame K, in the base frame's axes. libfranka 0.21.3's `robot_state.h` derives
`cartesian_contact` and `cartesian_collision` from "the estimated external wrench", citing
`O_F_ext_hat_K` as "the underlying wrench estimate". K is `O_T_EE EE_T_K`, and setEE moves EE.
Only K's origin matters to the thresholds: its orientation turns `K_F_ext_hat_K`, which they do
not read. The firmware is not public; this is libfranka's documentation.

How the Arm serves it:
- **The wrench.** The reflex's wrench estimate is taken at the reflex site, as before. Its moment
  is then moved to K: `m - r × f`, with `r` from the site to K. The force is unchanged.
- **Setting it.** `set_k` and `set_ee` set K. The Arm writes K's origin, in the reflex site's
  frame, into the control's `PandaConfig.reflex_offset`. A change of K starts a fresh control at
  the next step, as `set_load` does. Each segment logs its `reflex_offset`, and `replay` uses it.
- **The default.** While `NE_T_EE` and `EE_T_K` are both the identity, the offset is zero: the
  thresholds see the wrench at the reflex site, bitwise as before #131. With the Hand, that site
  (`grasp`) is 3.6 mm from EE (`F_T_NE`'s origin) along its axis. Until a client sets setK or
  setEE, the moments the thresholds see therefore differ from `O_F_ext_hat_K`'s by 3.6 mm × f.
- **The internal Cartesian impedance controller (#96).** Its stiffness frame is the same
  `EE_T_K`, so stiffness and thresholds share one K.
- **Torque and combined segments (#97).** They take the same offset as any segment.
- **Native code.** It sets `reflex_offset` itself ([api.md](api.md)). A native `CartesianConfig.EE_T_K`
  sets only the controller's stiffness frame.

[tests/test_fci_stiffness_frame.py](../tests/test_fci_stiffness_frame.py) checks this on
`fci.Arm`, on both robots. Each case presses onto a table until the reflex:
- **H:** the hand, with setK (K 10, 2 and −5 cm from EE, turned 90° about z).
- **HE:** the hand, with setEE and then setK.
- **T:** the mounted pusher, with setEE to its TCP and then setK.

The oracle is a native `TorqueControl` on the profile's own config (the wrench at the site),
fed the same torques. It computes K from MuJoCo's link7 and the frames, apart from the Arm.
The results on siddh (run `20261222T012759Z-i131-run4`, two runs giving the same report byte for byte) and in CI, the same on both robots unless noted:

| Check | Panda | FR3 |
|---|---|---|
| K's origin, the Arm's against the oracle's | within 4.6e-16 m | within 4.0e-16 m |
| The wrench the thresholds see, against the site's moved to K | within 4.4e-16 × max(1, \|f\|); joint torques bitwise | within 3.4e-16 |
| Contact flags, each period, against the prediction at K | equal; first contact at 4353 (H), 5238 (HE), 10523 (T) | equal; 4543, 4543, 10631 |
| The reflex at K's moment (1.5 N m upper) | at the predicted period: 6735 (H), 7404 (HE), 11768 (T) | 6770, 7441, 11813 |
| The same press, thresholds at the site | no contact, no reflex | the same |
| A native `TorqueControl` with the Arm's `reflex_offset`; `replay` | bitwise | bitwise |
| Planted defects: the site's moment (P1), the shift's sign (P2), the lever in world axes (P3), setEE ignored (P5) | each fails the wrench check, 4.7e-2 to 2.3e-1 × max(1, \|f\|) | the same |
| The default: offset zero; a checkpoint refuses a 1 mm offset; native bitwise; setK(identity) no restart | each holds | each holds |
| Joint, torque, combined (#97) and Cartesian impedance (#96) segments | each logs the Arm's offset; the #96 segment's stiffness frame is `EE_T_K`; replay bitwise | the same |

Through franky-sim, the settings test above adds I6 and I7: the table hold with K 30 cm along
EE's x. Its I4 now checks the load's moment against DK's moved to K, which replaces bitwise
equality of the load. pylibfranka's `set_K` reaches the thresholds in
[tests/test_fci_franky_sim_cartesian_impedance.py](../tests/test_fci_franky_sim_cartesian_impedance.py).
setEE moves the thresholds' wrench to EE in [tests/test_fci_feedback.py](../tests/test_fci_feedback.py),
with pylibfranka and the libfranka 0.9.2 C++ client.

[tests/test_fci_idle_hold.py](../tests/test_fci_idle_hold.py) checks the hold between Moves on
both robots. Its results on siddh (run
`20261218T043034Z-i80-run4`, every case passing on both robots):
- **Hold.** In every gap (about 1 s), every period holds the last Move's `q_d` with `dq_d` = 0, or
  after torque control the joints the arm was left at, bitwise; `replay` is bitwise; the next Move
  starts from the gap's last state.
- **Convergence.** Joint 7's lag after a JointMotion shrinks over the gap: 1.2e-3 to 4.5e-5 rad
  (Panda), 4.6e-3 to 2.7e-3 rad (FR3, whose joints have friction).
- **Loads, contact, a disturbance.** A `setLoad` payload is carried through the gap; the hand
  pressed onto a table keeps its contact flags, with no collision, through the gap; a
  `setJointImpedance` change in the gap moves the arm to the new gains' equilibrium (7.2e-5 rad on
  the Panda; within 2.7e-3 rad on the FR3, inside its friction band).
- **Time.** Between published states the Arm's period advances by 1 at each idle step and by 0
  only before a Move's first command or after a setting.
- **Wall clock.** A 1 s pause gave 942 to 953 idle periods while connected.
- **The default.** With `idle="pause"`, every franky-sim report and libfranka's examples are
  byte-identical to those of main before #80 and #81 (f895be5).

**Contact, the reflex and recovery.**
- `setCollisionBehavior`'s nominal thresholds reach the Arm: contact flags above the lower ones,
  the reflex above the upper ones. Until a client sets them, both are the profile's reflex
  thresholds. franky's `Robot` sets 20 N m and 30 N when it connects.
- A reflex ends the period it happens in. The Move is aborted with `kReflexAborted`, and the
  state reads robot mode Reflex with `joint_reflex` or `cartesian_reflex` (whichever channel
  tripped) in `current_errors` and `last_motion_errors`. libfranka raises its
  `ControlException` ("motion aborted by reflex!") with those names.
- The arm then holds for 500 periods under the reflex hold before the server reads another
  command. So the arm a recovery finds does not depend on when the client sends it.
- Moves are refused until `automaticErrorRecovery`. That recovers the Arm and publishes the
  recovered state before it replies: robot mode Idle, no error, collision flags clear.
  `last_motion_errors` keeps the reflex until the next Move starts.
- **A refused motion generator command** takes the same path: the Move is aborted with
  `kReflexAborted`, the state reads robot mode Reflex with the check's bit (as libfranka's
  `Errors` names it) in `current_errors` and `last_motion_errors`, the arm holds for 500 periods,
  and Moves wait for `automaticErrorRecovery`. libfranka raises "motion aborted by reflex!" with
  that name at the client's next read.

**Loads.** `setLoad` reaches the Arm ([Loads](#loads)); franky-sim alone accepts every load and
simulates none.
- Between Moves, the load is accepted. The state that shows it is published before the reply,
  and the next Move runs under it.
- During a Move, it is refused with `kCommandNotPossibleRejected`.
- An invalid load is refused with `kInvalidArgumentRejected`.
- libfranka raises `CommandException` on either refusal, and the last load stays in force.

[tests/test_fci_franky_sim_load.py](../tests/test_fci_franky_sim_load.py) checks this against
[a pylibfranka 0.21.3 client](../tests/fci_load_libfranka_client.py), in CI.

**Who does what.** Each of these happens exactly once:

| | Where | How it is checked |
|---|---|---|
| Gravity | MuJoCo's gravcomp in the model. franky-sim's own torque path, which adds pinocchio's gravity, is replaced. | Zero torque for 3000 ms keeps q within 1e-8 rad. The negative control, franky-sim's own path restored, moves q by 1.6 rad. |
| Low-pass filter | the client: libfranka's control loop, or its own law | The torque TorqueControl published equals the command received, bitwise, at every step. A server-side 100 Hz filter is detected. |
| Rate limiter | the client | The same check. A server-side limiter is detected. |
| Saturation | the actuators' force range | The torque MuJoCo applied is within 1e-9 N m of the published torque. |

The rest follows design section 8:
- **franky-sim** owns the protocol, the Move responses and the desired-state echo (in torque
  control `q_d`, `dq_d` and `ddq_d`). In
  torque control `tau_J_d` echoes the last step's command, and is 0 before any step.
- **In a joint motion,** the echoed `q_d`, `dq_d`, `ddq_d` and `tau_J_d` are the Arm's: the
  desired state it tracked and the torque its internal controller applied. franky-sim's own
  `dq_d` is a smoothed difference, and in velocity mode its `q_d` is the measured q.
- **In a Cartesian motion,** the same, with `q_d` from the inverse kinematics.
- **The Arm** owns q, dq, `tau_J`, the external torque and wrench, the contact and collision
  flags, `O_T_EE`, the end-effector frames, the hand's inertia, the load fields, and the Cartesian desired state
  and elbows (the state table above). libfranka's filter and limiter and franky's motions start
  from `O_T_EE_c`, `O_dP_EE_c`, `O_ddP_EE_c` and the elbow fields, so they must be the robot
  model's. franky-sim's own estimates come from its pinocchio model of q_d, with a different end
  effector that ignores setEE.

**Not yet:**
- **Errors other than the reflex and the motion generator checks.** Torque discontinuity,
  self-collision, power and joint limits measured on the arm, and the like set no bits.
- **Settings without effect:** `setGuidingMode`, `setFilters` and setCollisionBehavior's
  acceleration thresholds ([Settings](#settings-80)).
- **The rest:** the gripper.

### The Panda (#24)

`--robot panda` serves `fci.Arm("panda")` at robot protocol v5, the Panda's (robot system 4.2,
libfranka 0.9.x). The FR3 is unchanged.

- **Identity.** libfranka 0.9.x has no `GetRobotModel`: it downloads a compiled model library
  from the robot and takes its kinematics and dynamics from it alone. Stock franky-sim builds that
  library from its FR3 description for every client. The shim builds it from
  `fci_franky_sim.urdf(model, "panda")`: the plant's own link0 to link7 (compiled inertials, full
  precision), the joint limits of `models.config("panda")`, and link8 the flange. The library is
  compiled by franky-sim's `model_library` with the host's C compiler on first use, and cached in
  `$XDG_CACHE_HOME/mj_franka/model_library`.
- **Not in the client's model:** the rotors' inertia (armature), which a URDF cannot express. The
  hand reaches it as the published end effector (`m_ee`, `F_x_Cee`, `I_ee`), as on a robot.
- **Which mass matrix.** The client's `mass` is the rigid-body mass matrix of links 1 to 7 and the
  end effector it is given. The check compares it with the 7 × 7 arm block of MuJoCo's joint-space
  inertia (`mj_fullM`) of the packaged plant, the fingers at the keyframe's opening and at rest
  (that block is the inertia with the finger joints locked), minus `diag(dof_armature[:7])`. The
  plant integrates the full matrix, armature included: the Panda's armature, 0.6057, 0.6057,
  0.4625, 0.4625, 0.2055, 0.2055 and 0.2055 kg m², is on the diagonal of the plant's matrix and not
  of the client's. Gravity is the arm entries of MuJoCo's `qfrc_bias` at zero velocity, Coriolis
  its change at the state's velocity (the fingers at rest). How far the client's matrix may differ
  from the plant's, and what libfranka's `mass` should mean for a simulated robot: see
  [Feedback at the client](#feedback-at-the-client-25).
- **States** are float64 under v5, so the client reads the Arm's values exactly.
- **Torque control** under v5 is an external controller with a joint velocity generator, ended by
  `motion_generation_finished`: the controller decides, as under v10.
- **Clients checked:** franky-control 2.1.0+libfranka.0.9.2 (franky's index for robot server
  version 5), and [a libfranka 0.9.2 C++ client](../tests/fci_libfranka092_client.cpp) built
  against the tag's headers and linked to the libfranka that franky wheel ships
  ([build script](../tests/build_fci_libfranka092_client.sh)). pylibfranka does not exist for
  0.9.x. Both use `RealtimeConfig::kIgnore` (no realtime kernel on the test hosts).
- **franky's own limits.** franky 2.1.0's libfranka 0.9.2 build plans with the FR3's limits
  (joint velocity 2.62 rad/s, translation 3.0 m/s), not the Panda's, and its FR3 build with the
  Panda's: the two sets are swapped (#127). A plan within them can be refused by the arm, which
  checks its own (#79).

[tests/test_fci_franky_sim_panda.py](../tests/test_fci_franky_sim_panda.py) checks identity,
pairing and the modes;
[test_fci_franky_sim_contact.py](../tests/test_fci_franky_sim_contact.py) and
[test_fci_franky_sim_limits.py](../tests/test_fci_franky_sim_limits.py) run their FR3 cases on
the Panda with `--robot panda`. All run in CI; their checks, declared on #24 before the first run,
and the amendments after run 1, are in the files. Results on siddh (run
`20261217T234512Z-i24-run`; two runs of the Panda test give the same report byte for byte):

| Check | Result |
|---|---|
| The client's poses and zero Jacobians (joints 1 to 7, flange, end effector) at 20 seeded states, against MuJoCo on the plant (≤ 1e-12) | 1.8e-15 and 3.0e-15; its end effector at the state read against the published `O_T_EE`, 4.2e-18 |
| Its mass matrix, Coriolis and gravity torques with its own totals, against the plant's rigid-body terms ([which mass matrix](#the-panda-24)) (≤ 1e-10) | 6.2e-15, 1.1e-14, 4.3e-14 N m |
| Negative control: the same client against stock franky-sim at v5 (the FR3's model) | caught at 1.3e10 × tolerance: gravity off by 1.27 N m, mass by 0.11 (the kinematics agree: the arms share their geometry) |
| pylibfranka 0.21.3 against the Panda; franky 0.9.2 against the FR3 | each refused at connect ("Incompatible library version"); no Move, no step |
| franky `linear.py`, `asynchronous.py`, `velocity_control.py`, its Cartesian client and `waypoints.py`, unchanged, paced as on the FR3 | every motion completes, no error |
| The C++ client's two torque Moves | complete; all 3004 states it read equal the published Arm state exactly (q, dq, `tau_J`, `O_T_EE`, `O_F_ext_hat_K`, `m_ee`) |
| Contact, C++ client, thresholds 5 / 20: a slow press onto the table | contact flags first; the reflex after 6916 commands, "motion aborted by reflex! ["cartesian_reflex"]"; mode Reflex; a Move before recovery aborted; after recovery Idle; the lift, a reconnect and a small motion complete; twice, one trace |
| The same press, upper thresholds 200 N m and 300 N | completes with contact flags and no reflex; `O_F_ext_hat_K` z −33.3 N at its end |
| franky's force reaction, with the table and without | fires at −21.0 N, then the lift completes; without the table only the timeout fires |
| The 14 motion generator boundary cases of the FR3's limits test, with the Panda's limits | each beyond case refused with exactly its error bit (raised by libfranka 0.9.2 as "motion aborted by reflex" or, at a finish, "still moving"), recovered, and the next Move completes; each inside case completes with no error |
| Every case | 0 lost; `replay` bitwise |

### Feedback at the client (#25)

What a libfranka client reads, field by field, on each served arm: the FR3 at robot protocol
v10 (pylibfranka 0.21.3) and the Panda at v5 (libfranka 0.9.2). The protocol, declared before
the first run, is on #25; [tests/test_fci_feedback.py](../tests/test_fci_feedback.py) runs it
and holds the checks, tolerances, amendments and results.

**Per field.** Every field the client reads equals, by message ID, the field the server sent,
exactly; every field the server takes from the Arm equals the Arm's value, cast to the wire's
type (float32 under v10, float64 under v5), exactly. That holds through motion, contact, the
reflex, recovery and the next motion, with an offset and rotated `set_ee`, for the Hand, the
bare flange and a mounted tool. So the per-field meaning is [the Arm's](#the-state), with these
differences on the wire:

| Field | FR3, v10 | Panda, v5 | A controller can use it as |
|---|---|---|---|
| `q`, `dq`, `tau_J`, `tau_ext_hat_filtered`, `O_F_ext_hat_K`, `K_F_ext_hat_K`, contact and collision flags | the Arm's, rounded to float32 | the Arm's, exactly | the simulated measurement; the external estimates are the reflex's (unfiltered, libfranka's sign) |
| `O_T_EE`, `F_T_NE`, `NE_T_EE`, `F_T_EE`, `EE_T_K` | rounded to float32: `O_T_EE` within 3.1e-8 m and 6.9e-8 rad of MuJoCo's link7 pose composed with the flange and `F_T_EE` | exactly; 9e-16 m, 2e-15 rad | the end effector pose; `F_T_NE` the Hand's with the Hand, the identity on the bare flange; `EE_T_K` the identity (`setK` was not called; #80 serves it) |
| `m_ee`, `F_x_Cee`, `I_ee` | float32 | exact | the end effector as configured: the Hand, nothing, or the mounted tool, never a payload |
| `m_load`, `F_x_Cload`, `I_load` | float32 | exact | `setLoad`'s payload, zero until set |
| `m_total`, `F_x_Ctotal`, `I_total` | not sent: the client combines end effector and load | the same | as libfranka computes them |
| `q_d`, `dq_d`, `ddq_d` | the Arm's desired joint state, float32, while it has one (joint motions); otherwise franky-sim's trackers | exact | a joint motion's desired state; distinct from `q` (by up to 4.5e-3 rad in the checked motion) |
| `tau_J_d` | the command of the last step | the same | the commanded torque, without gravity |
| `O_T_EE_d`, `O_T_EE_c`, `O_dP_EE_*`, `O_ddP_EE_c`, `elbow*` | the Arm's Cartesian desired state; `_d` equals `_c` | exact | a Cartesian motion's desired state |
| `dtau_J` | franky-sim's finite difference of `tau_J` | the same | not checked against a model |
| `theta`, `dtheta` | always 0 | always 0 | **unsupported**: no motor-side state |
| `O_ddP_O` | (0, 0, −9.81) as float32 | exact | gravity, as libfranka hard-codes it |
| `control_command_success_rate` | always 1 | always 1 | **unsupported**: lockstep loses no command |
| `robot_mode`, `current_errors`, `last_motion_errors` | the Arm's: Move, Reflex with the tripped channel's bit, Idle after recovery | the same | the reflex and recovery |
| `time` | the message ID in ms | the same | not wall-clock time: a paused server's states also advance it |
| accelerometers | zero | not in v5 | **unsupported** |

**Model feedback.** The client's `Model` is libfranka's rigid-body model of links 1 to 7 plus the
end effector and payload it is given. Against references at the state read after the press and at
20 seeded joint states:
- **Panda:** equal to the plant's rigid body (the arm block of `mj_fullM` less the armature) to
  6e-15 (mass), 1e-14 (Coriolis), 6e-14 N m (gravity) and 4e-15 (Jacobian), with the Hand, the
  bare flange and the pusher. The client's model is the plant's own (#24).
- **FR3:** equal to libfranka's model recomputed on the URDF it was served (franky-sim's), to
  2.4e-14. That URDF is not the plant's: the client's gravity differs from the plant's by up to
  2.2e-6 N m and its mass matrix by 7e-9. Model queries on the FR3 carry that model difference, separate from the wire's float32.

**The rotor inertia, and the contract.** The plant integrates its full joint-space inertia,
armature included; the client's mass matrix does not include the armature. That is the contract:
the client's `Model` is rigid-body, as libfranka's is, and a controller that needs the
plant's response adds `diag(dof_armature)` itself. Whether Franka's own model includes reflected
rotor inertia is unverified until hardware (#7, #18). The difference is large at the wrist. Over
the 21 states:

| | Panda | FR3 |
|---|---|---|
| armature (kg m²) | 0.6057 ×2, 0.4625 ×2, 0.2055 ×3 | 0.195 ×4, 0.074 ×3 |
| armature over the plant's diagonal, median per joint | .34 .21 .37 .33 .82 .79 .97 | .13 .08 .18 .16 .62 .58 .97 |
| ‖M_client⁻¹ M_plant − I‖₂, median (max) | 33 (44) | 39 (41) |

The last row is the relative error, in the worst direction, of the joint accelerations a
controller predicts for a torque with the client's matrix (with the Hand; on the bare flange,
where link 7's own inertia is smaller still, 45 (57) on the Panda and 669 (732) on the FR3).

**Reflex and recovery** (thresholds 5 / 20 N m and N, a slow press onto the table): the client
reads contact flags first, then mode Reflex with `cartesian_reflex` in `current_errors` and
`last_motion_errors` and the collision flags set, one error bit sent for the one name read;
after `automaticErrorRecovery`, Idle with no error; then a lift completes in mode Move. Every
field matches the server's, by message ID, throughout.

Results on siddh, run `20261218T011631Z-i25-fb` (both arms, every case; two runs of each arm give
the same report byte for byte). The amendments before it, all to the scenario or an oracle,
none to a threshold, are in the test.

**Negative controls**, each a deliberate defect the comparison must place at its first sample:
- a stale state, flagged at its message;
- a wrong `F_T_EE`, flagged at `F_T_EE` at its message;
- the Hand's parameters kept with the pusher mounted, flagged at `m_ee` (the model check fails too);
- the pusher sent as a payload, flagged at `m_ee`. The model check passes, because the client's
  totals are the same; only the fields show it;
- on the Panda, armature folded into the served model library: the model check fails by 1.4 in mass.

#### The common corpus (#98)

[tests/test_fci_corpus.py](../tests/test_fci_corpus.py) runs the same scenario on both arms with
the Hand, the bare flange and a mounted tool (`examples/mounted_tool.py`'s pusher). Each
attachment runs twice: once through contact, and once with low thresholds, so the press ends in
the reflex, followed by recovery and a lift. The flange and the tool get a raised table so that
they reach it. Each run then plays out three ways:
- **served:** to the libfranka client;
- **Arm:** through a fresh `fci.Arm` given the served Arm's calls, in process;
- **native:** with `Motion`, `TorqueControl` and `JointImpedance` alone, on one `MjData`.

The test applies three separate criteria. The protocol, declared before the first run, is on #98.
The test holds the checks, bounds, references and results.

- **Native repeatability.** Two native runs are equal. Native equals the served Arm's log, and so
  does the in-process Arm. All of these are bitwise, at every period: q, dq, applied and published
  torque, load, and the desired state. The reflex comes at the same period, though the native
  leg is not told when.
- **Protocol-rounded feedback.** Every check of the section above passes. Every state the client
  read equals the in-process Arm's after the same calls, cast to the wire's type (float32 for the
  FR3, float64 for the Panda), exactly. With every attachment the robot pushes down on the table at
  the press's end (`O_F_ext_hat_K` z): the Hand −20.0 N (FR3) and −20.4 N (Panda), the flange
  −14.9 and −16.7 N, and the tool −18.8 and −19.2 N.
- **Modeled tracking**, per phase, the model's own (float64), over both arms and attachments:

| Phase | max \|q − target\| | position | orientation | bounds declared before the first run |
|---|---|---|---|---|
| free space (the swing; target q_d) | 3.7e-3 – 4.5e-3 rad | 2.7 – 4.0 mm | 4.9e-3 – 5.9e-3 rad | 1e-2 rad, 1e-2 m, 1e-2 rad |
| contact (the torque press; target the client's goal) | 2.3e-2 – 2.8e-2 rad | 17.7 – 21.3 mm | 2.3e-2 – 4.0e-2 rad | 5e-2 rad, 3e-2 m, 5e-2 rad |
| after recovery (the lift; target q_d) | 6.4e-3 – 7.1e-3 rad | 4.2 – 5.1 mm | 7.4e-3 – 1.03e-2 rad | 2e-2 rad, 2e-2 m, 2e-2 rad |

Each of the 30 values is also held as a regression reference, to within 1e-10.

Two runs on one host write the same report byte for byte. Across hosts only the tracking values
are compared, against the references.

Each of three planted defects fails its own criterion and no other, on both arms:
- every native command one period late fails repeatability;
- the feedback cast to the wrong wire type fails feedback;
- joints 1 and 2's servos at 0.8 times their stiffness and damping fail the tracking references.

Results on siddh: run `20261219T160924Z-i98-corpus-run1` set the references, and run
`20261219T163034Z-i98-corpus-run4` made the final runs and the planted defects. The runs between
are recorded in the test.

### What the shim was checked against

[tests/test_fci_franky_sim.py](../tests/test_fci_franky_sim.py) runs the server in-process
against [a pylibfranka 0.21.3 client](../tests/fci_franky_sim_client.py) that imports nothing
from mj_franka. The client runs a joint impedance law, which reads only the state. The test runs
in CI (Linux x86-64), and its checks are declared in the file. Results on siddh (Linux x86-64):

| Check | Result |
|---|---|
| Lockstep: lost cycles; steps per motion; each step answers the latest state; commands as sent, bitwise | 0 lost; 1 + 1500 + 1 (the finishing command) per motion; every case |
| Every state the client read equals the server's state rounded to float32 (q, dq, `tau_J`, `tau_J_d`, `O_T_EE`, `tau_ext_hat_filtered`, `O_F_ext_hat_K`) | all 3004 reads per case, exactly |
| `replay(log)`: the consumed commands repeated natively | bitwise |
| Closed loop: the same law natively, through float32 feedback and the next-step delay | bitwise, with libfranka's filter and limiter in the client too; shaping twice in the model differs |
| The same run three ways: twice free-running, and once paced to 1 ms with the client waiting 0–2 ms at random before each command | one trace hash |
| Motion 1's finishing command delivered again after Move 2 started (#85; libfranka's repeat, arriving late) | dropped (stale 1); Move 2 starts on its own first command, completes, and gives the same trace hash. Without the fix the client fails as it once did in CI: "Unexpected reply to a Move command" after 1503 steps |
| Gravity, filter and limiter once | see the table above |

[tests/fci_franky_sim_examples.py](../tests/fci_franky_sim_examples.py) builds libfranka 0.21.3's
own examples from the tagged sources and runs them against the shim (design, E0, E1, E3 and E4; E4 below):
| Example (unchanged but for `kIgnore` where noted) | Result |
|---|---|
| `echo_robot_state`, unchanged, on a host without a realtime kernel | exits with libfranka's realtime error, as expected there |
| `echo_robot_state`, `kIgnore` | exits 0 after printing 101 states; no step |
| `communication_test`, `kIgnore`: a joint position move to its start, then 10 s of zero torque | exits 0 with its success-rate summary (avg 1.00); 12,009 steps, 0 lost; `replay` bitwise. (Before joint motion generators were served it was blocked at its first Move.) |
| `generate_joint_position_motion`, `kIgnore`: libfranka's 100 Hz filter on the commands | exits 0, "Finished motion"; 7009 steps, 0 lost; both joint segments (the move to its start, then its motion) equal a native `Motion` on the received commands, bitwise; `replay` bitwise. At its finish the filtered command still moves at 1.3e-3 rad/s, so a native `Motion` would refuse the finish (`motion_finished_while_moving`, at its 1e-3 rad/s rest threshold); the Arm's implied-stop rule accepts it (#79) |
| `generate_joint_velocity_motion`, `kIgnore` | exits 0, "Finished motion"; 4010 steps, 0 lost; both segments (position, then velocity) equal native `Motion`, bitwise; `replay` bitwise |
| `cartesian_impedance_control`, `kIgnore`: its model from the served URDF, libfranka's 100 Hz filter; stopped after 5 s | 4989 steps, 0 lost; published equals received, bitwise; `replay` bitwise; the arm held its pose within 1.1e-10 rad |

[tests/test_fci_franky_sim_contact.py](../tests/test_fci_franky_sim_contact.py) puts a table
under the hand. It drives the shim with [a pylibfranka client](../tests/fci_contact_libfranka_client.py)
and with [a franky 2.1.0 client](../tests/fci_contact_franky_client.py) that reacts to the
contact force, as franky's own reaction example does. Neither imports mj_franka. The test runs
in CI, and its checks (and their amendments) are declared in the file.
Results on siddh (run `20261217T060333Z-i117-verify`, at 0.4's collision geometry and FR3 inertials):

| Case | Result |
|---|---|
| pylibfranka, thresholds 5 / 20: a slow press onto the table | contact flags first; the reflex after 1426 commands; `ControlException` "motion aborted by reflex! ["cartesian_reflex"]"; mode Reflex, `cartesian_reflex` in `current_errors` and `last_motion_errors` |
| the same, then a Move, `automaticErrorRecovery`, a lift, a reconnect and a small motion | the Move before recovery aborted; after recovery Idle with no error; the lift, the reconnect (Idle, no error) and the motion complete |
| the same press with upper thresholds 200 N m and 300 N | completes with contact flags and no reflex; `O_F_ext_hat_K` z −51.2 N at its end |
| the server for all of these | 0 lost; `replay` bitwise; the thresholds the Arm used are the client's; the reflex run twice gives one trace |
| franky: a Cartesian impedance motion down, `TorqueReaction(Measure.FORCE_Z < -5.0, TorqueStopMotion())`, then a lift | the force reaction fired at 1.50 s with z −11.26 N, before the 3 s timeout; no error; the lift completes |
| franky without the table (negative control) | the force reaction never fires; the timeout does |

[tests/test_fci_franky_sim_joint.py](../tests/test_fci_franky_sim_joint.py) serves joint motion
generators to [a pylibfranka client](../tests/fci_joint_libfranka_client.py) running the laws
of libfranka's joint examples.
The reference is a native mj_franka `Motion` (no filter, no rate limiter: the client shaped the
command) started from each segment's logged start and stepped with the commands received. The
test runs in CI. Results on siddh:

| Case | Result |
|---|---|
| two joint position motions (5 s each); again; again paced to 1 ms | each completes, robot Idle after; 0 lost; 5000 steps per motion (the finishing command included); native `Motion` bitwise (q, dq, applied torque, q_d, dq_d), none of its checks trips, and it finishes at rest; `replay` bitwise; one trace hash for the three |
| a joint velocity motion (2 s) | the same checks pass; 2000 steps |
| every state read after a joint step | `q_d`, `dq_d`, `ddq_d`, `tau_J_d` equal the Arm's desired state and torque, rounded to float32 |
| a joint position Move and a Cartesian pose Move, both under the Cartesian impedance controller (until #96, which serves them) | both aborted (`Move command aborted!`), no step; the motion after them completes |
| termination, torque: 300 zero torques, then a finishing 0.5 N m on joint 7 | client sent 301; server received those 301 and one repeat of the finishing command (libfranka's), which came after the Move ended; the Arm applied the 301 once each, in order, the last 0.5 N m; joint 7 then moves at 2.8e-3 rad/s; `replay` bitwise |
| termination, joint position: 300 holds, then a finishing command 1 mrad further on joint 7 | the same sequences; the client then reads the finishing q_c as `q_d`; the Arm refuses it (`joint_motion_generator_velocity_discontinuity`, as a native `Motion` does at that command): 300 commands applied, the robot in Reflex, and libfranka raises "Motion finished commanded, but the robot is still moving!" with that error (#79) |
| negative controls: a position command tracked as a hold; velocity `q_d` from the measured q | both differ from native `Motion` (at the first and second step) |

[tests/test_fci_franky_sim_cartesian.py](../tests/test_fci_franky_sim_cartesian.py) serves Cartesian
pose and velocity motion generators to [a pylibfranka client](../tests/fci_cartesian_libfranka_client.py),
to [franky's `waypoints.py`](../tests/fci_waypoints_franky_client.py) and its
[`linear.py`, `asynchronous.py` and `velocity_control.py`](../tests/fci_franky_examples_client.py),
and to [a franky client](../tests/fci_cartesian_franky_client.py) of consecutive Moves. None
imports mj_franka. The reference is a native mj_franka `CartesianMotion` (no filter, no rate
limiter), with the segment's tool, started from each segment's logged start and stepped with the
commands applied. Its checks all run, as the Arm's do (#79), so a native motion that stays
running through a Move shows the client's commands stayed within the robot's limits,
continuously, from the Move's first command. The test runs in CI; its checks, and the amendments
after runs 1 and 2, are declared in the file. Results on siddh (run 3, 3740072):

| Case | Result |
|---|---|
| two Cartesian pose motions (4 s each: 8.8 cm and 0.3 rad), pylibfranka; again | each completes, robot Idle after; 0 lost; native `CartesianMotion` bitwise (q, dq, applied torque, q_d, dq_d, `O_T_EE_c`), FINISHED; every IK solve converged; `replay` bitwise; one trace hash for the two; the arm ends 1.2 to 1.4 mm behind the last command (its tracking lag) |
| a Cartesian velocity motion (3 s) | the same checks; the desired pose moved by the sum of the twists times 1 ms within 9.5e-15 m and 2.2e-15 rad |
| every state read in those motions | the start state carries forward(q) with the tool, at rest; after each step, `O_T_EE_c`, `O_dP_EE_c`, `O_ddP_EE_c`, `elbow_c`, `q_d`, `dq_d`, `tau_J_d` equal the Arm's, rounded to float32 |
| setEE: NE_T_EE 10 cm along z, turned π/6, then a pose motion | `NE_T_EE` published; the start pose is the tool-less one times the tool within 1.1e-16; native bitwise with the tool; without it, the native motion faults at its first step (negative control) |
| franky `waypoints.py`: a joint motion, then three relative waypoints with relative elbows | both complete; segments position, cartesian_pose, each native bitwise and FINISHED; all 2477 commands carry an elbow and `q_d[2]` equals it; the last elbow is the start's q3 − 0.2 within 2.7e-9 rad; the pose reached is the start moved by the waypoints within 2.9e-8 m |
| franky, consecutive Moves: an absolute target with an elbow, a relative turn with `ee_frame` 10 cm along x, a velocity motion | all complete, three segments, each native bitwise and FINISHED; each Move's first command within 1.4e-7 m and 2.1e-7 rad of its published start; the absolute target reached within 3.8e-8 m, the elbow within 6e-9 rad; the `ee_frame` turn swings the end effector 2.99 cm and lands within 2.6e-8 m |
| franky `linear.py`, `asynchronous.py`, `velocity_control.py`, server paced | all complete with no error; segments as declared, `asynchronous.py`'s replaced motion and its replacement in one Move; all eight segments (joint position and velocity, Cartesian pose and velocity) native bitwise and FINISHED; each `linear.py` Move reaches its offset within 2.7e-8 m |
| negative control: the Cartesian desired state restarted from the measured pose each period, with the Arm's checks off | differs from native at the second step |
| the same defect with the Arm's checks on (#79) | the Arm refuses it (`cartesian_motion_generator_acceleration_discontinuity`); the client's Move raises with that error, one reflex abort |

`fci_franky_sim_examples.py` also runs libfranka's own Cartesian examples (E4, `kIgnore`,
libfranka's 100 Hz filter):

| Example | Result |
|---|---|
| `generate_cartesian_pose_motion` | exits 0, "Finished motion"; 12,010 steps, 0 lost; segments joint position (to its start) and Cartesian pose, native `Motion` and `CartesianMotion` bitwise, both FINISHED; `replay` bitwise |
| `generate_cartesian_velocity_motion` (its `setJointImpedance` is libfranka's default, which leaves the servo as packaged, #80) | exits 0, "Finished motion"; 10,009 steps, 0 lost; the same checks pass |

## Performance (E7)

[bench/fci_perf.py](../bench/fci_perf.py) times the shim on siddh (AMD Ryzen Threadripper PRO
7975WX, Linux, Python 3.12). One pylibfranka client, [bench/fci_perf_client.py](../bench/fci_perf_client.py),
which imports nothing from mj_franka, runs four 60 s motions:
- **hold:** torque control, a joint impedance law toward the start;
- **sine:** the same law toward a sinusoid on four joints;
- **joint:** joint positions;
- **cartesian:** Cartesian poses, both under the internal joint impedance controller.

Each runs against:
- native mj_franka with no server;
- the shim paced to 1 ms, three times;
- the shim unpaced, once;
- franky-sim's own MuJoCo server and loop, once.

The server and the client run on one core each (CPUs 8 and 10). The gates and the predictions
are declared in the script, before the first run. Run `20261214T020526Z-pr7-e7`, commit
c890319, host load 0.5–2.2.

**Gates** (design section 6), for each of the 12 paced shim runs: all pass.

| Workload | Real-time factor (≥ 0.99) | Success rate (≥ 0.999) | Server work per cycle, p99 (< 500 µs) |
|---|---|---|---|
| hold | 0.99949–0.99982 | 1.0 (0 lost of 60,000) | 272–286 µs |
| sine | 0.99799–0.99822 | 1.0 | 283–378 µs |
| joint | 0.99973–0.99981 | 1.0 | 288–289 µs |
| cartesian | 0.99978–0.99982 | 1.0 | 298–301 µs |

Every client exited 0 with the robot Idle after its motion. franky-sim publishes
`control_command_success_rate` as a constant 1.0, so the rate here is counted from the commands
the server received: a stepped cycle succeeds when it answered the latest state.

**Where a cycle goes** (paced shim, medians of run 0, µs):

| Workload | Server work | Decode | franky-sim's trackers | `Arm.step` | Serialize and send | Network and client (round trip) | Client's own compute |
|---|---|---|---|---|---|---|---|
| hold | 252 | 7 | 59 | 86 | 93 | 76 | 4 |
| sine | 252 | 7 | 59 | 86 | 92 | 75 | 5 |
| joint | 267 | 7 | 60 | 89 | 104 | 76 | 4 |
| cartesian | 282 | 8 | 61 | 96 | 104 | 82 | 5 |

- **Arm.step natively** (no server): 51–62 µs median, of which `mj_step` is 10–12 µs. So the
  physics is about a sixth of the Arm's cost; the rest is the controller and the Arm's Python
  around it (the state it publishes, the Cartesian desired state). In the server the same call
  takes 86–96 µs.
- **Serialization** (franky-sim's state assembly, packing and `sendto`) and franky-sim's
  trackers together cost more than the Arm.
- **Unpaced**, lockstep runs at 2.9–3.2 times real time: a cycle, server and client, takes
  about 320–350 µs.

**Pacing.** A step's period is 1000.2 µs at p99 in every run. Every one of the 12 runs has one
gap of 5.6–6.0 ms, always at step 16,606. A fixed step under lockstep points to something
deterministic, such as a garbage-collection pause; it is not diagnosed. Besides it, the hold,
joint and cartesian runs have 5–23 periods over 1.1 ms, 11–31 ms of delay in all. The sine runs
have 77–85, up to 4 ms each, 107–121 ms in all, hence their 0.998; that cause is not diagnosed
either.

**Stock franky-sim** (reported, not gated): real-time factor 0.946–0.947 in every workload. Its loop
sleeps to 1 ms after each cycle's work, so each period overshoots by about 57 µs (1057 µs median).
Its success rate was 0.99927 (hold, 28 cycles with two commands) to 1.0. Its own cycle's work,
191–295 µs median, is close to the shim's, because both spend it in the same franky-sim code.

**Predictions** (declared before the run):
- held: work median 120–300 µs (252–282); every shim run passes with no lost cycle;
- missed: `Arm.step` was predicted at 10–40 µs and is 51–62 µs natively. The stock server's
  success rate was predicted to fall below 0.999 and did not.

**No regression for native code.** #82 changed `src/` (`CartesianMotion`'s desired state moved
into a shared function), so the speed gates ran on siddh, base 94f08e3 against 2497e51. Both jobs ran on the frozen
reference or its builds and were removed with it (last in 3c17027,
[contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)):
- the core gate ([benchmark.md](benchmark.md), `bench/siddh-fr3-job.sh`,
  run `20261214T020526Z-fr3`): every primary case passes, outputs equal; median ratios
  0.9994–1.0022, upper bounds 1.0007–1.0052. ctest passed 4 of 4.
- `motion_bench`, the only bench that runs `CartesianMotion`
  (`bench/siddh-motion-gate.sh`, run `20261214T024611Z-motion`,
  20 pairs): Cartesian pose 1.0029 (95% interval 0.9999–1.0047), Cartesian velocity 1.0032
  (0.9997–1.0062), both within the 1.05 gate; joint position 1.0010 (reported). The first run
  of this stage passed no model path and timed nothing; it was rerun unchanged otherwise.

