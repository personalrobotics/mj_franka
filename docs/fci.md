# mj_franka behind an FCI server (#58)

**Status: one server; torque control and joint motion generators.** `mj_franka.fci` is the
server-neutral core of the adapter in [design/fci_server.md](design/fci_server.md). It imports
no FCI server. [`mj_franka.fci_franky_sim`](#franky-sim) serves it through franky-sim: the FR3
over robot protocol v10, in torque control and with joint position and velocity motion
generators, in lockstep with the client, with contact, the collision reflex, its error bits
and recovery.
- It is optional and Linux x86-64 only.
- It is checked only for the clients and modes [below](#what-the-shim-was-checked-against).
- libfranka-sim is the alternative server (design, section 8).
- #25 qualifies the fields at the client.

## What it is

`mj_franka.fci.Arm(robot, model=None, keyframe="home", record=True)` is one simulated arm, seen
from an FCI server's backend. The server owns the protocol, the desired state it echoes, missed
cycles, command checks, aborts and recovery. The Arm owns physics, the robot's internal
controller, the reflex and the state the server publishes.

| Call | Effect, from the next `step()` |
|---|---|
| `hold(q=None)` | the internal joint impedance controller holds q (default: where the arm is) |
| `track(q_d, dq_d)` | it tracks the desired state the server computed (`JointImpedance`) |
| `position(q_c)`, `velocity(dq_c)` | a joint motion generator's command, as the client sent it. The Arm derives the desired state as a native `Motion` does: position, `q_d = q_c` and `dq_d` its difference from the last period's `q_d` over 1 ms; velocity, `dq_d = dq_c` and `q_d` the last one advanced 1 ms. It tracks that with the internal joint impedance controller. The Arm applies no limit checks. |
| `begin()` | a fresh control from the next step, as a native `start()`: a server calls it when a Move starts. A generator's desired state starts at the arm's joints, at rest |
| `torque(tau)` | the client's published torque, without gravity (`TorqueControl`, libfranka's filter and limiter off: the client applied them) |
| `set_collision_behavior(lower_torque, upper_torque, lower_force, upper_force)` | contact flags above lower; the reflex above upper |
| `set_ee(NE_T_EE)` | libfranka's setEE, column-major 4 × 4 |
| `recover()` | clears the collision flags, re-arms the reflex, holds where the arm is, and publishes |
| `step(tag)` | one 1 ms period under the command in force; `tag` (such as the `message_id` answered) is logged |
| `state()` | the latest state, never mutated after it is returned |

- **Commands stay in force until replaced.** A period without a new command repeats the last
  one.
- **Threads.** Every call takes one lock, so a server's network and physics threads can share an
  Arm.
- **After a reflex,** the arm holds where it stopped, with the reflex disarmed, and ignores
  commands until `recover()`. The hold is a model; the real robot's behavior is not specified.

**Segments.** The Arm runs as consecutive segments, each a fresh control started on the arm as
it is:
- **joint:** a `JointImpedance`, for holds, tracking and joint motion generators;
- **torque:** a `TorqueControl`;
- **reflex:** a `JointImpedance` with the reflex disarmed.

A change of kind, of thresholds, a recovery, or `begin()` starts a new segment. With `record`, the Arm logs
each segment's start world state and every period's command, measured state, published and
applied torque, and load. The published torque is TorqueControl's after its own filter and rate
limiter, which the Arm turns off; the applied torque is what MuJoCo applied, which rounds in the
servo split. That is about 0.5 kB a period, so a long-running server should turn it off.
`mj_franka.fci.replay(log, model)` repeats every segment from its start state with
`JointImpedance` and `TorqueControl` alone, and reports the first difference.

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
| `O_F_ext_hat_K` | the reflex's wrench (`J J^T w = J tau_ext` at the grasp site), moved to K | N, N m; base frame, about K; negated: the wrench the arm exerts on the environment |
| `K_F_ext_hat_K` | the same wrench, expressed in K | N, N m |
| `joint_contact`, `cartesian_contact` | 1.0 where the load's magnitude exceeds the lower threshold, this period | |
| `joint_collision`, `cartesian_collision` | 1.0 where it exceeded the upper threshold at the reflex; kept until `recover()` | |
| `O_T_EE` | the robot model's kinematics (`CartesianMotion.forward`) at q, with F_T_EE | m; base frame |
| `F_T_NE`, `NE_T_EE`, `F_T_EE`, `EE_T_K` | the Franka Hand's F_T_NE (libfranka's default), `set_ee`, their product, identity | |
| `m_ee`, `F_x_Cee`, `I_ee` | the hand and fingers in the model, at the start state | kg; m in the flange frame; kg m² about the centre of mass, flange frame |
| `_time`, `_period`, `_segment`, `_reflex`, `_reason` | not wire fields; a shim must not send them | |
| `_published`, `_desired` | not wire fields: the torque the period's control published, without gravity, and in a joint segment the desired state it tracked (`q_d`, `dq_d`, `ddq_d`). A shim may echo them as `tau_J_d`, `q_d`, `dq_d` and `ddq_d` | N m; rad, rad/s, rad/s² |

K is the stiffness frame, which equals EE here because EE_T_K is the identity.

**Not provided.** The server owns `q_d`, `dq_d`, `ddq_d`, `tau_J_d` and the Cartesian desired
and commanded fields. The Arm does not compute `dtau_J`, `theta`, `dtheta`, `elbow`, `O_ddP_O`,
the accelerometers, or the load fields (`m_load`, `I_load`, `F_x_Cload`). A shim leaves those
to the server.

## What has been checked

[tests/test_fci_core.py](../tests/test_fci_core.py) runs on the installed wheel, in CI. It plays
the server's part on both robots, on the packaged model with a table. Each session holds, tracks
a sweep, presses with a client's torque law until the reflex, keeps sending torques during the
reflex, recovers, then tracks a second sweep. The checks are declared in the file.

| Check | Panda | FR3 (macOS arm64) |
|---|---|---|
| Importing `mj_franka.fci` imports no server | pass | pass |
| Segments | joint, torque, reflex, joint | the same |
| Reflex | period 8916, Cartesian force z (channel 9) | period 8944, the same channel |
| Contact flags before the reflex; flags cleared by `recover()` | pass | pass |
| Commands ignored during the reflex: applied = held; sending 0 instead of 5 N m changes nothing, bitwise | pass | pass |
| Subsequent sweep: joint 1 error at its end (≤ 1e-2 rad) | 3.5e-3 rad | 9.3e-4 rad |
| `replay`, from logged start states with the primitives alone | 10,416 periods, bitwise | 10,444 periods, bitwise |
| `O_T_EE` against MuJoCo's flange and F_T_EE (≤ 1e-12) | 8.9e-16 at the start, 1.3e-15 at the reflex | 8.9e-16, 1.0e-15 |
| `m_ee` | 0.76 kg | 0.76 kg |
| The hand's force on the table points down (libfranka's sign; declared as "the table's force points up" before #58 PR 4) | z −20.0 N | z −20.0 N |

Two runs write the same report byte for byte. One step with the state published costs about
48 µs from Python on macOS arm64. That is indicative, not a gate; design section 6 plans the
measurement.

## franky-sim

`mj_franka.fci_franky_sim` serves an Arm through
[franky-sim](https://github.com/TimSchneider42/franky-sim) (main at 3b2423f, unreleased). An
unchanged libfranka 0.21.3 client then connects to `127.0.0.1` as it would to a robot.

```sh
pip install mj-franka -r tests/requirements-fci-franky-sim.txt   # resolved together; Linux x86-64
python -m mj_franka.fci_franky_sim --host 127.0.0.1               # FR3, protocol v10, port 1337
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
- The FR3, over robot protocol v10 (libfranka 0.18 to 0.21), in torque control. That includes a
  motion generator combined with external torque.
- The Panda is refused: franky-sim serves the FR3's model to every client.
- Joint position and velocity motion generators, under the internal joint impedance
  controller. The Arm derives the desired state from the commands as a native `Motion` does,
  and each Move starts a fresh control, as a native `start()` does.
- Cartesian motion generators come in a later PR. The internal Cartesian impedance controller
  is not modeled. Both are refused, and the client sees the Move aborted.

**Lockstep.**
- Physics advances only while a motion runs: one 1 ms step for the motion's first command, then
  one for each command that answers the latest stepped state. A run therefore does not depend on
  wall-clock time.
- While idle, and in a motion until its first command, the paused state is republished every
  millisecond, because libfranka waits for a state in the new mode before it sends a command. A
  client may answer several of these paused states. They are the same arm, so whichever command
  arrives first takes the step.
- `realtime` (the default; `--no-realtime` turns it off) only spaces the steps at least 1 ms apart.
- If no answer to the latest state arrives within 0.5 s, the step runs under the command in
  force and counts as lost.

**How a motion ends.** What libfranka 0.21.3 documents, and what the shim assumes where it does
not:
- **Documented.** `MotionFinished(command)` marks "the last command to be executed before the
  motion terminates". libfranka sends it with `motion_finished` set, and keeps sending it with
  each state until the robot leaves Move (its source, `Robot::Impl::finishMotion`). Here the
  state after the finishing step still reads Move, so libfranka sends it once more; that repeat
  arrives after the Move ended and is not applied. If the robot is still moving, it aborts the Move, and
  libfranka raises "Motion finished commanded, but the robot is still moving!".
- **Modeled.** The finishing command is applied for exactly one period, as a native mj_franka
  `Motion` applies it. Then the Move succeeds. How many periods a robot applies it is not
  documented. franky-sim alone ends the Move without applying it; the shim applies it first.
- **Not modeled.** The "still moving" check, like the motion generators' limit checks: nothing
  runs them (#79). A finishing command that a robot would refuse is applied.
- **After the motion,** physics pauses (lockstep). The arm stays as the last period left it,
  still moving or not, until the next Move. A real robot's internal controller keeps holding
  and converging. For example, franky's `waypoints.py` joint motion ends with its `q_d` within
  2e-7 rad of the last waypoint, but the arm lags it by up to 4.8e-3 rad (joint 7) and moves at
  up to 0.01 rad/s. That lag is the internal joint impedance controller's tracking error at
  the end of the Move. Holding natively, it shrinks to 2.7e-3 rad in 1 s and 8.4e-4 rad in 3 s.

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

**Who does what.** Each of these happens exactly once:

| | Where | How it is checked |
|---|---|---|
| Gravity | MuJoCo's gravcomp in the model. franky-sim's own torque path, which adds pinocchio's gravity, is replaced. | Zero torque for 3000 ms keeps q within 1e-8 rad. The negative control, franky-sim's own path restored, moves q by 1.6 rad. |
| Low-pass filter | the client: libfranka's control loop, or its own law | The torque TorqueControl published equals the command received, bitwise, at every step. A server-side 100 Hz filter is detected. |
| Rate limiter | the client | The same check. A server-side limiter is detected. |
| Saturation | the actuators' force range | The torque MuJoCo applied is within 1e-9 N m of the published torque. |

The rest follows design section 8:
- **franky-sim** owns the protocol, the Move responses and the desired-state echo
  (`O_T_EE_d` and the commanded fields, and in torque control `q_d`, `dq_d` and `ddq_d`). In
  torque control `tau_J_d` echoes the last step's command, and is 0 before any step.
- **In a joint motion,** the echoed `q_d`, `dq_d`, `ddq_d` and `tau_J_d` are the Arm's: the
  desired state it tracked and the torque its internal controller applied. franky-sim's own
  `dq_d` is a smoothed difference, and in velocity mode its `q_d` is the measured q.
- **The Arm** owns q, dq, `tau_J`, the external torque and wrench, the contact and collision
  flags, `O_T_EE`, the end-effector frames and the hand's inertia (the state table above).

**Not yet:**
- **Errors other than the reflex.** Limit violations, discontinuities and the like set no bits.
- **Settings.** The impedance setters (franky-sim drops them; the profile's gains are used),
  and setCollisionBehavior's acceleration thresholds (only the nominal ones are used): #80.
- **Loads.** `setLoad` is published to the client, but not simulated.
- **Motion generator checks.** franky-sim runs none, and the Arm runs none, so a command
  beyond the position, velocity, acceleration or jerk limits is tracked, not faulted. Nor is a
  motion that finishes while moving: #79.
- **The rest:** the gripper, Cartesian motion generators, and the internal Cartesian impedance
  controller.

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
| Gravity, filter and limiter once | see the table above |

[tests/fci_franky_sim_examples.py](../tests/fci_franky_sim_examples.py) builds libfranka 0.21.3's
own examples from the tagged sources and runs them against the shim (design, E0, E1 and E3):
| Example (unchanged but for `kIgnore` where noted) | Result |
|---|---|
| `echo_robot_state`, unchanged, on a host without a realtime kernel | exits with libfranka's realtime error, as expected there |
| `echo_robot_state`, `kIgnore` | exits 0 after printing 101 states; no step |
| `communication_test`, `kIgnore`: a joint position move to its start, then 10 s of zero torque | exits 0 with its success-rate summary (avg 1.00); 12,009 steps, 0 lost; `replay` bitwise. (Before joint motion generators were served it was blocked at its first Move.) |
| `generate_joint_position_motion`, `kIgnore`: libfranka's 100 Hz filter on the commands | exits 0, "Finished motion"; 7009 steps, 0 lost; both joint segments (the move to its start, then its motion) equal a native `Motion` on the received commands, bitwise; `replay` bitwise. At its finish the filtered command still moves at 1.3e-3 rad/s, so a native `Motion` would refuse the finish (`motion_finished_while_moving`, at its 1e-3 rad/s rest threshold); the shim checks nothing (#79) |
| `generate_joint_velocity_motion`, `kIgnore` | exits 0, "Finished motion"; 4010 steps, 0 lost; both segments (position, then velocity) equal native `Motion`, bitwise; `replay` bitwise |
| `cartesian_impedance_control`, `kIgnore`: its model from the served URDF, libfranka's 100 Hz filter; stopped after 5 s | 4989 steps, 0 lost; published equals received, bitwise; `replay` bitwise; the arm held its pose within 1.1e-10 rad |

[tests/test_fci_franky_sim_contact.py](../tests/test_fci_franky_sim_contact.py) puts a table
under the hand. It drives the shim with [a pylibfranka client](../tests/fci_contact_libfranka_client.py)
and with [a franky 2.1.0 client](../tests/fci_contact_franky_client.py) that reacts to the
contact force, as franky's own reaction example does. Neither imports mj_franka. The test runs
in CI, and its checks (and the amendments after its first three runs) are declared in the file.
Results on siddh:

| Case | Result |
|---|---|
| pylibfranka, thresholds 5 / 20: a slow press onto the table | contact flags first; the reflex after 1448 commands; `ControlException` "motion aborted by reflex! ["cartesian_reflex"]"; mode Reflex, `cartesian_reflex` in `current_errors` and `last_motion_errors` |
| the same, then a Move, `automaticErrorRecovery`, a lift, a reconnect and a small motion | the Move before recovery aborted; after recovery Idle with no error; the lift, the reconnect (Idle, no error) and the motion complete |
| the same press with upper thresholds 200 N m and 300 N | completes with contact flags and no reflex; `O_F_ext_hat_K` z −50.8 N at its end |
| the server for all of these | 0 lost; `replay` bitwise; the thresholds the Arm used are the client's; the reflex run twice gives one trace |
| franky: a Cartesian impedance motion down, `TorqueReaction(Measure.FORCE_Z < -5.0, TorqueStopMotion())`, then a lift | the force reaction fired at 1.55 s with z −8.27 N, before the 3 s timeout; no error; the lift completes |
| franky without the table (negative control) | the force reaction never fires; the timeout does |

[tests/test_fci_franky_sim_joint.py](../tests/test_fci_franky_sim_joint.py) serves joint motion
generators to [a pylibfranka client](../tests/fci_joint_libfranka_client.py) running the laws
of libfranka's joint examples, and to [franky's `waypoints.py`](../tests/fci_joint_franky_client.py).
The reference is a native mj_franka `Motion` (no filter, no rate limiter: the client shaped the
command) started from each segment's logged start and stepped with the commands received. The
test runs in CI. Results on siddh:

| Case | Result |
|---|---|
| two joint position motions (5 s each); again; again paced to 1 ms | each completes, robot Idle after; 0 lost; 5000 steps per motion (the finishing command included); native `Motion` bitwise (q, dq, applied torque, q_d, dq_d), none of its checks trips, and it finishes at rest; `replay` bitwise; one trace hash for the three |
| a joint velocity motion (2 s) | the same checks pass; 2000 steps |
| every state read after a joint step | `q_d`, `dq_d`, `ddq_d`, `tau_J_d` equal the Arm's desired state and torque, rounded to float32 |
| a Move under the Cartesian impedance controller; a Cartesian pose Move | both aborted (`Move command aborted!`), no step; the motion after them completes |
| franky `waypoints.py` (`kIgnore`) | the joint waypoint motion completes, 4.8e-3 rad from its last waypoint; native and `replay` bitwise; its Cartesian waypoint motion is refused; no error |
| termination, torque: 300 zero torques, then a finishing 0.5 N m on joint 7 | client sent 301; server received those 301 and one repeat of the finishing command (libfranka's), which came after the Move ended; the Arm applied the 301 once each, in order, the last 0.5 N m; joint 7 then moves at 2.8e-3 rad/s; `replay` bitwise |
| termination, joint position: 300 holds, then a finishing command 1 mrad further on joint 7 | the same sequences; the client then reads the finishing q_c as `q_d`; a native `Motion` would refuse that command (`joint_motion_generator_velocity_discontinuity`), the shim applies it (#79) |
| negative controls: a position command tracked as a hold; velocity `q_d` from the measured q | both differ from native `Motion` (at the first and second step) |
