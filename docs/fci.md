# The FCI backend core (#58)

**Status: no server is connected yet.** `mj_franka.fci` is the server-neutral half of the
adapter in [design/fci_server.md](design/fci_server.md). It imports no FCI server. Nothing here
claims compatibility with any client. Shims for libfranka-sim or franky-sim come later, and
#25 qualifies the fields at the client.

## What it is

`mj_franka.fci.Arm(robot, model=None, keyframe="home", record=True)` is one simulated arm, seen
from an FCI server's backend. The server owns the protocol, the desired state it echoes, missed
cycles, command checks, aborts and recovery. The Arm owns physics, the robot's internal
controller, the reflex and the state the server publishes.

| Call | Effect, from the next `step()` |
|---|---|
| `hold(q=None)` | the internal joint impedance controller holds q (default: where the arm is) |
| `track(q_d, dq_d)` | it tracks the desired state the server computed (`JointImpedance`) |
| `torque(tau)` | the client's published torque, without gravity (`TorqueControl`, libfranka's filter and limiter off: the client applied them) |
| `set_collision_behavior(lower_torque, upper_torque, lower_force, upper_force)` | contact flags above lower; the reflex above upper |
| `set_ee(NE_T_EE)` | libfranka's setEE, column-major 4 × 4 |
| `recover()` | clears the collision flags, re-arms the reflex, holds where the arm is |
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
- **joint:** a `JointImpedance`, for holds and tracking;
- **torque:** a `TorqueControl`;
- **reflex:** a `JointImpedance` with the reflex disarmed.

A change of kind, of thresholds, or a recovery starts a new segment. With `record`, the Arm logs
each segment's start world state and every period's command, measured state, applied torque and
load. That is about 0.5 kB a period, so a long-running server should turn it off.
`mj_franka.fci.replay(log, model)` repeats every segment from its start state with
`JointImpedance` and `TorqueControl` alone, and reports the first difference.

## The state

All values are models. The state is published after the period's physics step: the state a
server sends after period k results from the command applied in period k. Transforms are
column-major 4 × 4, as on the wire. The signs and frames of the external torque and wrench are
mj_franka's; whether they match a real robot's is for #25.

| Field | Source | Units, frame |
|---|---|---|
| `q`, `dq` | MuJoCo's joint positions and velocities | rad, rad/s |
| `tau_J` | the applied joint torque plus the model's gravity compensation | N m |
| `tau_ext_hat_filtered` | the reflex's external joint torque: the constraint torque less joint friction and joint limits. **Not filtered.** The torque the environment exerts on the arm. | N m |
| `O_F_ext_hat_K` | the reflex's wrench (`J J^T w = J tau_ext` at the grasp site), moved to K | N, N m; base frame, about K; the wrench the environment exerts on the arm |
| `K_F_ext_hat_K` | the same wrench, expressed in K | N, N m |
| `joint_contact`, `cartesian_contact` | 1.0 where the load's magnitude exceeds the lower threshold, this period | |
| `joint_collision`, `cartesian_collision` | 1.0 where it exceeded the upper threshold at the reflex; kept until `recover()` | |
| `O_T_EE` | the robot model's kinematics (`CartesianMotion.forward`) at q, with F_T_EE | m; base frame |
| `F_T_NE`, `NE_T_EE`, `F_T_EE`, `EE_T_K` | the Franka Hand's F_T_NE (libfranka's default), `set_ee`, their product, identity | |
| `m_ee`, `F_x_Cee`, `I_ee` | the hand and fingers in the model, at the start state | kg; m in the flange frame; kg m² about the centre of mass, flange frame |
| `_time`, `_period`, `_segment`, `_reflex`, `_reason` | not wire fields; a shim must not send them | |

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
| The table's force on the hand points up | z 20.0 N | z 20.0 N |

Two runs write the same report byte for byte. One step with the state published costs about
48 µs from Python on macOS arm64. That is indicative, not a gate; design section 6 plans the
measurement.
