# Design: mj_franka behind an FCI server (#58)

**Status: proposal, not implemented.** This records the feasibility study for #58 and the plan.
Nothing here is supported until its experiment has run.

**Goal.** An existing Franka application should be able to run against an arm that mj_franka
simulates, changing only the robot address. mj_franka stays an engine you can use by itself,
and its native rollout API is unchanged. The FCI server is an optional compatibility layer.

**Pinned inputs (2026-12-13).**
- [libfranka-sim](https://github.com/BarisYazici/libfranka-sim) at d893e17 (PyPI `franka-sim` 1.1.7).
- libfranka 0.21.3 with libfranka-common 2e090a6, which speaks robot protocol version 10.
- franky-control 2.1.0, whose PyPI wheels bundle libfranka 0.21.3 and are Linux x86-64 only.
- [franky-sim](https://github.com/TimSchneider42/franky-sim) at 3b2423f (PyPI 1.0.4).
- mj-franka 0.2.0.

## Architecture

```mermaid
flowchart TD
  FA["Existing franky applications"] --> FK["franky"]
  FK --> LF["libfranka"]
  CA["Existing C++ applications"] --> LF
  RA["ROS 2 applications"] --> LF
  LF --> RF["Real Franka"]
  LF --> LS["libfranka-sim"]
  LS --> SB["libfranka-sim's own MuJoCo backend"]
  LS -.-> AD["mj_franka FCI adapter (optional extra)"]
  AD -.-> CORE["mj_franka core"]
  NP["Native planning / MPC / learning"] --> CORE
  CORE --> MJ["MuJoCo"]
  HW["mj_franka hardware adapters"] --> LF
  HW --> FK

  classDef proposed stroke-dasharray: 5 5
  classDef offline stroke-dasharray: 2 2
  class AD proposed
  class HW offline
```

- **Solid arrows exist today.** The libfranka-sim paths belong to upstream projects.
  - The hardware adapters (`FrankaRobot`, `FrankyRun`, the sessions) are built and tested
    offline. They have not run on a robot (#7, #18).
- **Dashed arrows and boxes are proposed.** The adapter is a small libfranka-sim backend that
  calls the mj_franka core.
- **The core never imports the adapter.** The base wheel needs no franka-sim, franky,
  libfranka or network access.

## Findings

### 1. The backend injection point

`FrankaSimServer(physics_sim=..., urdf_path=..., host=...)` accepts any object. `import
franka_sim` loads neither MuJoCo nor Genesis. An injected backend never imports the stock one.

**What the server calls on the backend** (every call site in d893e17):

| Kind | Members |
|---|---|
| Lifecycle | `initialize_simulation()`, `start()` (blocks; runs the physics loop on the main thread), `stop()`, attribute `enable_vis` |
| Commands (lock-free rebind, from the UDP thread) | `set_control_mode(ControlMode)`, `update_torques(7)`, `update_joint_positions(7)`, `update_joint_velocities(7)` |
| Optional, found by `hasattr` | `update_cartesian_pose(16, elbow)` and `update_cartesian_velocity(6, elbow)`: their presence turns on Cartesian tracking. `update_ee_transform(16)` takes `F_T_EE`. `joint_space_solver()` gives the IK for the joint-side Cartesian checks. |
| State | `get_robot_state()` returns a dict, read about 1 kHz by the publish thread and also by the Move, idle-hold and recovery paths |
| Gripper physics only | `update_finger_positions(2)`, `get_finger_state()` |

**The state snapshot.**
- **Keys the server reads:** `q`, `dq`, `O_T_EE`, `O_J_EE` (refuses a Move at a singular pose),
  `O_dP_EE` (Cartesian velocity safety check) and, optionally, `self_collision`.
- **Every other key that is a RobotState field is copied onto the wire**, except the fields the
  server owns: `q_d`, `dq_d`, `ddq_d`, `tau_J_d`, `O_T_EE_d/_c`, `O_dP_EE_d/_c`, `elbow_d/_c`.
  So a backend can publish `tau_J`, `tau_ext_hat_filtered`, `O_F_ext_hat_K`, `K_F_ext_hat_K`,
  `joint_contact`/`cartesian_contact`, `joint_collision`/`cartesian_collision`, `m_ee`, `I_ee`,
  `F_x_Cee` and `F_T_NE` with no upstream change. The stock backend leaves the contact and
  external-force fields at zero.

**What a backend cannot do today:**
- **It never learns of a Move, its controller mode, its end, an abort, or a recovery.** Mode
  changes reach it only as `set_control_mode` on a motion's first command. The idle hold is a
  POSITION target at the measured q.
- **Settings are acknowledged and never forwarded:** `SetCollisionBehavior`, `SetLoad`,
  `SetJointImpedance` and `SetCartesianImpedance`. franky's constructor sends
  `setCollisionBehavior(20, 30)`.
- **It cannot raise a reflex.** The server aborts on its own checks and on the backend's
  `self_collision` key, and only when `--enforce-motion-limits` is on.
- **The clock is not shared.** Physics, state publication and command receipt are three threads,
  each paced to the wall clock. A command applies to whichever physics step follows its arrival.
  - libfranka-sim documents the resulting run-to-run drift ("Known issue: run-to-run
    repeatability").
  - Its roadmap names the fix: one physics step per published cycle.

**Can the adapter be built entirely downstream?** Torque mode can: free motion, contact, the
wrench fields and native replay of the commands consumed. Three things need upstream changes;
until then, a pinned subclass that overrides private methods stands in for the hooks:
- the collision reflex at the client's thresholds;
- recovery;
- lockstep timing.

**The smallest upstream changes** (proposed, not yet raised):
- **U1, dependencies:** see section 2.
- **U2, optional backend hooks**, found by `hasattr` like `update_ee_transform`:
  - `on_move(motion_generator_mode, controller_mode)` and `on_motion_end(status)`;
  - `set_collision_behavior(...)`, `set_load(...)`, `set_joint_impedance(K)`;
  - a snapshot key `reflex` (error indices and a reason) that goes to `_latch_and_abort` on every
    run, as a real collision reflex does, not only under `--enforce-motion-limits`.
- **U3, lockstep:** a server option to step the backend once per published state, after the
  command answering it has arrived or the cycle has been counted lost. The backend gains
  `step()`; `MujocoFrankaSim.step()` already exists.

### 2. Dependencies

**The conflict, confirmed by uv's resolver:**
- mj-franka 0.2.0 pins `mujoco==3.14.0`, while franka-sim 1.1.7 requires `mujoco>=3.2,<3.3`. No
  version of franka-sim is compatible.
- franka-sim pins `numpy==1.26.4`, which has no wheels for Python 3.13 or later.

**A diagnostic probe, not a supported install.** It bypassed dependency resolution, so it
supports no claim.
- franka-sim was installed with `--no-deps` beside mj-franka 0.2.0, NumPy 2.5.5 and MuJoCo
  3.14.0.
- `FrankaSimServer` was then built with an injected backend.
- Its protocol, idle-hold, limit and communication-constraint test files passed 414 of 415 tests
  (macOS arm64).
- The one failure, a drain-gate timing test, also fails under franka-sim's own pins (NumPy
  1.26.4, MuJoCo 3.2.7). It is specific to macOS, and franka-sim declares Linux only.

**The only reason for the upper bound** is one `MjSpec` light call in the stock backend
(`light.directional`, removed in MuJoCo 3.3), as their own comment says.

**Proposal U1:** port that call and widen the pins to `mujoco>=3.2` and `numpy>=1.26`.
- With U1, `mj-franka[fci]` can depend on `franka-sim>=<U1 release>` directly, and the core keeps
  its MuJoCo pin.
- The fallback, if U1 is declined, moves `mujoco`, `trimesh` and `robot_descriptions` into a
  `franka-sim[mujoco]` extra.
- Until a compatible franka-sim is released, there is no dependency-consistent install of it
  beside mj-franka. We ship nothing that skips resolution (`--no-deps`, overrides). Evidence
  runs only from a clean, resolved install. This blocks a libfranka-sim integration today, and
  it weighs in the choice of server (franky-sim requires `numpy`, `mujoco` and `pin`
  unpinned).
- We never downgrade MuJoCo.

### 3. Who owns what

Each responsibility has exactly one owner on the FCI path.

| Responsibility | Owner | Notes |
|---|---|---|
| Low-pass filter, rate limiter | **client** (libfranka `control(..., limit_rate, cutoff)`) | 0.21.3 defaults to `limit_rate=false`; franky passes false. The adapter builds mj_franka with `limit_rate=False, cutoff_frequency=1000`, so a command is shaped once, by the client. |
| Desired-state echo `q_d`, `dq_d`, `ddq_d`, `O_T_EE_d`, `elbow_d` | **server** | The client filters against it. The adapter never recomputes it. |
| Missed-cycle extrapolation, communication constraints, late-datagram absorption | **server** | Extrapolated waypoints reach the backend as ordinary commands. |
| Command checks: position, velocity, acceleration and jerk; torque rate; Cartesian joint side | **server** (`--enforce-motion-limits`) | Only one checker runs. The adapter uses mj_franka's robot-side primitive, which has no generator checks. |
| Physics stepping | **adapter** (mj_franka) | It owns `start()`: paced to the wall clock until U3, lockstep after. |
| Gravity | **robot model**: MuJoCo `gravcomp` | Neither the client nor the adapter adds it. |
| Coriolis, torque mode | **client** (`franka::Model::coriolis`, from the served URDF and the published load) | The adapter adds nothing (`TorqueControl`, as on the native path). |
| Coriolis, motion-generator modes | **adapter**: the internal controller's feedforward | As in native `Motion`. |
| Internal joint impedance | **adapter**: mj_franka's `impedance_step` | It is shared with `Motion` and `CartesianMotion`, so the semantics are the same. |
| Internal Cartesian impedance | **nobody**: refused | Not modeled; see the matrix. |
| Client-side impedance laws (franky impedance motions, libfranka examples) | **client**, through torque mode | |
| Torque clamp | **adapter** (servo `forcerange`) | |
| Collision reflex | **adapter** detects it (mj_franka's load and thresholds); **server** aborts | Needs U2, or the pinned subclass until then. Thresholds come from the client's `SetCollisionBehavior`. |
| Contact and external-force estimates | **adapter** (snapshot pass-through) | The fields and units are qualified under #25. |
| Self-collision, measured-velocity safety checks | **server** | The adapter omits `self_collision` at first, which turns that check off. |
| Startup and idle hold, stop, AutomaticErrorRecovery, robot mode, Move responses | **server** | The adapter maps the idle POSITION target to a joint impedance hold. |

**Reuse:**
- **Torque mode** maps onto `TorqueControl` as it is, with the filter and limiter off.
- **Joint position, velocity and Cartesian modes** need the robot-side half of `Motion`: track a
  given (q_d, dq_d) with the internal joint impedance controller, step once and check the
  reflex.
  - That is `impedance_step` in `src/joint_impedance.hpp`, which is internal today.
  - `Motion` itself cannot be used. It recomputes the desired state and runs its own checks, so
    a repeated or extrapolated command would be judged twice and fault.
- **The mode sets do not quite match.**
  - The server accepts the internal Cartesian impedance controller and treats it as joint
    impedance. mj_franka refuses it.
  - The server serves a motion generator combined with external torque; mj_franka offers no
    native API for that combination. Over FCI, the arm is driven by torque and the generator only
    sets the echo, so the torque path covers it.

### 4. Compatibility

**v10 sends RobotState as float32.** Commands are float64. So the client's feedback is rounded,
and a closed loop through the server cannot be bitwise equal to the native one. Section 5
handles this.

| Client | Robot protocol | Status |
|---|---|---|
| libfranka 0.21.3, C++ (FR3) | 10 | **Target.** libfranka-sim's test suite connects a real v10 client. We have not reproduced it yet (E0). |
| libfranka 0.18–0.20 | 10 | Expected; no claim. |
| franky-control 2.1.0, the PyPI wheel (libfranka 0.21.3) | 10 | **Target.** Linux x86-64 only. libfranka-sim's docs say "not officially verified". |
| franka_ros2, on libfranka ≥ 0.18 | 10 | libfranka-sim verified the torque path; we will run nothing, so no claim. |
| libfranka ≤ 0.17 | ≤ 9 | **Blocked**: a different wire format. |
| Panda (FER), libfranka 0.9.2 | 5 | **Blocked on libfranka-sim.** v5 needs a float64 RobotState and a server-side model library. |

**Unchanged clients need a realtime kernel.** libfranka's `Robot(address)` defaults to
`RealtimeConfig::kEnforce`. Its constructor then throws unless `/sys/kernel/realtime` reads 1
and SCHED_FIFO priority is allowed. franky's default is the same.
- Lab robot PCs meet this already.
- siddh (7.0.0-38-generic) does not. Both upstream simulators' own probes pass `kIgnore`.
- **We do not fake the kernel's realtime flag.** On a host without a realtime kernel, a client
  needs `RealtimeConfig::kIgnore`: a one-line source change, recorded as such. Claims of an
  unchanged client hold only on a realtime kernel. E0 records the unchanged example's
  `RealtimeException` on siddh as the expected outcome there.

**Panda later.**
- Adding v5 to libfranka-sim would mean a second wire format and serving a compiled model library.
  That is a large upstream change.
- franky-sim's main branch serves protocols 3 to 10, Panda included, with the model library
  (unreleased; PyPI 1.0.4 predates it). It runs a single loop: commands, `sim.step()`, state, per
  1 ms. That is close to lockstep.
- **So #58 does not remove #24.** It narrows it.
  - Keep libfranka-sim for the FR3. Keep #24, on franky-sim, for the Panda.
  - Build the mj_franka side as a server-neutral backend core, so that each server needs only a
    thin shim.
  - Never put the Panda model behind an FR3 identity.

**Per-mode matrix (FR3, through the adapter).**

| Client command | Controller | Status | Needs |
|---|---|---|---|
| Torques | external | **Phase 1** | `TorqueControl`; reflex via U2 or the pinned subclass |
| Joint positions or velocities | joint impedance | Phase 2 | public `JointImpedance` (PR 1) |
| Cartesian pose or velocity | joint impedance | Phase 3 | mj_franka's Cartesian desired state on the same primitive |
| Any generator | **Cartesian impedance** | **Blocked**: not modeled. The adapter answers the Move with a refusal instead of silently tracking it stiffly (needs U2's `on_move`). | |
| Generator plus external torque (`motion_with_control`) | external | Expected through the torque path | verify |
| Gripper | | Out of scope. The server's kinematic hand or `--no-gripper`; the model's fingers are held open. | |
| `setK`, guiding mode | | Unsupported, as in stock | |

### 5. Proposed experiments

Every tolerance below is declared now, before any comparison. A failure is recorded as it is,
not retuned. All runs are on Linux x86-64.
- **Clients:** the libfranka 0.21.3 examples are built from the tagged sources; franky is the
  2.1.0 PyPI wheel.
- **Server:** the pinned libfranka-sim.
- **Baseline:** the stock server and the adapter take the same client binary, and the stock
  server serves only as a connectivity baseline.
- **Dynamics reference:** native mj_franka.

| ID | What | Pass |
|---|---|---|
| E0 | `communication_test` and `echo_robot_state` against the stock server and the adapter: unchanged, and with the one-line `kIgnore` change | Unchanged: `RealtimeException` on a non-realtime host. With `kIgnore`: both connect, and `communication_test` reports its own success. |
| E1 | Torque: unchanged `joint_impedance_control` (free motion), then a fixture: a torque law presses the hand onto a table until the reflex. The same with a franky impedance motion. | See the equivalence checks below |
| E2 | Fault cycle: reflex, `automaticErrorRecovery()`, then a subsequent motion, on one connection; then disconnect and reconnect | The client sees `kReflex`, the error bits and `ControlException`; recovery succeeds; the next motion completes; a reconnect starts clean |
| E3 | Joint position and velocity: unchanged `generate_joint_position_motion` and `generate_joint_velocity_motion`; franky `waypoints.py` | Each motion finishes; command equivalence |
| E4 | Cartesian pose and velocity: unchanged `generate_cartesian_*_motion`; franky `linear.py` | Same as E3 |
| E5 | External wrench feedback: franky `reaction.py` (`Measure.FORCE_Z`) | Fires on contact with the adapter; never fires on the stock server, whose wrench is zero (negative control) |
| E6 | #25 negative controls: a deliberately stale state, and a wrong `F_T_EE` | The comparison names the field and the first divergent sample |
| E7 | Performance (section 6) | |

Each motion reports supported or blocked separately for each command type: joint position,
joint velocity, Cartesian pose, Cartesian velocity and external torque.

**Equivalence**, following #25 and kept in two separate classes:
- **Command equivalence (open loop).** The adapter logs, per physics step, the command it applied,
  the `message_id` it answered, its mode and the step's start state.
  - Replaying that log natively from the same initial state must give equal applied torques,
    q, dq, tool pose, contact, wrench estimates and reflex period: **bitwise**, same build and
    platform.
  - The snapshot the adapter publishes must equal the native state bitwise before
    serialization.
  - Each field the client reads must equal the server's value rounded to float32, exactly.
  - Missing, duplicate, late and extrapolated cycles are counted.
- **Closed-loop equivalence.** The comparison is made against a native run of the same client
  law with a **transport model**: feedback rounded to float32, and the measured command delay of
  0 or 1 cycle.
  - Under lockstep (U3), with no lost cycles: **bitwise** against that native run.
  - Under the stock clock, the difference is reported, not gated: per-joint maximum error of q,
    tool pose and wrench, first divergence and the clock offset.
  - The divergence from an ideal native run (double feedback, no delay) is reported as the cost
    of the transport.
- **Model feedback.** Compare the client's `franka::Model` (mass matrix, Coriolis, gravity,
  Jacobian, `O_T_EE`) with MuJoCo at matched joint states, with the hand's load:
  - the kinematics within 1e-9 m and 1e-9 rad;
  - the dynamics reported per term, with no gate yet.

  The served URDF's link masses equal `fr3.xml`'s to four decimals (checked). Its joint ranges
  do not: ±2.7501 against our ±2.9007. So the adapter serves the URDF with `franka_description`
  2.9.0's limits, which match the FR3 profile, and publishes the hand's `m_ee`, `I_ee`, `F_x_Cee`
  and `F_T_NE`. The stock server publishes zeros, so a client's model there has no hand.

### 6. Performance

**Indicative only** (macOS arm64, one process, not a gate): the cost of one step from Python on
the FR3, in free space.

| Step | Median | p99 |
|---|---|---|
| `TorqueControl.step` | 7.5 µs | 10.9 µs |
| `Motion.step` | 7.8 µs | 24.5 µs |
| bare `mj_step` | 7.0 µs | |

So the physics and the controller take about 1% of the 1 ms period. The risk to 1 kHz lies in
the server's three Python threads (the GIL, packing, the sleep pacing), not in mj_franka.

**Plan on siddh** (E7):
- **Conditions:** one process per workload, on a quiet host with the load checked first.
- **Workloads:** a 60 s torque hold and a 60 s sinusoidal joint-impedance motion, each run three
  ways:
  1. native mj_franka (C++ and Python);
  2. the stock libfranka-sim, in its own pinned environment;
  3. the adapter, with the same client binary.
- **Decomposition:**
  - physics (`mj_step`);
  - controller (the step minus `mj_step`);
  - serialization (`pack_state`, command decode);
  - network (client receive to send, and loopback latency from `message_id` timestamps);
  - scheduling (the distribution of publish and physics intervals, the RTF, lost cycles, and
    `control_command_success_rate`).
- **Gates, declared now:**
  - the adapter's RTF ≥ 0.99 and success rate ≥ 0.999 over 60 s;
  - the adapter's p99 per-cycle server work < 500 µs;
  - no gate on the stock server, which is reported only.
- **No regression for native planning and MPC:**
  - the core benchmark gate in `docs/benchmark.md` (paired 30-pair median ratio, upper bound
    ≤ 1.05, equal outputs) runs whenever `src/` changes (PR 1);
  - the base install runs the native examples with franka-sim absent;
  - network I/O never enters the rollout loop.

### 7. Using it

```sh
pip install "mj-franka[fci]"                      # only once a compatible server release exists
mj-franka-fci --robot fr3 --bind 127.0.0.1        # loopback by default; no 0.0.0.0 unless asked
```

The extra is not offered until it resolves cleanly with its server. There is no interim
`--no-deps` install.

| User | Change |
|---|---|
| libfranka C++ | The robot address becomes `127.0.0.1`; the examples take it as `argv[1]`. On a host without a realtime kernel, construct with `RealtimeConfig::kIgnore` (a one-line source change). |
| franky | `Robot("127.0.0.1")`, or `--host 127.0.0.1` for its examples. The same realtime note applies. Linux x86-64 only. |
| ROS 2 (`franka_ros2`) | `robot_ip: 127.0.0.1`. Not exercised by us; no claim. |
| Native mj_franka | Nothing. The adapter is never imported. |

**Unsupported:**
- protocol ≤ 9 clients, including the Panda's;
- the internal Cartesian impedance controller;
- gripper physics, `setK` and guiding mode;
- macOS servers (franka-sim declares Linux) and franky on macOS (no wheels);
- checkpointing a connected client's state.

### 8. Recommendation

**Maintain a downstream adapter, built on a server-neutral mj_franka backend core.** Propose
U1–U3 upstream once the prototype has evidence (E0–E2). Do not contribute an mj_franka backend
upstream, and do not write our own FCI server.

| Option | Engineering | Maintenance | Verdict |
|---|---|---|---|
| Downstream adapter, with U1–U3 upstream | One public core primitive, a core of roughly 400 lines, and a shim of roughly 150 lines | We track one pinned server commit. The interim subclass, which overrides private methods, is the fragile part, and U2 retires it. | **Recommended** |
| An mj_franka backend contributed upstream | The same code, plus their CI and review | franka-sim would depend on mj-franka and its exact MuJoCo pin, so upstream would carry our release cadence | No |
| Defer | None | None | Leaves #25 and #24 without a server to qualify against |
| Our own FCI server | The v10 and v5 wire formats, the error model, recovery and pacing | Highest, and duplicates two maintained projects | Not justified: nothing found is a fundamental blocker. Lockstep is a hook (U3), and the Panda is served by franky-sim. |

## Implementation plan

Each PR can be verified on its own, and none merges without a go.

| PR | Scope | Verification |
|---|---|---|
| 1 | **Core, additive:** a public `JointImpedance` (C++ and Python) calling the same internal `one_period` and `impedance_step` as `Motion` and `CartesianMotion`, which stay unchanged, with capture and restore (#71). | The pinned motion traces bitwise; `motion_libfranka` bitwise; the benchmark gate on siddh (≤ 1.05, equal outputs) |
| 2 | **`mj_franka.fci` backend core**, independent of both servers (it imports neither franka-sim nor franky-sim): commands in, one step, a snapshot dict in FCI frames and units, a consumed-command log, and a native `replay(log)` | Offline: recorded command streams replay bitwise; the field table for #25 before serialization; the base wheel imports without franka-sim |
| — | **Before PR 3:** investigate franky-sim's main branch to the same depth as libfranka-sim (backend injection, protocol coverage, dependency compatibility, deterministic stepping, controller ownership) and choose the server to integrate first | A written comparison and a recommendation, agreed before PR 3 |
| 3 | **Shim and launcher for the chosen server**, torque mode: the served URDF with 2.9.0 limits, the hand's load fields, a loopback bind. The `fci` extra. | E0 and E1 free motion on Linux; command equivalence; client float32 exactness; CI on the base install unchanged |
| 4 | **Contact, reflex and recovery:** thresholds from `SetCollisionBehavior`; reflex abort. A pinned subclass until U2. | E1 contact and reflex, E2, E5, E6 |
| 5 | Joint position and velocity modes | E3 |
| 6 | Cartesian pose and velocity modes; refusing Cartesian impedance | E4 |
| 7 | Lockstep (after U3), closed-loop equivalence and the performance study on siddh | Closed-loop bitwise against the transport model; E7 gates |
| U1–U3 | Upstream proposals, raised only after PRs 3–4 have evidence and with your approval | Their CI, plus our E0 on the released version |

The other server follows the first one's PR 4, as a second thin shim over the same core. The
Panda (#24) needs a server that serves protocol v5.

**Out of scope:** teleoperation, ssik, assembly tasks, physical robot trials, gripper
qualification, and contacting upstream maintainers.
