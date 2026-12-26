# Command and feedback matrix (mj-franka 0.5.0)

What runs where, for mj-franka 0.5.0: every command mode on every surface, what it is checked
against, and what is still missing. This page owns that answer. The topic pages explain each
mode and keep their measurements; they link here for the overall picture.

Nothing on this page has run on a physical robot. Every "supported" means simulated, served or
offline against libfranka's own code, never connected to a Panda or an FR3 ([Known gaps](#known-gaps): #7, #18).

**How to read a row.**
- **Arms:** Panda (FER) and FR3, each with its packaged model and profile (`models.config`).
- **End effector** checked: H the Franka Hand, B the bare flange (`hand=False`), T a mounted tool
  on the bare flange (`examples/mounted_tool.py`'s pusher) or a tool set by `NE_T_EE`. A row
  lists only what its tests exercise.
- **Client / profile:** the exact client and the arm it is paired with. The Panda pairs with
  libfranka 0.9.2 (robot protocol v5), the FR3 with libfranka 0.21.3 (v10).
- **Status:** **supported** (runs and is checked), **refused** (the call throws or the server
  aborts the Move; [Refusals](#refusals)), **not offered** (there is no API or no client path),
  **declared no-effect** (accepted and ignored, [below](#settings-accepted-with-no-effect-and-constant-feedback-fields)),
  **untested** (the server accepts it but no test drives it with that client).
- **Test:** `file::check` (`job`): the check's name as the file declares it, and the CI job of
  [.github/workflows](../.github/workflows) that runs the file. "siddh only" marks a test no
  workflow runs. The reference-scene tests need the frozen reference scene, which is exported
  from a private, pinned source (`reference/regenerate.sh`) and is not in the repository;
  `tests/fci_franky_sim_examples.py` builds libfranka 0.21.3's own examples from its tagged
  sources. `tests/check_matrix.py` checks every reference on this page against the files and the
  workflows.
- **Surfaces:** native C++ (`include/mj_franka`), Python (`mj_franka`, the same compiled code
  through bindings), a control's batch kernel in both ([rollout.md](rollout.md)), `mj_franka.fci.Arm` (an FCI server's backend), served clients through
  `mj_franka.fci_franky_sim` (franky-sim, Linux x86-64), and the hardware frontends
  (`FrankaRobot`, C++, built with `-DMJF_LIBFRANKA=ON`; `FrankyRun`, Python, through franky).

<!-- check: run matrix-check repo -->
```sh
python -I tests/check_matrix.py
```
<!-- check: output matrix-check -->
```
PASS
```

## Timed joint targets (`Controller`, `Pool`)

10 ms joint targets, interpolated to 1 ms, tracked by the joint impedance servo ([contract.md](contract.md)).

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H | — | `find_package(mj_franka)` or the wheel's CMake dir | supported | `tests/branching.cpp` (siddh only); `examples/downstream/press.cpp` (`examples`) | — |
| Python | Panda, FR3 | H, B, T | — | the wheel | supported | `tests/test_profiles.py::siblings` (`examples`); `tests/test_models.py::config` (`examples`); `tests/test_self_collision.py::tool` (`examples`); `tests/test_python.py::pool` (siddh only); `tests/test_batch_kernels.py::outcomes` (`examples`); `tests/test_batch_kernels.py::trace groups` (`examples`) | #114 |
| `fci.Arm` | — | — | — | — | not offered | — | — |
| Served clients | — | — | — | — | not offered | — | — |
| `FrankaRobot` `Session` | Panda | H | libfranka 0.9.2 | `-DMJF_LIBFRANKA=ON` | supported offline, never connected | `tests/hardware.cpp::setup` (siddh only); `tests/test_python.py::hardware` (siddh only) | #7 |
| `FrankaRobot` `Session` | FR3 | H | libfranka 0.21.3 against the served FR3 | the pinned `.deb`, Ubuntu 24.04 | supported | `tests/fr3_hardware/e2e.py::timed_stop` (`fr3-libfranka`); `tests/franka_adapters/fr3.cpp` (`fr3-libfranka`) | #18 |
| `FrankyRun` `Session` | Panda | H | franky-control 2.1.0+libfranka.0.9.2 | Python only; franky imported when run | supported offline, never connected | `tests/test_franky.py::agreement` (`examples`); `tests/test_franky.py::closed` (`examples`) | #7 |
| `FrankyRun` `Session` | FR3 | — | — | — | not offered | — | no FR3 franky frontend |

## Joint position and velocity (`Motion`)

[motion.md](motion.md): libfranka's filter and rate limiter, the robot's checks and desired state, the internal joint impedance controller.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H | against libfranka 0.9.2 (Panda) and 0.21.3 (FR3) | — | supported | `tests/motion_libfranka/main.cpp` (`examples`); `examples/downstream/joint_motion.cpp` (`examples`) | — |
| Python | Panda, FR3 | H | — | — | supported | `tests/test_motion.py::reference` (`examples`); `tests/test_motion.py::refusals` (`examples`); `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::checkpoint` (`examples`) | — |
| Batch: `MotionPool` (#100) | Panda, FR3 | H | — | C++ and Python | supported | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::finish` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::stops` (`examples`); `tests/batch_kernels.cpp::planted` (siddh only); `tests/alloc.cpp` (siddh only); `tests/test_batch_kernels.py::outcomes` (`examples`); `tests/test_batch_kernels.py::trace groups` (`examples`) | — |
| `fci.Arm` | Panda, FR3 | H | — | — | supported | `tests/test_fci_checks.py::agree` (`examples`) | — |
| franky 2.1.0 | FR3 | H | franky-control 2.1.0, libfranka 0.21.3 | Linux x86-64 | supported | `tests/test_fci_franky_sim_cartesian.py::FX` (`fci-franky-sim`) | #127 |
| franky 2.1.0+libfranka.0.9.2 | Panda | H | franky's v5 build | Linux x86-64 | supported | `tests/test_fci_franky_sim_panda.py::E5 modes` (`fci-franky-sim`) | #127, #128 |
| pylibfranka 0.21.3 | FR3 | H | — | Linux x86-64 | supported | `tests/test_fci_franky_sim_joint.py::native` (`fci-franky-sim`); `tests/test_fci_franky_sim_limits.py::refused` (`fci-franky-sim`) | — |
| libfranka 0.9.2 C++ | Panda | H | `tests/fci_libfranka092_client.cpp` | built by `tests/build_fci_libfranka092_client.sh` | supported (limit cases only) | `tests/test_fci_franky_sim_limits.py::completed` (`fci-franky-sim`) | #128 |
| libfranka 0.21.3 C++ | FR3 | H | `FrankaRobot` (below); libfranka's own examples | `.deb` or tagged sources | supported | `tests/fr3_hardware/e2e.py::joint_velocity` (`fr3-libfranka`); `tests/fci_franky_sim_examples.py` (siddh only) | — |
| `FrankaRobot` `MotionSession` | Panda | H | libfranka 0.9.2 | `-DMJF_LIBFRANKA=ON` | supported offline, never connected | `tests/test_motion_session.py::agreement` (`examples`) | #7 |
| `FrankaRobot` `MotionSession` | FR3 | H | libfranka 0.21.3 against the served FR3 | the pinned `.deb` | supported | `tests/fr3_hardware/e2e.py::joint_position` (`fr3-libfranka`); `tests/franka_adapters/fr3.cpp` (`fr3-libfranka`) | #18 |
| `FrankyRun` | — | — | — | — | not offered: franky 2.1.0 has no per-period joint motion from Python ([hardware.md](hardware.md#joint-motion-generators-on-a-robot)) | — | — |

## Cartesian pose and velocity, with the elbow (`CartesianMotion`)

[cartesian.md](cartesian.md): libfranka's Cartesian filter and limiter, the robot's inverse kinematics with joint 3 at the elbow.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H | against libfranka 0.9.2 (Panda) and 0.21.3 (FR3) | — | supported | `tests/motion_libfranka/main.cpp` (`examples`); `examples/downstream/cartesian_motion.cpp` (`examples`) | — |
| Python | Panda, FR3 | H, T | — | — | supported | `tests/test_cartesian.py::elbow` (`examples`); `tests/test_cartesian.py::refusals` (`examples`); `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::checkpoint` (`examples`); `tests/test_batch_kernels.py::qualify` (`examples`) | — |
| Batch: `CartesianMotionPool` (#100) | Panda, FR3 | H | — | C++ and Python | supported | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::finish` (`examples`); `tests/test_batch_kernels.py::elbow` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::stops` (`examples`); `tests/batch_kernels.cpp::planted` (siddh only); `tests/alloc.cpp` (siddh only); `tests/test_batch_kernels.py::outcomes` (`examples`); `tests/test_batch_kernels.py::trace groups` (`examples`) | — |
| `fci.Arm` | Panda, FR3 | H | — | — | supported | `tests/test_fci_checks.py::elbow sign` (`examples`) | — |
| franky 2.1.0 | FR3 | H | franky-control 2.1.0 | Linux x86-64 | supported | `tests/test_fci_franky_sim_cartesian.py::ee_frame` (`fci-franky-sim`) | #127 |
| franky 2.1.0+libfranka.0.9.2 | Panda | H | franky's v5 build | Linux x86-64 | supported | `tests/test_fci_franky_sim_panda.py::E5 modes` (`fci-franky-sim`) | #127, #128 |
| pylibfranka 0.21.3 | FR3 | H, T | — | Linux x86-64 | supported | `tests/test_fci_franky_sim_cartesian.py::CV` (`fci-franky-sim`) | — |
| libfranka 0.9.2 C++ | Panda | H | `tests/fci_libfranka092_client.cpp` | as above | supported (limit cases only) | `tests/test_fci_franky_sim_limits.py::cartesian jerk` (`fci-franky-sim`) | #128 |
| libfranka 0.21.3 C++ | FR3 | H | `FrankaRobot`; libfranka's own examples | as above | supported | `tests/fr3_hardware/e2e.py::cartesian_pose` (`fr3-libfranka`); `tests/fci_franky_sim_examples.py` (siddh only) | — |
| `FrankaRobot` `CartesianSession` | Panda | H, T | libfranka 0.9.2 types, offline | `-DMJF_LIBFRANKA=ON` | supported offline, never connected | `tests/test_cartesian_session.py::agreement` (`examples`); `tests/franka_adapters/main.cpp` (`examples`) | #7 |
| `FrankaRobot` `CartesianSession` | FR3 | H | libfranka 0.21.3 against the served FR3 | the pinned `.deb` | supported | `tests/fr3_hardware/e2e.py::cartesian_velocity` (`fr3-libfranka`) | #18 |
| `FrankyRun` | — | — | — | — | not offered | — | — |

## Torque (`TorqueControl`)

[torque.md](torque.md): seven joint torques through libfranka's torque filter and rate limiter, gravity added by the robot.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H | against libfranka 0.9.2 (Panda) and 0.21.3 (FR3) | — | supported | `tests/motion_libfranka/main.cpp` (`examples`); `examples/downstream/torque_law.cpp` (`examples`) | — |
| Python | Panda, FR3 | H | — | — | supported | `tests/test_torque_step.py::exact` (`examples`); `tests/test_torque_step.py::rate_cases` (`examples`) | — |
| `fci.Arm` | Panda, FR3 | H, T | — | — | supported | `tests/test_fci_core.py::segments` (`examples`); `tests/test_fci_stiffness_frame.py::reflex` (`examples`) | — |
| franky 2.1.0 | FR3 | H | franky-control 2.1.0 | Linux x86-64 | supported | `tests/test_fci_franky_sim_contact.py::franky` (`fci-franky-sim`) | — |
| franky 2.1.0+libfranka.0.9.2 | Panda | H | franky's v5 build | Linux x86-64 | supported | `tests/test_fci_franky_sim_contact.py::franky` (`fci-franky-sim`) | #128 |
| pylibfranka 0.21.3 | FR3 | H | — | Linux x86-64 | supported | `tests/test_fci_franky_sim.py::closed loop` (`fci-franky-sim`); `tests/test_fci_franky_sim_contact.py::recovery` (`fci-franky-sim`) | — |
| libfranka 0.9.2 C++ | Panda | H | `tests/fci_libfranka092_client.cpp` | as above | supported | `tests/test_fci_franky_sim_panda.py::E5 modes` (`fci-franky-sim`); `tests/test_fci_franky_sim_contact.py::reflex` (`fci-franky-sim`) | #128 |
| libfranka 0.21.3 C++ | FR3 | H | `tests/fci_combined_client.cpp`, torque Move | the pinned `.deb` | supported | `tests/test_fci_franky_sim_combined.py::torque` (`fr3-libfranka`) | — |
| `FrankaRobot` `TorqueSession` | Panda | H, T | libfranka 0.9.2 types, offline | `-DMJF_LIBFRANKA=ON`; laws are C++ (`TorqueLaw`) | supported offline, never connected | `tests/test_torque_session.py::lifecycle` (`examples`); `tests/franka_adapters/main.cpp` (`examples`) | #7 |
| `FrankaRobot` `TorqueSession` | FR3 | H | libfranka 0.21.3 against the served FR3 | the pinned `.deb` | supported | `tests/fr3_hardware/e2e.py::shaping` (`fr3-libfranka`) | #18 |
| `FrankyRun` | Panda | H | franky 2.1.0+libfranka.0.9.2 | — | not offered beyond `Session` (timed targets, above) | — | — |
| Batch: `TorquePool` (#100) | Panda, FR3 | H | — | C++ and Python | supported | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::stops` (`examples`); `tests/batch_kernels.cpp::planted` (siddh only); `tests/alloc.cpp` (siddh only); `tests/test_batch_kernels.py::outcomes` (`examples`); `tests/test_batch_kernels.py::trace groups` (`examples`) | — |

## External Cartesian impedance (`CartesianImpedance`, `CartesianImpedanceLaw`)

[impedance.md](impedance.md): libfranka's Cartesian impedance example as an external law, sent as torque.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda | H, T | — | the same compiled code, checked through Python | supported | `tests/test_impedance_native.py::same state` (`examples`) | — |
| Python | Panda | H, T | `CartesianImpedance`, `ImpedancePool` | — | supported | `tests/test_impedance_native.py::closed loop` (`examples`); `tests/test_impedance_native.py::batch` (`examples`); `tests/test_impedance_frame.py::neg90` (`examples`); `examples/cartesian_impedance_modes.py` (`examples`); `tests/test_batch_kernels.py::outcomes` (`examples`); `tests/test_batch_kernels.py::trace groups` (`examples`) | — |
| `fci.Arm` | Panda, FR3 | H | the client's law, sent as torque | — | supported (as torque) | `tests/test_fci_core.py::reflex` (`examples`) | — |
| franky 2.1.0 | FR3 | H | franky's `CartesianImpedanceMotion` | Linux x86-64 | supported | `tests/test_fci_franky_sim_contact.py::franky` (`fci-franky-sim`) | — |
| franky 2.1.0+libfranka.0.9.2 | Panda | H | the same | Linux x86-64 | supported | `tests/test_fci_franky_sim_contact.py::franky` (`fci-franky-sim`) | #128 |
| pylibfranka 0.21.3 | FR3 | — | — | — | untested | — | — |
| libfranka 0.9.2 C++ | Panda | — | — | — | untested | — | — |
| libfranka 0.21.3 C++ | FR3 | H | libfranka's `cartesian_impedance_control`; `FrankaRobot` | as above | supported | `tests/fr3_hardware/e2e.py::impedance` (`fr3-libfranka`); `tests/fci_franky_sim_examples.py` (siddh only) | — |
| `FrankaRobot` `TorqueSession` | Panda | H, T | `CartesianImpedanceLaw`, libfranka 0.9.2 types, offline | `-DMJF_LIBFRANKA=ON` | supported offline, never connected | `tests/test_torque_session.py::agreement` (`examples`) | #7 |
| `FrankaRobot` `TorqueSession` | FR3 | H | `CartesianImpedanceLaw`, libfranka 0.21.3 | the pinned `.deb` | supported | `tests/fr3_hardware/e2e.py::impedance` (`fr3-libfranka`) | #18 |
| `FrankyRun` | — | — | — | — | not offered | — | — |

## Internal Cartesian impedance (`InternalController.CARTESIAN_IMPEDANCE`, #96)

[motion.md](motion.md#under-the-internal-cartesian-impedance-controller): a motion generator under a declared model of the robot's closed Cartesian impedance controller.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H, T | — | the same compiled code, checked through Python | supported (a declared model) | `tests/test_cartesian_impedance_internal.py::repeat` (`examples`) | #7 |
| Python | Panda, FR3 | H, T | `Motion`, `CartesianMotion` | — | supported (a declared model) | `tests/test_cartesian_impedance_internal.py::free motion` (`examples`); `examples/cartesian_impedance_modes.py` (`examples`) | #7 |
| Batch: `MotionPool` (#100) | Panda, FR3 | H | `Motion` | C++ and Python | supported (a declared model) | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::stops` (`examples`); `tests/batch_kernels.cpp::planted` (siddh only); `tests/alloc.cpp` (siddh only) | #7 |
| Batch: `CartesianMotionPool` (#100) | Panda, FR3 | H | `CartesianMotion` | C++ and Python | supported (a declared model) | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::finish` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::stops` (`examples`); `tests/batch_kernels.cpp::planted` (siddh only); `tests/alloc.cpp` (siddh only) | #7 |
| `fci.Arm` | Panda, FR3 | H | `begin(cartesian_impedance=True)` | — | supported | `tests/test_fci_franky_sim_cartesian_impedance.py::native` (`fci-franky-sim`) | — |
| franky 2.1.0 | FR3 | H | `controller_mode=CartesianImpedance` | Linux x86-64 | supported | `tests/test_fci_franky_sim_cartesian_impedance.py::franky` (`fci-franky-sim`) | — |
| franky 2.1.0+libfranka.0.9.2 | Panda | H | the same | Linux x86-64 | supported | `tests/test_fci_franky_sim_cartesian_impedance.py::franky` (`fci-franky-sim`) | #128 |
| pylibfranka 0.21.3 | FR3 | H | `ControllerMode.CartesianImpedance` | Linux x86-64 | supported | `tests/test_fci_franky_sim_cartesian_impedance.py::pylibfranka` (`fci-franky-sim`) | — |
| libfranka 0.9.2 C++ | Panda | — | — | — | untested | — | — |
| libfranka 0.21.3 C++ | FR3 | — | — | — | untested | — | — |
| `FrankaRobot` sessions | Panda, FR3 | — | `MotionSession`, `CartesianSession` | — | refused | `tests/test_cartesian_impedance_internal.py::refusals` (`examples`) | #7 |
| `FrankyRun` | — | — | — | — | not offered | — | — |

## A motion generator with an external torque (`external_torque`, #97)

[motion.md](motion.md#with-an-external-torque): libfranka's `control(torque_callback, motion_callback)`, each robot's callback order.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H | against libfranka 0.9.2's and 0.21.3's control loops | — | supported | `tests/motion_libfranka/combined.cpp` (`examples`); `examples/downstream/combined_motion.cpp` (`examples`) | — |
| Python | Panda, FR3 | H | `Motion`, `CartesianMotion` with a native `TorqueLaw` | — | supported | `tests/test_combined_motion.py::C4 transitions` (`examples`); `tests/test_combined_motion.py::C5 checkpoint` (`examples`) | — |
| `fci.Arm` | Panda, FR3 | H | `combined()` | — | supported | `tests/test_fci_franky_sim_combined.py::native` (`fci-franky-sim`) | — |
| franky, pylibfranka | — | — | — | — | not offered: neither has a combined mode | — | — |
| libfranka 0.9.2 C++ | Panda | H | `tests/fci_combined_client.cpp` | as above | supported, but joint velocity refused | `tests/test_fci_franky_sim_combined.py::unserved` (`fci-franky-sim`) | [constant fields](#settings-accepted-with-no-effect-and-constant-feedback-fields) |
| libfranka 0.21.3 C++ | FR3 | H | `tests/fci_combined_client.cpp` | the pinned `.deb` | supported | `tests/test_fci_franky_sim_combined.py::moves` (`fr3-libfranka`) | — |
| Batch: `MotionPool` with laws (#100) | Panda, FR3 | H | `Motion` with `external_torque`, one law per worker | C++ and Python | supported | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::workers` (`examples`); `tests/test_batch_kernels.py::laws` (`examples`); `tests/batch_kernels.cpp::laws` (siddh only); `tests/alloc.cpp` (siddh only) | — |
| Batch: `CartesianMotionPool` with laws (#100) | Panda, FR3 | H | `CartesianMotion` with `external_torque`, one law per worker | C++ and Python | supported | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::workers` (`examples`); `tests/test_batch_kernels.py::laws` (`examples`); `tests/batch_kernels.cpp::laws` (siddh only); `tests/alloc.cpp` (siddh only) | — |
| `FrankaRobot` sessions | Panda, FR3 | — | `MotionSession`, `CartesianSession` with `external_torque` | — | refused | `tests/test_motion_session.py::external` (`examples`); `tests/test_cartesian_session.py::external` (`examples`) | #7 |
| `FrankyRun` | — | — | — | — | not offered | — | — |

## Joint impedance alone (`JointImpedance`)

[api.md](api.md#the-three-layers): the internal joint impedance controller fed a desired state each period, with no filter or limiter; what the FCI server runs.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H | — | the same compiled code, checked through Python | supported | `tests/test_joint_impedance.py::free` (`examples`) | — |
| Python | Panda, FR3 | H | — | — | supported | `tests/test_joint_impedance.py::contact` (`examples`); `tests/test_joint_impedance.py::refusals` (`examples`) | — |
| `fci.Arm` | Panda, FR3 | H | `track`, `hold`, `set_joint_impedance` | — | supported | `tests/test_fci_core.py::subsequent` (`examples`) | — |
| franky 2.1.0 | FR3 | H | `setJointImpedance`; `setK` with contact and the reflex at K (#131) | Linux x86-64 | supported | `tests/test_fci_impedance.py::native` (`fci-franky-sim`); `tests/test_fci_impedance.py::K reflex` (`fci-franky-sim`) | — |
| franky 2.1.0+libfranka.0.9.2 | Panda | H | the same | Linux x86-64 | supported | `tests/test_fci_impedance.py::native` (`fci-franky-sim`); `tests/test_fci_impedance.py::K reflex` (`fci-franky-sim`) | #128 |
| pylibfranka, libfranka C++ | — | — | — | — | untested | — | — |
| `FrankaRobot`, `FrankyRun` | — | — | — | — | not offered: simulation only | — | — |
| Batch: `JointImpedancePool` (#100) | Panda, FR3 | H | — | C++ and Python | supported | `tests/test_batch_kernels.py::standalone` (`examples`); `tests/test_batch_kernels.py::aba` (`examples`); `tests/test_batch_kernels.py::stops` (`examples`); `tests/batch_kernels.cpp::planted` (siddh only); `tests/alloc.cpp` (siddh only); `tests/test_batch_kernels.py::outcomes` (`examples`); `tests/test_batch_kernels.py::trace groups` (`examples`) | — |

## A batch kernel from its control (`make_pool`, #100)

[rollout.md](rollout.md#a-factory-over-the-kernels-make_pool-evaluated-d9-and-d10): `make_pool(control, workers)` returns the batch kernel for a configured standalone control, built from the control's own Panda, configuration and law.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| Python | Panda, FR3 | H | `Controller`, `Motion`, `CartesianMotion`, `TorqueControl`, `JointImpedance`, `CartesianImpedance` | — | supported | `tests/test_batch_kernels.py::make_pool` (`examples`); `examples/make_pool_branching.py` (`examples`) | — |
| C++ | — | — | — | — | not offered: the kernels are the API | — | — |

## Selection over a batch (#101)

[outcomes.md](outcomes.md#selection): eligibility, ranking and selection by the application's scores, the same for every kernel's batch.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| Python | — | — | `RolloutBatch.eligible`, `rank`, `select`, `branchable` | — | supported | `tests/test_selection.py::table` (`examples`); `tests/test_selection.py::permuted` (`examples`); `tests/test_selection.py::properties` (`examples`) | — |
| C++ | — | — | `mj_franka::eligible`, `rank`, `select` | `find_package(mj_franka)` | supported | `examples/downstream/select_cases.cpp` (`examples`); `tests/test_selection.py::native` (`examples`); `tests/alloc.cpp` (siddh only) | — |

## Selective traces and bodies (#101)

[outcomes.md](outcomes.md#selective-traces): a trace of the groups asked for, the requested bodies' poses and velocities after each period and in the terminal record, and `Pool`'s trace, for every kernel's batch.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| Python | Panda, FR3 | H | `trace=` groups, `bodies=`, `RolloutBatch.series`, on the six kernels | — | supported | `tests/test_batch_kernels.py::trace groups` (`examples`) | — |
| C++ | Panda, FR3 | H | `TraceSpec`, `trace_layout`, `parent_outcome` with bodies | the same compiled code, checked through Python | supported | `tests/test_batch_kernels.py::trace groups` (`examples`); `tests/alloc.cpp` (siddh only) | — |

## Application termination (#101)

[outcomes.md](outcomes.md#application-termination-a-compiled-callback): a compiled callback that may stop a candidate during the rollout (`terminate=`), after the robot's own checks, with the statuses `judge` and (inside `Pool`'s tick) `judge_step`, for every kernel's batch.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| Python | Panda, FR3 | H | `terminate=` on the six kernels; `stop_on_contact`, `stop_in_region`; a downstream capsule | — | supported | `tests/test_batch_kernels.py::terminate` (`examples`) | — |
| C++ | Panda, FR3 | H | `Terminate`, `StepView`, `ContactStop`, `RegionStop` | `find_package(mj_franka)` | supported | `examples/downstream/terminate.cpp` (`examples`); `tests/test_batch_kernels.py::terminate` (`examples`); `tests/alloc.cpp` (siddh only) | — |

## The terminal record's cause (#101)

[api.md](api.md#checkpoints): what ended each candidate beyond its status (`cause`, `cause_index`, `cause_value`): the reflex's load channel, the limit's group and joint, `stop_force`'s force, a fault's check and joint, an application stop.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| Python | Panda, FR3 | H | `batch.terminal.cause`, `cause_index`, `cause_value`; `RolloutCause`; on the six kernels; the standalone controls' `fault_cause` | — | supported | `tests/test_batch_kernels.py::cause` (`examples`); `tests/test_batch_kernels.py::standalone` (`examples`) | — |
| C++ | Panda, FR3 | H | `RolloutOutcome::cause`, `RolloutCause`, `StopCause`; the controls' `fault_cause()` | the same compiled code, checked through Python | supported | `tests/test_batch_kernels.py::cause` (`examples`); `tests/alloc.cpp` (siddh only) | — |

## Stateful native laws (#101)

[outcomes.md](outcomes.md#stateful-native-laws): a C++ `TorqueLaw` that declares its state (`state_size`, `save_state`, `restore_state`, `state_id`), carried in each checkpoint's law block by a motion with an external torque and its kernel.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda, FR3 | H | `Motion`, `CartesianMotion`, `MotionPool`, `CartesianMotionPool` with a stateful law; `Checkpoint::law`, `law_size`, `law_id` | `find_package(mj_franka)` | supported | `examples/downstream/stateful_law.cpp` (`examples`); `tests/law_state.cpp` (siddh only); `tests/alloc.cpp` (siddh only) | — |
| Python | — | — | `Checkpoint.law`, `Checkpoint.law_id`, `TorqueLaw.state_id` (read-only; no law with state is defined or batched from Python) | — | supported | `tests/test_batch_kernels.py::laws` (`examples`) | a stateful law runs only from C++ |

## MPC (`SphereMpc`)

[mpc.md](mpc.md): planning while the arm moves, in native simulation.

| Surface | Arms | End effector | Client / profile | Tooling | Status | Test (job) | Gap |
|---|---|---|---|---|---|---|---|
| C++ | Panda | H | — | — | supported | `examples/downstream/mpc_handoff.cpp` (`examples`) | — |
| Python | Panda, FR3 | H | — | — | supported; real-time thresholds diagnostic on hosted runners | `tests/test_mpc.py::parity` (`examples`); `examples/mpc_sphere.py` (`examples`) | — |
| Python `Mpc` (the six controls) | Panda, FR3 | H | — | — | supported | `tests/test_async_mpc.py::sphere` (`examples`); `tests/test_async_mpc.py::controls` (`examples`); `tests/test_async_mpc.py::precedence` (`examples`); `tests/test_async_mpc.py::bodies` (`examples`) | — |
| `fci.Arm`, served clients, `FrankaRobot`, `FrankyRun` | — | — | — | — | not offered | — | — |

## Refusals

Each refusal changes nothing (the constructor throws, the step faults before physics, or the
server aborts the Move with no step), and each has a test.

| Refused | Where | How | Test (job) |
|---|---|---|---|
| A model timestep other than 1 ms | `Motion`, `CartesianMotion`, `JointImpedance` | `std::invalid_argument` / `ValueError` | `tests/test_motion.py::refusals` (`examples`); `tests/test_cartesian.py::refusals` (`examples`); `tests/test_joint_impedance.py::refusals` (`examples`) |
| The internal Cartesian impedance controller with an external torque, or an invalid K_x or EE_T_K | `Motion`, `CartesianMotion` | `std::invalid_argument` / `ValueError` | `tests/test_cartesian_impedance_internal.py::refusals` (`examples`) |
| The internal Cartesian impedance controller on a robot | `MotionSession`, `CartesianSession` | `std::invalid_argument` / `ValueError` | `tests/test_cartesian_impedance_internal.py::refusals` (`examples`) |
| A motion command the robot would refuse (limits, discontinuities, finishing while moving) | `Motion`, `CartesianMotion`, `fci.Arm`, served clients | a fault with libfranka's error name; served: the Move aborts, recovered by `automaticErrorRecovery` | `tests/test_fci_checks.py::agree` (`examples`); `tests/test_fci_franky_sim_limits.py::refused` (`fci-franky-sim`) |
| A torque that changes faster than the robot's torque rate, 1000 N m/s (#134) | `TorqueControl`, `CartesianImpedance`, `TorqueSession` (`run_simulated`), `Motion` and `CartesianMotion` with an external torque, `fci.Arm`, served clients | a fault, `controller_torque_discontinuity`, before the physics step; served: the Move aborts, recovered by `automaticErrorRecovery` | `tests/test_torque_step.py::rate_cases` (`examples`); `tests/test_torque_session.py::rate` (`examples`); `tests/test_fci_franky_sim_limits.py::torque_cases` (`fci-franky-sim`); `tests/test_fci_franky_sim_combined.py::basis_main` (`fci-franky-sim`, `fr3-libfranka`) |
| A motion generator with an external torque on a robot | `MotionSession`, `CartesianSession` | `std::invalid_argument` / `ValueError` | `tests/test_motion_session.py::external` (`examples`); `tests/test_cartesian_session.py::external` (`examples`) |
| `--idle-hold` with `--no-realtime`, or `Server(idle="hold").serve(realtime=False)` | `fci_franky_sim` | the command line exits 2 before serving; `serve` raises `ValueError` and steps nothing | `tests/test_fci_declared.py::refused` (`fci-franky-sim`) |
| A session start misaligned with the arm | `MotionSession`, `CartesianSession`, `Session` | status refused, no setting changed | `tests/test_motion_session.py::refused` (`examples`); `tests/test_cartesian_session.py::refused` (`examples`); `tests/hardware.cpp::setup` (siddh only) |
| `FrankaRobot` with the wrong robot, or a served URDF naming another robot | `FrankaRobot` (libfranka 0.21.3) | `std::invalid_argument` before connecting; `std::runtime_error` after, with no Move and no setting | `tests/fr3_hardware/e2e.py::identity` (`fr3-libfranka`); `tests/fr3_hardware/version_gate.py` (`fr3-libfranka`) |
| A libfranka other than 0.9.2 or 0.21.3 | `mj_franka_hardware` configure | CMake error | `tests/fr3_hardware/version_gate.py` (`fr3-libfranka`) |
| A client of the other protocol (pylibfranka 0.21.3 against the Panda, franky 0.9.2 against the FR3) | served | refused at connect, "Incompatible library version" | `tests/test_fci_franky_sim_panda.py::E4 pairing` (`fci-franky-sim`) |
| A Panda combined joint velocity Move outside torque control's set | served Panda (v5) | `kInputErrorAborted`, "Move command aborted: invalid input provided!" | `tests/test_fci_franky_sim_combined.py::unserved` (`fci-franky-sim`); `tests/motion_libfranka/v5_velocity.cpp` (`examples`) |
| Invalid settings: `setJointImpedance` with NaN, zeros or −1; `setCartesianImpedance` with zeros; any of them during a Move | served | `CommandException`; the last setting stays | `tests/test_fci_impedance.py::refusals` (`fci-franky-sim`) |
| An invalid `setLoad`, or one during a Move | `fci.Arm`, served | `ValueError`; served: `CommandException` | `tests/test_payload.py::E9 refusals` (`examples`); `tests/test_fci_franky_sim_load.py::invalid` (`fci-franky-sim`) |
| A batch's law that leaves its state undeclared (`TorqueLaw::state_size()` −1, D4), or declares state with `state_id()` 0, or whose `state_size()` or `state_id()` is not law 0's ([docs/outcomes.md](outcomes.md#stateful-native-laws)); a law given twice, a null law, or a law defined in Python; laws without `external_torque`, or `external_torque` without laws; a law target nonfinite, missing or rejected by the law's `check_target` ([docs/rollout.md](rollout.md)) | `MotionPool`, `CartesianMotionPool` | `std::invalid_argument` / `ValueError`: at construction before any worker, or before any worker is touched | `tests/batch_kernels.cpp::D4` (siddh only); `tests/law_state.cpp::refusals` (siddh only); `tests/test_batch_kernels.py::refusals` (`examples`) |
| A checkpoint whose law block is another law's: of another `law_id` or size, without the law's state, or with a law block for a motion whose law has none ([docs/outcomes.md](outcomes.md#stateful-native-laws)) | `Motion`, `CartesianMotion` with an external torque; `MotionPool`, `CartesianMotionPool` | `std::invalid_argument`, naming both law blocks, before anything is changed | `tests/law_state.cpp::refusals` (siddh only) |
| A control `make_pool` does not know (any type but the six controls) | `make_pool` | `TypeError`, naming the type and the supported controls, before any pool is built | `tests/test_batch_kernels.py::make_pool` (`examples`) |
| A checkpoint from another model, profile or control, or of another layout ([docs/rollout.md](rollout.md)) | `Controller`, `Motion`, `JointImpedance`, `TorqueControl` | `ValueError` | `tests/test_profiles.py::refused` (`examples`); `tests/test_self_collision.py::identity` (`examples`); `tests/test_joint_impedance.py::restore` (`examples`); `tests/test_rollout_contract.py::layouts` (`examples`); `tests/test_batch_kernels.py::checkpoint` (`examples`) |
| A batch's parent of another model, layout or control configuration, or one that may not be branched from; periods outside [0, T]; malformed or nonfinite targets, commands, elbows or gains ([docs/rollout.md](rollout.md)) | `Pool`, `ImpedancePool`, `TorquePool`, `JointImpedancePool`, `MotionPool`, `CartesianMotionPool` | `std::invalid_argument` / `ValueError`, before any worker is touched | `tests/test_rollout_contract.py::refusals` (`examples`); `tests/test_batch_kernels.py::refusals` (`examples`) |
| Scores of another length or shape, or not real numbers; an `accept` mask of another length, or a value that is no status; `maximize` not a bool ([docs/outcomes.md](outcomes.md#selection)) | `RolloutBatch.eligible`, `rank`, `select` | `ValueError` / `TypeError`; C++: spans of other sizes, `std::invalid_argument` | `tests/test_selection.py::refusals` (`examples`) |
| A trace group that is unknown or the kernel's trace has not, an empty group list, the `bodies` group without bodies, an unknown body name or a body id out of range; a trace, group or body of the wrong type; `series` without a trace or of a group not traced ([docs/outcomes.md](outcomes.md#selective-traces)) | `Pool`, `ImpedancePool`, `TorquePool`, `JointImpedancePool`, `MotionPool`, `CartesianMotionPool` (Python); `RolloutBatch.series` | `ValueError` / `TypeError`, before any worker is touched; C++: `std::invalid_argument` | `tests/test_batch_kernels.py::trace groups` (`examples`) |
| Candidate ids that repeat, number other than one per candidate, or are not integers ([docs/outcomes.md](outcomes.md)) | `Pool`, `ImpedancePool`, `TorquePool`, `JointImpedancePool`, `MotionPool`, `CartesianMotionPool` (Python) | `ValueError` / `TypeError`, before any worker is touched | `tests/test_batch_kernels.py::refusals` (`examples`) |
| A `terminate=` callback built for another model; a capsule of another name or `mj_franka` version, or holding no callback; an object that is no callback; a built-in's unknown body or geom, reason below 1, NaN bound or lower bound above the upper ([docs/outcomes.md](outcomes.md#application-termination-a-compiled-callback)) | `Pool`, `ImpedancePool`, `TorquePool`, `JointImpedancePool`, `MotionPool`, `CartesianMotionPool`; `stop_on_contact`, `stop_in_region` | `ValueError` / `TypeError`, before any worker is touched; C++: `std::invalid_argument` | `tests/test_batch_kernels.py::terminate` (`examples`) |

## Settings accepted with no effect and constant feedback fields

Accepted, so a client written for a robot runs unchanged, but nothing simulates them. Each is
declared here and in [fci.md](fci.md#settings-80). The server logs each setting once
(`fci_franky_sim.NO_EFFECT`), and `tests/test_fci_declared.py` checks the line, that the trace
is unchanged and that the fields hold their values, on both arms.

| Setting or field | Arms | Served as | Status | Test (job) |
|---|---|---|---|---|
| `setGuidingMode` | Panda, FR3 | accepted, no effect: no one guides the simulated arm | declared no-effect | `tests/test_fci_declared.py::logged` (`fci-franky-sim`); `tests/test_fci_declared.py::no effect` (`fci-franky-sim`); `tests/test_fci_impedance.py::no effect` (`fci-franky-sim`) |
| `setFilters` (protocol v5) | Panda | accepted by franky-sim, no effect: the client filters | declared no-effect | `tests/test_fci_declared.py::logged` (`fci-franky-sim`); `tests/test_fci_declared.py::no effect` (`fci-franky-sim`) |
| `setCollisionBehavior`'s acceleration thresholds | Panda, FR3 | accepted, no effect: the nominal thresholds apply in every phase | declared no-effect | `tests/test_fci_declared.py::logged` (`fci-franky-sim`); `tests/test_fci_declared.py::no effect` (`fci-franky-sim`) |
| `setCartesianImpedance` under the joint impedance controller | Panda, FR3 | recorded; applies only to a later Move under the internal Cartesian impedance controller | declared no-effect | `tests/test_fci_declared.py::no effect` (`fci-franky-sim`); `tests/test_fci_impedance.py::no effect` (`fci-franky-sim`) |
| `theta`, `dtheta` | Panda, FR3 | always 0: no motor-side state | declared no-effect | `tests/test_fci_feedback.py::constant` (`fci-franky-sim`); `tests/test_fci_declared.py::constant` (`fci-franky-sim`) |
| `control_command_success_rate` | Panda, FR3 | always 1: lockstep loses no command | declared no-effect | `tests/test_fci_feedback.py::constant` (`fci-franky-sim`); `tests/test_fci_declared.py::constant` (`fci-franky-sim`) |
| accelerometers | FR3 (not in v5) | zero | declared no-effect | `tests/test_fci_feedback.py::constant` (`fci-franky-sim`); `tests/test_fci_declared.py::constant` (`fci-franky-sim`) |
| A Panda combined joint velocity Move whose velocities stay inside torque control's set | Panda | served as torque control, its velocities ignored ([fci.md](fci.md#a-motion-generator-with-an-external-torque)) | declared no-effect | `tests/test_fci_declared.py::accepted` (`fci-franky-sim`); `tests/test_fci_declared.py::logged` (`fci-franky-sim`) |

## Feedback per arm

What a client reads, by field ([fci.md](fci.md#feedback-at-the-client-25) has the full table
and tolerances). Both arms: every field read equals the field sent by message ID, exactly, and
every field taken from the `Arm` equals the `Arm`'s value cast to the wire's type, with the Hand,
the bare flange and a mounted tool.

| Field group | FR3, v10 (pylibfranka 0.21.3) | Panda, v5 (libfranka 0.9.2 C++) | Test (job) |
|---|---|---|---|
| Measured state, external estimates, contact and collision flags | float32 | float64, exact | `tests/test_fci_feedback.py::mapping` (`fci-franky-sim`) |
| End effector frames (`O_T_EE`, `F_T_NE`, `NE_T_EE`, `F_T_EE`, `EE_T_K`) | float32 | exact | `tests/test_fci_feedback.py::frame` (`fci-franky-sim`) |
| End effector and load inertials | float32; `*_total` combined by the client | exact; the same | `tests/test_fci_feedback.py::totals` (`fci-franky-sim`) |
| Desired joint and Cartesian state | the `Arm`'s, while it has one | the same | `tests/test_fci_feedback.py::distinct` (`fci-franky-sim`) |
| Reflex, recovery, error bits | the `Arm`'s | the same | `tests/test_fci_feedback.py::recovery` (`fci-franky-sim`) |
| The client's `Model` | franky-sim's FR3 URDF, not the packaged FR3 | the plant's rigid body, links 1 to 7 | `tests/test_fci_feedback.py::model` (`fci-franky-sim`); `tests/test_fci_franky_sim_panda.py::E2 identity, dynamics` (`fci-franky-sim`) |
| Constant fields | [above](#settings-accepted-with-no-effect-and-constant-feedback-fields) | the same | `tests/test_fci_feedback.py::constant` (`fci-franky-sim`) |
| Common corpus (#98), H, B, T: native repeatability. Two native runs (`Motion`, `TorqueControl`, `JointImpedance`), native against the served log, and an in-process `Arm` against it | bitwise, every period, through contact, the reflex and recovery | the same | `tests/test_fci_corpus.py::served` (`fci-franky-sim`); `tests/test_fci_corpus.py::Arm` (`fci-franky-sim`) |
| Common corpus, H, B, T: every state read against the in-process `Arm`, after the wire cast | float32, exact | float64, exact | `tests/test_fci_corpus.py::in process` (`fci-franky-sim`) |
| Common corpus: contact wrench sign at the table for the Hand, the bare flange and the tool | `O_F_ext_hat_K` z < −1 N at the press's end | the same | `tests/test_fci_corpus.py::sign` (`fci-franky-sim`) |
| Common corpus, H, B, T: modeled tracking per phase, against declared bounds and regression references (1e-10) | free space, contact, after recovery | the same | `tests/test_fci_corpus.py::free` (`fci-franky-sim`); `tests/test_fci_corpus.py::contact` (`fci-franky-sim`); `tests/test_fci_corpus.py::recovered` (`fci-franky-sim`) |

## Known gaps

| Gap | Disposition |
|---|---|
| No path has run on a physical Panda (#7) | open; nothing here claims hardware behavior |
| No path has run on a physical FR3; its system version and served URDF name are assumed (#18) | open |
| FR3 link0–link2 hulls make false self-contacts with the hand and fingers: 2–5% of self-contacts on held-out sets, up to 31 mm. The full per-link decomposition met the gates at 1.2–1.7 times the step cost and was rejected (#114, [design](design/collision_geometry.md)) | shipped as a known gap in 0.4 |
| franky 2.1.0 plans with the FR3's limits on the Panda and the Panda's on the FR3 (#127); the arm refuses what exceeds its own | open; upstream |
| The served Panda's model library is compiled on first use and needs a C compiler (#128) | open |
| Panda dynamics outside the declared tolerance against libfranka's model: M worst 6.0% against 5%, C·dq 13% against 10%, ddq p95 85% against 10% (#115, [design](design/official_dynamics.md)). The FR3 is within round-off | open |
| No Panda `FrankaRobot` (libfranka 0.9.2) end to end against a served Panda; the FR3's runs in `fr3-libfranka` | open |
| pylibfranka gives no Panda client: it does not exist for libfranka 0.9.x | none possible; the Panda is checked with franky's v5 build and a libfranka 0.9.2 C++ client |
| Hosted CI runners can differ from each other in the last digit of `tests/test_fci_feedback.py`'s orientation-error and `wrench_max` report figures (CI run 50503285703); the traces are unchanged, and on siddh main and this branch give byte-identical reports (run `20261219T152637Z-i98-feedback`) | byte identity is claimed per host, not across hosted runners; across hosts, `tests/test_fci_corpus.py` compares only its tracking values, with references to 1e-10 |
| The reference-scene tests (`equivalence`, `branching`, `alloc`, `hardware` ctests; `tests/test_python.py`) run only where the frozen reference scene exists | siddh only; no hosted runner has the private pinned source |
