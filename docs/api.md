# mj_franka API

mj_franka drives a Franka Panda in MuJoCo the way the real robot is driven. It sends one
7-joint target per 10 ms tick to joint impedance servos, with libfranka's Coriolis feedforward,
the collision reflex and the Panda limit monitor. It also runs batches of such rollouts on a
persistent worker pool.

[contract.md](contract.md) defines what a tick does. This page covers how to call the library.
[hardware.md](hardware.md) covers the real robot's side: the torque session, its trace and how it ends.

## Building and installing

**C++.** Every wheel ships the headers, a static library and a CMake package:
`mj_franka.get_cmake_dir()`, `get_include()` and `get_library()` find them
([cpp.md](cpp.md)). From a checkout, build and install the same package; the library links the
`libmujoco` of the pinned `mujoco==4.2.0` wheel:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=<prefix>
cmake --build build -j && cmake --install build
```

A downstream project uses `find_package(mj_franka 0.6 REQUIRED)`, then
`target_link_libraries(<t> PRIVATE mj_franka::mj_franka)` and `mjf_link_mujoco(<t>)`, which
sets the rpath to MuJoCo. [examples/downstream/](../examples/downstream/) is a complete
out-of-tree program.

**Python.** Run `pip install .`. The only runtime dependencies are `mujoco==4.2.0` and `numpy`.

## The three layers

| Layer | C++ | Python | Owns | Shared across threads |
|---|---|---|---|---|
| Model | `PandaModel(const mjModel*, PandaConfig)` | `Panda(MjModel, Config)` | resolved ids, config | yes (read-only) |
| Controller | `Controller(const PandaModel&)` | `Controller(panda)` | 36 controller scalars, scratch | no: one per thread |
| Pool | `Pool(const PandaModel&, workers, pin = true)` | `Pool(panda, workers, pin=True)` | one `mjData` + `Controller` per worker | no: one caller at a time |

- **`PandaConfig`** names the joints, actuators, finger motors and reflex site. It also sets:
  - the tick and the number of substeps;
  - the target mapping: `kDirect` gives ctrl = q (the frozen reference's servo); `kAffine` is
    the general affine servo, which leaves an unlimited joint or control unclamped and refuses a
    zero gain;
  - `interpolate`: ramp each tick's target linearly from the previous one, reaching it at the
    tick's last physics step, instead of stepping to it at the tick's start (off by default);
  - switches for the feedforward, the reflex and the limits, with their thresholds;
  - `grasp_force`: the total grasp force (N, default 60), Franka's grasping force, summed over
    both fingers. Each finger motor gets −`grasp_force`/2 every tick. A value below 0, or one
    whose half falls outside a finger motor's `ctrlrange`, is refused when the model is built;
    the packaged models allow up to 70 N, Franka's continuous maximum. Before 0.4 each finger got
    the full value, twice the force.

  `PandaConfig::assembly_m1()` (Python `Config.assembly_m1()`), the retired frozen reference's
  controller (the defaults with a 120 N grasp), is deprecated: C++ marks it `[[deprecated]]` and
  Python warns `DeprecationWarning`. Its removal is targeted for 0.7; set `grasp_force = 120.0` on
  a default `PandaConfig` instead. `PandaConfig::panda()` and
  `PandaConfig::fr3()` are the robots as they run (Python `mj_franka.models.config("panda")` and
  `"fr3"`); `robot` names the profile, and a model that names its robot takes only that profile
  ([fr3.md](fr3.md#the-profile)). The model owns the servo gains: the library reads them and never
  sets them.
- **`Motion(const PandaModel&, MotionConfig)`** (Python `Motion(panda, MotionConfig(type))`)
  runs libfranka-style joint-position and joint-velocity motions, one 1 ms period per command:
  [motion.md](motion.md). With `MotionConfig.external_torque`, a `TorqueLaw` (constructed with
  it) applies the torque instead of the internal controller, as libfranka's
  `control(torque_callback, motion_callback)` does ([motion.md](motion.md#with-an-external-torque)).
  **`MotionPool(panda, config, workers)`** runs batches of joint position or velocity command
  sequences from one motion checkpoint (`motion_joint_impedance` under the joint impedance
  controller, `motion` under the internal Cartesian one, or with an external torque), with an
  optional finishing period per candidate. **`MotionPool(panda, config, laws)`** (Python
  `MotionPool(panda, config, workers, laws=law)`) runs them with an external torque (#97): one law
  per worker, which the caller owns (Python copies one native law per worker), each declaring its
  state (`TorqueLaw::state_size()`, D4; a law with state saves it into each checkpoint's law block,
  below), with a law target per period ([rollout.md](rollout.md), #100).
- **`CartesianMotion(const PandaModel&, CartesianConfig)`** (Python
  `CartesianMotion(panda, CartesianConfig(type))`) runs libfranka-style Cartesian-pose and
  Cartesian-velocity motions, with the optional elbow, the same way: [cartesian.md](cartesian.md).
  **`CartesianMotionPool(panda, config, workers)`** runs batches of pose or twist command
  sequences, each with optional elbows, from one Cartesian motion checkpoint (`cartesian_motion`
  under the joint impedance controller, `cartesian_motion_external` under the internal Cartesian
  one, or with an external torque), with an optional finishing period per candidate; with laws as
  `MotionPool`'s ([rollout.md](rollout.md), #100).
  On a robot, `MotionSession` and `CartesianSession` hand the same commands to libfranka
  ([hardware.md](hardware.md)).
- **`TorqueControl(const PandaModel&, TorqueConfig, bool check_rate = true)`** (Python
  `TorqueControl(panda, TorqueConfig(), check_rate=True)`) runs libfranka-style external torque
  control: seven joint torques per 1 ms period through libfranka's filter and torque rate
  limiter, the robot's torque rate check, then one physics step and the reflex:
  [torque.md](torque.md).
  **`TorquePool(panda, config, check_rate, workers)`** (Python `TorquePool(panda, config,
  workers, check_rate=True)`) runs batches of torque sequences from one torque checkpoint, each
  candidate through its own filter, limiter, rate check and reflex
  ([rollout.md](rollout.md), #100).
- **`JointImpedance(const PandaModel&)`** (Python `JointImpedance(panda)`) is the robot's internal
  joint impedance controller alone. Per 1 ms period it tracks a desired state (q_d, dq_d) that the
  caller supplies, for one physics step, then runs the reflex. It applies no filter, rate limiter
  or command checks: whoever makes the desired state owns them, such as an FCI server (#58). The
  same desired states give the same arm as `Motion`, bitwise ([motion.md](motion.md#one-period),
  step 4).
  **`JointImpedancePool(panda, workers)`** runs batches of desired-state sequences from one
  joint_impedance checkpoint, `q_d` and `dq_d` as two arrays ([rollout.md](rollout.md), #100).
- **`CartesianImpedance(const PandaModel&, ImpedanceConfig)`** (Python
  `CartesianImpedance(panda, ImpedanceConfig())`) is an external Cartesian impedance controller on
  `TorqueControl`: libfranka's example law, computed natively each period from the arm's own
  state. **`ImpedancePool(panda, config, workers)`** runs batches of candidate target sequences
  from one checkpoint, each item with its own feedback and, optionally, its own gains:
  [impedance.md](impedance.md#the-controller).
- **`SphereMpc(const PandaModel&, MpcConfig)`** (Python `SphereMpc(panda, MpcConfig())`, on the
  model `sphere_scene(task)` builds) runs #38's sphere reach with an executor thread that steps
  the arm every 1 ms and a planner thread that replans continuously: it branches the candidates
  from the predicted state at the next handoff and delivers the winner to start there. Neither
  thread takes the GIL; `wait()` releases it, and `ticks()`, `events()` and `decisions()` copy
  the bounded logs out as arrays: [mpc.md](mpc.md#planning-while-the-arm-moves).
- **`Mpc<Control>(const PandaModel&, MpcOptions, ...)`**, on any of the six controls with its
  kernel's arguments (`Mpc<CartesianImpedance>(panda, options, impedance_config)`,
  `Mpc<Controller>(panda, options)`), is `SphereMpc`'s executor and handoff rules without its
  task: the application plans on its own thread with `next_request`, `submit`, `decline` and
  `fail`, the handoff check can include scene bodies, an application `Terminate` can end the run,
  and the run's end is a checkpoint with a rollout's status:
  [mpc.md](mpc.md#the-executor-without-the-sphere). Python's `Mpc(controller, lead=, horizon=,
  fallback=, planner=)` takes seconds and plans with a `planner=` callable or with `requests()`,
  `submit` and `decline`, on the same six controls, with `check=HandoffCheck(bodies=...)`,
  `terminate=` and the tick log's `trace=` and `bodies=`: [from Python](mpc.md#from-python).
  `wait(timeout)` joins the executor alone; `wait_planner(timeout)` joins the `planner=` thread,
  which can outlive the run. Call it before reusing anything `plan` uses, such as a pool
  ([async_mpc.md](async_mpc.md#waiting-for-the-planner-before-reusing-what-it-uses-219)).
- **Observation mode** (`MpcPrediction::kObserved`, Python `prediction="observed"`) builds every
  request from timestamped `ObservationRecord`s alone, never the executor's state: a simulated
  sensor (`ObservationModel`: delay, noise, missing records, timestamp faults, a camera on scene
  bodies, or recorded records), declared rules (`ObservationPolicy`), the application's estimate
  of the unobserved state (`estimate()`, `estimator=`), the commands applied since the record
  advanced by the predictor, and a handoff on fresh evidence at the record's own tick:
  [observations.md](observations.md).
- **`TorqueSession(TorqueLaw&, TorqueSessionConfig)`** (Python `hardware.TorqueSession(law,
  TorqueSessionConfig())`) runs a native torque law, one target per 1 ms period, in simulation
  with `run_simulated` or on a robot with `FrankaRobot::run`. A `TorqueLaw` is your own law in
  C++; `CartesianImpedanceLaw` is `CartesianImpedance`'s law:
  [hardware.md](hardware.md#torque-laws-on-a-robot).
- The **model** must outlive every object built from it. Construction throws if a named
  element is missing, an actuator does not drive its joint, or `tick != substeps * timestep`.

### What each configuration accepts

Every gain and limit is checked where it is given, before anything is built (#177): a NaN, an
infinity or a value outside the range below throws `std::invalid_argument` (Python `ValueError`)
whose message names the parameter, with its index, and the value, for example
`MotionConfig.cartesian_stiffness[2] must be finite and > 0, got nan`. A pool checks its
configuration before it starts a worker. Valid values behave as before.

| Where it is given | Parameter | Accepted | Why |
|---|---|---|---|
| `TorqueConfig`, and the `torque` of `ImpedanceConfig`, `MotionConfig`, `CartesianConfig` and `TorqueSessionConfig` | `cutoff_frequency` | finite, > 0 | libfranka's `lowpassFilter` refuses zero, negative, infinite or NaN; 1000 or more turns the filter off |
| `MotionConfig`, `CartesianConfig` | `cutoff_frequency` | finite, > 0 | as above |
| | `rest_velocity` | finite, ≥ 0 | a bound on a speed |
| | `cartesian_stiffness` (6) | finite, > 0 | setCartesianImpedance's K_x; checked under either internal controller |
| `CartesianConfig` | `stop_deceleration` (3) | finite, > 0 | the stop's ramp lasts (π/2) speed / deceleration |
| `ImpedanceConfig` | `stiffness`, `damping` (6 × 6) | finite | |
| | `stop_force` | ≥ 0, +inf included | a force norm's bound; +inf, the default, is no stop |
| `CartesianImpedance::set_gains`, `CartesianImpedanceLaw` and its `set_gains` | stiffness, damping (6 × 6) | finite | a refused `set_gains` leaves the gains unchanged |
| `compliance_gains` | `translational`, `rotational` (3) | finite, ≥ 0 | the damping is 2 √k |
| `JointImpedanceLaw` | `stiffness`, `damping` (7) | finite, ≥ 0 | |
| `CartesianImpedanceLaw` | `alignment_translation`, `alignment_rotation` | finite, ≥ 0 | members set after construction: its `check_start` refuses the start |
| `PandaConfig` (every control's model; `JointImpedance` has no other configuration) | `reflex_thresholds` (13), `max_velocity`, `max_acceleration`, `max_jerk`, `max_torque` (7), `max_torque_rate` | finite, > 0 | each divides a use that stops at 1 |
| `HardwareConfig` (Python `hardware.Config`) | `stiffness`, `damping` (7) | finite, ≥ 0 | |
| | `max_servo_torque` (7) | finite, > 0 | the servo's forcerange |
| | `alignment_tolerance` | finite, ≥ 0 | |
| `HardwareConfig`, `MotionSessionConfig`, `CartesianSessionConfig`, `TorqueSessionConfig` | `joint_reflex_nm` (7), `cartesian_reflex` (6) | finite, > 0 | setCollisionBehavior's thresholds |
| `MotionSessionConfig`, `CartesianSessionConfig` | `motion` | as `MotionConfig`, `CartesianConfig` | |
| | `joint_impedance` (7) | finite, ≥ 0 | setJointImpedance's stiffness |
| `MotionSessionConfig` | `alignment_tolerance` | finite, ≥ 0 | |
| `CartesianSessionConfig` | `alignment_translation`, `alignment_rotation` | finite, ≥ 0 | |
| `TorqueSessionConfig` | `rest_velocity` | finite, ≥ 0 | |

`PandaConfig`'s `grasp_force` and `reflex_offset` keep their own checks (above), and the
transforms (`F_T_NE`, `NE_T_EE`, `EE_T_K`) theirs: a homogeneous transform. The servo's K and D
are the model's, not a configuration's. `tests/gain_refusals.cpp` (ctest) and
`tests/test_gain_refusals.py` try NaN, ±inf and the out-of-range values on every element above.

## Models

`mj_franka.models` ships each robot (`"panda"`, `"fr3"`) in four variants, written by
`tools/make_panda_model.py` and `tools/make_fr3_model.py` from the same Menagerie sources:

| Call | File | What it is |
|---|---|---|
| `path(robot)` | `<robot>.xml` | the arm with the Franka Hand on a floor (the default) |
| `path(robot, hand=False)` | `<robot>_flange.xml` | the bare arm: no hand, fingers, finger motors or equality (nq = nu = 7), a site `flange`, no floor |
| `path(robot, visual=True)` | `<robot>_visual.xml` | the default with Menagerie's visual geometry |
| `path(robot, hand=False, visual=True)` | `<robot>_flange_visual.xml` | the bare arm with visual geometry |

`load()` takes the same arguments and compiles the file. `config(robot, hand=False)` pairs with
the bare arm: it names no finger motors, and the reflex checks the wrench estimate at `flange`
instead of `grasp`. `links(robot, hand=True)` names the robot's bodies, base first: the FR3's
`base`, `link0` to `link7`, then `hand`, `left_finger` and `right_finger` with the hand. Without
the hand, the arm's joints, actuators, gains, bodies and collision geometry are the hand model's,
bitwise ([tests/test_models.py](../tests/test_models.py)).

**Editing a model.** `spec()` takes the same arguments and returns the packaged scene as a new
`mujoco.MjSpec`, MuJoCo's own model editing API: edit it, then compile it.

<!-- check: python spec-edit -->
```python
import mj_franka
from mj_franka import models

spec = models.spec("panda")
spec.joint("joint2").frictionloss = 0.18  # illustrative value only
model = spec.compile()
panda = mj_franka.Panda(model, models.config("panda"))
print(model.dof_frictionloss[model.joint("joint2").dofadr[0]],
      mj_franka.model_id(model) != mj_franka.model_id(models.load("panda")))
```

<!-- check: output spec-edit -->
```
0.18 True
```

Each call parses the file again, so specs are independent of one another, and the packaged files
never change. Unedited, `spec(...).compile()` is `load(...)`, bitwise, for all eight variants. A
`Panda` and its pools are built on one compiled model; build new ones after an edit. An edited
model has its own identity, `mj_franka.model_id(model)`, the value its checkpoints record, so
checkpoints of the original are refused. In C++ the same edit is MuJoCo's `mj_parseXML`, then
`mjs_findElement` and `mj_compile`, on the installed XML:
[examples/downstream/spec_edit.cpp](../examples/downstream/spec_edit.cpp), which
[tests/test_model_editing.py](../tests/test_model_editing.py) requires to agree with `spec()`
bitwise. In MuJoCo 4.2, as in 3.14, `MjSpec.to_xml()` writes numbers to 6 significant digits, so
its output is not the same model.

**Calibrating a model.** `load()` and `spec()` take `calibration=`: a lab's measured physical
parameters, which replace the packaged ones. It is a mapping, a `.json` file, or a `.yaml` file
(`pip install "mj-franka[calibration]"` for PyYAML). Schema 1 holds:

- `schema_version` (1), `robot`, and `base_model`, which is `models.baseline_id(robot)` when the
  parameters were measured.
- `joints`: `joint1` to `joint7`, each with `damping` (N m s/rad), `frictionloss` (N m) and
  `armature` (kg m²); and, with the hand, `finger_joint1` and `finger_joint2` with the same
  fields in N s/m, N and kg. The fingers share one drive, so a finger field must be given for
  both, with the same value.
- `links`: `link1` to `link7`, `hand`, `left_finger` and `right_finger`, each with `mass` (kg),
  `com` (m, in the link's frame) and `inertia` (`[xx, yy, zz, xy, xz, yz]`, kg m², about the
  center of mass, in the link's frame).

Every given value replaces the packaged one, and a link's omitted fields keep theirs.

<!-- check: python calibrate -->
```python
import json
import tempfile
from pathlib import Path

import mujoco
import mj_franka
from mj_franka import models

calibration = {  # illustrative values only
    "schema_version": 1,
    "robot": "panda",
    "base_model": models.baseline_id("panda"),
    "joints": {"joint2": {"frictionloss": 0.18, "damping": 0.4}},
    "links": {"link3": {"mass": 3.3}},
}
with tempfile.TemporaryDirectory() as tmp:
    file = Path(tmp) / "panda-lab.json"  # to share: this file
    file.write_text(json.dumps(calibration, indent=1))
    model = models.load("panda", calibration=file)
    panda = mj_franka.Panda(model, models.config("panda"))
    report = models.calibration_report("panda", calibration=file)  # to audit
    for change in report["changes"]:
        print(change["target"], change["field"], change["before"], "->", change["after"],
              change["units"])
    mjb = models.export(Path(tmp) / "panda-lab.mjb", "panda", calibration=file)  # for C++
    exported = mj_franka.model_id(mujoco.MjModel.from_binary_path(str(mjb)))
    print(report["model_id"] == f"{exported:016x}" == f"{mj_franka.model_id(model):016x}")
print(models.load("panda").dof_frictionloss[1])  # no calibration: the packaged model
```

<!-- check: output calibrate -->
```
joints.joint2 frictionloss 0.0 -> 0.18 N m
joints.joint2 damping 0.0 -> 0.4 N m s/rad
links.link3 mass 3.228604 -> 3.3 kg
True
0.0
```

**What is refused.** A calibration that cannot be applied raises `models.CalibrationError`, which
names every refused field and gives the reason. Nothing is repaired or coerced. The refused cases
are:

- another robot, or a `base_model` that is not this package's (the packaged parameters it was
  measured against have changed);
- an unknown or repeated key, or a value of the wrong shape;
- anything but a finite real number. This includes a string such as YAML 1.1's `1e-06`: write
  `1.0e-06`;
- a negative passive parameter, or a mass that is not positive;
- an inertia that is not positive definite or breaks the triangle inequality;
- a hand link on `hand=False`.

**Using the result.**
- *Same calibration on every variant.* The same file applies to all four variants, since
  `baseline_id` covers the parameters they share.
- *Recovering the original.* Load without `calibration`.
- *Audit record.* `calibration_report()` gives the record to keep with results: the source file's
  sha256, every change with its packaged value, the versions and the calibrated `model_id`.
- *C++.* `export()` writes the compiled model as `.mjb`, atomically. C++ loads it with
  `mj_loadModel` and gets the same model, bitwise, with the same `model_id`.
  [examples/downstream/spec_edit.cpp](../examples/downstream/spec_edit.cpp) does this in CI.
- *Rebuilding.* As with any edit, build a new `Panda` and pools on the calibrated model. Its
  checkpoints are its own: those of the packaged model are refused.

**The flange.** The site `flange` is libfranka's flange frame F: on `link7`, 0.107 m along its z
axis, oriented as `link7`. The hand model mounts the hand at the same point, turned −45° about z.

**Mounting a tool.** Attach a body to `link7` at the flange with `MjSpec`; it then moves rigidly
with the arm. Give it `gravcomp=1`, like every robot body. The controller's Coriolis feedforward
(`qfrc_bias - qfrc_gravcomp`) carries any weight that gravcomp leaves out, so the arm holds the
tool either way. gravcomp decides where the tool's weight is counted:
- with it, the model compensates the weight and the commanded torque carries none of it, as on a
  robot whose configured end effector includes the tool;
- without it, the commanded torque (the actuator force plus the feedforward, which the limit
  monitor sees) holds the tool, as when the tool's mass is not configured. A robot's external
  torque estimate would also show that weight; mj_franka's reads constraint forces only, so it
  does not.

**A tool, not a payload.** libfranka keeps the end effector and an additional payload apart:
- **A mounted tool is the end effector.** On a robot its mass, center of mass and inertia are
  configured in Desk, published as `m_ee`, `F_x_Cee` (flange frame) and `I_ee` (about the center
  of mass), and included in the robot's model. Here they are the tool body's inertial
  properties: give the body an explicit mass, `ipos` and inertia, and they are counted once.
- **An additional payload** is what libfranka's `setLoad` sets (`m_load`, `F_x_Cload`,
  `I_load`), such as an object the tool holds; `setLoad` "is not for setting end effector
  parameters". `m_total`, `F_x_Ctotal` and `I_total` combine the two. In a scene, a payload is a
  body: attached rigidly with `gravcomp=1`, it is compensated, as a declared payload is; held by
  contact, it is not, and its weight reaches the reflex's external load through the contact.
  Behind an FCI server, `setLoad` itself is served: `mj_franka.fci.Arm.set_load` adds the payload
  to the plant ([fci.md](fci.md#loads); #94).

A scene for the bare arm brings its own surface.

<!-- check: python mount -->
```python
import mujoco

import mj_franka
from mj_franka import models

spec = mujoco.MjSpec.from_file(str(models.path("fr3", hand=False)))
flange = spec.site("flange")
tool = spec.body("link7").add_body(name="pusher", pos=flange.pos, quat=flange.quat, gravcomp=1)
tool.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.01, 0.05, 0], pos=[0, 0, 0.05],
              mass=0.1)
tool.add_site(name="tip", pos=[0, 0, 0.1])
spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05])
model = spec.compile()
panda = mj_franka.Panda(model, models.config("fr3", hand=False))
print(model.nq, model.nu, model.body("pusher").mass[0], models.links("fr3", hand=False))
```

<!-- check: output mount -->
```
7 7 0.1 ('base', 'link0', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6', 'link7')
```

**Frames.** libfranka distinguishes three frames at the end of the arm; on a mounted tool, mark
each with a site:
- **F, the flange:** the packaged site `flange`. It equals Franka's published kinematics (the
  modified DH table, then 0.107 m) to 1e-15 on both arms.
- **The TCP** (libfranka's EE, at `F_T_EE`): a site on the tool body at that transform.
- **The wrench reference point** (libfranka's K): set the config's `reflex_site` to a site there.
  The reflex's wrench estimate, `TickResult.load[7:]` (libfranka's `O_F_ext_hat_K`), is the
  force and moment on the robot about that site's origin, in world axes. `config(robot,
  hand=False)` uses `flange`. To take it about a point fixed relative to the site without a
  new site, set `reflex_offset` (m, in the site's frame): the force is unchanged and the moment
  moves there (#131; the FCI shim sets it from setK and setEE). Zero, the default, is the site.

A site only marks a frame: the tool body is what moves with the arm. A checkpoint's `model_id`
covers the tool, so a checkpoint taken with one tool is refused by a model with another, or with
none.

[examples/mounted_tool.py](../examples/mounted_tool.py) mounts a cylindrical pusher with a declared
mass, center of mass and inertia, an offset and rotated TCP, and the wrench reference at its tip.
The same code runs both arms; only `--robot` changes. It checks, and exits 1 if any check fails:
- the flange against Franka's kinematics, and the TCP and wrench reference against the flange
  composed with their transforms;
- the bare arm has no hand, finger motors or equality, and the tool's inertia is counted once;
- gravity compensation: the compensation the tool adds equals `J_com^T m g`, and without gravcomp
  the commanded torque holds the tool;
- an off-axis contact on a sphere: the reflex's wrench estimate equals the wrench of MuJoCo's
  contact forces about the reference point, to rounding;
- from a checkpoint in contact, a press replays bitwise, also after a lift from the same
  checkpoint, and restoring into a heavier pusher, the bare flange or the hand model is refused.

```sh
python examples/mounted_tool.py --robot panda
python examples/mounted_tool.py --robot fr3
```

**Contact.** The robot's collision geoms (links, hand and fingers) have contype 2 and
conaffinity 3, so they collide with the scene and with each other. MuJoCo makes a contact
between two geoms when one's contype shares a bit with the other's conaffinity. A scene or tool
geom therefore touches the robot if `contype & 3` or `conaffinity & 2` is set; MuJoCo's default,
1 and 1, does. A geom with contype 4 and conaffinity 5, for example, never touches the robot.

- **Self-collision.** The pairs left out are the ones Franka Robotics' own MoveIt SRDF
  disables, in franka_description 2.9.0 (`robots/common/franka_arm.srdf.xacro` and
  `end_effectors/franka_hand/franka_hand.srdf.xacro`; the same lists for the Panda and the
  FR3). There are 35 such pairs with the hand and 20 without it, each an `<exclude>` in the model
  file:
  - adjacent bodies, which MuJoCo's parent-child filter would leave out anyway, except link0 and
    link1, because link0 is welded to the world;
  - pairs Franka marks as never colliding, such as links two joints apart, link5 and link7, and
    the hand and fingers against link3, link4, link6 and link7;
  - the two fingers.

  Franka's `link8`, the flange frame, is part of link7 here. Every other pair is checked,
  including the hand and fingers against link0, link1, link2 and link5. The model files and
  their NOTICE name the source. `tools/make_panda_model.py` reads the lists from the pinned
  release, and [releasing.md](releasing.md) says when to move the pin.
- **A mounted tool.** A tool geom with contype 2 and conaffinity 1, as in
  `examples/mounted_tool.py`, collides with the scene and with the arm, except the link it is
  mounted on (MuJoCo's parent-child filter). With the arm, its contype 2 meets the arm's
  conaffinity 3; with a scene geom of MuJoCo's default bits, the scene's contype 1 meets its
  conaffinity 1. Before 0.4 the arm's conaffinity was 1, so such a tool missed the arm. To keep a
  tool out of contact with the arm, give it bits the robot's do not match, such as 4 and 5
  (it still touches geoms with MuJoCo's default bits), or add an `<exclude>` for each link.
- **Self-contact and the reflex.** The reflex's external torque is the contact force on the arm
  joints, so in simulation a self-contact counts as external load: folding the hand into link1
  stops the arm on the reflex, at the first physics step in which the contact acts. Whether the
  real arm's reflex does the same is not verified (#7). The 6-D wrench estimate assumes the
  load acts at the reflex site, so for a self-contact it describes no force on the hand. With the
  reflex off, the limit monitor stopped both arms at the impact in the test below; with both off,
  the arm passes through contact and out again. Checkpoints and `Pool` rollouts continue through
  self-contact bitwise as an uninterrupted run. `tests/test_self_collision.py` shows each of
  these on both arms.
- **Since 0.4 (#110).** Before 0.4, the robot geoms had conaffinity 1, and no two robot geoms
  could collide: links could pass through each other. The models changed, so a checkpoint made
  on an older model is refused, as for any other model change (`PandaModel::model_id`).
  Motions that bring no two robot geoms or tool and arm into contact are unchanged, bit for
  bit.

**Collision geometry (#114).** MuJoCo collides each mesh as its convex hull. The Panda's links
are Franka's collision meshes, all nearly convex, with link5 in Menagerie's three pieces. The FR3's
are Franka's FR3 collision meshes, link5 in nine convex pieces, the others one hull each. Both
hands are Franka's hand mesh, and each finger is Franka's four boxes. The FR3's single hulls of
link0–link4, link6 and link7 reach up to 36 mm (link1 and link2) beyond Franka's meshes, so
the FR3 can touch an object, or itself, where Franka's meshes are still apart: on random
configurations 2–5% of its self-contacts are such false contacts, between link0–link2 and
link5–link7, the hand or the fingers. No contact between Franka's meshes is missed. The evidence,
the cost and the departure from the study's original acceptance criteria are in
[design/collision_geometry.md](design/collision_geometry.md); the models changed, so checkpoints
from earlier models are refused (`PandaModel::model_id`).

**The Franka Hand (#112).** Each finger is a slide joint from 0 to 40 mm, driven by a force
motor and coupled to the other by a joint equality. The parameters, and where they come from:

| Parameter | Value | Source |
|---|---|---|
| Grasp force | `grasp_force` is the total; each finger motor gets half, at most 35 N (`ctrlrange`) | Franka Hand manual R50010 v1.2: continuous grasping force 30–70 N; Franka's own Gazebo hand and Menagerie also split it |
| Speed | the motor's force minus 700 N s/m × the finger's speed, as finger-joint damping: an unloaded finger closes at force/700, 50 mm/s at 70 N | the same manual: 50 mm/s per finger |
| Reflected inertia | finger armature 1.5 kg | **a modeling assumption**, not published by Franka (below) |
| End stops and coupling | joint limits and the finger equality as stiff as the hand's contacts (solref 0.004 1, solimp 0.99 0.999 0.0005 0.5 2) | the hand's contact parameters |
| Fingers | the travel and the bodies are Menagerie's; mass 0.015 kg each | Menagerie (Franka gives 0.0291 kg: #115) |

The finger armature is chosen for numerical stability, not measured. The drive damping is
stable only when timestep × damping / (finger mass + armature) is about 1 or less: above that,
a finger chatters against a contact. At 1.5 kg that ratio is 0.46 at the 1 ms step. Physical
identification of the armature and the damping is deferred to hardware validation (#7). Both can
be replaced with a calibration (above, `joints.finger_joint1` and `finger_joint2`), and the
stability condition then still applies.

With these parameters, on both robots and at 30, 60 and 70 N:
- an empty hand settles within 0.004 mm of its limits in about 30 ms;
- a rigid object 10, 40 or 70 mm wide gets exactly half the force on each pad, sinks in by at
  most 0.015 mm, and moves 0.013 mm while held under gravity for 5 s;
- an object touched by one finger gets the full force, the fingers staying within 0.008 mm of
  each other;
- the fingers open at the predicted speed, and the table workload of
  `tests/test_self_collision.py` no longer pushes them past their limits.

Before 0.4 the limits were MuJoCo's soft defaults and each finger got the full force with no
speed limit. The fingers then settled 10.4 mm past their limits at 60 N, reached 4.2 m/s, and
were pushed 6 mm past them by a table. The protocol, the candidate designs that failed and the
measurements are in [#112](https://github.com/personalrobotics/mj_franka/issues/112), and
`bench/hand_candidates.py` reproduces them. The hand models changed, so checkpoints made on
earlier hand models are refused; the bare-arm models are unchanged, byte for byte.

**Visual geometry.** The `visual=True` variants keep Menagerie's meshes and materials in geom
group 2 (drawn by default; the collision geometry is group 3, hidden), with contype and
conaffinity 0 and no mass. They add no contact and change no dynamics: the same controls give the
same trajectories and contacts, bitwise. The FR3's hand carries the Panda source's materials,
renamed `hand_<name>`.

## Stepping one world

A `Controller` never owns an `mjData`. The caller passes one to every call, and a tick advances
the whole world.

```cpp
mj_franka::PandaModel panda(m, mj_franka::PandaConfig::panda());
mj_franka::Controller c(panda);
c.reset(q0);                          // or c.restore(block) from a saved node
const auto &r = c.tick(d, q);         // one tick: substeps physics steps, then mj_forward
double use = c.limit_use(d);          // once per tick, after it; > 1 exceeds a Panda limit
const auto &u = c.last_limits();      // its terms per joint: reference, commanded, measured
if (r.reflex) { /* the robot stopped at step r.substeps of this tick */ }
```

`run()` keeps its policy: it stops with `kLimit` when the aggregate `limit_use` exceeds 1,
whichever term does it, a reference-smoothness term included. That stop is this library's
policy, not a hardware check. `last_limits()` breaks the aggregate down, so a hardware adapter
can report which terms apply in libfranka's torque-callback mode (the commanded torque and torque
rate, and the measured velocity; docs/contract.md, "Limit channels").

- `tick(d, q, forward = true, fresh = false)`:
  - `forward = false` skips the closing `mj_forward`. Contacts and forces are then those of the
    last physics step.
  - `fresh = true` promises that `mj_forward` ran on `d` and nothing has changed `d` since. The
    first physics step then skips the `mj_step1` that would recompute the same stages. The
    result is bitwise identical, and the call is faster. Do not pass it if you edited `d` after
    the forward.
- `run(d, targets, n, judge, forward = true, fresh = false)` runs `n` ticks of `targets`
  (`n × 7`, row-major) and stops at the first tick that fails. After each tick, in this order:
  1. the limit monitor advances;
  2. a reflex stops the run;
  3. `judge(const mjData*)` runs, and a nonzero result is a task stop with that code;
  4. a limit use over 1 stops the run.

  `judge` is any callable, and it is inlined. With `forward`, every tick after the first is
  fresh automatically.
- **Embedding path**, for a caller that owns its step loop:

  ```cpp
  c.begin_tick(d, q);
  for (int s = 0; s < substeps; ++s) {
    mj_step1(m, d);
    c.after_step1(d);
    mj_step2(m, d);
    if (c.after_step2(d)) break;
  }
  ```

  `tick()` is exactly these calls.
- **Controller state.** `save(double*)` and `restore(const double*)` copy the 36-scalar block
  `[command_q 7 | last_tau 7 | reflex 1 | three previous targets 21]`. The world's state is
  `mj_getState(..., mjSTATE_INTEGRATION)`. To restore a node, follow the contract's composition:
  `mj_resetData`, `mj_setState`, `mj_forward`, then `restore`.

Python mirrors this API on a `mujoco.MjData`: `controller.tick(data, q)`, `controller.run(data,
targets)`, `controller.limit_use(data)`, `controller.save()`, `controller.restore(block)`, and the
embedding path `begin_tick(data, q)`, `after_step1(data)`, `after_step2(data)`, with
`last_tick`, `last_limits` and `reflex_time`. The Python `run` never assumes `fresh`.

## Batches

```cpp
mj_franka::Pool pool(panda, workers);
mj_franka::Batch b;
b.size = 18;
b.parent_world = world;      b.parent_world_stride = 0;       // stride 0: one shared parent
b.parent_controller = block; b.parent_controller_stride = 0;
b.targets = targets;         b.targets_stride = T * 7;        // up to T rows per item
b.ticks = ticks;                                              // rows each item runs
b.child_world = out_world; b.child_controller = out_block;
b.rollout_results = results;                                  // RolloutResult, docs/rollout.md
pool.rollout(b, judge);      // judge must be safe to call from several threads at once
```

```python
out = pool.rollout(parent_world, parent_controller, targets, ticks)
# parent_*: 1-D shared or 2-D per item; targets: B x T x 7 float64; ticks: B int32
# out: world (B x state_size), controller (B x 36), stop, ticks, steps, stop_substep
```

- Each item does the following:
  1. restores its parent by the contract's composition;
  2. runs its targets, fresh;
  3. writes its child and result.

  Items are independent. A result does not depend on the worker that ran it, the other items
  or their order.
- The pool is built once. Each worker holds one `mjData` from `mj_makeData`. A batch allocates
  nothing (`tests/alloc.cpp` checks both `operator new` and MuJoCo's allocator).
- With one worker, the calling thread runs every item. With more, the pool starts that many
  threads, which wait between batches, and the caller waits during a batch. Python's `rollout`
  releases the GIL for the whole batch.
- `pin` (Linux) binds thread i to the i-th CPU the process may run on. This matters: unpinned,
  an 18-worker batch on siddh ran 1.35× slower, because threads migrated between the CPU's four
  cache domains. Restrict the CPUs with `taskset` or `sched_setaffinity` before building the
  pool. Pass `pin = false` when several pools or other busy threads share those CPUs. The caller's
  own affinity is never changed.
- An exception thrown by `judge` is rethrown from `rollout` after the batch drains.

## Checkpoints

A `Checkpoint` is the state at a tick boundary, in one owned buffer:
`[world: mjSTATE_INTEGRATION, with the solver warmstart | controller: 36 | control | law | extra]`.
- `control` is the state of the control that wrote it: a tick checkpoint's 1-scalar status, or
  a 1 ms control's own state. Its `layout` says which control wrote it
  ([rollout.md](rollout.md#the-checkpoint-05-layout)).
- `law` is a stateful torque law's state, in a motion with an external torque (below); it is
  empty in every other checkpoint, which is then exactly the buffer it was without it.
- `extra` is the caller's own state, such as a command generator's, and the library carries it
  untouched.

```cpp
auto cp = mj_franka::Checkpoint::capture(panda, d, controller, extra);  // or from_state(...)
cp.restore(panda, d2, controller2);   // mj_resetData, mj_setState, mj_forward, controller block
cp.capture_into(panda, d, controller, extra);  // reuse the buffer: no allocation
std::vector<mj_franka::Checkpoint> children(18);
pool.rollout(cp, targets, T * 7, ticks, 18, children, results, judge);  // RolloutResult results
```

```python
cp = mj_franka.Checkpoint.capture(panda, data, controller, extra)
cp.restore(panda, data2, controller2)
batch = pool.rollout(cp, targets, ticks)   # a RolloutBatch: children, status, periods, steps
```

[rollout.md](rollout.md) is the contract every kernel follows (`Pool`, `ImpedancePool`, and
#100's `TorquePool`, `JointImpedancePool`, `MotionPool` and `CartesianMotionPool`):
- what a checkpoint holds, block by block, and its `layout`;
- which children may be branched from (`mj_franka.branchable`);
- the checks made before any worker is touched;
- zero-period candidates;
- `RolloutResult` and `RolloutBatch`;
- how each 0.4 form maps to its supported form. 0.6 removes the 0.4 forms; the supported
  raw-buffer forms above remain.

**Outcomes, ids and children** ([outcomes.md](outcomes.md), #101). Every kernel's `rollout` takes
three keyword-only arguments in Python:
- `ids=None`: n distinct integers, default `arange(n)`, copied into `batch.ids` (read-only int64).
  A duplicate, a wrong length or a non-integer is refused before any worker is touched;
- `terminal=True`: `batch.terminal`, each candidate's record of the state its child is captured
  from: `time` (n), `q` and `dq` (n × 7), `ee` (n × 4 × 4, row-major, O), `load` (n × 13, at the
  last physics step), `contact` (n, bool, any contact on an arm body), `message` (a list of n
  str, a fault's reason) and `app_reason` (n int32, a `terminate=` callback's code at the last
  step, else 0). `time`, `q` and `dq` equal the child's world state bitwise. `batch.start`
  is the parent's record (`time` a float, `q` (7,), `ee` (4, 4)). `terminal=False` gives `None` for
  both. The record also says what ended the candidate (the cause fields, below);
- `children=True`: `children=False` gives `batch.children` None, with no copies, and leaves every
  other output bitwise the same.

**The cause fields** of the terminal record, beyond its status: `cause` (n int32, a
`mj_franka.RolloutCause`), `cause_index` (n int32, -1 when there is none) and `cause_value` (n
float64). They are what the stop code that set the status already knew; nothing is detected anew.
`batch.start`'s are `NONE`, -1 and 0.

| Status | `cause` | `cause_index` | `cause_value` |
|---|---|---|---|
| `complete`, `finished`, zero periods | `NONE` | -1 | 0 |
| `judge`, `judge_step` | `APPLICATION` (the code is `reason`) | -1 | 0 |
| `reflex` | `REFLEX` | the first load channel past its threshold, in `load`'s order: 0-6 the joints' external torque, 7-9 the reflex site's force, 10-12 its moment | `load[index] / reflex_thresholds[index]`, signed, so \|value\| > 1 |
| `limit` (`Pool`) | `LIMIT_REFERENCE_VELOCITY`, `_ACCELERATION`, `_JERK`, `LIMIT_TORQUE`, `_TORQUE_RATE`, `LIMIT_MEASURED_VELOCITY`: the tick's largest term (the first in that order, then by joint, on a tie) | the joint, 0-6 | its use, the fraction of the Panda limit (> 1) |
| `stop_force` | `STOP_FORCE` | -1 | `ImpedancePool`: the force's norm at the stop (N); a motion's `stop()`: 0 |
| `fault` | the check that rejected the command (below); `message` names it as before | its joint 0-6, or axis, else -1 | the checked value, else 0 |

When the robot's stop and a `terminate=` callback's fire on the same step, the status and the
cause fields are the robot's, exactly as without the callback, and `app_reason` is the callback's
code. A fault rejects its period's command before that period steps, so the callback is not
consulted on a faulting period.

The fault causes, with each one's index and value, and where a batch cannot reach one:
- `FAULT_NON_FINITE`: a command, desired state or torque infinite or NaN. Index -1, value 0, except a
  joint command or a joint impedance's desired state: the joint, and the value. Every batch refuses
  a non-finite target, command or law target before any worker is touched, so in a batch it is only
  a torque law's torque (`MotionPool` or `CartesianMotionPool` with `laws`; the shipped laws refuse
  a non-finite gain, so only a law of your own), index -1. The joint forms are standalone only: a
  `Motion`'s command or a `JointImpedance`'s desired state given to `step`.
- `FAULT_INVALID_COMMAND`: a pose that is no transformation, or an elbow sign other than ±1. Index
  -1, value 0.
- `FAULT_TORQUE_RATE`: `controller_torque_discontinuity`. The first joint past it; |published −
  last| / 1 ms (N m/s).
- `FAULT_JOINT_POSITION`, `FAULT_JOINT_VELOCITY`, `FAULT_JOINT_ACCELERATION` and `FAULT_JOINT_JERK`:
  a joint generator's position limit (`*_position_limits_violation`), velocity limit, velocity
  discontinuity and acceleration discontinuity, and a Cartesian motion's inverse kinematics' joint
  checks. The first joint past it, in the robot's order (each joint's checks before the next
  joint's); the desired position (rad) or the absolute velocity, acceleration or jerk (rad/s,
  rad/s², rad/s³).
- `FAULT_CARTESIAN_VELOCITY`, `FAULT_CARTESIAN_ACCELERATION` and `FAULT_CARTESIAN_JERK`: index 0
  translation, then 1 rotation, the first past its limit; the norm (m/s, m/s², m/s³, or rad/s,
  rad/s², rad/s³).
- `FAULT_ELBOW`: `cartesian_motion_generator_elbow_limit_violation`. Index 0 velocity, 1
  acceleration, 2 jerk, the first past it; its absolute value.
- `FAULT_ELBOW_SIGN`: index 3; the solution's q4 (rad).
- `FAULT_INVERSE_KINEMATICS`: index -1; the solver's residual. A Cartesian candidate can reach it,
  but none of the tests does: a target leaving the workspace trips a joint check first.
- `FAULT_STOP_NOT_AT_REST`: index -1, value 0. Standalone only: a motion's `stop()` that has not
  come to rest within `max_stop_periods`; no kernel calls `stop()`.
- `FAULT_FINISHED_WHILE_MOVING`: index -1, value 0.

In C++ they are `RolloutOutcome::cause` (`mj_franka::RolloutCause`), `cause_index` and
`cause_value`. The standalone controls give a fault's as `fault_cause()` (a `StopCause`; in Python
the property `fault_cause`, a tuple `(RolloutCause, index, value)`), `NONE`, -1 and 0 otherwise.
`start()` and `restore()` clear it. After restoring a faulted checkpoint, the control's status is
still `fault`, but its `reason` is the bare `"fault"` and `fault_cause()` is `NONE`, -1, 0: neither
the message nor the cause is part of the checkpoint's layout, and adding the cause would change
persistent data. To keep it, save it beside the checkpoint, or read it from the batch's terminal
record.

In C++ the `RolloutResult` forms take a trailing `RolloutOutcome *outcomes` (n records, or null;
`include/mj_franka/outcome.hpp`), an empty `children` span asks for no children, and
`parent_outcome(parent)` returns the parent's record.

**Selection** ([outcomes.md](outcomes.md#selection), #101). After scoring a batch with NumPy:
- `batch.eligible(accept=None)`: n bools. By default complete or finished; `accept` replaces the
  default with a set of statuses, such as `{RolloutStatus.COMPLETE, RolloutStatus.JUDGE}`, or with
  n booleans;
- `batch.rank(scores, *, maximize=False, accept=None)`: the eligible candidates with finite
  scores, best first, as int64 indices. The lowest score is best, or the highest with `maximize`;
  equal scores (−0.0 equal to 0.0) go to the lower id in `batch.ids`. Empty if none;
- `batch.select(scores, *, maximize=False, accept=None)`: `rank(...)`'s first index, or None;
- `batch.branchable()`: n bools, `mj_franka.branchable(batch.status)` (complete or judge). Pass it
  as `accept` to choose only among the children a batch may continue from.

`scores` of another length is a `ValueError`. In C++, `include/mj_franka/select.hpp` has the same
`eligible`, `rank` and `select` over spans, writing into the caller's buffers without allocating;
Python calls them.

```python
best = batch.select(np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1),
                    accept=batch.branchable())
if best is not None:
    batch2 = pool.rollout(batch.children[best], targets2)
```

Every control has **`pose(data)`** in Python: its end effector's pose in O at `data`'s joints,
4 × 4 row-major, as the terminal record computes it.

```python
batch = pool.rollout(parent, targets, children=False)  # no child checkpoints
best = batch.select(np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1))
if best is None:
    raise SystemExit("every candidate stopped: replan")
print(batch.ids[best], batch.terminal.time[best] - batch.start.time)
```

**Selective traces and bodies** ([outcomes.md](outcomes.md#selective-traces), #101). Every
kernel's `rollout` takes `trace=` and, keyword-only, `bodies=`:
- `trace=False` (no trace), `True` (the 25 default columns, `kernel.trace_columns`, unchanged), or
  a list of groups. A trace holds the groups asked for in this fixed order, whatever the list's
  order: `t`, `q`, `dq`, `ee`, `ee_rotation`, `contact`, `load`, `tau`, `command`, `desired`,
  `bodies`. The default is `["t", "q", "ee", "contact", "load"]`. `Pool` (whose trace is new, one
  row per tick) has no `tau` or `desired`; `TorquePool`, `JointImpedancePool` and `ImpedancePool`
  have no `desired`. `command` is the period's input as the caller laid it out (`JointImpedancePool`:
  `q_d` then `dq_d`; poses 16 row-major); `desired` is `MotionPool`'s `q_d`, `dq_d`, `ddq_d` (21) or
  `CartesianMotionPool`'s `O_T_EE_c` (16, row-major), `O_dP_EE_c` and `O_ddP_EE_c` (28);
- `bodies=None`, or a list of body names or ids of the kernel's model. Each requested body gets 13
  values of its body frame (`xpos`, `xquat`, not the center of mass), in world axes: the origin's
  position (3, m), the quaternion (4, w x y z), the origin's linear velocity, then the angular
  velocity (6, m/s, rad/s). They are post-integration: each worker computes them with `mj_kinematics`,
  `mj_comPos` and `mj_comVel` on a scratch `mjData` of its own, never on the candidate's. With
  `terminal=True`, `batch.terminal.bodies` and `batch.start.bodies` hold them at each child and
  at the parent (`ids` (k), `pos` (n × k × 3), `quat` (n × k × 4), `vel` (n × k × 6); `start`'s
  without n); without `bodies=` they are None. The `bodies` group is the same 13 per body and row;
- `batch.series(group)` is the n × T × width view of one group in `batch.trace` (`bodies`: 13 per
  body, in the requested order); `batch.groups` maps each traced group to its (offset, width) and
  `batch.trace_columns` names the columns (`<body>.x`, ..., `<body>.wz` for bodies);
- an unknown group, an empty list, a group the kernel has not, the `bodies` group without
  `bodies=`, an unknown body name or an id out of range is a `ValueError` naming it, before any
  worker is touched; a string, or a group or body of the wrong type, is a `TypeError`. MuJoCo's
  body names are unique, so a name cannot be ambiguous.

A trace row k is sampled after period k's last physics step. The elapsed simulated time is
`steps × timestep`, which `terminal.time − start.time` is, not `periods × period_s`: a stop inside
`Pool`'s tick adds only the steps it ran, and a fault before a period's physics step adds none
(its row's `t` is the previous row's, or the parent's time for period 0).

```python
batch = pool.rollout(parent, commands, trace=["ee", "load"], bodies=["hand", "tee0"])
force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)   # n x T
tee = batch.terminal.bodies.pos[:, 1]                               # n x 3, at each child
```

In C++ the `RolloutResult` forms take a trailing `const TraceSpec *spec` (`Pool`: after
`trace, trace_stride`), from `include/mj_franka/trace.hpp`: `columns`, a `TraceColumns` bit set
(`trace_bit(TraceGroup::kEe) | ...`, default `kDefaultTrace`), the `bodies` ids, a
`terminal_bodies` block (n × k × `kBodyValues`) and `rows` (above 0: rows past a candidate's end
are NaN). `kernel.trace_layout(columns, k)` gives a row's width and each group's offset, and
`parent_outcome(parent, bodies, block)` the parent's bodies.

**Application termination** ([outcomes.md](outcomes.md#application-termination-a-compiled-callback),
#101). Every kernel's `rollout` takes `terminate=None`, keyword-only: a compiled callback that may
stop one candidate during the rollout with the application's reason code. The robot's own checks
always run first and cannot be bypassed: if the reflex stops a candidate at a step where the
callback also fires (or, in `Pool`, the monitored limit over the tick that ends there), the
robot's status wins and the callback's code is `batch.terminal.app_reason`.
- **Built in:** `mj_franka.stop_on_contact(model, a, b, *, reason=1, every_step=True)` stops on a
  contact between a geom of `a` and one of `b` (each a body name, meaning all its geoms, else a geom
  name, or a body id, or a list of them). It reads `mjData`'s contact list after the step: the
  contacts detected at the step's start, whose forces that step applied.
  `mj_franka.stop_in_region(model, body, lower, upper, *, reason=1, every_step=True)` stops when
  the body's position after the step's integration is inside the box `lower <= p <= upper` (world
  frame, m; bounds may be infinite). `mj_franka.stop_near(controller, point, radius, *, reason=1,
  every_step=True)` stops when the controller's end effector (the origin of its ee trace's pose,
  in the robot's base frame, from the joints after the step) is within `radius` of `point`; it is
  built for the controller's Panda and end effector. Each returns a `mj_franka.Terminate`.
  `every_step=False` checks only after a period's last physics step;
- **Your own:** a C++ `mj_franka::Terminate` (`include/mj_franka/terminate.hpp`) from a compiled
  extension, passed as its `"mj_franka.terminate.v1"` capsule or as any object whose
  `__mj_franka_terminate__()` returns one. The capsule holds a `TerminateHandle` naming the
  `MJF_VERSION` it was built against; another or a missing version, or a capsule holding no
  callback, is a `ValueError`, and anything else a `TypeError`. [examples/downstream/terminate.cpp](../examples/downstream/terminate.cpp) is one,
  built with that directory's CMake against the installed package;
- **Statuses:** a stop at a period's last physics step is `judge`, with `reason` the code; its child
  may be branched from and continues exactly. In `Pool`, a stop after an earlier step of the 10 ms
  tick is `judge_step` (`RolloutStatus.JUDGE_STEP`, 7): the child is the state after that step
  (and the tick's closing `mj_forward`), `stop_step` names the step, and it is not branchable. The
  1 ms kernels run one physics step per period, so their stops are always `judge`;
- **Refused** before any worker is touched: a callback built for another model (`ValueError`), and
  the capsule errors above. A callback that never stops leaves every output bitwise the same.

```python
stop = mj_franka.stop_on_contact(model, ["hand", "left_finger", "right_finger"], "table", reason=2)
batch = pool.rollout(parent, targets, terminate=stop)
touched = batch.reason == 2          # with status JUDGE (or JUDGE_STEP inside a Pool tick)
```

In C++ every kernel's `RolloutResult` form (on `Pool`, the form without a judge) takes a trailing
`const Terminate *terminate` and
`std::span<const std::int64_t> ids` (each candidate's `StepView::id`; empty: its index). The
interface:
- `clone()`: once per worker per batch, on the calling thread, before any candidate runs; the
  copies are destroyed before `rollout` returns, which keeps no reference to the caller's object.
  It may throw. Every copy is made before any worker holds one, so a `clone()` that throws
  partway is strongly exception-safe:
  - the exception reaches the caller (in Python, as that exception's Python translation; a null
    copy is `std::invalid_argument`, a `ValueError`);
  - no candidate runs, and the parent is unchanged;
  - no worker keeps a copy, so the next batch, with a callback or without, is bitwise a fresh
    kernel's;
  - only each worker's kinematics scratch may already exist, which holds no state;
- `begin(id)`: on the worker's copy, before each candidate's first period;
- `check(const StepView &) noexcept`: after each physics step (`every_step()`), or a period's last
  only, after the robot's checks. 0 continues, a positive code stops. It runs concurrently with the
  other workers' copies: it reads its view, writes only its own copy, and must not allocate, lock,
  throw, do I/O or call Python;
- `StepView`: `model`, `data` (the candidate's own `mjData` after the step), `id`, `candidate`,
  `period` (0-based), `step` and `steps_per_period` (1-based; 10 in `Pool`, 1 in the 1 ms
  kernels), `time`, and `body(id)`, the body's post-integration pose (`BodyPose`: `pos`, `quat` w x
  y z), computed once per step on the worker's own scratch `mjData`, the same body frame as the
  `bodies` trace group;
- `model_id()`: the model it was built for (`mj_franka::model_id`), or 0 for any.

`ContactStop`, `RegionStop` and `NearStop` (`NearStop(panda, F_T_NE, NE_T_EE, point, radius,
reason, every_step)`, the end effector of a configuration's `F_T_NE` and `NE_T_EE`) are the
built-ins in C++. `MpcOptions::terminate` runs the same objects on `Mpc`'s executor
([mpc.md](mpc.md#the-executor-without-the-sphere)). The callback's state is never in a
checkpoint: a rollout from a child starts it again with `begin`.

**Stateful laws** ([outcomes.md](outcomes.md#stateful-native-laws), #101). A C++ `TorqueLaw` that
keeps state from one period to the next, such as an integral term or a filter, declares it and
can then run in `MotionPool` and `CartesianMotionPool`:
- `state_size()`: the doubles of state, 0 for none (−1, the default, is undeclared, which a kernel
  refuses);
- `save_state(double *out) const noexcept` and `restore_state(const double *in) noexcept`: write
  and read those doubles, on the motion's thread, without allocating;
- `state_id()`: what the state means, a hash of the law's type and of every setting that changes
  how it continues. It is required (not 0) for a law with state.

A motion reads `state_size()` and `state_id()` once, when it is constructed. Its checkpoints then
carry the law block (`Checkpoint::law()`, `law_size()`, `law_id()`): `capture` writes it with
`save_state`, `restore` reads it with `restore_state`, after checking that the checkpoint's
`law_id` and size are the law's. A checkpoint of another law, or of the same motion without that
law's state, is refused with `std::invalid_argument` naming both, before anything is changed. A
kernel takes laws with the same `state_size()` and `state_id()` as law 0, and each worker's law
state comes only from the parent, so a batch is bitwise the standalone motion's.

A law that keeps state but declares 0 is not caught by any declaration check: the A, B, A check
catches it (the second A starts from B's state). In
[examples/downstream/stateful_law.cpp](../examples/downstream/stateful_law.cpp) an integral law
passes restored vs uninterrupted, batch vs standalone and A, B, A, and the same law declaring 0
fails A, B, A: run those checks on your own law. Python cannot define a batchable law (a law
defined in Python is refused), and the native laws declare no state; it reads `Checkpoint.law`
(a copy) and `Checkpoint.law_id`, and `TorqueLaw.state_id`.

In Python, **`mj_franka.make_pool(control, workers, pin=True)`** returns the kernel for a
configured standalone control: `Pool` for a `Controller`, `MotionPool` for a `Motion`,
`CartesianMotionPool` for a `CartesianMotion`, `TorquePool` for a `TorqueControl`,
`JointImpedancePool` for a `JointImpedance` and `ImpedancePool` for a `CartesianImpedance`. It
builds the kernel from the control's read-only `panda`, `config` and (with an external torque)
`law`. It reads configuration, not state: the batch's state is its parent checkpoint. Any other
type is a `TypeError`. The kernel's own `ValueError` refuses a law it cannot batch
([rollout.md](rollout.md), D10). C++ has no factory: construct the kernel. The configuration is
read once, at the call, so a later `set_gains` changes no batch of an existing pool; the pool keeps
the Panda alive, not the control. [examples/make_pool_branching.py](../examples/make_pool_branching.py)
branches across two command modes with it.

- **Exact resume.** Restoring a checkpoint and continuing is bitwise the uninterrupted run, on
  any worker, in any order, as often as wanted. `tests/branching` checks this and writes a
  deterministic artifact.
- **Compatibility.** A checkpoint records `model_id`, an FNV-1a hash of every size and array of
  the compiled model except the asset files' paths
  ([design/model_identity.md](design/model_identity.md)), and `config_id`, a hash of every `PandaConfig` field. `config_id` is
  fixed when the `PandaModel` is built; `model_id`, which hashes the whole model, at its first
  use (normally the first checkpoint), so a `PandaModel` that never checkpoints never pays for it. `restore`, `capture_into` and the pool refuse a checkpoint
  whose ids or sizes differ, throwing `std::invalid_argument` (`ValueError` in Python) that names
  what differs. The same model loaded from another directory or installation, or from its
  exported `.mjb`, has the same `model_id`, so checkpoints restore across them. Any change to a
  compiled value changes it, including a mesh's or texture's content under the same file name;
  the asset files' names and paths do not.
- **Not detected:** changes made to an `mjModel` after its `PandaModel` was built. Build the
  `PandaModel` once the model is final.
- **No cross-platform transfer.** Checkpoints do not travel between platforms or builds, which
  matches the bitwise scope in [contract.md](contract.md).
- **Ownership.** A checkpoint owns its bytes. `restore` only reads them, so one parent can be
  restored by many workers at once, and it stays reusable.
- **Allocation.** Children passed to the pool are reshaped on first use, then reused without
  allocating. In Python, `world`, `controller` and `extra` return copies.

## Threading and ownership

- **Shared:** `mjModel` and `PandaModel`, read-only.
- **One thread at a time:** each `Controller`, each `mjData` and each `Pool`.
- **Many readers:** a `Checkpoint`, through `restore` or as a pool's parent.
- Within `Pool::rollout`, the judge runs on several threads at once.

## Reproducibility and speed

- The library is compiled with `-ffp-contract=off` and without fast-math, whatever flags the
  including program uses. A rollout is bitwise repeatable on the same platform and build; the
  scope of that claim, and what checks it, are in [contract.md](contract.md#scope-of-bitwise-equality).
- The controller's cost over the bare physics, as measured on the frozen reference's assembly
  batch on the Mac in 0.1 (`bench/profile.cpp`, last in 3c17027):
  - 1.07× the physics floor in contact;
  - 1.03× in free space.

  The remaining cost was the closing `mj_forward`'s constraint solve, which the task judge needed.
  [benchmark.md](benchmark.md) has the procedure and the later measurements.
