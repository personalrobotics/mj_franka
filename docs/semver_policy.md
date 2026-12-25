# Versioning policy

mj-franka follows [SemVer 2.0](https://semver.org/spec/v2.0.0.html), as `MAJOR.MINOR.PATCH`.
Until 1.0.0, the API is not yet declared stable. During 0.x, a **minor** release (0.1 to 0.2) may
make any change that would otherwise need a major release. A **patch** release (0.1.0 to 0.1.1)
never does. Release candidates are `X.Y.ZrcN` and go to TestPyPI only
([releasing.md](releasing.md)).

## What is public

- **Python:**
  - the names in `mj_franka.__all__`, their signatures, and the fields of the objects they
    return;
  - `mj_franka.models`, `mj_franka.hardware` and `mj_franka.franky_io`;
  - `python -m mj_franka.quickstart`;
  - the `viewer` extra.
- **C++:**
  - the CMake package `mj_franka`, with its targets `mj_franka::mj_franka` and
    `mj_franka::mj_franka_hardware`, and `mjf_link_mujoco`;
  - the headers in `include/mj_franka/`.

  Binary compatibility is not covered: rebuild against each release.
- **Behavior:**
  - every rule [contract.md](contract.md), [motion.md](motion.md),
    [cartesian.md](cartesian.md), [torque.md](torque.md) and [impedance.md](impedance.md) state;
  - the packaged Panda model and its profile (`mj_franka.models.path`, `load`, `config`).
- **Results:** for a given input, the simulated trajectory is bitwise equal across patch
  releases, on the same platform and the pinned MuJoCo.
- **Platforms:** the wheels listed in [releasing.md](releasing.md#what-a-release-supports).

## What is not public

- modules and names with a leading underscore, including the extension `mj_franka._core`;
- `mj_franka.examples`: illustrative code the documentation imports (such as
  `mj_franka.examples.sphere_reaches`), shipped in the wheel so documented programs run from an
  installed package. It may change or move in any release; copy what you need;
- anything under `src/`;
- `examples/`, `tests/`, `tools/` and `bench/`;
- the layout of checkpoint and trace buffers beyond their documented fields;
- printed text, apart from the quickstart output that the README shows.

## What each part of the version allows

**Major** (from 1.0.0 on; a minor release while 0.x):
- removing or renaming a public name;
- an incompatible signature change;
- a changed documented rule;
- dropping a Python version or a wheel platform;
- a change to any simulated result for valid input, including a MuJoCo upgrade. MuJoCo is
  pinned exactly, and even a minor MuJoCo release may change results bitwise.

**Minor:**
- a new public name;
- a new optional argument with a default that keeps today's behavior;
- a new returned field;
- a new robot model, controller mode, platform or Python version.

**Patch:**
- fixes that change neither a documented rule nor any simulated result;
- documentation;
- performance with bitwise-equal results;
- packaging fixes.
