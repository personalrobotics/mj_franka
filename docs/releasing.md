# Releasing mj-franka

This is for maintainers. The protocol follows ssik's. `.github/workflows/release.yml` builds,
inspects and qualifies every artifact.
- A release candidate tag `vX.Y.ZrcN` publishes to TestPyPI only.
- A release tag `vX.Y.Z` publishes to PyPI only after a reviewer approves the protected `release`
  environment. The workflow then creates the GitHub Release.

## What a release supports

| | |
|---|---|
| Python | CPython 3.10, 3.11, 3.12, 3.13, 3.14 (no free-threaded builds) |
| Linux | x86-64, glibc 2.28 or later (`manylinux_2_28`) |
| macOS | arm64, macOS 11.0 or later |
| MuJoCo | exactly 3.14.0 (`mujoco==3.14.0`), which the extension links at run time |
| Source | the sdist builds anywhere CMake 3.24+ and a C++20 compiler run; it fetches Eigen 3.4.0 (pinned by SHA-256) unless `EIGEN3_INCLUDE_DIR` is set |

Other platforms are not built. Windows, Linux arm64 and Intel macOS install from the sdist at best,
and are not tested.

**Compatibility policy.**
- [semver_policy.md](semver_policy.md) says what is public and what each part of the version
  allows. Until 1.0.0, a minor release may break the API; a patch release changes no simulated
  result.
- MuJoCo is pinned exactly. The extension loads the `mujoco` wheel's own `libmujoco`, never a copy
  of its own. Bitwise results depend on that build.
- A MuJoCo upgrade is a new mj-franka release. Even a minor MuJoCo bump may change results
  bitwise, so it is checked against the regression contract's references
  ([contract.md](contract.md#the-regression-contract)) before release. A reference it changes is
  re-recorded, with an account of the change.
- franky is never a dependency. The franky frontend imports it only when a robot is used.

## What the workflow checks

1. **wheels:** cibuildwheel (`[tool.cibuildwheel]` in pyproject.toml) builds each wheel. It
   repairs the wheel without vendoring `libmujoco`, then runs the quickstart and the franky
   offline check in a fresh venv.
2. **sdist:** `uv build --sdist`. Results, benchmarks, tools, CI and any local `reference/out/`
   stay out (`sdist.exclude`).
3. **inspect:** `tests/inspect_dist.py` checks every artifact, `twine check --strict` checks the
   description, and on a tag the tag must equal `v` plus pyproject's version. The inspection
   requires:
   - exactly the ten wheels and one sdist;
   - the Panda model with every mesh, and its license files;
   - the metadata: name, version, the exact dependencies (no franky) and the license;
   - no vendored shared library;
   - no host path in shipped text.
4. **qualify:** each wheel, on each OS and Python, in a fresh venv outside the checkout:
   - `doc_check` on README.md and docs/guide.md, with the C++ package installed and its
     downstream examples built against that venv's mujoco;
   - `tests/test_franky.py`.

   The sdist is built from source in a fresh venv on each OS, and the README's commands run
   against it.
5. **publish:** by trusted publishing, with no stored token. Before uploading, each publish job
   checks that all eleven artifacts carry exactly the tag's version (ssik#364).
   - **publish-testpypi:** on an rc tag, or on a dispatch with `publish_testpypi`. It runs in the
     `testpypi-release` environment.
   - **publish:** on a release tag. It runs in the `release` environment, after its required
     reviewer approves.
6. **smoke:**
   - **smoke-testpypi:** downloads the candidate's wheel from TestPyPI, installs it with its
     dependencies from PyPI on both OSes, and runs the quickstart.
   - **smoke:** installs `mj-franka==<version>` from PyPI on both OSes and runs the quickstart.
7. **github-release:** after a PyPI release, the GitHub Release `mj-franka vX.Y.Z`, with notes
   generated from the merged pull requests.

Each job uploads its report: `report-inspect` holds every artifact's sha256, and
`report-qualify-*` holds each cell's wheel, sha256, Python and results.

## Real-time qualification

Hosted CI runners are shared, so the MPC tests' real-time thresholds are diagnostic there (#76,
[mpc.md](mpc.md#checked-from-python)). A release is qualified on them on a quiet dedicated host
instead, where they gate. `bench/siddh-mpc-realtime-job.sh` runs on siddh, in tmux, on the
candidate run's manylinux cp312 wheel:
- It builds `mpc_handoff` against that wheel alone, then runs `tests/test_mpc.py --timing
  mandatory`. Every check gates: deterministic, functional and timing, with the thresholds
  unchanged.
- Before it runs, it checks that the host is quiet: a 1-minute load average of at most 4, and no
  other tmux session. Otherwise it stops with `EXIT=3`, which is not a result.
- It writes `runs/<TS>-mpc-realtime.log` and `runs/<TS>-mpc-realtime/report.json`. The log starts
  with the commit, the wheel's sha256, the host, its load and the package versions.

Record the result on the release pull request: the commit, the wheel's sha256, the job's exit
status, and each threshold's measured value (`gil.max_gap_ms`, `gil.switches_inside`,
`late.on_time`, from `report.json`). A failure blocks the release until it is understood. Do not
rerun until it passes, and do not loosen a threshold.

## The version

`pyproject.toml`'s `version` is the release's version, and `mj_franka.__version__` reads it from
the installed metadata. `project(... VERSION X.Y.Z)` in CMakeLists.txt is the C++ package's
version: set it to the release's `X.Y.Z`, with no rc suffix, which CMake versions cannot carry.

## Checklist

Each step that changes something outside the repository needs the maintainer's explicit approval:
- the TestPyPI and PyPI settings;
- the GitHub environments;
- every tag;
- the approval of `publish`;
- edits to the GitHub Release.

**A. One-time setup** (maintainer, about 20 minutes, no code):
- [ ] A PyPI account and a TestPyPI account (they are separate), each with 2FA.
- [ ] On both, a pending trusted publisher for project `mj-franka`:
  - owner `personalrobotics`;
  - repository `mj_franka`;
  - workflow `release.yml`;
  - environment `release` on PyPI (https://pypi.org/manage/account/publishing/) and
    `testpypi-release` on TestPyPI (https://test.pypi.org/manage/account/publishing/).
- [ ] GitHub environments:
  - `release`, with a required reviewer and deployments limited to tags `v*`;
  - `testpypi-release`, with deployments limited to tags `v*` and the branch `main`.
- [ ] Optional, for a DOI per release: turn the repository on in Zenodo's GitHub integration.
  The GitHub Release triggers its archive.

**B. The candidate:**
- [ ] The release pull request:
  - sets `version` to `X.Y.Zrc1` and CMakeLists.txt to `X.Y.Z`;
  - updates the README's support table;
  - checks the pinned franka_description (`FRANKA_DESCRIPTION` in `tools/make_panda_model.py`,
    and `tests/motion_libfranka/CMakeLists.txt`) against Franka Robotics' latest release
    (https://github.com/frankarobotics/franka_description/releases). If a newer release changes
    the SRDF's `disable_collisions` lists or the FR3's joint limits, move both pins together,
    regenerate the models, and say so in the release notes, since the models change;
  - gets a green candidate run. Review the artifacts and their sha256 (`report-inspect`),
    every qualify cell, and the rendered description.
- [ ] The real-time qualification passes on siddh on the candidate run's manylinux cp312 wheel,
  and its result is recorded on the release pull request ([above](#real-time-qualification)).
- [ ] `tools/release_precheck.sh` passes locally on the merge commit. It builds a wheel, installs
  it in a fresh venv, and runs the README's commands and the franky offline check.
- [ ] Tag the merge commit `vX.Y.Zrc1` and push the tag:
  `git tag -a vX.Y.Zrc1 -m "mj-franka X.Y.Zrc1" <sha> && git push origin vX.Y.Zrc1`.
- [ ] Check that `publish-testpypi` and `smoke-testpypi` passed, and that
  https://test.pypi.org/project/mj-franka/ shows the description and the files.
- [ ] Someone outside the implementation team installs the candidate and runs the README
  without coaching. Fix the first point of friction in a new rc.

**C. The release:**
- [ ] A pull request sets `version` to `X.Y.Z`. The release tag must go on a commit that carries
  no other `v*` tag (ssik#364); this pull request is that commit.
- [ ] The real-time qualification passes again, on this pull request's candidate run's wheel, and
  is recorded on it.
- [ ] Tag its merge commit `vX.Y.Z` and push the tag.
- [ ] Before approving `publish` in the `release` environment, compare its artifacts' sha256 with
  the tag run's `report-inspect`.
- [ ] Check that `smoke` passed, and that https://pypi.org/project/mj-franka/ shows the
  description and the files.
- [ ] Edit the GitHub Release notes, as ssik's are written:
  - a one-line headline;
  - what is new, with a short code example;
  - what changed for existing users;
  - **Known limitations**, linking their issues.

A published version cannot be replaced on PyPI or TestPyPI. A broken release is yanked and fixed in
a new version.
