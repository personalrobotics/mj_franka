# Releasing mj-franka

This is for maintainers. `.github/workflows/release.yml` builds, inspects and qualifies every
artifact. It publishes to PyPI only from a `v*` tag, and only after a reviewer approves the
protected `pypi` environment.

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
- Versions are `0.MINOR.PATCH` until the API is declared stable. A minor release may change the
  public API; a patch release does not, and does not change any simulated result bitwise.
- MuJoCo is pinned exactly. The extension loads the `mujoco` wheel's own `libmujoco`, never a copy
  of its own. Bitwise results depend on that build.
- A MuJoCo upgrade is a new mj-franka release. Even a minor MuJoCo bump may change results
  bitwise, so it is checked against the frozen reference (docs/reproducing.md) before release.
- franky is never a dependency. The franky frontend imports it only when a robot is used.

## What the workflow checks

1. **wheels:** cibuildwheel (`[tool.cibuildwheel]` in pyproject.toml) builds each wheel. It
   repairs the wheel without vendoring `libmujoco`, then runs the quickstart and the franky
   offline check in a fresh venv.
2. **sdist:** `uv build --sdist`. The frozen reference, results, benchmarks, tools and CI stay
   out (`sdist.exclude`).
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
5. **publish:** tag only, through the `pypi` environment, by PyPI trusted publishing.
6. **smoke:** installs `mj-franka==<version>` from PyPI on both OSes and runs the quickstart.

Each job uploads its report: `report-inspect` holds every artifact's sha256, and
`report-qualify-*` holds each cell's wheel, sha256, Python and results.

## Procedure

Each numbered step that changes something outside the repository needs the maintainer's explicit
approval.

1. **Candidate.** A pull request that changes the packaging runs the workflow, and so does
   `gh workflow run release.yml --ref <branch>`. Review, for the release commit:
   - the artifacts and their sha256 (`report-inspect`);
   - every qualify cell;
   - the rendered description.
2. **One-time setup** (repository and PyPI settings):
   - Create a GitHub environment named `pypi`, with a required reviewer and the deployment
     branches and tags limited to `v*`.
   - On PyPI, add a trusted publisher for project `mj-franka`: owner `personalrobotics`,
     repository `mj_franka`, workflow `release.yml`, environment `pypi`.
3. **Tag** the reviewed commit on `main`, with `pyproject.toml`'s version:
   `git tag -a v0.1.0 -m "mj-franka 0.1.0" <sha> && git push origin v0.1.0`.
   The workflow rebuilds and requalifies from the tag.
4. **Approve** the `publish` job in the `pypi` environment. Compare its artifacts' sha256 with
   the tag run's `report-inspect` first.
5. **Check** that the `smoke` job passed and that https://pypi.org/project/mj-franka/ shows the
   description and the files.

A published version cannot be replaced on PyPI. A broken release is yanked and fixed in a new
version.
