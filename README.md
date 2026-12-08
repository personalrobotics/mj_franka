# mj_franka
Embeddable C++ Franka Panda control and rollout library for MuJoCo, with Python bindings and a planned libfranka hardware backend.

## Frozen reference (M1, #1)

The controller that mj_franka extracts is mj_assembly's `planner/arm.hpp`, at the commit
pinned in `reference/pin.json`. [docs/contract.md](docs/contract.md) specifies its joint-target
interface: units, timing, the control law, what is enforced and what is monitored, and the node
state at a tick boundary. One command rebuilds the reference traces and the timing corpus from a
clean checkout:

```sh
reference/regenerate.sh [label]   # needs uv, git, curl and a C++20 compiler; label defaults to the host
```

It fetches the pinned mj_assembly (its environment and assets) and Eigen into `.cache/`. It then
builds `reference/baseline.cpp`, which includes `arm.hpp` verbatim and is the retained
pre-extraction executable. Finally it writes `reference/out/<label>/` and checks the result
against `reference/data/<label>/manifest.json`, if one is committed. The first run spends about
10 minutes extracting the pinned NIST assets. [docs/benchmark.md](docs/benchmark.md) gives the
corpus, the timing procedure, the regression threshold and the baseline.
