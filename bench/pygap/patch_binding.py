"""Add the gap study's timers to v0.4.0's python/bindings.cpp, in place (bench/pygap/README.md).

    python patch_binding.py <worktree at v0.4.0>

Pool.rollout and ImpedancePool.rollout record four CLOCK_MONOTONIC timestamps: the body's entry,
just before the native rollout (the GIL already released), just after it, and just before the
body returns. mj_franka._core._gap_last() returns the last call's, and _gap_now() reads the same
clock. Nothing else changes. Every
anchor must occur exactly once, or nothing is written.
"""

import sys
from pathlib import Path

EDITS = [
    ("#include <nanobind/stl/optional.h>\n",
     "#include <nanobind/stl/optional.h>\n#include <nanobind/stl/tuple.h>\n#include <chrono>\n"),
    ("namespace {\n",
     "namespace {\n\n// bench/pygap: the last rollout call's timestamps, CLOCK_MONOTONIC ns.\n"
     "long long gap_t[4] = {0, 0, 0, 0};\n"
     "long long gap_now() {\n"
     "  return std::chrono::duration_cast<std::chrono::nanoseconds>(\n"
     "             std::chrono::steady_clock::now().time_since_epoch()).count();\n}\n"),
    # ImpedancePool.rollout
    ("std::optional<In> stiffness, std::optional<In> damping, bool trace) {\n",
     "std::optional<In> stiffness, std::optional<In> damping, bool trace) {\n"
     "            gap_t[0] = gap_now();\n"),
    ("              nb::gil_scoped_release release;\n              p.pool.rollout(parent, flat.data()",
     "              nb::gil_scoped_release release;\n              gap_t[1] = gap_now();\n"
     "              p.pool.rollout(parent, flat.data()"),
    ("size_t(T) * kImpedanceTraceWidth);\n",
     "size_t(T) * kImpedanceTraceWidth);\n              gap_t[2] = gap_now();\n"),
    ("            if (trace) out[\"trace\"] = rows;\n            return out;",
     "            if (trace) out[\"trace\"] = rows;\n            gap_t[3] = gap_now();\n"
     "            return out;"),
    # Pool.rollout (B x T x 7 targets)
    ("bool forward) {\n            check_shape(targets, {-1, -1, 7}, \"targets\");\n"
     "            const size_t B = targets.shape(0), T = targets.shape(1);\n",
     "bool forward) {\n            gap_t[0] = gap_now();\n"
     "            check_shape(targets, {-1, -1, 7}, \"targets\");\n"
     "            const size_t B = targets.shape(0), T = targets.shape(1);\n"),
    ("              nb::gil_scoped_release release;\n              p.pool.rollout(parent, targets.data(), T * 7,",
     "              nb::gil_scoped_release release;\n              gap_t[1] = gap_now();\n"
     "              p.pool.rollout(parent, targets.data(), T * 7,"),
    ("children, res.data(), forward);\n",
     "children, res.data(), forward);\n              gap_t[2] = gap_now();\n"),
    ("out[\"stop_substep\"] = sub;\n            return out;\n          },\n          \"parent\"_a, \"targets\"_a, \"ticks\"_a,",
     "out[\"stop_substep\"] = sub;\n            gap_t[3] = gap_now();\n            return out;\n"
     "          },\n          \"parent\"_a, \"targets\"_a, \"ticks\"_a,"),
    ("  m.doc() = \"mj_franka: Franka Panda joint-target control and rollouts in MuJoCo\";\n",
     "  m.doc() = \"mj_franka: Franka Panda joint-target control and rollouts in MuJoCo\";\n"
     "  m.def(\"_gap_last\", [] { return std::make_tuple(gap_t[0], gap_t[1], gap_t[2], gap_t[3]); });\n"
     "  m.def(\"_gap_now\", [] { return gap_now(); });\n"),
]


def main(root):
    p = Path(root) / "python" / "bindings.cpp"
    s = p.read_text()
    for old, new in EDITS:
        if s.count(old) != 1:
            sys.exit(f"anchor occurs {s.count(old)} times, not once: {old[:70]!r}")
        s = s.replace(old, new)
    p.write_text(s)
    print(f"patched {p}: {len(EDITS)} edits")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
