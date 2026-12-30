# Reproducing the frozen reference (retired)

This page is for contributors. Users start with the [README](../README.md).

The frozen reference (M1, #1) was a pre-extraction build of the controller that mj_franka
extracted, with traces and a timing corpus regenerated from a pinned source. Until 3c17027 it was
the bitwise oracle for the controller. It was removed on 2026-12-29:
[contract.md](contract.md#retiring-the-frozen-reference-2026-12-29) records what was removed and
why, and [The regression contract](contract.md#the-regression-contract) says what checks the
controller now.

To reproduce it, check out 3c17027 and follow this page there (`reference/regenerate.sh`). The
measurements made on it are kept as history in [benchmark.md](benchmark.md).
