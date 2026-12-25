// Selective traces and body poses (docs/outcomes.md, "Selective traces", #101): which column
// groups a batch's trace holds, which bodies it follows, and the terminal body block.
#pragma once

#include <array>
#include <span>

namespace mj_franka {

// A trace's column groups, in their fixed order: a trace holds the groups asked for, in this
// order, each group's columns consecutive (docs/outcomes.md's table).
enum class TraceGroup : unsigned {
  kT = 0,           // 1: simulated time after the period (s)
  kQ = 1,           // 7: the arm's joints measured after the period (rad)
  kDq = 2,          // 7: their velocities (rad/s)
  kEe = 3,          // 3: the end effector's origin in the base frame O (m)
  kEeRotation = 4,  // 9: its rotation in O, row-major
  kContact = 5,     // 1: 1 if a contact in the period's contact list involves an arm body
  kLoad = 6,        // 13: the reflex's load at the period's last physics step
  kTau = 7,         // 7: the joint torque the arm received, without gravity (N m)
  kCommand = 8,     // the kernel's per-period input
  kDesired = 9,     // the kernel's desired state, where it has one
  kBodies = 10,     // 13 per body, all of its body frame (xpos, xquat) in world axes: position
                    // (3), quaternion w, x, y, z (4), linear velocity at the frame's origin and
                    // angular velocity (6)
};
inline constexpr int kTraceGroups = 11;

// A set of groups: bit int(g) for each group g in it.
using TraceColumns = unsigned;
constexpr TraceColumns trace_bit(TraceGroup g) { return 1u << unsigned(g); }
// trace=True: t, q, ee, contact, load, the 25 columns of trace_columns().
inline constexpr TraceColumns kDefaultTrace =
    trace_bit(TraceGroup::kT) | trace_bit(TraceGroup::kQ) | trace_bit(TraceGroup::kEe) |
    trace_bit(TraceGroup::kContact) | trace_bit(TraceGroup::kLoad);

// The values per body in the bodies group and the terminal body block.
inline constexpr int kBodyValues = 13;

// What a batch records beyond its results, children and terminal records. Body poses and
// velocities are post-integration: each worker computes them with mj_kinematics, mj_comPos and
// mj_comVel on a scratch mjData of its own from the integrated qpos, qvel and mocap; the
// candidate's own mjData is never recomputed.
struct TraceSpec {
  TraceColumns columns = kDefaultTrace;  // the trace's groups, when a trace is given
  std::span<const int> bodies;           // body ids: the bodies group's and the body block's
  // If given, n x bodies.size() x kBodyValues: each candidate's bodies at its child (a
  // zero-period candidate's, the parent's).
  double *terminal_bodies = nullptr;
  // If above 0, each candidate's trace rows from its last period to rows are NaN, written by its
  // worker; else rows past its end are left as the caller wrote them.
  int rows = 0;
};

// Where each group lies in a row, for a kernel's group widths (0: the kernel has no such group).
struct TraceLayout {
  std::array<int, kTraceGroups> offset{}, width{};
  int row = 0;  // the row's width
  bool has(TraceGroup g) const { return width[unsigned(g)] > 0; }
  int at(TraceGroup g) const { return offset[unsigned(g)]; }
};

}  // namespace mj_franka
