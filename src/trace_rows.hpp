// How the kernels write a selective trace's rows and the body block (docs/outcomes.md,
// "Selective traces", #101): one implementation for every kernel. Internal to the library; not
// installed.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <span>
#include <vector>

#include "mj_franka/model.hpp"
#include "mj_franka/trace.hpp"

namespace mj_franka::detail {

// The group's name, as Python's trace= names it.
const char *group_name(TraceGroup g);

// A kernel's layout for columns: each group of columns at its offset, in the fixed order. command
// and desired are the kernel's widths for those groups (0: it has none), tau whether it has the
// tau group; nbodies the bodies followed. Throws std::invalid_argument, naming kernel and group,
// for a group the kernel has not or for the bodies group without bodies.
TraceLayout trace_layout(const char *kernel, TraceColumns columns, int command, int desired,
                         bool tau, int nbodies);

// Throws std::invalid_argument unless every id names a body of m.
void check_bodies(const mjModel *m, std::span<const int> bodies);

// kin := src's qpos, qvel and mocap, then mj_kinematics, mj_comPos and mj_comVel: what
// body_values reads. src itself is only read; src may be kin.
void pose_bodies(const mjModel *m, const mjData *src, mjData *kin);

// out (kBodyValues) := body b's values in the bodies group's order, from kin after pose_bodies.
void body_values(const mjModel *m, const mjData *kin, int b, double *out);

// out (bodies.size() x kBodyValues) := each body's world position, quaternion (w, x, y, z), and
// linear then angular velocity at its origin (world axes), after mj_kinematics, mj_comPos and
// mj_comVel on kin from src's qpos, qvel and mocap. src itself is only read; src may be kin.
void body_block(const mjModel *m, const mjData *src, mjData *kin, std::span<const int> bodies,
                double *out);

// One row's values beyond what d holds: the row's time, joints and load, and the end effector's
// pose (column-major, the robot model's kinematics of q), the applied torque, the command and the
// desired state, each where the layout has its group (else unread).
struct RowValues {
  double t = 0;
  const std::array<double, 7> *q = nullptr;
  const std::array<double, 16> *pose = nullptr;
  const std::array<double, 13> *load = nullptr;
  const double *tau = nullptr, *command = nullptr, *desired = nullptr;
};

// row := the layout's groups: v's, dq from d's qvel, the contact flag from d's contact list, and
// the bodies from body_block on kin.
void write_row(const TraceLayout &layout, const PandaModel &panda, const mjData *d, mjData *kin,
               const std::vector<char> &arm, std::span<const int> bodies, const RowValues &v,
               double *row);

}  // namespace mj_franka::detail
