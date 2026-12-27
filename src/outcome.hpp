// How the kernels write a candidate's terminal record (docs/outcomes.md), and the controls' pose():
// one implementation, so that a batch's record, its trace and a standalone control agree bitwise.
// Internal to the library; not installed.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <span>
#include <vector>

#include "mj_franka/controller.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/outcome.hpp"

namespace mj_franka::detail {

// Per body: whether it belongs to the arm (link1 and its descendants): the contact flag's bodies.
std::vector<char> arm_bodies(const PandaModel &panda);

// O_T_EE (column-major) of d's measured arm joints, for the end effector F_T_EE (end_effector()'s
// F_T_NE * NE_T_EE): the robot model's kinematics, as the trace's position.
std::array<double, 16> pose(const PandaModel &panda, const mjData *d,
                            const std::array<double, 16> &F_T_EE);

// Whether a contact in d's contact list involves an arm body.
bool arm_contact(const mjModel *m, const mjData *d, const std::vector<char> &arm);

// out := the record of d's state: its time, the arm's q and dq, pose(), arm_contact(), load, and
// message (truncated to fit; null for none).
void write_outcome(const PandaModel &panda, const mjData *d, const std::vector<char> &arm,
                   const std::array<double, 16> &F_T_EE, const std::array<double, 13> &load,
                   const char *message, RolloutOutcome &out);

// The robot's causes, from what its stop code left (docs/api.md, "The terminal record"):
// - a reflex's: the first load channel whose |load| / threshold exceeds 1, the reflex's own test
//   (Controller::after_step2) on the same load, and load / threshold;
// - a limit's: the LimitUse term equal to the tick's limit use (the first, in LimitUse's order,
//   group by group and joint by joint), and that use;
// - stop_force's: the norm of the load's force, CartesianImpedance's own test.
StopCause reflex_cause(const PandaConfig &config, const std::array<double, 13> &load);
StopCause limit_cause(const LimitUse &use);
StopCause stop_force_cause(const std::array<double, 13> &load);

// out's cause fields := cause.
inline void write_cause(const StopCause &cause, RolloutOutcome &out) {
  out.cause = cause.cause;
  out.cause_index = cause.index;
  out.cause_value = cause.value;
}

// d := world (mjSTATE_INTEGRATION) as the contract composes a restore: mj_resetData,
// mj_setState, mj_forward.
void restore_world(const mjModel *m, mjData *d, std::span<const double> world);

// restore_world(d, world), then out := its record with zero load: the parent's record
// (batch.start), and a zero-period candidate's.
void parent_outcome(const PandaModel &panda, mjData *d, std::span<const double> world,
                    const std::vector<char> &arm, const std::array<double, 16> &F_T_EE,
                    RolloutOutcome &out);

}  // namespace mj_franka::detail
