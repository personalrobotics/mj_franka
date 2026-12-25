// Each candidate's terminal record (docs/outcomes.md, #101): what a batch reports about the state
// a candidate ended in, without a trace and without its child checkpoint.
#pragma once

#include <array>

namespace mj_franka {

// One candidate's terminal record, written by its worker from the state its child is captured
// from (docs/outcomes.md, "The terminal record").
struct RolloutOutcome {
  double time = 0;                  // s: the child's simulated time (mjData::time), bitwise
  std::array<double, 7> q{}, dq{};  // rad, rad/s: the arm's measured joints at the child, bitwise
  // The kernel's end effector in the base frame O, column-major: the robot model's kinematics of
  // q (as the trace's position and the controls' pose()).
  std::array<double, 16> O_T_EE{};
  // The reflex's load at the candidate's last physics step, as the trace's load columns: tau_ext
  // (7, N m), then the reflex site's force (3, N) and moment (3, N m), world axes. Zero when the
  // last period ran no physics step (a command rejected before it) and for a zero-period
  // candidate.
  std::array<double, 13> load{};
  // Whether a contact involves an arm body in mjData's contact list at the child, as the trace's
  // contact column (after a physics step, the contacts that step applied).
  bool arm_contact = false;
  // A Terminate's code if it fired at the candidate's last physics step (docs/outcomes.md,
  // "Robot termination"): the reason of a judge or judge_step stop, or the code of a callback
  // the robot's own stop at the same step overrode; else 0.
  int app_reason = 0;
  char message[128] = {};  // a fault's check, as the control's reason(), truncated; else empty
};

}  // namespace mj_franka
