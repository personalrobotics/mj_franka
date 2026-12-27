// Each candidate's terminal record (docs/outcomes.md, #101): what a batch reports about the state
// a candidate ended in, without a trace and without its child checkpoint.
#pragma once

#include <array>

namespace mj_franka {

// What ended a candidate, beyond its status (docs/api.md, "The terminal record"): which check,
// with cause_index and cause_value saying where and how far. The stop code that decides the
// status records it; nothing is detected anew.
enum class RolloutCause : int {
  kNone = 0,         // complete, finished, a zero-period candidate: index -1, value 0
  kApplication = 1,  // judge, judge_step: index -1, value 0 (the code is the result's reason)
  kReflex = 2,       // index: the first load channel (0-12) past its threshold; value: load/threshold
  // limit (Pool): the LimitUse term at the tick's limit use; index: the joint; value: its use
  kLimitReferenceVelocity = 3,
  kLimitReferenceAcceleration = 4,
  kLimitReferenceJerk = 5,
  kLimitTorque = 6,
  kLimitTorqueRate = 7,
  kLimitMeasuredVelocity = 8,
  kStopForce = 9,  // ImpedancePool: value the estimated force's norm (N); a motion's stop(): 0
  // fault: the check that rejected the command (message names it as the control's reason())
  kFaultNonFinite = 10,       // a command, desired state or torque infinite or NaN
  kFaultInvalidCommand = 11,  // a pose that is no transformation, an elbow sign other than +-1
  kFaultTorqueRate = 12,      // index: joint; value: |published - last| / 1 ms (N m/s)
  kFaultJointPosition = 13,   // index: joint; value: the desired position (rad)
  kFaultJointVelocity = 14,   // index: joint; value: |desired velocity| (rad/s)
  kFaultJointAcceleration = 15,  // index: joint; value: |desired acceleration| (rad/s^2)
  kFaultJointJerk = 16,          // index: joint; value: |desired jerk| (rad/s^3)
  // index 0 translation (m/s, m/s^2, m/s^3), 1 rotation (rad/s, ...); value: the norm
  kFaultCartesianVelocity = 17,
  kFaultCartesianAcceleration = 18,
  kFaultCartesianJerk = 19,
  kFaultElbow = 20,              // index 0 velocity, 1 acceleration, 2 jerk; value: |its rate|
  kFaultElbowSign = 21,          // index 3; value: the solution's q4 (rad)
  kFaultInverseKinematics = 22,  // index -1; value: the solver's residual
  kFaultStopNotAtRest = 23,      // index -1, value 0
  kFaultFinishedWhileMoving = 24,  // index -1, value 0
};

// A cause with its index and value (RolloutCause's comments say what they hold).
struct StopCause {
  RolloutCause cause = RolloutCause::kNone;
  int index = -1;
  double value = 0;
};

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
  // What ended it (RolloutCause), where (a channel, joint or axis; -1 if none) and how far.
  RolloutCause cause = RolloutCause::kNone;
  int cause_index = -1;
  double cause_value = 0;
  char message[128] = {};  // a fault's check, as the control's reason(), truncated; else empty
};

}  // namespace mj_franka
