// The rollout contract's result (docs/rollout.md, #99): one status and result for every batch
// kernel (Pool, ImpedancePool).
#pragma once

namespace mj_franka {

// How a candidate ended. Values are stable: they are stored in checkpoints (a tick checkpoint's
// status) and returned to Python.
enum class RolloutStatus : int {
  kComplete = 0,   // ran its whole horizon; its control still runs
  kFinished = 1,   // its finishing period, at rest (the motion modes, #100)
  kReflex = 2,     // the collision reflex halted the robot
  kLimit = 3,      // a monitored Panda limit was exceeded
  kJudge = 4,      // the caller's judge returned a nonzero code (RolloutResult::reason)
  kStopForce = 5,  // ImpedancePool's declared stop (ImpedanceConfig::stop_force)
  kFault = 6,      // a command the robot rejects
};
const char *to_string(RolloutStatus s);

// Whether a child that ended this way may be the parent of a batch continuing the same command:
// complete, or rejected by the caller's judge (its control still runs; the application decides).
// The kernels refuse any other parent (docs/rollout.md, "Which children may be branched from").
constexpr bool branchable(RolloutStatus s) {
  return s == RolloutStatus::kComplete || s == RolloutStatus::kJudge;
}

// One candidate's outcome.
struct RolloutResult {
  RolloutStatus status = RolloutStatus::kComplete;
  int reason = 0;          // the judge's nonzero code when status == kJudge, else 0
  int periods = 0;         // command periods executed, including the one that stopped
  long long steps = 0;     // physics steps executed
  int stop_step = 0;       // the physics step of the last period at which it stopped (1-based);
                           // 0 if it did not stop, or stopped before that period's first physics
                           // step (a rejected command: status kFault)
};

}  // namespace mj_franka
