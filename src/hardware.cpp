// The real Panda's command path (hardware.hpp). Compiled with this library's flags
// (-ffp-contract=off, no fast-math), so the law's arithmetic is the simulated servo's: MuJoCo's
// actuator force gain * ctrl + (bias0 + bias1 * length + bias2 * velocity), clamped to the
// forcerange, plus the Coriolis feedforward.
#include "mj_franka/hardware.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "config_checks.hpp"
#include "ramp.hpp"
#include "test_plants.hpp"

namespace mj_franka {

const char *to_string(SessionStatus s) {
  switch (s) {
    case SessionStatus::kIdle: return "idle";
    case SessionStatus::kRefused: return "refused";
    case SessionStatus::kRunning: return "running";
    case SessionStatus::kFinished: return "finished";
    case SessionStatus::kStopped: return "stopped";
    case SessionStatus::kReflex: return "reflex";
    case SessionStatus::kFault: return "fault";
  }
  return "unknown";
}

Session::Session(const HardwareConfig &config) : c_(detail::checked(config)) {
  if (c_.steps_per_tick < 1) throw std::invalid_argument("steps_per_tick must be positive");
  if (c_.max_targets < 1 || c_.trace_steps < 1)
    throw std::invalid_argument("max_targets and trace_steps must be positive");
  targets_.assign(static_cast<size_t>(c_.max_targets) * 7, 0.0);
  trace_.resize(static_cast<size_t>(c_.trace_steps));
}

bool Session::submit(const double *targets, int n) {
  const std::int64_t s = submitted_.load(std::memory_order_relaxed);
  if (n < 0 || s + n - consumed_.load(std::memory_order_acquire) > c_.max_targets) return false;
  for (int k = 0; k < n; ++k) {
    for (int j = 0; j < 7; ++j) {
      const double v = targets[7 * k + j];
      if (!std::isfinite(v)) throw std::invalid_argument("a joint target is not finite");
    }
    std::copy(targets + 7 * k, targets + 7 * k + 7,
              targets_.begin() + 7 * ((s + k) % c_.max_targets));
  }
  submitted_.store(s + n, std::memory_order_release);
  return true;
}

SessionStatus Session::start(const double *q) {
  if (status() != SessionStatus::kIdle) throw std::logic_error("a session starts once");
  if (submitted_.load(std::memory_order_acquire) == 0) {
    reason_ = "no target queued";
    status_.store(SessionStatus::kRefused, std::memory_order_release);
    return status();
  }
  for (int j = 0; j < 7; ++j) {
    if (!std::isfinite(q[j])) {
      reason_ = "joint " + std::to_string(j + 1) + "'s measured position is not finite";
      status_.store(SessionStatus::kRefused, std::memory_order_release);
      return status();
    }
  }
  double worst = 0.0;
  int joint = 0;
  for (int j = 0; j < 7; ++j) {
    const double e = std::abs(targets_[j] - q[j]);  // targets are finite (submit)
    if (e > worst) worst = e, joint = j;
  }
  if (!(worst <= c_.alignment_tolerance)) {
    reason_ = "the first target is " + std::to_string(worst) + " rad from joint " +
              std::to_string(joint + 1) + "'s measured position (tolerance " +
              std::to_string(c_.alignment_tolerance) + ")";
    status_.store(SessionStatus::kRefused, std::memory_order_release);
    return status();
  }
  status_.store(SessionStatus::kRunning, std::memory_order_release);
  return status();
}

void Session::finish(int hold_ticks) {
  if (hold_ticks < 0) throw std::invalid_argument("hold_ticks must be nonnegative");
  hold_ticks_.store(hold_ticks, std::memory_order_release);
}

void Session::fail(SessionStatus status, const std::string &reason) {
  if (status != SessionStatus::kReflex && status != SessionStatus::kFault)
    throw std::invalid_argument("fail takes kReflex or kFault");
  reason_ = reason;
  status_.store(status, std::memory_order_release);
}

int Session::drain(TraceRow *out, int max) {
  const std::int64_t r = read_.load(std::memory_order_relaxed);
  const std::int64_t w = written_.load(std::memory_order_acquire);
  const int n = static_cast<int>(std::min<std::int64_t>(w - r, max));
  for (int k = 0; k < n; ++k) out[k] = trace_[(r + k) % c_.trace_steps];
  read_.store(r + n, std::memory_order_release);
  return n;
}

bool Session::next_target() {
  const std::int64_t k = consumed_.load(std::memory_order_relaxed);
  if (k == submitted_.load(std::memory_order_acquire)) return false;
  std::copy(targets_.begin() + 7 * (k % c_.max_targets),
            targets_.begin() + 7 * (k % c_.max_targets) + 7, q_);
  consumed_.store(k + 1, std::memory_order_release);
  return true;
}

void Session::law(const Observation &o, Command &out, std::uint32_t &flags) const {
  const int n = c_.steps_per_tick, s = static_cast<int>(step_ % n);
  if (s + 1 >= n) {
    std::copy(q_, q_ + 7, out.q_ref.begin());
  } else {
    ramp(from_, q_, s, n, out.q_ref.data());
  }
  for (int j = 0; j < 7; ++j) {
    const double k = c_.stiffness[j], d = c_.damping[j], lim = c_.max_servo_torque[j];
    const double bias = 0.0 + -k * o.q[j] + -d * o.dq[j];
    double servo = k * out.q_ref[j] + bias;
    if (servo > lim || servo < -lim) {
      servo = std::min(std::max(servo, -lim), lim);
      flags |= kSaturated;
    }
    out.tau[j] = servo + o.coriolis[j];
  }
#ifdef MJF_TEST_PLANTS
  if (test_plants::defect == test_plants::kSessionTorque && step_ == 25) out.tau[3] += 1e-9;
#endif
}

Command Session::step(const Observation &o) {
  Command out;
  std::uint32_t flags = 0;
  if (status() != SessionStatus::kRunning) {  // nothing to run: hold where the arm is
    std::copy(o.q.begin(), o.q.end(), q_);
    std::copy(o.q.begin(), o.q.end(), from_);
    out.finished = true;
    law(o, out, flags);
    return out;
  }
  if (!begun_) {
    begun_ = true;
    step_ = 0;
    std::copy(o.q.begin(), o.q.end(), q_);  // the first tick ramps from the measured joints
  } else {
    const int p = std::max(1, o.period_steps);
    if (p > 1) flags |= kPeriodGap;
    step_ += p;
  }
  bool end = stop_.load(std::memory_order_acquire);
  const std::int64_t tick = step_ / c_.steps_per_tick;
  while (tick_ < tick && !end) {  // every tick started since the last call, in order
    ++tick_;
    flags |= kNewTick;
    std::copy(q_, q_ + 7, from_);
    if (next_target()) {
      target_tick_ = tick_;
    } else if (const int hold = hold_ticks_.load(std::memory_order_acquire); hold >= 0) {
      flags |= kTraceHold;
      if (++held_ > hold) end = true;
    } else {
      flags |= kUnderrun;
    }
  }
  if (held_ > 0) flags |= kTraceHold;
  law(o, out, flags);
  if (end) {
    out.finished = true;
    flags |= kLast;
    status_.store(stop_.load(std::memory_order_acquire) ? SessionStatus::kStopped
                                                        : SessionStatus::kFinished,
                  std::memory_order_release);
  }

  const std::int64_t w = written_.load(std::memory_order_relaxed);
  if (w - read_.load(std::memory_order_acquire) < c_.trace_steps) {
    TraceRow &r = trace_[w % c_.trace_steps];
    r.time = o.time;
    r.step = step_;
    r.tick = tick_;
    r.period_steps = o.period_steps;
    r.flags = flags;
    r.target_tick = target_tick_;
    std::copy(q_, q_ + 7, r.target.begin());
    r.q_ref = out.q_ref;
    r.tau = out.tau;
    r.q = o.q, r.dq = o.dq, r.coriolis = o.coriolis;
    r.tau_J = o.tau_J, r.tau_J_d = o.tau_J_d, r.tau_ext = o.tau_ext;
    r.wrench_ext = o.wrench_ext;
    r.robot_mode = o.robot_mode;
    r.joint_collision = o.joint_collision, r.cartesian_collision = o.cartesian_collision;
    r.success_rate = o.success_rate;
    written_.store(w + 1, std::memory_order_release);
  } else {
    dropped_.fetch_add(1, std::memory_order_relaxed);
  }
  return out;
}

std::vector<Command> run_recorded(Session &session, const std::vector<Observation> &observations,
                                  const std::vector<int> &error_at, const RecordedError &error) {
  std::vector<Command> out;
  out.reserve(observations.size());
  for (int i = 0; i < static_cast<int>(observations.size()); ++i) {
    if (std::find(error_at.begin(), error_at.end(), i) != error_at.end()) {
      session.fail(error.status, error.reason);
      break;
    }
    out.push_back(session.step(observations[i]));
    if (out.back().finished) break;
  }
  return out;
}

SessionStatus run_session(Session &session, RobotOps &robot) {
  std::array<double, 7> q;
  try {
    q = robot.joints();
  } catch (const std::runtime_error &e) {
    session.fail(SessionStatus::kFault, e.what());
    return session.status();
  }
  if (session.start(q.data()) != SessionStatus::kRunning) return session.status();
  try {
    robot.set_collision_behavior(session.config());
  } catch (const std::runtime_error &e) {
    session.fail(SessionStatus::kFault, e.what());
    return session.status();
  }
  try {
    robot.control(session);
  } catch (const std::runtime_error &e) {
    bool reflex = false;
    try {
      reflex = robot.reflex_stopped();
    } catch (const std::runtime_error &) {  // the error stands; its kind is unknown
    }
    session.fail(reflex ? SessionStatus::kReflex : SessionStatus::kFault, e.what());
  }
  return session.status();
}

}  // namespace mj_franka
