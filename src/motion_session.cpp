// The motion session (motion_session.hpp).
#include "mj_franka/motion_session.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "config_checks.hpp"

namespace mj_franka {

namespace {

bool at_rest(const std::array<double, 7> &dq, double rest) {
  for (double v : dq)
    if (!(std::abs(v) <= rest)) return false;
  return true;
}

}  // namespace

MotionSession::MotionSession(const MotionSessionConfig &config)
    : c_(detail::checked(config)) {
  if (c_.max_commands < 1 || c_.trace_steps < 1)
    throw std::invalid_argument("max_commands and trace_steps must be positive");
  if (c_.motion.controller != InternalController::kJointImpedance)
    throw std::invalid_argument("a Cartesian impedance controller is not supported");
  if (c_.motion.external_torque)
    throw std::invalid_argument("an external torque is not supported");
  commands_.assign(static_cast<size_t>(c_.max_commands) * 7, 0.0);
  trace_.resize(static_cast<size_t>(c_.trace_steps));
}

bool MotionSession::submit(const double *commands, int n) {
  const std::int64_t s = submitted_.load(std::memory_order_relaxed);
  if (n < 0 || s + n - consumed_.load(std::memory_order_acquire) > c_.max_commands) return false;
  for (int k = 0; k < 7 * n; ++k)
    if (!std::isfinite(commands[k])) throw std::invalid_argument("a command is not finite");
  for (int k = 0; k < n; ++k)
    std::copy(commands + 7 * k, commands + 7 * k + 7,
              commands_.begin() + 7 * ((s + k) % c_.max_commands));
  submitted_.store(s + n, std::memory_order_release);
  return true;
}

SessionStatus MotionSession::start(const double *q) {
  if (status() != SessionStatus::kIdle) throw std::logic_error("a session starts once");
  auto refuse = [this](std::string why) {
    reason_ = std::move(why);
    status_.store(SessionStatus::kRefused, std::memory_order_release);
    return status();
  };
  if (submitted_.load(std::memory_order_acquire) == 0) return refuse("no command queued");
  for (int j = 0; j < 7; ++j)
    if (!std::isfinite(q[j]))
      return refuse("joint " + std::to_string(j + 1) + "'s measured position is not finite");
  if (c_.motion.type == MotionType::kJointPosition) {
    double worst = 0.0;
    int joint = 0;
    for (int j = 0; j < 7; ++j) {
      const double e = std::abs(commands_[j] - q[j]);
      if (e > worst) worst = e, joint = j;
    }
    if (!(worst <= c_.alignment_tolerance))
      return refuse("the first command is " + std::to_string(worst) + " rad from joint " +
                    std::to_string(joint + 1) + "'s measured position (tolerance " +
                    std::to_string(c_.alignment_tolerance) + ")");
  }
  status_.store(SessionStatus::kRunning, std::memory_order_release);
  return status();
}

void MotionSession::fail(SessionStatus status, const std::string &reason) {
  if (status != SessionStatus::kReflex && status != SessionStatus::kFault)
    throw std::invalid_argument("fail takes kReflex or kFault");
  const SessionStatus now = this->status();
  if (now == SessionStatus::kReflex || now == SessionStatus::kFault) return;  // the first stands
  reason_ = reason;
  rt_reason_.store(nullptr, std::memory_order_release);
  status_.store(status, std::memory_order_release);
}

std::string MotionSession::reason() const {
  const char *rt = rt_reason_.load(std::memory_order_acquire);
  return rt ? std::string(rt) : reason_;
}

int MotionSession::drain(MotionTraceRow *out, int max) {
  const std::int64_t r = read_.load(std::memory_order_relaxed);
  const std::int64_t w = written_.load(std::memory_order_acquire);
  const int n = static_cast<int>(std::min<std::int64_t>(w - r, max));
  for (int k = 0; k < n; ++k) out[k] = trace_[(r + k) % c_.trace_steps];
  read_.store(r + n, std::memory_order_release);
  return n;
}

MotionCommand MotionSession::step(const MotionObservation &o) {
  const bool position = c_.motion.type == MotionType::kJointPosition;
  MotionCommand out;
  std::uint32_t flags = 0;
  std::int64_t index = -1;
  if (status() != SessionStatus::kRunning) {  // nothing to run: ask for rest and end
    if (position) out.values = o.q_d;
    out.finished = true;
    return out;
  }
  if (!begun_) {
    begun_ = true;
    step_ = 0;
  } else {
    const int p = std::max(1, o.period_steps);
    if (p > 1) flags |= kMotionPeriodGap;
    step_ += p;
  }
  if (!resting_) {
    const std::int64_t k = consumed_.load(std::memory_order_relaxed);
    if (stop_.load(std::memory_order_acquire)) {
      resting_ = true, end_ = SessionStatus::kStopped;
    } else if (k < submitted_.load(std::memory_order_acquire)) {
      std::copy(commands_.begin() + 7 * (k % c_.max_commands),
                commands_.begin() + 7 * (k % c_.max_commands) + 7, out.values.begin());
      consumed_.store(k + 1, std::memory_order_release);
      index = k;
    } else if (finish_.load(std::memory_order_acquire)) {
      resting_ = true, end_ = SessionStatus::kFinished;
    } else {
      resting_ = true, underrun_ = true, end_ = SessionStatus::kStopped;
    }
  }
  if (resting_) {
    flags |= kMotionRest | (underrun_ ? kMotionUnderrun : 0u);
    if (position) out.values = o.q_d;  // velocity: zero
    if (at_rest(o.dq_d, c_.motion.rest_velocity)) {
      out.finished = true;
      status_.store(end_, std::memory_order_release);
    } else if (++rest_periods_ > c_.motion.max_stop_periods) {
      out.finished = true;
      rt_reason_.store("the arm did not reach rest", std::memory_order_release);
      status_.store(SessionStatus::kFault, std::memory_order_release);
    }
  }
  if (out.finished) flags |= kMotionTraceLast;

  const std::int64_t w = written_.load(std::memory_order_relaxed);
  if (w - read_.load(std::memory_order_acquire) < c_.trace_steps) {
    MotionTraceRow &r = trace_[w % c_.trace_steps];
    r.time = o.time;
    r.step = step_;
    r.index = index;
    r.period_steps = o.period_steps;
    r.flags = flags;
    r.values = out.values;
    r.q = o.q, r.dq = o.dq, r.q_d = o.q_d, r.dq_d = o.dq_d, r.ddq_d = o.ddq_d;
    r.tau_J = o.tau_J, r.tau_ext = o.tau_ext, r.wrench_ext = o.wrench_ext;
    r.robot_mode = o.robot_mode;
    r.joint_collision = o.joint_collision, r.cartesian_collision = o.cartesian_collision;
    r.success_rate = o.success_rate;
    written_.store(w + 1, std::memory_order_release);
  } else {
    dropped_.fetch_add(1, std::memory_order_relaxed);
  }
  return out;
}

SessionStatus run_motion_session(MotionSession &session, MotionOps &robot) {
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
    robot.set_joint_impedance(session.config());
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

SessionStatus run_simulated(MotionSession &session, Motion &motion, mjData *d, int stop_at,
                            std::vector<MotionPeriod> *trace) {
  if (session.config().motion.type != motion.config().type)
    throw std::invalid_argument("the session and the motion are of different types");
  const PandaModel &p = motion.panda();
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[p.qadr[j]];
  if (session.start(q.data()) != SessionStatus::kRunning) return session.status();
  motion.start(d);
  for (std::int64_t k = 0;; ++k) {
    if (k == stop_at) session.stop();
    MotionObservation o;
    o.time = d->time;
    o.period_steps = k == 0 ? 0 : 1;
    for (int j = 0; j < 7; ++j) {
      o.q[j] = d->qpos[p.qadr[j]];
      o.dq[j] = d->qvel[p.dadr[j]];
    }
    o.q_d = motion.q_d(), o.dq_d = motion.dq_d(), o.ddq_d = motion.ddq_d();
    if (k > 0) o.tau_J = motion.last().tau;
    const MotionCommand cmd = session.step(o);
    motion.step(d, cmd.values.data(), cmd.finished);
    if (trace) trace->push_back(motion.last());
    const MotionStatus m = motion.status();
    if (m == MotionStatus::kFault || m == MotionStatus::kReflex) {
      session.fail(m == MotionStatus::kReflex ? SessionStatus::kReflex : SessionStatus::kFault,
                   motion.reason());
      break;
    }
    if (cmd.finished) break;
  }
  return session.status();
}

}  // namespace mj_franka
