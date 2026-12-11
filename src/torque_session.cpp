// The torque law session (torque_session.hpp).
#include "mj_franka/torque_session.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "franka_rate.hpp"
#include "mj_franka/cartesian_session.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

namespace fr = franka_rate;
namespace pk = panda_kinematics;

namespace {

bool finite(const double *v, int n) {
  for (int k = 0; k < n; ++k)
    if (!std::isfinite(v[k])) return false;
  return true;
}

}  // namespace

TorqueSession::TorqueSession(TorqueLaw &law, const TorqueSessionConfig &config)
    : law_(law), c_(config), width_(law.target_width()) {
  if (width_ < 1 || width_ > kMaxTargetWidth)
    throw std::invalid_argument("a law's target width must be 1 to " +
                                std::to_string(kMaxTargetWidth));
  if (c_.max_commands < 1 || c_.trace_steps < 1)
    throw std::invalid_argument("max_commands and trace_steps must be positive");
  if (!(c_.rest_velocity >= 0.0) || c_.max_stop_periods < 0)
    throw std::invalid_argument("rest_velocity and max_stop_periods must not be negative");
  if (!fr::is_homogeneous(c_.F_T_NE) || !fr::is_homogeneous(c_.NE_T_EE))
    throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
  targets_.assign(static_cast<size_t>(c_.max_commands) * width_, 0.0);
  trace_.resize(static_cast<size_t>(c_.trace_steps));
}

bool TorqueSession::submit(const double *targets, int width, int n) {
  if (width != width_)
    throw std::invalid_argument("this law's targets have " + std::to_string(width_) +
                                " values, not " + std::to_string(width));
  const std::int64_t s = submitted_.load(std::memory_order_relaxed);
  if (n < 0 || s + n - consumed_.load(std::memory_order_acquire) > c_.max_commands) return false;
  if (!finite(targets, width_ * n)) throw std::invalid_argument("a target is not finite");
  for (int k = 0; k < n; ++k) {
    const std::string why = law_.check_target(targets + width_ * k);
    if (!why.empty()) throw std::invalid_argument("target " + std::to_string(k) + ": " + why);
  }
  for (int k = 0; k < n; ++k) {
    const size_t at = static_cast<size_t>((s + k) % c_.max_commands);
    std::copy(targets + width_ * k, targets + width_ * (k + 1), targets_.begin() + width_ * at);
  }
  submitted_.store(s + n, std::memory_order_release);
  return true;
}

SessionStatus TorqueSession::start(const TorqueObservation &o) {
  if (status() != SessionStatus::kIdle) throw std::logic_error("a session starts once");
  auto refuse = [this](std::string why) {
    reason_ = std::move(why);
    status_.store(SessionStatus::kRefused, std::memory_order_release);
    return status();
  };
  if (submitted_.load(std::memory_order_acquire) == 0) return refuse("no target queued");
  if (!finite(o.q.data(), 7) || !finite(o.dq.data(), 7) || !finite(o.O_T_EE.data(), 16) ||
      !finite(o.O_J_EE.data(), 42) || !finite(o.coriolis.data(), 7) ||
      !finite(o.NE_T_EE.data(), 16) || !finite(o.F_T_NE.data(), 16))
    return refuse("the robot's measured state is not finite");
  double frame = 0.0;
  for (int i = 0; i < 16; ++i) frame = std::max(frame, std::abs(o.F_T_NE[i] - c_.F_T_NE[i]));
  if (!(frame <= kFrameTolerance))
    return refuse("the robot's F_T_NE (set in Desk) differs from the session's by " +
                  std::to_string(frame));
  // The measured end effector under the session's NE_T_EE, which setEE installs after start.
  TorqueObservation at = o;
  at.O_T_EE = pk::to_array(pk::from_array(o.O_T_EE) * pk::from_array(o.NE_T_EE).inverse() *
                           pk::from_array(c_.NE_T_EE));
  const std::string why = law_.check_start(at, targets_.data());
  if (!why.empty()) return refuse(why);
  status_.store(SessionStatus::kRunning, std::memory_order_release);
  return status();
}

void TorqueSession::fail(SessionStatus status, const std::string &reason) {
  if (status != SessionStatus::kReflex && status != SessionStatus::kFault)
    throw std::invalid_argument("fail takes kReflex or kFault");
  const SessionStatus now = this->status();
  if (now == SessionStatus::kReflex || now == SessionStatus::kFault) return;  // the first stands
  reason_ = reason;
  rt_reason_.store(nullptr, std::memory_order_release);
  status_.store(status, std::memory_order_release);
}

std::string TorqueSession::reason() const {
  const char *rt = rt_reason_.load(std::memory_order_acquire);
  return rt ? std::string(rt) : reason_;
}

int TorqueSession::drain(TorqueTraceRow *out, int max) {
  const std::int64_t r = read_.load(std::memory_order_relaxed);
  const std::int64_t w = written_.load(std::memory_order_acquire);
  const int n = static_cast<int>(std::min<std::int64_t>(w - r, max));
  for (int k = 0; k < n; ++k) out[k] = trace_[(r + k) % c_.trace_steps];
  read_.store(r + n, std::memory_order_release);
  return n;
}

TorqueCommand TorqueSession::step(const TorqueObservation &o) {
  TorqueCommand out;
  if (status() != SessionStatus::kRunning) {  // nothing to run: end with the last torque
    out.tau = last_tau_;
    out.finished = true;
    return out;
  }
  std::uint32_t flags = 0;
  std::int64_t index = -1;
  if (!begun_) {
    begun_ = true;
    step_ = 0;
  } else {
    const int p = std::max(1, o.period_steps);
    if (p > 1) flags |= kMotionPeriodGap;
    step_ += p;
  }
  const double *target = nullptr;
  if (!ending_) {
    const std::int64_t k = consumed_.load(std::memory_order_relaxed);
    if (stop_.load(std::memory_order_acquire)) {
      ending_ = true, end_ = SessionStatus::kStopped;
    } else if (k < submitted_.load(std::memory_order_acquire)) {
      const size_t at = static_cast<size_t>(k % c_.max_commands);
      std::copy(targets_.begin() + width_ * at, targets_.begin() + width_ * (at + 1),
                last_target_.begin());
      consumed_.store(k + 1, std::memory_order_release);
      index = k;
      sent_ = true;
      target = last_target_.data();
    } else if (finish_.load(std::memory_order_acquire)) {
      ending_ = true, end_ = SessionStatus::kFinished;
    } else {
      ending_ = true, underrun_ = true, end_ = SessionStatus::kStopped;
    }
    if (ending_) law_.rest_target(o, sent_ ? last_target_.data() : nullptr, rest_.data());
  }
  if (ending_) {
    flags |= kMotionRest | (underrun_ ? kMotionUnderrun : 0u);
    target = rest_.data();
  }

  std::array<double, 7> task{};
  law_.torque(o, target, task.data());
  for (int j = 0; j < 7; ++j) out.tau[j] = c_.add_coriolis ? task[j] + o.coriolis[j] : task[j];
  if (!finite(out.tau.data(), 7)) {
    out.tau = last_tau_;  // libfranka rejects a non-finite torque, even a last one
    out.finished = true;
    rt_reason_.store("the law's torque is not finite", std::memory_order_release);
    status_.store(SessionStatus::kFault, std::memory_order_release);
  } else if (ending_) {
    bool rest = true;
    for (int j = 0; j < 7; ++j) rest = rest && std::abs(o.dq[j]) <= c_.rest_velocity;
    if (rest) {
      out.finished = true;
      status_.store(end_, std::memory_order_release);
    } else if (stop_periods_++ >= c_.max_stop_periods) {
      out.finished = true;
      rt_reason_.store("the stop did not reach rest", std::memory_order_release);
      status_.store(SessionStatus::kFault, std::memory_order_release);
    }
  }
  last_tau_ = out.tau;
  if (out.finished) flags |= kMotionTraceLast;

  const std::int64_t w = written_.load(std::memory_order_relaxed);
  if (w - read_.load(std::memory_order_acquire) < c_.trace_steps) {
    TorqueTraceRow &r = trace_[w % c_.trace_steps];
    r.time = o.time;
    r.step = step_;
    r.index = index;
    r.period_steps = o.period_steps;
    r.flags = flags;
    std::copy(target, target + width_, r.target.begin());
    r.tau_task = task, r.tau = out.tau;
    r.q = o.q, r.dq = o.dq, r.coriolis = o.coriolis;
    r.tau_J = o.tau_J, r.tau_J_d = o.tau_J_d, r.tau_ext = o.tau_ext;
    r.O_T_EE = o.O_T_EE, r.wrench_ext = o.wrench_ext;
    r.robot_mode = o.robot_mode;
    r.joint_collision = o.joint_collision, r.cartesian_collision = o.cartesian_collision;
    r.success_rate = o.success_rate;
    written_.store(w + 1, std::memory_order_release);
  } else {
    dropped_.fetch_add(1, std::memory_order_relaxed);
  }
  return out;
}

SessionStatus run_torque_session(TorqueSession &session, TorqueOps &robot) {
  TorqueObservation o;
  try {
    o = robot.state();
  } catch (const std::runtime_error &e) {
    session.fail(SessionStatus::kFault, e.what());
    return session.status();
  }
  if (session.start(o) != SessionStatus::kRunning) return session.status();
  try {
    robot.set_collision_behavior(session.config());
    robot.set_ee(session.config());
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

SessionStatus run_simulated(TorqueSession &session, TorqueControl &control, mjData *d,
                            int stop_at, std::vector<TorqueStep> *trace) {
  const TorqueSessionConfig &c = session.config();
  if (c.torque.limit_rate != control.config().limit_rate ||
      c.torque.cutoff_frequency != control.config().cutoff_frequency)
    throw std::invalid_argument("the session and the control differ in filter or limiter");
  const PandaModel &p = control.panda();
  // As CartesianImpedance: F_T_EE = F_T_NE NE_T_EE, then the kinematics from it.
  const std::array<double, 16> F_T_EE =
      pk::to_array(pk::from_array(c.F_T_NE) * pk::from_array(c.NE_T_EE));
  auto observe = [&](std::int64_t k) {
    TorqueObservation o;
    o.time = d->time;
    o.period_steps = k == 0 ? 0 : 1;
    for (int j = 0; j < 7; ++j) {
      o.q[j] = d->qpos[p.qadr[j]];
      o.dq[j] = d->qvel[p.dadr[j]];
    }
    pk::Pose pose;
    const Eigen::Matrix<double, 6, 7> J = pk::jacobian(o.q, pk::from_array(F_T_EE), &pose);
    o.O_T_EE = pk::to_array(pose);
    Eigen::Map<Eigen::Matrix<double, 6, 7>>(o.O_J_EE.data()) = J;
    o.coriolis = control.coriolis(d);
    o.F_T_NE = c.F_T_NE, o.NE_T_EE = c.NE_T_EE;
    return o;
  };
  mj_forward(p.model(), d);
  if (session.start(observe(0)) != SessionStatus::kRunning) return session.status();
  control.start(d);
  for (std::int64_t k = 0;; ++k) {
    if (k == stop_at) session.stop();
    TorqueObservation o = observe(k);
    o.tau_J_d = control.tau_J_d();
    if (k > 0) {
      const TorqueStep &last = control.last();
      o.tau_J = last.applied;
      std::copy(last.load.begin(), last.load.begin() + 7, o.tau_ext.begin());
      std::copy(last.load.begin() + 7, last.load.end(), o.wrench_ext.begin());
    }
    const TorqueCommand cmd = session.step(o);
    control.step(d, cmd.tau.data());
    if (trace) trace->push_back(control.last());
    const MotionStatus m = control.status();
    if (m == MotionStatus::kFault || m == MotionStatus::kReflex) {
      session.fail(m == MotionStatus::kReflex ? SessionStatus::kReflex : SessionStatus::kFault,
                   control.reason());
      break;
    }
    if (cmd.finished) break;
  }
  return session.status();
}

}  // namespace mj_franka
