// The Cartesian motion session (cartesian_session.hpp).
#include "mj_franka/cartesian_session.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "cartesian_stop.hpp"
#include "config_checks.hpp"
#include "franka_rate.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

namespace cs = cartesian_stop;
namespace fr = franka_rate;
namespace pk = panda_kinematics;

namespace {

bool finite(const double *v, int n) {
  for (int k = 0; k < n; ++k)
    if (!std::isfinite(v[k])) return false;
  return true;
}

}  // namespace

CartesianSession::CartesianSession(const CartesianSessionConfig &config)
    : c_(detail::checked(config)) {
  if (c_.max_commands < 1 || c_.trace_steps < 1)
    throw std::invalid_argument("max_commands and trace_steps must be positive");
  if (c_.motion.controller != InternalController::kJointImpedance)
    throw std::invalid_argument("a Cartesian impedance controller is not supported");
  if (c_.motion.external_torque)
    throw std::invalid_argument("an external torque is not supported");
  if (!fr::is_homogeneous(c_.motion.F_T_NE) || !fr::is_homogeneous(c_.motion.NE_T_EE))
    throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
  commands_.assign(static_cast<size_t>(c_.max_commands) * 16, 0.0);
  elbows_.assign(static_cast<size_t>(c_.max_commands) * 2, 0.0);
  trace_.resize(static_cast<size_t>(c_.trace_steps));
}

bool CartesianSession::submit(const double *commands, const double *elbows, int n) {
  const bool pose = c_.motion.type == CartesianType::kPose;
  const int width = pose ? 16 : 6;
  if ((elbows != nullptr) != c_.elbow)
    throw std::invalid_argument(c_.elbow ? "this session's commands carry elbows"
                                         : "this session's commands carry no elbows");
  const std::int64_t s = submitted_.load(std::memory_order_relaxed);
  if (n < 0 || s + n - consumed_.load(std::memory_order_acquire) > c_.max_commands) return false;
  if (!finite(commands, width * n)) throw std::invalid_argument("a command is not finite");
  if (pose) {
    for (int k = 0; k < n; ++k) {
      std::array<double, 16> t;
      std::copy(commands + 16 * k, commands + 16 * k + 16, t.begin());
      if (!fr::is_homogeneous(t))
        throw std::invalid_argument("command " + std::to_string(k) +
                                    " is not a homogeneous transform (column-major)");
    }
  }
  if (elbows) {
    if (!finite(elbows, 2 * n)) throw std::invalid_argument("an elbow is not finite");
    for (int k = 0; k < n; ++k)
      if (!(elbows[2 * k + 1] == 1.0 || elbows[2 * k + 1] == -1.0))
        throw std::invalid_argument("an elbow's sign must be +1 or -1");
  }
  for (int k = 0; k < n; ++k) {
    const size_t at = static_cast<size_t>((s + k) % c_.max_commands);
    std::fill(commands_.begin() + 16 * at, commands_.begin() + 16 * at + 16, 0.0);
    std::copy(commands + width * k, commands + width * k + width, commands_.begin() + 16 * at);
    if (elbows) std::copy(elbows + 2 * k, elbows + 2 * k + 2, elbows_.begin() + 2 * at);
  }
  submitted_.store(s + n, std::memory_order_release);
  return true;
}

SessionStatus CartesianSession::start(const CartesianObservation &o) {
  if (status() != SessionStatus::kIdle) throw std::logic_error("a session starts once");
  auto refuse = [this](std::string why) {
    reason_ = std::move(why);
    status_.store(SessionStatus::kRefused, std::memory_order_release);
    return status();
  };
  if (submitted_.load(std::memory_order_acquire) == 0) return refuse("no command queued");
  if (!finite(o.q.data(), 7) || !finite(o.dq.data(), 7) || !finite(o.O_T_EE.data(), 16) ||
      !finite(o.NE_T_EE.data(), 16) || !finite(o.F_T_NE.data(), 16))
    return refuse("the robot's measured state is not finite");
  const double frame = frame_difference(o.F_T_NE, c_.motion.F_T_NE);
  if (!(frame <= kFrameTolerance))
    return refuse("the robot's F_T_NE (set in Desk) differs from the session's by " +
                  std::to_string(frame));
  if (c_.motion.type == CartesianType::kPose) {
    // The measured end effector under the session's NE_T_EE, which setEE installs after start.
    const pk::Pose ee = pk::from_array(o.O_T_EE) * pk::from_array(o.NE_T_EE).inverse() *
                        pk::from_array(c_.motion.NE_T_EE);
    std::array<double, 16> first;
    std::copy(commands_.begin(), commands_.begin() + 16, first.begin());
    const pk::Pose want = pk::from_array(first);
    const double dp = (want.translation() - ee.translation()).norm();
    const double dr = Eigen::AngleAxisd(want.rotation() * ee.rotation().transpose()).angle();
    if (!(dp <= c_.alignment_translation && dr <= c_.alignment_rotation))
      return refuse("the first command is " + std::to_string(dp) + " m and " +
                    std::to_string(dr) +
                    " rad from the measured end effector pose (tolerances " +
                    std::to_string(c_.alignment_translation) + " m, " +
                    std::to_string(c_.alignment_rotation) + " rad)");
  }
  status_.store(SessionStatus::kRunning, std::memory_order_release);
  return status();
}

void CartesianSession::fail(SessionStatus status, const std::string &reason) {
  if (status != SessionStatus::kReflex && status != SessionStatus::kFault)
    throw std::invalid_argument("fail takes kReflex or kFault");
  const SessionStatus now = this->status();
  if (now == SessionStatus::kReflex || now == SessionStatus::kFault) return;  // the first stands
  reason_ = reason;
  rt_reason_.store(nullptr, std::memory_order_release);
  status_.store(status, std::memory_order_release);
}

std::string CartesianSession::reason() const {
  const char *rt = rt_reason_.load(std::memory_order_acquire);
  return rt ? std::string(rt) : reason_;
}

int CartesianSession::drain(CartesianTraceRow *out, int max) {
  const std::int64_t r = read_.load(std::memory_order_relaxed);
  const std::int64_t w = written_.load(std::memory_order_acquire);
  const int n = static_cast<int>(std::min<std::int64_t>(w - r, max));
  for (int k = 0; k < n; ++k) out[k] = trace_[(r + k) % c_.trace_steps];
  read_.store(r + n, std::memory_order_release);
  return n;
}

CartesianCommand CartesianSession::step(const CartesianObservation &o) {
  const bool pose = c_.motion.type == CartesianType::kPose;
  CartesianCommand out;
  std::uint32_t flags = 0;
  std::int64_t index = -1;
  if (status() != SessionStatus::kRunning) {  // nothing to run: hold and end
    if (pose) out.values = o.O_T_EE_c;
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
  if (!ending_) {
    const std::int64_t k = consumed_.load(std::memory_order_relaxed);
    if (stop_.load(std::memory_order_acquire)) {
      ending_ = true, end_ = SessionStatus::kStopped;
    } else if (k < submitted_.load(std::memory_order_acquire)) {
      const size_t at = static_cast<size_t>(k % c_.max_commands);
      std::copy(commands_.begin() + 16 * at, commands_.begin() + 16 * at + 16,
                out.values.begin());
      if (c_.elbow) {
        out.has_elbow = true;
        std::copy(elbows_.begin() + 2 * at, elbows_.begin() + 2 * at + 2, out.elbow.begin());
      }
      consumed_.store(k + 1, std::memory_order_release);
      index = k;
      sent_ = true;
      last_command_ = out.values;
      last_elbow_ = out.elbow;
    } else if (finish_.load(std::memory_order_acquire)) {
      ending_ = true, end_ = SessionStatus::kFinished;
    } else {
      ending_ = true, underrun_ = true, end_ = SessionStatus::kStopped;
    }
    if (ending_) {
      // CartesianMotion::stop()'s ramp, from what the motion last commanded: before any queued
      // command, the robot's desired pose (or no twist) and elbow, as the motion starts.
      if (!sent_) {
        last_command_.fill(0.0);
        if (pose) last_command_ = o.O_T_EE_c;
      }
      const double elbow = c_.elbow && sent_ ? last_elbow_[0] : o.elbow_c[0];
      cs::Ramp r;
      cs::begin(r, pose, o.O_dP_EE_c, last_command_, o.delbow_c, elbow,
                c_.motion.stop_deceleration);
      ramp_periods_ = r.periods, ramp_length_ = r.length, ramp_twist_ = r.twist;
      ramp_delbow_ = r.delbow, ramp_elbow_ = r.elbow, ramp_pose_ = r.pose;
    }
  }
  if (ending_) {
    flags |= kMotionRest | (underrun_ ? kMotionUnderrun : 0u);
    cs::Ramp r{ramp_periods_, ramp_length_, ramp_twist_, ramp_delbow_, ramp_elbow_, ramp_pose_};
    double e;
    cs::next(r, pose, out.values, e);
    ramp_periods_ = r.periods, ramp_elbow_ = r.elbow, ramp_pose_ = r.pose;
    out.has_elbow = true;
    out.elbow = {e, o.elbow_c[1]};
    if (cs::at_rest(o.O_dP_EE_c, o.delbow_c, o.dq_d, c_.motion.rest_velocity)) {
      out.finished = true;
      status_.store(end_, std::memory_order_release);
    } else if (ramp_periods_ > ramp_length_ + c_.motion.max_stop_periods) {
      out.finished = true;
      rt_reason_.store("the stop did not reach rest", std::memory_order_release);
      status_.store(SessionStatus::kFault, std::memory_order_release);
    }
  }
  if (out.finished) flags |= kMotionTraceLast;

  const std::int64_t w = written_.load(std::memory_order_relaxed);
  if (w - read_.load(std::memory_order_acquire) < c_.trace_steps) {
    CartesianTraceRow &r = trace_[w % c_.trace_steps];
    r.time = o.time;
    r.step = step_;
    r.index = index;
    r.period_steps = o.period_steps;
    r.flags = flags;
    r.values = out.values, r.elbow = out.elbow, r.has_elbow = out.has_elbow;
    r.q = o.q, r.dq = o.dq, r.q_d = o.q_d, r.dq_d = o.dq_d;
    r.tau_J = o.tau_J, r.tau_ext = o.tau_ext;
    r.O_T_EE = o.O_T_EE, r.O_T_EE_c = o.O_T_EE_c, r.O_dP_EE_c = o.O_dP_EE_c;
    r.wrench_ext = o.wrench_ext;
    r.elbow_c = o.elbow_c, r.delbow_c = o.delbow_c;
    r.robot_mode = o.robot_mode;
    r.joint_collision = o.joint_collision, r.cartesian_collision = o.cartesian_collision;
    r.success_rate = o.success_rate;
    written_.store(w + 1, std::memory_order_release);
  } else {
    dropped_.fetch_add(1, std::memory_order_relaxed);
  }
  return out;
}

SessionStatus run_cartesian_session(CartesianSession &session, CartesianOps &robot) {
  CartesianObservation o;
  try {
    o = robot.state();
  } catch (const std::runtime_error &e) {
    session.fail(SessionStatus::kFault, e.what());
    return session.status();
  }
  if (session.start(o) != SessionStatus::kRunning) return session.status();
  try {
    robot.set_collision_behavior(session.config());
    robot.set_joint_impedance(session.config());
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

SessionStatus run_simulated(CartesianSession &session, CartesianMotion &motion, mjData *d,
                            int stop_at, std::vector<CartesianPeriod> *trace) {
  const CartesianConfig &sc = session.config().motion, &mc = motion.config();
  if (sc.type != mc.type || sc.F_T_NE != mc.F_T_NE || sc.NE_T_EE != mc.NE_T_EE)
    throw std::invalid_argument("the session and the motion differ in type or end effector");
  const PandaModel &p = motion.panda();
  auto observe = [&](std::int64_t k) {
    CartesianObservation o;
    o.time = d->time;
    o.period_steps = k == 0 ? 0 : 1;
    for (int j = 0; j < 7; ++j) {
      o.q[j] = d->qpos[p.qadr[j]];
      o.dq[j] = d->qvel[p.dadr[j]];
    }
    o.O_T_EE = motion.forward(o.q);
    o.elbow = {o.q[2], pk::elbow_sign(o.q[3])};
    o.F_T_NE = mc.F_T_NE, o.NE_T_EE = mc.NE_T_EE;
    return o;
  };
  {  // the robot as the motion would start: at rest at the measured joints
    CartesianObservation o = observe(0);
    o.q_d = o.q;
    o.O_T_EE_c = o.O_T_EE;
    o.elbow_c = o.elbow;
    if (session.start(o) != SessionStatus::kRunning) return session.status();
  }
  motion.start(d);
  for (std::int64_t k = 0;; ++k) {
    if (k == stop_at) session.stop();
    CartesianObservation o = observe(k);
    o.q_d = motion.q_d(), o.dq_d = motion.dq_d();
    o.O_T_EE_c = motion.O_T_EE_c(), o.O_dP_EE_c = motion.O_dP_EE_c();
    o.O_ddP_EE_c = motion.O_ddP_EE_c();
    o.elbow_c = motion.elbow_c(), o.delbow_c = motion.delbow_c();
    if (k > 0) o.tau_J = motion.last().tau;
    const CartesianCommand cmd = session.step(o);
    motion.step(d, cmd.values.data(), cmd.has_elbow ? cmd.elbow.data() : nullptr, cmd.finished);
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
