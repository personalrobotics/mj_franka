// The code FrankaRobot runs on a robot each control period (src/franka_adapters.hpp), against
// libfranka 0.9.2's own types, without a robot (docs/hardware.md, issue #50).
//
//   franka_adapters [<panda.xml>]
//
// Declared before running:
//   agreement  per case, a Cartesian session runs twice from the same state on the packaged
//              Panda with a translated and rotated tool: once by run_simulated, once with every
//              period's state written into a franka::RobotState, read back by
//              observe_cartesian, and every command built into a franka::CartesianPose or
//              franka::CartesianVelocities, whose O_T_EE / O_dP_EE, elbow (hasElbow) and
//              motion_finished are what the simulated robot is given. Every period of the
//              motion and every row of the session's trace must be equal bitwise (time within
//              1e-9 s: libfranka counts it in whole milliseconds). Every pose sent passes
//              libfranka's isHomogeneousTransformation and every elbow its isValidElbow. Cases:
//              pose with a commanded elbow sweep, stopped; pose without an elbow, stopped (the
//              stop adds one); velocity, finished; velocity, stopped.
//   start      through observe_cartesian: refused for the robot's F_T_NE 1e-6 off the session's
//              and for a NaN joint; accepted when the robot still has another NE_T_EE (setEE
//              comes after start) and the first pose is the end effector under the session's.
//   order      run_cartesian_session on a fake robot: reads the state, starts, then sets the
//              collision behavior, the joint impedance and the end effector, then controls; a
//              refused start sets nothing; an error in setup or control ends the session with
//              its message, as reflex only when the robot reports a reflex.
//   torque     (issue #49) per case, a TorqueSession runs twice from the same state on the packaged
//              Panda with the tool: once by run_simulated, once with every period's state written
//              into a franka::RobotState (O_T_EE, tau_J_d, tau_J, the external load; F_T_EE as
//              libfranka reports it) and read back by observe_torque, with franka::Model stood in
//              for by the robot model's kinematics (zeroJacobian(kEndEffector) at the state's
//              F_T_EE) and the simulation's Coriolis, and every command built into a
//              franka::Torques, whose tau_J and motion_finished are what the simulated robot is
//              given. Every period and trace row bitwise equal (time within 1e-9 s). Cases:
//              Cartesian impedance to a moving target, finished; the same, stopped at 700;
//              a law whose torque turns NaN at period 50 (fault, its last torque finite).
//              The adapter and step() make no C++ allocation in any period.
//              Start through observe_torque as for the Cartesian session, and a submit of the
//              wrong width refused; run_torque_session's order: state, collision behavior,
//              end effector, control.
// Exits 1 at the first failure, naming the case, period and field.
#include <franka/control_tools.h>
#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/robot_state.h>

#include <Eigen/Dense>
#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/cartesian_session.hpp>
#include <mj_franka/torque_session.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <new>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "franka_adapters.hpp"
#include "panda_kinematics.hpp"

// C++ allocations, counted while `counting` (the torque path's real-time periods).
namespace {
std::atomic<long> news{0};
std::atomic<bool> counting{false};
}  // namespace
void *operator new(size_t n) {
  if (counting) ++news;
  if (void *p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void *operator new[](size_t n) { return operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }
void operator delete[](void *p, size_t) noexcept { std::free(p); }

#ifndef MJF_PANDA_XML
#define MJF_PANDA_XML ""
#endif

using namespace mj_franka;
namespace fa = mj_franka::franka_adapters;
using T16 = std::array<double, 16>;

namespace {

[[noreturn]] void fail(const std::string &why) {
  std::fprintf(stderr, "FAIL %s\n", why.c_str());
  std::exit(1);
}

T16 to_array(const Eigen::Matrix4d &m) {
  T16 out;
  Eigen::Map<Eigen::Matrix4d>(out.data()) = m;
  return out;
}
Eigen::Matrix4d to_matrix(const T16 &t) { return Eigen::Matrix4d::Map(t.data()); }

// examples/cartesian_motion.py's tool: 30 degrees about (1, 1, 1), then (2, -3, 5) cm.
T16 tool() {
  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  t.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(std::numbers::pi / 6, Eigen::Vector3d(1, 1, 1).normalized()).matrix();
  t.topRightCorner<3, 1>() << 0.02, -0.03, 0.05;
  return to_array(t);
}

double profile(int k, int move) {
  const double s = std::sin(std::numbers::pi / 2 * std::min(k, move) / move);
  return s * s;
}

// Poses: from t0, the end effector shifted and turned about an axis along profile(), then held.
std::vector<double> pose_commands(const T16 &t0, int n = 2500, int move = 1500) {
  const Eigen::Matrix4d m0 = to_matrix(t0);
  const Eigen::Vector3d shift(0.10, -0.08, -0.12), axis = Eigen::Vector3d(0.3, -1, 0.5).normalized();
  std::vector<double> out;
  for (int k = 1; k <= n; ++k) {
    const double s = profile(k, move);
    Eigen::Matrix4d m = m0;
    m.topRightCorner<3, 1>() += s * shift;
    m.topLeftCorner<3, 3>() = Eigen::AngleAxisd(0.5 * s, axis).matrix() * m0.topLeftCorner<3, 3>();
    const T16 a = to_array(m);
    out.insert(out.end(), a.begin(), a.end());
  }
  return out;
}

// Twists: (0.15, -0.10, 0.10, 0.30, -0.40, 0.50) sin^2(pi t) over 1 s, then zero for 1 s.
std::vector<double> twist_commands() {
  const double v[6] = {0.15, -0.10, 0.10, 0.30, -0.40, 0.50};
  std::vector<double> out;
  for (int k = 1; k <= 2000; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (double x : v) out.push_back(s * s * x);
  }
  return out;
}

struct World {
  mjModel *m;
  mjData *d;
  PandaModel panda;
  int home;
  void reset() {
    mj_resetDataKeyframe(m, d, home);
    mj_forward(m, d);
  }
};

// The robot's state as libfranka would report it, from d and the motion's desired state.
franka::RobotState robot_state(const World &w, const CartesianMotion &motion, bool started,
                               const T16 &ne_t_ee) {
  franka::RobotState s;
  for (int j = 0; j < 7; ++j) {
    s.q[j] = w.d->qpos[w.panda.qadr[j]];
    s.dq[j] = w.d->qvel[w.panda.dadr[j]];
  }
  s.time = franka::Duration(static_cast<uint64_t>(std::llround(w.d->time * 1000)));
  s.F_T_NE = motion.config().F_T_NE;
  s.NE_T_EE = ne_t_ee;
  // The measured pose under the robot's own NE_T_EE: forward(q) = O_T_F F_T_NE NE_T_EE(session).
  s.O_T_EE = motion.forward(s.q);
  if (ne_t_ee != motion.config().NE_T_EE)
    s.O_T_EE = to_array(to_matrix(s.O_T_EE) * to_matrix(motion.config().NE_T_EE).inverse() *
                        to_matrix(ne_t_ee));
  s.elbow = {s.q[2], s.q[3] > -0.467002423653011 ? 1.0 : -1.0};
  if (started) {
    s.q_d = motion.q_d(), s.dq_d = motion.dq_d();
    s.O_T_EE_c = motion.O_T_EE_c(), s.O_dP_EE_c = motion.O_dP_EE_c();
    s.O_ddP_EE_c = motion.O_ddP_EE_c();
    s.elbow_c = motion.elbow_c();
    s.delbow_c = {motion.delbow_c(), 0.0};
    s.tau_J = motion.last().tau;
  } else {
    s.q_d = s.q;
    s.O_T_EE_c = s.O_T_EE;
    s.elbow_c = s.elbow;
  }
  return s;
}

struct Run {
  SessionStatus status;
  std::string reason;
  std::vector<CartesianPeriod> periods;
  std::vector<CartesianTraceRow> rows;
};

std::vector<CartesianTraceRow> drain(CartesianSession &s) {
  std::vector<CartesianTraceRow> rows(1 << 14);
  rows.resize(s.drain(rows.data(), static_cast<int>(rows.size())));
  return rows;
}

struct Case {
  std::string name;
  CartesianConfig motion;
  std::vector<double> commands, elbows;
  int stop_at = -1;
};

CartesianSessionConfig session_config(const Case &c) {
  CartesianSessionConfig sc;
  sc.motion = c.motion;
  sc.elbow = !c.elbows.empty();
  return sc;
}

int count(const Case &c) {
  return static_cast<int>(c.commands.size()) / (c.motion.type == CartesianType::kPose ? 16 : 6);
}

Run by_run_simulated(World &w, const Case &c) {
  w.reset();
  CartesianSession s(session_config(c));
  if (!s.submit(c.commands.data(), c.elbows.empty() ? nullptr : c.elbows.data(), count(c)))
    fail(c.name + ": the queue refused the commands");
  s.finish();
  CartesianMotion motion(w.panda, c.motion);
  Run r;
  r.status = run_simulated(s, motion, w.d, c.stop_at, &r.periods);
  r.reason = s.reason();
  r.rows = drain(s);
  return r;
}

Run by_libfranka_types(World &w, const Case &c) {
  w.reset();
  CartesianSession s(session_config(c));
  if (!s.submit(c.commands.data(), c.elbows.empty() ? nullptr : c.elbows.data(), count(c)))
    fail(c.name + ": the queue refused the commands");
  s.finish();
  CartesianMotion motion(w.panda, c.motion);
  const bool pose = c.motion.type == CartesianType::kPose;
  Run r;
  if (s.start(fa::observe_cartesian(robot_state(w, motion, false, c.motion.NE_T_EE),
                                    franka::Duration(0))) != SessionStatus::kRunning)
    fail(c.name + ": refused: " + s.reason());
  motion.start(w.d);
  for (int k = 0;; ++k) {
    if (k == c.stop_at) s.stop();
    const franka::RobotState state = robot_state(w, motion, true, c.motion.NE_T_EE);
    const CartesianCommand cmd =
        s.step(fa::observe_cartesian(state, franka::Duration(k == 0 ? 0 : 1)));
    T16 values{};
    std::array<double, 2> elbow{};
    bool has_elbow, finished;
    if (pose) {
      const franka::CartesianPose out = fa::cartesian_pose(cmd);
      if (!franka::isHomogeneousTransformation(out.O_T_EE))
        fail(c.name + ": period " + std::to_string(k) + " sends a pose libfranka rejects");
      values = out.O_T_EE, elbow = out.elbow, has_elbow = out.hasElbow();
      finished = out.motion_finished;
    } else {
      const franka::CartesianVelocities out = fa::cartesian_velocities(cmd);
      std::copy(out.O_dP_EE.begin(), out.O_dP_EE.end(), values.begin());
      elbow = out.elbow, has_elbow = out.hasElbow(), finished = out.motion_finished;
    }
    if (has_elbow != cmd.has_elbow || finished != cmd.finished)
      fail(c.name + ": period " + std::to_string(k) + " loses the elbow or the finish");
    if (has_elbow && !franka::isValidElbow(elbow))
      fail(c.name + ": period " + std::to_string(k) + " sends an elbow libfranka rejects");
    motion.step(w.d, values.data(), has_elbow ? elbow.data() : nullptr, finished);
    r.periods.push_back(motion.last());
    const MotionStatus m = motion.status();
    if (m == MotionStatus::kFault || m == MotionStatus::kReflex) {
      s.fail(m == MotionStatus::kReflex ? SessionStatus::kReflex : SessionStatus::kFault,
             motion.reason());
      break;
    }
    if (finished) break;
  }
  r.status = s.status();
  r.reason = s.reason();
  r.rows = drain(s);
  return r;
}

template <class A>
bool same(const A &a, const A &b) {
  return std::equal(std::begin(a), std::end(a), std::begin(b));
}

void compare(const std::string &name, const Run &a, const Run &b) {
  if (a.status != b.status || a.reason != b.reason)
    fail(name + ": status " + to_string(a.status) + " (" + a.reason + ") vs " +
         to_string(b.status) + " (" + b.reason + ")");
  if (a.periods.size() != b.periods.size() || a.rows.size() != b.rows.size())
    fail(name + ": " + std::to_string(a.periods.size()) + " vs " +
         std::to_string(b.periods.size()) + " periods");
  for (size_t k = 0; k < a.periods.size(); ++k) {
    const CartesianPeriod &x = a.periods[k], &y = b.periods[k];
    const std::vector<std::pair<const char *, bool>> fields{
        {"command", same(x.command, y.command)},
        {"published", same(x.published, y.published)},
        {"elbow", x.elbow == y.elbow},
        {"elbow_command", same(x.elbow_command, y.elbow_command)},
        {"elbow_published", same(x.elbow_published, y.elbow_published)},
        {"O_T_EE_c", same(x.O_T_EE_c, y.O_T_EE_c)},
        {"O_dP_EE_c", same(x.O_dP_EE_c, y.O_dP_EE_c)},
        {"q_d", same(x.q_d, y.q_d)},
        {"q", same(x.q, y.q)},
        {"dq", same(x.dq, y.dq)},
        {"tau", same(x.tau, y.tau)},
        {"status", x.status == y.status}};
    for (const auto &[field, ok] : fields)
      if (!ok) fail(name + ": motion period " + std::to_string(k) + " differs in " + field);
  }
  for (size_t k = 0; k < a.rows.size(); ++k) {
    const CartesianTraceRow &x = a.rows[k], &y = b.rows[k];
    const std::vector<std::pair<const char *, bool>> fields{
        {"time", std::abs(x.time - y.time) <= 1e-9},
        {"step", x.step == y.step},
        {"index", x.index == y.index},
        {"period_steps", x.period_steps == y.period_steps},
        {"flags", x.flags == y.flags},
        {"values", same(x.values, y.values)},
        {"elbow", same(x.elbow, y.elbow) && x.has_elbow == y.has_elbow},
        {"q", same(x.q, y.q)},
        {"dq", same(x.dq, y.dq)},
        {"q_d", same(x.q_d, y.q_d)},
        {"dq_d", same(x.dq_d, y.dq_d)},
        {"tau_J", same(x.tau_J, y.tau_J)},
        {"O_T_EE", same(x.O_T_EE, y.O_T_EE)},
        {"O_T_EE_c", same(x.O_T_EE_c, y.O_T_EE_c)},
        {"O_dP_EE_c", same(x.O_dP_EE_c, y.O_dP_EE_c)},
        {"elbow_c", same(x.elbow_c, y.elbow_c)},
        {"delbow_c", x.delbow_c == y.delbow_c}};
    for (const auto &[field, ok] : fields)
      if (!ok) fail(name + ": session row " + std::to_string(k) + " differs in " + field);
  }
}

// A robot that records which operations ran, scripted to throw in one of them.
struct FakeRobot final : CartesianOps {
  CartesianObservation observation;
  std::string throw_in;
  bool reflex = false;
  std::vector<std::string> calls;
  std::function<void(CartesianSession &)> loop;
  void maybe_throw(const char *op) {
    calls.push_back(op);
    if (throw_in == op) throw std::runtime_error(std::string("robot error in ") + op);
  }
  CartesianObservation state() override {
    maybe_throw("state");
    return observation;
  }
  void set_collision_behavior(const CartesianSessionConfig &) override { maybe_throw("collision"); }
  void set_joint_impedance(const CartesianSessionConfig &) override { maybe_throw("impedance"); }
  void set_ee(const CartesianSessionConfig &) override { maybe_throw("ee"); }
  void control(CartesianSession &s) override {
    maybe_throw("control");
    if (loop) loop(s);
  }
  bool reflex_stopped() override { return reflex; }
};

std::string joined(const std::vector<std::string> &v) {
  std::string out;
  for (const std::string &s : v) out += (out.empty() ? "" : ",") + s;
  return out;
}


// ---- torque laws (#49) -----------------------------------------------------------------------

namespace pk = mj_franka::panda_kinematics;

// franka::Model's two methods the adapter calls: the zero Jacobian at the state's F_T_EE (as
// libfranka's model computes it) from the robot model's kinematics, and the simulation's Coriolis.
struct FakeModel {
  const TorqueControl *control;
  const mjData *d;
  std::array<double, 42> zeroJacobian(franka::Frame frame, const franka::RobotState &s) const {
    std::array<double, 42> out{};
    if (frame != franka::Frame::kEndEffector) return out;
    Eigen::Map<Eigen::Matrix<double, 6, 7>>(out.data()) = pk::jacobian(s.q, pk::from_array(s.F_T_EE));
    return out;
  }
  std::array<double, 7> coriolis(const franka::RobotState &) const { return control->coriolis(d); }
};

// The robot's state as libfranka would report it in a torque control, from d and the control.
franka::RobotState torque_state(const World &w, const TorqueControl &control, int k,
                                const TorqueSessionConfig &c, const T16 &ne_t_ee) {
  franka::RobotState s;
  for (int j = 0; j < 7; ++j) {
    s.q[j] = w.d->qpos[w.panda.qadr[j]];
    s.dq[j] = w.d->qvel[w.panda.dadr[j]];
  }
  s.time = franka::Duration(static_cast<uint64_t>(std::llround(w.d->time * 1000)));
  s.F_T_NE = c.F_T_NE;
  s.NE_T_EE = ne_t_ee;
  s.F_T_EE = pk::to_array(pk::from_array(s.F_T_NE) * pk::from_array(s.NE_T_EE));
  s.O_T_EE = pk::to_array(pk::forward(s.q, pk::from_array(s.F_T_EE)));
  s.tau_J_d = control.tau_J_d();
  if (k > 0) {
    const TorqueStep &last = control.last();
    s.tau_J = last.applied;
    std::copy(last.load.begin(), last.load.begin() + 7, s.tau_ext_hat_filtered.begin());
    std::copy(last.load.begin() + 7, last.load.end(), s.O_F_ext_hat_K.begin());
  }
  return s;
}

// A law whose torque is zero, then NaN from period 50 on.
struct NanLaw final : TorqueLaw {
  int calls = 0;
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &, const double *, double *tau) noexcept override {
    for (int j = 0; j < 7; ++j) tau[j] = calls >= 50 ? std::nan("") : 0.0;
    ++calls;
  }
};

struct TorqueRun {
  SessionStatus status;
  std::string reason;
  std::vector<TorqueStep> periods;
  std::vector<TorqueTraceRow> rows;
  long allocations = 0;
};

struct TorqueCase {
  std::string name;
  std::function<std::unique_ptr<TorqueLaw>()> law;
  TorqueSessionConfig config;
  std::vector<double> targets;
  int stop_at = -1;
};

std::vector<TorqueTraceRow> drain(TorqueSession &s) {
  std::vector<TorqueTraceRow> rows(1 << 14);
  rows.resize(s.drain(rows.data(), static_cast<int>(rows.size())));
  return rows;
}

TorqueRun torque_by_run_simulated(World &w, const TorqueCase &c) {
  w.reset();
  const auto law = c.law();
  TorqueSession s(*law, c.config);
  const int width = law->target_width();
  s.submit(c.targets.data(), width, static_cast<int>(c.targets.size()) / width);
  s.finish();
  TorqueControl control(w.panda, c.config.torque);
  TorqueRun r;
  r.status = run_simulated(s, control, w.d, c.stop_at, &r.periods);
  r.reason = s.reason();
  r.rows = drain(s);
  return r;
}

TorqueRun torque_by_libfranka_types(World &w, const TorqueCase &c) {
  w.reset();
  const auto law = c.law();
  TorqueSession s(*law, c.config);
  const int width = law->target_width();
  s.submit(c.targets.data(), width, static_cast<int>(c.targets.size()) / width);
  s.finish();
  TorqueControl control(w.panda, c.config.torque);
  const FakeModel model{&control, w.d};
  TorqueRun r;
  r.periods.reserve(1 << 14);
  mj_forward(w.m, w.d);
  if (s.start(fa::observe_torque(torque_state(w, control, 0, c.config, c.config.NE_T_EE),
                                 franka::Duration(0), model)) != SessionStatus::kRunning)
    fail(c.name + ": refused: " + s.reason());
  control.start(w.d);
  for (int k = 0;; ++k) {
    if (k == c.stop_at) s.stop();
    const franka::RobotState state = torque_state(w, control, k, c.config, c.config.NE_T_EE);
    counting = true;
    const TorqueCommand cmd =
        s.step(fa::observe_torque(state, franka::Duration(k == 0 ? 0 : 1), model));
    const franka::Torques out = fa::torques(cmd);
    counting = false;
    if (out.tau_J != cmd.tau || out.motion_finished != cmd.finished)
      fail(c.name + ": period " + std::to_string(k) + " loses the torque or the finish");
    for (double t : out.tau_J)
      if (!std::isfinite(t)) fail(c.name + ": period " + std::to_string(k) + " sends a NaN");
    control.step(w.d, out.tau_J.data());
    r.periods.push_back(control.last());
    const MotionStatus m = control.status();
    if (m == MotionStatus::kFault || m == MotionStatus::kReflex) {
      s.fail(m == MotionStatus::kReflex ? SessionStatus::kReflex : SessionStatus::kFault,
             control.reason());
      break;
    }
    if (out.motion_finished) break;
  }
  r.allocations = news.exchange(0);
  r.status = s.status();
  r.reason = s.reason();
  r.rows = drain(s);
  return r;
}

// Bitwise, so that a NaN equals the same NaN.
template <size_t N>
bool same(const std::array<double, N> &a, const std::array<double, N> &b) {
  return std::memcmp(a.data(), b.data(), sizeof(double) * N) == 0;
}

void compare(const std::string &name, const TorqueRun &a, const TorqueRun &b) {
  if (a.status != b.status || a.reason != b.reason)
    fail(name + ": status " + to_string(a.status) + " (" + a.reason + ") vs " +
         to_string(b.status) + " (" + b.reason + ")");
  if (a.periods.size() != b.periods.size() || a.rows.size() != b.rows.size())
    fail(name + ": " + std::to_string(a.periods.size()) + " vs " +
         std::to_string(b.periods.size()) + " periods");
  for (size_t k = 0; k < a.periods.size(); ++k) {
    const TorqueStep &x = a.periods[k], &y = b.periods[k];
    const std::vector<std::pair<const char *, bool>> fields{
        {"requested", same(x.requested, y.requested)},
        {"published", same(x.published, y.published)},
        {"applied", same(x.applied, y.applied)},
        {"coriolis", same(x.coriolis, y.coriolis)},
        {"q", same(x.q, y.q)},
        {"dq", same(x.dq, y.dq)},
        {"load", same(x.load, y.load)},
        {"status", x.status == y.status}};
    for (const auto &[field, ok] : fields)
      if (!ok) fail(name + ": control period " + std::to_string(k) + " differs in " + field);
  }
  for (size_t k = 0; k < a.rows.size(); ++k) {
    const TorqueTraceRow &x = a.rows[k], &y = b.rows[k];
    const std::vector<std::pair<const char *, bool>> fields{
        {"time", std::abs(x.time - y.time) <= 1e-9},
        {"step", x.step == y.step},
        {"index", x.index == y.index},
        {"flags", x.flags == y.flags},
        {"target", same(x.target, y.target)},
        {"tau_task", same(x.tau_task, y.tau_task)},
        {"tau", same(x.tau, y.tau)},
        {"q", same(x.q, y.q)},
        {"dq", same(x.dq, y.dq)},
        {"coriolis", same(x.coriolis, y.coriolis)},
        {"tau_J", same(x.tau_J, y.tau_J)},
        {"tau_J_d", same(x.tau_J_d, y.tau_J_d)},
        {"tau_ext", same(x.tau_ext, y.tau_ext)},
        {"O_T_EE", same(x.O_T_EE, y.O_T_EE)},
        {"wrench_ext", same(x.wrench_ext, y.wrench_ext)}};
    for (const auto &[field, ok] : fields)
      if (!ok) fail(name + ": session row " + std::to_string(k) + " differs in " + field);
  }
}

struct FakeTorqueRobot final : TorqueOps {
  TorqueObservation observation;
  std::string throw_in;
  bool reflex = false;
  std::vector<std::string> calls;
  std::function<void(TorqueSession &)> loop;
  void maybe_throw(const char *op) {
    calls.push_back(op);
    if (throw_in == op) throw std::runtime_error(std::string("robot error in ") + op);
  }
  TorqueObservation state() override {
    maybe_throw("state");
    return observation;
  }
  void set_collision_behavior(const TorqueSessionConfig &) override { maybe_throw("collision"); }
  void set_ee(const TorqueSessionConfig &) override { maybe_throw("ee"); }
  void control(TorqueSession &s) override {
    maybe_throw("control");
    if (loop) loop(s);
  }
  bool reflex_stopped() override { return reflex; }
};

void torque_checks(World &w, const T16 &tool_ne_t_ee) {
  TorqueSessionConfig config;  // libfranka's defaults: 100 Hz filter, rate limiter
  config.NE_T_EE = tool_ne_t_ee;
  w.reset();
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = w.d->qpos[w.panda.qadr[j]];
  const T16 F_T_EE = pk::to_array(pk::from_array(config.F_T_NE) * pk::from_array(config.NE_T_EE));
  const T16 t0 = pk::to_array(pk::forward(q0, pk::from_array(F_T_EE)));
  const std::vector<double> poses = pose_commands(t0);
  auto impedance = [] { return std::make_unique<CartesianImpedanceLaw>(); };
  const std::vector<TorqueCase> cases{
      {"impedance, finished", impedance, config, poses, -1},
      {"impedance, stopped", impedance, config, poses, 700},
      {"NaN law, fault", [] { return std::make_unique<NanLaw>(); }, config,
       std::vector<double>(7 * 200, 0.0), -1}};
  const SessionStatus expected[] = {SessionStatus::kFinished, SessionStatus::kStopped,
                                    SessionStatus::kFault};
  for (size_t i = 0; i < cases.size(); ++i) {
    const TorqueCase &c = cases[i];
    const TorqueRun a = torque_by_run_simulated(w, c), b = torque_by_libfranka_types(w, c);
    compare(c.name, a, b);
    if (b.status != expected[i]) fail(c.name + ": " + to_string(b.status) + " (" + b.reason + ")");
    if (b.allocations != 0)
      fail(c.name + ": " + std::to_string(b.allocations) + " allocations in the periods");
    std::printf("torque    %-22s %5zu periods, %5zu rows, %s%s%s, no allocation\n",
                c.name.c_str(), b.periods.size(), b.rows.size(), to_string(b.status),
                b.reason.empty() ? "" : ": ", b.reason.c_str());
  }

  // Starting through observe_torque, and submit's checks.
  {
    w.reset();
    mj_forward(w.m, w.d);
    TorqueControl control(w.panda, config.torque);
    const FakeModel model{&control, w.d};
    CartesianImpedanceLaw law;
    auto try_start = [&](franka::RobotState state) {
      TorqueSession s(law, config);
      s.submit(poses.data(), 16, 2500);
      s.start(fa::observe_torque(state, franka::Duration(0), model));
      return std::make_pair(s.status(), s.reason());
    };
    franka::RobotState off = torque_state(w, control, 0, config, config.NE_T_EE);
    off.F_T_NE[12] += 1e-6;
    auto [st, why] = try_start(off);
    if (st != SessionStatus::kRefused || why.find("F_T_NE") == std::string::npos)
      fail("torque start: an F_T_NE 1e-6 off was not refused (" + why + ")");
    std::printf("torque    start, F_T_NE off by 1e-6: refused (%s)\n", why.c_str());
    franka::RobotState nan = torque_state(w, control, 0, config, config.NE_T_EE);
    nan.q[4] = std::nan("");
    std::tie(st, why) = try_start(nan);
    if (st != SessionStatus::kRefused) fail("torque start: a NaN joint was not refused");
    std::printf("torque    start, a NaN joint: refused (%s)\n", why.c_str());
    const T16 identity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::tie(st, why) = try_start(torque_state(w, control, 0, config, identity));
    if (st != SessionStatus::kRunning)
      fail("torque start: refused with the robot's NE_T_EE not yet set: " + why);
    std::printf("torque    start, the robot's NE_T_EE not yet the session's: started\n");
    TorqueSession s(law, config);
    bool threw = false;
    try {
      s.submit(poses.data(), 7, 10);
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    if (!threw) fail("torque submit: a 7-wide target for a 16-wide law was accepted");
    std::printf("torque    submit, 7-wide targets for a 16-wide law: rejected\n");
  }

  // run_torque_session's order, on a fake robot.
  {
    struct Want {
      const char *name, *throw_in;
      bool reflex;
      SessionStatus status;
      const char *calls;
    };
    const Want wants[] = {
        {"runs", "", false, SessionStatus::kFinished, "state,collision,ee,control"},
        {"state error", "state", false, SessionStatus::kFault, "state"},
        {"setup error", "ee", false, SessionStatus::kFault, "state,collision,ee"},
        {"control fault", "control", false, SessionStatus::kFault, "state,collision,ee,control"},
        {"control reflex", "control", true, SessionStatus::kReflex, "state,collision,ee,control"},
        {"refused", "", false, SessionStatus::kRefused, "state"}};
    for (const Want &want : wants) {
      w.reset();
      mj_forward(w.m, w.d);
      CartesianImpedanceLaw law;
      TorqueSession s(law, config);
      if (std::string(want.name) != "refused") s.submit(poses.data(), 16, 2500);
      s.finish();
      TorqueControl control(w.panda, config.torque);
      const FakeModel model{&control, w.d};
      FakeTorqueRobot robot;
      robot.observation = fa::observe_torque(torque_state(w, control, 0, config, config.NE_T_EE),
                                             franka::Duration(0), model);
      robot.throw_in = want.throw_in;
      robot.reflex = want.reflex;
      robot.loop = [&](TorqueSession &session) {
        control.start(w.d);
        for (int k = 0;; ++k) {
          const TorqueCommand cmd = session.step(fa::observe_torque(
              torque_state(w, control, k, config, config.NE_T_EE),
              franka::Duration(k == 0 ? 0 : 1), model));
          control.step(w.d, cmd.tau.data());
          if (cmd.finished) break;
        }
      };
      const SessionStatus got = run_torque_session(s, robot);
      const std::string calls = joined(robot.calls);
      if (got != want.status || calls != want.calls)
        fail(std::string("torque order: ") + want.name + ": " + to_string(got) + " (" +
             s.reason() + ") after " + calls);
      if (*want.throw_in && s.reason().find(want.throw_in) == std::string::npos)
        fail(std::string("torque order: ") + want.name + ": the robot's message is lost");
      std::printf("torque    order %-15s %-8s after %s\n", want.name, to_string(got),
                  calls.c_str());
    }
  }
}

}  // namespace

int main(int argc, char **argv) {
  const char *xml = argc > 1 ? argv[1] : MJF_PANDA_XML;
  char error[1000] = "";
  mjModel *m = mj_loadXML(xml, nullptr, error, sizeof error);
  if (!m) fail(error);
  World w{m, mj_makeData(m), PandaModel(m, PandaConfig::panda()), mj_name2id(m, mjOBJ_KEY, "home")};
  w.reset();

  CartesianConfig pose, velocity;
  pose.NE_T_EE = velocity.NE_T_EE = tool();
  velocity.type = CartesianType::kVelocity;
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = w.d->qpos[w.panda.qadr[j]];
  const T16 t0 = CartesianMotion(w.panda, pose).forward(q0);

  std::vector<double> held, sweep;
  for (int k = 1; k <= 2500; ++k) {
    held.insert(held.end(), t0.begin(), t0.end());
    const double s = k <= 2000 ? std::sin(std::numbers::pi * ((k - 1) % 1000 + 1) / 1000) : 0.0;
    sweep.push_back(q0[2] + (k <= 1000 ? 0.3 : -0.3) * s * s);
    sweep.push_back(-1.0);
  }
  const std::vector<Case> cases{
      {"pose, elbow sweep, stopped", pose, held, sweep, 1200},
      {"pose, no elbow, stopped", pose, pose_commands(t0), {}, 700},
      {"velocity, finished", velocity, twist_commands(), {}, -1},
      {"velocity, stopped", velocity, twist_commands(), {}, 500}};
  for (const Case &c : cases) {
    const Run a = by_run_simulated(w, c), b = by_libfranka_types(w, c);
    compare(c.name, a, b);
    int elbows = 0;
    for (const CartesianTraceRow &r : b.rows) elbows += r.has_elbow;
    std::printf("agreement %-28s %5zu periods, %5zu rows, %5d with an elbow, %s\n",
                c.name.c_str(), b.periods.size(), b.rows.size(), elbows, to_string(b.status));
  }

  // Starting through observe_cartesian.
  {
    w.reset();
    CartesianMotion motion(w.panda, pose);
    const std::vector<double> cmds = pose_commands(t0);
    auto try_start = [&](franka::RobotState state) {
      CartesianSession s(CartesianSessionConfig{pose});
      s.submit(cmds.data(), nullptr, 2500);
      s.start(fa::observe_cartesian(state, franka::Duration(0)));
      return std::make_pair(s.status(), s.reason());
    };
    franka::RobotState off = robot_state(w, motion, false, pose.NE_T_EE);
    off.F_T_NE[12] += 1e-6;
    auto [st, why] = try_start(off);
    if (st != SessionStatus::kRefused || why.find("F_T_NE") == std::string::npos)
      fail("start: an F_T_NE 1e-6 off was not refused (" + why + ")");
    std::printf("start     F_T_NE off by 1e-6: refused (%s)\n", why.c_str());
    franka::RobotState nan = robot_state(w, motion, false, pose.NE_T_EE);
    nan.q[4] = std::nan("");
    std::tie(st, why) = try_start(nan);
    if (st != SessionStatus::kRefused) fail("start: a NaN joint was not refused");
    std::printf("start     a NaN joint: refused (%s)\n", why.c_str());
    const T16 identity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::tie(st, why) = try_start(robot_state(w, motion, false, identity));
    if (st != SessionStatus::kRunning)
      fail("start: refused with the robot's NE_T_EE not yet set: " + why);
    std::printf("start     the robot's NE_T_EE not yet the session's: started\n");
  }

  // run_cartesian_session's order, on a fake robot.
  {
    w.reset();
    CartesianMotion motion(w.panda, velocity);
    const std::vector<double> cmds = twist_commands();
    struct Want {
      const char *name, *throw_in;
      bool reflex;
      SessionStatus status;
      const char *calls;
    };
    const Want wants[] = {
        {"runs", "", false, SessionStatus::kFinished, "state,collision,impedance,ee,control"},
        {"state error", "state", false, SessionStatus::kFault, "state"},
        {"setup error", "ee", false, SessionStatus::kFault, "state,collision,impedance,ee"},
        {"control fault", "control", false, SessionStatus::kFault,
         "state,collision,impedance,ee,control"},
        {"control reflex", "control", true, SessionStatus::kReflex,
         "state,collision,impedance,ee,control"},
        {"refused", "", false, SessionStatus::kRefused, "state"}};
    for (const Want &want : wants) {
      w.reset();
      CartesianSessionConfig sc;
      sc.motion = velocity;
      CartesianSession s(sc);
      if (std::string(want.name) != "refused") s.submit(cmds.data(), nullptr, 2000);
      s.finish();
      FakeRobot robot;
      robot.observation = fa::observe_cartesian(robot_state(w, motion, false, velocity.NE_T_EE),
                                                franka::Duration(0));
      robot.throw_in = want.throw_in;
      robot.reflex = want.reflex;
      robot.loop = [&](CartesianSession &session) {
        CartesianMotion mo(w.panda, velocity);
        mo.start(w.d);
        for (int k = 0;; ++k) {
          const CartesianCommand cmd = session.step(fa::observe_cartesian(
              robot_state(w, mo, true, velocity.NE_T_EE), franka::Duration(k == 0 ? 0 : 1)));
          mo.step(w.d, cmd.values.data(), cmd.has_elbow ? cmd.elbow.data() : nullptr,
                  cmd.finished);
          if (cmd.finished) break;
        }
      };
      const SessionStatus got = run_cartesian_session(s, robot);
      const std::string calls = joined(robot.calls);
      if (got != want.status || calls != want.calls)
        fail(std::string("order: ") + want.name + ": " + to_string(got) + " (" + s.reason() +
             ") after " + calls);
      if (*want.throw_in && s.reason().find(want.throw_in) == std::string::npos)
        fail(std::string("order: ") + want.name + ": the robot's message is lost: " + s.reason());
      std::printf("order     %-15s %-8s after %s\n", want.name, to_string(got), calls.c_str());
    }
  }
  torque_checks(w, pose.NE_T_EE);
  mj_deleteData(w.d);
  mj_deleteModel(m);
  std::printf("PASS\n");
  return 0;
}
