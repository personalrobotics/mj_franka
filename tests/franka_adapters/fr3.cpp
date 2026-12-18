// The code FrankaRobot runs each control period (src/franka_adapters.hpp), on the packaged FR3,
// against libfranka 0.21.3's own types, without a robot (docs/hardware.md, issue #95, P2).
//
//   franka_adapters_fr3 <report.json> [--fixtures <dir>] [<fr3.xml>]
//
// Every case runs one session twice from the FR3's home keyframe, with every period's robot state
// built the same way for both:
//   reference  the session alone: run_simulated on the native model (MotionSession,
//              CartesianSession, TorqueSession), or, for the timed-target Session, run_recorded on
//              observations recorded from the native Controller's rollout;
//   adapters   each period's state written into libfranka 0.21.3's franka::RobotState, read back
//              by franka_adapters::observe*, stepped, and the command built into libfranka's type
//              (Torques, JointPositions, JointVelocities, CartesianPose, CartesianVelocities),
//              whose values drive the same native model.
// franka::Model is stood in for by the robot model's kinematics (zeroJacobian(kEndEffector) at
// the state's F_T_EE) and MuJoCo's Coriolis (qfrc_bias - qfrc_gravcomp).
//
// Declared before the first run (tolerances are bitwise unless stated):
//   agreement  every native period record (MotionPeriod, CartesianPeriod, TorqueStep; for timed
//              targets the Command) and every session trace row equal; time within 1e-9 s
//              (libfranka counts it in whole milliseconds); the same status and reason, and the
//              case's expected status.
//   native     timed targets, free: every q_ref equals the native ctrl and every tau the native
//              actuator force plus Coriolis feedforward within 1e-12 N m (as timed_targets.cpp).
//   types      every pose sent passes isHomogeneousTransformation and every elbow isValidElbow;
//              motion_finished and the elbow carried.
//   shaping    torque cases: libfranka 0.21.3's shaping of the sent torque, in control_loop.cpp's
//              order (lowpassFilter against tau_J_d when the cutoff is below 1000 Hz, then
//              limitRate(kMaxTorqueRate, tau, tau_J_d) when limit_rate), equals TorqueControl's
//              published torque: libfranka shapes once and the session never does. Joint and
//              Cartesian motions: the command sent equals the native motion's command (agreement,
//              field command), whose shaping motion_libfranka_fr3 checks against 0.21.3's
//              limiters; together, the published command is 0.21.3's shaping of what the session
//              sends. Timed targets (limit_rate on, filter off): reported only, the number of
//              periods in which limitRate changes the torque.
//   allocation no allocation in any period's observe -> step -> command: operator new counted on
//              every platform; malloc, calloc and realloc also on Linux (glibc).
//   lifecycle  first period (period 0, ramp from the measured q), missed periods (3 ms periods:
//              PERIOD_GAP and catch-up), underrun, finish, stop, a NaN law's fault, a robot error
//              at a period (RecordedError: reflex), and refused starts (a target too far, a NaN
//              joint), each with its expected status.
//   planted    each defect, applied to the adapters path of one case, must fail that case, with
//              its first differing field and period reported:
//                coriolis-omitted  the stand-in model returns zero Coriolis (torque, impedance)
//                stale-state       each period observes the previous period's state (timed, free)
//                filter-on         libfranka's filter at 100 Hz while the session declares it off
//                                  (torque, impedance, shaping)
//                wrong-F_T_NE      the robot's F_T_NE 1 mm off the session's (torque, impedance)
//                allocates         one operator new per period (timed, free): the counter works
// Amended after the first run (both paths agreed bitwise; only the expected status failed):
//   - "joint position, stopped at 300" ended in a fault (motion_finished_while_moving) in both the
//     reference (run_simulated) and the adapters path, not stopped: the stop now comes at 700,
//     near rest. The stop at 300 is reported on #95 as a finding about the session's stop on the
//     FR3, not checked here.
//   - the Cartesian elbow sweep, +-0.2 rad over 600-period halves, broke the FR3's elbow jerk limit
//     in period 1 (cartesian_motion_generator_elbow_limit_violation) in both paths: it is now the
//     Panda test's shape, +-0.15 rad over 1000-period halves, stopped at 1200.
// The report (JSON) holds, per case, the periods, trace rows, status, allocations, the maximum
// difference per compared field and the first difference; it is byte-identical across runs on one
// host. With --fixtures, the cases' per-period states are also written there
// (tools/make_fr3_hw_fixtures.py). Exits 1 if any check fails, after writing the report.
#include <franka/control_tools.h>
#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/lowpass_filter.h>
#include <franka/rate_limiting.h>
#include <franka/robot_state.h>

#include <Eigen/Dense>
#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/cartesian_session.hpp>
#include <mj_franka/controller.hpp>
#include <mj_franka/hardware.hpp>
#include <mj_franka/motion_session.hpp>
#include <mj_franka/torque_session.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <new>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "count_alloc.hpp"
#include "fr3_cases.hpp"
#include "franka_adapters.hpp"
#include "panda_kinematics.hpp"

#ifndef MJF_FR3_XML
#define MJF_FR3_XML ""
#endif

using namespace mj_franka;
namespace fa = mj_franka::franka_adapters;
namespace pk = mj_franka::panda_kinematics;
using namespace mj_franka::fr3_cases;

using count_alloc::counting;
using count_alloc::kMallocCounted;

namespace {

// ---- the report --------------------------------------------------------------------------------

std::string num(double x) {
  if (std::isnan(x)) return "\"nan\"";
  if (std::isinf(x)) return x > 0 ? "\"inf\"" : "\"-inf\"";
  char buf[40];
  std::snprintf(buf, sizeof buf, "%.17g", x);
  return buf;
}
std::string str(const std::string &s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + "\"";
}

// The comparison of two runs: per field the largest difference, and the first difference.
struct Diff {
  std::map<std::string, double> max;
  std::string first_field, first_where;
  long first_index = -1;
  void note(const char *where, const std::string &field, long k, double err, bool differ) {
    double &m = max[field];
    m = std::max(m, err);
    if (differ && first_index < 0) first_where = where, first_field = field, first_index = k;
  }
  bool any() const { return first_index >= 0; }
};

void cmp(Diff &df, const char *where, const std::string &field, long k, const double *a,
         const double *b, size_t n, double tol = 0.0) {
  double err = 0.0;
  bool differ = false;
  for (size_t i = 0; i < n; ++i) {
    if (std::memcmp(&a[i], &b[i], sizeof(double)) == 0) continue;
    double x = std::abs(a[i] - b[i]);
    if (std::isnan(x)) x = std::numeric_limits<double>::infinity();
    err = std::max(err, x);
    if (tol == 0.0 || !(x <= tol)) differ = true;
  }
  df.note(where, field, k, err, differ);
}
template <size_t N>
void cmp(Diff &df, const char *where, const std::string &field, long k,
         const std::array<double, N> &a, const std::array<double, N> &b, double tol = 0.0) {
  cmp(df, where, field, k, a.data(), b.data(), N, tol);
}
void cmp(Diff &df, const char *where, const std::string &field, long k, double a, double b,
         double tol = 0.0) {
  cmp(df, where, field, k, &a, &b, 1, tol);
}
template <class I>
void same(Diff &df, const char *where, const std::string &field, long k, I a, I b) {
  df.note(where, field, k, a == b ? 0.0 : 1.0, a != b);
}

struct Result {
  std::string name, kind, expected, status, reason;
  long periods = 0, rows = 0, allocations = 0;
  Diff diff;
  std::vector<std::pair<std::string, std::string>> extra;  // reported values, as JSON
  std::vector<std::string> failures;
  bool pass() const { return failures.empty(); }
  void check(bool ok, const std::string &why) {
    if (!ok) failures.push_back(why);
  }
  void finish() {
    check(status == expected, "status " + status + ", expected " + expected);
    check(!diff.any(), "differs first in " + diff.first_where + " " +
                           std::to_string(diff.first_index) + ", " + diff.first_field);
    check(allocations == 0, std::to_string(allocations) + " allocations in the periods");
  }
  std::string json(const std::string &indent) const {
    std::string o = indent + "{\"name\": " + str(name) + ", \"kind\": " + str(kind) +
                    ", \"expected\": " + str(expected) + ", \"status\": " + str(status) +
                    ", \"reason\": " + str(reason) + ", \"periods\": " + std::to_string(periods) +
                    ", \"rows\": " + std::to_string(rows) +
                    ", \"allocations\": " + std::to_string(allocations) + ",\n" + indent +
                    " \"first_difference\": ";
    if (diff.any())
      o += "{\"where\": " + str(diff.first_where) + ", \"index\": " +
           std::to_string(diff.first_index) + ", \"field\": " + str(diff.first_field) + "}";
    else
      o += "null";
    o += ",\n" + indent + " \"max_difference\": {";
    bool first = true;
    for (const auto &[f, v] : diff.max) {
      o += (first ? "" : ", ") + str(f) + ": " + num(v);
      first = false;
    }
    o += "},\n" + indent + " \"reported\": {";
    first = true;
    for (const auto &[k, v] : extra) {
      o += (first ? "" : ", ") + str(k) + ": " + v;
      first = false;
    }
    o += "},\n" + indent + " \"failures\": [";
    for (size_t i = 0; i < failures.size(); ++i) o += (i ? ", " : "") + str(failures[i]);
    return o + "], \"pass\": " + (pass() ? "true" : "false") + "}";
  }
};

// ---- the world and the defects ----------------------------------------------------------------

struct World {
  mjModel *m;
  mjData *d;
  PandaModel arm;
  int home;
  void reset() {
    mj_resetDataKeyframe(m, d, home);
    mj_forward(m, d);
  }
  A7 q() const {
    A7 q;
    for (int j = 0; j < 7; ++j) q[j] = d->qpos[arm.qadr[j]];
    return q;
  }
  A7 dq() const {
    A7 v;
    for (int j = 0; j < 7; ++j) v[j] = d->qvel[arm.dadr[j]];
    return v;
  }
  A7 coriolis() const {
    A7 c;
    for (int j = 0; j < 7; ++j) c[j] = d->qfrc_bias[arm.dadr[j]] - d->qfrc_gravcomp[arm.dadr[j]];
    return c;
  }
};

enum class Plant { kNone, kCoriolisOmitted, kStaleState, kFilterOn, kWrongFTNE, kAllocates };
Plant plant = Plant::kNone;

franka::Duration duration(long ms) { return franka::Duration(static_cast<uint64_t>(ms)); }
franka::Duration robot_time(double t) {
  return franka::Duration(static_cast<uint64_t>(std::llround(t * 1000)));
}

// franka::Model's two methods the adapters call: the zero Jacobian at the state's F_T_EE from the
// robot model's kinematics, and a given Coriolis (MuJoCo's at the state, or a recorded one).
struct StandIn {
  A7 coriolis_value{};
  std::array<double, 42> zeroJacobian(franka::Frame frame, const franka::RobotState &s) const {
    std::array<double, 42> out{};
    if (frame != franka::Frame::kEndEffector) return out;
    Eigen::Map<Eigen::Matrix<double, 6, 7>>(out.data()) =
        pk::jacobian(s.q, pk::from_array(s.F_T_EE));
    return out;
  }
  A7 coriolis(const franka::RobotState &) const {
    return plant == Plant::kCoriolisOmitted ? A7{} : coriolis_value;
  }
};

// ---- fixtures ---------------------------------------------------------------------------------

struct Fixture {
  std::string name, kind;
  T16 F_T_NE{}, NE_T_EE{};
  std::vector<double> rows;
  void add(const franka::RobotState &s, const A7 &coriolis, const A7 &tau) {
    rows.push_back(s.time.toSec());
    for (const A7 *a : {&s.q, &s.dq, &s.tau_J, &s.tau_J_d}) rows.insert(rows.end(), a->begin(), a->end());
    rows.insert(rows.end(), s.O_T_EE.begin(), s.O_T_EE.end());
    rows.insert(rows.end(), coriolis.begin(), coriolis.end());
    rows.insert(rows.end(), tau.begin(), tau.end());
  }
};
std::vector<Fixture> fixtures;

// The hand (hand and fingers, as at the home keyframe) as libfranka's end effector load in the
// flange frame F: its mass, center of mass and inertia about it (franka::RobotState::m_ee,
// F_x_Cee, I_ee).
struct Load {
  double m = 0;
  std::array<double, 3> c{};
  std::array<double, 9> I{};
};
Load hand_load(World &w) {
  w.reset();
  const int link7 = mj_name2id(w.m, mjOBJ_BODY, "link7");
  Eigen::Matrix3d R7 = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(w.d->xmat + 9 * link7);
  const Eigen::Vector3d pF = Eigen::Map<const Eigen::Vector3d>(w.d->xpos + 3 * link7) +
                             R7 * Eigen::Vector3d(0, 0, 0.107);
  double m = 0;
  Eigen::Vector3d mc = Eigen::Vector3d::Zero();
  std::vector<int> bodies;
  for (const char *name : {"hand", "left_finger", "right_finger"})
    bodies.push_back(mj_name2id(w.m, mjOBJ_BODY, name));
  for (int b : bodies) {
    m += w.m->body_mass[b];
    mc += w.m->body_mass[b] * Eigen::Map<const Eigen::Vector3d>(w.d->xipos + 3 * b);
  }
  const Eigen::Vector3d c = mc / m;
  Eigen::Matrix3d I = Eigen::Matrix3d::Zero();
  for (int b : bodies) {
    const Eigen::Matrix3d Ri =
        Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(w.d->ximat + 9 * b);
    const Eigen::Vector3d r = Eigen::Map<const Eigen::Vector3d>(w.d->xipos + 3 * b) - c;
    const Eigen::Vector3d diag(w.m->body_inertia[3 * b], w.m->body_inertia[3 * b + 1],
                               w.m->body_inertia[3 * b + 2]);
    I += Ri * diag.asDiagonal() * Ri.transpose() +
         w.m->body_mass[b] * (r.squaredNorm() * Eigen::Matrix3d::Identity() - r * r.transpose());
  }
  Load out;
  out.m = m;
  Eigen::Map<Eigen::Vector3d>(out.c.data()) = R7.transpose() * (c - pF);
  Eigen::Map<Eigen::Matrix3d>(out.I.data()) = R7.transpose() * I * R7;
  return out;
}

std::string fixture_json(const Fixture &f, const Load &load) {
  auto arr = [](const double *a, size_t n) {
    std::string o = "[";
    for (size_t i = 0; i < n; ++i) o += (i ? ", " : "") + num(a[i]);
    return o + "]";
  };
  const T16 F_T_EE = pk::to_array(pk::from_array(f.F_T_NE) * pk::from_array(f.NE_T_EE));
  return "{\n \"name\": " + str(f.name) + ",\n \"kind\": " + str(f.kind) +
         ",\n \"periods\": " + std::to_string(f.rows.size() / (kFixtureColumns - 7)) +
         ",\n \"F_T_NE\": " + arr(f.F_T_NE.data(), 16) + ",\n \"NE_T_EE\": " +
         arr(f.NE_T_EE.data(), 16) + ",\n \"F_T_EE\": " + arr(F_T_EE.data(), 16) +
         ",\n \"m_ee\": " + num(load.m) + ",\n \"F_x_Cee\": " + arr(load.c.data(), 3) +
         ",\n \"I_ee\": " + arr(load.I.data(), 9) + "\n}\n";
}

// ---- timed targets (Session) ------------------------------------------------------------------

struct Native {
  std::vector<Observation> obs;  // what the robot reports, period by period
  std::vector<A7> ref, tau;      // the native ctrl and torque (actuator force + feedforward)
};

// The native Controller's rollout of the targets then a hold, as timed_targets.cpp records it.
Native native_timed(World &w, const std::vector<double> &seq, int ticks, int hold) {
  w.reset();
  Controller controller(w.arm);
  const A7 q0 = w.q();
  controller.reset(q0.data());
  const HardwareConfig hw;
  Native n;
  for (int k = 0; k < ticks + hold + 1; ++k) {
    controller.begin_tick(w.d, seq.data() + 7 * std::min(k, ticks - 1));
    for (int s = 0; s < hw.steps_per_tick; ++s) {
      mj_step1(w.m, w.d);
      Observation o;
      o.time = robot_time(w.d->time).toSec();
      o.period_steps = n.obs.empty() ? 0 : 1;
      o.q = w.q(), o.dq = w.dq(), o.coriolis = w.coriolis();
      if (!n.tau.empty()) o.tau_J = n.tau.back(), o.tau_J_d = n.tau.back();
      o.robot_mode = static_cast<int>(franka::RobotMode::kMove);
      o.success_rate = 0.995;
      n.obs.push_back(o);
      controller.after_step1(w.d);
      A7 r, t;
      for (int j = 0; j < 7; ++j) r[j] = w.d->ctrl[w.arm.actuators[j]];
      mj_step2(w.m, w.d);
      if (controller.after_step2(w.d)) throw std::runtime_error("the native run's reflex");
      for (int j = 0; j < 7; ++j)
        t[j] = w.d->actuator_force[w.arm.actuators[j]] + w.d->qfrc_applied[w.arm.dadr[j]];
      n.ref.push_back(r), n.tau.push_back(t);
    }
    controller.limit_use(w.d);
  }
  return n;
}

// The robot state the robot would report for an observation (the inverse of observe()).
franka::RobotState timed_state(const Observation &o) {
  franka::RobotState s;
  s.time = robot_time(o.time);
  s.q = o.q, s.dq = o.dq, s.tau_J = o.tau_J, s.tau_J_d = o.tau_J_d;
  s.tau_ext_hat_filtered = o.tau_ext, s.O_F_ext_hat_K = o.wrench_ext;
  s.robot_mode = static_cast<franka::RobotMode>(o.robot_mode);
  s.control_command_success_rate = o.success_rate;
  return s;
}

std::vector<TraceRow> drain(Session &s) {
  std::vector<TraceRow> rows(1 << 15);
  rows.resize(s.drain(rows.data(), static_cast<int>(rows.size())));
  return rows;
}

struct TimedCase {
  std::string name, expected;
  std::vector<double> targets;
  int ticks = 0, hold = -1;   // hold < 0: no finish()
  int stop_at = -1;           // stop() before this observation
  int error_at = -1;          // the robot raises a reflex instead of answering this observation
  bool native_check = false;  // q_ref and tau against the native rollout
  bool fixture = false;
  A7 start_offset{};          // added to the measured q at start
  bool nan_start = false;
};

Result timed(const TimedCase &c, const std::vector<Observation> &obs, const Native *native) {
  Result r;
  r.name = c.name, r.kind = "timed", r.expected = c.expected;
  const RecordedError error{SessionStatus::kReflex, "the robot's cartesian reflex"};
  auto make = [&](Session &s) {
    s.submit(c.targets.data(), c.ticks);
    if (c.hold >= 0) s.finish(c.hold);
    A7 q0 = obs.front().q;
    for (int j = 0; j < 7; ++j) q0[j] += c.start_offset[j];
    if (c.nan_start) q0[4] = std::nan("");
    return q0;
  };
  // Reference: run_recorded.
  Session ref;
  A7 q0 = make(ref);
  std::vector<Command> ref_cmd;
  if (ref.start(q0.data()) == SessionStatus::kRunning) {
    if (c.stop_at >= 0) {  // stop() lands between observations: replay in two parts
      std::vector<Observation> a(obs.begin(), obs.begin() + c.stop_at), b(obs.begin() + c.stop_at, obs.end());
      ref_cmd = run_recorded(ref, a);
      if (ref_cmd.empty() || !ref_cmd.back().finished) {
        ref.stop();
        std::vector<int> at;
        if (c.error_at >= c.stop_at) at.push_back(c.error_at - c.stop_at);
        const std::vector<Command> more = run_recorded(ref, b, at, error);
        ref_cmd.insert(ref_cmd.end(), more.begin(), more.end());
      }
    } else {
      std::vector<int> at;
      if (c.error_at >= 0) at.push_back(c.error_at);
      ref_cmd = run_recorded(ref, obs, at, error);
    }
  }
  // Adapters: each observation as a RobotState, through observe(), step() and Torques.
  Session s;
  q0 = make(s);  // the same q at start (start reads robot.readOnce().q)
  std::vector<Command> cmd;
  StandIn model;
  long limited = 0;
  Fixture fx;
  fx.name = c.name, fx.kind = "timed";
  fx.F_T_NE = kFrankaHandF_T_NE, fx.NE_T_EE = kIdentityTransform;
  if (s.start(q0.data()) == SessionStatus::kRunning) {
    franka::RobotState previous;
    for (size_t i = 0; i < obs.size(); ++i) {
      if (static_cast<int>(i) == c.stop_at) s.stop();
      if (static_cast<int>(i) == c.error_at) {
        s.fail(error.status, error.reason);
        break;
      }
      franka::RobotState st = timed_state(obs[i]);
      st.O_T_EE = pk::to_array(pk::forward(st.q, pk::from_array(kFrankaHandF_T_NE)));
      model.coriolis_value = obs[i].coriolis;
      const franka::RobotState &seen = plant == Plant::kStaleState && i > 0 ? previous : st;
      const franka::Duration period = duration(obs[i].period_steps);
      counting = true;
      const Command c1 = s.step(fa::observe(seen, period, model));
      const franka::Torques out = fa::torques(c1);
      if (plant == Plant::kAllocates) delete new std::array<double, 7>(out.tau_J);
      counting = false;
      previous = st;
      Command got = c1;
      got.tau = out.tau_J, got.finished = out.motion_finished;
      cmd.push_back(got);
      if (franka::limitRate(franka::kMaxTorqueRate, out.tau_J, st.tau_J_d) != out.tau_J) ++limited;
      if (c.fixture) fx.add(st, obs[i].coriolis, out.tau_J);
      if (out.motion_finished) break;
    }
  }
  r.allocations = count_alloc::take();
  r.status = to_string(s.status()), r.reason = s.refusal();
  if (to_string(ref.status()) != r.status || ref.refusal() != r.reason)
    r.check(false, "reference status " + std::string(to_string(ref.status())) + " (" +
                       ref.refusal() + ")");
  r.periods = static_cast<long>(cmd.size());
  for (size_t k = 0; k < std::min(cmd.size(), ref_cmd.size()); ++k) {
    cmp(r.diff, "period", "q_ref", k, ref_cmd[k].q_ref, cmd[k].q_ref);
    cmp(r.diff, "period", "tau", k, ref_cmd[k].tau, cmd[k].tau);
    same(r.diff, "period", "finished", k, ref_cmd[k].finished, cmd[k].finished);
  }
  same(r.diff, "period", "count", static_cast<long>(std::min(ref_cmd.size(), cmd.size())), ref_cmd.size(), cmd.size());
  const std::vector<TraceRow> ra = drain(ref), rb = drain(s);
  r.rows = static_cast<long>(rb.size());
  long gaps = 0, underruns = 0;
  for (size_t k = 0; k < std::min(ra.size(), rb.size()); ++k) {
    const TraceRow &x = ra[k], &y = rb[k];
    cmp(r.diff, "row", "time", k, x.time, y.time, 1e-9);
    same(r.diff, "row", "step", k, x.step, y.step);
    same(r.diff, "row", "tick", k, x.tick, y.tick);
    same(r.diff, "row", "period_steps", k, x.period_steps, y.period_steps);
    same(r.diff, "row", "flags", k, x.flags, y.flags);
    same(r.diff, "row", "target_tick", k, x.target_tick, y.target_tick);
    cmp(r.diff, "row", "target", k, x.target, y.target);
    cmp(r.diff, "row", "q_ref", k, x.q_ref, y.q_ref);
    cmp(r.diff, "row", "tau", k, x.tau, y.tau);
    cmp(r.diff, "row", "q", k, x.q, y.q);
    cmp(r.diff, "row", "dq", k, x.dq, y.dq);
    cmp(r.diff, "row", "coriolis", k, x.coriolis, y.coriolis);
    cmp(r.diff, "row", "tau_J", k, x.tau_J, y.tau_J);
    cmp(r.diff, "row", "tau_J_d", k, x.tau_J_d, y.tau_J_d);
    cmp(r.diff, "row", "tau_ext", k, x.tau_ext, y.tau_ext);
    cmp(r.diff, "row", "wrench_ext", k, x.wrench_ext, y.wrench_ext);
    same(r.diff, "row", "robot_mode", k, x.robot_mode, y.robot_mode);
    cmp(r.diff, "row", "success_rate", k, x.success_rate, y.success_rate);
    gaps += (y.flags & kPeriodGap) != 0, underruns += (y.flags & kUnderrun) != 0;
  }
  same(r.diff, "row", "count", static_cast<long>(std::min(ra.size(), rb.size())), ra.size(), rb.size());
  if (native && c.native_check) {
    double ref_err = 0, tau_err = 0;
    for (size_t k = 0; k + 1 < cmd.size(); ++k)  // the last period is the session's end
      for (int j = 0; j < 7; ++j) {
        ref_err = std::max(ref_err, std::abs(cmd[k].q_ref[j] - native->ref[k][j]));
        tau_err = std::max(tau_err, std::abs(cmd[k].tau[j] - native->tau[k][j]));
      }
    r.extra.push_back({"native_q_ref_max_error", num(ref_err)});
    r.extra.push_back({"native_tau_max_error", num(tau_err)});
    r.check(ref_err == 0, "q_ref differs from the native ctrl by " + num(ref_err));
    r.check(tau_err <= 1e-12, "tau differs from the native torque by " + num(tau_err));
  }
  r.extra.push_back({"period_gap_rows", std::to_string(gaps)});
  r.extra.push_back({"underrun_rows", std::to_string(underruns)});
  r.extra.push_back({"limitRate_changed_periods", std::to_string(limited)});
  if (c.fixture && plant == Plant::kNone) fixtures.push_back(fx);
  r.finish();
  return r;
}

// ---- joint motions (MotionSession) ------------------------------------------------------------

struct JointCase {
  std::string name, expected;
  MotionType type;
  std::vector<double> commands;
  int stop_at = -1;
  bool finish = true;
};

franka::RobotState motion_state(const World &w, const Motion &motion, long k) {
  franka::RobotState s;
  s.time = robot_time(w.d->time);
  s.q = w.q(), s.dq = w.dq();
  s.q_d = motion.q_d(), s.dq_d = motion.dq_d(), s.ddq_d = motion.ddq_d();
  if (k > 0) s.tau_J = motion.last().tau;
  return s;
}

std::vector<MotionTraceRow> drain(MotionSession &s) {
  std::vector<MotionTraceRow> rows(1 << 15);
  rows.resize(s.drain(rows.data(), static_cast<int>(rows.size())));
  return rows;
}

Result joint(World &w, const JointCase &c) {
  Result r;
  r.name = c.name, r.kind = "joint", r.expected = c.expected;
  MotionSessionConfig config;
  config.motion.type = c.type;
  const int n = static_cast<int>(c.commands.size()) / 7;
  auto make = [&](MotionSession &s) {
    s.submit(c.commands.data(), n);
    if (c.finish) s.finish();
  };
  // Reference.
  w.reset();
  MotionSession ref(config);
  make(ref);
  Motion ref_motion(w.arm, config.motion);
  std::vector<MotionPeriod> ref_p;
  run_simulated(ref, ref_motion, w.d, c.stop_at, &ref_p);
  // Adapters.
  w.reset();
  MotionSession s(config);
  make(s);
  Motion motion(w.arm, config.motion);
  std::vector<MotionPeriod> p;
  p.reserve(1 << 14);
  if (s.start(motion_state(w, motion, 0).q.data()) == SessionStatus::kRunning) {
    motion.start(w.d);
    franka::RobotState previous;
    for (long k = 0;; ++k) {
      if (k == c.stop_at) s.stop();
      const franka::RobotState st = motion_state(w, motion, k);
      const franka::RobotState &seen = plant == Plant::kStaleState && k > 0 ? previous : st;
      counting = true;
      const MotionCommand cmd = s.step(fa::observe_motion(seen, duration(k == 0 ? 0 : 1)));
      A7 values;
      bool finished;
      if (c.type == MotionType::kJointPosition) {
        const franka::JointPositions out = fa::joint_positions(cmd);
        values = out.q, finished = out.motion_finished;
      } else {
        const franka::JointVelocities out = fa::joint_velocities(cmd);
        values = out.dq, finished = out.motion_finished;
      }
      counting = false;
      previous = st;
      if (finished != cmd.finished) r.check(false, "period " + std::to_string(k) + " loses the finish");
      motion.step(w.d, values.data(), finished);
      p.push_back(motion.last());
      const MotionStatus m = motion.status();
      if (m == MotionStatus::kFault || m == MotionStatus::kReflex) {
        s.fail(m == MotionStatus::kReflex ? SessionStatus::kReflex : SessionStatus::kFault,
               motion.reason());
        break;
      }
      if (finished) break;
    }
  }
  r.allocations = count_alloc::take();
  r.status = to_string(s.status()), r.reason = s.reason();
  if (to_string(ref.status()) != r.status || ref.reason() != r.reason)
    r.check(false, "reference status " + std::string(to_string(ref.status())) + " (" + ref.reason() + ")");
  r.periods = static_cast<long>(p.size());
  for (size_t k = 0; k < std::min(p.size(), ref_p.size()); ++k) {
    const MotionPeriod &x = ref_p[k], &y = p[k];
    cmp(r.diff, "period", "command", k, x.command, y.command);
    cmp(r.diff, "period", "published", k, x.published, y.published);
    cmp(r.diff, "period", "q_d", k, x.q_d, y.q_d);
    cmp(r.diff, "period", "dq_d", k, x.dq_d, y.dq_d);
    cmp(r.diff, "period", "ddq_d", k, x.ddq_d, y.ddq_d);
    cmp(r.diff, "period", "q", k, x.q, y.q);
    cmp(r.diff, "period", "dq", k, x.dq, y.dq);
    cmp(r.diff, "period", "tau", k, x.tau, y.tau);
    same(r.diff, "period", "flags", k, x.flags, y.flags);
    same(r.diff, "period", "status", k, x.status, y.status);
  }
  same(r.diff, "period", "count", static_cast<long>(std::min(ref_p.size(), p.size())), ref_p.size(), p.size());
  const std::vector<MotionTraceRow> ra = drain(ref), rb = drain(s);
  r.rows = static_cast<long>(rb.size());
  for (size_t k = 0; k < std::min(ra.size(), rb.size()); ++k) {
    const MotionTraceRow &x = ra[k], &y = rb[k];
    cmp(r.diff, "row", "time", k, x.time, y.time, 1e-9);
    same(r.diff, "row", "step", k, x.step, y.step);
    same(r.diff, "row", "index", k, x.index, y.index);
    same(r.diff, "row", "period_steps", k, x.period_steps, y.period_steps);
    same(r.diff, "row", "flags", k, x.flags, y.flags);
    cmp(r.diff, "row", "values", k, x.values, y.values);
    cmp(r.diff, "row", "q", k, x.q, y.q);
    cmp(r.diff, "row", "dq", k, x.dq, y.dq);
    cmp(r.diff, "row", "q_d", k, x.q_d, y.q_d);
    cmp(r.diff, "row", "dq_d", k, x.dq_d, y.dq_d);
    cmp(r.diff, "row", "ddq_d", k, x.ddq_d, y.ddq_d);
    cmp(r.diff, "row", "tau_J", k, x.tau_J, y.tau_J);
  }
  same(r.diff, "row", "count", static_cast<long>(std::min(ra.size(), rb.size())), ra.size(), rb.size());
  r.finish();
  return r;
}

// ---- Cartesian motions (CartesianSession) -----------------------------------------------------

// Twists: (0.15, -0.10, 0.10, 0.30, -0.40, 0.50) sin^2(pi t) over 1 s, then zero for 0.5 s.
std::vector<double> twist_commands() {
  const double v[6] = {0.15, -0.10, 0.10, 0.30, -0.40, 0.50};
  std::vector<double> out;
  for (int k = 1; k <= 1500; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (double x : v) out.push_back(s * s * x);
  }
  return out;
}

struct CartesianCase {
  std::string name, expected;
  CartesianConfig motion;
  std::vector<double> commands, elbows;
  int stop_at = -1;
};

franka::RobotState cartesian_state(const World &w, const CartesianMotion &motion, bool started) {
  franka::RobotState s;
  s.q = w.q(), s.dq = w.dq();
  s.time = robot_time(w.d->time);
  s.F_T_NE = motion.config().F_T_NE;
  if (plant == Plant::kWrongFTNE) s.F_T_NE[12] += 1e-3;
  s.NE_T_EE = motion.config().NE_T_EE;
  s.O_T_EE = motion.forward(s.q);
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

std::vector<CartesianTraceRow> drain(CartesianSession &s) {
  std::vector<CartesianTraceRow> rows(1 << 15);
  rows.resize(s.drain(rows.data(), static_cast<int>(rows.size())));
  return rows;
}

Result cartesian(World &w, const CartesianCase &c) {
  Result r;
  r.name = c.name, r.kind = "cartesian", r.expected = c.expected;
  CartesianSessionConfig config;
  config.motion = c.motion;
  config.elbow = !c.elbows.empty();
  const bool pose = c.motion.type == CartesianType::kPose;
  const int n = static_cast<int>(c.commands.size()) / (pose ? 16 : 6);
  auto make = [&](CartesianSession &s) {
    s.submit(c.commands.data(), c.elbows.empty() ? nullptr : c.elbows.data(), n);
    s.finish();
  };
  w.reset();
  CartesianSession ref(config);
  make(ref);
  CartesianMotion ref_motion(w.arm, c.motion);
  std::vector<CartesianPeriod> ref_p;
  run_simulated(ref, ref_motion, w.d, c.stop_at, &ref_p);

  w.reset();
  CartesianSession s(config);
  make(s);
  CartesianMotion motion(w.arm, c.motion);
  std::vector<CartesianPeriod> p;
  p.reserve(1 << 14);
  long invalid = 0;
  if (s.start(fa::observe_cartesian(cartesian_state(w, motion, false), duration(0))) ==
      SessionStatus::kRunning) {
    motion.start(w.d);
    franka::RobotState previous;
    for (long k = 0;; ++k) {
      if (k == c.stop_at) s.stop();
      const franka::RobotState st = cartesian_state(w, motion, true);
      const franka::RobotState &seen = plant == Plant::kStaleState && k > 0 ? previous : st;
      T16 values{};
      std::array<double, 2> elbow{};
      bool has_elbow, finished;
      counting = true;
      const CartesianCommand cmd = s.step(fa::observe_cartesian(seen, duration(k == 0 ? 0 : 1)));
      if (pose) {
        const franka::CartesianPose out = fa::cartesian_pose(cmd);
        values = out.O_T_EE, elbow = out.elbow, has_elbow = out.hasElbow();
        finished = out.motion_finished;
      } else {
        const franka::CartesianVelocities out = fa::cartesian_velocities(cmd);
        std::copy(out.O_dP_EE.begin(), out.O_dP_EE.end(), values.begin());
        elbow = out.elbow, has_elbow = out.hasElbow(), finished = out.motion_finished;
      }
      counting = false;
      previous = st;
      if (pose && !franka::isHomogeneousTransformation(values)) ++invalid;
      if (has_elbow && !franka::isValidElbow(elbow)) ++invalid;
      if (has_elbow != cmd.has_elbow || finished != cmd.finished)
        r.check(false, "period " + std::to_string(k) + " loses the elbow or the finish");
      motion.step(w.d, values.data(), has_elbow ? elbow.data() : nullptr, finished);
      p.push_back(motion.last());
      const MotionStatus m = motion.status();
      if (m == MotionStatus::kFault || m == MotionStatus::kReflex) {
        s.fail(m == MotionStatus::kReflex ? SessionStatus::kReflex : SessionStatus::kFault,
               motion.reason());
        break;
      }
      if (finished) break;
    }
  }
  r.allocations = count_alloc::take();
  r.status = to_string(s.status()), r.reason = s.reason();
  if (to_string(ref.status()) != r.status || ref.reason() != r.reason)
    r.check(false, "reference status " + std::string(to_string(ref.status())) + " (" + ref.reason() + ")");
  r.check(invalid == 0, std::to_string(invalid) + " poses or elbows libfranka rejects");
  r.periods = static_cast<long>(p.size());
  for (size_t k = 0; k < std::min(p.size(), ref_p.size()); ++k) {
    const CartesianPeriod &x = ref_p[k], &y = p[k];
    cmp(r.diff, "period", "command", k, x.command, y.command);
    cmp(r.diff, "period", "published", k, x.published, y.published);
    same(r.diff, "period", "elbow", k, x.elbow, y.elbow);
    cmp(r.diff, "period", "elbow_command", k, x.elbow_command, y.elbow_command);
    cmp(r.diff, "period", "elbow_published", k, x.elbow_published, y.elbow_published);
    cmp(r.diff, "period", "O_T_EE_c", k, x.O_T_EE_c, y.O_T_EE_c);
    cmp(r.diff, "period", "O_dP_EE_c", k, x.O_dP_EE_c, y.O_dP_EE_c);
    cmp(r.diff, "period", "q_d", k, x.q_d, y.q_d);
    cmp(r.diff, "period", "q", k, x.q, y.q);
    cmp(r.diff, "period", "dq", k, x.dq, y.dq);
    cmp(r.diff, "period", "tau", k, x.tau, y.tau);
    same(r.diff, "period", "status", k, x.status, y.status);
  }
  same(r.diff, "period", "count", static_cast<long>(std::min(ref_p.size(), p.size())), ref_p.size(), p.size());
  const std::vector<CartesianTraceRow> ra = drain(ref), rb = drain(s);
  r.rows = static_cast<long>(rb.size());
  long elbows = 0;
  for (size_t k = 0; k < std::min(ra.size(), rb.size()); ++k) {
    const CartesianTraceRow &x = ra[k], &y = rb[k];
    cmp(r.diff, "row", "time", k, x.time, y.time, 1e-9);
    same(r.diff, "row", "step", k, x.step, y.step);
    same(r.diff, "row", "index", k, x.index, y.index);
    same(r.diff, "row", "period_steps", k, x.period_steps, y.period_steps);
    same(r.diff, "row", "flags", k, x.flags, y.flags);
    cmp(r.diff, "row", "values", k, x.values, y.values);
    cmp(r.diff, "row", "elbow", k, x.elbow, y.elbow);
    same(r.diff, "row", "has_elbow", k, x.has_elbow, y.has_elbow);
    cmp(r.diff, "row", "q", k, x.q, y.q);
    cmp(r.diff, "row", "dq", k, x.dq, y.dq);
    cmp(r.diff, "row", "q_d", k, x.q_d, y.q_d);
    cmp(r.diff, "row", "dq_d", k, x.dq_d, y.dq_d);
    cmp(r.diff, "row", "tau_J", k, x.tau_J, y.tau_J);
    cmp(r.diff, "row", "O_T_EE", k, x.O_T_EE, y.O_T_EE);
    cmp(r.diff, "row", "O_T_EE_c", k, x.O_T_EE_c, y.O_T_EE_c);
    cmp(r.diff, "row", "O_dP_EE_c", k, x.O_dP_EE_c, y.O_dP_EE_c);
    cmp(r.diff, "row", "elbow_c", k, x.elbow_c, y.elbow_c);
    cmp(r.diff, "row", "delbow_c", k, x.delbow_c, y.delbow_c);
    elbows += y.has_elbow;
  }
  same(r.diff, "row", "count", static_cast<long>(std::min(ra.size(), rb.size())), ra.size(), rb.size());
  r.extra.push_back({"rows_with_elbow", std::to_string(elbows)});
  r.finish();
  return r;
}

// ---- torque laws (TorqueSession) --------------------------------------------------------------

// A joint-space PD law (examples/downstream/torque_law.cpp's): tau = K (q_d - q) - D dq.
class JointHoldLaw final : public TorqueLaw {
 public:
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &o, const double *q_d, double *tau) noexcept override {
    for (int j = 0; j < 7; ++j) tau[j] = kK[j] * (q_d[j] - o.q[j]) - kD[j] * o.dq[j];
  }

 private:
  static constexpr double kK[7] = {600, 600, 600, 600, 250, 150, 50};
  static constexpr double kD[7] = {50, 50, 50, 50, 30, 25, 15};
};

// A law whose torque is zero, then NaN from period 50 on.
struct NanLaw final : TorqueLaw {
  int calls = 0;
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &, const double *, double *tau) noexcept override {
    for (int j = 0; j < 7; ++j) tau[j] = calls >= 50 ? std::nan("") : 0.0;
    ++calls;
  }
};

struct TorqueCase {
  std::string name, expected;
  std::function<std::unique_ptr<TorqueLaw>()> law;
  TorqueSessionConfig config;
  std::vector<double> targets;
  int stop_at = -1;
  bool fixture = false;
};

franka::RobotState torque_state(const World &w, const TorqueControl &control, long k,
                                const TorqueSessionConfig &c) {
  franka::RobotState s;
  s.q = w.q(), s.dq = w.dq();
  s.time = robot_time(w.d->time);
  s.F_T_NE = c.F_T_NE;
  if (plant == Plant::kWrongFTNE) s.F_T_NE[12] += 1e-3;
  s.NE_T_EE = c.NE_T_EE;
  s.F_T_EE = pk::to_array(pk::from_array(c.F_T_NE) * pk::from_array(c.NE_T_EE));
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

// libfranka 0.21.3's ControlLoop<Torques>::createControlCommand, after the callback.
A7 shaped(A7 tau, const franka::RobotState &s, double cutoff, bool limit_rate) {
  if (cutoff < franka::kMaxCutoffFrequency)
    for (size_t i = 0; i < 7; i++)
      tau[i] = franka::lowpassFilter(franka::kDeltaT, tau[i], s.tau_J_d[i], cutoff);
  if (limit_rate) tau = franka::limitRate(franka::kMaxTorqueRate, tau, s.tau_J_d);
  return tau;
}

std::vector<TorqueTraceRow> drain(TorqueSession &s) {
  std::vector<TorqueTraceRow> rows(1 << 15);
  rows.resize(s.drain(rows.data(), static_cast<int>(rows.size())));
  return rows;
}

Result torque(World &w, const TorqueCase &c) {
  Result r;
  r.name = c.name, r.kind = "torque", r.expected = c.expected;
  auto make = [&](TorqueSession &s, const TorqueLaw &law) {
    const int width = law.target_width();
    s.submit(c.targets.data(), width, static_cast<int>(c.targets.size()) / width);
    s.finish();
  };
  w.reset();
  const auto ref_law = c.law();
  TorqueSession ref(*ref_law, c.config);
  make(ref, *ref_law);
  TorqueControl ref_control(w.arm, c.config.torque);
  std::vector<TorqueStep> ref_p;
  run_simulated(ref, ref_control, w.d, c.stop_at, &ref_p);

  w.reset();
  const auto law = c.law();
  TorqueSession s(*law, c.config);
  make(s, *law);
  TorqueControl control(w.arm, c.config.torque);
  StandIn model;
  std::vector<TorqueStep> p;
  p.reserve(1 << 14);
  Diff shaping;
  Fixture fx;
  fx.name = c.name, fx.kind = "torque", fx.F_T_NE = c.config.F_T_NE, fx.NE_T_EE = c.config.NE_T_EE;
  const double cutoff =
      plant == Plant::kFilterOn ? 100.0 : c.config.torque.cutoff_frequency;
  mj_forward(w.m, w.d);
  model.coriolis_value = control.coriolis(w.d);
  if (s.start(fa::observe_torque(torque_state(w, control, 0, c.config), duration(0), model)) ==
      SessionStatus::kRunning) {
    control.start(w.d);
    franka::RobotState previous;
    for (long k = 0;; ++k) {
      if (k == c.stop_at) s.stop();
      const franka::RobotState st = torque_state(w, control, k, c.config);
      const franka::RobotState &seen = plant == Plant::kStaleState && k > 0 ? previous : st;
      model.coriolis_value = control.coriolis(w.d);
      counting = true;
      const TorqueCommand cmd = s.step(fa::observe_torque(seen, duration(k == 0 ? 0 : 1), model));
      const franka::Torques out = fa::torques(cmd);
      counting = false;
      previous = st;
      if (out.motion_finished != cmd.finished)
        r.check(false, "period " + std::to_string(k) + " loses the finish");
      control.step(w.d, out.tau_J.data());
      p.push_back(control.last());
      if (std::all_of(out.tau_J.begin(), out.tau_J.end(), [](double t) { return std::isfinite(t); }))
        cmp(shaping, "period", "published", k,
            shaped(out.tau_J, st, cutoff, c.config.torque.limit_rate), control.last().published);
      if (c.fixture) fx.add(st, model.coriolis_value, out.tau_J);
      const MotionStatus m = control.status();
      if (m == MotionStatus::kFault || m == MotionStatus::kReflex) {
        s.fail(m == MotionStatus::kReflex ? SessionStatus::kReflex : SessionStatus::kFault,
               control.reason());
        break;
      }
      if (out.motion_finished) break;
    }
  }
  r.allocations = count_alloc::take();
  r.status = to_string(s.status()), r.reason = s.reason();
  if (to_string(ref.status()) != r.status || ref.reason() != r.reason)
    r.check(false, "reference status " + std::string(to_string(ref.status())) + " (" + ref.reason() + ")");
  r.periods = static_cast<long>(p.size());
  for (size_t k = 0; k < std::min(p.size(), ref_p.size()); ++k) {
    const TorqueStep &x = ref_p[k], &y = p[k];
    cmp(r.diff, "period", "requested", k, x.requested, y.requested);
    cmp(r.diff, "period", "published", k, x.published, y.published);
    cmp(r.diff, "period", "applied", k, x.applied, y.applied);
    cmp(r.diff, "period", "coriolis", k, x.coriolis, y.coriolis);
    cmp(r.diff, "period", "q", k, x.q, y.q);
    cmp(r.diff, "period", "dq", k, x.dq, y.dq);
    cmp(r.diff, "period", "load", k, x.load, y.load);
    same(r.diff, "period", "status", k, x.status, y.status);
  }
  same(r.diff, "period", "count", static_cast<long>(std::min(ref_p.size(), p.size())), ref_p.size(), p.size());
  // libfranka's shaping, as a field of its own: the published torque from 0.21.3's functions.
  for (const auto &[f, v] : shaping.max) r.diff.note("period", "shaping_" + f, 0, v, false);
  if (shaping.any())
    r.diff.note("period", "shaping_" + shaping.first_field, shaping.first_index,
                shaping.max.at(shaping.first_field), true);
  const std::vector<TorqueTraceRow> ra = drain(ref), rb = drain(s);
  r.rows = static_cast<long>(rb.size());
  for (size_t k = 0; k < std::min(ra.size(), rb.size()); ++k) {
    const TorqueTraceRow &x = ra[k], &y = rb[k];
    cmp(r.diff, "row", "time", k, x.time, y.time, 1e-9);
    same(r.diff, "row", "step", k, x.step, y.step);
    same(r.diff, "row", "index", k, x.index, y.index);
    same(r.diff, "row", "flags", k, x.flags, y.flags);
    cmp(r.diff, "row", "target", k, x.target, y.target);
    cmp(r.diff, "row", "tau_task", k, x.tau_task, y.tau_task);
    cmp(r.diff, "row", "tau", k, x.tau, y.tau);
    cmp(r.diff, "row", "q", k, x.q, y.q);
    cmp(r.diff, "row", "dq", k, x.dq, y.dq);
    cmp(r.diff, "row", "coriolis", k, x.coriolis, y.coriolis);
    cmp(r.diff, "row", "tau_J", k, x.tau_J, y.tau_J);
    cmp(r.diff, "row", "tau_J_d", k, x.tau_J_d, y.tau_J_d);
    cmp(r.diff, "row", "tau_ext", k, x.tau_ext, y.tau_ext);
    cmp(r.diff, "row", "O_T_EE", k, x.O_T_EE, y.O_T_EE);
    cmp(r.diff, "row", "wrench_ext", k, x.wrench_ext, y.wrench_ext);
  }
  same(r.diff, "row", "count", static_cast<long>(std::min(ra.size(), rb.size())), ra.size(), rb.size());
  if (c.fixture && plant == Plant::kNone) fixtures.push_back(fx);
  r.finish();
  return r;
}

}  // namespace

int main(int argc, char **argv) {
  std::string report_path, fixture_dir, xml = MJF_FR3_XML;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--fixtures" && i + 1 < argc)
      fixture_dir = argv[++i];
    else if (report_path.empty())
      report_path = a;
    else
      xml = a;
  }
  if (report_path.empty()) {
    std::fprintf(stderr, "usage: franka_adapters_fr3 <report.json> [--fixtures <dir>] [<fr3.xml>]\n");
    return 2;
  }
  char error[1000] = "";
  mjModel *m = mj_loadXML(xml.c_str(), nullptr, error, sizeof error);
  if (!m) {
    std::fprintf(stderr, "FAIL %s\n", error);
    return 1;
  }
  World w{m, mj_makeData(m), PandaModel(m, PandaConfig::fr3()), mj_name2id(m, mjOBJ_KEY, "home")};
  w.reset();
  const A7 q0 = w.q();

  const std::vector<double> seq = timed_targets(q0, kTicks);
  const Native native = native_timed(w, seq, kTicks, kHold);
  std::vector<Observation> gappy;  // periods 100..199 every third only: 3 ms periods
  for (size_t i = 0; i < native.obs.size(); ++i)
    if (i < 100 || i >= 200 || (i - 100) % 3 == 0) {
      gappy.push_back(native.obs[i]);
      if (i > 100 && i < 200) gappy.back().period_steps = 3;
    }
  auto timed_cases = [&] {
    std::vector<std::pair<TimedCase, const std::vector<Observation> *>> out;
    TimedCase free{"timed, free, finished", "finished", seq, kTicks, kHold};
    free.native_check = true, free.fixture = true;
    out.push_back({free, &native.obs});
    TimedCase reflex{"timed, robot reflex at period 300", "reflex", seq, kTicks, kHold};
    reflex.error_at = 300;
    out.push_back({reflex, &native.obs});
    out.push_back({{"timed, 3 ms periods, finished", "finished", seq, kTicks, kHold}, &gappy});
    TimedCase underrun{"timed, underrun, stopped at 450", "stopped", seq, 30, -1};
    underrun.stop_at = 450;
    out.push_back({underrun, &native.obs});
    TimedCase stop{"timed, stopped at 200", "stopped", seq, kTicks, kHold};
    stop.stop_at = 200;
    out.push_back({stop, &native.obs});
    TimedCase far{"timed, start 0.02 rad off", "refused", seq, kTicks, kHold};
    far.start_offset[3] = 0.02;
    out.push_back({far, &native.obs});
    TimedCase nan{"timed, start with a NaN joint", "refused", seq, kTicks, kHold};
    nan.nan_start = true;
    out.push_back({nan, &native.obs});
    return out;
  }();

  // Joint motions: positions along a sin^2 profile over 800 periods, then held 200; velocities
  // as a sin^2 pulse over 600 periods, then zero for 200.
  std::vector<double> positions, velocities;
  for (int k = 1; k <= 1000; ++k)
    for (int j = 0; j < 7; ++j) positions.push_back(q0[j] + profile(k, 800) * kAmplitude[j]);
  for (int k = 1; k <= 800; ++k) {
    const double s = k <= 600 ? std::sin(std::numbers::pi * k / 600) : 0.0;
    for (int j = 0; j < 7; ++j) velocities.push_back(s * s * kAmplitude[j]);
  }
  const std::vector<JointCase> joint_cases{
      {"joint position, finished", "finished", MotionType::kJointPosition, positions},
      {"joint position, stopped at 700", "stopped", MotionType::kJointPosition, positions, 700},
      {"joint velocity, finished", "finished", MotionType::kJointVelocity, velocities},
      {"joint velocity, underrun", "stopped", MotionType::kJointVelocity,
       std::vector<double>(velocities.begin(), velocities.begin() + 7 * 300), -1, false}};

  // Cartesian motions, with examples/cartesian_motion.py's tool.
  CartesianConfig pose, velocity;
  pose.NE_T_EE = velocity.NE_T_EE = tool();
  velocity.type = CartesianType::kVelocity;
  const T16 t0 = CartesianMotion(w.arm, pose).forward(q0);
  std::vector<double> held, sweep;
  for (int k = 1; k <= 2500; ++k) {
    held.insert(held.end(), t0.begin(), t0.end());
    const double s = k <= 2000 ? std::sin(std::numbers::pi * ((k - 1) % 1000 + 1) / 1000) : 0.0;
    sweep.push_back(q0[2] + (k <= 1000 ? 0.15 : -0.15) * s * s);
    sweep.push_back(-1.0);
  }
  const std::vector<CartesianCase> cartesian_cases{
      {"cartesian pose, elbow sweep, stopped at 1200", "stopped", pose, held, sweep, 1200},
      {"cartesian pose, no elbow, finished", "finished", pose, pose_commands(t0, 1200, 900), {}},
      {"cartesian velocity, finished", "finished", velocity, twist_commands(), {}},
      {"cartesian velocity, stopped at 500", "stopped", velocity, twist_commands(), {}, 500}};

  // Torque laws: Cartesian impedance to a moving target and a joint hold, filter off and on.
  const TorqueSessionConfig off = torque_config(false), on = torque_config(true);
  const std::vector<double> poses = impedance_targets(q0);
  std::vector<double> holds;
  for (int k = 1; k <= 600; ++k)
    for (int j = 0; j < 7; ++j) holds.push_back(q0[j] + profile(k, 400) * kAmplitude[j] * 0.5);
  auto impedance = [] { return std::make_unique<CartesianImpedanceLaw>(); };
  auto hold = [] { return std::make_unique<JointHoldLaw>(); };
  std::vector<TorqueCase> torque_cases{
      {"torque, impedance, filter off, finished", "finished", impedance, off, poses, -1, true},
      {"torque, impedance, filter on, stopped at 300", "stopped", impedance, on, poses, 300},
      {"torque, joint hold, filter off, finished", "finished", hold, off, holds},
      {"torque, joint hold, filter on, finished", "finished", hold, on, holds},
      {"torque, NaN law, fault", "fault", [] { return std::make_unique<NanLaw>(); }, off,
       std::vector<double>(7 * 200, 0.0)}};

  std::vector<Result> results;
  for (const auto &[c, obs] : timed_cases) results.push_back(timed(c, *obs, &native));
  for (const JointCase &c : joint_cases) results.push_back(joint(w, c));
  for (const CartesianCase &c : cartesian_cases) results.push_back(cartesian(w, c));
  for (const TorqueCase &c : torque_cases) results.push_back(torque(w, c));

  // Planted defects: each must fail its case.
  struct Planted {
    const char *name;
    Plant plant;
    std::function<Result()> run;
  };
  const std::vector<Planted> planted{
      {"coriolis-omitted", Plant::kCoriolisOmitted, [&] { return torque(w, torque_cases[0]); }},
      {"stale-state", Plant::kStaleState,
       [&] { return timed(timed_cases[0].first, *timed_cases[0].second, &native); }},
      {"filter-on", Plant::kFilterOn, [&] { return torque(w, torque_cases[0]); }},
      {"wrong-F_T_NE", Plant::kWrongFTNE, [&] { return torque(w, torque_cases[0]); }},
      {"allocates", Plant::kAllocates,
       [&] { return timed(timed_cases[0].first, *timed_cases[0].second, &native); }}};
  std::vector<std::pair<std::string, Result>> planted_results;
  for (const Planted &p : planted) {
    plant = p.plant;
    planted_results.push_back({p.name, p.run()});
    plant = Plant::kNone;
  }

  bool all = true;
  std::string json = "{\n \"test\": \"franka_adapters_fr3\",\n \"issue\": 95,\n \"libfranka\": \"0.21.3\",\n";
  json += std::string(" \"allocation_counters\": ") +
          (kMallocCounted ? "\"operator new, malloc, calloc, realloc\"" : "\"operator new\"") +
          ",\n \"cases\": [\n";
  for (size_t i = 0; i < results.size(); ++i) {
    const Result &r = results[i];
    all = all && r.pass();
    json += r.json("  ") + (i + 1 < results.size() ? ",\n" : "\n");
    std::printf("%-4s %-9s %-46s %5ld periods, %s%s%s\n", r.pass() ? "ok" : "FAIL", r.kind.c_str(),
                r.name.c_str(), r.periods, r.status.c_str(), r.reason.empty() ? "" : ": ",
                r.reason.c_str());
    for (const std::string &f : r.failures) std::printf("       %s\n", f.c_str());
  }
  json += " ],\n \"planted\": [\n";
  for (size_t i = 0; i < planted_results.size(); ++i) {
    const auto &[name, r] = planted_results[i];
    const bool detected = !r.pass();
    all = all && detected;
    json += "  {\"defect\": " + str(name) + ", \"detected\": " + (detected ? "true" : "false") +
            ", \"result\":\n" + r.json("   ") + "}" + (i + 1 < planted_results.size() ? ",\n" : "\n");
    std::printf("%-4s planted %-17s in %-40s %s\n", detected ? "ok" : "FAIL", name.c_str(),
                r.name.c_str(), detected ? (r.diff.any() ? r.diff.first_where + " " + std::to_string(r.diff.first_index) + ", " + r.diff.first_field : r.failures.front()).c_str() : "NOT DETECTED");
  }
  json += std::string(" ],\n \"pass\": ") + (all ? "true" : "false") + "\n}\n";
  std::ofstream(report_path) << json;

  if (!fixture_dir.empty()) {
    const Load load = hand_load(w);
    for (const Fixture &f : fixtures) {
      std::string base;
      for (char ch : f.name) base += std::isalnum(static_cast<unsigned char>(ch)) ? ch : '_';
      while (base.find("__") != std::string::npos) base.replace(base.find("__"), 2, "_");
      // Each row, and MuJoCo's Coriolis at its q and dq with the hand rigid.
      constexpr int kStored = kFixtureColumns - 7;
      mjData *rigid = mj_makeData(w.m);
      std::vector<double> out;
      for (size_t r = 0; r < f.rows.size(); r += kStored) {
        out.insert(out.end(), f.rows.begin() + r, f.rows.begin() + r + kStored);
        mj_resetDataKeyframe(w.m, rigid, w.home);
        for (int j = 0; j < 7; ++j) {
          rigid->qpos[w.arm.qadr[j]] = f.rows[r + 1 + j];
          rigid->qvel[w.arm.dadr[j]] = f.rows[r + 8 + j];
        }
        mj_forward(w.m, rigid);
        for (int j = 0; j < 7; ++j)
          out.push_back(rigid->qfrc_bias[w.arm.dadr[j]] - rigid->qfrc_gravcomp[w.arm.dadr[j]]);
      }
      mj_deleteData(rigid);
      std::ofstream(fixture_dir + "/" + base + ".f64", std::ios::binary)
          .write(reinterpret_cast<const char *>(out.data()),
                 static_cast<std::streamsize>(out.size() * sizeof(double)));
      std::ofstream(fixture_dir + "/" + base + ".json") << fixture_json(f, load);
    }
  }
  mj_deleteData(w.d);
  mj_deleteModel(m);
  std::printf("%s\n", all ? "PASS" : "FAIL");
  return all ? 0 : 1;
}
