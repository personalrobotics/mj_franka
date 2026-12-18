// The end-to-end client of tests/fr3_hardware/e2e.py (issue #95, P3): mj_franka_hardware built
// against libfranka 0.21.3, connected to an FR3 served by mj_franka.fci_franky_sim (loopback,
// lockstep, realtime off). No Python runs in this process.
//
//   fr3_e2e <host> <case> <out>
//
// Runs one case on FrankaRobot(host, robot, enforce_realtime = false) and writes
//   <out>.json         the case: FrankaInfo, each session's status, reason and row count, the
//                      recorded-replay check (timed sessions), or the exception the constructor
//                      threw; deterministic for a deterministic server
//   <out>.f64          every session's trace rows, little-endian float64, kColumns per row
//   <out>-timing.json  per session: callback durations (FrankaRobot::callback_ns), the minimum
//                      success rate, period gaps, and the allocations counted in the process
//                      while the session ran (all threads, libfranka's included); wall clock,
//                      never compared
// The checks are e2e.py's; this program exits 0 whenever it could run the case.
//
// Cases:
//   timed        a timed-target Session (fr3_cases::timed_targets from the measured joints,
//                kTicks ticks, finish(kHold)): expected finished
//   timed_stop   the same, stop() called from another thread once 200 trace rows were drained:
//                expected stopped
//   reflex       a timed-target press (joint 2 by +0.12 rad at 0.05 rad/s, then held) onto the
//                table e2e.py serves, the default reflex thresholds: expected reflex; then
//                recover() and a second Session on the same FrankaRobot, a lift (joint 2 by
//                -0.15 rad), expected finished
//   joint_position, joint_velocity
//                a MotionSession of tests/franka_adapters/fr3.cpp's joint cases (positions on a
//                sin^2 profile over 800 periods then held 200; velocities a sin^2 pulse over 600
//                then zero for 200), finished
//   cartesian_pose, cartesian_velocity
//                a CartesianSession with examples/cartesian_motion.py's tool: poses
//                (fr3_cases::pose_commands, 1200 periods moving over 900) and twists (fr3.cpp's,
//                1500 periods), finished
//   impedance    a TorqueSession of CartesianImpedanceLaw, fr3_cases::torque_config(false) and
//                impedance_targets: finished
//   panda        FrankaRobot(host, "panda", false): expected std::invalid_argument, before
//                connecting
//   identity     FrankaRobot(host, "fr3", false) against a server whose URDF names another
//                robot: expected std::runtime_error after connecting
// For a timed session, the trace's observations are replayed through a fresh identical Session
// with run_recorded: the commands must equal the trace's tau bitwise (the callback keeps no
// state the trace does not show); the stopped session's last row (the stop) is left out, and the
// reflex session ends with its recorded reflex.
#include <franka/exception.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <mj_franka/cartesian_session.hpp>
#include <mj_franka/franka_io.hpp>
#include <mj_franka/hardware.hpp>
#include <mj_franka/motion_session.hpp>
#include <mj_franka/torque_session.hpp>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "count_alloc.hpp"
#include "fr3_cases.hpp"

using namespace mj_franka;
using namespace mj_franka::fr3_cases;

namespace {

// Per row: session, time, period_steps, flags, q, dq, tau_J_d, command (16: the torque or joint
// values in the first 7, or a pose or twist), coriolis.
constexpr int kColumns = 4 + 7 * 3 + 16 + 7;

std::string quoted(const std::string &s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (c == '\n') {
      out += "\\n";
      continue;
    }
    out += c;
  }
  return out + "\"";
}
std::string num(double x) {
  char buf[40];
  std::snprintf(buf, sizeof buf, "%.17g", x);
  return buf;
}

struct Rows {
  std::vector<double> data;
  template <size_t N>
  void put(const std::array<double, N> &a, size_t width) {
    for (size_t i = 0; i < width; ++i) data.push_back(i < N ? a[i] : 0.0);
  }
  void row(int session, double time, int period_steps, std::uint32_t flags, const A7 &q,
           const A7 &dq, const A7 &tau_J_d, const double *command, int n, const A7 &coriolis) {
    data.insert(data.end(), {double(session), time, double(period_steps), double(flags)});
    put(q, 7), put(dq, 7), put(tau_J_d, 7);
    for (int i = 0; i < 16; ++i) data.push_back(i < n ? command[i] : 0.0);
    put(coriolis, 7);
  }
};

struct SessionReport {
  std::string kind, status, reason;
  long rows = 0, dropped = 0;
  std::string recorded = "null";  // the run_recorded check, as JSON
  // Timing (never compared).
  std::vector<std::int64_t> callback_ns;
  double min_success_rate = 1.0;
  long period_gaps = 0, allocations = 0;
};

template <class Row>
std::vector<Row> drain_all(std::function<int(Row *, int)> drain) {
  std::vector<Row> out(1 << 15), all;
  for (int n; (n = drain(out.data(), static_cast<int>(out.size()))) > 0;)
    all.insert(all.end(), out.begin(), out.begin() + n);
  return all;
}

// Runs fn (the session's run) with the process's allocations counted.
template <class F>
SessionStatus counted(SessionReport &r, F &&fn) {
  count_alloc::take();
  count_alloc::counting = true;
  const SessionStatus s = fn();
  count_alloc::counting = false;
  r.allocations = count_alloc::take();
  return s;
}

// The timed session's trace through run_recorded on a fresh Session made by make().
std::string recorded_check(const std::vector<TraceRow> &rows, const std::function<void(Session &)> &make,
                           const HardwareConfig &config, size_t compare, bool reflex) {
  std::vector<Observation> obs;
  for (const TraceRow &t : rows) {
    Observation o;
    o.time = t.time, o.period_steps = t.period_steps;
    o.q = t.q, o.dq = t.dq, o.coriolis = t.coriolis, o.tau_J = t.tau_J, o.tau_J_d = t.tau_J_d;
    o.tau_ext = t.tau_ext, o.wrench_ext = t.wrench_ext, o.robot_mode = t.robot_mode;
    o.joint_collision = t.joint_collision, o.cartesian_collision = t.cartesian_collision;
    o.success_rate = t.success_rate;
    obs.push_back(o);
  }
  obs.resize(compare);
  Session s(config);
  make(s);
  if (rows.empty() || s.start(rows.front().q.data()) != SessionStatus::kRunning)
    return "{\"equal\": false, \"first\": \"start\"}";
  RecordedError e{SessionStatus::kReflex, "recorded reflex"};
  const std::vector<Command> cmds =
      run_recorded(s, obs, reflex ? std::vector<int>{static_cast<int>(compare)} : std::vector<int>{}, e);
  long first = -1;
  for (size_t i = 0; i < compare && first < 0; ++i)
    if (i >= cmds.size() || std::memcmp(cmds[i].tau.data(), rows[i].tau.data(), sizeof(A7)) != 0)
      first = static_cast<long>(i);
  return std::string("{\"compared\": ") + std::to_string(compare) + ", \"equal\": " +
         (first < 0 ? "true" : "false") + ", \"first\": " + std::to_string(first) + "}";
}

void timed_rows(Rows &out, int session, const std::vector<TraceRow> &rows, SessionReport &r) {
  for (const TraceRow &t : rows) {
    out.row(session, t.time, t.period_steps, t.flags, t.q, t.dq, t.tau_J_d, t.tau.data(), 7,
            t.coriolis);
    r.min_success_rate = std::min(r.min_success_rate, t.success_rate);
    if (t.flags & kPeriodGap) ++r.period_gaps;
  }
  r.rows = static_cast<long>(rows.size());
}

// One timed-target session: targets, hold; stop_after > 0 stops it from another thread once that
// many rows were drained.
SessionReport run_timed(FrankaRobot &robot, Rows &out, int session, const std::vector<double> &targets,
                        int hold, int stop_after = 0) {
  SessionReport r;
  r.kind = "timed";
  const HardwareConfig config;
  const int ticks = static_cast<int>(targets.size()) / 7;
  auto make = [&](Session &s) {
    s.submit(targets.data(), ticks);
    s.finish(hold);
  };
  Session s(config);
  make(s);
  std::vector<TraceRow> rows;
  std::atomic<bool> done{false};
  std::thread stopper;
  if (stop_after > 0) {
    rows.reserve(1 << 16);
    stopper = std::thread([&] {
      std::vector<TraceRow> buf(256);
      bool stopped = false;
      while (!done.load()) {
        const int n = s.drain(buf.data(), static_cast<int>(buf.size()));
        rows.insert(rows.end(), buf.begin(), buf.begin() + n);
        if (!stopped && static_cast<int>(rows.size()) >= stop_after) s.stop(), stopped = true;
        if (n == 0) std::this_thread::sleep_for(std::chrono::microseconds(200));
      }
    });
  }
  const SessionStatus status = counted(r, [&] { return robot.run(s); });
  done = true;
  if (stopper.joinable()) stopper.join();
  const std::vector<TraceRow> rest =
      drain_all<TraceRow>([&](TraceRow *b, int n) { return s.drain(b, n); });
  rows.insert(rows.end(), rest.begin(), rest.end());
  r.status = to_string(status);
  r.reason = s.refusal();
  r.dropped = s.dropped_rows();
  r.callback_ns = robot.callback_ns();
  timed_rows(out, session, rows, r);
  const bool stopped = status == SessionStatus::kStopped;
  const bool reflex = status == SessionStatus::kReflex;
  const size_t compare = stopped && !rows.empty() ? rows.size() - 1 : rows.size();
  r.recorded = recorded_check(rows, make, config, compare, reflex);
  return r;
}

std::string session_json(const SessionReport &r) {
  return "{\"kind\": " + quoted(r.kind) + ", \"status\": " + quoted(r.status) +
         ", \"reason\": " + quoted(r.reason) + ", \"rows\": " + std::to_string(r.rows) +
         ", \"dropped\": " + std::to_string(r.dropped) + ", \"recorded\": " + r.recorded + "}";
}

std::string timing_json(const SessionReport &r) {
  std::vector<std::int64_t> ns = r.callback_ns;
  std::sort(ns.begin(), ns.end());
  auto at = [&](double p) {
    return ns.empty() ? 0 : ns[std::min(ns.size() - 1, static_cast<size_t>(p * ns.size()))];
  };
  return "{\"kind\": " + quoted(r.kind) + ", \"callbacks\": " + std::to_string(ns.size()) +
         ", \"callback_ns\": {\"p50\": " + std::to_string(at(0.5)) + ", \"p99\": " +
         std::to_string(at(0.99)) + ", \"max\": " + std::to_string(ns.empty() ? 0 : ns.back()) +
         "}, \"min_success_rate\": " + num(r.min_success_rate) +
         ", \"period_gaps\": " + std::to_string(r.period_gaps) +
         ", \"allocations_while_running\": " + std::to_string(r.allocations) + "}";
}

std::vector<double> twist_commands() {  // tests/franka_adapters/fr3.cpp's
  const double v[6] = {0.15, -0.10, 0.10, 0.30, -0.40, 0.50};
  std::vector<double> out;
  for (int k = 1; k <= 1500; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (double x : v) out.push_back(s * s * x);
  }
  return out;
}

SessionReport run_joint(FrankaRobot &robot, Rows &out, MotionType type, const A7 &q0) {
  SessionReport r;
  r.kind = type == MotionType::kJointPosition ? "joint_position" : "joint_velocity";
  std::vector<double> commands;
  if (type == MotionType::kJointPosition) {
    for (int k = 1; k <= 1000; ++k)
      for (int j = 0; j < 7; ++j) commands.push_back(q0[j] + profile(k, 800) * kAmplitude[j]);
  } else {
    for (int k = 1; k <= 800; ++k) {
      const double s = k <= 600 ? std::sin(std::numbers::pi * k / 600) : 0.0;
      for (int j = 0; j < 7; ++j) commands.push_back(s * s * kAmplitude[j]);
    }
  }
  MotionSessionConfig config;
  config.motion.type = type;
  MotionSession s(config);
  s.submit(commands.data(), static_cast<int>(commands.size()) / 7);
  s.finish();
  const SessionStatus status = counted(r, [&] { return robot.run(s); });
  const auto rows = drain_all<MotionTraceRow>([&](MotionTraceRow *b, int n) { return s.drain(b, n); });
  for (const MotionTraceRow &t : rows) {
    out.row(0, t.time, t.period_steps, t.flags, t.q, t.dq, A7{}, t.values.data(), 7, A7{});
    r.min_success_rate = std::min(r.min_success_rate, t.success_rate);
    if (t.flags & kMotionPeriodGap) ++r.period_gaps;
  }
  r.rows = static_cast<long>(rows.size());
  r.status = to_string(status);
  r.reason = s.reason();
  r.dropped = s.dropped_rows();
  r.callback_ns = robot.callback_ns();
  return r;
}

SessionReport run_cartesian(FrankaRobot &robot, Rows &out, CartesianType type, const A7 &q0) {
  namespace pk = panda_kinematics;
  SessionReport r;
  r.kind = type == CartesianType::kPose ? "cartesian_pose" : "cartesian_velocity";
  CartesianSessionConfig config;
  config.motion.type = type;
  config.motion.NE_T_EE = tool();
  std::vector<double> commands;
  if (type == CartesianType::kPose) {
    const T16 F_T_EE = pk::to_array(pk::from_array(config.motion.F_T_NE) * pk::from_array(config.motion.NE_T_EE));
    commands = pose_commands(pk::to_array(pk::forward(q0, pk::from_array(F_T_EE))), 1200, 900);
  } else {
    commands = twist_commands();
  }
  CartesianSession s(config);
  s.submit(commands.data(), nullptr,
           static_cast<int>(commands.size()) / (type == CartesianType::kPose ? 16 : 6));
  s.finish();
  const SessionStatus status = counted(r, [&] { return robot.run(s); });
  const auto rows =
      drain_all<CartesianTraceRow>([&](CartesianTraceRow *b, int n) { return s.drain(b, n); });
  for (const CartesianTraceRow &t : rows) {
    out.row(0, t.time, t.period_steps, t.flags, t.q, t.dq, A7{}, t.values.data(), 16, A7{});
    r.min_success_rate = std::min(r.min_success_rate, t.success_rate);
    if (t.flags & kMotionPeriodGap) ++r.period_gaps;
  }
  r.rows = static_cast<long>(rows.size());
  r.status = to_string(status);
  r.reason = s.reason();
  r.dropped = s.dropped_rows();
  r.callback_ns = robot.callback_ns();
  return r;
}

SessionReport run_impedance(FrankaRobot &robot, Rows &out, const A7 &q0) {
  SessionReport r;
  r.kind = "impedance";
  CartesianImpedanceLaw law;
  TorqueSession s(law, torque_config(false));
  const std::vector<double> targets = impedance_targets(q0);
  s.submit(targets.data(), 16, static_cast<int>(targets.size()) / 16);
  s.finish();
  const SessionStatus status = counted(r, [&] { return robot.run(s); });
  const auto rows = drain_all<TorqueTraceRow>([&](TorqueTraceRow *b, int n) { return s.drain(b, n); });
  for (const TorqueTraceRow &t : rows) {
    out.row(0, t.time, t.period_steps, t.flags, t.q, t.dq, t.tau_J_d, t.tau.data(), 7, t.coriolis);
    r.min_success_rate = std::min(r.min_success_rate, t.success_rate);
    if (t.flags & kMotionPeriodGap) ++r.period_gaps;
  }
  r.rows = static_cast<long>(rows.size());
  r.status = to_string(status);
  r.reason = s.reason();
  r.dropped = s.dropped_rows();
  r.callback_ns = robot.callback_ns();
  return r;
}

// Joint 2 moved by `by` (rad) over `ticks` ticks from q0: linearly (press) or on sin^2 (lift).
std::vector<double> joint2(const A7 &q0, double by, int ticks, int total, bool linear) {
  std::vector<double> out;
  for (int k = 1; k <= total; ++k) {
    const double f = linear ? std::min(1.0, double(k) / ticks) : profile(k, ticks);
    for (int j = 0; j < 7; ++j) out.push_back(q0[j] + (j == 1 ? by * f : 0.0));
  }
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 4) {
    std::fprintf(stderr, "usage: fr3_e2e <host> <case> <out>\n");
    return 2;
  }
  const std::string host = argv[1], name = argv[2], out = argv[3];
  std::string json = "{\"case\": " + quoted(name) + ", ";
  std::string timing = "{\"case\": " + quoted(name) + ", \"sessions\": [";
  Rows rows;
  std::vector<SessionReport> sessions;
  try {
    FrankaRobot robot(host, name == "panda" ? "panda" : "fr3", false);
    const FrankaInfo &i = robot.info();
    json += "\"info\": {\"robot\": " + quoted(i.robot) + ", \"libfranka\": " +
            quoted(i.libfranka_version) + ", \"server_version\": " +
            std::to_string(i.server_version) + ", \"served_robot\": " + quoted(i.served_robot) + "}, ";
    const A7 q0 = robot.joints();
    if (name == "timed" || name == "timed_stop") {
      sessions.push_back(run_timed(robot, rows, 0, timed_targets(q0, kTicks), kHold,
                                   name == "timed_stop" ? 200 : 0));
    } else if (name == "reflex") {
      sessions.push_back(run_timed(robot, rows, 0, joint2(q0, 0.12, 240, 240, true), 20));
      robot.recover();
      const A7 q1 = robot.joints();
      sessions.push_back(run_timed(robot, rows, 1, joint2(q1, -0.15, 100, 150, false), 20));
    } else if (name == "joint_position") {
      sessions.push_back(run_joint(robot, rows, MotionType::kJointPosition, q0));
    } else if (name == "joint_velocity") {
      sessions.push_back(run_joint(robot, rows, MotionType::kJointVelocity, q0));
    } else if (name == "cartesian_pose") {
      sessions.push_back(run_cartesian(robot, rows, CartesianType::kPose, q0));
    } else if (name == "cartesian_velocity") {
      sessions.push_back(run_cartesian(robot, rows, CartesianType::kVelocity, q0));
    } else if (name == "impedance") {
      sessions.push_back(run_impedance(robot, rows, q0));
    } else if (name != "identity") {
      std::fprintf(stderr, "unknown case %s\n", name.c_str());
      return 2;
    }
    json += "\"exception\": null, ";
  } catch (const franka::Exception &e) {
    json += "\"exception\": {\"type\": \"franka::Exception\", \"what\": " + quoted(e.what()) + "}, ";
  } catch (const std::invalid_argument &e) {
    json += "\"exception\": {\"type\": \"std::invalid_argument\", \"what\": " + quoted(e.what()) + "}, ";
  } catch (const std::runtime_error &e) {
    json += "\"exception\": {\"type\": \"std::runtime_error\", \"what\": " + quoted(e.what()) + "}, ";
  }
  json += "\"sessions\": [";
  for (size_t k = 0; k < sessions.size(); ++k) {
    json += (k ? ", " : "") + session_json(sessions[k]);
    timing += (k ? ", " : "") + timing_json(sessions[k]);
  }
  json += "], \"columns\": " + std::to_string(kColumns) + "}\n";
  timing += "]}\n";
  std::ofstream(out + ".json") << json;
  std::ofstream(out + "-timing.json") << timing;
  std::ofstream(out + ".f64", std::ios::binary)
      .write(reinterpret_cast<const char *>(rows.data.data()),
             static_cast<std::streamsize>(rows.data.size() * sizeof(double)));
  std::printf("%s", json.c_str());
  return 0;
}
