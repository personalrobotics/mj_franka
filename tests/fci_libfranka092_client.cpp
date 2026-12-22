// A libfranka 0.9.2 client (robot protocol v5, the Panda's) for the franky-sim tests (#24). It
// includes nothing from mj_franka and calls libfranka's public API only. Built against the
// headers of libfranka's tag 0.9.2 and linked to the libfranka 0.9.2 that franky-control
// 2.1.0+libfranka.0.9.2 ships, so the library is the binary a Panda's franky client runs
// (.github/workflows/examples.yml, docs/fci.md). libfranka 0.9.2 has callback control only; every
// Move here turns the low-pass filter off, and rate limiting off too, except the contact and
// feedback presses, whose torques must pass the robot's rate check (#134), and the limits' torque
// kind, which takes the case's.
//
//   fci_libfranka092_client torque  <host> <out.json> <steps>
//   fci_libfranka092_client contact <host> <out.json> <case.json>
//   fci_libfranka092_client limits  <host> <out.json> <case.json>
//   fci_libfranka092_client feedback <host> <out.json> <case.json>
//
// torque: two Moves of tests/fci_franky_sim_client.py's joint impedance law toward a goal moving
// at RATE (one 0.1 rad down joint 2, then back), `steps` commands each; writes every state read
// (time in ms, q, dq, tau_J, O_T_EE, O_F_ext_hat_K, m_ee) at full precision, for comparison with
// the states the server published.
// contact and limits: tests/fci_contact_libfranka_client.py and fci_limits_libfranka_client.py
// (pylibfranka), the same cases, commands and report, with libfranka 0.9.2's callback API: the
// command that answers each state is the one the pylibfranka client writes after reading it.
// feedback: tests/fci_feedback_libfranka_client.py (#25), the same motions, fields and files.
// limits' torque kind (#134): torque control alone, robot.control(callback, the case's
// limit_rate, no filter), joint `joint`'s torque per period, the others zero.

#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

using Vec7 = std::array<double, 7>;
const Vec7 kK{600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0};
const Vec7 kD{50.0, 50.0, 50.0, 20.0, 20.0, 20.0, 10.0};
constexpr double kRate = 0.01;  // rad/s, fci_contact_libfranka_client.py's RATE
constexpr int kHold = 100;      // fci_limits_libfranka_client.py's HOLD

std::string num(double x) {
  if (std::isnan(x)) return "null";
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.17g", x);
  return buf;
}

template <size_t N>
std::string arr(const std::array<double, N>& a) {
  std::string s = "[";
  for (size_t i = 0; i < N; ++i) s += (i ? ", " : "") + num(a[i]);
  return s + "]";
}

std::string quote(const std::string& s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c == '\n' ? ' ' : c;
  }
  return out + "\"";
}

// The values of a case's numeric field: every number from the '[' after "key" to its match.
std::vector<double> numbers(const std::string& json, const std::string& key) {
  size_t at = json.find("\"" + key + "\"");
  if (at == std::string::npos) return {};
  size_t open = json.find_first_of("[0123456789-", json.find(':', at));
  std::vector<double> out;
  if (json[open] != '[') return {std::strtod(json.c_str() + open, nullptr)};
  int depth = 0;
  for (size_t i = open; i < json.size(); ++i) {
    char c = json[i];
    if (c == '[') {
      ++depth;
    } else if (c == ']') {
      if (--depth == 0) break;
    } else if (c == '-' || (c >= '0' && c <= '9')) {
      char* end;
      out.push_back(std::strtod(json.c_str() + i, &end));
      i = end - json.c_str() - 1;
    }
  }
  return out;
}

std::string text(const std::string& json, const std::string& key) {
  size_t at = json.find(':', json.find("\"" + key + "\""));
  size_t a = json.find('"', at) + 1;
  return json.substr(a, json.find('"', a) - a);
}

std::string mode(franka::RobotMode m) {
  switch (m) {
    case franka::RobotMode::kOther: return "Other";
    case franka::RobotMode::kIdle: return "Idle";
    case franka::RobotMode::kMove: return "Move";
    case franka::RobotMode::kGuiding: return "Guiding";
    case franka::RobotMode::kReflex: return "Reflex";
    case franka::RobotMode::kUserStopped: return "UserStopped";
    case franka::RobotMode::kAutomaticErrorRecovery: return "AutomaticErrorRecovery";
  }
  return "?";
}

// libfranka's Errors as the names of the bits set: its string form is a JSON list of them.
std::string errors(const franka::Errors& e) { return static_cast<std::string>(e); }

std::string snapshot(const franka::RobotState& s) {
  return "{\"mode\": " + quote(mode(s.robot_mode)) + ", \"current_errors\": " +
         errors(s.current_errors) + ", \"last_motion_errors\": " + errors(s.last_motion_errors) +
         ", \"joint_collision\": " + arr(s.joint_collision) +
         ", \"cartesian_collision\": " + arr(s.cartesian_collision) + "}";
}

std::string failure(const std::string& type, const std::exception& e) {
  return type + ": " + e.what();
}

Vec7 law(const Vec7& q, const Vec7& dq, const Vec7& goal) {
  Vec7 tau;
  for (int i = 0; i < 7; ++i) tau[i] = kK[i] * (goal[i] - q[i]) - kD[i] * dq[i];
  return tau;
}

// fci_contact_libfranka_client.py's motion(): the law toward start + offset, the goal moving at
// kRate, `steps` commands counted from the first state that moved, then the finish. Returns its
// report entry [outcome, commands sent, peak contact flag, O_F_ext_hat_K z at the end].
std::string press(franka::Robot& robot, const Vec7& offset, int steps,
                  std::vector<std::string>* states = nullptr) {
  int sent = 0, counted = 0;
  double contact = 0.0, fz = NAN, peak = 0.0;
  for (double o : offset) peak = std::max(peak, std::abs(o));
  bool started = false;
  Vec7 start{};
  std::string outcome = "completed";
  try {
    robot.control(
        [&](const franka::RobotState& s, franka::Duration) -> franka::Torques {
          if (states != nullptr) {
            states->push_back("[" + num(s.time.toMSec()) + ", " + arr(s.q) + ", " + arr(s.dq) +
                              ", " + arr(s.tau_J) + ", " + arr(s.O_T_EE) + ", " +
                              arr(s.O_F_ext_hat_K) + ", " + num(s.m_ee) + "]");
          }
          for (double c : s.cartesian_contact) contact = std::max(contact, c);
          for (double c : s.joint_contact) contact = std::max(contact, c);
          fz = s.O_F_ext_hat_K[2];
          if (!started) start = s.q, started = true;
          if (counted >= steps) return franka::MotionFinished(franka::Torques(Vec7{}));
          if (counted || s.q != start) ++counted;
          double f = std::min(1.0, (counted + 1) * 1e-3 * kRate / peak);
          Vec7 goal;
          for (int i = 0; i < 7; ++i) goal[i] = start[i] + offset[i] * f;
          ++sent;
          return franka::Torques(law(s.q, s.dq, goal));
        },
        true, franka::kMaxCutoffFrequency);  // libfranka's rate limiter, no filter (#134)
  } catch (const franka::ControlException& e) {
    outcome = failure("ControlException", e);
  } catch (const franka::CommandException& e) {
    outcome = failure("CommandException", e);
  }
  return "[" + quote(outcome) + ", " + std::to_string(sent) + ", " + num(contact) + ", " + num(fz) +
         "]";
}

int torque(const std::string& host, const std::string& out, int steps) {
  franka::Robot robot(host, franka::RealtimeConfig::kIgnore);  // no realtime kernel here
  std::vector<std::string> states;
  std::string first = press(robot, {0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0}, steps, &states);
  std::string second = press(robot, {0.0, -0.1, 0.0, 0.0, 0.0, 0.0, 0.0}, steps, &states);
  std::ofstream f(out);
  f << "{\"moves\": [" << first << ", " << second << "],\n \"states\": [\n";
  for (size_t i = 0; i < states.size(); ++i) f << (i ? ",\n" : "") << states[i];
  f << "]}\n";
  return 0;
}

int contact(const std::string& host, const std::string& out, const std::string& json) {
  std::vector<double> t = numbers(json, "thresholds");
  int steps = static_cast<int>(numbers(json, "steps").at(0));
  if (t.size() != 26) throw std::runtime_error("thresholds: 7, 7, 6, 6 values");
  std::array<double, 7> lt, ut;
  std::array<double, 6> lf, uf;
  std::copy(t.begin(), t.begin() + 7, lt.begin());
  std::copy(t.begin() + 7, t.begin() + 14, ut.begin());
  std::copy(t.begin() + 14, t.begin() + 20, lf.begin());
  std::copy(t.begin() + 20, t.begin() + 26, uf.begin());
  const Vec7 kPress{0.0, 0.12, 0.0, 0.0, 0.0, 0.0, 0.0}, kLift{0.0, -0.15, 0.0, 0.0, 0.0, 0.0, 0.0},
      kAgain{0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  auto robot = std::make_unique<franka::Robot>(host, franka::RealtimeConfig::kIgnore);
  robot->setCollisionBehavior(lt, ut, lf, uf);
  std::ostringstream r;
  r << "{\"press\": " << press(*robot, kPress, steps);
  franka::RobotState after = robot->readOnce();
  r << ", \"after_press\": " << snapshot(after);
  if (after.robot_mode == franka::RobotMode::kReflex) {
    r << ", \"before_recovery\": " << press(*robot, kLift, 10);
    robot->automaticErrorRecovery();
    r << ", \"after_recovery\": " << snapshot(robot->readOnce());
  }
  r << ", \"lift\": " << press(*robot, kLift, 1500);
  robot.reset();
  robot = std::make_unique<franka::Robot>(host, franka::RealtimeConfig::kIgnore);
  r << ", \"reconnect\": " << snapshot(robot->readOnce());
  r << ", \"again\": " << press(*robot, kAgain, 500) << "}\n";
  std::ofstream(out) << r.str();
  return 0;
}

// fci_limits_libfranka_client.py's move(): one value per period, the last one the finish.
std::string move(franka::Robot& robot, const std::string& kind, int joint,
                 const std::vector<double>& values, bool limit_rate) {
  size_t k = 0;
  bool first = true;
  Vec7 q0{};
  std::array<double, 3> axis{};
  auto begin = [&](const franka::RobotState& s) {
    if (first) {
      q0 = s.q;
      axis = {s.O_T_EE[8], s.O_T_EE[9], s.O_T_EE[10]};  // column-major: the z column
      first = false;
    }
  };
  std::string outcome = "completed";
  try {
    if (kind == "position") {
      robot.control(
          [&](const franka::RobotState& s, franka::Duration) -> franka::JointPositions {
            begin(s);
            Vec7 q = q0;
            q[joint] += values[k];
            franka::JointPositions c(q);
            return ++k == values.size() ? franka::MotionFinished(c) : c;
          },
          franka::ControllerMode::kJointImpedance, false, franka::kMaxCutoffFrequency);
    } else if (kind == "velocity") {
      robot.control(
          [&](const franka::RobotState& s, franka::Duration) -> franka::JointVelocities {
            begin(s);
            Vec7 dq{};
            dq[joint] = values[k];
            franka::JointVelocities c(dq);
            return ++k == values.size() ? franka::MotionFinished(c) : c;
          },
          franka::ControllerMode::kJointImpedance, false, franka::kMaxCutoffFrequency);
    } else if (kind == "torque") {
      robot.control(
          [&](const franka::RobotState& s, franka::Duration) -> franka::Torques {
            begin(s);
            Vec7 tau{};
            tau[joint] = values[k];
            franka::Torques c(tau);
            return ++k == values.size() ? franka::MotionFinished(c) : c;
          },
          limit_rate, franka::kMaxCutoffFrequency);
    } else {
      robot.control(
          [&](const franka::RobotState& s, franka::Duration) -> franka::CartesianVelocities {
            begin(s);
            double x = values[k];
            franka::CartesianVelocities c(
                std::array<double, 6>{0.0, 0.0, 0.0, x * axis[0], x * axis[1], x * axis[2]});
            return ++k == values.size() ? franka::MotionFinished(c) : c;
          },
          franka::ControllerMode::kJointImpedance, false, franka::kMaxCutoffFrequency);
    }
  } catch (const franka::ControlException& e) {
    outcome = failure("ControlException", e);
  } catch (const franka::CommandException& e) {
    outcome = failure("CommandException", e);
  }
  return "[" + quote(outcome) + ", " + std::to_string(k) + "]";
}

std::string hold(franka::Robot& robot) {
  int k = 0;
  Vec7 q0{};
  try {
    robot.control(
        [&](const franka::RobotState& s, franka::Duration) -> franka::JointPositions {
          if (k == 0) q0 = s.q;
          franka::JointPositions c(q0);
          return ++k == kHold ? franka::MotionFinished(c) : c;
        },
        franka::ControllerMode::kJointImpedance, false, franka::kMaxCutoffFrequency);
    return quote("completed");
  } catch (const franka::Exception& e) {
    return quote(failure("Exception", e));
  }
}

int limits(const std::string& host, const std::string& out, const std::string& json) {
  std::string kind = text(json, "kind");
  std::vector<double> j = numbers(json, "joint");
  std::vector<double> values = numbers(json, "values");
  const bool limit_rate = json.find("\"limit_rate\": true") != std::string::npos;
  franka::Robot robot(host, franka::RealtimeConfig::kIgnore);
  std::ostringstream r;
  r << "{\"move\": "
    << move(robot, kind, j.empty() ? 0 : static_cast<int>(j[0]), values, limit_rate);
  franka::RobotState after = robot.readOnce();
  r << ", \"after_move\": " << snapshot(after);
  if (after.robot_mode == franka::RobotMode::kReflex) {
    robot.automaticErrorRecovery();
    r << ", \"after_recovery\": " << snapshot(robot.readOnce());
  }
  r << ", \"next\": " << hold(robot);
  r << ", \"after_next\": " << snapshot(robot.readOnce()) << "}\n";
  std::ofstream(out) << r.str();
  return 0;
}


// fci_feedback_libfranka_client.py's FIELDS, in its order: every numeric RobotState field.
#define FEEDBACK_FIELDS(X)                                                                       \
  X(O_T_EE) X(O_T_EE_d) X(F_T_EE) X(F_T_NE) X(NE_T_EE) X(EE_T_K) X(m_ee) X(I_ee) X(F_x_Cee)     \
  X(m_load) X(I_load) X(F_x_Cload) X(m_total) X(I_total) X(F_x_Ctotal) X(elbow) X(elbow_d)       \
  X(elbow_c) X(delbow_c) X(ddelbow_c) X(tau_J) X(tau_J_d) X(dtau_J) X(q) X(q_d) X(dq) X(dq_d)    \
  X(ddq_d) X(joint_contact) X(cartesian_contact) X(joint_collision) X(cartesian_collision)       \
  X(tau_ext_hat_filtered) X(O_F_ext_hat_K) X(K_F_ext_hat_K) X(O_dP_EE_d) X(O_ddP_O) X(O_T_EE_c)  \
  X(O_dP_EE_c) X(O_ddP_EE_c) X(theta) X(dtheta) X(control_command_success_rate)

void put(std::vector<double>& row, double x) { row.push_back(x); }
template <size_t N>
void put(std::vector<double>& row, const std::array<double, N>& a) {
  row.insert(row.end(), a.begin(), a.end());
}
size_t size_of(double) { return 1; }
template <size_t N>
size_t size_of(const std::array<double, N>&) { return N; }

struct Recorder {
  std::vector<double> rows;
  std::vector<std::string> phases, events;
  std::string last;
  void operator()(const franka::RobotState& s, const std::string& phase) {
    double ms = static_cast<double>(s.time.toMSec());
    rows.push_back(ms);
#define PUT(f) put(rows, s.f);
    FEEDBACK_FIELDS(PUT)
#undef PUT
    phases.push_back(phase);
    std::string event = quote(mode(s.robot_mode)) + ", \"current_errors\": " +
                        errors(s.current_errors) + ", \"last_motion_errors\": " +
                        errors(s.last_motion_errors);
    if (event != last) {
      events.push_back("{\"time_ms\": " + num(ms) + ", \"phase\": " + quote(phase) +
                       ", \"mode\": " + event + "}");
      last = event;
    }
  }
};

// A joint motion (the swing: joints 1 and 7 by 0.05 rad; after a reflex, the lift) on a raised cosine over 400 ms from the first q_d,
// then 100 ms at the goal; the time counts states since the arm first moved.
const Vec7 kSwing{0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.05};  // joints 1 and 7: the hand stays level
const Vec7 kLift{0.0, -0.05, 0.0, 0.0, 0.0, 0.0, 0.0};   // joint 2 back: the hand up
std::string swing_motion(franka::Robot& robot, Recorder& rec, const std::string& phase,
                         const Vec7& amplitude) {
  constexpr int kSwingMs = 400;
  try {
    bool started = false;
    int moved = 0;
    Vec7 start{}, q0{};
    robot.control(
        [&](const franka::RobotState& s, franka::Duration) -> franka::JointPositions {
          rec(s, phase);
          if (!started) start = s.q_d, q0 = s.q, started = true;
          if (moved || s.q != q0) ++moved;
          double tm = std::min(moved + 1, kSwingMs);
          Vec7 goal;
          for (int i = 0; i < 7; ++i)
            goal[i] = start[i] + amplitude[i] * 0.5 * (1 - std::cos(M_PI * tm / kSwingMs));
          franka::JointPositions c(goal);
          return moved + 1 >= kSwingMs + 100 ? franka::MotionFinished(c) : c;
        },
        franka::ControllerMode::kJointImpedance, false, franka::kMaxCutoffFrequency);
    return "completed";
  } catch (const franka::Exception& e) {
    return failure("Exception", e);
  }
}

int feedback(const std::string& host, const std::string& out, const std::string& json) {
  std::vector<double> t = numbers(json, "thresholds"), ne = numbers(json, "NE_T_EE");
  int steps = static_cast<int>(numbers(json, "steps").at(0));
  if (t.size() != 26 || ne.size() != 16) throw std::runtime_error("thresholds 26, NE_T_EE 16");
  std::array<double, 7> lt, ut;
  std::array<double, 6> lf, uf;
  std::copy(t.begin(), t.begin() + 7, lt.begin());
  std::copy(t.begin() + 7, t.begin() + 14, ut.begin());
  std::copy(t.begin() + 14, t.begin() + 20, lf.begin());
  std::copy(t.begin() + 20, t.begin() + 26, uf.begin());
  std::array<double, 16> ne_t_ee;
  std::copy(ne.begin(), ne.end(), ne_t_ee.begin());
  franka::Robot robot(host, franka::RealtimeConfig::kIgnore);
  robot.setCollisionBehavior(lt, ut, lf, uf);
  robot.setEE(ne_t_ee);
  Recorder rec;
  rec(robot.readOnce(), "idle");
  std::string swing = swing_motion(robot, rec, "swing", kSwing);
  // The press: fci_contact_libfranka_client.py's law toward joint 2 + 0.12 at kRate.
  std::string pressed = "completed";
  try {
    const Vec7 kPress{0.0, 0.12, 0.0, 0.0, 0.0, 0.0, 0.0};
    bool started = false;
    int counted = 0;
    Vec7 start{};
    robot.control(
        [&](const franka::RobotState& s, franka::Duration) -> franka::Torques {
          rec(s, "press");
          if (!started) start = s.q, started = true;
          if (counted >= steps) return franka::MotionFinished(franka::Torques(Vec7{}));
          if (counted || s.q != start) ++counted;
          double f = std::min(1.0, (counted + 1) * 1e-3 * kRate / 0.12);
          Vec7 goal;
          for (int i = 0; i < 7; ++i) goal[i] = start[i] + kPress[i] * f;
          return franka::Torques(law(s.q, s.dq, goal));
        },
        true, franka::kMaxCutoffFrequency);  // libfranka's rate limiter, no filter (#134)
  } catch (const franka::Exception& e) {
    pressed = failure("Exception", e);
  }
  franka::RobotState after = robot.readOnce();
  rec(after, "idle");
  std::string again;
  if (after.robot_mode == franka::RobotMode::kReflex) {  // recover, then the swing again
    robot.automaticErrorRecovery();
    rec(robot.readOnce(), "idle");
    again = swing_motion(robot, rec, "again", kLift);
    after = robot.readOnce();
    rec(after, "idle");
  }
  // libfranka's Model at that state, then at each of the case's q and dq in it.
  std::vector<double> mq = numbers(json, "model_q"), mdq = numbers(json, "model_dq");
  franka::Model model = robot.loadModel();
  std::ostringstream m;
  m << "{\"m_total\": " << num(after.m_total) << ", \"F_x_Ctotal\": " << arr(after.F_x_Ctotal)
    << ", \"I_total\": " << arr(after.I_total) << ", \"O_ddP_O\": " << arr(after.O_ddP_O)
    << ", \"F_T_EE\": " << arr(after.F_T_EE) << ", \"samples\": [";
  for (size_t k = 0; k <= mq.size() / 7; ++k) {
    if (k > 0) {
      std::copy(mq.begin() + 7 * (k - 1), mq.begin() + 7 * k, after.q.begin());
      std::copy(mdq.begin() + 7 * (k - 1), mdq.begin() + 7 * k, after.dq.begin());
    }
    m << (k ? ",\n  " : "") << "{\"q\": " << arr(after.q) << ", \"dq\": " << arr(after.dq)
      << ", \"mass\": " << arr(model.mass(after)) << ", \"coriolis\": "
      << arr(model.coriolis(after)) << ", \"gravity\": " << arr(model.gravity(after))
      << ", \"zero_jacobian\": "
      << arr(model.zeroJacobian(franka::Frame::kEndEffector, after)) << "}";
  }
  m << "]}";
  std::ofstream bin(out + ".bin", std::ios::binary);
  bin.write(reinterpret_cast<const char*>(rec.rows.data()),
            static_cast<std::streamsize>(rec.rows.size() * sizeof(double)));
  franka::RobotState shape{};
  std::ostringstream r;
  r << "{\"fields\": [";
  bool first = true;
#define NAME(f) \
  r << (first ? "" : ", ") << "[" << quote(#f) << ", " << size_of(shape.f) << "]", first = false;
  FEEDBACK_FIELDS(NAME)
#undef NAME
  r << "],\n \"swing\": " << quote(swing) << ", \"press\": " << quote(pressed);
  if (!again.empty()) r << ", \"again\": " << quote(again);
  r
    << ",\n \"events\": [";
  for (size_t i = 0; i < rec.events.size(); ++i) r << (i ? ",\n  " : "") << rec.events[i];
  r << "],\n \"phase\": [";
  for (size_t i = 0; i < rec.phases.size(); ++i) r << (i ? ", " : "") << quote(rec.phases[i]);
  r << "],\n \"model\": " << m.str() << "}\n";
  std::ofstream(out) << r.str();
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 5) {
    std::cerr << "usage: fci_libfranka092_client torque|contact|limits|feedback <host> <out.json> <arg>\n";
    return 2;
  }
  std::string what = argv[1];
  if (what == "torque") return torque(argv[2], argv[3], std::atoi(argv[4]));
  if (what == "contact") return contact(argv[2], argv[3], argv[4]);
  if (what == "limits") return limits(argv[2], argv[3], argv[4]);
  if (what == "feedback") return feedback(argv[2], argv[3], argv[4]);
  std::cerr << "unknown mode " << what << "\n";
  return 2;
}
