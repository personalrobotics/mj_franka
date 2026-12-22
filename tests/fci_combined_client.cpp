// A libfranka client that runs motion generators with an external torque (#97):
// robot.control(torque_callback, motion_callback), libfranka's defaults (its limit_rate and
// cutoff_frequency defaults), against an arm served by mj_franka.fci_franky_sim. It includes
// nothing from mj_franka and calls libfranka's public API only, so one source builds against
// libfranka 0.9.2 (the Panda, protocol v5: tests/build_fci_libfranka092_client.sh) and 0.21.3
// (the FR3, protocol v10: tests/fr3_hardware/CMakeLists.txt).
//
//   fci_combined_client <host> <out.json> panda|fr3 [basis]
//
// The torque callback is libfranka's joint_impedance_control law, K (q_d - q) - D dq plus
// franka::Model's Coriolis, on the desired joints the robot reports. The Moves, in order, each from
// where the last left the arm:
//   position             joint positions q0 + A sin^2 over 1.5 s, held 0.5 s; the generator
//                        finishes (franka::MotionFinished from the motion callback)
//   cartesian_pose       the pose moved 5 cm along y by sin^2 over 1.5 s, held 0.5 s; the law
//                        finishes (franka::MotionFinished from the torque callback)
//   cartesian_velocity   a twist pulse over 1 s, then 0.5 s at rest; the generator finishes
//   velocity             a joint velocity pulse over 1 s, then 0.5 s at rest; the law finishes.
//                        Under protocol v5 (the Panda) the server does not serve it, and aborts
//                        it at its first nonzero velocity (docs/fci.md)
//   torque               torque control alone (robot.control(torque_callback)): the same law on
//                        the joints the Move started at, q0, for 1000 periods; the law finishes
// After a Move that throws, automaticErrorRecovery(). Writes, per Move, its name, its outcome
// ("completed" or the exception), how many times each callback ran, and whether a recovery after
// it succeeded.
//
// With basis (#134), one Move instead: "hold", a joint position generator holding the first
// state's q_d for 500 periods (the generator finishes) with the same law, its rate limiter on and
// the default 100 Hz filter, set explicitly (0.9.2's defaults; 0.21.3 defaults to the limiter
// off), so its limiter starts from the first state's tau_J_d; that tau_J_d is written too.
#include <franka/exception.h>
#include <franka/lowpass_filter.h>
#include <franka/model.h>
#include <franka/robot.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

namespace {

using Vec7 = std::array<double, 7>;
const Vec7 kK{600, 600, 600, 600, 250, 150, 50};  // libfranka's joint_impedance_control
const Vec7 kD{50, 50, 50, 50, 30, 25, 15};
constexpr int kMove = 1500, kRest = 500;
const double kPi = std::acos(-1.0);

double s2(int k, int n) {  // sin^2(pi/2 min(k, n) / n): 0 to 1
  const double s = std::sin(kPi / 2 * std::min(k, n) / n);
  return s * s;
}
double pulse(int k) {  // sin^2(pi k / 1000) for 1000 periods, then 0
  if (k >= 1000) return 0.0;
  const double s = std::sin(kPi * k / 1000);
  return s * s;
}

struct Move {
  std::string name, outcome;
  int motion_calls = 0, control_calls = 0;
  std::string recovery = "none";  // after a Move that threw: "recovered" or the exception
  Vec7 tau_J_d0{};                // the first state's tau_J_d (basis mode)
};

// One Move: the law, finishing at the last period if law_finishes, and the generator, whose
// command for period k make(k, first state) gives, finishing at the last period otherwise.
// limited: the limiter on and the default filter, set explicitly; otherwise libfranka's defaults.
template <class T>
Move run(franka::Robot &robot, franka::Model &model, const std::string &name, int n,
         bool law_finishes, std::function<T(int, const franka::RobotState &)> make,
         bool limited = false) {
  Move m{name, "completed"};
  franka::RobotState first;
  auto control = [&](const franka::RobotState &s, franka::Duration) -> franka::Torques {
    const int k = m.control_calls++;
    const std::array<double, 7> coriolis = model.coriolis(s);
    Vec7 tau;
    for (int j = 0; j < 7; ++j)
      tau[j] = kK[j] * (s.q_d[j] - s.q[j]) - kD[j] * s.dq[j] + coriolis[j];
    franka::Torques out(tau);
    return law_finishes && k >= n - 1 ? franka::MotionFinished(out) : out;
  };
  auto motion = [&](const franka::RobotState &s, franka::Duration) -> T {
    const int k = m.motion_calls++;
    if (k == 0) first = s, m.tau_J_d0 = s.tau_J_d;
    T out = make(k, first);
    return !law_finishes && k >= n - 1 ? franka::MotionFinished(out) : out;
  };
  try {
    if (limited)
      robot.control(control, motion, true, franka::kDefaultCutoffFrequency);
    else
      robot.control(control, motion);
  } catch (const franka::Exception &e) {
    m.outcome = e.what();
  }
  return m;
}

// Torque control alone: the law on the Move's first joints, finishing at period n.
Move torque(franka::Robot &robot, franka::Model &model, int n) {
  Move m{"torque", "completed"};
  franka::RobotState first;
  auto control = [&](const franka::RobotState &s, franka::Duration) -> franka::Torques {
    const int k = m.control_calls++;
    if (k == 0) first = s;
    const std::array<double, 7> coriolis = model.coriolis(s);
    Vec7 tau;
    for (int j = 0; j < 7; ++j)
      tau[j] = kK[j] * (first.q[j] - s.q[j]) - kD[j] * s.dq[j] + coriolis[j];
    franka::Torques out(tau);
    return k >= n - 1 ? franka::MotionFinished(out) : out;
  };
  try {
    robot.control(control);
  } catch (const franka::Exception &e) {
    m.outcome = e.what();
  }
  return m;
}

void recover(franka::Robot &robot, Move &m) {
  if (m.outcome == "completed") return;
  try {
    robot.automaticErrorRecovery();
    m.recovery = "recovered";
  } catch (const franka::Exception &e) {
    m.recovery = e.what();
  }
}

}  // namespace

int main(int argc, char **argv) {
  const bool basis = argc == 5 && std::string(argv[4]) == "basis";
  if (argc != 4 && !basis) {
    std::fprintf(stderr, "usage: fci_combined_client <host> <out.json> panda|fr3 [basis]\n");
    return 2;
  }
  std::vector<Move> moves;
  try {
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);  // no realtime kernel here
    franka::Model model = robot.loadModel();
    const int n = kMove + kRest;
    if (basis) {
      moves.push_back(run<franka::JointPositions>(
          robot, model, "hold", kRest, false,
          [](int, const franka::RobotState &s0) { return franka::JointPositions(s0.q_d); },
          true));
      recover(robot, moves.back());
    } else {
      moves.push_back(run<franka::JointPositions>(
          robot, model, "position", n, false, [](int k, const franka::RobotState &s0) {
            const Vec7 a{0.0, 0.1, 0.0, -0.1, 0.0, 0.1, 0.1};
            Vec7 q;
            for (int j = 0; j < 7; ++j) q[j] = s0.q_d[j] + s2(k + 1, kMove) * a[j];
            return franka::JointPositions(q);
          }));
      moves.push_back(run<franka::CartesianPose>(
          robot, model, "cartesian_pose", n, true, [](int k, const franka::RobotState &s0) {
            std::array<double, 16> t = s0.O_T_EE_c;
            t[13] += 0.05 * s2(k + 1, kMove);
            return franka::CartesianPose(t);
          }));
      moves.push_back(run<franka::CartesianVelocities>(
          robot, model, "cartesian_velocity", 1000 + kRest, false,
          [](int k, const franka::RobotState &) {
            const double p = pulse(k);
            return franka::CartesianVelocities(
                std::array<double, 6>{0.05 * p, 0.0, -0.05 * p, 0.0, 0.0, 0.1 * p});
          }));
      moves.push_back(run<franka::JointVelocities>(
          robot, model, "velocity", 1000 + kRest, true, [](int k, const franka::RobotState &) {
            const double p = pulse(k);
            return franka::JointVelocities(Vec7{0.1 * p, 0.0, 0.0, -0.1 * p, 0.0, 0.0, 0.2 * p});
          }));
      recover(robot, moves.back());
      moves.push_back(torque(robot, model, 1000));
      recover(robot, moves.back());
    }
  } catch (const franka::Exception &e) {
    moves.push_back({"connect", e.what()});
  }
  std::ofstream out(argv[2]);
  out << "{\"moves\": [";
  auto clean = [](const std::string &text) {
    std::string o;
    for (char c : text) o += c == '"' || c == '\\' ? ' ' : c == '\n' ? ' ' : c;
    return o;
  };
  for (size_t i = 0; i < moves.size(); ++i) {
    out << (i ? ", " : "") << "{\"name\": \"" << moves[i].name << "\", \"outcome\": \""
        << clean(moves[i].outcome) << "\", \"motion_calls\": " << moves[i].motion_calls
        << ", \"control_calls\": " << moves[i].control_calls << ", \"recovery\": \""
        << clean(moves[i].recovery) << "\"";
    if (basis) {
      out << ", \"tau_J_d0\": [";
      for (int j = 0; j < 7; ++j) {
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.17g", moves[i].tau_J_d0[j]);
        out << (j ? ", " : "") << buf;
      }
      out << "]";
    }
    out << "}";
  }
  out << "]}\n";
  return moves.empty() || moves.front().name == "connect" ? 1 : 0;
}
