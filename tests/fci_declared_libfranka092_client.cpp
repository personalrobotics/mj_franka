// The libfranka 0.9.2 client (robot protocol v5, the Panda's) for tests/test_fci_declared.py
// (#98): setFilters, which libfranka 0.9.2 still has (deprecated) and franky does not expose. It
// includes nothing from mj_franka and calls libfranka's public API only. Built and linked as
// tests/fci_libfranka092_client.cpp is (tests/build_fci_libfranka092_client.sh).
//
//   fci_declared_libfranka092_client <host> <out.json> filters|none <steps>
//
// Sets collision thresholds of 100 N m and 100 N; with "filters", calls setFilters twice; then
// holds: a zero joint velocity Move under the internal joint impedance controller, rate limiting
// and the low-pass filter off, finished after `steps` commands counted from the first state that
// moved (so the count does not depend on how many paused states the client answered). Writes
// {"filters": [result, ...], "hold": result, "sent": commands sent}, each result "ok" or the
// exception.

#include <franka/exception.h>
#include <franka/lowpass_filter.h>
#include <franka/robot.h>

#include <array>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

std::string quote(const std::string& s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c == '\n' ? ' ' : c;
  }
  return out + "\"";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 5 || (std::string(argv[3]) != "filters" && std::string(argv[3]) != "none")) {
    std::cerr << "usage: fci_declared_libfranka092_client <host> <out.json> filters|none <steps>\n";
    return 2;
  }
  const std::string host = argv[1], out = argv[2];
  const bool filters = std::string(argv[3]) == "filters";
  const int steps = std::atoi(argv[4]);
  franka::Robot robot(host, franka::RealtimeConfig::kIgnore);  // no realtime kernel here
  robot.setCollisionBehavior({100, 100, 100, 100, 100, 100, 100},
                             {100, 100, 100, 100, 100, 100, 100}, {100, 100, 100, 100, 100, 100},
                             {100, 100, 100, 100, 100, 100});
  std::vector<std::string> set;
  for (int i = 0; filters && i < 2; ++i) {
    try {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      robot.setFilters(100.0, 100.0, 100.0, 100.0, 100.0);
#pragma GCC diagnostic pop
      set.push_back("ok");
    } catch (const franka::Exception& e) {
      set.push_back(std::string("Exception: ") + e.what());
    }
  }
  int sent = 0, counted = 0;
  bool started = false;
  std::array<double, 7> start{};
  std::string hold = "ok";
  try {
    robot.control(
        [&](const franka::RobotState& s, franka::Duration) -> franka::JointVelocities {
          franka::JointVelocities zero{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
          if (!started) start = s.q, started = true;
          if (counted >= steps) return franka::MotionFinished(zero);
          if (counted || s.q != start) ++counted;
          ++sent;
          return zero;
        },
        franka::ControllerMode::kJointImpedance, false, franka::kMaxCutoffFrequency);
  } catch (const franka::Exception& e) {
    hold = std::string("Exception: ") + e.what();
  }
  std::ofstream f(out);
  f << "{\"filters\": [";
  for (size_t i = 0; i < set.size(); ++i) f << (i ? ", " : "") << quote(set[i]);
  f << "], \"hold\": " << quote(hold) << ", \"sent\": " << sent << "}\n";
  return 0;
}
