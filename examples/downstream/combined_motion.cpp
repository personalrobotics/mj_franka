// A motion generator and an external torque law in one motion (docs/motion.md, "With an external
// torque"; issue #97): libfranka's joint_impedance_control example, natively. The C++ counterpart
// of examples/combined_motion.py: the same cases and formulas.
//
//   combined_motion [--robot panda|fr3] [--out DIR]
//
// Cases, each a motion with an external torque, libfranka's defaults (100 Hz cutoff, the rate
// limiters on), JointImpedanceLaw (the example's gains, toward the desired joints q_d) plus
// Coriolis, and no feedforward:
//   circle    libfranka's example: from its q_goal, a Cartesian pose motion that moves the end
//             effector around a 5 cm circle in the y-z plane, accelerating to 0.25 m/s over 2 s,
//             for 20 s, then slowing for 2 s, ended by the generator (franka::MotionFinished)
//   position  examples/joint_motion.py's position motion from home, with the same law
// Prints one line per case. With --out, writes each case's trace to DIR/combined-<robot>-<case>.bin:
// per period, float64 in native byte order, the published command (16 values for the circle, 7
// for the position case), q_d, dq_d, q, dq, the published torque and the applied torque (7 each).
// tests/test_combined_motion.py compares them with Python's, bitwise. Exits 1 unless each case
// finishes.
#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/motion.hpp>
#include <mj_franka/torque_law.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numbers>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

// libfranka's joint_impedance_control: its start, and its circle.
constexpr std::array<double, 7> kGoal{0, -std::numbers::pi / 4, 0, -3 * std::numbers::pi / 4,
                                      0, std::numbers::pi / 2, std::numbers::pi / 4};
constexpr double kRadius = 0.05, kMaxSpeed = 0.25, kAccelerationTime = 2.0, kRunTime = 20.0;

// The example's pose callback, period by period from the initial pose (column-major), until it
// returns franka::MotionFinished: the last row.
std::vector<double> circle(const std::array<double, 16> &initial) {
  std::vector<double> out;
  double time = 0.0, speed = 0.0, angle = 0.0;
  for (int k = 0;; ++k) {
    const double period = k == 0 ? 0.0 : 0.001;
    time += period;
    if (speed < kMaxSpeed && time < kRunTime)
      speed += period * std::fabs(kMaxSpeed / kAccelerationTime);
    if (speed > 0.0 && time > kRunTime) speed -= period * std::fabs(kMaxSpeed / kAccelerationTime);
    speed = std::fmax(speed, 0.0);
    speed = std::fmin(speed, kMaxSpeed);
    angle += period * speed / std::fabs(kRadius);
    if (angle > 2 * std::numbers::pi) angle -= 2 * std::numbers::pi;
    std::array<double, 16> pose = initial;
    pose[13] += kRadius * (1 - std::cos(angle));
    pose[14] += kRadius * std::sin(angle);
    out.insert(out.end(), pose.begin(), pose.end());
    if (time >= kRunTime + kAccelerationTime) return out;
  }
}

// examples/joint_motion.py's position motion.
std::vector<double> position_commands(const std::array<double, 7> &q0) {
  constexpr std::array<double, 7> amplitude{0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3};
  constexpr int move = 1500, hold = 1000;
  std::vector<double> out;
  for (int k = 1; k <= move + hold; ++k) {
    const double s = std::sin(std::numbers::pi * std::min(k, move) / move / 2);
    for (int j = 0; j < 7; ++j) out.push_back(q0[j] + s * s * amplitude[j]);
  }
  return out;
}

template <class P>
void write(const std::string &path, const std::vector<P> &trace, int width) {
  std::FILE *f = std::fopen(path.c_str(), "wb");
  if (!f) {
    std::fprintf(stderr, "cannot write %s\n", path.c_str());
    std::exit(1);
  }
  for (const P &p : trace) {
    std::fwrite(p.published.data(), sizeof(double), width, f);
    for (const auto *a : {&p.q_d, &p.dq_d, &p.q, &p.dq, &p.tau_published, &p.tau})
      std::fwrite(a->data(), sizeof(double), 7, f);
  }
  std::fclose(f);
}

template <class P>
double tracking(const std::vector<P> &trace) {  // max |q_d - q| (rad)
  double e = 0.0;
  for (const P &p : trace)
    for (int j = 0; j < 7; ++j) e = std::max(e, std::abs(p.q_d[j] - p.q[j]));
  return e;
}

}  // namespace

int main(int argc, char **argv) {
  std::string robot = "panda", out;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--robot") == 0 && i + 1 < argc) robot = argv[++i];
    else if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) out = argv[++i];
    else robot.clear();
  }
  if (robot != "panda" && robot != "fr3") {
    std::fprintf(stderr, "usage: combined_motion [--robot panda|fr3] [--out DIR]\n");
    return 2;
  }
  char err[1000] = "";
  mjModel *m = mj_loadXML(robot == "fr3" ? MJF_FR3_XML : MJF_PANDA_XML, nullptr, err, sizeof err);
  if (!m) {
    std::fprintf(stderr, "cannot load the model: %s\n", err);
    return 1;
  }
  const mjf::PandaModel panda(m, robot == "fr3" ? mjf::PandaConfig::fr3()
                                                : mjf::PandaConfig::panda());
  mjData *d = mj_makeData(m);
  mjf::JointImpedanceLaw law;
  bool ok = true;

  {  // circle
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    for (int j = 0; j < 7; ++j) d->qpos[panda.qadr[j]] = kGoal[j];
    mj_forward(m, d);
    mjf::CartesianConfig c;
    c.external_torque = true;
    mjf::CartesianMotion motion(panda, c, law);
    motion.start(d);
    const std::vector<double> poses = circle(motion.O_T_EE_c());
    const int n = static_cast<int>(poses.size() / 16);
    const std::vector<double> targets(7 * static_cast<size_t>(n), 0.0);
    std::vector<mjf::CartesianPeriod> trace;
    motion.run(d, poses.data(), n, nullptr, targets.data(), mjf::MotionFinish::kGenerator, &trace);
    const bool done = motion.status() == mjf::MotionStatus::kFinished;
    std::printf("%s circle: %zu periods, %s%s%s; max |q_d - q| %.4f rad\n", robot.c_str(),
                trace.size(), mjf::to_string(motion.status()),
                done ? "" : ": ", done ? "" : motion.reason().c_str(), tracking(trace));
    ok = ok && done;
    if (!out.empty()) write(out + "/combined-" + robot + "-circle.bin", trace, 16);
  }
  {  // position
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    std::array<double, 7> q0;
    for (int j = 0; j < 7; ++j) q0[j] = d->qpos[panda.qadr[j]];
    mjf::MotionConfig c;
    c.external_torque = true;
    mjf::Motion motion(panda, c, law);
    motion.start(d);
    const std::vector<double> commands = position_commands(q0);
    const int n = static_cast<int>(commands.size() / 7);
    const std::vector<double> targets(7 * static_cast<size_t>(n), 0.0);
    std::vector<mjf::MotionPeriod> trace;
    motion.run(d, commands.data(), targets.data(), n, mjf::MotionFinish::kGenerator, &trace);
    const bool done = motion.status() == mjf::MotionStatus::kFinished;
    std::printf("%s position: %zu periods, %s%s%s; max |q_d - q| %.4f rad\n", robot.c_str(),
                trace.size(), mjf::to_string(motion.status()),
                done ? "" : ": ", done ? "" : motion.reason().c_str(), tracking(trace));
    ok = ok && done;
    if (!out.empty()) write(out + "/combined-" + robot + "-position.bin", trace, 7);
  }
  mj_deleteData(d);
  mj_deleteModel(m);
  return ok ? 0 : 1;
}
