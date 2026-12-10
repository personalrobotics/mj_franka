// The native rollout cost of a Cartesian motion against a joint motion at the same physics step
// (docs/cartesian.md):
//
//   motion_bench [<panda.xml>] [<reps>] [<warmup>]
//
// On the packaged Panda (1 ms physics, one physics step per 1 ms period), each repetition resets
// to the home keyframe and runs one whole motion through run(), without a trace:
//   - cartesian-pose: examples/cartesian_motion.py's pose case (rotated tool; 1500 periods of
//     motion, 1000 held), finished;
//   - cartesian-velocity: its velocity case over the same 2500 periods, finished;
//   - joint-position: the q_d that cartesian-pose produced, commanded as joint positions, so the
//     arm follows the same path over the same 2500 periods.
// The modes are interleaved per repetition. It prints one JSON object: per mode, the median and
// the quartiles of ns per period, and each Cartesian median over the joint-position median.
// Timing results belong to the host that measured them.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/motion.hpp"

using namespace mj_franka;

namespace {

using Pose = std::array<double, 16>;
constexpr int kMove = 1500, kHold = 1000, kPeriods = kMove + kHold;

Pose rotate(const double *axis, double angle, const Pose &t) {  // R(axis, angle) * t's rotation
  const double n = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  const double a[3] = {axis[0] / n, axis[1] / n, axis[2] / n};
  const double c = std::cos(angle), s = std::sin(angle), v = 1 - c;
  const double r[3][3] = {
      {c + a[0] * a[0] * v, a[0] * a[1] * v - a[2] * s, a[0] * a[2] * v + a[1] * s},
      {a[1] * a[0] * v + a[2] * s, c + a[1] * a[1] * v, a[1] * a[2] * v - a[0] * s},
      {a[2] * a[0] * v - a[1] * s, a[2] * a[1] * v + a[0] * s, c + a[2] * a[2] * v}};
  Pose out = t;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double x = 0;
      for (int k = 0; k < 3; ++k) x += r[i][k] * t[4 * j + k];
      out[4 * j + i] = x;
    }
  return out;
}

double profile(int k, int move) {
  const double s = std::sin(std::numbers::pi / 2 * std::min(k, move) / move);
  return s * s;
}

double quantile(std::vector<double> v, double f) {
  std::sort(v.begin(), v.end());
  const double i = f * (v.size() - 1);
  const size_t lo = static_cast<size_t>(i), hi = std::min(lo + 1, v.size() - 1);
  return v[lo] + (i - lo) * (v[hi] - v[lo]);
}

}  // namespace

int main(int argc, char **argv) {
  const char *xml = argc > 1 ? argv[1] : MJF_PANDA_XML;
  const int reps = argc > 2 ? std::atoi(argv[2]) : 30, warmup = argc > 3 ? std::atoi(argv[3]) : 3;
  char error[1000] = "";
  mjModel *m = mj_loadXML(xml, nullptr, error, sizeof error);
  if (!m) {
    std::fprintf(stderr, "FAIL: %s\n", error);
    return 1;
  }
  const PandaModel panda(m, PandaConfig::panda());
  mjData *d = mj_makeData(m);
  const int home = mj_name2id(m, mjOBJ_KEY, "home");
  auto reset = [&] {
    mj_resetDataKeyframe(m, d, home);
    mj_forward(m, d);
  };
  reset();
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = d->qpos[panda.qadr[j]];

  CartesianConfig pose, vel;
  vel.type = CartesianType::kVelocity;
  {  // the example's tool: 30 degrees about (1, 1, 1), then (2, -3, 5) cm
    const double axis[3] = {1, 1, 1};
    Pose tool = rotate(axis, std::numbers::pi / 6, kIdentityTransform);
    tool[12] = 0.02, tool[13] = -0.03, tool[14] = 0.05;
    pose.NE_T_EE = vel.NE_T_EE = tool;
  }
  const Pose t0 = CartesianMotion(panda, pose).forward(q0);
  std::vector<double> pc, vc, jc;
  const double axis[3] = {0.3, -1.0, 0.5}, shift[3] = {0.10, -0.08, -0.12};
  for (int k = 1; k <= kPeriods; ++k) {
    const double s = profile(k, kMove);
    Pose t = rotate(axis, 0.5 * s, t0);
    for (int i = 0; i < 3; ++i) t[12 + i] += s * shift[i];
    pc.insert(pc.end(), t.begin(), t.end());
  }
  const double twist[6] = {0.15, -0.10, 0.10, 0.30, -0.40, 0.50};
  for (int k = 1; k <= kPeriods; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (double v : twist) vc.push_back(s * s * v);
  }
  {  // the joint path: cartesian-pose's q_d
    reset();
    CartesianMotion motion(panda, pose);
    motion.start(d);
    std::vector<CartesianPeriod> trace;
    motion.run(d, pc.data(), kPeriods, nullptr, true, &trace);
    if (motion.status() != MotionStatus::kFinished) {
      std::fprintf(stderr, "FAIL cartesian-pose: %s (%s)\n", to_string(motion.status()),
                   motion.reason().c_str());
      return 1;
    }
    for (const CartesianPeriod &p : trace) jc.insert(jc.end(), p.q_d.begin(), p.q_d.end());
  }

  const char *names[3] = {"joint-position", "cartesian-pose", "cartesian-velocity"};
  std::vector<double> ns[3];
  using clock = std::chrono::steady_clock;
  for (int r = 0; r < warmup + reps; ++r) {
    for (int mode = 0; mode < 3; ++mode) {
      reset();
      MotionStatus status;
      clock::time_point t;
      if (mode == 0) {
        Motion motion(panda, MotionConfig{});
        motion.start(d);
        t = clock::now();
        status = motion.run(d, jc.data(), kPeriods, true);
      } else {
        CartesianMotion motion(panda, mode == 1 ? pose : vel);
        motion.start(d);
        t = clock::now();
        status = motion.run(d, mode == 1 ? pc.data() : vc.data(), kPeriods, nullptr, true);
      }
      const double dt = std::chrono::duration<double, std::nano>(clock::now() - t).count();
      if (status != MotionStatus::kFinished) {
        std::fprintf(stderr, "FAIL %s: %s\n", names[mode], to_string(status));
        return 1;
      }
      if (r >= warmup) ns[mode].push_back(dt / kPeriods);
    }
  }
  const double base = quantile(ns[0], 0.5);
  std::printf("{\"periods\": %d, \"reps\": %d, \"warmup\": %d, \"timestep\": %.17g,\n", kPeriods,
              reps, warmup, m->opt.timestep);
  std::printf(" \"ns_per_period\": {");
  for (int mode = 0; mode < 3; ++mode)
    std::printf("%s\n  \"%s\": {\"q1\": %.1f, \"median\": %.1f, \"q3\": %.1f}", mode ? "," : "",
                names[mode], quantile(ns[mode], 0.25), quantile(ns[mode], 0.5),
                quantile(ns[mode], 0.75));
  std::printf("},\n \"ratio_to_joint_position\": {\"cartesian-pose\": %.3f, "
              "\"cartesian-velocity\": %.3f}}\n",
              quantile(ns[1], 0.5) / base, quantile(ns[2], 0.5) / base);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
