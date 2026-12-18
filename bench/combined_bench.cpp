// The native per-period cost of motions with an external torque (docs/motion.md, "With an
// external torque"; issue #97) and under the internal Cartesian impedance controller (#96)
// against the same motions on the internal joint impedance controller and against torque control
// alone:
//
//   combined_bench [<panda.xml>] [<reps>] [<warmup>]
//
// On the packaged Panda (1 ms physics, one physics step per 1 ms period), each repetition resets
// to the home keyframe and runs one whole motion through run(), without a trace, 2500 periods:
//   - joint-position: examples/joint_motion.py's position motion, Motion;
//   - joint-position-external: the same, with JointImpedanceLaw (the example's gains) and
//     Coriolis, libfranka's defaults;
//   - cartesian-pose: the pose of the hand moved 5 cm along y by sin^2 over 1.5 s, held 1 s,
//     CartesianMotion;
//   - cartesian-pose-external: the same, with JointImpedanceLaw and Coriolis;
//   - torque: TorqueControl with zero torque (gravity compensated), libfranka's defaults;
//   - joint-position-internal, cartesian-pose-internal: the joint and Cartesian motions under the
//     internal Cartesian impedance controller's model, libfranka's default K_x.
// The modes are interleaved per repetition. It prints one JSON object: per mode, the median and
// the quartiles of ns per period. Timing results belong to the host that measured them.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"

using namespace mj_franka;

namespace {

constexpr int kMove = 1500, kHold = 1000, kPeriods = kMove + kHold, kModes = 7;

double profile(int k) {
  const double s = std::sin(std::numbers::pi / 2 * std::min(k, kMove) / kMove);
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
  const std::array<double, 7> amplitude{0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3};
  std::vector<double> jc, pc, zeros(7 * kPeriods, 0.0);
  const std::array<double, 16> t0 = CartesianMotion(panda).forward(q0);
  for (int k = 1; k <= kPeriods; ++k) {
    for (int j = 0; j < 7; ++j) jc.push_back(q0[j] + profile(k) * amplitude[j]);
    std::array<double, 16> t = t0;
    t[13] += 0.05 * profile(k);
    pc.insert(pc.end(), t.begin(), t.end());
  }
  JointImpedanceLaw law;
  MotionConfig joint, joint_x;
  joint_x.external_torque = true;
  CartesianConfig pose, pose_x;
  pose_x.external_torque = true;
  MotionConfig joint_i;
  joint_i.controller = InternalController::kCartesianImpedance;
  CartesianConfig pose_i;
  pose_i.controller = InternalController::kCartesianImpedance;

  const char *names[kModes] = {"joint-position", "joint-position-external", "cartesian-pose",
                               "cartesian-pose-external", "torque", "joint-position-internal",
                               "cartesian-pose-internal"};
  std::vector<double> ns[kModes];
  using clock = std::chrono::steady_clock;
  for (int r = 0; r < warmup + reps; ++r) {
    for (int mode = 0; mode < kModes; ++mode) {
      reset();
      MotionStatus status = MotionStatus::kFinished;
      clock::time_point t;
      if (mode == 0) {
        Motion motion(panda, joint);
        motion.start(d);
        t = clock::now();
        status = motion.run(d, jc.data(), kPeriods, true);
      } else if (mode == 1) {
        Motion motion(panda, joint_x, law);
        motion.start(d);
        t = clock::now();
        status = motion.run(d, jc.data(), zeros.data(), kPeriods, MotionFinish::kGenerator);
      } else if (mode == 2) {
        CartesianMotion motion(panda, pose);
        motion.start(d);
        t = clock::now();
        status = motion.run(d, pc.data(), kPeriods, nullptr, true);
      } else if (mode == 3) {
        CartesianMotion motion(panda, pose_x, law);
        motion.start(d);
        t = clock::now();
        status = motion.run(d, pc.data(), kPeriods, nullptr, zeros.data(),
                            MotionFinish::kGenerator);
      } else if (mode == 5) {
        Motion motion(panda, joint_i);
        motion.start(d);
        t = clock::now();
        status = motion.run(d, jc.data(), kPeriods, true);
      } else if (mode == 6) {
        CartesianMotion motion(panda, pose_i);
        motion.start(d);
        t = clock::now();
        status = motion.run(d, pc.data(), kPeriods, nullptr, true);
      } else {
        TorqueControl control(panda);
        control.start(d);
        t = clock::now();
        control.run(d, zeros.data(), kPeriods);
        status = control.status() == MotionStatus::kRunning ? MotionStatus::kFinished
                                                             : control.status();
      }
      const double dt = std::chrono::duration<double, std::nano>(clock::now() - t).count();
      if (status != MotionStatus::kFinished) {
        std::fprintf(stderr, "FAIL %s: %s\n", names[mode], to_string(status));
        return 1;
      }
      if (r >= warmup) ns[mode].push_back(dt / kPeriods);
    }
  }
  std::printf("{\"periods\": %d, \"reps\": %d, \"warmup\": %d, \"timestep\": %.17g,\n", kPeriods,
              reps, warmup, m->opt.timestep);
  std::printf(" \"ns_per_period\": {");
  for (int mode = 0; mode < kModes; ++mode)
    std::printf("%s\n  \"%s\": {\"q1\": %.1f, \"median\": %.1f, \"q3\": %.1f}", mode ? "," : "",
                names[mode], quantile(ns[mode], 0.25), quantile(ns[mode], 0.5),
                quantile(ns[mode], 0.75));
  std::printf("}}\n");
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
