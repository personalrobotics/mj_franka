// Every command a Motion publishes equals what libfranka 0.9.2 makes of the same command in the
// same robot state, bitwise (docs/motion.md, issue #27). libfranka's ControlLoop::convertMotion,
// for JointPositions and JointVelocities: franka::lowpassFilter against the desired state (when
// the cutoff is below franka::kMaxCutoffFrequency), then franka::limitRate with kMaxJoint*
// against q_d, dq_d, ddq_d. A stop()'s periods are the same limiter asked for rest: the desired
// position held, or zero velocity, unfiltered.
//
//   motion_libfranka [<panda.xml>]
//
// Cases, on the packaged Panda from its home pose: examples/joint_motion.py's position and
// velocity sequences and its interrupted position motion, and seeded sequences that saturate the
// limiter (position jumps, velocity steps beyond the velocity limit), each with the filter on and
// off. Every case must run all its periods, without a fault or a reflex. Exits 1 at the first difference, naming the case, period and joint.
#include <franka/lowpass_filter.h>
#include <franka/rate_limiting.h>

#include <mj_franka/motion.hpp>

#include <array>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <random>
#include <string>
#include <vector>

#ifndef MJF_PANDA_XML
#define MJF_PANDA_XML ""
#endif

using namespace mj_franka;
using Rows = std::vector<std::array<double, 7>>;

namespace {

constexpr std::array<double, 7> kAmplitude{0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3};
constexpr std::array<double, 7> kVelocity{0.5, 0.4, 0.0, -0.4, 0.0, 0.4, 0.5};
constexpr int kMove = 1500, kHold = 1000, kStopAt = 700;

Rows position_commands(const std::array<double, 7> &q0) {
  Rows out;
  for (int k = 1; k <= kMove + kHold; ++k) {
    const double s = std::sin(std::numbers::pi * std::min(k, kMove) / kMove / 2);
    std::array<double, 7> q;
    for (int j = 0; j < 7; ++j) q[j] = q0[j] + s * s * kAmplitude[j];
    out.push_back(q);
  }
  return out;
}

Rows velocity_commands() {
  Rows out;
  for (int k = 1; k <= 1000 + kHold; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    std::array<double, 7> v;
    for (int j = 0; j < 7; ++j) v[j] = s * s * kVelocity[j];
    out.push_back(v);
  }
  return out;
}

// Position jumps of up to 0.3 rad every 200 periods (larger ones can bring links into contact); velocity steps of up to 3 rad/s, beyond the
// limit, every 100 periods, each followed by its opposite so that the joints stay in range.
Rows saturating(MotionType type, const std::array<double, 7> &q0, std::uint64_t seed) {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  Rows out;
  std::array<double, 7> c{};
  for (int k = 0; k < 3000; ++k) {
    if (type == MotionType::kJointPosition && k % 200 == 0)
      for (int j = 0; j < 7; ++j) c[j] = q0[j] + 0.3 * u(rng);
    if (type == MotionType::kJointVelocity && k % 100 == 0) {
      if (k % 200 == 0)
        for (int j = 0; j < 7; ++j) c[j] = 3.0 * u(rng);
      else
        for (int j = 0; j < 7; ++j) c[j] = -c[j];
    }
    out.push_back(c);
  }
  return out;
}

struct Case {
  std::string name;
  MotionConfig config;
  Rows commands;
  int stop_at = -1;     // stop() after this many periods
  bool finish = true;   // the last command finishes the motion (the saturating ones end moving)
};

// libfranka's published command for one period.
std::array<double, 7> libfranka(const MotionConfig &c, const MotionPeriod &p,
                                const std::array<double, 7> &q_d,
                                const std::array<double, 7> &dq_d,
                                const std::array<double, 7> &ddq_d) {
  const bool position = c.type == MotionType::kJointPosition;
  if (p.flags & kMotionStopping) {
    return position ? franka::limitRate(franka::kMaxJointVelocity, franka::kMaxJointAcceleration,
                                        franka::kMaxJointJerk, q_d, q_d, dq_d, ddq_d)
                    : franka::limitRate(franka::kMaxJointVelocity, franka::kMaxJointAcceleration,
                                        franka::kMaxJointJerk, std::array<double, 7>{}, dq_d,
                                        ddq_d);
  }
  std::array<double, 7> cmd = p.command;
  if (c.cutoff_frequency < franka::kMaxCutoffFrequency)
    for (size_t i = 0; i < 7; i++)
      cmd[i] = franka::lowpassFilter(franka::kDeltaT, cmd[i], position ? q_d[i] : dq_d[i],
                                     c.cutoff_frequency);
  if (c.limit_rate)
    cmd = position ? franka::limitRate(franka::kMaxJointVelocity, franka::kMaxJointAcceleration,
                                       franka::kMaxJointJerk, cmd, q_d, dq_d, ddq_d)
                   : franka::limitRate(franka::kMaxJointVelocity, franka::kMaxJointAcceleration,
                                       franka::kMaxJointJerk, cmd, dq_d, ddq_d);
  return cmd;
}

}  // namespace

int main(int argc, char **argv) {
  const char *xml = argc > 1 ? argv[1] : MJF_PANDA_XML;
  char error[1000] = "";
  mjModel *m = mj_loadXML(xml, nullptr, error, sizeof error);
  if (!m) {
    std::fprintf(stderr, "FAIL: %s\n", error);
    return 1;
  }
  PandaModel panda(m, PandaConfig::panda());
  mjData *d = mj_makeData(m);
  const int home = mj_name2id(m, mjOBJ_KEY, "home");
  auto reset = [&] {
    mj_resetDataKeyframe(m, d, home);
    mj_forward(m, d);
  };
  reset();
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = d->qpos[panda.qadr[j]];

  MotionConfig pos, vel;
  vel.type = MotionType::kJointVelocity;
  std::vector<Case> cases{{"position", pos, position_commands(q0)},
                          {"velocity", vel, velocity_commands()},
                          {"stop", pos, position_commands(q0), kStopAt}};
  for (double cutoff : {100.0, 1000.0}) {
    MotionConfig p = pos, v = vel;
    p.cutoff_frequency = v.cutoff_frequency = cutoff;
    const std::string tag = cutoff < 1000 ? " (filter on)" : " (filter off)";
    cases.push_back(
        {"saturating position" + tag, p, saturating(MotionType::kJointPosition, q0, 1), -1, false});
    cases.push_back(
        {"saturating velocity" + tag, v, saturating(MotionType::kJointVelocity, q0, 2), -1, false});
  }

  long long periods = 0, limited = 0;
  for (const Case &c : cases) {
    reset();
    Motion motion(panda, c.config);
    motion.start(d);
    std::vector<MotionPeriod> trace;
    const int n = static_cast<int>(c.commands.size());
    const int first = c.stop_at >= 0 ? c.stop_at : n;
    motion.run(d, c.commands[0].data(), first, c.stop_at < 0 && c.finish, &trace);
    if (c.stop_at >= 0) {
      motion.stop();
      while (motion.status() == MotionStatus::kRunning) {
        motion.step(d, c.commands[first].data());
        trace.push_back(motion.last());
      }
    }
    if (motion.status() == MotionStatus::kFault || motion.status() == MotionStatus::kReflex ||
        static_cast<int>(trace.size()) < (c.stop_at >= 0 ? c.stop_at : n)) {
      std::printf("FAIL %s: %s (%s) after %zu periods\n", c.name.c_str(),
                  to_string(motion.status()), motion.reason().c_str(), trace.size());
      return 1;
    }
    std::array<double, 7> q_d = q0, dq_d{}, ddq_d{};
    for (const MotionPeriod &p : trace) {
      const std::array<double, 7> want = libfranka(c.config, p, q_d, dq_d, ddq_d);
      for (int j = 0; j < 7; ++j) {
        if (p.published[j] != want[j]) {
          std::printf("FAIL %s: period %lld joint %d published %.17g, libfranka %.17g\n",
                      c.name.c_str(), static_cast<long long>(p.period), j + 1, p.published[j],
                      want[j]);
          return 1;
        }
      }
      q_d = p.q_d, dq_d = p.dq_d, ddq_d = p.ddq_d;
      limited += (p.flags & kMotionLimited) != 0;
    }
    periods += static_cast<long long>(trace.size());
    std::printf("%s: %zu periods, %s\n", c.name.c_str(), trace.size(),
                to_string(motion.status()));
  }
  std::printf("PASS: every published command equals libfranka 0.9.2's, bitwise: %lld periods in "
              "%zu motions, %lld of them rate-limited\n",
              periods, cases.size(), limited);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
