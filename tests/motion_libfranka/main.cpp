// Every command a Motion, a CartesianMotion or a TorqueControl publishes equals what libfranka
// 0.9.2 makes of the same command in the same robot state, bitwise (docs/motion.md, issue #27;
// docs/cartesian.md, issue #28; docs/torque.md, issue #29). libfranka's ControlLoop::convertMotion,
// for JointPositions and JointVelocities: franka::lowpassFilter against the desired state (when
// the cutoff is below franka::kMaxCutoffFrequency), then franka::limitRate with kMaxJoint*
// against q_d, dq_d, ddq_d. A stop()'s periods are the same, for its rest command (the desired
// position held, or zero velocity), which the period records as its command.
//
//   motion_libfranka [<panda.xml>]
//
// Cases, on the packaged Panda from its home pose: examples/joint_motion.py's position and
// velocity sequences and its interrupted position motion, and seeded sequences that saturate the
// limiter (position jumps, velocity steps beyond the velocity limit), each with the filter on and
// off. Every case must run all its periods, without a fault or a reflex. Exits 1 at the first difference, naming the case, period and joint.
#include <franka/lowpass_filter.h>
#include <franka/rate_limiting.h>

#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/motion.hpp>
#include <mj_franka/torque.hpp>

#include <algorithm>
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

// ---- Cartesian (#28): libfranka's ControlLoop::convertMotion for CartesianPose and
// CartesianVelocities, with the elbow: cartesianLowpassFilter or a per-component lowpassFilter
// against the robot's desired Cartesian state, then its Cartesian limitRate; the elbow's
// lowpassFilter and limitRate against the desired elbow. The examples/cartesian_motion.py
// sequences (pose, velocity, elbow; stops) with the filter on and off, and a spin about the
// flange axis that holds libfranka's rotational rate limiter at its cap (the one saturating
// motion the Panda's joint limits allow: joint 7 alone turns), with jerk-limited steps.

using Pose = std::array<double, 16>;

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

struct CartesianCase {
  std::string name;
  CartesianConfig config;
  std::vector<double> commands;  // n x 16 or n x 6
  std::vector<double> elbows;    // n x 2, or empty
  int stop_at = -1;
  bool finish = true;
};

double profile(int k, int move) {
  const double s = std::sin(std::numbers::pi / 2 * std::min(k, move) / move);
  return s * s;
}

std::vector<CartesianCase> cartesian_cases(const PandaModel &panda,
                                           const std::array<double, 7> &q0) {
  CartesianConfig pose, vel;
  vel.type = CartesianType::kVelocity;
  {  // the example's tool: 30 degrees about (1, 1, 1), then (2, -3, 5) cm
    const double axis[3] = {1, 1, 1};
    Pose tool = rotate(axis, std::numbers::pi / 6, kIdentityTransform);
    tool[12] = 0.02, tool[13] = -0.03, tool[14] = 0.05;
    pose.NE_T_EE = vel.NE_T_EE = tool;
  }
  const Pose t0 = CartesianMotion(panda, pose).forward(q0);
  std::vector<double> pc, vc, held, el;
  const double axis[3] = {0.3, -1.0, 0.5}, shift[3] = {0.10, -0.08, -0.12};
  for (int k = 1; k <= kMove + kHold; ++k) {
    const double s = profile(k, kMove);
    Pose t = rotate(axis, 0.5 * s, t0);
    for (int i = 0; i < 3; ++i) t[12 + i] += s * shift[i];
    pc.insert(pc.end(), t.begin(), t.end());
  }
  const double twist[6] = {0.15, -0.10, 0.10, 0.30, -0.40, 0.50};
  for (int k = 1; k <= 1000 + kHold; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (double v : twist) vc.push_back(s * s * v);
  }
  for (int k = 1; k <= 2500; ++k) {
    held.insert(held.end(), t0.begin(), t0.end());
    double e = q0[2];
    if (k <= 2000) {
      const double s = std::sin(std::numbers::pi * ((k - 1) % 1000 + 1) / 1000);
      e += (k <= 1000 ? 0.3 : -0.3) * s * s;
    }
    el.push_back(e), el.push_back(-1.0);
  }
  // The spin: the EE on the flange axis (no tool), turning about that axis at up to 3 rad/s
  // commanded (libfranka caps it at 2.42 rad/s, 2.40 for a pose), with 0.013 rad/s steps every
  // 5 periods from period 300: more jerk than libfranka allows (13000 rad/s^3 asked in one
  // period), less acceleration than joint 7's limit. Unfinished, joint 7 in range.
  CartesianConfig spin_pose, spin_vel = vel;
  spin_vel.NE_T_EE = kIdentityTransform;
  const Pose s0 = CartesianMotion(panda, spin_pose).forward(q0);
  const double z[3] = {s0[8], s0[9], s0[10]};
  std::vector<double> sp, sv;
  double theta = 0.0, jitter = 0.0;
  for (int k = 1; k <= 1100; ++k) {
    if (k >= 300 && k % 5 == 0) jitter = (k / 5) % 2 ? 0.0065 : -0.0065;
    const double w = 3.0 * profile(k, 800) + jitter;
    for (int i = 0; i < 3; ++i) sv.push_back(0.0);
    for (int i = 0; i < 3; ++i) sv.push_back(w * z[i]);
    theta += w * 1e-3;
    const Pose t = rotate(z, theta, s0);
    sp.insert(sp.end(), t.begin(), t.end());
  }
  std::vector<CartesianCase> out{{"cartesian stop_pose", pose, pc, {}, 700},
                                 {"cartesian stop_velocity", vel, vc, {}, 500}};
  for (double cutoff : {100.0, 1000.0}) {
    const std::string tag = cutoff < 1000 ? " (filter on)" : " (filter off)";
    CartesianConfig p = pose, v = vel, p_spin = spin_pose, v_spin = spin_vel;
    p.cutoff_frequency = v.cutoff_frequency = cutoff;
    p_spin.cutoff_frequency = v_spin.cutoff_frequency = cutoff;
    out.push_back({"cartesian pose" + tag, p, pc});
    out.push_back({"cartesian velocity" + tag, v, vc});
    out.push_back({"cartesian elbow" + tag, p, held, el});
    out.push_back({"cartesian spin pose" + tag, p_spin, sp, {}, -1, false});
    out.push_back({"cartesian spin velocity" + tag, v_spin, sv, {}, -1, false});
  }
  return out;
}

// libfranka's published command and elbow for one period, from the robot's desired state before
// it (the previous period's, or the start's).
struct CartesianState {
  Pose T;
  std::array<double, 6> dP{}, ddP{};
  std::array<double, 2> elbow{};
  double delbow = 0, ddelbow = 0;
};

bool same_as_libfranka(const CartesianConfig &c, const CartesianPeriod &p,
                       const CartesianState &s, std::string &what) {
  char buf[200];
  if (c.type == CartesianType::kPose) {
    Pose y = p.command;
    if (c.cutoff_frequency < franka::kMaxCutoffFrequency)
      y = franka::cartesianLowpassFilter(franka::kDeltaT, y, s.T, c.cutoff_frequency);
    if (c.limit_rate)
      y = franka::limitRate(franka::kMaxTranslationalVelocity,
                            franka::kMaxTranslationalAcceleration, franka::kMaxTranslationalJerk,
                            franka::kMaxRotationalVelocity, franka::kMaxRotationalAcceleration,
                            franka::kMaxRotationalJerk, y, s.T, s.dP, s.ddP);
    for (int i = 0; i < 16; ++i)
      if (p.published[i] != y[i]) {
        std::snprintf(buf, sizeof buf, "O_T_EE_c[%d] %.17g, libfranka %.17g", i, p.published[i],
                      y[i]);
        return what = buf, false;
      }
  } else {
    std::array<double, 6> v;
    std::copy(p.command.begin(), p.command.begin() + 6, v.begin());
    if (c.cutoff_frequency < franka::kMaxCutoffFrequency)
      for (size_t i = 0; i < 6; i++)
        v[i] = franka::lowpassFilter(franka::kDeltaT, v[i], s.dP[i], c.cutoff_frequency);
    if (c.limit_rate)
      v = franka::limitRate(franka::kMaxTranslationalVelocity,
                            franka::kMaxTranslationalAcceleration, franka::kMaxTranslationalJerk,
                            franka::kMaxRotationalVelocity, franka::kMaxRotationalAcceleration,
                            franka::kMaxRotationalJerk, v, s.dP, s.ddP);
    for (int i = 0; i < 6; ++i)
      if (p.published[i] != v[i]) {
        std::snprintf(buf, sizeof buf, "O_dP_EE_c[%d] %.17g, libfranka %.17g", i, p.published[i],
                      v[i]);
        return what = buf, false;
      }
  }
  if (p.elbow) {
    double e = p.elbow_command[0];
    if (c.cutoff_frequency < franka::kMaxCutoffFrequency)
      e = franka::lowpassFilter(franka::kDeltaT, e, s.elbow[0], c.cutoff_frequency);
    if (c.limit_rate)
      e = franka::limitRate(franka::kMaxElbowVelocity, franka::kMaxElbowAcceleration,
                            franka::kMaxElbowJerk, e, s.elbow[0], s.delbow, s.ddelbow);
    if (p.elbow_published[0] != e) {
      std::snprintf(buf, sizeof buf, "elbow %.17g, libfranka %.17g", p.elbow_published[0], e);
      return what = buf, false;
    }
  }
  return true;
}


// ---- Torque (#29): libfranka's ControlLoop<Torques>::spinControl: lowpassFilter against tau_J_d
// (when the cutoff is below kMaxCutoffFrequency), then limitRate(kMaxTorqueRate) against tau_J_d.
// The torque holds the home pose (PD on the servo's gains, plus Coriolis) with seeded pulses:
// every 200 periods, 30 periods of up to 30 N m (joints 1-4) and 6 N m (5-7), steps far beyond
// libfranka's torque rate limit; the saturating case adds 5-period pulses of 15 N m on joints
// 5-7, beyond their 12 N m limit, unfiltered and unlimited. The last two cases press joint 4,
// unheld, into a limit with a steady 30 N m: from -3.0 rad into its lower limit (-3.0718), and
// from -0.15 rad into its upper limit (-0.0698). The servo's control range cannot carry that
// torque there (the remainder goes into qfrc_applied); nothing touches the arm, so the reflex's
// tau_ext, which leaves out joint-limit forces, must stay within 1e-9 N m on every joint, every
// period, and the reflex must not trip (issue #42: an upper limit's force was counted twice).
// The joint must reach its limit (within 1 mm rad) for at least 2000 periods. The arm must
// receive the published torque clamped to its limits (actuator force plus qfrc_applied;
// 1e-9 N m, model).

struct TorqueCase {
  std::string name;
  TorqueConfig config;
  bool saturate = false;
  int limit = 0;  // press joint 4 into its lower (-1) or upper (+1) limit
};

std::array<double, 7> pulse(std::mt19937_64 &rng, bool saturate) {
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  std::array<double, 7> out;
  for (int j = 0; j < 7; ++j) out[j] = (j < 4 ? 30.0 : saturate ? 15.0 : 6.0) * u(rng);
  return out;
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
  long long cperiods = 0, climited = 0;
  const std::vector<CartesianCase> ccases = cartesian_cases(panda, q0);
  for (const CartesianCase &c : ccases) {
    reset();
    CartesianMotion motion(panda, c.config);
    motion.start(d);
    const int width = c.config.type == CartesianType::kPose ? 16 : 6;
    const int n = static_cast<int>(c.commands.size()) / width;
    const int first = c.stop_at >= 0 ? c.stop_at : n;
    std::vector<CartesianPeriod> trace;
    motion.run(d, c.commands.data(), first, c.elbows.empty() ? nullptr : c.elbows.data(),
               c.stop_at < 0 && c.finish, &trace);
    if (c.stop_at >= 0) {
      motion.stop();
      while (motion.status() == MotionStatus::kRunning) {
        motion.step(d, c.commands.data());
        trace.push_back(motion.last());
      }
    }
    const bool ended_ok = c.stop_at >= 0 ? motion.status() == MotionStatus::kStopped
                          : c.finish     ? motion.status() == MotionStatus::kFinished
                                         : motion.status() == MotionStatus::kRunning;
    if (!ended_ok || static_cast<int>(trace.size()) < first) {
      std::printf("FAIL %s: %s (%s) after %zu periods\n", c.name.c_str(),
                  to_string(motion.status()), motion.reason().c_str(), trace.size());
      return 1;
    }
    CartesianState s;
    s.T = motion.forward(q0);
    s.elbow = {q0[2], q0[3] > -0.467002423653011 ? 1.0 : -1.0};
    for (const CartesianPeriod &p : trace) {
      std::string what;
      if (!same_as_libfranka(c.config, p, s, what)) {
        std::printf("FAIL %s: period %lld: %s\n", c.name.c_str(),
                    static_cast<long long>(p.period), what.c_str());
        return 1;
      }
      s.T = p.O_T_EE_c, s.dP = p.O_dP_EE_c, s.ddP = p.O_ddP_EE_c;
      s.elbow = p.elbow_c, s.delbow = p.delbow_c, s.ddelbow = p.ddelbow_c;
      climited += (p.flags & kMotionLimited) != 0;
    }
    cperiods += static_cast<long long>(trace.size());
    std::printf("%s: %zu periods, %s\n", c.name.c_str(), trace.size(),
                to_string(motion.status()));
  }
  long long tperiods = 0, tlimited = 0, tsaturated = 0, tremainder = 0;
  const std::vector<TorqueCase> tcases{
      {"torque (filter on)", TorqueConfig{true, 100.0}},
      {"torque (filter off)", TorqueConfig{true, 1000.0}},
      {"torque (filter on, limiter off)", TorqueConfig{false, 100.0}},
      {"torque saturating", TorqueConfig{false, 1000.0}, true},
      {"torque into joint 4's lower limit", TorqueConfig{true, 100.0}, false, -1},
      {"torque into joint 4's upper limit", TorqueConfig{true, 100.0}, false, +1}};
  const std::array<double, 7> kp{600, 600, 600, 600, 250, 150, 50}, kd{50, 50, 50, 50, 30, 25, 15};
  for (const TorqueCase &c : tcases) {
    reset();
    std::array<double, 7> hold = q0;
    const bool at_limit = c.limit != 0;
    const double bound = c.limit < 0 ? panda.joint_lo[3] : panda.joint_hi[3];
    if (at_limit) d->qpos[panda.qadr[3]] = hold[3] = c.limit < 0 ? -3.0 : -0.15;
    int pressed = 0;
    TorqueControl control(panda, c.config);
    control.start(d);
    std::mt19937_64 rng(29);
    std::array<double, 7> push{}, tau_J_d{};
    for (int k = 0; k < 3000; ++k) {
      const int every = c.saturate ? 100 : 200, width = at_limit ? every : c.saturate ? 5 : 30;
      if (at_limit) push = {0, 0, 0, 30.0 * c.limit, 0, 0, 0};
      else if (k % every == 0) push = pulse(rng, c.saturate);
      const std::array<double, 7> cor = control.coriolis(d);
      std::array<double, 7> tau;
      for (int j = 0; j < 7; ++j)
        tau[j] = (at_limit && j == 3 ? 0.0
                                       : kp[j] * (hold[j] - d->qpos[panda.qadr[j]]) -
                                             kd[j] * d->qvel[panda.dadr[j]]) +
                 cor[j] + (k % every < width ? push[j] : 0.0);
      const TorqueStep &p = control.step(d, tau.data());
      if (control.status() != MotionStatus::kRunning) {
        std::printf("FAIL %s: %s (%s) at period %d\n", c.name.c_str(), to_string(control.status()),
                    control.reason().c_str(), k);
        return 1;
      }
      std::array<double, 7> want = p.requested;
      if (c.config.cutoff_frequency < franka::kMaxCutoffFrequency)
        for (size_t i = 0; i < 7; i++)
          want[i] = franka::lowpassFilter(franka::kDeltaT, want[i], tau_J_d[i],
                                          c.config.cutoff_frequency);
      if (c.config.limit_rate) want = franka::limitRate(franka::kMaxTorqueRate, want, tau_J_d);
      for (int j = 0; j < 7; ++j) {
        if (p.published[j] != want[j]) {
          std::printf("FAIL %s: period %d joint %d published %.17g, libfranka %.17g\n",
                      c.name.c_str(), k, j + 1, p.published[j], want[j]);
          return 1;
        }
        const double lim = panda.config().max_torque[j];
        const double a = std::min(std::max(p.published[j], -lim), lim);
        if (!(std::abs(p.applied[j] - a) <= 1e-9)) {
          std::printf("FAIL %s: period %d joint %d applied %.17g, published %.17g clamped %.17g\n",
                      c.name.c_str(), k, j + 1, p.applied[j], p.published[j], a);
          return 1;
        }
      }
      if (at_limit) {
        for (int j = 0; j < 7; ++j)
          if (!(std::abs(p.load[j]) <= 1e-9)) {
            std::printf("FAIL %s: period %d tau_ext%d %.17g N m with nothing touching the arm\n",
                        c.name.c_str(), k, j + 1, p.load[j]);
            return 1;
          }
        pressed += std::abs(d->qpos[panda.qadr[3]] - bound) <= 1e-3;
      }
      tau_J_d = p.published;
      tremainder += d->qfrc_applied[panda.dadr[3]] != 0.0;
      tlimited += (p.flags & kTorqueLimited) != 0;
      tsaturated += (p.flags & kTorqueSaturated) != 0;
      ++tperiods;
    }
    if (at_limit && pressed < 2000) {
      std::printf("FAIL %s: joint 4 at its limit for only %d periods\n", c.name.c_str(), pressed);
      return 1;
    }
    std::printf("%s: 3000 periods, running\n", c.name.c_str());
  }
  if (tlimited == 0 || tsaturated == 0 || tremainder == 0) {
    std::printf("FAIL: the torque cases never %s\n", tlimited == 0     ? "rate-limited"
                                                     : tsaturated == 0 ? "saturated"
                                                                       : "needed qfrc_applied");
    return 1;
  }
  std::printf("PASS: every published command equals libfranka 0.9.2's, bitwise: %lld periods in "
              "%zu joint motions, %lld of them rate-limited; %lld periods in %zu Cartesian "
              "motions, %lld of them rate-limited; %lld periods in %zu torque controls, %lld of "
              "them rate-limited, %lld saturated and %lld beyond a servo's control range, every "
              "applied torque the published one clamped to its limit within 1e-9 N m\n",
              periods, cases.size(), limited, cperiods, ccases.size(), climited, tperiods,
              tcases.size(), tlimited, tsaturated, tremainder);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
