// A motion with an external torque (docs/motion.md, "With an external torque"; issue #97) against
// libfranka's own control loop: ControlLoop, compiled from libfranka 0.9.2's src/control_loop.cpp
// (combined_libfranka, the Panda) or 0.21.3's (combined_libfranka_fr3, the FR3), with its
// control(torque_callback, motion_callback) constructor, limit_rate and cutoff_frequency, driving a
// fake RobotControl. The fake robot is a native motion of the same kind with an external torque,
// whose filters and limiters are off and whose law passes its target through: each period it
// applies the motion command and torque libfranka published, as they are, and reports its state
// (q, dq, the desired state, tau_J_d) back to libfranka. libfranka's callbacks are the generator's
// command sequence and libfranka's joint impedance example law (JointImpedanceLaw, on the state
// libfranka hands it) plus Coriolis at that state.
//
// Each case runs that reference, and the native motion with an external torque, configured as
// the loop is, on the same commands and law targets from the same start, and compares every
// period bitwise: both published streams, the desired state (joint, and Cartesian for those
// motions), the applied torque, q and dq, and the status. libfranka's callback counts must be its
// order's: 0.9.2 calls the generator, then the law, which a generator finish skips (finishMotion
// re-sends the last torque); 0.21.3 calls the law, then the generator, which a law finish skips
// (finishMotion re-sends the last motion command). The re-sent command must equal the previous
// one, bitwise, and the motion's last period must apply it.
//
//   combined_libfranka [<panda.xml>]      combined_libfranka_fr3 [<fr3.xml>]
//
// Cases, on the packaged arm from its home pose: four generators (motion_libfranka's joint position
// and velocity sequences, and its Cartesian pose and velocity ones with the example's tool), each
// with libfranka's defaults (cutoff 100 Hz, the limiters on) and with the filter off, each ended by
// a generator finish and by a law finish. The law's feedforward target holds seeded pulses (every
// 200 periods, 20 periods of up to 5 N m on joints 1-4 and 2 N m on 5-7) that saturate the torque
// rate limiter. Every case must finish.
//
// Planted defects (C2), on the reference side of one case: the law reads the state one period
// late; the torque is filtered twice (the callback filters it as libfranka then does); Coriolis is
// added twice. Each must give a difference, whose first period and field are printed.
//
// Prints one line per case, a digest of every native trace (FNV-1a over the compared fields), and
// PASS; exits 1 at the first failure.
#include "control_loop.h"  // libfranka's src/

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/lowpass_filter.h>
#include <franka/rate_limiting.h>
#include <franka/robot_state.h>
#include <research_interface/robot/rbk_types.h>

#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/motion.hpp>
#include <mj_franka/torque.hpp>
#include <mj_franka/torque_law.hpp>

#include "sequences.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#ifdef MJF_FR3
constexpr bool kFr3 = true;
#define MJF_XML MJF_FR3_XML
#define MJF_PROFILE PandaConfig::fr3()
#define MJF_LIBFRANKA "0.21.3"
#else
constexpr bool kFr3 = false;
#define MJF_XML MJF_PANDA_XML
#define MJF_PROFILE PandaConfig::panda()
#define MJF_LIBFRANKA "0.9.2"
#endif

using namespace mj_franka;
namespace ri = research_interface::robot;

namespace {

enum class Defect { kNone, kLateState, kDoubleFilter, kDoubleCoriolis };
const char *to_string(Defect d) {
  switch (d) {
    case Defect::kLateState: return "the law reads the state one period late";
    case Defect::kDoubleFilter: return "the torque is filtered twice";
    case Defect::kDoubleCoriolis: return "Coriolis is added twice";
    default: return "none";
  }
}
const char *to_string(MotionFinish f) {
  return f == MotionFinish::kGenerator ? "generator finish" : "law finish";
}

// The reference side's law: the torque is the target, libfranka's published torque.
class PassLaw final : public TorqueLaw {
 public:
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &, const double *t, double *tau) noexcept override {
    std::copy(t, t + 7, tau);
  }
};

// The fields compared, with their names.
struct Fields {
  std::vector<double> v;
  std::vector<std::string> names;
  void add(const char *name, const double *x, int n) {
    for (int i = 0; i < n; ++i) {
      v.push_back(x[i]);
      names.push_back(std::string(name) + "[" + std::to_string(i) + "]");
    }
  }
};

Fields fields(const MotionPeriod &p) {
  Fields f;
  f.add("published", p.published.data(), 7);
  f.add("q_d", p.q_d.data(), 7);
  f.add("dq_d", p.dq_d.data(), 7);
  f.add("ddq_d", p.ddq_d.data(), 7);
  f.add("tau_published", p.tau_published.data(), 7);
  f.add("tau", p.tau.data(), 7);
  f.add("q", p.q.data(), 7);
  f.add("dq", p.dq.data(), 7);
  const double s = static_cast<double>(p.status);
  f.add("status", &s, 1);
  return f;
}

Fields fields(const CartesianPeriod &p) {
  Fields f;
  f.add("published", p.published.data(), 16);
  f.add("O_T_EE_c", p.O_T_EE_c.data(), 16);
  f.add("O_dP_EE_c", p.O_dP_EE_c.data(), 6);
  f.add("O_ddP_EE_c", p.O_ddP_EE_c.data(), 6);
  f.add("elbow_c", p.elbow_c.data(), 2);
  f.add("delbow_c", &p.delbow_c, 1);
  f.add("ddelbow_c", &p.ddelbow_c, 1);
  f.add("q_d", p.q_d.data(), 7);
  f.add("dq_d", p.dq_d.data(), 7);
  f.add("ddq_d", p.ddq_d.data(), 7);
  f.add("tau_published", p.tau_published.data(), 7);
  f.add("tau", p.tau.data(), 7);
  f.add("q", p.q.data(), 7);
  f.add("dq", p.dq.data(), 7);
  const double s = static_cast<double>(p.status);
  f.add("status", &s, 1);
  return f;
}

std::uint64_t digest = 14695981039346656037ull;  // FNV-1a over every native trace's fields
void hash(const std::vector<double> &v) {
  for (double x : v) {
    const std::uint64_t b = std::bit_cast<std::uint64_t>(x);
    for (int i = 0; i < 8; ++i) digest = (digest ^ ((b >> (8 * i)) & 0xff)) * 1099511628211ull;
  }
}

// The law's feedforward targets: n x 7.
std::vector<double> pulses(int n, std::uint64_t seed) {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  std::vector<double> out;
  std::array<double, 7> push{};
  for (int k = 0; k < n; ++k) {
    if (k % 200 == 0)
      for (int j = 0; j < 7; ++j) push[j] = (j < 4 ? 5.0 : 2.0) * u(rng);
    for (int j = 0; j < 7; ++j) out.push_back(k % 200 < 20 ? push[j] : 0.0);
  }
  return out;
}

// One generator kind: its libfranka type, its native motion, and their plumbing.
template <class T>
struct Kind;
template <>
struct Kind<franka::JointPositions> {
  using M = Motion;
  using Config = MotionConfig;
  static constexpr const char *name = "joint position";
  static constexpr int width = 7;
  static Config config() { return {}; }
  static franka::JointPositions make(const double *x) {
    std::array<double, 7> a;
    std::copy(x, x + 7, a.begin());
    return franka::JointPositions(a);
  }
  static const double *command(const ri::MotionGeneratorCommand &c) { return c.q_c.data(); }
};
template <>
struct Kind<franka::JointVelocities> {
  using M = Motion;
  using Config = MotionConfig;
  static constexpr const char *name = "joint velocity";
  static constexpr int width = 7;
  static Config config() {
    Config c;
    c.type = MotionType::kJointVelocity;
    return c;
  }
  static franka::JointVelocities make(const double *x) {
    std::array<double, 7> a;
    std::copy(x, x + 7, a.begin());
    return franka::JointVelocities(a);
  }
  static const double *command(const ri::MotionGeneratorCommand &c) { return c.dq_c.data(); }
};
template <>
struct Kind<franka::CartesianPose> {
  using M = CartesianMotion;
  using Config = CartesianConfig;
  static constexpr const char *name = "Cartesian pose";
  static constexpr int width = 16;
  static Config config() {
    Config c;
    c.NE_T_EE = example_tool();
    return c;
  }
  static franka::CartesianPose make(const double *x) {
    std::array<double, 16> a;
    std::copy(x, x + 16, a.begin());
    return franka::CartesianPose(a);
  }
  static const double *command(const ri::MotionGeneratorCommand &c) { return c.O_T_EE_c.data(); }
};
template <>
struct Kind<franka::CartesianVelocities> {
  using M = CartesianMotion;
  using Config = CartesianConfig;
  static constexpr const char *name = "Cartesian velocity";
  static constexpr int width = 6;
  static Config config() {
    Config c;
    c.type = CartesianType::kVelocity;
    c.NE_T_EE = example_tool();
    return c;
  }
  static franka::CartesianVelocities make(const double *x) {
    std::array<double, 6> a;
    std::copy(x, x + 6, a.begin());
    return franka::CartesianVelocities(a);
  }
  static const double *command(const ri::MotionGeneratorCommand &c) {
    return c.O_dP_EE_c.data();
  }
};

template <class M>
using Period = std::conditional_t<std::is_same_v<M, Motion>, MotionPeriod, CartesianPeriod>;

template <class M>
const Period<M> &step(M &m, mjData *d, const double *command, const double *target,
                      MotionFinish finish) {
  if constexpr (std::is_same_v<M, Motion>) return m.step(d, command, target, finish);
  else return m.step(d, command, nullptr, target, finish);
}

// The fake robot: the reference motion applies what libfranka publishes.
template <class T>
class Robot final : public franka::RobotControl {
 public:
  using K = Kind<T>;
  using M = typename K::M;
  Robot(M &motion, mjData *d, const TorqueControl &model, MotionFinish finish)
      : m_(motion), d_(d), model_(model), finish_(finish), coriolis_(model.coriolis(d)) {}

  std::vector<Period<M>> trace;
  // Coriolis at the state the robot last reported (the callbacks' side channel: libfranka's
  // examples take it from franka::Model).
  const std::array<double, 7> &coriolis() const { return coriolis_; }
  bool resent = true;  // finishMotion's skipped stream re-sent its previous command, bitwise
  int updates = 0;

#ifdef MJF_FR3
  std::uint32_t startMotion(ri::Move::ControllerMode, ri::Move::MotionGeneratorMode,
                            const ri::Move::Deviation &, const ri::Move::Deviation &, bool,
                            const std::optional<std::vector<double>> &) override {
    return 1;
  }
  franka::RobotState updateMotion(const std::optional<ri::MotionGeneratorCommand> &m,
                                  const std::optional<ri::ControllerCommand> &c) override {
    return update(m ? &*m : nullptr, c ? &*c : nullptr);
  }
  void finishMotion(std::uint32_t, const std::optional<ri::MotionGeneratorCommand> &m,
                    const std::optional<ri::ControllerCommand> &c) override {
    finish(&*m, &*c);
  }
  std::array<double, 7> getUpperJointVelocityLimits(
      const std::array<double, 7> &q) const override {
    return kLimits.getUpperJointVelocityLimits(q);
  }
  std::array<double, 7> getLowerJointVelocityLimits(
      const std::array<double, 7> &q) const override {
    return kLimits.getLowerJointVelocityLimits(q);
  }
#else
  std::uint32_t startMotion(ri::Move::ControllerMode, ri::Move::MotionGeneratorMode,
                            const ri::Move::Deviation &, const ri::Move::Deviation &) override {
    return 1;
  }
  franka::RobotState update(const ri::MotionGeneratorCommand *m,
                            const ri::ControllerCommand *c) override {
    if (!m) return state();
    apply(*m, *c, MotionFinish::kNone);
    last_m_ = *m, last_c_ = *c;
    ++updates;
    return state();
  }
  void finishMotion(std::uint32_t, const ri::MotionGeneratorCommand *m,
                    const ri::ControllerCommand *c) override {
    finish(m, c);
  }
#endif
  void cancelMotion(std::uint32_t) override {}
  void throwOnMotionError(const franka::RobotState &, std::uint32_t) override {
    if (m_.status() != MotionStatus::kRunning)
      throw std::runtime_error("the reference motion ended: " + m_.reason());
  }
  franka::RealtimeConfig realtimeConfig() const noexcept override {
    return franka::RealtimeConfig::kIgnore;
  }

 private:
#ifdef MJF_FR3
  franka::RobotState update(const ri::MotionGeneratorCommand *m, const ri::ControllerCommand *c) {
    if (!m) return state();
    apply(*m, *c, MotionFinish::kNone);
    last_m_ = *m, last_c_ = *c;
    ++updates;
    return state();
  }
#endif
  void finish(const ri::MotionGeneratorCommand *m, const ri::ControllerCommand *c) {
    // The stream the finishing callback's order skipped must be re-sent as it was.
    if (!kFr3 && finish_ == MotionFinish::kGenerator) resent = c->tau_J_d == last_c_.tau_J_d;
    if (kFr3 && finish_ == MotionFinish::kController)
      resent = m->q_c == last_m_.q_c && m->dq_c == last_m_.dq_c &&
               m->O_T_EE_c == last_m_.O_T_EE_c && m->O_dP_EE_c == last_m_.O_dP_EE_c &&
               m->elbow_c == last_m_.elbow_c && m->valid_elbow == last_m_.valid_elbow;
    apply(*m, *c, finish_);
  }
  void apply(const ri::MotionGeneratorCommand &m, const ri::ControllerCommand &c,
             MotionFinish finish) {
    trace.push_back(step(m_, d_, K::command(m), c.tau_J_d.data(), finish));
    coriolis_ = model_.coriolis(d_);
  }
  franka::RobotState state() const {
    franka::RobotState s;
    const PandaModel &p = m_.panda();
    for (int j = 0; j < 7; ++j) {
      s.q[j] = d_->qpos[p.qadr[j]];
      s.dq[j] = d_->qvel[p.dadr[j]];
    }
    s.q_d = m_.q_d();
    s.dq_d = m_.dq_d();
    if (!trace.empty()) {
      s.ddq_d = trace.back().ddq_d;
      s.tau_J_d = trace.back().tau_published;
    }
    if constexpr (std::is_same_v<M, CartesianMotion>) {
      s.O_T_EE_c = m_.O_T_EE_c();
      s.O_dP_EE_c = m_.O_dP_EE_c();
      s.O_ddP_EE_c = m_.O_ddP_EE_c();
      s.elbow_c = m_.elbow_c();
      s.delbow_c = {m_.delbow_c(), 0.0};
      if (!trace.empty()) s.ddelbow_c = {trace.back().ddelbow_c, 0.0};
    }
    s.time = franka::Duration(static_cast<std::uint64_t>(updates));
    return s;
  }

  M &m_;
  mjData *d_;
  const TorqueControl &model_;
  MotionFinish finish_;
  std::array<double, 7> coriolis_;
  ri::MotionGeneratorCommand last_m_{};
  ri::ControllerCommand last_c_{};
};

struct World {
  mjModel *m;
  mjData *d;
  const PandaModel &panda;
  int home;
  void reset() const {
    mj_resetDataKeyframe(m, d, home);
    mj_forward(m, d);
  }
};

struct Result {
  bool ok = true;
  std::string what;  // the first difference, or the failure
};

// One case: the native motion against libfranka's loop on the reference motion.
template <class T>
Result run_case(const World &w, const std::vector<double> &commands,
                const std::vector<double> &targets, bool filter, MotionFinish finish,
                Defect defect, long long &torque_limited, long long &motion_limited,
                bool print) {
  using K = Kind<T>;
  using M = typename K::M;
  const int n = static_cast<int>(commands.size()) / K::width;
  const double cutoff = filter ? 100.0 : 1000.0;
  JointImpedanceLaw law;
  char buf[400];

  typename K::Config ca = K::config();
  ca.cutoff_frequency = cutoff;
  ca.external_torque = true;
  ca.torque = TorqueConfig{true, cutoff};
  w.reset();
  M a(w.panda, ca, law);
  a.start(w.d);
  std::vector<Period<M>> ta;
  if constexpr (std::is_same_v<M, Motion>)
    a.run(w.d, commands.data(), targets.data(), n, finish, &ta);
  else
    a.run(w.d, commands.data(), n, nullptr, targets.data(), finish, &ta);

  typename K::Config cb = K::config();
  cb.limit_rate = false;
  cb.cutoff_frequency = 1000.0;
  cb.external_torque = true;
  cb.torque = TorqueConfig{false, 1000.0};
  cb.add_coriolis = false;
  PassLaw pass;
  w.reset();
  M b(w.panda, cb, pass);
  b.start(w.d);
  TorqueControl model(w.panda);
  Robot<T> robot(b, w.d, model, finish);
  int motion_calls = 0, control_calls = 0;
  franka::RobotState previous{};
  auto control = [&](const franka::RobotState &s, franka::Duration) -> franka::Torques {
    const int k = std::min(control_calls++, n - 1);
    const franka::RobotState seen = defect == Defect::kLateState && k > 0 ? previous : s;
    previous = s;
    TorqueObservation o;
    o.q = seen.q, o.dq = seen.dq, o.q_d = seen.q_d, o.dq_d = seen.dq_d;
    std::array<double, 7> tau;
    law.torque(o, targets.data() + 7 * k, tau.data());
    for (int j = 0; j < 7; ++j) {
      tau[j] = tau[j] + robot.coriolis()[j];
      if (defect == Defect::kDoubleCoriolis) tau[j] += robot.coriolis()[j];
      if (defect == Defect::kDoubleFilter)
        tau[j] = franka::lowpassFilter(franka::kDeltaT, tau[j], s.tau_J_d[j], cutoff);
    }
    franka::Torques out(tau);
    return finish == MotionFinish::kController && k == n - 1 ? franka::MotionFinished(out) : out;
  };
  auto motion = [&](const franka::RobotState &, franka::Duration) -> T {
    const int k = std::min(motion_calls++, n - 1);
    T out = K::make(commands.data() + K::width * k);
    return finish == MotionFinish::kGenerator && k == n - 1 ? franka::MotionFinished(out) : out;
  };
  std::string thrown;
  try {
    franka::ControlLoop<T> loop(robot, control, motion, true, cutoff);
#ifdef MJF_FR3
    loop.loop();
#else
    loop();
#endif
  } catch (const std::exception &e) {
    thrown = e.what();
  }

  // Every period, bitwise.
  const std::vector<Period<M>> &tb = robot.trace;
  for (size_t k = 0; k < std::max(ta.size(), tb.size()); ++k) {
    if (k >= ta.size() || k >= tb.size()) {
      std::snprintf(buf, sizeof buf, "period %zu: %s ends after %zu periods (%s)", k,
                    k >= ta.size() ? "the native motion" : "libfranka's loop",
                    std::min(ta.size(), tb.size()),
                    k >= tb.size() && !thrown.empty() ? thrown.c_str() : "");
      return {false, buf};
    }
    const Fields fa = fields(ta[k]), fb = fields(tb[k]);
    for (size_t i = 0; i < fa.v.size(); ++i)
      if (std::bit_cast<std::uint64_t>(fa.v[i]) != std::bit_cast<std::uint64_t>(fb.v[i])) {
        std::snprintf(buf, sizeof buf, "period %zu: %s %.17g, libfranka's loop %.17g", k,
                      fa.names[i].c_str(), fa.v[i], fb.v[i]);
        return {false, buf};
      }
  }
  if (defect != Defect::kNone) return {true, "no difference"};
  for (const Period<M> &p : ta) {
    hash(fields(p).v);
    torque_limited += (p.flags & kMotionTorqueLimited) != 0;
    motion_limited += (p.flags & kMotionLimited) != 0;
  }

  // libfranka's order: the callbacks each version makes, and the stream a finish skips.
  const bool generator_finish = finish == MotionFinish::kGenerator;
  const int want_motion = kFr3 && !generator_finish ? n - 1 : n;
  const int want_control = !kFr3 && generator_finish ? n - 1 : n;
  const std::uint32_t skipped = kFr3 ? (generator_finish ? 0u : kMotionGeneratorSkipped)
                                     : (generator_finish ? kMotionLawSkipped : 0u);
  const std::uint32_t skip_flags = ta.back().flags & (kMotionGeneratorSkipped | kMotionLawSkipped);
  if (!thrown.empty() || a.status() != MotionStatus::kFinished ||
      b.status() != MotionStatus::kFinished || static_cast<int>(ta.size()) != n ||
      motion_calls != want_motion || control_calls != want_control || !robot.resent ||
      skip_flags != skipped) {
    std::snprintf(buf, sizeof buf,
                  "%s (%s), libfranka's loop %s (%s)%s; %zu periods of %d; callbacks: motion %d "
                  "(libfranka " MJF_LIBFRANKA " %d), control %d (%d); re-sent %s; skip flags %u "
                  "(%u)",
                  to_string(a.status()), a.reason().c_str(), to_string(b.status()),
                  b.reason().c_str(), thrown.c_str(), ta.size(), n, motion_calls, want_motion,
                  control_calls, want_control, robot.resent ? "yes" : "no", skip_flags, skipped);
    return {false, buf};
  }
  if (print) {
    const char *resent = kFr3 ? (generator_finish ? "" : "; the last motion command re-sent")
                              : (generator_finish ? "; the last torque re-sent" : "");
    std::printf("%s %s, %s, %s: %d periods, finished; callbacks: motion %d, control %d%s\n",
                kFr3 ? "FR3" : "Panda", K::name, filter ? "defaults" : "filter off",
                to_string(finish), n, motion_calls, control_calls, resent);
  }
  return {};
}

}  // namespace

int main(int argc, char **argv) {
  const char *xml = argc > 1 ? argv[1] : MJF_XML;
  char error[1000] = "";
  mjModel *m = mj_loadXML(xml, nullptr, error, sizeof error);
  if (!m) {
    std::fprintf(stderr, "FAIL: %s\n", error);
    return 1;
  }
  PandaModel panda(m, MJF_PROFILE);
  mjData *d = mj_makeData(m);
  const World w{m, d, panda, mj_name2id(m, mjOBJ_KEY, "home")};
  w.reset();
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = d->qpos[panda.qadr[j]];

  std::vector<double> pos, vel;
  for (const auto &r : position_commands(q0)) pos.insert(pos.end(), r.begin(), r.end());
  for (const auto &r : velocity_commands()) vel.insert(vel.end(), r.begin(), r.end());
  CartesianConfig tool;
  tool.NE_T_EE = example_tool();
  const std::vector<double> cpose =
      cartesian_pose_commands(CartesianMotion(panda, tool).forward(q0));
  const std::vector<double> cvel = cartesian_velocity_commands();

  long long cases = 0, periods = 0, torque_limited = 0, motion_limited = 0;
  auto check = [&](Result r, const std::string &name) {
    if (!r.ok) {
      std::printf("FAIL %s: %s\n", name.c_str(), r.what.c_str());
      std::exit(1);
    }
  };
  for (bool filter : {true, false})
    for (MotionFinish finish : {MotionFinish::kGenerator, MotionFinish::kController}) {
      const std::string tag = std::string(filter ? "defaults" : "filter off") + ", " +
                              to_string(finish);
      auto one = [&](auto type, const std::vector<double> &commands, int width) {
        using T = decltype(type);
        const int n = static_cast<int>(commands.size()) / width;
        check(run_case<T>(w, commands, pulses(n, 97), filter, finish, Defect::kNone,
                          torque_limited, motion_limited, true),
              std::string(Kind<T>::name) + ", " + tag);
        ++cases, periods += n;
      };
      one(franka::JointPositions(q0), pos, 7);
      one(franka::JointVelocities(std::array<double, 7>{}), vel, 7);
      one(franka::CartesianPose(kIdentityTransform), cpose, 16);
      one(franka::CartesianVelocities(std::array<double, 6>{}), cvel, 6);
    }
  if (torque_limited == 0) {
    std::printf("FAIL: the torque rate limiter never changed a torque\n");
    return 1;
  }

  // C2: each planted defect must show.
  const int n = static_cast<int>(pos.size()) / 7;
  for (Defect defect : {Defect::kLateState, Defect::kDoubleFilter, Defect::kDoubleCoriolis}) {
    long long unused = 0;
    const Result r = run_case<franka::JointPositions>(
        w, pos, pulses(n, 97), true, MotionFinish::kGenerator, defect, unused, unused, false);
    if (r.ok) {
      std::printf("FAIL planted defect, %s: no difference\n", to_string(defect));
      return 1;
    }
    std::printf("planted defect (joint position, defaults), %s: %s\n", to_string(defect),
                r.what.c_str());
  }

  std::printf("native trace digest %016llx\n", static_cast<unsigned long long>(digest));
  std::printf("PASS: every period of %lld combined motions (%lld periods; the torque rate-limited "
              "in %lld, the motion command in %lld) equals libfranka " MJF_LIBFRANKA
              "'s control loop on the same arm, bitwise, with its callback order\n",
              cases, periods, torque_limited, motion_limited);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
