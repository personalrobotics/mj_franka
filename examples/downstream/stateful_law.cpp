// A torque law with state of its own in a batch (docs/outcomes.md, "Stateful native laws"; #101),
// and the checks its author runs: restored vs uninterrupted, batch vs standalone, and A, B, A.
//
//   stateful_law [<panda.xml>]            offline: the packaged Panda by default
//
// IntegralLaw is libfranka 0.9.2's joint impedance law toward the desired joints q_d that the
// motion generator reports (JointImpedanceLaw), plus an integral term Ki * e, with e the integral
// of q_d - q over the motion's periods: 7 doubles that the law keeps from one period to the next.
// It declares them (state_size 7), saves and restores them (save_state, restore_state), and names
// what they mean (state_id: a hash of the law's type, its version and every gain), so a motion's
// checkpoint carries them in its law block and a batch's worker takes them only from the parent.
//
// From a parent that moved joint 4 and stopped (its integral is not zero), each check runs a joint
// position motion with an external torque (Motion, MotionPool):
//   restored vs uninterrupted  A for 300 periods, against A for 150, a capture, a fresh motion
//                              and law restored from it, then A's last 150: bitwise the same child
//                              and the same published torques
//   batch vs standalone        A, B and A on 2 workers: each child bitwise the standalone motion's
//   A, B, A                    A, B, A on one worker: both A's bitwise equal
//   hidden state               the same law declaring no state (state_size 0) while it keeps the
//                              integral: A, B, A must fail, since the second A starts from B's
//                              integral. This is the check that catches a law whose declaration
//                              is wrong: a batch trusts the declaration and cannot verify it.
// Prints one line per check. Exits 1 unless each holds (and the hidden state is caught).
#include <mj_franka/motion.hpp>
#include <mj_franka/torque_law.hpp>

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <numbers>
#include <span>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

class IntegralLaw final : public mjf::TorqueLaw {
 public:
  // declare false: the planted defect, a law that keeps its integral but declares no state.
  explicit IntegralLaw(bool declare = true) : declare_(declare) {}

  int target_width() const override { return 7; }  // a feedforward torque (N m)
  void torque(const mjf::TorqueObservation &o, const double *target,
              double *tau) noexcept override {
    if (o.period_steps == 0) e_.fill(0.0);  // a motion's first period starts the integral
    for (int j = 0; j < 7; ++j) {
      const double error = o.q_d[j] - o.q[j];
      e_[j] += error * kDt;
      tau[j] = kK[j] * error - kD[j] * o.dq[j] + kI[j] * e_[j] + target[j];
    }
  }
  void rest_target(const mjf::TorqueObservation &, const double *, double *out) noexcept override {
    std::fill(out, out + 7, 0.0);
  }

  // The state: the integral, 7 doubles. save_state and restore_state run on the motion's thread
  // (a worker): no allocation, lock or throw.
  int state_size() const override { return declare_ ? 7 : 0; }
  void save_state(double *out) const noexcept override { std::copy(e_.begin(), e_.end(), out); }
  void restore_state(const double *in) noexcept override { std::copy(in, in + 7, e_.begin()); }
  // What the state means: FNV-1a over the type's name and version, then every gain and the period
  // the integral assumes. Change the version whenever the state's meaning changes.
  std::uint64_t state_id() const override {
    std::uint64_t h = 1469598103934665603ULL;
    const auto add = [&h](const void *p, size_t n) {
      for (size_t i = 0; i < n; ++i)
        h = (h ^ static_cast<const unsigned char *>(p)[i]) * 1099511628211ULL;
    };
    const char name[] = "IntegralLaw/1";
    add(name, sizeof name);
    for (const auto *gains : {&kK, &kD, &kI}) add(gains->data(), sizeof(double) * 7);
    add(&kDt, sizeof kDt);
    return h ? h : 1;
  }

 private:
  // libfranka 0.9.2's examples/joint_impedance_control.cpp gains, and the integral's.
  static constexpr std::array<double, 7> kK{600, 600, 600, 600, 250, 150, 50};  // N m/rad
  static constexpr std::array<double, 7> kD{50, 50, 50, 50, 30, 25, 15};        // N m s/rad
  static constexpr std::array<double, 7> kI{200, 200, 200, 200, 100, 60, 20};   // N m/(rad s)
  static constexpr double kDt = 0.001;                                         // s
  bool declare_;
  std::array<double, 7> e_{};
};

constexpr int kPeriods = 300;

// n joint position commands from q, joint j moved by a along sin^2 over the n periods.
std::vector<double> move(const std::array<double, 7> &q, int j, double a, int n) {
  std::vector<double> out;
  for (int k = 1; k <= n; ++k) {
    const double s = std::sin(std::numbers::pi / 2 * k / n);
    for (int i = 0; i < 7; ++i) out.push_back(q[i] + (i == j ? a * s * s : 0.0));
  }
  return out;
}

struct Run {
  mjf::Checkpoint child;
  mjf::MotionStatus status;
  std::vector<std::array<double, 7>> published;  // the published torque per period
};

// A standalone motion with its own law, restored from parent, then the commands (the law's
// targets zero).
Run standalone(const mjf::PandaModel &panda, mjData *d, const mjf::MotionConfig &c,
               const mjf::Checkpoint &parent, const std::vector<double> &commands) {
  IntegralLaw law;
  mjf::Motion motion(panda, c, law);
  motion.restore(d, parent);
  const int n = static_cast<int>(commands.size() / 7);
  const std::vector<double> targets(commands.size(), 0.0);
  std::vector<mjf::MotionPeriod> trace;
  motion.run(d, commands.data(), targets.data(), n, mjf::MotionFinish::kNone, &trace);
  Run r{motion.capture(d), motion.status(), {}};
  for (const auto &p : trace) r.published.push_back(p.tau_published);
  return r;
}

// One batch of candidates from parent on one worker per law (the law's targets zero).
std::vector<mjf::Checkpoint> batch(const mjf::PandaModel &panda, const mjf::MotionConfig &c,
                                   std::span<mjf::TorqueLaw *const> laws,
                                   const mjf::Checkpoint &parent,
                                   const std::vector<std::vector<double>> &candidates) {
  mjf::MotionPool pool(panda, c, laws);
  const int n = static_cast<int>(candidates.size());
  const size_t stride = 7 * size_t(kPeriods);
  std::vector<double> commands, targets(size_t(n) * stride, 0.0);
  for (const auto &cmd : candidates) commands.insert(commands.end(), cmd.begin(), cmd.end());
  const std::vector<int> periods(n, kPeriods);
  std::vector<mjf::Checkpoint> children(n);
  std::vector<mjf::RolloutResult> results(n);
  pool.rollout(parent, commands.data(), stride, periods.data(), n, children, results.data(),
               targets.data(), stride);
  return children;
}

// The parent, with a law that declares its state or (declare false) hides it: from home, joint 4
// up 0.1 rad over 500 periods, then held 100. q1: its desired joints at the end.
mjf::Checkpoint make_parent(const mjf::PandaModel &panda, mjData *d, const mjf::MotionConfig &c,
                            bool declare, std::array<double, 7> &q1) {
  const mjModel *m = panda.model();
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = d->qpos[panda.qadr[j]];
  IntegralLaw law(declare);
  mjf::Motion motion(panda, c, law);
  motion.start(d);
  std::vector<double> commands = move(q0, 3, 0.1, 500);
  for (int k = 0; k < 100; ++k) commands.insert(commands.end(), commands.end() - 7, commands.end());
  const std::vector<double> targets(commands.size(), 0.0);
  motion.run(d, commands.data(), targets.data(), static_cast<int>(commands.size() / 7),
             mjf::MotionFinish::kNone);
  q1 = motion.q_d();
  return motion.capture(d);
}

// The A, B, A check: A, then B, then A again, on one worker, from one parent. A law whose state
// comes only from the parent gives two equal A's, bit for bit.
bool aba(const mjf::PandaModel &panda, const mjf::MotionConfig &c, mjf::TorqueLaw &law,
         const mjf::Checkpoint &parent, const std::vector<double> &a,
         const std::vector<double> &b) {
  mjf::TorqueLaw *laws[] = {&law};
  const std::vector<mjf::Checkpoint> children = batch(panda, c, laws, parent, {a, b, a});
  return children[0] == children[2];
}

}  // namespace

int main(int argc, char **argv) {
  const char *xml = argc > 1 ? argv[1] : MJF_PANDA_XML;
  char err[1000] = "";
  mjModel *m = mj_loadXML(xml, nullptr, err, sizeof err);
  if (!m) {
    std::fprintf(stderr, "cannot load %s: %s\n", xml, err);
    return 1;
  }
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
  mjData *d = mj_makeData(m);
  mjf::MotionConfig c;
  c.external_torque = true;

  std::array<double, 7> q1;
  const mjf::Checkpoint parent = make_parent(panda, d, c, true, q1);
  std::printf("parent: %s, law block %d doubles, law_id %016llx, integral[3] %.3e rad s\n",
              mjf::to_string(parent.status()), parent.law_size(),
              static_cast<unsigned long long>(parent.law_id()), parent.law()[3]);
  const std::vector<double> a = move(q1, 0, 0.1, kPeriods), b = move(q1, 1, -0.1, kPeriods);
  bool ok = parent.law_size() == 7 && parent.law_id() == IntegralLaw().state_id();

  {  // restored vs uninterrupted
    const Run whole = standalone(panda, d, c, parent, a);
    const Run head = standalone(panda, d, c, parent, {a.begin(), a.begin() + 7 * 150});
    const Run tail = standalone(panda, d, c, head.child, {a.begin() + 7 * 150, a.end()});
    bool same = tail.child == whole.child;
    for (int k = 0; k < kPeriods; ++k)
      same = same && (k < 150 ? head.published[k] : tail.published[k - 150]) == whole.published[k];
    std::printf("restored vs uninterrupted: %s\n", same ? "bitwise equal" : "DIFFERENT");
    ok = ok && same;
  }
  {  // batch vs standalone, on 2 workers
    IntegralLaw l0, l1;
    mjf::TorqueLaw *laws[] = {&l0, &l1};
    const std::vector<mjf::Checkpoint> children = batch(panda, c, laws, parent, {a, b, a});
    const Run ra = standalone(panda, d, c, parent, a), rb = standalone(panda, d, c, parent, b);
    const bool same = children[0] == ra.child && children[1] == rb.child && children[2] == ra.child;
    std::printf("batch vs standalone (2 workers): %s\n", same ? "bitwise equal" : "DIFFERENT");
    ok = ok && same;
  }
  {  // A, B, A, and the same law hiding its state (its parent then has no law block)
    IntegralLaw declared, hidden(false);
    const bool held = aba(panda, c, declared, parent, a, b);
    std::array<double, 7> q1_hidden;
    const mjf::Checkpoint hidden_parent = make_parent(panda, d, c, false, q1_hidden);
    const bool caught = !aba(panda, c, hidden, hidden_parent, a, b);
    std::printf("A, B, A: %s\n", held ? "both A's bitwise equal" : "the A's DIFFER");
    std::printf("hidden state (declared 0, keeps the integral): A, B, A %s\n",
                caught ? "fails, as it must" : "PASSES: the check missed it");
    ok = ok && held && caught;
  }
  mj_deleteData(d);
  mj_deleteModel(m);
  std::printf(ok ? "PASS\n" : "FAIL\n");
  return ok ? 0 : 1;
}
