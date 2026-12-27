// Stateful native laws in MotionPool and CartesianMotionPool (docs/outcomes.md, "Stateful native
// laws"; #101), on the Panda and the FR3, with defects planted in a test build of the library:
//
//   law_state <artifact.json>
//
// Built against mj_franka_planted (src/kernels.cpp, test_plants::defect). The law is IntegralLaw,
// examples/downstream/stateful_law.cpp's: libfranka's joint impedance law toward the desired joints
// plus Ki times the integral of q_d - q, 7 doubles of state, saved into and restored from a
// checkpoint's law block, with a state_id that hashes its type and gains. Each arm starts at its
// home keyframe; the parent is the standalone motion with an external torque (a joint position
// motion, or a Cartesian pose motion), moved for 500 periods and held for 100, so that its
// integral is not zero. Candidates are 300 periods from the parent's desired state: A, B and C
// move one joint (0.1, -0.1, 0.2 rad) or the end effector (2 cm along y, -z, x), along sin^2, each
// with its own feedforward target. Per arm and kernel:
//
//   law block           the parent's and every child's law block holds 7 doubles with the law's
//                       state_id, the parent's not all zero; a JointImpedanceLaw motion's
//                       checkpoint has none (law_size 0, law_id 0) and today's buffer size
//   restored            A for 300 periods standalone, against A for 150, a capture, a fresh motion
//                       and law restored from it, then A's last 150: the same child and published
//                       torques; and in a batch on one worker, A split at 150 and continued from
//                       its child: the same child
//   batch vs standalone A, B, C, A, B, C on 4 workers: each child, result and trace's t and q
//                       bitwise the standalone motion's from the parent
//   workers             1, 4 and 16 workers: children, results and traces bitwise the same
//   A, B, A             on one worker: both A's bitwise equal
//   judge stop          A twice on 2 workers, a callback stopping the first at period 150: judge
//                       (reason 7, 150 periods, stop_step 1) with cause application, the second
//                       complete with cause none; the stopped child bitwise A's standalone child
//                       after 150 periods, law block included, and a batch from it of A's last
//                       150 periods ending bitwise at the second's child
//   second generation   a batch from B's child (A and B again, from its desired state) on 4
//                       workers equals the standalone motion restored from that child, and the
//                       standalone motion that ran B and continued without a checkpoint
//   planted             a worker's restore that leaves the law the state its previous candidate
//                       left (kSkipLawState, as if restore_state were skipped) must fail A, B, A
//                       and the split; the same law declaring no state while it keeps the integral
//                       must fail A, B, A (the declaration is trusted, not verified)
//   refusals            at construction, before any worker: an undeclared law, a law with state and
//                       state_id 0, a law whose state_id or state_size is not law 0's; a standalone
//                       motion with state and state_id 0. At a batch, before any worker is touched
//                       (the next valid batch is bitwise a fresh pool's): a parent without a law
//                       block for the stateful pool, a parent with one for a pool whose law has
//                       none, and a parent of a law with another state_id (other gains). A
//                       standalone motion's restore of another law's checkpoint, leaving the
//                       motion and mjData unchanged. Each message names both law blocks
//
// Writes <artifact.json>: per arm and kernel, which checks hold, and a digest of the clean
// children; no timings, so two runs produce the same bytes (compare with cmp). Exits 1 if any
// expectation fails.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/terminate.hpp"
#include "mj_franka/torque_law.hpp"

namespace mj_franka::test_plants {
extern int defect;  // src/kernels.cpp, in the MJF_TEST_PLANTS build
constexpr int kSkipLawState = 6;
}  // namespace mj_franka::test_plants

using namespace mj_franka;

namespace {

constexpr int T = 300, W = kImpedanceTraceWidth;

// examples/downstream/stateful_law.cpp's law. scale multiplies Ki (another state_id); declare
// false hides the integral behind state_size 0; pad declares that many more doubles (zeros) with
// the same state_id.
class IntegralLaw final : public TorqueLaw {
 public:
  explicit IntegralLaw(double scale = 1.0, bool declare = true, int pad = 0)
      : scale_(scale), declare_(declare), pad_(pad) {}
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &o, const double *target, double *tau) noexcept override {
    if (o.period_steps == 0) e_.fill(0.0);
    for (int j = 0; j < 7; ++j) {
      const double error = o.q_d[j] - o.q[j];
      e_[j] += error * kDt;
      tau[j] = kK[j] * error - kD[j] * o.dq[j] + scale_ * kI[j] * e_[j] + target[j];
    }
  }
  void rest_target(const TorqueObservation &, const double *, double *out) noexcept override {
    std::fill(out, out + 7, 0.0);
  }
  int state_size() const override { return declare_ ? 7 + pad_ : 0; }
  void save_state(double *out) const noexcept override {
    std::copy(e_.begin(), e_.end(), out);
    std::fill(out + 7, out + 7 + pad_, 0.0);
  }
  void restore_state(const double *in) noexcept override { std::copy(in, in + 7, e_.begin()); }
  std::uint64_t state_id() const override {
    std::uint64_t h = 1469598103934665603ULL;
    const auto add = [&h](const void *p, size_t n) {
      for (size_t i = 0; i < n; ++i)
        h = (h ^ static_cast<const unsigned char *>(p)[i]) * 1099511628211ULL;
    };
    const char name[] = "IntegralLaw/1";
    add(name, sizeof name);
    for (const auto *gains : {&kK, &kD, &kI}) add(gains->data(), sizeof(double) * 7);
    add(&scale_, sizeof scale_);
    add(&kDt, sizeof kDt);
    return h ? h : 1;
  }

 private:
  static constexpr std::array<double, 7> kK{600, 600, 600, 600, 250, 150, 50};
  static constexpr std::array<double, 7> kD{50, 50, 50, 50, 30, 25, 15};
  static constexpr std::array<double, 7> kI{200, 200, 200, 200, 100, 60, 20};
  static constexpr double kDt = 0.001;
  double scale_;
  bool declare_;
  int pad_;
  std::array<double, 7> e_{};
};

// Stops candidate 0 with reason 7 after period 149's step (its 150th period).
struct StopAt150 final : Terminate {
  std::unique_ptr<Terminate> clone() const override { return std::make_unique<StopAt150>(); }
  int check(const StepView &v) noexcept override {
    return v.candidate == 0 && v.period == 149 ? 7 : 0;
  }
};

// A law that leaves its state undeclared (TorqueLaw's default state_size, -1), and one that
// declares state with TorqueLaw's default state_id, 0.
struct UndeclaredLaw final : TorqueLaw {
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &, const double *, double *tau) noexcept override {
    std::fill(tau, tau + 7, 0.0);
  }
};
struct NoIdLaw final : TorqueLaw {
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &, const double *, double *tau) noexcept override {
    std::fill(tau, tau + 7, 0.0);
  }
  int state_size() const override { return 7; }
};

std::string hex(std::uint64_t v) {
  char s[17];
  std::snprintf(s, sizeof s, "%016" PRIx64, v);
  return s;
}
std::uint64_t fnv(const std::vector<Checkpoint> &cs) {
  std::uint64_t h = 1469598103934665603ull;
  const auto add = [&h](const void *p, size_t n) {
    for (size_t i = 0; i < n; ++i)
      h = (h ^ static_cast<const unsigned char *>(p)[i]) * 1099511628211ull;
  };
  for (const Checkpoint &c : cs) {
    const std::uint64_t id = c.law_id();
    add(&id, sizeof id);
    add(c.data().data(), c.data().size() * sizeof(double));
  }
  return h;
}

template <class F>
bool refused(F &&f, std::initializer_list<const char *> needles) {
  try {
    f();
  } catch (const std::invalid_argument &e) {
    const std::string m = e.what();
    for (const char *n : needles)
      if (m.find(n) == std::string::npos) {
        std::printf("    unexpected message: %s\n", m.c_str());
        return false;
      }
    return true;
  } catch (...) {
    return false;
  }
  return false;
}

double smooth(int k, int n) {
  const double s = std::sin(std::numbers::pi / 2 * std::min(k, n) / n);
  return s * s;
}

struct Run {
  std::vector<Checkpoint> children;
  std::vector<RolloutResult> results;
  std::vector<double> trace;
};

bool same(const RolloutResult &a, const RolloutResult &b) {
  return a.status == b.status && a.periods == b.periods && a.steps == b.steps &&
         a.stop_step == b.stop_step;
}
bool same_doubles(const std::vector<double> &a, const std::vector<double> &b) {
  return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0;
}

// One kernel with an external torque, uniformly: MotionPool (joint positions, 7 per period) or
// CartesianMotionPool (poses, 16 column-major per period, no elbow).
struct Kernel {
  bool cartesian;
  const PandaModel &panda;
  MotionConfig mc;
  CartesianConfig cc;
  Kernel(bool cartesian, const PandaModel &panda) : cartesian(cartesian), panda(panda) {
    mc.external_torque = true;
    cc.external_torque = true;
  }
  const char *name() const { return cartesian ? "CartesianMotionPool" : "MotionPool"; }
  int width() const { return cartesian ? 16 : 7; }

  // A standalone motion on law, restored from parent (or started at d when parent is null),
  // run on commands and targets; its published torques and q per period, and its capture.
  struct Standalone {
    Checkpoint child;
    MotionStatus status;
    std::vector<double> published, q, t;
  };
  Standalone standalone(TorqueLaw &law, mjData *d, const Checkpoint *parent,
                        const std::vector<double> &commands, const std::vector<double> &targets,
                        const std::function<void(Standalone &)> &more = {}) const {
    Standalone s;
    const int n = static_cast<int>(commands.size() / width());
    const auto keep = [&s](const auto &trace) {
      for (const auto &p : trace) {
        s.published.insert(s.published.end(), p.tau_published.begin(), p.tau_published.end());
        s.q.insert(s.q.end(), p.q.begin(), p.q.end());
        s.t.push_back(p.time);
      }
    };
    if (cartesian) {
      CartesianMotion m(panda, cc, law);
      if (parent) m.restore(d, *parent);
      else m.start(d);
      std::vector<CartesianPeriod> trace;
      m.run(d, commands.data(), n, nullptr, targets.data(), MotionFinish::kNone, &trace);
      keep(trace);
      s.child = m.capture(d), s.status = m.status();
    } else {
      Motion m(panda, mc, law);
      if (parent) m.restore(d, *parent);
      else m.start(d);
      std::vector<MotionPeriod> trace;
      m.run(d, commands.data(), targets.data(), n, MotionFinish::kNone, &trace);
      keep(trace);
      s.child = m.capture(d), s.status = m.status();
    }
    if (more) more(s);
    return s;
  }

  // A batch on laws (one per worker), the candidates' commands and targets laid out T per
  // candidate, periods each.
  Run batch(std::span<TorqueLaw *const> laws, const Checkpoint &parent,
            const std::vector<std::vector<double>> &commands,
            const std::vector<std::vector<double>> &targets, std::vector<int> periods = {},
            const Terminate *terminate = nullptr, RolloutOutcome *outcomes = nullptr) const {
    const int n = static_cast<int>(commands.size());
    if (periods.empty()) periods.assign(n, T);
    const size_t cs = size_t(T) * width(), ts = size_t(T) * 7;
    std::vector<double> c(n * cs, 0.0), t(n * ts, 0.0);
    for (int i = 0; i < n; ++i) {
      std::copy(commands[i].begin(), commands[i].end(), c.begin() + i * cs);
      std::copy(targets[i].begin(), targets[i].end(), t.begin() + i * ts);
    }
    Run r;
    r.children.resize(n), r.results.resize(n);
    r.trace.assign(size_t(n) * T * W, std::numeric_limits<double>::quiet_NaN());
    if (cartesian) {
      CartesianMotionPool pool(panda, cc, laws);
      pool.rollout(parent, c.data(), cs, nullptr, 0, periods.data(), n, r.children,
                   r.results.data(), t.data(), ts, nullptr, r.trace.data(), size_t(T) * W,
                   outcomes, nullptr, terminate);
    } else {
      MotionPool pool(panda, mc, laws);
      pool.rollout(parent, c.data(), cs, periods.data(), n, r.children, r.results.data(),
                   t.data(), ts, nullptr, r.trace.data(), size_t(T) * W, outcomes, nullptr,
                   terminate);
    }
    return r;
  }

  // The parent: from home, 500 periods of a move (joint 4 up 0.1 rad, or the end effector 2 cm up)
  // then 100 held, on law. reference: its desired joints or pose at the end.
  Checkpoint parent(TorqueLaw &law, mjData *d, std::vector<double> &reference) const {
    const mjModel *m = panda.model();
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    std::vector<double> commands;
    if (cartesian) {
      CartesianMotion probe(panda, cc, law);
      probe.start(d);
      const std::array<double, 16> p0 = probe.O_T_EE_c();
      for (int k = 1; k <= 600; ++k) {
        std::array<double, 16> p = p0;
        p[14] += 0.02 * smooth(k, 500);
        commands.insert(commands.end(), p.begin(), p.end());
      }
    } else {
      for (int k = 1; k <= 600; ++k)
        for (int j = 0; j < 7; ++j)
          commands.push_back(d->qpos[panda.qadr[j]] + (j == 3 ? 0.1 * smooth(k, 500) : 0.0));
    }
    const std::vector<double> targets(600 * 7, 0.0);
    Standalone s = standalone(law, d, nullptr, commands, targets);
    reference.assign(commands.end() - width(), commands.end());
    return s.child;
  }

  // Candidate kind (0 A, 1 B, 2 C) from reference.
  std::vector<double> commands(const std::vector<double> &reference, int kind) const {
    std::vector<double> out;
    for (int k = 1; k <= T; ++k) {
      std::vector<double> c = reference;
      const double s = smooth(k, T);
      if (cartesian) c[kind == 0 ? 13 : kind == 1 ? 14 : 12] += (kind == 1 ? -0.02 : 0.02) * s;
      else c[kind == 0 ? 0 : kind == 1 ? 1 : 5] += (kind == 1 ? -0.1 : kind == 0 ? 0.1 : 0.2) * s;
      out.insert(out.end(), c.begin(), c.end());
    }
    return out;
  }
  // Candidate kind's feedforward: a torque on one joint, reached smoothly.
  static std::vector<double> targets(int kind) {
    std::vector<double> out(7 * T, 0.0);
    const int j = kind == 0 ? 1 : kind == 1 ? 3 : 0;
    for (int k = 0; k < T; ++k) out[7 * k + j] = 0.3 * smooth(k, T);
    return out;
  }
  // The desired joints or pose a checkpoint holds, through a standalone motion restored from it.
  std::vector<double> reference_of(const Checkpoint &c, mjData *d) const {
    IntegralLaw law;
    if (cartesian) {
      CartesianMotion m(panda, cc, law);
      m.restore(d, c);
      return {m.O_T_EE_c().begin(), m.O_T_EE_c().end()};
    }
    Motion m(panda, mc, law);
    m.restore(d, c);
    return {m.q_d().begin(), m.q_d().end()};
  }
};

// Owned laws and their pointers.
struct Laws {
  std::vector<std::unique_ptr<TorqueLaw>> own;
  std::vector<TorqueLaw *> ptrs;
  template <class Make>
  Laws(int n, Make make) {
    for (int i = 0; i < n; ++i) own.push_back(make()), ptrs.push_back(own.back().get());
  }
  std::span<TorqueLaw *const> span() const { return ptrs; }
};
Laws integral(int n, double scale = 1.0, bool declare = true) {
  return Laws(n, [&] { return std::make_unique<IntegralLaw>(scale, declare); });
}

// Whether a batch's candidate i equals the standalone run s: child, result, trace t and q.
bool equals(const Run &r, int i, const Kernel::Standalone &s) {
  RolloutResult want;
  want.status =
      s.status == MotionStatus::kRunning ? RolloutStatus::kComplete : RolloutStatus::kFault;
  want.periods = T, want.steps = T;
  bool ok = r.children[i] == s.child && same(r.results[i], want);
  for (int k = 0; k < T && ok; ++k) {
    const double *row = r.trace.data() + (size_t(i) * T + k) * W;
    ok = row[0] == s.t[k] && std::memcmp(row + 1, s.q.data() + 7 * k, 7 * sizeof(double)) == 0;
  }
  return ok;
}
bool same_runs(const Run &a, const Run &b) {
  bool ok = a.children.size() == b.children.size();
  for (size_t i = 0; ok && i < a.children.size(); ++i)
    ok = a.children[i] == b.children[i] && same(a.results[i], b.results[i]);
  return ok && a.trace.size() == b.trace.size() &&
         std::memcmp(a.trace.data(), b.trace.data(), a.trace.size() * sizeof(double)) == 0;
}

struct Checks {
  std::vector<std::pair<std::string, bool>> items;
  void add(const std::string &name, bool ok) { items.emplace_back(name, ok); }
};

Checks run_kernel(const Kernel &k, mjData *d, std::string &digest) {
  namespace tp = test_plants;
  Checks out;
  const IntegralLaw proto;
  std::vector<double> ref;
  IntegralLaw parent_law;
  const Checkpoint parent = k.parent(parent_law, d, ref);
  std::vector<std::vector<double>> cmd, tgt;
  for (int kind = 0; kind < 3; ++kind)
    cmd.push_back(k.commands(ref, kind)), tgt.push_back(k.targets(kind));
  const auto alone = [&](const Checkpoint &from, int kind) {
    IntegralLaw law;
    return k.standalone(law, d, &from, cmd[kind], tgt[kind]);
  };

  // The law block.
  {
    bool nonzero = false;
    for (double x : parent.law()) nonzero = nonzero || x != 0.0;
    JointImpedanceLaw plain_law;
    const Checkpoint plain = [&] {
      const std::vector<double> c = k.commands(k.reference_of(parent, d), 0);
      const std::vector<double> zero(7 * T, 0.0);
      Kernel::Standalone s = k.standalone(plain_law, d, nullptr, c, zero);
      return s.child;
    }();
    out.add("law block: the parent's holds 7 doubles with the law's state_id, not all zero",
            parent.law_size() == 7 && parent.law_id() == proto.state_id() && nonzero);
    out.add("law block: a JointImpedanceLaw motion's checkpoint has none, today's size",
            plain.law_size() == 0 && plain.law_id() == 0 && plain.law().empty() &&
                plain.data().size() == size_t(plain.world_size() + 36 + plain.control_size() +
                                              plain.extra_size()));
  }
  // Restored vs uninterrupted, standalone and in a batch.
  {
    const Kernel::Standalone whole = alone(parent, 0);
    IntegralLaw l1, l2;
    const std::vector<double> head_c(cmd[0].begin(), cmd[0].begin() + 150 * k.width()),
        tail_c(cmd[0].begin() + 150 * k.width(), cmd[0].end());
    const std::vector<double> head_t(tgt[0].begin(), tgt[0].begin() + 150 * 7),
        tail_t(tgt[0].begin() + 150 * 7, tgt[0].end());
    const Kernel::Standalone head = k.standalone(l1, d, &parent, head_c, head_t);
    const Kernel::Standalone tail = k.standalone(l2, d, &head.child, tail_c, tail_t);
    std::vector<double> joined = head.published;
    joined.insert(joined.end(), tail.published.begin(), tail.published.end());
    out.add("restored vs uninterrupted, standalone: child and published torques",
            tail.child == whole.child && same_doubles(joined, whole.published) &&
                whole.child.law_size() == 7);
  }
  const auto split_ok = [&](std::span<TorqueLaw *const> laws, const Checkpoint &from) {
    const Run whole = k.batch(laws, from, {cmd[0]}, {tgt[0]});
    const Run head = k.batch(laws, from, {cmd[0]}, {tgt[0]}, {150});
    std::vector<double> c(cmd[0].size()), t(tgt[0].size(), 0.0);
    for (int p = 0; p < T; ++p) {
      const int q = std::min(T - 1, p + 150);
      std::copy(cmd[0].begin() + q * k.width(), cmd[0].begin() + (q + 1) * k.width(),
                c.begin() + p * k.width());
      std::copy(tgt[0].begin() + q * 7, tgt[0].begin() + (q + 1) * 7, t.begin() + p * 7);
    }
    const Run tail = k.batch(laws, head.children[0], {c}, {t}, {T - 150});
    return tail.children[0] == whole.children[0];
  };
  {
    const Laws one = integral(1);
    out.add("restored vs uninterrupted, a batch on one worker split at 150",
            split_ok(one.span(), parent));
  }
  // Batch vs standalone, workers.
  const std::vector<std::vector<double>> six_c{cmd[0], cmd[1], cmd[2], cmd[0], cmd[1], cmd[2]},
      six_t{tgt[0], tgt[1], tgt[2], tgt[0], tgt[1], tgt[2]};
  Run b4;
  {
    const Laws four = integral(4);
    b4 = k.batch(four.span(), parent, six_c, six_t);
    bool ok = true;
    for (int i = 0; i < 6; ++i) ok = ok && equals(b4, i, alone(parent, i % 3));
    bool law_blocks = true;
    for (const Checkpoint &c : b4.children)
      law_blocks = law_blocks && c.law_size() == 7 && c.law_id() == proto.state_id();
    out.add("batch vs standalone on 4 workers: children, results, trace t and q", ok && law_blocks);
    digest = hex(fnv(b4.children));
    bool workers = true;
    for (int w : {1, 16}) {
      const Laws lw = integral(w);
      workers = workers && same_runs(k.batch(lw.span(), parent, six_c, six_t), b4);
    }
    out.add("1, 4 and 16 workers bitwise the same", workers);
  }
  // A, B, A on one worker.
  const auto aba = [&](std::span<TorqueLaw *const> laws, const Checkpoint &from) {
    const Run r = k.batch(laws, from, {cmd[0], cmd[1], cmd[0]}, {tgt[0], tgt[1], tgt[0]});
    return r.children[0] == r.children[2] && same(r.results[0], r.results[2]) &&
           std::memcmp(r.trace.data(), r.trace.data() + 2 * T * W, T * W * sizeof(double)) == 0;
  };
  {
    const Laws one = integral(1);
    out.add("A, B, A on one worker", aba(one.span(), parent));
  }
  // A judge stop: the callback's child carries the law block, and branches like any other.
  {
    const Laws two = integral(2);
    const StopAt150 stop;
    std::vector<RolloutOutcome> rec(2);
    const Run r = k.batch(two.span(), parent, {cmd[0], cmd[0]}, {tgt[0], tgt[0]}, {}, &stop,
                          rec.data());
    const RolloutResult &j = r.results[0];
    const bool judged = j.status == RolloutStatus::kJudge && j.reason == 7 && j.periods == 150 &&
                        j.stop_step == 1 && rec[0].cause == RolloutCause::kApplication &&
                        rec[0].app_reason == 7 && r.results[1].status == RolloutStatus::kComplete &&
                        rec[1].cause == RolloutCause::kNone;
    IntegralLaw law;
    const std::vector<double> head_c(cmd[0].begin(), cmd[0].begin() + 150 * k.width()),
        head_t(tgt[0].begin(), tgt[0].begin() + 150 * 7);
    const Kernel::Standalone head = k.standalone(law, d, &parent, head_c, head_t);
    std::vector<double> c(cmd[0].size()), t(tgt[0].size(), 0.0);
    for (int p = 0; p < T; ++p) {
      const int q = std::min(T - 1, p + 150);
      std::copy(cmd[0].begin() + q * k.width(), cmd[0].begin() + (q + 1) * k.width(),
                c.begin() + p * k.width());
      std::copy(tgt[0].begin() + q * 7, tgt[0].begin() + (q + 1) * 7, t.begin() + p * 7);
    }
    const Run tail = k.batch(two.span(), r.children[0], {c}, {t}, {T - 150});
    out.add("judge stop: judge with cause application, child bitwise the standalone's, branches",
            judged && r.children[0].law_size() == 7 && r.children[0] == head.child &&
                tail.children[0] == r.children[1]);
  }
  // A second generation from B's child.
  {
    const Checkpoint &child = b4.children[1];
    const std::vector<double> ref2 = k.reference_of(child, d);
    const std::vector<std::vector<double>> c2{k.commands(ref2, 0), k.commands(ref2, 1)};
    const std::vector<std::vector<double>> t2{tgt[0], tgt[1]};
    const Laws four = integral(4);
    const Run g2 = k.batch(four.span(), child, c2, t2);
    bool ok = true;
    for (int i = 0; i < 2; ++i) {
      IntegralLaw law;
      ok = ok && equals(g2, i, k.standalone(law, d, &child, c2[i], t2[i]));
    }
    // B then A, uninterrupted: one standalone motion, no checkpoint between.
    IntegralLaw law;
    std::vector<double> bc = cmd[1], bt = tgt[1];
    bc.insert(bc.end(), c2[0].begin(), c2[0].end());
    bt.insert(bt.end(), t2[0].begin(), t2[0].end());
    const Kernel::Standalone through = k.standalone(law, d, &parent, bc, bt);
    out.add("second generation from a child: standalone from the child, and B then A uninterrupted",
            ok && g2.children[0] == through.child);
  }
  // Planted defects.
  {
    const Laws one = integral(1);
    tp::defect = tp::kSkipLawState;
    bool skip_aba = true, skip_split = true;
    try {
      skip_aba = aba(one.span(), parent);
      skip_split = split_ok(one.span(), parent);
    } catch (const std::exception &) {
    }
    tp::defect = 0;
    out.add("planted: a restore that skips the law's state fails A, B, A and the split",
            !skip_aba && !skip_split);
    IntegralLaw hidden_parent_law(1.0, false);
    std::vector<double> href;
    const Checkpoint hidden_parent = k.parent(hidden_parent_law, d, href);
    const Laws hidden = integral(1, 1.0, false);
    out.add("planted: a law that declares 0 but keeps the integral fails A, B, A",
            hidden_parent.law_size() == 0 && !aba(hidden.span(), hidden_parent));
  }
  // Refusals at construction, before any worker (laws 0 to 2 there have target width 7; law 3
  // or law 1 the defect).
  {
    const auto pool_refuses = [&](std::vector<TorqueLaw *> on,
                                  std::initializer_list<const char *> needles) {
      const std::span<TorqueLaw *const> s(on);
      return refused([&] {
        if (k.cartesian) CartesianMotionPool p(k.panda, k.cc, s);
        else MotionPool p(k.panda, k.mc, s);
      }, needles);
    };
    IntegralLaw a, b, other(2.0), padded(1.0, true, 1);
    UndeclaredLaw undeclared;
    NoIdLaw noid;
    out.add("refused: an undeclared law",
            pool_refuses({&a, &undeclared}, {"law 1 does not declare its state (state_size -1)"}));
    out.add("refused: a law with state and state_id 0",
            pool_refuses({&a, &b, &noid}, {"law 2 declares state (state_size 7) with state_id 0"}));
    out.add("refused: a law with another state_id",
            pool_refuses({&a, &other},
                         {"law 1's state (state_size 7, state_id", "is not law 0's"}));
    out.add("refused: a law with another state_size",
            pool_refuses({&a, &padded},
                         {"law 1's state (state_size 8", "is not law 0's (state_size 7"}));
    out.add("refused: a standalone motion with state and state_id 0",
            refused([&] {
              if (k.cartesian) CartesianMotion m(k.panda, k.cc, noid);
              else Motion m(k.panda, k.mc, noid);
            }, {"declares state (state_size 7)", "state_id other than 0"}));
  }
  // Refusals at a batch: another law's parent. The pool is then unchanged: its next batch is
  // bitwise a fresh pool's.
  {
    JointImpedanceLaw plain_law;
    std::vector<double> pref;
    const Checkpoint plain_parent = k.parent(plain_law, d, pref);
    IntegralLaw other_law(2.0);
    std::vector<double> oref;
    const Checkpoint other_parent = k.parent(other_law, d, oref);
    const Laws two = integral(2);
    std::vector<JointImpedanceLaw> jl(2);
    std::vector<TorqueLaw *> jp{&jl[0], &jl[1]};
    const size_t cs = size_t(T) * k.width(), ts = size_t(T) * 7;
    std::vector<double> c(cs), t(ts);
    std::copy(cmd[0].begin(), cmd[0].end(), c.begin());
    std::copy(tgt[0].begin(), tgt[0].end(), t.begin());
    const int periods = T;
    const auto attempt = [&](std::span<TorqueLaw *const> laws, const Checkpoint &bad,
                             const Checkpoint &good, std::initializer_list<const char *> needles) {
      std::vector<Checkpoint> kids(1);
      std::vector<RolloutResult> res(1);
      bool refusal = false, unchanged = false;
      const auto rollout = [&](auto &pool, const Checkpoint &from) {
        if constexpr (std::is_same_v<std::decay_t<decltype(pool)>, CartesianMotionPool>)
          pool.rollout(from, c.data(), cs, nullptr, 0, &periods, 1, kids, res.data(), t.data(), ts);
        else
          pool.rollout(from, c.data(), cs, &periods, 1, kids, res.data(), t.data(), ts);
      };
      const auto run = [&](auto &pool) {
        refusal = refused([&] { rollout(pool, bad); }, needles);
        rollout(pool, good);
        const Checkpoint after = kids[0];
        const Run fresh = k.batch(laws, good, {cmd[0]}, {tgt[0]});
        unchanged = after == fresh.children[0];
      };
      if (k.cartesian) {
        CartesianMotionPool pool(k.panda, k.cc, laws);
        run(pool);
      } else {
        MotionPool pool(k.panda, k.mc, laws);
        run(pool);
      }
      return refusal && unchanged;
    };
    out.add("refused at a batch: a parent without a law block, by the stateful pool",
            attempt(two.span(), plain_parent, parent,
                    {"law state is another law's", "its law block: none",
                     ("7 doubles, law_id " + hex(proto.state_id())).c_str()}));
    out.add("refused at a batch: a parent with a law block, by a pool whose law has none",
            attempt(jp, parent, plain_parent,
                    {"law state is another law's", "this control's law: none"}));
    out.add("refused at a batch: a parent of a law with another state_id",
            attempt(two.span(), other_parent, parent,
                    {"law state is another law's", hex(other_law.state_id()).c_str(),
                     hex(proto.state_id()).c_str()}));
    // A standalone restore of another law's checkpoint changes nothing.
    IntegralLaw law;
    const mjModel *m = k.panda.model();
    bool ok = false;
    const auto check = [&](auto &motion) {
      motion.restore(d, parent);
      const Checkpoint before = motion.capture(d);
      std::vector<double> state(mj_stateSize(m, mjSTATE_INTEGRATION));
      mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
      ok = refused([&] { motion.restore(d, other_parent); },
                   {"law state is another law's", hex(other_law.state_id()).c_str()});
      std::vector<double> after(state.size());
      mj_getState(m, d, after.data(), mjSTATE_INTEGRATION);
      ok = ok && motion.capture(d) == before && same_doubles(state, after);
    };
    if (k.cartesian) {
      CartesianMotion motion(k.panda, k.cc, law);
      check(motion);
    } else {
      Motion motion(k.panda, k.mc, law);
      check(motion);
    }
    out.add("refused: a standalone restore of another law's checkpoint, nothing changed", ok);
  }
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: law_state <artifact.json>\n");
    return 2;
  }
  const std::string artifact = argv[1];
  struct Robot {
    const char *name, *xml;
    PandaConfig cfg;
  } robots[] = {{"panda", MJF_PANDA_XML, PandaConfig::panda()},
                {"fr3", MJF_FR3_XML, PandaConfig::fr3()}};
  int failures = 0;
  std::ostringstream json;
  json << "{\n";
  for (const Robot &robot : robots) {
    char err[1000] = "";
    mjModel *m = mj_loadXML(robot.xml, nullptr, err, sizeof err);
    if (!m) {
      std::fprintf(stderr, "cannot load %s: %s\n", robot.xml, err);
      return 1;
    }
    {
      const PandaModel panda(m, robot.cfg);
      mjData *d = mj_makeData(m);
      json << "  \"" << robot.name << "\": {\n";
      for (bool cartesian : {false, true}) {
        const Kernel k(cartesian, panda);
        std::string digest;
        const Checks c = run_kernel(k, d, digest);
        json << "    \"" << k.name() << "\": {";
        for (const auto &[name, ok] : c.items) {
          failures += !ok;
          std::printf("%-6s %-19s %-95s %s\n", robot.name, k.name(), name.c_str(),
                      ok ? "ok" : "FAIL");
          json << "\"" << name << "\": " << (ok ? "true" : "false") << ", ";
        }
        json << "\"children\": \"" << digest << "\"}" << (cartesian ? "\n" : ",\n");
      }
      json << "  },\n";
      mj_deleteData(d);
    }
    mj_deleteModel(m);
  }
  json << "  \"pass\": " << (failures ? "false" : "true") << "\n}\n";
  const std::string tmp = artifact + ".part";
  FILE *f = std::fopen(tmp.c_str(), "wb");
  if (!f) return 1;
  const std::string s = json.str();
  std::fwrite(s.data(), 1, s.size(), f);
  std::fclose(f);
  std::filesystem::rename(tmp, artifact);
  std::printf(failures ? "FAIL (%d)\n" : "PASS\n", failures);
  return failures ? 1 : 0;
}
