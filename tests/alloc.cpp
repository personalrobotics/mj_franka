// Steady state allocates nothing (issue #2): after a warmup batch, further batches through a pool
// (one worker, and several) and further ticks through a bare controller make no C++ allocation
// and no MuJoCo allocation, on free-motion, sustained-contact and reflex-terminated edges of the
// packaged Panda pressing on a table (packaged_scene.hpp's two parents and 36 edges). The
// same for TorquePool, JointImpedancePool and MotionPool (#100; joint position and velocity under
// the joint impedance controller, joint position under the internal Cartesian impedance
// controller, some candidates finishing) and CartesianMotionPool (pose with the elbow and twist
// under the joint impedance controller, pose under the internal Cartesian one) on the packaged
// Panda, with and without a trace, on candidates of 0, 150 and 300 periods into reused children.
// The same for MotionPool and CartesianMotionPool with an external torque (one JointImpedanceLaw
// per worker; #97), with the rate limiter on, and off with some candidates faulting on a jump; and
// with a stateful law (an integral term, 7 doubles in each checkpoint's law block;
// docs/outcomes.md, "Stateful native laws"), whose state each worker restores and captures.
// And the stop paths, where the reason is written: TorquePool, MotionPool and CartesianMotionPool
// (pose; twist under the internal Cartesian controller) with the filter and rate limiter off, on
// batches where one candidate is rejected at its first period and one after 50; and
// JointImpedancePool, whose only stop is the reflex, with a reflex from period 0 and one from 50.
//
//   alloc <report.json>
//
// C++ allocations are counted by replacing the global operator new; MuJoCo's by its
// mju_user_malloc hook. Exits 1 with the counts if any allocation happens. A defect planted in the
// library (src/test_plants.hpp, pool_allocate: one allocation per candidate in Pool's restore)
// must be counted, on one worker and on four. Writes <report.json>: every line printed (the
// counts, no timings) and the verdict, so two runs produce the same bytes (compare with cmp).
// Every checkpoint batch also writes each candidate's terminal record (docs/outcomes.md, #101),
// and Pool, TorquePool and
// JointImpedancePool also compute the parent's (parent_outcome). Pool's checkpoint batches are
// also ranked and selected (eligible, rank, select) into the caller's buffers. Pool, TorquePool,
// JointImpedancePool, MotionPool and CartesianMotionPool also run with every trace group they have
// and two bodies (docs/outcomes.md, "Selective traces"), with the terminal body block and the
// parent's bodies. Pool's checkpoint batches, TorquePool and JointImpedancePool also run with a
// compiled callback (docs/outcomes.md, "Application termination": a RegionStop that never stops,
// and reads StepView::body every step), whose per-batch clone() on the calling thread is the one
// allocation it makes and is not counted.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <new>
#include <string>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/pool.hpp"
#include "mj_franka/select.hpp"
#include "mj_franka/terminate.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"
#include "mj_franka/trace.hpp"
#include "packaged_scene.hpp"

namespace {
std::atomic<long> news{0}, mallocs{0};
std::atomic<bool> counting{false};
void *count_malloc(size_t n) {
  if (counting) ++mallocs;
  // MuJoCo's own allocator aligns to 64 bytes, and mjModel's buffer layout relies on it.
  return std::aligned_alloc(64, (n + 63) / 64 * 64);
}
void count_free(void *p) { std::free(p); }
}  // namespace

void *operator new(size_t n) {
  if (counting) ++news;
  if (void *p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void *operator new[](size_t n) { return operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }
void operator delete[](void *p, size_t) noexcept { std::free(p); }

namespace sc = mjf_scene;
using namespace mj_franka;

namespace mj_franka::test_plants {
extern int defect;  // src/kernels.cpp, in the MJF_TEST_PLANTS build (src/test_plants.hpp)
constexpr int kPoolAllocate = 7;
}  // namespace mj_franka::test_plants

namespace {
// Print a line and keep it for the report; never counted.
std::vector<std::string> lines;
void say(const char *fmt, ...) {
  const bool was = counting.exchange(false);
  char buf[1024];
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, args);
  va_end(args);
  std::fputs(buf, stdout);
  std::string line(buf);
  while (!line.empty() && line.back() == '\n') line.pop_back();
  lines.push_back(line);
  counting = was;
}
// A callback whose clone() is not counted: the kernel clones once per worker per batch, on the
// calling thread before the batch's loop (docs/outcomes.md), and only the loop must not allocate.
class Uncounted final : public Terminate {
 public:
  explicit Uncounted(std::shared_ptr<const Terminate> inner) : inner_(std::move(inner)) {}
  std::unique_ptr<Terminate> clone() const override {
    const bool was = counting.exchange(false);
    auto copy = std::make_unique<Uncounted>(std::shared_ptr<const Terminate>(inner_->clone()));
    counting = was;
    return copy;
  }
  void begin(std::int64_t id) noexcept override { mine().begin(id); }
  int check(const StepView &v) noexcept override { return mine().check(v); }
  bool every_step() const noexcept override { return inner_->every_step(); }
  std::uint64_t model_id() const noexcept override { return inner_->model_id(); }

 private:
  Terminate &mine() const { return const_cast<Terminate &>(*inner_); }
  std::shared_ptr<const Terminate> inner_;
};
// Never stops: a box no body reaches, checked (with StepView::body) after every physics step.
Uncounted never(const mjModel *m, int body) {
  return Uncounted(std::make_shared<RegionStop>(m, body, std::array<double, 3>{100, 100, 100},
                                                std::array<double, 3>{101, 101, 101}));
}
// examples/downstream/stateful_law.cpp's law: JointImpedanceLaw's gains toward q_d plus an integral
// term, 7 doubles of declared state.
class IntegralLaw final : public TorqueLaw {
 public:
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &o, const double *target, double *tau) noexcept override {
    if (o.period_steps == 0) e_.fill(0.0);
    for (int j = 0; j < 7; ++j) {
      e_[j] += (o.q_d[j] - o.q[j]) * 0.001;
      tau[j] = JointImpedanceLaw::kStiffness[j] * (o.q_d[j] - o.q[j]) -
               JointImpedanceLaw::kDamping[j] * o.dq[j] + 100.0 * e_[j] + target[j];
    }
  }
  int state_size() const override { return 7; }
  void save_state(double *out) const noexcept override { std::copy(e_.begin(), e_.end(), out); }
  void restore_state(const double *in) noexcept override { std::copy(in, in + 7, e_.begin()); }
  std::uint64_t state_id() const override { return 0x1d7e9a1u; }

 private:
  std::array<double, 7> e_{};
};
}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: alloc <report.json>\n");
    return 2;
  }
  mju_user_malloc = count_malloc;
  mju_user_free = count_free;
  mjModel *m = sc::table_scene(MJF_PANDA_XML);
  const PandaModel panda(m, PandaConfig::panda());
  const sc::TableJudge judge{m};
  const size_t A = sc::kSiblings, T = sc::kTicks;
  const int nint = mj_stateSize(m, mjSTATE_INTEGRATION);
  const sc::Parent scene_parents[2] = {sc::parent(panda, false), sc::parent(panda, true)};

  // Two expansions: the free parent's 18 children and the contact parent's 18, which include
  // reflex-terminated presses.
  std::vector<double> pw, pc, q;
  std::vector<int> lens;
  int reflexes = 0;
  for (int p = 0; p < 2; ++p) {
    const Checkpoint &node = scene_parents[p].checkpoint;
    for (size_t a = 0; a < A; ++a) {
      pw.insert(pw.end(), node.world().begin(), node.world().end());
      pc.insert(pc.end(), node.controller().begin(), node.controller().end());
      const std::vector<double> e = sc::edge(scene_parents[p], p == 1, static_cast<int>(a));
      q.insert(q.end(), e.begin(), e.end());
      lens.push_back(static_cast<int>(T));
    }
  }
  const int B = static_cast<int>(lens.size());
  std::vector<double> cw(pw.size()), cc(pc.size());
  std::vector<RolloutResult> res(B);
  Batch b;
  b.size = B;
  b.parent_world = pw.data(), b.parent_world_stride = nint;
  b.parent_controller = pc.data(), b.parent_controller_stride = kStateSize;
  b.targets = q.data(), b.targets_stride = T * 7;
  b.ticks = lens.data();
  b.child_world = cw.data(), b.child_controller = cc.data(), b.rollout_results = res.data();

  int failures = 0;
  {  // control: the counters see both kinds of allocation (a new pool makes mjData and threads)
    news = mallocs = 0;
    counting = true;
    { Pool fresh(panda, 2); }
    counting = false;
    say("control: building a pool: %ld C++ and %ld MuJoCo allocations\n", news.load(),
                mallocs.load());
    if (news == 0 || mallocs == 0) {
      say("FAIL: the allocation counters do not count\n");
      return 1;
    }
  }
  for (int workers : {1, 4}) {
    Pool pool(panda, workers);
    pool.rollout(b, judge);  // warmup
    reflexes = 0;
    for (const auto &r : res) reflexes += r.status == RolloutStatus::kReflex;
    news = mallocs = 0;
    counting = true;
    for (int k = 0; k < 3; ++k) pool.rollout(b, judge);
    counting = false;
    say("pool, %d worker(s): %d edges x 3 batches (%d reflex-terminated): %ld C++ and %ld "
                "MuJoCo allocations\n",
                workers, B, reflexes, news.load(), mallocs.load());
    failures += news != 0 || mallocs != 0;
    // The planted defect: one allocation per candidate in Pool's restore must be counted.
    test_plants::defect = test_plants::kPoolAllocate;
    news = mallocs = 0;
    counting = true;
    pool.rollout(b, judge);
    counting = false;
    test_plants::defect = 0;
    const bool caught = news >= B;
    say("planted: pool_allocate, %d worker(s): %ld C++ allocations in one batch of %d: %s\n",
                workers, news.load(), B, caught ? "caught" : "NOT CAUGHT");
    failures += !caught;
  }

  // Checkpoints: each expansion from its parent checkpoint into reused child checkpoints, then
  // capture_into and restore on one worker.
  {
    std::vector<Checkpoint> parents_cp;
    for (int e = 0; e < 2; ++e) {
      const size_t i = static_cast<size_t>(e) * A;
      parents_cp.push_back(Checkpoint::from_state(
          panda, {pw.data() + i * nint, size_t(nint)}, {pc.data() + i * kStateSize, size_t(kStateSize)},
          {pw.data() + i * nint, 12}));  // any 12 scalars: extra is carried, not read
    }
    const int n = static_cast<int>(A);
    std::vector<Checkpoint> kids(n);
    std::vector<RolloutResult> kres(n);
    std::vector<RolloutOutcome> outs(n);  // every candidate's terminal record (#101)
    std::vector<double> scores(n);
    std::vector<std::int64_t> ids(n);
    for (int i = 0; i < n; ++i) ids[i] = n - i;
    std::unique_ptr<bool[]> ok(new bool[n]);
    std::vector<int> order(n);
    int ranked = 0, best = -1;
    Pool pool(panda, 4);
    // Every group Pool has, following two bodies (#101's selective traces).
    const int followed[] = {mj_name2id(m, mjOBJ_BODY, "link4"), mj_name2id(m, mjOBJ_BODY, "link7")};
    TraceSpec groups;
    for (int g = 0; g < kTraceGroups; ++g)
      if (g != int(TraceGroup::kTau) && g != int(TraceGroup::kDesired)) groups.columns |= 1u << g;
    groups.bodies = followed;
    const TraceLayout layout = pool.trace_layout(groups.columns, 2);
    std::vector<double> rows(size_t(n) * T * layout.row), bodies(size_t(n) * 2 * kBodyValues);
    std::vector<double> parent_bodies(2 * kBodyValues);
    groups.terminal_bodies = bodies.data(), groups.rows = int(T);
    for (bool traced : {false, true}) {
      auto expansions = [&] {
        for (int e = 0; e < 2; ++e)
          pool.rollout(parents_cp[e], q.data() + static_cast<size_t>(e) * A * T * 7, T * 7,
                       lens.data() + e * A, n, kids, kres.data(), judge, true, outs.data(),
                       traced ? rows.data() : nullptr, size_t(T) * layout.row,
                       traced ? &groups : nullptr);
        outs[0] = traced ? pool.parent_outcome(parents_cp[0], groups.bodies, parent_bodies.data())
                         : pool.parent_outcome(parents_cp[0]);  // batch.start's
        // Selection over the last expansion (docs/outcomes.md, "Selection"): into caller buffers.
        for (int i = 0; i < n; ++i) scores[i] = outs[i].O_T_EE[14];
        eligible(kres, {ok.get(), size_t(n)});
        ranked = rank(scores, ids, {ok.get(), size_t(n)}, order);
        best = select(scores, ids, {ok.get(), size_t(n)}, true);
      };
      expansions();  // warmup: shapes the children
      news = mallocs = 0;
      counting = true;
      for (int k = 0; k < 3; ++k) expansions();
      counting = false;
      say("checkpoint pool, 4 workers, %s: 2 expansions of %d x 3, each ranked (%d "
                  "eligible, best %d): %ld C++ and %ld MuJoCo allocations\n",
                  traced ? "every group and 2 bodies" : "no trace", n, ranked, best, news.load(),
                  mallocs.load());
      failures += news != 0 || mallocs != 0;
    }
    {  // with a callback that never stops, every group and two bodies (#101)
      const Uncounted region = never(m, followed[1]);
      auto expansions = [&] {
        for (int e = 0; e < 2; ++e)
          pool.rollout(parents_cp[e], q.data() + static_cast<size_t>(e) * A * T * 7, T * 7,
                       lens.data() + e * A, n, kids, kres.data(), true, outs.data(), rows.data(),
                       size_t(T) * layout.row, &groups, &region, ids);
      };
      expansions();
      news = mallocs = 0;
      counting = true;
      for (int k = 0; k < 3; ++k) expansions();
      counting = false;
      say("checkpoint pool, 4 workers, a never-stopping callback, every group and 2 "
                  "bodies: 2 expansions of %d x 3: %ld C++ and %ld MuJoCo allocations\n",
                  n, news.load(), mallocs.load());
      failures += news != 0 || mallocs != 0;
    }

    mjData *d = mj_makeData(m);
    Controller c(panda);
    Checkpoint snap = parents_cp[1];
    auto edge = [&](int i) {
      parents_cp[i / n].restore(panda, d, c);
      c.run(d, q.data() + static_cast<size_t>(i) * T * 7, lens[i], judge, true, true);
      snap.capture_into(panda, d, c, parents_cp[i / n].extra());
      snap.restore(panda, d, c);
    };
    for (int i = 0; i < B; ++i) edge(i);
    news = mallocs = 0;
    counting = true;
    for (int i = 0; i < B; ++i) edge(i);
    counting = false;
    say("checkpoint capture_into and restore: %d edges: %ld C++ and %ld MuJoCo "
                "allocations\n", B, news.load(), mallocs.load());
    failures += news != 0 || mallocs != 0;
    mj_deleteData(d);
  }

  // A bare controller on the caller's mjData, through the embedding path's tick.
  {
    mjData *d = mj_makeData(m);
    Controller c(panda);
    auto edge = [&](int i) {
      mj_resetData(m, d);
      mj_setState(m, d, pw.data() + static_cast<size_t>(i) * nint, mjSTATE_INTEGRATION);
      mj_forward(m, d);
      c.restore(pc.data() + static_cast<size_t>(i) * kStateSize);
      c.run(d, q.data() + static_cast<size_t>(i) * T * 7, lens[i], judge);
    };
    for (int i = 0; i < B; ++i) edge(i);
    news = mallocs = 0;
    counting = true;
    for (int i = 0; i < B; ++i) edge(i);
    counting = false;
    say("controller: %d edges: %ld C++ and %ld MuJoCo allocations\n", B, news.load(),
                mallocs.load());
    failures += news != 0 || mallocs != 0;
    mj_deleteData(d);
  }
  // The 1 ms kernels on the packaged Panda: from a running parent, n candidates of 0, 150 and 300
  // periods of torques or desired states, into reused children, with and without a trace.
  {
    char err[1000] = "";
    mjModel *pm = mj_loadXML(MJF_PANDA_XML, nullptr, err, sizeof err);
    if (!pm) {
      say("FAIL: %s\n", err);
      return 1;
    }
    const PandaModel pp(pm, PandaConfig::panda());
    mjData *d = mj_makeData(pm);
    mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
    constexpr int n = 12, P = 300, W = 25;
    std::vector<int> periods(n);
    std::vector<double> tau(size_t(n) * P * 7), q_d(tau.size()), dq_d(tau.size(), 0.0);
    std::vector<double> trace(size_t(n) * P * W);
    std::vector<Checkpoint> kids(n);
    std::vector<RolloutResult> kres(n);
    std::vector<RolloutOutcome> outs(n);  // every candidate's terminal record (#101)
    std::vector<double> scores(n);
    std::vector<std::int64_t> ids(n);
    for (int i = 0; i < n; ++i) ids[i] = n - i;
    std::unique_ptr<bool[]> ok(new bool[n]);
    std::vector<int> order(n);
    int ranked = 0, best = -1;
    // Every group a kernel has, following two bodies (#101's selective traces): mode 2 below.
    const int followed[] = {mj_name2id(pm, mjOBJ_BODY, "hand"),
                            mj_name2id(pm, mjOBJ_BODY, "link4")};
    constexpr int kWide = 128;  // at least every kernel's widest row with two bodies
    std::vector<double> wide(size_t(n) * P * kWide), bodies(size_t(n) * 2 * kBodyValues);
    std::vector<double> parent_bodies(2 * kBodyValues);
    const auto every = [&](auto &kernel, bool desired) {
      TraceSpec s;
      for (int g = 0; g < kTraceGroups; ++g)
        if (desired || g != int(TraceGroup::kDesired)) s.columns |= 1u << g;
      s.bodies = followed, s.terminal_bodies = bodies.data(), s.rows = P;
      if (kernel.trace_layout(s.columns, 2).row > kWide) std::abort();
      return s;
    };
    const char *const kTraced[] = {"without trace", "with trace", "every group and 2 bodies",
                                   "every group, 2 bodies and a never-stopping callback"};
    TorqueControl tc(pp);
    tc.start(d);
    const std::array<double, 7> zero{};
    for (int k = 0; k < 50; ++k) tc.step(d, zero.data());
    const Checkpoint torque_parent = tc.capture(d);
    JointImpedance ji(pp);
    mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
    ji.start(d);
    std::array<double, 7> q0;
    for (int j = 0; j < 7; ++j) q0[j] = d->qpos[j];
    for (int k = 0; k < 50; ++k) ji.step(d, q0.data(), zero.data());
    const Checkpoint ji_parent = ji.capture(d);
    for (int i = 0; i < n; ++i) {
      periods[i] = (i % 3) * 150;
      for (int k = 0; k < P; ++k)
        for (int j = 0; j < 7; ++j) {
          const size_t at = (size_t(i) * P + k) * 7 + j;
          tau[at] = 0.2 * std::sin(0.01 * (k + 1) * (i + 1) + j);
          q_d[at] = q0[j] + 0.05 * std::sin(0.005 * k * (i + 1) + j);
        }
    }
    for (int workers : {1, 4}) {
      TorquePool torque(pp, TorqueConfig{}, true, workers);
      JointImpedancePool joint(pp, workers);
      const TraceSpec tspec = every(torque, false), jspec = every(joint, false);
      const Uncounted region = never(pm, followed[0]);
      for (int traced : {0, 1, 2, 3}) {  // 3: every group and 2 bodies, with the callback
        double *t = traced >= 2 ? wide.data() : traced ? trace.data() : nullptr;
        const size_t stride = size_t(P) * (traced >= 2 ? kWide : W);
        const bool all = traced >= 2;
        const Terminate *term = traced == 3 ? &region : nullptr;
        std::vector<Checkpoint> jkids(n);
        auto both = [&] {
          torque.rollout(torque_parent, tau.data(), size_t(P) * 7, periods.data(), n, kids,
                         kres.data(), t, stride, outs.data(), all ? &tspec : nullptr, term, ids);
          joint.rollout(ji_parent, q_d.data(), size_t(P) * 7, dq_d.data(), size_t(P) * 7,
                        periods.data(), n, jkids, kres.data(), t, stride, outs.data(),
                        all ? &jspec : nullptr, term, ids);
          outs[0] = all ? torque.parent_outcome(torque_parent, followed, parent_bodies.data())
                        : torque.parent_outcome(torque_parent);
          outs[1] = all ? joint.parent_outcome(ji_parent, followed, parent_bodies.data())
                        : joint.parent_outcome(ji_parent);
        };
        both();  // warmup: shapes the children
        news = mallocs = 0;
        counting = true;
        for (int k = 0; k < 3; ++k) both();
        counting = false;
        say("TorquePool and JointImpedancePool, %d worker(s), %s: %d candidates x 3 "
                    "batches each: %ld C++ and %ld MuJoCo allocations\n",
                    workers, kTraced[traced], n, news.load(), mallocs.load());
        failures += news != 0 || mallocs != 0;
      }
    }
    // MotionPool: joint position commands q_d (rad) or velocities, from a parent held 50 periods.
    std::vector<double> dq_c(tau.size());
    bool finish[n];
    for (int i = 0; i < n; ++i) {
      finish[i] = i % 4 == 1;
      for (int k = 0; k < P; ++k)
        for (int j = 0; j < 7; ++j)
          dq_c[(size_t(i) * P + k) * 7 + j] = 0.02 * std::sin(0.005 * k * (i + 1) + j);
    }
    const struct {
      const char *name;
      MotionType type;
      InternalController controller;
    } modes[] = {
        {"joint position", MotionType::kJointPosition, InternalController::kJointImpedance},
        {"joint velocity", MotionType::kJointVelocity, InternalController::kJointImpedance},
        {"joint position, internal Cartesian", MotionType::kJointPosition,
         InternalController::kCartesianImpedance}};
    for (const auto &mode : modes) {
      MotionConfig mc;
      mc.type = mode.type;
      mc.controller = mode.controller;
      Motion mo(pp, mc);
      mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
      mo.start(d);
      const double *hold = mode.type == MotionType::kJointPosition ? q0.data() : zero.data();
      for (int k = 0; k < 50; ++k) mo.step(d, hold);
      const Checkpoint motion_parent = mo.capture(d);
      const double *cmd = mode.type == MotionType::kJointPosition ? q_d.data() : dq_c.data();
      for (int workers : {1, 4}) {
        MotionPool pool(pp, mc, workers);
        const TraceSpec spec = every(pool, true);
        for (int traced : {0, 1, 2}) {
          double *t = traced == 2 ? wide.data() : traced ? trace.data() : nullptr;
          const size_t stride = size_t(P) * (traced == 2 ? kWide : W);
          std::vector<Checkpoint> mkids(n);
          auto run = [&] {
            pool.rollout(motion_parent, cmd, size_t(P) * 7, periods.data(), n, mkids, kres.data(),
                         nullptr, 0, finish, t, stride, outs.data(),
                         traced == 2 ? &spec : nullptr);
            if (traced == 2) pool.parent_outcome(motion_parent, followed, parent_bodies.data());
          };
          run();  // warmup: shapes the children
          news = mallocs = 0;
          counting = true;
          for (int k = 0; k < 3; ++k) run();
          counting = false;
          say("MotionPool (%s), %d worker(s), %s: %d candidates x 3 batches: %ld "
                      "C++ and %ld MuJoCo allocations\n",
                      mode.name, workers, kTraced[traced], n, news.load(),
                      mallocs.load());
          failures += news != 0 || mallocs != 0;
        }
      }
    }
    // CartesianMotionPool: poses (the start pose, moved up to 1 cm along y) or twists, from a
    // parent held 50 periods.
    const struct {
      const char *name;
      CartesianType type;
      InternalController controller;
      bool elbow;
    } cmodes[] = {
        {"pose with the elbow", CartesianType::kPose, InternalController::kJointImpedance, true},
        {"twist", CartesianType::kVelocity, InternalController::kJointImpedance, false},
        {"pose, internal Cartesian", CartesianType::kPose,
         InternalController::kCartesianImpedance, false}};
    for (const auto &mode : cmodes) {
      CartesianConfig cc;
      cc.type = mode.type;
      cc.controller = mode.controller;
      CartesianMotion cm(pp, cc);
      mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
      cm.start(d);
      const std::array<double, 16> pose0 = cm.O_T_EE_c();
      const std::array<double, 2> elbow = cm.elbow_c();
      const std::array<double, 6> still{};
      const bool pose = mode.type == CartesianType::kPose;
      for (int k = 0; k < 50; ++k)
        cm.step(d, pose ? pose0.data() : still.data(), mode.elbow ? elbow.data() : nullptr);
      const Checkpoint cart_parent = cm.capture(d);
      const int width = pose ? 16 : 6;
      std::vector<double> cmds(size_t(n) * P * width), elbows(size_t(n) * P * 2);
      for (int i = 0; i < n; ++i)
        for (int k = 0; k < P; ++k) {
          const double u = double(k) / P, a = 0.01 * (i + 1) / n;
          const double y = a * (u - std::sin(2 * M_PI * u) / (2 * M_PI));
          const double vy = a * (1 - std::cos(2 * M_PI * u)) / (P * 0.001);
          double *c = cmds.data() + (size_t(i) * P + k) * width;
          if (pose) {
            std::copy(pose0.begin(), pose0.end(), c);
            c[13] += y;
          } else {
            std::fill(c, c + 6, 0.0);
            c[1] = vy;
          }
          elbows[(size_t(i) * P + k) * 2] = elbow[0];
          elbows[(size_t(i) * P + k) * 2 + 1] = elbow[1];
        }
      for (int workers : {1, 4}) {
        CartesianMotionPool pool(pp, cc, workers);
        const TraceSpec spec = every(pool, true);
        for (int traced : {0, 1, 2}) {
          double *t = traced == 2 ? wide.data() : traced ? trace.data() : nullptr;
          const size_t stride = size_t(P) * (traced == 2 ? kWide : W);
          std::vector<Checkpoint> ckids(n);
          auto run = [&] {
            pool.rollout(cart_parent, cmds.data(), size_t(P) * width,
                         mode.elbow ? elbows.data() : nullptr, size_t(P) * 2, periods.data(), n,
                         ckids, kres.data(), nullptr, 0, finish, t, stride, outs.data(),
                         traced == 2 ? &spec : nullptr);
            if (traced == 2) pool.parent_outcome(cart_parent, followed, parent_bodies.data());
          };
          run();  // warmup: shapes the children
          news = mallocs = 0;
          counting = true;
          for (int k = 0; k < 3; ++k) run();
          counting = false;
          say("CartesianMotionPool (%s), %d worker(s), %s: %d candidates x 3 "
                      "batches: %ld C++ and %ld MuJoCo allocations\n",
                      mode.name, workers, kTraced[traced], n, news.load(),
                      mallocs.load());
          failures += news != 0 || mallocs != 0;
        }
      }
    }
    // With an external torque: joint position commands, or poses with the elbow, and one
    // JointImpedanceLaw per worker holding q0. With the rate limiter and filter off, every fourth
    // candidate's command jumps at period 100 and faults (the fault path).
    std::vector<double> law_targets(size_t(n) * P * 7);
    for (size_t at = 0; at < law_targets.size(); ++at) law_targets[at] = q0[at % 7];
    for (bool faulting : {false, true}) {
      const char *how = faulting ? "faulting" : "limited";
      std::vector<double> jumped = q_d;
      if (faulting)
        for (int i = 3; i < n; i += 4)
          for (int k = 100; k < P; ++k) jumped[(size_t(i) * P + k) * 7 + 3] += 0.1;
      MotionConfig mc;
      mc.external_torque = true;
      mc.limit_rate = !faulting;
      mc.cutoff_frequency = faulting ? 1000.0 : 100.0;
      JointImpedanceLaw parent_law;
      Motion mo(pp, mc, parent_law);
      mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
      mo.start(d);
      for (int k = 0; k < 50; ++k) mo.step(d, q0.data(), q0.data(), MotionFinish::kNone);
      const Checkpoint motion_parent = mo.capture(d);
      for (int workers : {1, 4}) {
        std::vector<JointImpedanceLaw> laws(workers);
        std::vector<TorqueLaw *> ptrs;
        for (auto &l : laws) ptrs.push_back(&l);
        MotionPool pool(pp, mc, ptrs);
        for (bool traced : {false, true}) {
          double *t = traced ? trace.data() : nullptr;
          std::vector<Checkpoint> mkids(n);
          auto run = [&] {
            pool.rollout(motion_parent, jumped.data(), size_t(P) * 7, periods.data(), n, mkids,
                         kres.data(), law_targets.data(), size_t(P) * 7, finish, t, size_t(P) * W,
                         outs.data());
          };
          run();  // warmup: shapes the children
          int faults = 0;
          for (int i = 0; i < n; ++i) faults += kres[i].status == RolloutStatus::kFault;
          news = mallocs = 0;
          counting = true;
          for (int k = 0; k < 3; ++k) run();
          counting = false;
          say("MotionPool (joint position, JointImpedanceLaw, %s), %d worker(s), %s trace: "
                      "%d candidates (%d faulting) x 3 batches: %ld C++ and %ld MuJoCo "
                      "allocations\n",
                      how, workers, traced ? "with" : "without", n, faults, news.load(),
                      mallocs.load());
          failures += news != 0 || mallocs != 0 || (faulting && faults == 0);
        }
      }
      CartesianConfig cc;
      cc.external_torque = true;
      cc.limit_rate = !faulting;
      cc.cutoff_frequency = faulting ? 1000.0 : 100.0;
      JointImpedanceLaw cart_law;
      CartesianMotion cm(pp, cc, cart_law);
      mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
      cm.start(d);
      const std::array<double, 16> pose0 = cm.O_T_EE_c();
      const std::array<double, 2> elbow = cm.elbow_c();
      for (int k = 0; k < 50; ++k) cm.step(d, pose0.data(), elbow.data(), q0.data(), MotionFinish::kNone);
      const Checkpoint cart_parent = cm.capture(d);
      std::vector<double> poses(size_t(n) * P * 16), elbows(size_t(n) * P * 2);
      for (int i = 0; i < n; ++i)
        for (int k = 0; k < P; ++k) {
          const double u = double(k) / P, a = 0.01 * (i + 1) / n;
          double *c = poses.data() + (size_t(i) * P + k) * 16;
          std::copy(pose0.begin(), pose0.end(), c);
          c[13] += a * (u - std::sin(2 * M_PI * u) / (2 * M_PI));
          if (faulting && i % 4 == 3 && k >= 100) c[13] += 0.05;
          elbows[(size_t(i) * P + k) * 2] = elbow[0];
          elbows[(size_t(i) * P + k) * 2 + 1] = elbow[1];
        }
      for (int workers : {1, 4}) {
        std::vector<JointImpedanceLaw> laws(workers);
        std::vector<TorqueLaw *> ptrs;
        for (auto &l : laws) ptrs.push_back(&l);
        CartesianMotionPool pool(pp, cc, ptrs);
        for (bool traced : {false, true}) {
          double *t = traced ? trace.data() : nullptr;
          std::vector<Checkpoint> ckids(n);
          auto run = [&] {
            pool.rollout(cart_parent, poses.data(), size_t(P) * 16, elbows.data(), size_t(P) * 2,
                         periods.data(), n, ckids, kres.data(), law_targets.data(), size_t(P) * 7,
                         finish, t, size_t(P) * W, outs.data());
          };
          run();  // warmup: shapes the children
          int faults = 0;
          for (int i = 0; i < n; ++i) faults += kres[i].status == RolloutStatus::kFault;
          news = mallocs = 0;
          counting = true;
          for (int k = 0; k < 3; ++k) run();
          counting = false;
          say("CartesianMotionPool (pose with the elbow, JointImpedanceLaw, %s), %d "
                      "worker(s), %s trace: %d candidates (%d faulting) x 3 batches: %ld C++ and "
                      "%ld MuJoCo allocations\n",
                      how, workers, traced ? "with" : "without", n, faults, news.load(),
                      mallocs.load());
          failures += news != 0 || mallocs != 0 || (faulting && faults == 0);
        }
      }
    }
    // With a stateful law: IntegralLaw per worker, joint position commands or held poses; every
    // child (and the parent) carries the law's 7 doubles.
    {
      const std::vector<double> zeros(size_t(n) * P * 7, 0.0);
      MotionConfig mc;
      mc.external_torque = true;
      IntegralLaw parent_law;
      Motion mo(pp, mc, parent_law);
      mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
      mo.start(d);
      for (int k = 0; k < 50; ++k) mo.step(d, q0.data(), zeros.data(), MotionFinish::kNone);
      const Checkpoint motion_parent = mo.capture(d);
      CartesianConfig cc;
      cc.external_torque = true;
      IntegralLaw cart_law;
      CartesianMotion cm(pp, cc, cart_law);
      mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
      cm.start(d);
      const std::array<double, 16> pose0 = cm.O_T_EE_c();
      for (int k = 0; k < 50; ++k)
        cm.step(d, pose0.data(), nullptr, zeros.data(), MotionFinish::kNone);
      const Checkpoint cart_parent = cm.capture(d);
      std::vector<double> poses(size_t(n) * P * 16);
      for (size_t at = 0; at < poses.size(); ++at) poses[at] = pose0[at % 16];
      for (bool cartesian : {false, true})
        for (int workers : {1, 4}) {
          std::vector<IntegralLaw> laws(workers);
          std::vector<TorqueLaw *> ptrs;
          for (auto &l : laws) ptrs.push_back(&l);
          std::unique_ptr<MotionPool> mp;
          std::unique_ptr<CartesianMotionPool> cp;
          if (cartesian) cp = std::make_unique<CartesianMotionPool>(pp, cc, ptrs);
          else mp = std::make_unique<MotionPool>(pp, mc, ptrs);
          for (bool traced : {false, true}) {
            double *t = traced ? trace.data() : nullptr;
            std::vector<Checkpoint> kids(n);
            auto run = [&] {
              if (cartesian)
                cp->rollout(cart_parent, poses.data(), size_t(P) * 16, nullptr, 0, periods.data(),
                            n, kids, kres.data(), zeros.data(), size_t(P) * 7, finish, t,
                            size_t(P) * W, outs.data());
              else
                mp->rollout(motion_parent, q_d.data(), size_t(P) * 7, periods.data(), n, kids,
                            kres.data(), zeros.data(), size_t(P) * 7, finish, t, size_t(P) * W,
                            outs.data());
            };
            run();  // warmup: shapes the children
            news = mallocs = 0;
            counting = true;
            for (int k = 0; k < 3; ++k) run();
            counting = false;
            bool blocks = true;
            for (const Checkpoint &c : kids) blocks = blocks && c.law_size() == 7;
            say("%s (IntegralLaw, stateful), %d worker(s), %s trace: %d candidates x 3 "
                        "batches: %ld C++ and %ld MuJoCo allocations%s\n",
                        cartesian ? "CartesianMotionPool (pose)" : "MotionPool (joint position)",
                        workers, traced ? "with" : "without", n, news.load(), mallocs.load(),
                        blocks ? "" : "; FAIL: a child without the law block");
            failures += news != 0 || mallocs != 0 || !blocks;
          }
        }
    }
    // The stop paths, where a worker writes the reason. The fault path: with the filter and rate
    // limiter off, a batch of four candidates of P periods, two of which fault: one rejected at
    // its first period, one after 50 periods (a jump in the command). TorquePool: a 5 N m step on
    // joint 4 (the robot's torque rate check); MotionPool: a 0.01 rad step on joint 4;
    // CartesianMotionPool: a 5 mm step down (pose, joint impedance controller) or a 0.2 m/s step
    // down (twist, internal Cartesian controller). JointImpedancePool instead reflexes after its
    // jumps (at periods 0 and 20). The other two hold the parent's command, one of them for half the horizon. The stops
    // are checked to happen where declared.
    {
      constexpr int nf = 4;
      const int fperiods[nf] = {P, P, P, P / 2};
      const int jump_at[nf] = {-1, 0, 50, -1};  // the period of each candidate's jump, or none
      // JointImpedancePool's: its reflex comes some 250 periods after its jump.
      const int reflex_at[nf] = {-1, 0, 20, -1};
      // A fault ends at the jump's period; the reflex (JointImpedancePool) some periods after it.
      const auto faulted = [&](const char *what, RolloutStatus end) {
        const int *at = end == RolloutStatus::kFault ? jump_at : reflex_at;
        bool ok = true;
        for (int i = 0; i < nf; ++i) {
          const bool f = at[i] >= 0;
          ok = ok && (f ? kres[i].status == end &&
                              (end == RolloutStatus::kFault ? kres[i].periods == at[i] + 1
                                                            : kres[i].periods > at[i])
                        : kres[i].status == RolloutStatus::kComplete &&
                              kres[i].periods == fperiods[i]);
        }
        if (!ok) {
          say("FAIL: %s: the declared stops did not happen:", what);
          for (int i = 0; i < nf; ++i)
            say(" %s at %d", to_string(kres[i].status), kres[i].periods);
          say("\n");
        }
        failures += !ok;
      };
      const auto measure = [&](const char *what, int workers, bool traced, auto &&run,
                               RolloutStatus end = RolloutStatus::kFault) {
        run();  // warmup: shapes the children
        faulted(what, end);
        news = mallocs = 0;
        counting = true;
        for (int k = 0; k < 3; ++k) run();
        counting = false;
        say("%s, %s, %d worker(s), %s trace: %d candidates x 3 batches: %ld C++ and "
                    "%ld MuJoCo allocations\n",
                    what, end == RolloutStatus::kFault ? "faults" : "reflexes", workers,
                    traced ? "with" : "without", nf, news.load(), mallocs.load());
        failures += news != 0 || mallocs != 0;
      };
      // TorquePool.
      TorqueConfig raw;
      raw.limit_rate = false, raw.cutoff_frequency = 1000.0;
      {
        TorqueControl c(pp, raw, true);
        mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
        c.start(d);
        for (int k = 0; k < 50; ++k) c.step(d, zero.data());
        const Checkpoint parent = c.capture(d);
        std::vector<double> cmd(size_t(nf) * P * 7, 0.0);
        for (int i = 0; i < nf; ++i)
          for (int k = std::max(jump_at[i], 0); jump_at[i] >= 0 && k < P; ++k)
            cmd[(size_t(i) * P + k) * 7 + 3] = 5.0;
        for (int workers : {1, 4}) {
          TorquePool pool(pp, raw, true, workers);
          for (bool traced : {false, true}) {
            std::vector<Checkpoint> fk(nf);
            measure("TorquePool", workers, traced, [&] {
              pool.rollout(parent, cmd.data(), size_t(P) * 7, fperiods, nf, fk, kres.data(),
                           traced ? trace.data() : nullptr, size_t(P) * W, outs.data());
            });
          }
        }
      }
      // JointImpedancePool, whose only stop in a batch is the reflex (the same reason path): a
      // 1.5 rad step on joint 2's q_d, at period 0 or 20.
      {
        JointImpedance c(pp);
        mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
        c.start(d);
        for (int k = 0; k < 50; ++k) c.step(d, q0.data(), zero.data());
        const Checkpoint parent = c.capture(d);
        std::vector<double> qd(size_t(nf) * P * 7), dqd(qd.size(), 0.0);
        for (int i = 0; i < nf; ++i)
          for (int k = 0; k < P; ++k)
            for (int j = 0; j < 7; ++j)
              qd[(size_t(i) * P + k) * 7 + j] =
                  q0[j] + (j == 1 && reflex_at[i] >= 0 && k >= reflex_at[i] ? 1.5 : 0.0);
        for (int workers : {1, 4}) {
          JointImpedancePool pool(pp, workers);
          for (bool traced : {false, true}) {
            std::vector<Checkpoint> fk(nf);
            measure(
                "JointImpedancePool", workers, traced,
                [&] {
                  pool.rollout(parent, qd.data(), size_t(P) * 7, dqd.data(), size_t(P) * 7,
                               fperiods, nf, fk, kres.data(), traced ? trace.data() : nullptr,
                               size_t(P) * W, outs.data());
                },
                RolloutStatus::kReflex);
          }
        }
      }
      // MotionPool: joint positions.
      {
        MotionConfig mc;
        mc.limit_rate = false, mc.cutoff_frequency = 1000.0;
        Motion mo(pp, mc);
        mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
        mo.start(d);
        for (int k = 0; k < 50; ++k) mo.step(d, q0.data());
        const Checkpoint parent = mo.capture(d);
        std::vector<double> cmd(size_t(nf) * P * 7);
        for (int i = 0; i < nf; ++i)
          for (int k = 0; k < P; ++k)
            for (int j = 0; j < 7; ++j)
              cmd[(size_t(i) * P + k) * 7 + j] =
                  q0[j] + (j == 3 && jump_at[i] >= 0 && k >= jump_at[i] ? 0.01 : 0.0);
        for (int workers : {1, 4}) {
          MotionPool pool(pp, mc, workers);
          for (bool traced : {false, true}) {
            std::vector<Checkpoint> fk(nf);
            measure("MotionPool (joint position)", workers, traced, [&] {
              pool.rollout(parent, cmd.data(), size_t(P) * 7, fperiods, nf, fk, kres.data(),
                           nullptr, 0, nullptr, traced ? trace.data() : nullptr, size_t(P) * W,
                           outs.data());
            });
          }
        }
      }
      // CartesianMotionPool: a pose (joint impedance controller), a twist (internal Cartesian).
      for (const bool pose : {true, false}) {
        CartesianConfig cc;
        cc.type = pose ? CartesianType::kPose : CartesianType::kVelocity;
        if (!pose) cc.controller = InternalController::kCartesianImpedance;
        cc.limit_rate = false, cc.cutoff_frequency = 1000.0;
        CartesianMotion cm(pp, cc);
        mj_resetDataKeyframe(pm, d, mj_name2id(pm, mjOBJ_KEY, "home"));
        cm.start(d);
        const std::array<double, 16> pose0 = cm.O_T_EE_c();
        const std::array<double, 6> still{};
        for (int k = 0; k < 50; ++k) cm.step(d, pose ? pose0.data() : still.data());
        const Checkpoint parent = cm.capture(d);
        const int width = pose ? 16 : 6;
        std::vector<double> cmd(size_t(nf) * P * width, 0.0);
        for (int i = 0; i < nf; ++i)
          for (int k = 0; k < P; ++k) {
            double *c = cmd.data() + (size_t(i) * P + k) * width;
            const bool jumped = jump_at[i] >= 0 && k >= jump_at[i];
            if (pose) {
              std::copy(pose0.begin(), pose0.end(), c);
              if (jumped) c[14] -= 0.005;
            } else if (jumped) {
              c[2] = -0.2;
            }
          }
        const char *what = pose ? "CartesianMotionPool (pose)"
                                : "CartesianMotionPool (twist, internal Cartesian)";
        for (int workers : {1, 4}) {
          CartesianMotionPool pool(pp, cc, workers);
          for (bool traced : {false, true}) {
            std::vector<Checkpoint> fk(nf);
            measure(what, workers, traced, [&] {
              pool.rollout(parent, cmd.data(), size_t(P) * width, nullptr, 0, fperiods, nf, fk,
                           kres.data(), nullptr, 0, nullptr, traced ? trace.data() : nullptr,
                           size_t(P) * W, outs.data());
            });
          }
        }
      }
    }
    mj_deleteData(d);
    mj_deleteModel(pm);
  }
  if (reflexes == 0) {
    say("FAIL: no reflex-terminated edge was covered\n");
    ++failures;
  }
  say(failures ? "FAIL\n" : "PASS\n");
  {  // the report: every line printed, then the verdict; atomically replaced
    const std::string tmp = std::string(argv[1]) + ".part";
    {
      std::ofstream f(tmp, std::ios::binary);
      f << "{\n  \"lines\": [\n";
      for (size_t i = 0; i < lines.size(); ++i) {
        std::string e;
        for (char c : lines[i]) {
          if (c == '"' || c == '\\') e += '\\';
          e += c;
        }
        f << "    \"" << e << "\"" << (i + 1 < lines.size() ? ",\n" : "\n");
      }
      f << "  ],\n  \"pass\": " << (failures ? "false" : "true") << "\n}\n";
      if (!f) {
        std::fprintf(stderr, "FAIL: cannot write %s\n", tmp.c_str());
        return 1;
      }
    }
    std::filesystem::rename(tmp, argv[1]);
  }
  mj_deleteModel(m);
  return failures ? 1 : 0;
}
