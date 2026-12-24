// TorquePool, JointImpedancePool, MotionPool and CartesianMotionPool in C++ (docs/rollout.md,
// "Every command mode", #100), on the Panda and the FR3, with defects planted in a test build of
// the library:
//
//   batch_kernels <artifact.json>
//
// Built against mj_franka_planted, the library compiled with MJF_TEST_PLANTS, whose kernels can
// damage a worker's restore of the parent (src/kernels.cpp, test_plants::defect). Each arm stands
// at its home keyframe above a table 1 cm below the hand's end effector frame; the parent is the
// standalone control driven until the hand meets the table, then held 100 periods (MotionPool's:
// at least 100, until the hand is on the table; its first command is the measured joints, as
// libfranka 0.21.3 takes a position motion's first command as its reference; CartesianMotionPool's
// lowers the end effector at up to 0.01 m/s, smoothly). Candidates are 600 periods: press (0.001
// rad deeper on joint 2), lift (0.1 rad up on joint 2) and free (0.2 rad along joint 1), as
// torques recorded from libfranka's joint impedance example's gains on the standalone
// TorqueControl, as q_d and dq_d, or as a joint position motion's commands (MotionPool
// under the internal joint impedance controller, and under the internal Cartesian impedance
// controller, each with libfranka's filter and rate limiter), or as poses for CartesianMotionPool
// under the same two controllers (press 1 mm down, lift 3 cm up over 400 periods, free 5 cm along
// y, each with continuous acceleration), as those poses' twists, with the held elbow under the
// internal joint impedance controller and without it under the internal Cartesian one, and as
// those poses with an elbow that moves (q3 0.03 rad over the horizon) under the internal joint
// impedance controller, and joint position motions and poses with an external torque (#97):
// JointImpedanceLaw, one per worker, its targets a feedforward torque per candidate. A motion's
// period carries no load, so the standalone motion's load columns are a replay from home of every
// period's desired state (or published torque, under the internal Cartesian controller or with an
// external torque) through JointImpedance (or the torque plant), as tests/test_batch_kernels.py's
// oracle; every column is compared.
//
//   defect none   every candidate of a 4-worker batch with trace equals the standalone control,
//                 bitwise (trace rows, status, periods, steps, stop_step, child); 1, 4 and 16
//                 workers are bitwise the same; A, B, A (press, lift, press) on one worker equals
//                 the standalone A; press split at period 150 and continued from its child, on
//                 one worker, equals the uninterrupted run (MotionPool: rise, joint 2 up 0.1 rad
//                 over 300 periods, still moving at 150; CartesianMotionPool: lift)
//   planted       a restore that skips the controller block, the control block (all but its
//                 status) or the worker's mjData warm start must fail the A, B, A check; a restore
//                 that zeroes the control's history (TorquePool: the last published torque, the
//                 filter's, limiter's and rate check's reference; JointImpedancePool: the reflex
//                 controller's history, reset to the parent's joints; MotionPool: the previous
//                 desired velocity and acceleration; CartesianMotionPool: the previous desired
//                 twist and its rate) must fail the split check.
//                 The planted checks run on one worker, so that a defect's leftovers follow the
//                 batch order and the artifact repeats
//   laws          with an external torque: 16 candidates on 4 workers, each worker's law one that
//                 faults when called from a second thread, equal the standalone motion; with the
//                 planted kShareLaw (every worker's motion on law 0) the check fails. A gate holds
//                 each pool thread at its first law call until all 4 have made one, so every
//                 worker runs a candidate in both runs, and either run fails if they do not; a law
//                 that declares no state but keeps some fails A, B, A (the declaration is
//                 trusted, not verified)
//   D4            per arm, for both kernels: a law declaring state (12) or leaving it undeclared
//                 (-1) is refused at construction, before any worker, naming its position and
//                 #101; laws declaring 0 are accepted, and both native laws declare 0; a law given
//                 twice, a null law, no laws, laws without external_torque and external_torque
//                 without laws are refused
//
// Writes <artifact.json>: per arm, kernel and defect, which checks hold, and digests of the clean
// children; no timings, so two runs produce the same bytes (compare with cmp). Exits 1 if any
// expectation fails.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"

namespace mj_franka::test_plants {
extern int defect;  // src/kernels.cpp, in the MJF_TEST_PLANTS build
constexpr int kShareLaw = 5;  // read at a kernel's construction: every worker's motion on law 0
}

using namespace mj_franka;

namespace {

constexpr int T = 600, W = kImpedanceTraceWidth;
constexpr int kDefects = 5;
const char *kDefectNames[kDefects] = {"none", "skip_controller_block", "skip_control_block",
                                      "skip_warmstart", "zero_history"};

std::string hex(std::uint64_t v) {
  char s[17];
  std::snprintf(s, sizeof s, "%016" PRIx64, v);
  return s;
}
std::uint64_t fnv(const std::vector<Checkpoint> &cs) {
  std::uint64_t h = 1469598103934665603ull;
  for (const Checkpoint &c : cs)
    for (double x : c.data()) {
      const auto *b = reinterpret_cast<const unsigned char *>(&x);
      for (size_t i = 0; i < sizeof x; ++i) h = (h ^ b[i]) * 1099511628211ull;
    }
  return h;
}

// The packaged arm with a table whose top is 1 cm below the hand's end effector frame at home.
struct Scene {
  mjModel *m = nullptr;
  PandaModel *panda = nullptr;
  Scene(const char *xml, const PandaConfig &cfg) {
    char err[1000] = "";
    mjSpec *spec = mj_parseXML(xml, nullptr, err, sizeof err);
    if (!spec) throw std::runtime_error(err);
    mjModel *bare = mj_compile(spec, nullptr);
    mjData *d = mj_makeData(bare);
    mj_resetDataKeyframe(bare, d, mj_name2id(bare, mjOBJ_KEY, "home"));
    std::array<double, 7> q;
    for (int j = 0; j < 7; ++j) q[j] = d->qpos[j];
    std::array<double, 16> ee;
    {
      const PandaModel p(bare, cfg);
      ee = CartesianImpedance(p).forward(q);
    }
    mj_deleteData(d);
    mj_deleteModel(bare);
    const double top = ee[14] - 0.01;
    mjsGeom *g = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
    g->type = mjGEOM_BOX;
    g->size[0] = g->size[1] = 0.2, g->size[2] = top / 2;
    g->pos[0] = ee[12], g->pos[1] = ee[13], g->pos[2] = top / 2;
    g->solref[0] = 0.05, g->solref[1] = 1.0;
    mjs_setName(g->element, "table");
    m = mj_compile(spec, nullptr);
    mj_deleteSpec(spec);
    if (!m) throw std::runtime_error("cannot compile the scene");
    panda = new PandaModel(m, cfg);
  }
  ~Scene() {
    delete panda;
    mj_deleteModel(m);
  }
  bool on_table(const mjData *d) const {
    const int table = mj_name2id(m, mjOBJ_GEOM, "table");
    for (int c = 0; c < d->ncon; ++c)
      if (d->contact[c].geom[0] == table || d->contact[c].geom[1] == table) return true;
    return false;
  }
};

constexpr std::array<double, 7> kK{600, 600, 600, 600, 250, 150, 50}, kD{50, 50, 50, 20, 20, 20, 10};

// The joint targets of a candidate from the parent's held target.
std::vector<double> targets(const std::array<double, 7> &qt, const std::string &kind) {
  std::vector<double> q(T * 7);
  for (int k = 0; k < T; ++k) {
    const double r = std::min(1.0, k / 100.0);
    for (int j = 0; j < 7; ++j) q[7 * k + j] = qt[j];
    if (kind == "press") q[7 * k + 1] += 0.001 * r;
    if (kind == "lift") q[7 * k + 1] -= 0.1 * r;
    if (kind == "free") q[7 * k + 0] += 0.2 * (1 - std::cos(M_PI * k / T)) / 2;
    if (kind == "rise") q[7 * k + 1] -= 0.1 * (1 - std::cos(M_PI * std::min(1.0, k / 300.0))) / 2;
  }
  return q;
}

std::array<double, 7> pd(const TorqueControl &c, const mjData *d, const double *qt) {
  const std::array<double, 7> cor = c.coriolis(d);
  std::array<double, 7> tau;
  for (int j = 0; j < 7; ++j) tau[j] = kK[j] * (qt[j] - d->qpos[j]) - kD[j] * d->qvel[j] + cor[j];
  return tau;
}

// Laws for the D4 and ownership checks (docs/rollout.md, "stateful laws"). Each torque is zero
// unless it says otherwise.
struct TestLaw : TorqueLaw {
  int width, state;
  TestLaw(int width, int state) : width(width), state(state) {}
  int target_width() const override { return width; }
  void torque(const TorqueObservation &, const double *, double *tau) noexcept override {
    std::fill(tau, tau + 7, 0.0);
  }
  int state_size() const override { return state; }
};
// A law that leaves its state undeclared: TorqueLaw's default state_size, -1.
struct UndeclaredLaw final : TorqueLaw {
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &, const double *, double *tau) noexcept override {
    std::fill(tau, tau + 7, 0.0);
  }
};
// JointImpedanceLaw's torque, from the one thread that called it first: called from another
// thread (two workers sharing it), its torque is NaN, which faults the motion. Declares no state:
// its owner changes no torque of an unshared law.
// While armed (need > 0), the gate holds each thread at its first OwnerLaw call until need
// distinct threads have made one, so that every one of a pool's need threads takes a candidate
// whatever the schedule. A thread still waiting after 30 s sets timed_out and goes on; the check
// then fails.
struct Gate {
  std::mutex m;
  std::vector<std::thread::id> seen;
  int need = 0;
  std::atomic<bool> timed_out{false};
  void arm(int n) {
    seen.clear();
    timed_out = false;
    need = n;
  }
  int arrived() {
    std::lock_guard<std::mutex> hold(m);
    return int(seen.size());
  }
  void enter() {
    if (need == 0) return;
    const std::thread::id me = std::this_thread::get_id();
    {
      std::lock_guard<std::mutex> hold(m);
      if (std::find(seen.begin(), seen.end(), me) != seen.end()) return;
      seen.push_back(me);
    }
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (arrived() < need) {
      if (std::chrono::steady_clock::now() > until) {
        timed_out = true;
        return;
      }
      std::this_thread::yield();
    }
  }
} gate;
struct OwnerLaw final : TorqueLaw {
  JointImpedanceLaw law;
  std::atomic<std::thread::id> owner{};
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &o, const double *target, double *tau) noexcept override {
    gate.enter();
    std::thread::id none{};
    const std::thread::id me = std::this_thread::get_id();
    owner.compare_exchange_strong(none, me);
    law.torque(o, target, tau);
    if (owner.load() != me) std::fill(tau, tau + 7, std::numeric_limits<double>::quiet_NaN());
  }
  void rest_target(const TorqueObservation &o, const double *last, double *out) noexcept override {
    law.rest_target(o, last, out);
  }
  int state_size() const override { return 0; }
};
// JointImpedanceLaw's torque plus 1e-4 N m on joint 1 per call so far: state it keeps but
// declares as none (0). A batch trusts the declaration; the A, B, A check exposes this one.
struct HiddenStateLaw final : TorqueLaw {
  JointImpedanceLaw law;
  long calls = 0;
  int target_width() const override { return 7; }
  void torque(const TorqueObservation &o, const double *target, double *tau) noexcept override {
    law.torque(o, target, tau);
    tau[0] += 1e-4 * double(calls++);
  }
  void rest_target(const TorqueObservation &o, const double *last, double *out) noexcept override {
    law.rest_target(o, last, out);
  }
  int state_size() const override { return 0; }
};

// JointImpedanceLaw's targets for a candidate: a feedforward torque (N m) on one joint, reached
// smoothly over 300 periods, different per candidate.
void feedforward(double *out, const std::string &what) {
  const int j = what == "press" ? 1 : what == "lift" ? 3 : what == "free" ? 0 : 5;
  const double a = what == "press" ? 0.2 : what == "lift" ? 0.3 : what == "free" ? 0.5 : 0.1;
  std::fill(out, out + 7 * T, 0.0);
  for (int t = 0; t < T; ++t) {
    const double u = std::min(1.0, t / 300.0);
    out[7 * t + j] = a * (u - std::sin(2 * M_PI * u) / (2 * M_PI));
  }
}

// Whether f throws std::invalid_argument with every needle in its message.
template <class F>
bool refused(F &&f, std::initializer_list<const char *> needles) {
  try {
    f();
  } catch (const std::invalid_argument &e) {
    const std::string m = e.what();
    for (const char *n : needles)
      if (m.find(n) == std::string::npos) return false;
    return true;
  } catch (...) {
    return false;
  }
  return false;
}

// One kernel, uniformly: its parent, its candidates' commands, its batch and its standalone run.
struct Kernel {
  std::string name;
  std::function<void(int workers)> make;  // (re)build the pool
  std::function<void(const std::vector<std::vector<double>> &, const std::vector<int> &,
                     std::vector<Checkpoint> &, std::vector<RolloutResult> &,
                     std::vector<double> &)>
      batch;  // commands per candidate, periods, outputs
  std::function<void(const std::vector<double> &, std::vector<double> &, RolloutResult &,
                     Checkpoint &)>
      standalone;
  std::function<std::vector<double>(const std::string &)> commands;
  // The kernels with laws: (re)build the pool on these laws, one per worker (the caller's).
  std::function<void(const std::vector<TorqueLaw *> &)> make_on;
  Checkpoint parent;
  int cols = W;  // the trace columns its standalone run gives
  // The motion pools: the parent is held until the hand is on the table (at least 100 periods), so
  // that the solver's warm start matters at the candidates' first period; and the split runs rise
  // (MotionPool: joint 2 up 0.1 rad, smoothly over 300 periods; CartesianMotionPool: lift), whose
  // desired velocity is not zero at period 150 (press's is, exactly, by then).
  bool motion = false;
};

// A motion's period, as the load replay needs it: its desired state, published torque, and
// whether it ran its physics step.
struct Entry {
  std::array<double, 7> q_d, dq_d, tau;
  bool stepped;
};

// The reflex's load at each physics step of a motion's periods (history then more), replayed
// from home through the control a motion runs on: JointImpedance under the internal joint
// impedance controller, else the torque plant (TorqueControl, filter, limiter and rate check off)
// on the published torques, as tests/test_batch_kernels.py's oracle. Zero for a period without a
// physics step. Returns more's loads.
std::vector<std::array<double, 13>> replay_loads(const PandaModel &panda, mjData *d, bool cartesian,
                                                 const std::vector<Entry> &history,
                                                 const std::vector<Entry> &more) {
  const mjModel *m = panda.model();
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  TorqueConfig raw;
  raw.limit_rate = false, raw.cutoff_frequency = 1000.0;
  TorqueControl tc(panda, raw, false);
  JointImpedance ji(panda);
  if (cartesian) tc.start(d);
  else ji.start(d);
  std::vector<std::array<double, 13>> out;
  for (const std::vector<Entry> *v : {&history, &more})
    for (const Entry &e : *v) {
      std::array<double, 13> load{};
      if (e.stepped)
        load = cartesian ? tc.step(d, e.tau.data()).load
                         : ji.step(d, e.q_d.data(), e.dq_d.data()).load;
      if (v == &more) out.push_back(load);
    }
  return out;
}

struct Run {
  std::vector<Checkpoint> children;
  std::vector<RolloutResult> results;
  std::vector<double> trace;
};

// A standalone control's status as the contract's (docs/rollout.md): these controls end only so.
RolloutStatus status_of(MotionStatus s) {
  return s == MotionStatus::kRunning    ? RolloutStatus::kComplete
         : s == MotionStatus::kReflex   ? RolloutStatus::kReflex
         : s == MotionStatus::kFinished ? RolloutStatus::kFinished
                                        : RolloutStatus::kFault;
}

bool same(const RolloutResult &a, const RolloutResult &b) {
  return a.status == b.status && a.reason == b.reason && a.periods == b.periods &&
         a.steps == b.steps && a.stop_step == b.stop_step;
}
// The first cols columns of rows trace rows.
bool same_rows(const double *a, const double *b, int rows, int cols = W) {
  for (int i = 0; i < rows * W; ++i)
    if (i % W < cols && !(a[i] == b[i] || (std::isnan(a[i]) && std::isnan(b[i])))) return false;
  return true;
}

Run batch(Kernel &k, const std::vector<std::vector<double>> &cmds, std::vector<int> periods = {}) {
  if (periods.empty()) periods.assign(cmds.size(), T);
  Run r;
  r.children.resize(cmds.size());
  r.results.resize(cmds.size());
  r.trace.assign(cmds.size() * T * W, std::numeric_limits<double>::quiet_NaN());
  k.batch(cmds, periods, r.children, r.results, r.trace);
  return r;
}

bool equals_standalone(Kernel &k, const Run &r, int i, const std::vector<double> &cmd) {
  std::vector<double> rows(T * W, std::numeric_limits<double>::quiet_NaN());
  RolloutResult res;
  Checkpoint child;
  k.standalone(cmd, rows, res, child);
  return same(res, r.results[i]) && r.children[i] == child &&
         same_rows(rows.data(), r.trace.data() + size_t(i) * T * W, T, k.cols);
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: batch_kernels <artifact.json>\n");
    return 2;
  }
  const std::string artifact = argv[1];
  int failures = 0;
  std::ostringstream json;
  json << "{\n";
  const struct {
    const char *name, *xml;
    PandaConfig cfg;
  } robots[] = {{"panda", MJF_PANDA_XML, PandaConfig::panda()},
                {"fr3", MJF_FR3_XML, PandaConfig::fr3()}};
  for (const auto &robot : robots) {
    Scene sc(robot.xml, robot.cfg);
    const PandaModel &panda = *sc.panda;
    const mjModel *m = sc.m;
    json << "  \"" << robot.name << "\": {\n";
    for (int kind = 0; kind < 11; ++kind) {
      Kernel k;
      // Kinds 7 and 8: the pool's laws, declared before the pools so that they outlive them.
      std::vector<std::unique_ptr<TorqueLaw>> laws;
      std::vector<TorqueLaw *> law_ptrs;
      std::unique_ptr<TorquePool> tp;
      std::unique_ptr<JointImpedancePool> jp;
      std::unique_ptr<MotionPool> mp;
      std::vector<Entry> history;  // a motion parent's periods from home, for the load replay
      std::unique_ptr<CartesianMotionPool> cp;
      std::array<double, 7> qt{};
      const auto row = [&](double *out, double time, const std::array<double, 7> &q,
                           const std::array<double, 13> &load, const mjData *d,
                           const CartesianImpedance &ee) {
        out[0] = time;
        std::copy(q.begin(), q.end(), out + 1);
        const std::array<double, 16> X = ee.forward(q);
        std::copy(X.begin() + 12, X.begin() + 15, out + 8);
        bool contact = false;
        const int link1 = mj_name2id(m, mjOBJ_BODY, "link1");
        for (int c = 0; c < d->ncon && !contact; ++c)
          for (int g : d->contact[c].geom) {
            int b = m->geom_bodyid[g];
            while (b > 0 && b != link1) b = m->body_parentid[b];
            contact = contact || b == link1;
          }
        out[11] = contact ? 1.0 : 0.0;
        std::copy(load.begin(), load.end(), out + 12);
      };
      const CartesianImpedance ee(panda);
      mjData *d = mj_makeData(m);
      // The contact parent: joint 2 forward until the hand meets the table, then held.
      const auto lead = [&](auto &&start, auto &&step, auto &&running) {
        mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
        mj_forward(m, d);
        start(d);
        for (int j = 0; j < 7; ++j) qt[j] = d->qpos[j];
        int held = -1;
        for (int t = 0; t < 4000; ++t) {
          if (held < 0 && sc.on_table(d)) held = t;
          if (held < 0) qt[1] += 0.00002;
          else if (t - held >= 100 && (!k.motion || sc.on_table(d))) break;
          step(d, qt.data());
        }
        if (!running()) throw std::runtime_error("the parent's control stopped");
      };
      if (kind == 0) {
        k.name = "TorquePool";
        TorqueControl ctl(panda);
        lead([&](mjData *d) { ctl.start(d); },
             [&](mjData *d, const double *q) { ctl.step(d, pd(ctl, d, q).data()); },
             [&] { return ctl.status() == MotionStatus::kRunning; });
        k.parent = ctl.capture(d);
        k.make = [&](int w) { tp = std::make_unique<TorquePool>(panda, TorqueConfig{}, true, w); };
        k.batch = [&](const auto &cmds, const auto &periods, auto &children, auto &results,
                      auto &trace) {
          std::vector<double> flat;
          for (const auto &c : cmds) flat.insert(flat.end(), c.begin(), c.end());
          tp->rollout(k.parent, flat.data(), T * 7, periods.data(), int(cmds.size()), children,
                      results.data(), trace.data(), T * W);
        };
        k.standalone = [&](const std::vector<double> &cmd, std::vector<double> &rows,
                           RolloutResult &res, Checkpoint &child) {
          mjData *e = mj_makeData(m);
          TorqueControl c(panda);
          c.restore(e, k.parent);
          int n = 0;
          for (; n < T && c.status() == MotionStatus::kRunning; ++n) {
            const TorqueStep &s = c.step(e, cmd.data() + 7 * n);
            row(rows.data() + n * W, s.time, s.q, s.load, e, ee);
          }
          res = RolloutResult{status_of(c.status()), 0, n, n,
                              c.status() == MotionStatus::kRunning ? 0 : 1};
          child = c.capture(e);
          mj_deleteData(e);
        };
        k.commands = [&](const std::string &what) {
          const std::vector<double> q = targets(qt, what);
          std::vector<double> out(T * 7);
          mjData *e = mj_makeData(m);
          TorqueControl c(panda);
          c.restore(e, k.parent);
          for (int t = 0; t < T; ++t) {
            const std::array<double, 7> tau = pd(c, e, q.data() + 7 * t);
            std::copy(tau.begin(), tau.end(), out.begin() + 7 * t);
            if (c.status() == MotionStatus::kRunning) c.step(e, tau.data());
          }
          mj_deleteData(e);
          return out;
        };
      } else if (kind >= 9) {
        // With an external torque (#97): libfranka's joint impedance example law
        // (JointImpedanceLaw), one per worker, under a joint position motion (kind 9) or a
        // Cartesian pose motion (kind 10), with libfranka's defaults. The leads are kind 2's and
        // kind 4's, with zero law targets; a candidate's commands are kind 2's or 4's, then its
        // law targets (T x 7 feedforward torques, different per candidate).
        const bool pose = kind == 10;
        k.name = pose ? "CartesianMotionPool (JointImpedanceLaw)" : "MotionPool (JointImpedanceLaw)";
        k.motion = true;
        MotionConfig mc;
        mc.external_torque = true;
        CartesianConfig cc;
        cc.external_torque = true;
        const int cw = pose ? 16 : 7;  // a command's width
        const std::array<double, 7> zero{};
        JointImpedanceLaw lead_law;
        std::array<double, 16> P{};
        if (pose) {
          CartesianMotion ctl(panda, cc, lead_law);
          mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
          mj_forward(m, d);
          ctl.start(d);
          P = ctl.O_T_EE_c();
          int held = -1;
          for (int t = 0; t < 4000; ++t) {
            if (held < 0 && sc.on_table(d)) held = t;
            const double v =
                held < 0 ? 0.01 * (1 - std::cos(M_PI * std::min(1.0, t / 300.0))) / 2
                         : 0.01 * (1 + std::cos(M_PI * std::min(1.0, (t - held) / 100.0))) / 2;
            if (held >= 0 && t - held >= 100 && sc.on_table(d)) break;
            P[14] -= v * 0.001;
            const double t0 = d->time;
            const CartesianPeriod &s =
                ctl.step(d, P.data(), nullptr, zero.data(), MotionFinish::kNone);
            history.push_back({s.q_d, s.dq_d, s.tau_published, d->time != t0});
          }
          if (ctl.status() != MotionStatus::kRunning)
            throw std::runtime_error("the parent's control stopped");
          k.parent = ctl.capture(d);
        } else {
          Motion ctl(panda, mc, lead_law);
          bool first = true;
          std::array<double, 7> cmd;
          lead([&](mjData *d) { ctl.start(d); },
               [&](mjData *d, const double *q) {
                 for (int j = 0; j < 7; ++j) cmd[j] = first ? d->qpos[j] : q[j];
                 first = false;
                 const double t0 = d->time;
                 const MotionPeriod &s =
                     ctl.step(d, cmd.data(), zero.data(), MotionFinish::kNone);
                 history.push_back({s.q_d, s.dq_d, s.tau_published, d->time != t0});
               },
               [&] { return ctl.status() == MotionStatus::kRunning; });
          k.parent = ctl.capture(d);
        }
        k.make_on = [&, mc, cc, pose](const std::vector<TorqueLaw *> &on) {
          mp.reset(), cp.reset();
          const std::span<TorqueLaw *const> s(on);
          if (pose) cp = std::make_unique<CartesianMotionPool>(panda, cc, s);
          else mp = std::make_unique<MotionPool>(panda, mc, s);
        };
        k.make = [&](int w) {
          mp.reset(), cp.reset();
          laws.clear(), law_ptrs.clear();
          for (int i = 0; i < w; ++i) {
            laws.push_back(std::make_unique<JointImpedanceLaw>());
            law_ptrs.push_back(laws.back().get());
          }
          k.make_on(law_ptrs);
        };
        k.batch = [&, pose, cw](const auto &cmds, const auto &periods, auto &children,
                                auto &results, auto &trace) {
          std::vector<double> flat;
          for (const auto &c : cmds) flat.insert(flat.end(), c.begin(), c.end());
          const size_t stride = size_t(T) * (cw + 7);
          if (pose)
            cp->rollout(k.parent, flat.data(), stride, nullptr, 0, periods.data(),
                        int(cmds.size()), children, results.data(), flat.data() + T * cw, stride,
                        nullptr, trace.data(), T * W);
          else
            mp->rollout(k.parent, flat.data(), stride, periods.data(), int(cmds.size()),
                        children, results.data(), flat.data() + T * cw, stride, nullptr,
                        trace.data(), T * W);
        };
        // The standalone motion, with its own JointImpedanceLaw.
        k.standalone = [&, mc, cc, pose, cw](const std::vector<double> &cmd,
                                             std::vector<double> &rows, RolloutResult &res,
                                             Checkpoint &child) {
          mjData *e = mj_makeData(m);
          JointImpedanceLaw own;
          std::unique_ptr<Motion> jm;
          std::unique_ptr<CartesianMotion> pm;
          if (pose) pm = std::make_unique<CartesianMotion>(panda, cc, own);
          else jm = std::make_unique<Motion>(panda, mc, own);
          if (pose) pm->restore(e, k.parent);
          else jm->restore(e, k.parent);
          const auto status = [&] { return pose ? pm->status() : jm->status(); };
          int n = 0;
          std::vector<Entry> periods;
          for (; n < T && status() == MotionStatus::kRunning; ++n) {
            const double t0 = e->time;
            const double *c = cmd.data() + cw * n, *lt = cmd.data() + cw * T + 7 * n;
            std::array<double, 7> qd, dqd, tau;
            double time;
            if (pose) {
              const CartesianPeriod &s = pm->step(e, c, nullptr, lt, MotionFinish::kNone);
              qd = s.q_d, dqd = s.dq_d, tau = s.tau_published, time = s.time;
            } else {
              const MotionPeriod &s = jm->step(e, c, lt, MotionFinish::kNone);
              qd = s.q_d, dqd = s.dq_d, tau = s.tau_published, time = s.time;
            }
            periods.push_back({qd, dqd, tau, e->time != t0});
            std::array<double, 7> q;
            for (int j = 0; j < 7; ++j) q[j] = e->qpos[j];
            row(rows.data() + n * W, time, q, {}, e, ee);
          }
          mjData *r = mj_makeData(m);
          const auto loads = replay_loads(panda, r, true, history, periods);
          mj_deleteData(r);
          for (int t = 0; t < n; ++t)
            std::copy(loads[t].begin(), loads[t].end(), rows.data() + t * W + 12);
          res = RolloutResult{status_of(status()), 0, n, n,
                              status() == MotionStatus::kRunning ? 0 : 1};
          child = pose ? pm->capture(e) : jm->capture(e);
          mj_deleteData(e);
        };
        k.commands = [&, P, pose, cw](const std::string &what) {
          std::vector<double> out(size_t(T) * (cw + 7));
          if (pose) {
            for (int t = 0; t < T; ++t) {
              const double u4 = std::min(1.0, t / 400.0), u1 = std::min(1.0, t / 100.0),
                           uT = std::min(1.0, double(t) / T);
              const auto sm = [](double u) { return u - std::sin(2 * M_PI * u) / (2 * M_PI); };
              std::array<double, 16> q = P;
              if (what == "press") q[14] -= 0.001 * sm(u1);
              if (what == "lift" || what == "rise") q[14] += 0.03 * sm(u4);
              if (what == "free") q[13] += 0.05 * sm(uT);
              std::copy(q.begin(), q.end(), out.begin() + 16 * t);
            }
          } else {
            const std::vector<double> q = targets(qt, what);
            std::copy(q.begin(), q.end(), out.begin());
          }
          feedforward(out.data() + size_t(T) * cw, what);
          return out;
        };
      } else if (kind >= 4) {
        // A Cartesian motion with libfranka's defaults: a pose motion under the internal joint
        // impedance controller (kind 4) or the internal Cartesian impedance controller (kind 5);
        // a twist motion with the elbow under the joint impedance controller (kind 6) or without
        // it under the internal Cartesian controller (kind 7); a pose motion with a moving elbow
        // under the joint impedance controller (kind 8). Its lead lowers the end effector at up
        // to 0.01 m/s (cosine ramps) until the hand meets the table, then holds the pose until
        // the hand is on the table (at least 100 periods), with the elbow start() takes, held. A
        // twist motion's commands are the pose's differences per period. With the elbow, the
        // commands are the T x 16 poses (or T x 6 twists) then the T x 2 elbows: kind 6's is
        // start()'s held, kind 8's moves q3 0.03 rad over the horizon, smoothly.
        const bool twist = kind == 6 || kind == 7, cart = kind == 5 || kind == 7,
                   with_elbow = kind == 6 || kind == 8, moving = kind == 8;
        const int w = twist ? 6 : 16, cw = w + (with_elbow ? 2 : 0);  // per period
        k.name = kind == 4   ? "CartesianMotionPool"
                 : kind == 5 ? "CartesianMotionPool (internal Cartesian)"
                 : kind == 6 ? "CartesianMotionPool (twist, elbow)"
                 : kind == 7 ? "CartesianMotionPool (twist, internal Cartesian)"
                             : "CartesianMotionPool (pose, moving elbow)";
        k.motion = true;
        CartesianConfig cc;
        if (cart) cc.controller = InternalController::kCartesianImpedance;
        if (twist) cc.type = CartesianType::kVelocity;
        CartesianMotion ctl(panda, cc);
        mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
        mj_forward(m, d);
        ctl.start(d);
        std::array<double, 16> P = ctl.O_T_EE_c();
        const std::array<double, 2> elbow0 = ctl.elbow_c();
        int held = -1;
        for (int t = 0; t < 4000; ++t) {
          if (held < 0 && sc.on_table(d)) held = t;
          const double v =
              held < 0 ? 0.01 * (1 - std::cos(M_PI * std::min(1.0, t / 300.0))) / 2
                       : 0.01 * (1 + std::cos(M_PI * std::min(1.0, (t - held) / 100.0))) / 2;
          if (held >= 0 && t - held >= 100 && sc.on_table(d)) break;
          P[14] -= v * 0.001;
          const std::array<double, 6> V{0, 0, -v, 0, 0, 0};
          const double t0 = d->time;
          const CartesianPeriod &s =
              ctl.step(d, twist ? V.data() : P.data(), with_elbow ? elbow0.data() : nullptr);
          history.push_back({s.q_d, s.dq_d, s.tau_published, d->time != t0});
        }
        if (ctl.status() != MotionStatus::kRunning)
          throw std::runtime_error("the parent's control stopped");
        k.parent = ctl.capture(d);
        k.make = [&, cc](int w) { cp = std::make_unique<CartesianMotionPool>(panda, cc, w); };
        // Every lambda copies what it needs of this block (twist, P): it runs after the block.
        k.batch = [&, w, cw, with_elbow](const auto &cmds, const auto &periods, auto &children,
                                         auto &results, auto &trace) {
          std::vector<double> flat;
          for (const auto &c : cmds) flat.insert(flat.end(), c.begin(), c.end());
          cp->rollout(k.parent, flat.data(), size_t(T) * cw,
                      with_elbow ? flat.data() + size_t(T) * w : nullptr,
                      with_elbow ? size_t(T) * cw : 0, periods.data(), int(cmds.size()), children,
                      results.data(), nullptr, 0, nullptr, trace.data(), T * W);
        };
        k.standalone = [&, cc, w, cart, with_elbow](const std::vector<double> &cmd,
                                                     std::vector<double> &rows, RolloutResult &res,
                                                     Checkpoint &child) {
          mjData *e = mj_makeData(m);
          CartesianMotion c(panda, cc);
          c.restore(e, k.parent);
          int n = 0;
          std::vector<Entry> periods;
          for (; n < T && c.status() == MotionStatus::kRunning; ++n) {
            const double t0 = e->time;
            const CartesianPeriod &s =
                c.step(e, cmd.data() + w * n, with_elbow ? cmd.data() + w * T + 2 * n : nullptr);
            periods.push_back({s.q_d, s.dq_d, s.tau_published, e->time != t0});
            row(rows.data() + n * W, s.time, s.q, {}, e, ee);
          }
          mjData *r = mj_makeData(m);
          const auto loads = replay_loads(panda, r, cart, history, periods);
          mj_deleteData(r);
          for (int t = 0; t < n; ++t)
            std::copy(loads[t].begin(), loads[t].end(), rows.data() + t * W + 12);
          res = RolloutResult{status_of(c.status()), 0, n, n,
                              c.status() == MotionStatus::kRunning ? 0 : 1};
          child = c.capture(e);
          mj_deleteData(e);
        };
        // Poses from the held one: press 1 mm down, lift (and rise) 3 cm up over 400 periods,
        // free 5 cm along y over the horizon, each with continuous acceleration (a twist motion:
        // their differences per period), then the elbows.
        k.commands = [&, P, elbow0, twist, with_elbow, moving, w, cw](const std::string &what) {
          std::vector<double> out(size_t(T) * cw);
          std::array<double, 16> prev = P;
          for (int t = 0; t < T; ++t) {
            const auto smooth = [&](double n) {
              const double u = std::min(1.0, t / n);
              return u - std::sin(2 * M_PI * u) / (2 * M_PI);
            };
            std::array<double, 16> q = P;
            if (what == "press") q[14] -= 0.001 * smooth(100);
            if (what == "lift" || what == "rise") q[14] += 0.03 * smooth(400);
            if (what == "free") q[13] += 0.05 * smooth(T);
            if (twist) {
              for (int a = 0; a < 3; ++a) out[6 * t + a] = (q[12 + a] - prev[12 + a]) / 0.001;
              prev = q;
            } else {
              std::copy(q.begin(), q.end(), out.begin() + 16 * t);
            }
            if (with_elbow) {
              out[w * T + 2 * t] = elbow0[0] + (moving ? 0.03 * smooth(T) : 0.0);
              out[w * T + 2 * t + 1] = elbow0[1];
            }
          }
          return out;
        };
      } else if (kind >= 2) {
        // A joint position motion, under the internal joint impedance controller or (kind 3) the
        // internal Cartesian impedance controller, with libfranka's defaults.
        k.name = kind == 2 ? "MotionPool" : "MotionPool (internal Cartesian)";
        k.motion = true;
        MotionConfig mc;
        if (kind == 3) mc.controller = InternalController::kCartesianImpedance;
        Motion ctl(panda, mc);
        bool first = true;
        std::array<double, 7> cmd;
        // The first command is the measured joints: libfranka 0.21.3 takes a position motion's
        // first command as its reference.
        lead([&](mjData *d) { ctl.start(d); },
             [&](mjData *d, const double *q) {
               for (int j = 0; j < 7; ++j) cmd[j] = first ? d->qpos[j] : q[j];
               first = false;
               const double t0 = d->time;
               const MotionPeriod &s = ctl.step(d, cmd.data());
               history.push_back({s.q_d, s.dq_d, s.tau_published, d->time != t0});
             },
             [&] { return ctl.status() == MotionStatus::kRunning; });
        k.parent = ctl.capture(d);
        k.make = [&, mc](int w) { mp = std::make_unique<MotionPool>(panda, mc, w); };
        k.batch = [&](const auto &cmds, const auto &periods, auto &children, auto &results,
                      auto &trace) {
          std::vector<double> flat;
          for (const auto &c : cmds) flat.insert(flat.end(), c.begin(), c.end());
          mp->rollout(k.parent, flat.data(), T * 7, periods.data(), int(cmds.size()), children,
                      results.data(), nullptr, 0, nullptr, trace.data(), T * W);
        };
        k.standalone = [&, mc](const std::vector<double> &cmd, std::vector<double> &rows,
                               RolloutResult &res, Checkpoint &child) {
          mjData *e = mj_makeData(m);
          Motion c(panda, mc);
          c.restore(e, k.parent);
          int n = 0;
          std::vector<Entry> periods;
          for (; n < T && c.status() == MotionStatus::kRunning; ++n) {
            const double t0 = e->time;
            const MotionPeriod &s = c.step(e, cmd.data() + 7 * n);
            periods.push_back({s.q_d, s.dq_d, s.tau_published, e->time != t0});
            std::array<double, 7> q;
            for (int j = 0; j < 7; ++j) q[j] = e->qpos[j];
            row(rows.data() + n * W, s.time, q, {}, e, ee);
          }
          // The load columns, independently: the replay's loads at the same physics steps.
          mjData *r = mj_makeData(m);
          const auto loads = replay_loads(panda, r, kind == 3, history, periods);
          mj_deleteData(r);
          for (int t = 0; t < n; ++t)
            std::copy(loads[t].begin(), loads[t].end(), rows.data() + t * W + 12);
          res = RolloutResult{status_of(c.status()), 0, n, n,
                              c.status() == MotionStatus::kRunning ? 0 : 1};
          child = c.capture(e);
          mj_deleteData(e);
        };
        k.commands = [&](const std::string &what) { return targets(qt, what); };
      } else {
        k.name = "JointImpedancePool";
        JointImpedance ctl(panda);
        const std::array<double, 7> zero{};
        lead([&](mjData *d) { ctl.start(d); },
             [&](mjData *d, const double *q) { ctl.step(d, q, zero.data()); },
             [&] { return ctl.status() == MotionStatus::kRunning; });
        k.parent = ctl.capture(d);
        k.make = [&](int w) { jp = std::make_unique<JointImpedancePool>(panda, w); };
        // Commands: q_d then dq_d, T x 7 each.
        k.batch = [&](const auto &cmds, const auto &periods, auto &children, auto &results,
                      auto &trace) {
          std::vector<double> flat;
          for (const auto &c : cmds) flat.insert(flat.end(), c.begin(), c.end());
          jp->rollout(k.parent, flat.data(), 2 * T * 7, flat.data() + T * 7, 2 * T * 7,
                      periods.data(), int(cmds.size()), children, results.data(), trace.data(),
                      T * W);
        };
        k.standalone = [&](const std::vector<double> &cmd, std::vector<double> &rows,
                           RolloutResult &res, Checkpoint &child) {
          mjData *e = mj_makeData(m);
          JointImpedance c(panda);
          c.restore(e, k.parent);
          int n = 0;
          for (; n < T && c.status() == MotionStatus::kRunning; ++n) {
            const JointImpedanceStep &s = c.step(e, cmd.data() + 7 * n, cmd.data() + 7 * (T + n));
            row(rows.data() + n * W, s.time, s.q, s.load, e, ee);
          }
          res = RolloutResult{status_of(c.status()), 0, n, n,
                              c.status() == MotionStatus::kRunning ? 0 : 1};
          child = c.capture(e);
          mj_deleteData(e);
        };
        k.commands = [&](const std::string &what) {
          std::vector<double> q = targets(qt, what);
          std::vector<double> out(q);
          out.resize(2 * T * 7, 0.0);
          for (int t = 1; t < T; ++t)
            for (int j = 0; j < 7; ++j)
              out[7 * (T + t) + j] = (q[7 * t + j] - q[7 * (t - 1) + j]) / 0.001;
          return out;
        };
      }
      mj_deleteData(d);

      const std::vector<double> press = k.commands("press"), lift = k.commands("lift"),
                                free = k.commands("free");
      // The split: press (MotionPool: rise) for 150 periods, then the rest from its child.
      const std::vector<double> rise = k.motion ? k.commands("rise") : std::vector<double>{};
      const std::vector<double> &split_cmd = k.motion ? rise : press;
      const auto split_ok = [&](const Run &whole) {
        Run head = batch(k, {split_cmd}, {150});
        // A defect can end the head early (a motion's damaged desired state faults): no split.
        if (head.results[0].status != RolloutStatus::kComplete) return false;
        const Checkpoint saved = k.parent;
        k.parent = head.children[0];
        std::vector<double> rest(split_cmd.size());
        // Per period 7; 14 for q_d then dq_d (two blocks, T x 7 each); 16 for a pose, 6 for a
        // twist; 18 or 8 for a pose or twist then an elbow (T x 16 or T x 6, then T x 2).
        const int width = int(split_cmd.size()) / T;
        const std::vector<int> blocks = width == 14   ? std::vector<int>{7, 7}
                                        : width == 8  ? std::vector<int>{6, 2}
                                        : width == 18 ? std::vector<int>{16, 2}
                                        : width == 23 ? std::vector<int>{16, 7}
                                                      : std::vector<int>{width};
        // Shift each block of T x w by 150 periods (the tail padded with the last command).
        size_t o = 0;
        for (int w : blocks) {
          for (int t = 0; t < T; ++t)
            for (int j = 0; j < w; ++j)
              rest[o + w * t + j] = split_cmd[o + w * std::min(T - 1, t + 150) + j];
          o += size_t(T) * w;
        }
        Run tail = batch(k, {rest}, {T - 150});
        k.parent = saved;
        return same_rows(head.trace.data(), whole.trace.data(), 150) &&
               same_rows(tail.trace.data(), whole.trace.data() + 150 * W, T - 150) &&
               tail.children[0] == whole.children[0] &&
               tail.results[0].status == whole.results[0].status &&
               tail.results[0].periods == T - 150;
      };
      json << "    \"" << k.name << "\": {";
      for (int defect = 0; defect < kDefects; ++defect) {
        test_plants::defect = defect;
        // One worker: a defect's leftovers then follow the batch order, so the outcome is
        // repeatable (on several workers they follow the schedule).
        // A defect may also make a worker throw (a damaged reflex state stops the robot): the
        // check then fails.
        bool aba_ok = false, split = false;
        try {
          k.make(1);
          const Run aba = batch(k, {press, lift, press});
          aba_ok = equals_standalone(k, aba, 0, press) && equals_standalone(k, aba, 2, press);
        } catch (const std::exception &) {
        }
        try {
          k.make(1);
          const Run whole = batch(k, {split_cmd});
          split = split_ok(whole);
        } catch (const std::exception &) {
        }
        bool clean = true;
        std::string digest;
        if (defect == 0) {
          k.make(4);
          const Run b4 = batch(k, {press, lift, free});
          clean = equals_standalone(k, b4, 0, press) && equals_standalone(k, b4, 1, lift) &&
                  equals_standalone(k, b4, 2, free);
          for (int w : {1, 16}) {
            k.make(w);
            const Run bw = batch(k, {press, lift, free});
            for (int i = 0; i < 3; ++i)
              clean = clean && same(bw.results[i], b4.results[i]) &&
                      bw.children[i] == b4.children[i] &&
                      same_rows(bw.trace.data() + i * T * W, b4.trace.data() + i * T * W, T);
          }
          digest = hex(fnv(b4.children));
        }
        // What each defect must break.
        const bool expected = defect == 0 ? aba_ok && split && clean
                              : defect == 4 ? !split
                                            : !aba_ok;
        failures += !expected;
        std::printf("%-6s %-19s defect %-21s aba %-4s split %-4s%s %s\n", robot.name,
                    k.name.c_str(), kDefectNames[defect], aba_ok ? "ok" : "FAIL",
                    split ? "ok" : "FAIL",
                    defect == 0 ? (clean ? " standalone and workers ok" : " standalone FAIL") : "",
                    expected ? "(as expected)" : "(UNEXPECTED)");
        json << (defect ? ", " : "") << "\"" << kDefectNames[defect] << "\": {\"aba\": "
             << (aba_ok ? "true" : "false") << ", \"split\": " << (split ? "true" : "false");
        if (defect == 0)
          json << ", \"standalone_and_workers\": " << (clean ? "true" : "false")
               << ", \"children\": \"" << digest << "\"";
        json << ", \"expected\": " << (expected ? "true" : "false") << "}";
      }
      test_plants::defect = 0;
      if (k.make_on) {
        // Each worker owns its law: 16 candidates (press, lift, free in turn) on 4 workers, each
        // with an OwnerLaw, equal the standalone motion; with the planted kShareLaw (every
        // worker's motion on law 0), a law called from two workers faults, and the check catches
        // it. A law that declares no state but keeps some (HiddenStateLaw) fails A, B, A on one
        // worker: the declaration is trusted, not verified.
        std::vector<std::vector<double>> cands;
        for (int i = 0; i < 16; ++i) cands.push_back(i % 3 == 0 ? press : i % 3 == 1 ? lift : free);
        // Each run passes only if all 4 pool threads ran a candidate (the gate saw 4 and did not
        // time out); without the plant every law must have an owner, each worker having used
        // its own.
        const auto owner_batch = [&](bool plant, bool &spread) {
          mp.reset(), cp.reset();  // before their laws
          laws.clear(), law_ptrs.clear();
          for (int i = 0; i < 4; ++i) {
            laws.push_back(std::make_unique<OwnerLaw>());
            law_ptrs.push_back(laws.back().get());
          }
          test_plants::defect = plant ? test_plants::kShareLaw : 0;
          k.make_on(law_ptrs);
          test_plants::defect = 0;
          gate.arm(4);
          const Run r = batch(k, cands);
          spread = gate.arrived() == 4 && !gate.timed_out;
          gate.need = 0;
          if (!plant)
            for (auto &l : laws)
              spread = spread && static_cast<OwnerLaw &>(*l).owner.load() != std::thread::id{};
          bool all = true;
          for (int i = 0; i < 16; ++i) all = all && equals_standalone(k, r, i, cands[i]);
          return all;
        };
        bool own_spread = false, shared_spread = false;
        const bool owned = owner_batch(false, own_spread) && own_spread;
        const bool shared_caught = !owner_batch(true, shared_spread) && shared_spread;
        mp.reset(), cp.reset();
        laws.clear(), law_ptrs.clear();
        laws.push_back(std::make_unique<HiddenStateLaw>());
        law_ptrs.push_back(laws.back().get());
        k.make_on(law_ptrs);
        const Run aba = batch(k, {press, lift, press});
        // A, B, A: the two A's must be bitwise equal; this law's are not.
        const bool hidden_caught =
            !(same(aba.results[0], aba.results[2]) && aba.children[0] == aba.children[2] &&
              same_rows(aba.trace.data(), aba.trace.data() + 2 * T * W, T));
        const bool ok = owned && shared_caught && hidden_caught;
        failures += !ok;
        std::printf("%-6s %-19s laws: own laws %s (every worker %s), a shared law %s (every worker "
                    "%s), hidden state %s\n",
                    robot.name, k.name.c_str(), owned ? "ok" : "FAIL",
                    own_spread ? "ran" : "did NOT run", shared_caught ? "caught" : "MISSED",
                    shared_spread ? "ran" : "did NOT run",
                    hidden_caught ? "fails A, B, A (as expected)" : "MISSED");
        json << ", \"laws\": {\"own_laws\": " << (owned ? "true" : "false")
             << ", \"every_worker_ran\": " << (own_spread && shared_spread ? "true" : "false")
             << ", \"shared_law_caught\": " << (shared_caught ? "true" : "false")
             << ", \"hidden_state_fails_aba\": " << (hidden_caught ? "true" : "false") << "}";
      }
      json << "}" << ",\n";
    }
    {
      // D4 (docs/rollout.md): a law that declares state, or leaves it undeclared, is refused at
      // construction, naming its position and #101, before any worker is built: laws 0 to 2
      // there have target width 0, which a worker's motion would refuse first. A law declaring 0
      // is accepted, and both native laws declare 0. Also refused: a law given twice, a null
      // law, no laws, laws without external_torque, and external_torque without laws.
      MotionConfig ext, plain;
      ext.external_torque = true;
      CartesianConfig cext, cplain;
      cext.external_torque = true;
      TestLaw w0(0, 0), w1(0, 0), w2(0, 0), stateful(0, 12);
      JointImpedanceLaw a, b;
      UndeclaredLaw undeclared;
      const auto both = [&](std::vector<TorqueLaw *> on, std::initializer_list<const char *> needles,
                            bool with_ext = true) {
        const std::span<TorqueLaw *const> s(on);
        return refused([&] { MotionPool p(panda, with_ext ? ext : plain, s); }, needles) &&
               refused([&] { CartesianMotionPool p(panda, with_ext ? cext : cplain, s); }, needles);
      };
      bool accepted = true;
      try {
        std::vector<TorqueLaw *> on{&a, &b};
        MotionPool p(panda, ext, std::span<TorqueLaw *const>(on));
        CartesianMotionPool q(panda, cext, std::span<TorqueLaw *const>(on));
        accepted = p.workers() == 2 && q.workers() == 2;
      } catch (const std::exception &) {
        accepted = false;
      }
      const struct {
        const char *name;
        bool ok;
      } checks[] = {
          {"a worker's motion refuses target width 0",
           refused([&] { Motion mo(panda, ext, w0); }, {"target width"})},
          {"law 3 declares state 12: refused before any worker",
           both({&w0, &w1, &w2, &stateful}, {"law 3 declares state (state_size 12)", "#101"})},
          {"law 1 leaves its state undeclared (-1): refused",
           both({&a, &undeclared}, {"law 1 does not declare its state (state_size -1)", "#101"})},
          {"laws declaring 0 are accepted", accepted},
          {"JointImpedanceLaw and CartesianImpedanceLaw declare 0",
           JointImpedanceLaw().state_size() == 0 && CartesianImpedanceLaw().state_size() == 0},
          {"a law given twice", both({&a, &b, &a}, {"law 2 is law 0", "its own law"})},
          {"a null law", both({&a, nullptr}, {"law 1 is null"})},
          {"no laws", both({}, {"one law per worker"})},
          {"laws without external_torque",
           refused([&] {
             std::vector<TorqueLaw *> on{&a};
             MotionPool p(panda, plain, std::span<TorqueLaw *const>(on));
           }, {"laws need MotionConfig.external_torque"}) &&
               refused([&] {
                 std::vector<TorqueLaw *> on{&a};
                 CartesianMotionPool p(panda, cplain, std::span<TorqueLaw *const>(on));
               }, {"laws need CartesianConfig.external_torque"})},
          {"external_torque without laws",
           refused([&] { MotionPool p(panda, ext, 2); }, {"needs a torque law"}) &&
               refused([&] { CartesianMotionPool p(panda, cext, 2); }, {"needs a torque law"})},
      };
      json << "    \"laws (D4)\": {";
      bool first = true;
      for (const auto &c : checks) {
        failures += !c.ok;
        std::printf("%-6s laws (D4): %-55s %s\n", robot.name, c.name, c.ok ? "ok" : "FAIL");
        json << (first ? "" : ", ") << "\"" << c.name << "\": " << (c.ok ? "true" : "false");
        first = false;
      }
      json << "}\n";
    }
    json << "  }" << (std::strcmp(robot.name, "fr3") ? ",\n" : ",\n");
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
