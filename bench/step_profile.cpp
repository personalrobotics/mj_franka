// Where a 1 ms physics step's time goes (issue #106, docs/benchmark.md): MuJoCo alone, replaying a
// frozen physics corpus, with no controller in the loop.
//
//   step_profile <model.mjb> <corpus.phys> <i,j,...> <plain|timed> <warmup> <reps>
//
// The corpus (format below) holds one parent integration state and, for each candidate, every
// physics step's ctrl and qfrc_applied as the controller wrote them, and the final integration
// state the full rollout reached. A repetition replays the listed candidates in order, each from
// a fresh restore: mj_resetData, mj_setState(parent), then per step mj_step1, the recorded ctrl
// and qfrc_applied, mj_step2.
//
// Modes:
//   plain  no timer callback: the wall time of each repetition only.
//   timed  mjcb_time set to a steady clock, so MuJoCo fills mjData.timer; each repetition's
//          stage times are summed over its candidates.
// The stage partition below (MuJoCo 3.14's engine_forward.c, engine_core_smooth.c and
// engine_collision_driver.c) counts no nested timer twice:
//   kinematics   POS_KINEMATICS (kinematics, com, tendons, transmission)
//   inertia      POS_INERTIA (mass matrix and its factorization)
//   broadphase   COL_BROAD
//   narrowphase  COL_NARROW
//   collision    POS_COLLISION - COL_BROAD - COL_NARROW (the rest of mj_collision)
//   make         POS_MAKE (constraint rows and islands)
//   project      POS_PROJECT
//   position     POSITION - the five POS_ stages above (the rest of mj_fwdPosition)
//   velocity     VELOCITY
//   actuation    ACTUATION
//   solve        CONSTRAINT (the constraint solver)
//   integrate    ADVANCE
//   step         STEP - POSITION - VELOCITY - ACTUATION - CONSTRAINT - ADVANCE (sensors,
//                checks, mj_fwdAcceleration's smooth part: the untimed rest of a step)
//   outside      wall - STEP (restore, copying the recorded inputs, the loop)
//
// Before timing, every listed candidate is replayed once and must end in its recorded final
// state bit for bit, and again after timing; otherwise the program exits 1. One counting pass
// (untimed) records per candidate: steps, contacts, constraint rows and solver iterations
// (summed over steps and islands).
//
// Prints one JSON line: the repetitions' wall seconds, in timed mode each repetition's stage
// seconds, the counters, and an FNV-1a digest of the final states (equal across runs and modes).
//
// Corpus (little-endian): "MJFPHYS1", int32 nint nu nv count, int64 steps[count],
// f64 parent[nint], then per candidate f64 ctrl[steps*nu], qfrc[steps*nv], final[nint].
#include <mujoco/mujoco.h>

#include <chrono>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr int kInt = mjSTATE_INTEGRATION;

struct Candidate {
  long long steps = 0;
  std::vector<mjtNum> ctrl, qfrc, final_state;
};

struct Corpus {
  int nint = 0, nu = 0, nv = 0;
  std::vector<mjtNum> parent;
  std::vector<Candidate> candidates;
};

template <class T>
void read(std::FILE *f, T *p, size_t n, const char *what) {
  if (std::fread(p, sizeof(T), n, f) != n) throw std::runtime_error(std::string("short read: ") + what);
}

Corpus load(const char *path, const mjModel *m) {
  std::FILE *f = std::fopen(path, "rb");
  if (!f) throw std::runtime_error(std::string("cannot open ") + path);
  char magic[8];
  read(f, magic, 8, "magic");
  if (std::memcmp(magic, "MJFPHYS1", 8) != 0) throw std::runtime_error("not a physics corpus");
  int32_t head[4];
  read(f, head, 4, "header");
  Corpus c;
  c.nint = head[0], c.nu = head[1], c.nv = head[2];
  const int count = head[3];
  if (c.nint != mj_stateSize(m, kInt) || c.nu != m->nu || c.nv != m->nv)
    throw std::runtime_error("the corpus does not match the model");
  std::vector<int64_t> steps(count);
  read(f, steps.data(), count, "steps");
  c.parent.resize(c.nint);
  read(f, c.parent.data(), c.nint, "parent");
  c.candidates.resize(count);
  for (int i = 0; i < count; ++i) {
    Candidate &k = c.candidates[i];
    k.steps = steps[i];
    k.ctrl.resize(k.steps * c.nu);
    k.qfrc.resize(k.steps * c.nv);
    k.final_state.resize(c.nint);
    read(f, k.ctrl.data(), k.ctrl.size(), "ctrl");
    read(f, k.qfrc.data(), k.qfrc.size(), "qfrc_applied");
    read(f, k.final_state.data(), c.nint, "final state");
  }
  if (std::fgetc(f) != EOF) throw std::runtime_error("trailing bytes in the corpus");
  std::fclose(f);
  return c;
}

void replay(const mjModel *m, mjData *d, const Corpus &c, const Candidate &k) {
  mj_resetData(m, d);
  mj_setState(m, d, c.parent.data(), kInt);
  const mjtNum *u = k.ctrl.data(), *q = k.qfrc.data();
  for (long long i = 0; i < k.steps; ++i, u += c.nu, q += c.nv) {
    mj_step1(m, d);
    std::memcpy(d->ctrl, u, sizeof(mjtNum) * c.nu);
    std::memcpy(d->qfrc_applied, q, sizeof(mjtNum) * c.nv);
    mj_step2(m, d);
  }
}

using Clock = std::chrono::steady_clock;
const Clock::time_point kEpoch = Clock::now();
mjtNum now_seconds() { return std::chrono::duration<double>(Clock::now() - kEpoch).count(); }

std::uint64_t fnv(std::uint64_t h, const void *p, size_t n) {
  const auto *b = static_cast<const unsigned char *>(p);
  for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ULL;
  return h;
}

constexpr const char *kStages[] = {"kinematics", "inertia", "broadphase", "narrowphase",
                                   "collision", "make", "project", "position", "velocity",
                                   "actuation", "solve", "integrate", "step"};
constexpr int kNStages = sizeof(kStages) / sizeof(kStages[0]);

void add_stages(const mjData *d, double *s) {
  auto t = [d](int i) { return static_cast<double>(d->timer[i].duration); };
  const double kin = t(mjTIMER_POS_KINEMATICS), inert = t(mjTIMER_POS_INERTIA);
  const double col = t(mjTIMER_POS_COLLISION), broad = t(mjTIMER_COL_BROAD);
  const double narrow = t(mjTIMER_COL_NARROW), make = t(mjTIMER_POS_MAKE);
  const double proj = t(mjTIMER_POS_PROJECT), pos = t(mjTIMER_POSITION);
  const double vel = t(mjTIMER_VELOCITY), act = t(mjTIMER_ACTUATION);
  const double con = t(mjTIMER_CONSTRAINT), adv = t(mjTIMER_ADVANCE), step = t(mjTIMER_STEP);
  const double v[kNStages] = {kin,  inert, broad, narrow, col - broad - narrow,
                              make, proj,  pos - kin - inert - col - make - proj,
                              vel,  act,   con,   adv,    step - pos - vel - act - con - adv};
  for (int i = 0; i < kNStages; ++i) s[i] += v[i];
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 7) {
    std::fprintf(stderr,
                 "usage: step_profile <model.mjb> <corpus.phys> <i,j,...> <plain|timed> <warmup> <reps>\n");
    return 2;
  }
  try {
    mjModel *m = mj_loadModel(argv[1], nullptr);
    if (!m) throw std::runtime_error(std::string("cannot load ") + argv[1]);
    const Corpus c = load(argv[2], m);
    std::vector<int> idx;
    for (const char *p = argv[3]; *p;) {
      char *end;
      const long i = std::strtol(p, &end, 10);
      if (end == p || i < 0 || i >= static_cast<long>(c.candidates.size()))
        throw std::runtime_error("bad candidate list");
      idx.push_back(static_cast<int>(i));
      p = *end == ',' ? end + 1 : end;
      if (*end && *end != ',') throw std::runtime_error("bad candidate list");
    }
    const std::string mode = argv[4];
    if (mode != "plain" && mode != "timed") throw std::runtime_error("mode is plain or timed");
    const int warmup = std::atoi(argv[5]), reps = std::atoi(argv[6]);
    if (warmup < 0 || reps < 1) throw std::runtime_error("warmup >= 0, reps >= 1");
    mjData *d = mj_makeData(m);
    std::vector<mjtNum> state(c.nint);

    auto verify = [&](const char *when) {
      std::uint64_t h = 1469598103934665603ULL;
      for (int i : idx) {
        replay(m, d, c, c.candidates[i]);
        mj_getState(m, d, state.data(), kInt);
        if (state != c.candidates[i].final_state)
          throw std::runtime_error(std::string("candidate ") + std::to_string(i) + " " + when +
                                   ": the replay differs from its recorded final state");
        h = fnv(h, state.data(), sizeof(mjtNum) * state.size());
      }
      return h;
    };
    const std::uint64_t digest = verify("before timing");

    // Counters, untimed.
    long long steps = 0, contacts = 0, rows = 0, iterations = 0;
    for (int i : idx) {
      const Candidate &k = c.candidates[i];
      mj_resetData(m, d);
      mj_setState(m, d, c.parent.data(), kInt);
      for (long long s = 0; s < k.steps; ++s) {
        mj_step1(m, d);
        std::memcpy(d->ctrl, k.ctrl.data() + s * c.nu, sizeof(mjtNum) * c.nu);
        std::memcpy(d->qfrc_applied, k.qfrc.data() + s * c.nv, sizeof(mjtNum) * c.nv);
        mj_step2(m, d);
        contacts += d->ncon;
        rows += d->nefc;
        const int islands = d->nisland > 0 ? (d->nisland < mjNISLAND ? d->nisland : mjNISLAND) : 1;
        for (int j = 0; j < islands; ++j) iterations += d->solver_niter[j];
      }
      steps += k.steps;
    }

    if (mode == "timed") mjcb_time = now_seconds;
    std::vector<double> wall(reps);
    std::vector<double> stages(static_cast<size_t>(reps) * kNStages, 0.0);
    for (int r = 0; r < warmup + reps; ++r) {
      double s[kNStages] = {};
      const auto t0 = Clock::now();
      for (int i : idx) {
        replay(m, d, c, c.candidates[i]);
        if (mode == "timed") add_stages(d, s);
      }
      const double dt = std::chrono::duration<double>(Clock::now() - t0).count();
      if (r >= warmup) {
        wall[r - warmup] = dt;
        std::copy(s, s + kNStages, stages.begin() + (r - warmup) * kNStages);
      }
    }
    mjcb_time = nullptr;
    if (verify("after timing") != digest) throw std::runtime_error("digest changed");

    std::printf("{\"mode\":\"%s\",\"candidates\":%zu,\"steps\":%lld,\"contacts\":%lld,"
                "\"rows\":%lld,\"iterations\":%lld,\"digest\":\"%016" PRIx64 "\",\"wall_s\":[",
                mode.c_str(), idx.size(), steps, contacts, rows, iterations, digest);
    for (int r = 0; r < reps; ++r) std::printf("%s%.9g", r ? "," : "", wall[r]);
    std::printf("],\"stage_names\":[");
    for (int i = 0; i < kNStages; ++i) std::printf("%s\"%s\"", i ? "," : "", kStages[i]);
    std::printf("],\"stages_s\":[");
    for (int r = 0; r < reps; ++r) {
      std::printf("%s[", r ? "," : "");
      for (int i = 0; i < kNStages; ++i)
        std::printf("%s%.9g", i ? "," : "", mode == "timed" ? stages[r * kNStages + i] : 0.0);
      std::printf("]");
    }
    std::printf("]}\n");
    mj_deleteData(d);
    mj_deleteModel(m);
  } catch (const std::exception &e) {
    std::fprintf(stderr, "step_profile: %s\n", e.what());
    return 1;
  }
  return 0;
}
