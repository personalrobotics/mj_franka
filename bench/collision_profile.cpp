// What MuJoCo's collision detection costs on a frozen physics corpus, by geom-pair class (issue
// #106, docs/benchmark.md): mj_collision alone, on the positions a replay passed through.
//
//   collision_profile <model.mjb> <corpus.phys> <i,j,...> <variant.mjb> <warmup> <reps> [count]
//
// The corpus is step_profile's (bench/step_profile.cpp). The listed candidates are replayed on
// model.mjb once, each from its parent, and must end in their recorded final states bit for bit;
// otherwise the program exits 1. Before every mj_step1 the replay records the positions
// (qpos, mocap) the step's collision detection sees, and after it a digest of that step's
// contacts (geoms, distance, position, frame, in order).
//
// variant.mjb is the same model with other collision bits (bench/collision_classes.py writes
// them); it must agree with model.mjb in every size this pass uses. A repetition goes through
// every recorded position: mj_setState, mj_kinematics (untimed), then mj_collision, timed alone
// with a steady clock. Before timing, one pass compares each step's contacts on the variant with
// the replay's: "contacts_equal" is true only if every step's digest is equal, as it must be for
// a variant whose bits allow the same pairs.
//
// With "count", one more untimed pass installs mjcb_contactfilter, which here applies MuJoCo's
// own bitmask test (so the contacts are unchanged), and counts per geom pair the pairs offered
// to the filter, those passing it, and the contacts made.
//
// Prints one JSON line: the repetitions' collision seconds, the positions, the variant's
// contacts, the digest of the replay's final states and of the variant's contacts, and with
// "count" the per-pair counts as [geom1, geom2, offered, passed, contacts].
#include <mujoco/mujoco.h>

#include <chrono>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr int kInt = mjSTATE_INTEGRATION;
constexpr int kPos = mjSTATE_QPOS | mjSTATE_MOCAP_POS | mjSTATE_MOCAP_QUAT;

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
  if (std::fread(p, sizeof(T), n, f) != n)
    throw std::runtime_error(std::string("short read: ") + what);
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

std::uint64_t fnv(std::uint64_t h, const void *p, size_t n) {
  const auto *b = static_cast<const unsigned char *>(p);
  for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ULL;
  return h;
}

constexpr std::uint64_t kFnv0 = 1469598103934665603ULL;

std::uint64_t contact_digest(const mjData *d) {
  std::uint64_t h = fnv(kFnv0, &d->ncon, sizeof(d->ncon));
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact &c = d->contact[i];
    h = fnv(h, c.geom, sizeof(c.geom));
    h = fnv(h, &c.dist, sizeof(c.dist));
    h = fnv(h, c.pos, sizeof(c.pos));
    h = fnv(h, c.frame, sizeof(c.frame));
  }
  return h;
}

// The counting pass's filter: MuJoCo's bitmask test (filterBitmask in engine_collision_driver.c),
// with the result counted per geom pair.
struct PairCount {
  long long offered = 0, passed = 0, contacts = 0;
};
std::map<std::pair<int, int>, PairCount> g_counts;

int count_filter(const mjModel *m, mjData *, int g1, int g2) {
  const int reject = !((m->geom_contype[g1] & m->geom_conaffinity[g2]) ||
                       (m->geom_contype[g2] & m->geom_conaffinity[g1]));
  PairCount &c = g_counts[{std::min(g1, g2), std::max(g1, g2)}];
  ++c.offered;
  if (!reject) ++c.passed;
  return reject;
}

std::vector<int> parse_list(const char *p, size_t count) {
  std::vector<int> idx;
  while (*p) {
    char *end;
    const long i = std::strtol(p, &end, 10);
    if (end == p || i < 0 || i >= static_cast<long>(count))
      throw std::runtime_error("bad candidate list");
    idx.push_back(static_cast<int>(i));
    if (*end && *end != ',') throw std::runtime_error("bad candidate list");
    p = *end == ',' ? end + 1 : end;
  }
  if (idx.empty()) throw std::runtime_error("empty candidate list");
  return idx;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 7 && argc != 8) {
    std::fprintf(stderr, "usage: collision_profile <model.mjb> <corpus.phys> <i,j,...> "
                         "<variant.mjb> <warmup> <reps> [count]\n");
    return 2;
  }
  try {
    mjModel *m = mj_loadModel(argv[1], nullptr);
    if (!m) throw std::runtime_error(std::string("cannot load ") + argv[1]);
    mjModel *v = mj_loadModel(argv[4], nullptr);
    if (!v) throw std::runtime_error(std::string("cannot load ") + argv[4]);
    if (v->nq != m->nq || v->nmocap != m->nmocap || v->nbody != m->nbody ||
        v->ngeom != m->ngeom || mj_stateSize(v, kPos) != mj_stateSize(m, kPos))
      throw std::runtime_error("the variant does not match the model's sizes");
    const Corpus c = load(argv[2], m);
    const std::vector<int> idx = parse_list(argv[3], c.candidates.size());
    const int warmup = std::atoi(argv[5]), reps = std::atoi(argv[6]);
    if (warmup < 0 || reps < 1) throw std::runtime_error("warmup >= 0, reps >= 1");
    const bool count = argc == 8;
    if (count && std::strcmp(argv[7], "count") != 0)
      throw std::runtime_error("the 7th argument is count");

    // The replay: positions before each step, contacts after each mj_step1.
    const int npos = mj_stateSize(m, kPos);
    std::vector<mjtNum> pos, state(c.nint);
    std::vector<std::uint64_t> want;
    std::uint64_t final_digest = kFnv0;
    mjData *d = mj_makeData(m);
    for (int i : idx) {
      const Candidate &k = c.candidates[i];
      mj_resetData(m, d);
      mj_setState(m, d, c.parent.data(), kInt);
      for (long long s = 0; s < k.steps; ++s) {
        pos.resize(pos.size() + npos);
        mj_getState(m, d, pos.data() + pos.size() - npos, kPos);
        mj_step1(m, d);
        want.push_back(contact_digest(d));
        std::memcpy(d->ctrl, k.ctrl.data() + s * c.nu, sizeof(mjtNum) * c.nu);
        std::memcpy(d->qfrc_applied, k.qfrc.data() + s * c.nv, sizeof(mjtNum) * c.nv);
        mj_step2(m, d);
      }
      mj_getState(m, d, state.data(), kInt);
      if (state != k.final_state)
        throw std::runtime_error("candidate " + std::to_string(i) +
                                 ": the replay differs from its recorded final state");
      final_digest = fnv(final_digest, state.data(), sizeof(mjtNum) * state.size());
    }
    mj_deleteData(d);
    const size_t n = want.size();

    mjData *e = mj_makeData(v);
    auto place = [&](size_t s) {
      mj_setState(v, e, pos.data() + s * npos, kPos);
      mj_kinematics(v, e);
    };

    // The variant's contacts, step by step, against the replay's.
    long long contacts = 0;
    bool equal = true;
    std::uint64_t variant_digest = kFnv0;
    for (size_t s = 0; s < n; ++s) {
      place(s);
      mj_collision(v, e);
      const std::uint64_t h = contact_digest(e);
      equal = equal && h == want[s];
      contacts += e->ncon;
      variant_digest = fnv(variant_digest, &h, sizeof(h));
    }

    using Clock = std::chrono::steady_clock;
    std::vector<double> seconds(reps);
    for (int r = 0; r < warmup + reps; ++r) {
      Clock::duration total{};
      for (size_t s = 0; s < n; ++s) {
        place(s);
        const auto t0 = Clock::now();
        mj_collision(v, e);
        total += Clock::now() - t0;
      }
      if (r >= warmup) seconds[r - warmup] = std::chrono::duration<double>(total).count();
    }

    if (count) {
      mjcb_contactfilter = count_filter;
      for (size_t s = 0; s < n; ++s) {
        place(s);
        mj_collision(v, e);
        if (contact_digest(e) != want[s] && equal)
          throw std::runtime_error("the counting filter changed the contacts");
        for (int i = 0; i < e->ncon; ++i) {
          const int *g = e->contact[i].geom;
          ++g_counts[{std::min(g[0], g[1]), std::max(g[0], g[1])}].contacts;
        }
      }
      mjcb_contactfilter = nullptr;
    }

    std::printf("{\"positions\":%zu,\"contacts\":%lld,\"contacts_equal\":%s,"
                "\"final_digest\":\"%016" PRIx64 "\",\"contact_digest\":\"%016" PRIx64
                "\",\"collision_s\":[",
                n, contacts, equal ? "true" : "false", final_digest, variant_digest);
    for (int r = 0; r < reps; ++r) std::printf("%s%.9g", r ? "," : "", seconds[r]);
    std::printf("]");
    if (count) {
      std::printf(",\"pairs\":[");
      bool first = true;
      for (const auto &[k, p] : g_counts) {
        std::printf("%s[%d,%d,%lld,%lld,%lld]", first ? "" : ",", k.first, k.second, p.offered,
                    p.passed, p.contacts);
        first = false;
      }
      std::printf("]");
    }
    std::printf("}\n");
    mj_deleteData(e);
    mj_deleteModel(v);
    mj_deleteModel(m);
  } catch (const std::exception &ex) {
    std::fprintf(stderr, "collision_profile: %s\n", ex.what());
    return 1;
  }
  return 0;
}
