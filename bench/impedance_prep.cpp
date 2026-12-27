// The calibration for ImpedancePool's parallel checks (bench/impedance_prep.md, #153); timing,
// never a test.
//
//   impedance_prep [panda.xml] [workers] [reps]
//
// Prints one JSON line:
// - handoff_s, the median wall time of one Pool::each over `workers` items that do nothing;
// - check_s_per_value, the median per-value time of the serial finiteness loop that
//   ImpedancePool::rollout runs on its targets, over 2^20 finite values;
// - break_even_values, the batch size, in target values, above which checking on the workers
//   is faster: handoff_s / (check_s_per_value * (1 - 1 / workers)), and that per worker.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "mj_franka/pool.hpp"

using namespace mj_franka;

namespace {

double now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

// The kernel's loop (src/impedance.cpp), kept out of line so it is not folded away.
[[gnu::noinline]] int first_nonfinite(const double *t, int count) {
  for (int k = 0; k < count; ++k)
    if (!std::isfinite(t[k])) return k;
  return -1;
}

}  // namespace

int main(int argc, char **argv) {
  const char *xml = argc > 1 && *argv[1] ? argv[1] : MJF_PANDA_XML;
  const int workers = argc > 2 ? std::atoi(argv[2]) : 16;
  const int reps = argc > 3 ? std::atoi(argv[3]) : 2000;
  char error[1000] = "";
  mjModel *m = mj_loadXML(xml, nullptr, error, sizeof error);
  if (!m) {
    std::fprintf(stderr, "FAIL: %s\n", error);
    return 1;
  }
  const PandaModel panda(m, PandaConfig::panda());
  Pool pool(panda, workers);

  std::vector<double> handoff;
  for (int r = 0; r < reps + 100; ++r) {
    const double t0 = now();
    pool.each(workers, [](int, int, mjData *) {});
    if (r >= 100) handoff.push_back(now() - t0);
  }

  constexpr int kValues = 1 << 20;
  std::vector<double> values(kValues, 0.5);
  std::vector<double> check;
  int sink = 0;
  for (int r = 0; r < 50; ++r) {
    const double t0 = now();
    sink += first_nonfinite(values.data(), kValues);
    if (r >= 5) check.push_back((now() - t0) / kValues);
  }

  const double h = median(handoff), c = median(check);
  std::printf("{\"workers\": %d, \"reps\": %d, \"handoff_s\": %.9g, \"handoff_p90_s\": %.9g, "
              "\"check_s_per_value\": %.9g, \"break_even_values\": %.0f, \"break_even_values_per_worker\": %.0f, \"sink\": %d}\n",
              workers, reps, h, [&] {
                std::vector<double> v = handoff;
                std::sort(v.begin(), v.end());
                return v[v.size() * 9 / 10];
              }(), c, h / (c * (1.0 - 1.0 / workers)), h / (c * (workers - 1.0)), sink);
  mj_deleteModel(m);
  return 0;
}
