// examples/branch_again.py in C++, against the installed package (docs/rollout.md): branch,
// choose, branch again, with Pool (joint targets per 10 ms tick) and ImpedancePool (Cartesian
// impedance per 1 ms) behind one contract. From a parent in contact with a table, each kernel
// runs a batch with a zero-period "stay" candidate, the application picks a child among those
// that may be branched from (mj_franka::branchable), and a second batch branches from it. Each
// parent's bytes are unchanged, the chosen path replays bitwise, and a batch whose every press is
// too deep is rejected in full: the application replans, and branching from a stopped child is
// refused.
//
//   branch_again [<model.xml>]
//
// Exits 1 if a check fails.
#include <mj_franka/checkpoint.hpp>
#include <mj_franka/impedance.hpp>
#include <mj_franka/pool.hpp>
#include <mj_franka/rollout.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

int failures = 0;

void check(bool ok, const std::string &what) {
  std::printf("  %s %s\n", ok ? "ok  " : "FAIL", what.c_str());
  if (!ok) ++failures;
}

// The packaged arm and a table whose top is 1.2 cm below the fingertips at home.
mjModel *scene(const char *path) {
  char err[1000] = "";
  mjSpec *spec = mj_parseXML(path, nullptr, err, sizeof(err));
  if (!spec) {
    std::fprintf(stderr, "cannot load %s: %s\n", path, err);
    return nullptr;
  }
  mjsGeom *table = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(table->element, "table");
  table->type = mjGEOM_BOX;
  table->size[0] = 0.2, table->size[1] = 0.2, table->size[2] = 0.245;
  table->pos[0] = 0.55, table->pos[1] = 0.0, table->pos[2] = 0.245;
  mjModel *m = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  return m;
}

void home(const mjModel *m, mjData *d) {
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
}

// The application's rule: the highest score among the children that may be branched from; -1
// when every candidate was rejected.
int choose(const std::vector<mjf::RolloutResult> &res, const std::vector<double> &score) {
  int best = -1;
  for (size_t i = 0; i < res.size(); ++i)
    if (mjf::branchable(res[i].status) && (best < 0 || score[i] > score[best]))
      best = static_cast<int>(i);
  return best;
}

void print(const char *what, const std::vector<mjf::RolloutResult> &res) {
  std::printf("  %s", what);
  for (const auto &r : res) std::printf(" %s", mjf::to_string(r.status));
  std::printf("\n");
}

double ramp(int n, int k) {
  return (1.0 - std::cos(std::numbers::pi * std::min(1.0, (k + 1) / double(n)))) / 2.0;
}

// Per candidate (joint, offset): a cosine ramp from q to q + offset over half the ticks.
std::vector<double> joint_targets(const double *q, const std::vector<std::pair<int, double>> &moves,
                                  int ticks) {
  std::vector<double> out(moves.size() * ticks * 7);
  for (size_t i = 0; i < moves.size(); ++i)
    for (int k = 0; k < ticks; ++k) {
      double *t = out.data() + (i * ticks + k) * 7;
      std::copy(q, q + 7, t);
      t[moves[i].first] += moves[i].second * ramp(ticks / 2, k);
    }
  return out;
}

// Per candidate (dx, dy, dz): a cosine ramp from T0 (column-major) over half the periods.
std::vector<double> cartesian_targets(const double *T0, const std::vector<std::array<double, 3>> &moves,
                                      int periods) {
  std::vector<double> out(moves.size() * periods * 16);
  for (size_t i = 0; i < moves.size(); ++i)
    for (int k = 0; k < periods; ++k) {
      double *t = out.data() + (i * periods + k) * 16;
      std::copy(T0, T0 + 16, t);
      for (int a = 0; a < 3; ++a) t[12 + a] += ramp(periods / 2, k) * moves[i][a];
    }
  return out;
}

void pool_part(const mjModel *m, const mjf::PandaModel &panda) {
  std::printf("Pool: joint targets, 10 ms ticks\n");
  mjData *d = mj_makeData(m);
  home(m, d);
  mjf::Controller controller(panda);
  double q[7];
  std::copy(d->qpos, d->qpos + 7, q);
  controller.reset(q);
  const int table = mj_name2id(m, mjOBJ_GEOM, "table");
  auto touching = [&] {
    for (int i = 0; i < d->ncon; ++i)
      if (d->contact[i].geom[0] == table || d->contact[i].geom[1] == table) return true;
    return false;
  };
  auto tick = [&] {
    controller.tick(d, q);
    controller.limit_use(d);  // the limit monitor advances with every tick
  };
  while (!touching()) q[1] += 0.0002, tick();  // creep joint 2 down until the fingertips touch
  for (int k = 0; k < 20; ++k) tick();
  const mjf::Checkpoint parent = mjf::Checkpoint::capture(panda, d, controller);
  const mjf::Checkpoint before = parent;
  mjf::Pool pool(panda, 4);
  constexpr int T = 100;

  std::vector<double> depths = {0.0};  // rad past contact on joint 2
  std::vector<std::pair<int, double>> presses = {{1, 0.0}};
  for (int i = 0; i < 7; ++i) depths.push_back(0.006 * (i + 1)), presses.push_back({1, depths.back()});
  const int n = static_cast<int>(depths.size());
  const std::vector<double> t1 = joint_targets(q, presses, T);
  std::vector<int> p1(n, T);
  p1[0] = 0;  // stay
  std::vector<mjf::Checkpoint> children(n);
  std::vector<mjf::RolloutResult> res(n);
  pool.rollout(parent, t1.data(), T * 7, p1.data(), n, children, res.data());
  print("presses", res);
  check(children[0] == parent && res[0].status == mjf::RolloutStatus::kComplete &&
            res[0].periods == 0,
        "the zero-period candidate's child is its parent");
  const int best = choose(res, depths);  // the deepest press that may be branched from
  check(best > 0, "a press may be branched from (chosen: " + std::to_string(best) + ")");
  if (best < 0) return;

  const std::vector<double> sweeps = {0.0, -0.04, -0.02, 0.02, 0.04};
  std::vector<std::pair<int, double>> sweep_moves;
  for (double s : sweeps) sweep_moves.push_back({0, s});
  const double *q2 = t1.data() + (best * T + T - 1) * 7;
  const std::vector<double> t2 = joint_targets(q2, sweep_moves, T);
  const int n2 = static_cast<int>(sweeps.size());
  std::vector<int> p2(n2, T);
  p2[0] = 0;
  std::vector<mjf::Checkpoint> children2(n2);
  std::vector<mjf::RolloutResult> res2(n2);
  pool.rollout(children[best], t2.data(), T * 7, p2.data(), n2, children2, res2.data());
  print("sweeps", res2);
  std::vector<double> width;
  for (double s : sweeps) width.push_back(std::abs(s));
  const int best2 = choose(res2, width);  // the widest sweep that may be branched from
  check(best2 >= 0, "a sweep may be branched from (chosen: " + std::to_string(best2) + ")");
  check(parent == before, "the first parent's bytes are unchanged");

  // the chosen path on one controller: restore the parent, run, capture; then continue
  mjf::Controller replay(panda);
  parent.restore(panda, d, replay);
  replay.run(d, t1.data() + best * T * 7, p1[best], [](const mjData *) { return 0; });
  const mjf::Checkpoint one = mjf::Checkpoint::capture(panda, d, replay);
  check(one == children[best], "the chosen press replays bitwise");
  if (best2 >= 0) {
    one.restore(panda, d, replay);
    replay.run(d, t2.data() + best2 * T * 7, p2[best2], [](const mjData *) { return 0; });
    check(mjf::Checkpoint::capture(panda, d, replay) == children2[best2],
          "the chosen sweep replays bitwise");
  }

  // all rejected: every press too deep, every candidate stopped
  const std::vector<double> deep = {0.08, 0.1, 0.12, 0.14};
  std::vector<std::pair<int, double>> deep_moves;
  for (double z : deep) deep_moves.push_back({1, z});
  const std::vector<double> t3 = joint_targets(q, deep_moves, T);
  const int n3 = static_cast<int>(deep.size());
  std::vector<int> p3(n3, T);
  std::vector<mjf::Checkpoint> children3(n3);
  std::vector<mjf::RolloutResult> res3(n3);
  pool.rollout(parent, t3.data(), T * 7, p3.data(), n3, children3, res3.data());
  print("deep presses", res3);
  check(choose(res3, deep) < 0, "every deep press was rejected: replan, do not branch");
  bool refused = false;
  try {
    pool.rollout(children3[0], t2.data(), T * 7, p2.data(), n2, children2, res2.data());
  } catch (const std::invalid_argument &e) {
    refused = std::string(e.what()).find("cannot be branched from") != std::string::npos;
  }
  check(refused, "branching from a stopped child is refused");
  mj_deleteData(d);
}

void impedance_part(const mjModel *m, const mjf::PandaModel &panda) {
  std::printf("ImpedancePool: Cartesian impedance, 1 ms periods\n");
  const mjf::ImpedanceConfig config;
  mjData *d = mj_makeData(m);
  home(m, d);
  mjf::CartesianImpedance ci(panda, config);
  ci.start(d);
  std::array<double, 7> q0;
  std::copy(d->qpos, d->qpos + 7, q0.begin());
  const std::array<double, 16> T0 = ci.forward(q0);
  const std::vector<double> press = cartesian_targets(T0.data(), {{0, 0, -0.02}}, 2000);
  for (int k = 0; k < 2000; ++k) ci.step(d, press.data() + 16 * k);  // 8 mm into the table
  const mjf::Checkpoint parent = ci.capture(d);
  const mjf::Checkpoint before = parent;
  mjf::ImpedancePool pool(panda, config, 4);
  constexpr int P = 1000;

  const double *base = press.data() + 16 * 1999;
  const std::vector<std::array<double, 3>> moves = {{0, 0, 0},    {0.01, 0, 0}, {0.02, 0, 0},
                                                    {0.03, 0, 0}, {0.04, 0, 0}, {0, 0, -0.15}};
  const int n = static_cast<int>(moves.size());
  const std::vector<double> t1 = cartesian_targets(base, moves, P);
  std::vector<int> p1(n, P);
  p1[0] = 0;
  std::vector<mjf::Checkpoint> children(n);
  std::vector<mjf::RolloutResult> res(n);
  pool.rollout(parent, t1.data(), 16 * P, p1.data(), n, children, res.data());
  print("slides", res);
  check(children[0] == parent && res[0].periods == 0,
        "the zero-period candidate's child is its parent");
  check(res[n - 1].status == mjf::RolloutStatus::kReflex, "the deep press met the reflex");
  std::vector<double> slide;
  for (const auto &mv : moves) slide.push_back(mv[0]);
  const int best = choose(res, slide);  // the longest slide that may be branched from
  check(best > 0, "a slide may be branched from (chosen: " + std::to_string(best) + ")");
  if (best < 0) return;

  const std::vector<double> t2 =
      cartesian_targets(t1.data() + 16 * (best * P + P - 1), {{0, 0, 0}, {0, -0.02, 0}, {0, 0.02, 0}}, P);
  std::vector<int> p2(3, P);
  p2[0] = 0;
  std::vector<mjf::Checkpoint> children2(3);
  std::vector<mjf::RolloutResult> res2(3);
  pool.rollout(children[best], t2.data(), 16 * P, p2.data(), 3, children2, res2.data());
  print("slides along y", res2);
  const int best2 = choose(res2, {0.0, 0.02, 0.02});
  check(best2 >= 0, "a y slide may be branched from (chosen: " + std::to_string(best2) + ")");
  check(parent == before, "the first parent's bytes are unchanged");

  mjf::CartesianImpedance replay(panda, config);
  replay.restore(d, parent);
  for (int k = 0; k < p1[best]; ++k) replay.step(d, t1.data() + 16 * (best * P + k));
  const mjf::Checkpoint one = replay.capture(d);
  check(one == children[best], "the chosen slide replays bitwise");
  if (best2 >= 0) {
    replay.restore(d, one);
    for (int k = 0; k < p2[best2]; ++k) replay.step(d, t2.data() + 16 * (best2 * P + k));
    check(replay.capture(d) == children2[best2], "the chosen y slide replays bitwise");
  }
  mj_deleteData(d);
}

}  // namespace

int main(int argc, char **argv) {
  mjModel *m = scene(argc > 1 ? argv[1] : MJF_PANDA_XML);
  if (!m) return 1;
  {
    const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
    pool_part(m, panda);
    impedance_part(m, panda);
  }
  mj_deleteModel(m);
  std::printf("%s\n", failures ? "FAIL" : "all checks passed");
  return failures ? 1 : 0;
}
