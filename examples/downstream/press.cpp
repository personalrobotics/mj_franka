// examples/press.py in C++, against the installed package (docs/guide.md): press the arm's
// fingertips on a table, capture a contact checkpoint, try eight press depths in one
// Pool::rollout call, replay the deepest press that held library-stepped and caller-stepped,
// and read back the shallowest press the reflex stopped. It prints what press.py prints.
//
//   press [--robot panda|fr3] [<model.xml>]
//
// The robot profile (default panda) selects the configuration and the default model: the
// installed package's (mj_franka_PANDA_XML, mj_franka_FR3_XML).
//
// Exits 1 if a replay differs from the batch's result.
#include <mj_franka/checkpoint.hpp>
#include <mj_franka/pool.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

constexpr int kSiblings = 8, kPress = 50, kHold = 50, kTicks = kPress + kHold;
const char *kStops[] = {"NONE", "REFLEX", "TASK", "LIMIT"};

double depth(int i) { return 0.006 * (i + 1); }

std::string load_name(int i) {
  if (i < 7) return "joint " + std::to_string(i + 1) + " torque";
  const char *axis[] = {"x", "y", "z"};
  return std::string(i < 10 ? "force " : "moment ") + axis[(i - 7) % 3] + " at the grasp site";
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

std::vector<double> world(const mjModel *m, const mjData *d) {
  std::vector<double> s(mj_stateSize(m, mjSTATE_INTEGRATION));
  mj_getState(m, d, s.data(), mjSTATE_INTEGRATION);
  return s;
}

// The replay ends in the batch's child: world and controller state, byte for byte.
bool equals(const mjModel *m, const mjData *d, const mjf::Controller &c,
            const mjf::Checkpoint &child) {
  const std::vector<double> w = world(m, d);
  double block[mjf::kStateSize];
  c.save(block);
  return w.size() == child.world().size() &&
         std::memcmp(w.data(), child.world().data(), w.size() * sizeof(double)) == 0 &&
         std::memcmp(block, child.controller().data(), sizeof(block)) == 0;
}

}  // namespace

int main(int argc, char **argv) {
  std::string robot = "panda";
  const char *path = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--robot") == 0 && i + 1 < argc)
      robot = argv[++i];
    else if (argv[i][0] != '-')
      path = argv[i];
    else
      robot.clear();
  }
  if (robot != "panda" && robot != "fr3") {
    std::fprintf(stderr, "usage: press [--robot panda|fr3] [<model.xml>]\n");
    return 2;
  }
  mjModel *m = scene(path ? path : robot == "fr3" ? MJF_FR3_XML : MJF_PANDA_XML);
  if (!m) return 1;
  const mjf::PandaModel panda(m, robot == "fr3" ? mjf::PandaConfig::fr3()
                                                : mjf::PandaConfig::panda());
  const int table = mj_name2id(m, mjOBJ_GEOM, "table");
  mjData *d = mj_makeData(m);

  // ---- approach: move joint 2 down quickly, then creep until the fingertips touch ----
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  mjf::Controller controller(panda);
  double q[7];
  std::copy(d->qpos, d->qpos + 7, q);
  controller.reset(q);
  auto tick = [&] {
    const bool reflex = controller.tick(d, q).reflex;
    controller.limit_use(d);
    if (reflex) {
      std::fprintf(stderr, "FAIL: the reflex stopped the approach\n");
      std::exit(1);
    }
  };
  auto touching = [&] {
    for (int i = 0; i < d->ncon; ++i)
      if (d->contact[i].geom[0] == table || d->contact[i].geom[1] == table) return true;
    return false;
  };
  for (int k = 0; k < 35; ++k) q[1] += 0.001, tick();
  for (int k = 0; k < 30; ++k) tick();
  while (!touching()) q[1] += 0.0001, tick();
  for (int k = 0; k < 20; ++k) tick();
  double contact[7];
  std::copy(q, q + 7, contact);
  const mjf::Checkpoint cp = mjf::Checkpoint::capture(panda, d, controller);
  std::printf("contact checkpoint at t = %.3f s, joint 2 target %+.4f rad\n", d->time, contact[1]);

  // ---- siblings: one batch call, one press depth each, from the same checkpoint ----
  std::vector<double> targets(kSiblings * kTicks * 7);
  for (int i = 0; i < kSiblings; ++i)
    for (int k = 0; k < kTicks; ++k) {
      double *t = targets.data() + (i * kTicks + k) * 7;
      std::copy(contact, contact + 7, t);
      const double s = std::min(1.0, (k + 1) / static_cast<double>(kPress));
      t[1] = contact[1] + depth(i) * (1.0 - std::cos(std::numbers::pi * s)) / 2.0;
    }
  mjf::Pool pool(panda, 4);
  std::vector<mjf::Checkpoint> children(kSiblings);
  std::vector<mjf::RunResult> results(kSiblings);
  std::vector<int> ticks(kSiblings, kTicks);
  pool.rollout(cp, targets.data(), kTicks * 7, ticks.data(), kSiblings, children, results.data());
  std::printf("%d siblings in one Pool.rollout call:\n", kSiblings);
  std::printf("%12s %7s %6s %14s\n", "depth [rad]", "stop", "ticks", "joint 2 [rad]");
  mjData *child = mj_makeData(m);
  mjf::Controller scratch(panda);
  for (int i = 0; i < kSiblings; ++i) {
    children[i].restore(panda, child, scratch);
    std::printf("%12.3f %7s %6d %14.4f\n", depth(i), kStops[static_cast<int>(results[i].stop)],
                results[i].ticks, child->qpos[1]);
  }

  // ---- select the deepest press that held, and replay it from the checkpoint twice ----
  int best = -1;
  for (int i = 0; i < kSiblings; ++i)
    if (results[i].stop == mjf::Stop::kNone) best = i;  // depths increase with i
  const double *chosen = targets.data() + best * kTicks * 7;

  mjf::Controller replay(panda);
  cp.restore(panda, d, replay);
  replay.run(d, chosen, kTicks, [](const mjData *) { return 0; });  // library-stepped
  const bool library = equals(m, d, replay, children[best]);

  cp.restore(panda, d, replay);
  for (int k = 0; k < kTicks; ++k) {  // caller-stepped: you step physics
    replay.begin_tick(d, chosen + 7 * k);
    for (int s = 0; s < panda.config().substeps; ++s) {
      mj_step1(m, d);
      replay.after_step1(d);
      mj_step2(m, d);
      if (replay.after_step2(d)) break;
    }
    mj_forward(m, d);
    replay.limit_use(d);
  }
  const bool caller = equals(m, d, replay, children[best]);
  std::printf("selected depth %.3f rad; replayed from the checkpoint, the batch's child equals: "
              "library-stepped %s, caller-stepped %s\n",
              depth(best), library ? "True" : "False", caller ? "True" : "False");

  // ---- read the shallowest stopped press back: requested, measured, the reflex event ----
  int stopped = -1;
  for (int i = kSiblings - 1; i >= 0; --i)
    if (results[i].stop == mjf::Stop::kReflex) stopped = i;
  if (stopped < 0) {
    std::fprintf(stderr, "FAIL: no press reached the reflex\n");
    return 1;
  }
  cp.restore(panda, d, replay);
  const double *pressed = targets.data() + stopped * kTicks * 7;
  int k = 0;
  mjf::TickResult r;
  for (; k < kTicks; ++k) {
    r = replay.tick(d, pressed + 7 * k, false);  // stop where the reflex stopped it
    if (r.reflex) break;
    replay.limit_use(d);
  }
  const auto &thresholds = panda.config().reflex_thresholds;
  int worst = 0;
  for (int i = 1; i < 13; ++i)
    if (std::abs(r.load[i]) / thresholds[i] > std::abs(r.load[worst]) / thresholds[worst])
      worst = i;
  std::printf("depth %.3f rad stopped on the reflex in tick %d, physics step %d of %d (batch: "
              "tick %d, step %d)\n",
              depth(stopped), k + 1, r.substeps, panda.config().substeps, results[stopped].ticks,
              results[stopped].stop_substep);
  std::printf("  requested joint 2 %+.4f rad, measured %+.4f rad\n", pressed[7 * k + 1],
              d->qpos[1]);
  std::printf("  reflex use %.3f: %s %+.2f against its threshold %.0f\n", r.reflex_use,
              load_name(worst).c_str(), r.load[worst], thresholds[worst]);
  const bool same = k + 1 == results[stopped].ticks && r.substeps == results[stopped].stop_substep;
  mj_deleteData(child);
  mj_deleteData(d);
  mj_deleteModel(m);
  return library && caller && same ? 0 : 1;
}
