// A packaged model edited with MuJoCo's own model editing API before compiling (issue #119):
// parse the installed MJCF into an mjSpec, set joint2's frictionloss, compile, and drive the arm
// from its keyframe "home": joint 2's target ramps 0.001 rad per tick for 100 ticks, then holds
// for 100. Writes qpos after every tick (float64, ticks x nq) to <out> and prints the model's
// identity. tests/test_model_editing.py does the same through mj_franka.models.spec() and
// requires both to agree bitwise.
//
// Given a .mjb instead (mj_franka.models.export, e.g. of a calibrated model), loads it with
// mj_loadModel and edits nothing: its joint2 frictionloss must already be <frictionloss>.
//
//   spec_edit <model.xml|model.mjb> <panda|fr3> <frictionloss> <out>
#include <mj_franka/controller.hpp>

#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

int main(int argc, char **argv) {
  if (argc != 5) {
    std::fprintf(stderr, "usage: spec_edit <model.xml|model.mjb> <panda|fr3> <frictionloss> <out>\n");
    return 2;
  }
  const std::string robot = argv[2];
  if (robot != "panda" && robot != "fr3") {
    std::fprintf(stderr, "robot must be panda or fr3, not %s\n", robot.c_str());
    return 2;
  }
  const double frictionloss = std::strtod(argv[3], nullptr);
  const std::string file = argv[1];
  char err[1000] = "";
  mjSpec *spec = nullptr;
  mjModel *m = nullptr;
  if (file.size() > 4 && file.compare(file.size() - 4, 4, ".mjb") == 0) {
    m = mj_loadModel(argv[1], nullptr);
    if (!m) {
      std::fprintf(stderr, "cannot load %s\n", argv[1]);
      return 1;
    }
    const int joint = mj_name2id(m, mjOBJ_JOINT, "joint2");
    if (joint < 0 || m->dof_frictionloss[m->jnt_dofadr[joint]] != frictionloss) {
      std::fprintf(stderr, "%s: joint2's frictionloss is not %.17g\n", argv[1], frictionloss);
      return 1;
    }
  } else {
    spec = mj_parseXML(argv[1], nullptr, err, sizeof(err));
    if (!spec) {
      std::fprintf(stderr, "cannot parse %s: %s\n", argv[1], err);
      return 1;
    }
    mjsElement *el = mjs_findElement(spec, mjOBJ_JOINT, "joint2");
    if (!el) {
      std::fprintf(stderr, "no joint named joint2\n");
      return 1;
    }
    mjs_asJoint(el)->frictionloss = frictionloss;
    m = mj_compile(spec, nullptr);
    if (!m) {
      std::fprintf(stderr, "cannot compile: %s\n", mjs_getError(spec));
      return 1;
    }
  }
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  const mj_franka::PandaModel panda(
      m, robot == "panda" ? mj_franka::PandaConfig::panda() : mj_franka::PandaConfig::fr3());
  mj_franka::Controller controller(panda);
  double q[7];
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
  controller.reset(q);
  std::ofstream out(argv[4], std::ios::binary);
  int ticks = 0;
  for (; ticks < 200; ++ticks) {
    if (ticks < 100) q[1] += 0.001;
    const auto &r = controller.tick(d, q);
    out.write(reinterpret_cast<const char *>(d->qpos), m->nq * sizeof(double));
    if (r.reflex) {
      std::fprintf(stderr, "reflex at tick %d\n", ticks + 1);
      return 1;
    }
  }
  std::printf("model_id %016" PRIx64 "; joint2 frictionloss %.17g; %d ticks of qpos (nq %lld) to %s\n",
              panda.model_id(), m->dof_frictionloss[panda.dadr[1]], ticks,
              static_cast<long long>(m->nq), argv[4]);
  mj_deleteData(d);
  mj_deleteModel(m);
  if (spec) mj_deleteSpec(spec);
  return 0;
}
