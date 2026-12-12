// A native extension built against an installed mj-franka wheel (docs/cpp.md), loaded into a
// Python process that has already imported mj_franka: check.py builds it with only the wheel's
// files (mj_franka.get_include(), get_library(), the mujoco wheel) and calls it through ctypes.
//
//   mjf_consumer_mujoco_library()  the file of the MuJoCo library this code calls
//   mjf_consumer_trace(...)        a fixed controller trace, for comparison with Python's
#include <mj_franka/controller.hpp>

#include <dlfcn.h>

#include <algorithm>
#include <cstdio>

namespace mjf = mj_franka;

extern "C" {

const char *mjf_consumer_mujoco_library() {
  Dl_info info{};
  return dladdr(reinterpret_cast<void *>(&mj_step), &info) ? info.dli_fname : nullptr;
}

// The arm and examples/downstream/press.cpp's table, 1.2 cm below the fingertips at home. From
// the home keyframe, joint 2's target rises by 0.002 rad a tick for `press` ticks, into the
// table, then holds for `hold`, ending early on the tick the reflex stops the arm. Per tick, out gets qpos[0:7], qvel[0:7] and the tick's reflex flag (15
// doubles); then the controller's saved state (mj_franka::kStateSize doubles). Returns the ticks
// run, or -1 if the model does not load.
int mjf_consumer_trace(const char *xml, int fr3, int press, int hold, double *out) {
  char err[1000] = "";
  mjSpec *spec = mj_parseXML(xml, nullptr, err, sizeof err);
  if (!spec) {
    std::fprintf(stderr, "%s\n", err);
    return -1;
  }
  mjsGeom *table = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
  table->type = mjGEOM_BOX;
  table->size[0] = 0.2, table->size[1] = 0.2, table->size[2] = 0.245;
  table->pos[0] = 0.55, table->pos[1] = 0.0, table->pos[2] = 0.245;
  mjModel *m = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  if (!m) return -1;
  int n = 0;
  {
    const mjf::PandaModel panda(m, fr3 ? mjf::PandaConfig::fr3() : mjf::PandaConfig::panda());
    mjData *d = mj_makeData(m);
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    mjf::Controller c(panda);
    double q[7];
    std::copy(d->qpos, d->qpos + 7, q);
    c.reset(q);
    for (; n < press + hold; ++n) {
      if (n < press) q[1] += 0.002;
      const bool reflex = c.tick(d, q).reflex;
      double *row = out + 15 * n;
      std::copy(d->qpos, d->qpos + 7, row);
      std::copy(d->qvel, d->qvel + 7, row + 7);
      row[14] = reflex;
      if (reflex) {  // the controller has stopped; a further tick throws
        ++n;
        break;
      }
    }
    c.save(out + 15 * n);
    mj_deleteData(d);
  }
  mj_deleteModel(m);
  return n;
}

}  // extern "C"
