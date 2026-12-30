// The packaged arm pressing on a table (examples/downstream/press.cpp's scene and approach), for
// the tests that check Pool, Checkpoint and the hardware path on free, contact and
// reflex-terminated edges: branching.cpp, alloc.cpp and hardware.cpp.
//
// The scene is the packaged model with a table whose top is 1.2 cm below the fingertips at home.
// Two parents, each a tick checkpoint of a standalone Controller:
//   free     the arm at home after 20 ticks of holding it, no contact
//   contact  press.cpp's approach: joint 2 down quickly, then creeping until the fingertips touch
//            the table, then 20 ticks of holding
// and 18 edges from each (siblings, edge(parent, i)), 100 ticks long:
//   free     joint 1, 2, 3, 5, 6 or 7 (i % 6) moves by +-0.02 * (i / 6 + 1) rad on a cosine ramp
//            over 50 ticks, then holds, joint 2 only up; no edge reaches the table
//   contact  i < 12: a press of 0.003 * (i / 2 + 1) rad on joint 2 over 50 ticks, then a hold,
//            odd i also sweeping joint 1 by 0.02 rad (the fingertips slide on the table); i >= 12:
//            a press of 0.03 + 0.01 * (i - 12) rad, which from i = 13 the reflex stops on both
//            arms
// Every edge's target rows are finite. TableJudge, the tests' task judgement, stops a tick that
// ends touching the table with the hand more than 8 mm off the x-z plane (code 1): the sliding
// edges that slide that far.
#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/model.hpp"

namespace mjf_scene {

constexpr int kSiblings = 18, kRamp = 50, kTicks = 100;

// The packaged arm at path and press.cpp's table.
inline mjModel *table_scene(const char *path) {
  char err[1000] = "";
  mjSpec *spec = mj_parseXML(path, nullptr, err, sizeof(err));
  if (!spec) throw std::runtime_error(std::string("cannot load ") + path + ": " + err);
  mjsGeom *table = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(table->element, "table");
  table->type = mjGEOM_BOX;
  table->size[0] = 0.2, table->size[1] = 0.2, table->size[2] = 0.245;
  table->pos[0] = 0.55, table->pos[1] = 0.0, table->pos[2] = 0.245;
  mjModel *m = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  if (!m) throw std::runtime_error(std::string("cannot compile the table scene from ") + path);
  return m;
}

// Whether any contact involves the table.
inline bool touching(const mjModel *m, const mjData *d) {
  const int table = mj_name2id(m, mjOBJ_GEOM, "table");
  for (int i = 0; i < d->ncon; ++i)
    if (d->contact[i].geom[0] == table || d->contact[i].geom[1] == table) return true;
  return false;
}

// 1 if the arm touches the table with the hand more than 8 mm off the x-z plane, else 0; safe to
// call concurrently.
struct TableJudge {
  const mjModel *m;
  int hand = mj_name2id(m, mjOBJ_BODY, "hand");
  int operator()(const mjData *d) const {
    return touching(m, d) && std::abs(d->xpos[3 * hand + 1]) > 0.008 ? 1 : 0;
  }
};

// A parent: its checkpoint (extra: its 7 joint targets) and those targets.
struct Parent {
  mj_franka::Checkpoint checkpoint;
  std::vector<double> q;  // 7
};

// The free (contact = false) or the contact parent, from home on a fresh mjData and Controller.
inline Parent parent(const mj_franka::PandaModel &panda, bool contact) {
  const mjModel *m = panda.model();
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  mj_franka::Controller c(panda);
  std::vector<double> q(d->qpos, d->qpos + 7);
  c.reset(q.data());
  auto tick = [&] {
    if (c.tick(d, q.data()).reflex) throw std::runtime_error("the reflex stopped the approach");
    c.limit_use(d);
  };
  if (contact) {
    for (int k = 0; k < 35; ++k) q[1] += 0.001, tick();
    for (int k = 0; k < 30; ++k) tick();
    while (!touching(m, d)) q[1] += 0.0001, tick();
  }
  for (int k = 0; k < 20; ++k) tick();
  if (touching(m, d) != contact)
    throw std::runtime_error(contact ? "the contact parent left the table"
                                     : "the free parent touches the table");
  Parent p{mj_franka::Checkpoint::capture(panda, d, c, q), q};
  mj_deleteData(d);
  return p;
}

// Edge i from parent p (contact: which parent it is): kTicks rows of 7.
inline std::vector<double> edge(const Parent &p, bool contact, int i) {
  std::vector<double> out(kTicks * 7);
  for (int k = 0; k < kTicks; ++k) {
    double *t = out.data() + k * 7;
    std::copy(p.q.begin(), p.q.end(), t);
    const double s = std::min(1.0, (k + 1) / static_cast<double>(kRamp));
    const double r = (1.0 - std::cos(std::numbers::pi * s)) / 2.0;
    if (!contact) {
      t[i % 6 < 3 ? i % 6 : i % 6 + 1] += (i % 2 ? -1.0 : 1.0) * 0.02 * (i / 6 + 1) * r;
    } else if (i < 12) {
      t[1] += 0.003 * (i / 2 + 1) * r;
      if (i % 2) t[0] += 0.02 * r;
    } else {
      t[1] += (0.03 + 0.01 * (i - 12)) * r;
    }
  }
  return out;
}

}  // namespace mjf_scene
