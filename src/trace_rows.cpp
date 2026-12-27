#include "trace_rows.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace mj_franka::detail {

namespace {
constexpr const char *kNames[kTraceGroups] = {"t",       "q",    "dq",  "ee",      "ee_rotation",
                                              "contact", "load", "tau", "command", "desired",
                                              "bodies"};
}  // namespace

const char *group_name(TraceGroup g) { return kNames[unsigned(g)]; }

TraceLayout trace_layout(const char *kernel, TraceColumns columns, int command, int desired,
                         bool tau, int nbodies) {
  const int widths[kTraceGroups] = {1, 7, 7, 3, 9, 1, 13, tau ? 7 : 0, command, desired,
                                    kBodyValues * nbodies};
  if (columns >> kTraceGroups)
    throw std::invalid_argument("a trace's columns name no group beyond bodies");
  TraceLayout out;
  for (int g = 0; g < kTraceGroups; ++g) {
    if (!(columns & (1u << g))) continue;
    if (widths[g] == 0)
      throw std::invalid_argument(g == int(TraceGroup::kBodies)
                                      ? std::string("the bodies group needs bodies")
                                      : std::string(kernel) + "'s trace has no " + kNames[g] +
                                            " group");
    out.offset[g] = out.row;
    out.width[g] = widths[g];
    out.row += widths[g];
  }
  return out;
}

void check_bodies(const mjModel *m, std::span<const int> bodies) {
  for (int b : bodies)
    if (b < 0 || b >= m->nbody)
      throw std::invalid_argument("body " + std::to_string(b) + " is not a body of the model (" +
                                  std::to_string(m->nbody) + " bodies)");
}

void pose_bodies(const mjModel *m, const mjData *src, mjData *kin) {
  if (src != kin) {
    std::copy(src->qpos, src->qpos + m->nq, kin->qpos);
    std::copy(src->qvel, src->qvel + m->nv, kin->qvel);
    std::copy(src->mocap_pos, src->mocap_pos + 3 * m->nmocap, kin->mocap_pos);
    std::copy(src->mocap_quat, src->mocap_quat + 4 * m->nmocap, kin->mocap_quat);
  }
  // mj_objectVelocity reads cvel (mj_comVel), expressed about subtree_com (mj_comPos).
  mj_kinematics(m, kin);
  mj_comPos(m, kin);
  mj_comVel(m, kin);
}

void body_values(const mjModel *m, const mjData *kin, int b, double *out) {
  std::copy(kin->xpos + 3 * b, kin->xpos + 3 * b + 3, out);
  std::copy(kin->xquat + 4 * b, kin->xquat + 4 * b + 4, out + 3);
  // The body frame's (xpos, xquat): mjOBJ_XBODY, not mjOBJ_BODY (the inertial frame, at the
  // center of mass). World axes (flg_local 0); angular, then linear at the origin.
  mjtNum vel[6];
  mj_objectVelocity(m, kin, mjOBJ_XBODY, b, vel, 0);
  std::copy(vel + 3, vel + 6, out + 7);
  std::copy(vel, vel + 3, out + 10);
}

void body_block(const mjModel *m, const mjData *src, mjData *kin, std::span<const int> bodies,
                double *out) {
  pose_bodies(m, src, kin);
  for (int b : bodies) {
    body_values(m, kin, b, out);
    out += kBodyValues;
  }
}

void write_row(const TraceLayout &L, const PandaModel &panda, const mjData *d, mjData *kin,
               const std::vector<char> &arm, std::span<const int> bodies, const RowValues &v,
               double *row) {
  using G = TraceGroup;
  if (L.has(G::kT)) row[L.at(G::kT)] = v.t;
  if (L.has(G::kQ)) std::copy(v.q->begin(), v.q->end(), row + L.at(G::kQ));
  if (L.has(G::kDq))
    for (int j = 0; j < 7; ++j) row[L.at(G::kDq) + j] = d->qvel[panda.dadr[j]];
  if (L.has(G::kEe)) std::copy(v.pose->begin() + 12, v.pose->begin() + 15, row + L.at(G::kEe));
  if (L.has(G::kEeRotation))
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) row[L.at(G::kEeRotation) + 3 * r + c] = (*v.pose)[4 * c + r];
  if (L.has(G::kContact)) {
    const mjModel *m = panda.model();
    bool contact = false;
    for (int j = 0; j < d->ncon && !contact; ++j)
      contact = arm[m->geom_bodyid[d->contact[j].geom[0]]] ||
                arm[m->geom_bodyid[d->contact[j].geom[1]]];
    row[L.at(G::kContact)] = contact ? 1.0 : 0.0;
  }
  if (L.has(G::kLoad)) std::copy(v.load->begin(), v.load->end(), row + L.at(G::kLoad));
  if (L.has(G::kTau)) std::copy(v.tau, v.tau + 7, row + L.at(G::kTau));
  if (L.has(G::kCommand))
    std::copy(v.command, v.command + L.width[unsigned(G::kCommand)], row + L.at(G::kCommand));
  if (L.has(G::kDesired))
    std::copy(v.desired, v.desired + L.width[unsigned(G::kDesired)], row + L.at(G::kDesired));
  if (L.has(G::kBodies)) body_block(panda.model(), d, kin, bodies, row + L.at(G::kBodies));
}

}  // namespace mj_franka::detail
