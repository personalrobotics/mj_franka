// The terminal record's arithmetic (docs/outcomes.md), compiled with this library's flags
// (-ffp-contract=off, no fast-math): see outcome.hpp.
#include "outcome.hpp"

#include <algorithm>
#include <cmath>
#include <utility>
#include <cstring>

#include "panda_kinematics.hpp"

namespace mj_franka::detail {

namespace pk = panda_kinematics;

std::vector<char> arm_bodies(const PandaModel &panda) {
  const mjModel *m = panda.model();
  const int first = m->jnt_bodyid[m->actuator_trnid[2 * panda.actuators[0]]];  // link1
  std::vector<char> arm(m->nbody, 0);
  for (int b = 1; b < m->nbody; ++b) {
    int a = b;
    while (a > 0 && a != first) a = m->body_parentid[a];
    arm[b] = a == first;
  }
  return arm;
}

std::array<double, 16> pose(const PandaModel &panda, const mjData *d,
                            const std::array<double, 16> &F_T_EE) {
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
  return pk::to_array(pk::forward(q, pk::from_array(F_T_EE)));
}

bool arm_contact(const mjModel *m, const mjData *d, const std::vector<char> &arm) {
  for (int c = 0; c < d->ncon; ++c)
    if (arm[m->geom_bodyid[d->contact[c].geom[0]]] || arm[m->geom_bodyid[d->contact[c].geom[1]]])
      return true;
  return false;
}

void write_outcome(const PandaModel &panda, const mjData *d, const std::vector<char> &arm,
                   const std::array<double, 16> &F_T_EE, const std::array<double, 13> &load,
                   const char *message, RolloutOutcome &out) {
  out.time = d->time;
  for (int j = 0; j < 7; ++j) {
    out.q[j] = d->qpos[panda.qadr[j]];
    out.dq[j] = d->qvel[panda.dadr[j]];
  }
  out.O_T_EE = pose(panda, d, F_T_EE);
  out.load = load;
  out.arm_contact = arm_contact(panda.model(), d, arm);
  out.app_reason = 0;  // the kernel sets a callback's code and the cause after this
  write_cause(StopCause{}, out);
  const size_t n = message ? std::min(std::strlen(message), sizeof out.message - 1) : 0;
  if (n) std::memcpy(out.message, message, n);
  std::memset(out.message + n, 0, sizeof out.message - n);
}

StopCause reflex_cause(const PandaConfig &config, const std::array<double, 13> &load) {
  for (int i = 0; i < 13; ++i)
    if (std::abs(load[i]) / config.reflex_thresholds[i] > 1.0)
      return StopCause{RolloutCause::kReflex, i, load[i] / config.reflex_thresholds[i]};
  return StopCause{RolloutCause::kReflex};
}

StopCause limit_cause(const LimitUse &u) {
  using C = RolloutCause;
  const std::array<std::pair<C, const std::array<double, 7> *>, 6> groups{{
      {C::kLimitReferenceVelocity, &u.reference_velocity},
      {C::kLimitReferenceAcceleration, &u.reference_acceleration},
      {C::kLimitReferenceJerk, &u.reference_jerk},
      {C::kLimitTorque, &u.torque},
      {C::kLimitTorqueRate, &u.torque_rate},
      {C::kLimitMeasuredVelocity, &u.measured_velocity},
  }};
  StopCause out{C::kLimitReferenceVelocity, 0, -1.0};
  for (const auto &[cause, terms] : groups)
    for (int j = 0; j < 7; ++j)
      if ((*terms)[j] > out.value) out = StopCause{cause, j, (*terms)[j]};
  return out;
}

StopCause stop_force_cause(const std::array<double, 13> &load) {
  const double *f = load.data() + 7;
  return StopCause{RolloutCause::kStopForce, -1, std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2])};
}

void restore_world(const mjModel *m, mjData *d, std::span<const double> world) {
  mj_resetData(m, d);
  mj_setState(m, d, world.data(), mjSTATE_INTEGRATION);
  mj_forward(m, d);
}

void parent_outcome(const PandaModel &panda, mjData *d, std::span<const double> world,
                    const std::vector<char> &arm, const std::array<double, 16> &F_T_EE,
                    RolloutOutcome &out) {
  restore_world(panda.model(), d, world);
  write_outcome(panda, d, arm, F_T_EE, std::array<double, 13>{}, nullptr, out);
}

}  // namespace mj_franka::detail
