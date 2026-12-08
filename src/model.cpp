#include "mj_franka/model.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace mj_franka {

namespace {
int id(const mjModel *m, mjtObj type, const std::string &name, const char *what) {
  const int i = mj_name2id(m, type, name.c_str());
  if (i < 0) throw std::invalid_argument(std::string("no ") + what + " named '" + name + "'");
  return i;
}
}  // namespace

PandaModel::PandaModel(const mjModel *model, PandaConfig config) : m_(model), c_(std::move(config)) {
  if (!m_) throw std::invalid_argument("no model");
  if (c_.substeps < 1 || std::abs(c_.substeps * m_->opt.timestep - c_.tick) > 1e-12)
    throw std::invalid_argument("a tick must be substeps physics steps of the model's timestep");
  for (int j = 0; j < 7; ++j) {
    const int jnt = id(m_, mjOBJ_JOINT, c_.joints[j], "joint");
    if (m_->jnt_type[jnt] != mjJNT_HINGE)
      throw std::invalid_argument("arm joint '" + c_.joints[j] + "' is not a hinge");
    qadr[j] = m_->jnt_qposadr[jnt];
    dadr[j] = m_->jnt_dofadr[jnt];
    const int a = id(m_, mjOBJ_ACTUATOR, c_.actuators[j], "actuator");
    if (m_->actuator_trntype[a] != mjTRN_JOINT || m_->actuator_trnid[2 * a] != jnt)
      throw std::invalid_argument("actuator '" + c_.actuators[j] + "' does not drive joint '" +
                                  c_.joints[j] + "'");
    actuators[j] = a;
    gain[j] = m_->actuator_gainprm[a * mjNGAIN];
    bias0[j] = m_->actuator_biasprm[a * mjNBIAS];
    bias1[j] = m_->actuator_biasprm[a * mjNBIAS + 1];
    gear[j] = m_->actuator_gear[6 * a];
    ctrl_lo[j] = m_->actuator_ctrlrange[2 * a];
    ctrl_hi[j] = m_->actuator_ctrlrange[2 * a + 1];
    joint_lo[j] = m_->jnt_range[2 * jnt];
    joint_hi[j] = m_->jnt_range[2 * jnt + 1];
  }
  const bool hand = !c_.fingers[0].empty() || !c_.fingers[1].empty();
  for (int i = 0; i < 2; ++i)
    fingers[i] = hand ? id(m_, mjOBJ_ACTUATOR, c_.fingers[i], "finger actuator") : -1;
  if (c_.reflex) reflex_site = id(m_, mjOBJ_SITE, c_.reflex_site, "reflex site");
}

}  // namespace mj_franka
