#include "mj_franka/model.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "config_checks.hpp"

namespace mj_franka {

namespace {
int id(const mjModel *m, mjtObj type, const std::string &name, const char *what) {
  const int i = mj_name2id(m, type, name.c_str());
  if (i < 0) throw std::invalid_argument(std::string("no ") + what + " named '" + name + "'");
  return i;
}

struct Fnv {
  std::uint64_t h = 1469598103934665603ull;
  void bytes(const void *p, size_t n) {
    const auto *c = static_cast<const unsigned char *>(p);
    for (size_t i = 0; i < n; ++i) h = (h ^ c[i]) * 1099511628211ull;
  }
  template <class T>
  void value(const T &v) { bytes(&v, sizeof v); }
  void text(const std::string &s) {
    value(s.size());
    bytes(s.data(), s.size());
  }
  template <class T, size_t N>
  void array(const std::array<T, N> &a) {
    for (const auto &v : a) {
      if constexpr (std::is_same_v<T, std::string>) text(v);
      else value(v);
    }
  }
};

std::uint64_t hash_model(const mjModel *m) {
  std::vector<unsigned char> buf(mj_sizeModel(m));
  mj_saveModel(m, nullptr, buf.data(), static_cast<int>(buf.size()));
  Fnv f;
  f.bytes(buf.data(), buf.size());
  return f.h;
}

std::uint64_t hash_config(const PandaConfig &c) {
  Fnv f;
  f.text(c.robot);
  f.array(c.joints), f.array(c.actuators), f.array(c.fingers), f.value(c.grasp_force);
  f.value(c.tick), f.value(c.substeps), f.value(c.mapping), f.value(c.interpolate);
  f.value(c.feedforward);
  f.value(c.reflex), f.text(c.reflex_site), f.array(c.reflex_thresholds), f.value(c.limits);
  f.array(c.max_velocity), f.array(c.max_acceleration), f.array(c.max_jerk);
  f.array(c.max_torque), f.value(c.max_torque_rate);
  // A zero reflex_offset is no offset: hashed only when set, so every config without one keeps
  // the config_id it had before the field existed (#131).
  if (c.reflex_offset[0] != 0.0 || c.reflex_offset[1] != 0.0 || c.reflex_offset[2] != 0.0)
    f.array(c.reflex_offset);
  return f.h;
}
}  // namespace

std::uint64_t model_id(const mjModel *model) { return hash_model(model); }

PandaModel::PandaModel(const mjModel *model, PandaConfig config) : m_(model), c_(std::move(config)) {
  if (!m_) throw std::invalid_argument("no model");
  if (c_.robot != "panda" && c_.robot != "fr3")
    throw std::invalid_argument("unknown robot profile '" + c_.robot + "' (panda or fr3)");
  // A model that names its robot (the packaged FR3's text "mj_franka.robot") takes only that
  // profile; an unnamed model (a caller's scene, the packaged Panda) takes either.
  if (const int t = mj_name2id(m_, mjOBJ_TEXT, "mj_franka.robot"); t >= 0) {
    const std::string robot(m_->text_data + m_->text_adr[t]);
    if (robot != c_.robot)
      throw std::invalid_argument("the model is the " + robot + "'s, the profile the " +
                                  c_.robot + "'s");
  }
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
    // An unlimited joint or control has no bound; its range fields are then meaningless.
    constexpr double inf = std::numeric_limits<double>::infinity();
    const bool ctrl_limited = m_->actuator_ctrllimited[a];
    ctrl_lo[j] = ctrl_limited ? m_->actuator_ctrlrange[2 * a] : -inf;
    ctrl_hi[j] = ctrl_limited ? m_->actuator_ctrlrange[2 * a + 1] : inf;
    joint_lo[j] = m_->jnt_limited[jnt] ? m_->jnt_range[2 * jnt] : -inf;
    joint_hi[j] = m_->jnt_limited[jnt] ? m_->jnt_range[2 * jnt + 1] : inf;
    if (c_.mapping == TargetMapping::kAffine && !(gain[j] != 0.0))
      throw std::invalid_argument("actuator '" + c_.actuators[j] +
                                  "' has zero gain, which the affine target mapping divides by");
  }
  const bool hand = !c_.fingers[0].empty() || !c_.fingers[1].empty();
  for (int i = 0; i < 2; ++i)
    fingers[i] = hand ? id(m_, mjOBJ_ACTUATOR, c_.fingers[i], "finger actuator") : -1;
  if (hand && !(std::isfinite(c_.grasp_force) && c_.grasp_force >= 0))
    throw std::invalid_argument("grasp_force must be finite and >= 0 N, got " +
                                std::to_string(c_.grasp_force));
  for (int i = 0; hand && i < 2; ++i) {
    const int a = fingers[i];
    const double f = -c_.grasp_force / 2;
    if (m_->actuator_ctrllimited[a] &&
        (f < m_->actuator_ctrlrange[2 * a] || f > m_->actuator_ctrlrange[2 * a + 1]))
      throw std::invalid_argument(
          "grasp_force " + std::to_string(c_.grasp_force) + " N (the total, " +
          std::to_string(-f) + " N per finger) exceeds finger actuator '" + c_.fingers[i] +
          "''s ctrlrange [" + std::to_string(m_->actuator_ctrlrange[2 * a]) + ", " +
          std::to_string(m_->actuator_ctrlrange[2 * a + 1]) + "]");
  }
  if (c_.reflex) reflex_site = id(m_, mjOBJ_SITE, c_.reflex_site, "reflex site");
  for (double x : c_.reflex_offset)
    if (!std::isfinite(x)) throw std::invalid_argument("reflex_offset must be finite");
  detail::check_limits(c_);
  config_id_ = hash_config(c_);
  nint_ = mj_stateSize(m_, mjSTATE_INTEGRATION);
}

std::uint64_t PandaModel::model_id() const {
  std::call_once(model_id_once_, [this] { model_id_ = hash_model(m_); });
  return model_id_;
}

}  // namespace mj_franka
