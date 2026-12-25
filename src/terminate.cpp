// The built-in application stops (docs/outcomes.md, E6): ContactStop and RegionStop, written with
// the public Terminate interface only, as a downstream callback is.
#include "mj_franka/terminate.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "mj_franka/model.hpp"
#include "trace_rows.hpp"

namespace mj_franka {

// The bodies trace group's own functions, so a callback sees the point those rows report.
BodyPose StepView::body(int body_id) const noexcept {
  BodyPose p;
  if (body_id < 0 || body_id >= model->nbody || !scratch_) {
    p.pos.fill(std::numeric_limits<double>::quiet_NaN());
    p.quat.fill(std::numeric_limits<double>::quiet_NaN());
    return p;
  }
  if (!posed_) {
    detail::pose_bodies(model, data, scratch_);
    posed_ = true;
  }
  double v[kBodyValues];
  detail::body_values(model, scratch_, body_id, v);
  for (int i = 0; i < 3; ++i) p.pos[size_t(i)] = v[i];
  for (int i = 0; i < 4; ++i) p.quat[size_t(i)] = v[3 + i];
  return p;
}

namespace {
void check_reason(int reason) {
  if (reason < 1)
    throw std::invalid_argument("a stop's reason must be at least 1, not " +
                                std::to_string(reason));
}
}  // namespace

ContactStop::ContactStop(const mjModel *model, std::span<const int> a, std::span<const int> b,
                         int reason, bool every_step)
    : side_(size_t(model->ngeom), 0), reason_(reason), every_step_(every_step),
      model_id_(mj_franka::model_id(model)) {
  check_reason(reason);
  if (a.empty() || b.empty())
    throw std::invalid_argument("a contact stop needs at least one geom on each side");
  for (int pass = 0; pass < 2; ++pass)
    for (int g : pass == 0 ? a : b) {
      if (g < 0 || g >= model->ngeom)
        throw std::invalid_argument("geom " + std::to_string(g) + " is not a geom of the model (" +
                                    std::to_string(model->ngeom) + " geoms)");
      side_[size_t(g)] |= static_cast<unsigned char>(1u << pass);
    }
}

std::unique_ptr<Terminate> ContactStop::clone() const {
  return std::make_unique<ContactStop>(*this);
}

int ContactStop::check(const StepView &v) noexcept {
  const mjData *d = v.data;
  for (int c = 0; c < d->ncon; ++c) {
    const unsigned g1 = side_[size_t(d->contact[c].geom[0])], g2 = side_[size_t(d->contact[c].geom[1])];
    if (((g1 & 1u) && (g2 & 2u)) || ((g1 & 2u) && (g2 & 1u))) return reason_;
  }
  return 0;
}

RegionStop::RegionStop(const mjModel *model, int body, const std::array<double, 3> &lower,
                       const std::array<double, 3> &upper, int reason, bool every_step)
    : body_(body), lower_(lower), upper_(upper), reason_(reason), every_step_(every_step),
      model_id_(mj_franka::model_id(model)) {
  check_reason(reason);
  if (body < 0 || body >= model->nbody)
    throw std::invalid_argument("body " + std::to_string(body) + " is not a body of the model (" +
                                std::to_string(model->nbody) + " bodies)");
  for (int i = 0; i < 3; ++i) {
    if (std::isnan(lower[size_t(i)]) || std::isnan(upper[size_t(i)]))
      throw std::invalid_argument("a region's bounds cannot be NaN");
    if (lower[size_t(i)] > upper[size_t(i)])
      throw std::invalid_argument("a region's lower bound is above its upper bound on axis " +
                                  std::to_string(i));
  }
}

std::unique_ptr<Terminate> RegionStop::clone() const {
  return std::make_unique<RegionStop>(*this);
}

int RegionStop::check(const StepView &v) noexcept {
  const BodyPose p = v.body(body_);
  for (int i = 0; i < 3; ++i)
    if (!(p.pos[size_t(i)] >= lower_[size_t(i)] && p.pos[size_t(i)] <= upper_[size_t(i)]))
      return 0;
  return reason_;
}

}  // namespace mj_franka
