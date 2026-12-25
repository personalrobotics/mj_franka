// Application termination (docs/outcomes.md, "Application termination", #101): a compiled
// callback that may stop one candidate of a batch with the application's own reason code, after
// any physics step. The robot's own checks always run first and win (docs/outcomes.md, "Robot
// termination"). Every kernel's RolloutResult form takes an optional const Terminate *.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <vector>

namespace mj_franka {

// A body's world pose: position (m) and orientation as a unit quaternion w, x, y, z.
struct BodyPose {
  std::array<double, 3> pos{};
  std::array<double, 4> quat{};
};

// What a callback sees after one physics step of one candidate: valid only during the call,
// everything read-only.
//
// data is the candidate's own mjData after the step, as the control leaves it: qpos, qvel and
// time are integrated, but derived quantities (xpos, xquat, site_xpos, the contact list) may
// still describe the start of the step, the positions MuJoCo integrated from. In particular
// data->contact and data->ncon are the contacts detected at the step's start, the ones whose
// forces this step applied. body() gives a body's pose after integration instead.
class StepView {
 public:
  StepView(const mjModel *model, const mjData *data, mjData *scratch, std::int64_t id,
           int candidate, int period, int step, int steps_per_period) noexcept
      : model(model), data(data), id(id), candidate(candidate), period(period), step(step),
        steps_per_period(steps_per_period), time(data->time), scratch_(scratch) {}

  const mjModel *model;
  const mjData *data;
  std::int64_t id;       // the candidate's stable id (the batch's ids; by default its index)
  int candidate;         // its index in this batch
  int period;            // 0-based period in progress
  int step;              // 1-based physics step within the period
  int steps_per_period;  // Pool: the tick's substeps; the 1 ms kernels: 1
  double time;           // s, data->time

  // body_id's pose after this step's integration: on its first call in a step, mj_kinematics on
  // the worker's own scratch mjData from data's qpos and mocap, cached for the rest of the step.
  // The candidate's own data is never recomputed or written. NaN for an id that is no body.
  BodyPose body(int body_id) const noexcept {
    BodyPose p;
    if (body_id < 0 || body_id >= model->nbody || !scratch_) {
      p.pos.fill(std::numeric_limits<double>::quiet_NaN());
      p.quat.fill(std::numeric_limits<double>::quiet_NaN());
      return p;
    }
    if (!posed_) {
      mjData *k = scratch_;
      for (int i = 0; i < model->nq; ++i) k->qpos[i] = data->qpos[i];
      for (int i = 0; i < 3 * model->nmocap; ++i) k->mocap_pos[i] = data->mocap_pos[i];
      for (int i = 0; i < 4 * model->nmocap; ++i) k->mocap_quat[i] = data->mocap_quat[i];
      mj_kinematics(model, k);
      posed_ = true;
    }
    for (int i = 0; i < 3; ++i) p.pos[size_t(i)] = scratch_->xpos[3 * body_id + i];
    for (int i = 0; i < 4; ++i) p.quat[size_t(i)] = scratch_->xquat[4 * body_id + i];
    return p;
  }

 private:
  mjData *scratch_;
  mutable bool posed_ = false;
};

// An application's stop condition. The caller owns it; it must outlive each rollout that uses it,
// and the kernel keeps no reference after the call returns.
//
// - clone(): once per worker per batch, on the calling thread, before any candidate runs. A
//   worker uses only its own copy, and the copies are destroyed before the call returns.
// - begin(id): on the worker's copy before each candidate's first period: reset per-candidate
//   state here. Nothing carries from one candidate to the next.
// - check(view): after a physics step (each one, or with every_step() false only a period's
//   last), always after the robot's own checks for that step. 0 continues; a positive value stops
//   the candidate with that reason, unless the robot stopped it at the same step (its status
//   wins, and the code is the terminal record's app_reason). It runs on the candidate's worker,
//   concurrently with the other workers' copies: it may read the view and write only its own
//   copy, and must not allocate, lock, throw, do I/O or call Python.
// - model_id(): the model it was built for (mj_franka::model_id), or 0 for any; a kernel of
//   another model refuses it before any worker is touched.
//
// Its state is never in a checkpoint: a rollout from a child starts it again with begin().
class Terminate {
 public:
  virtual ~Terminate() = default;
  virtual std::unique_ptr<Terminate> clone() const = 0;
  virtual void begin(std::int64_t id) noexcept { (void)id; }
  virtual int check(const StepView &v) noexcept = 0;
  virtual bool every_step() const noexcept { return true; }
  virtual std::uint64_t model_id() const noexcept { return 0; }
};

// The Python capsule through which a compiled extension hands mj_franka a Terminate (docs/api.md,
// "Application termination"): PyCapsule_New(handle, kTerminateCapsule, ...) where handle points
// to a TerminateHandle that lives as long as the capsule, and version is MJF_VERSION (from
// mj_franka/build_config.hpp) as the extension was compiled. mj_franka refuses another version.
inline constexpr const char kTerminateCapsule[] = "mj_franka.terminate.v1";
struct TerminateHandle {
  const char *version = nullptr;
  const Terminate *terminate = nullptr;
};

// Built in (docs/outcomes.md, E6), written with the interface above only.

// Stops a candidate with reason when a contact in the step's contact list (detected at the step's
// start: the contacts whose forces the step applied) is between a geom of a and a geom of b.
// Throws std::invalid_argument for an empty set, a geom id out of range or a reason below 1.
class ContactStop final : public Terminate {
 public:
  ContactStop(const mjModel *model, std::span<const int> a, std::span<const int> b,
              int reason = 1, bool every_step = true);
  std::unique_ptr<Terminate> clone() const override;
  int check(const StepView &v) noexcept override;
  bool every_step() const noexcept override { return every_step_; }
  std::uint64_t model_id() const noexcept override { return model_id_; }

 private:
  std::vector<unsigned char> side_;  // per geom: bit 0 in a, bit 1 in b
  int reason_;
  bool every_step_;
  std::uint64_t model_id_;
};

// Stops a candidate with reason when body's post-integration position (StepView::body) is inside
// the box lower <= p <= upper (world frame, m; a bound may be infinite). Throws
// std::invalid_argument for a body id out of range, a NaN bound, lower above upper or a reason
// below 1.
class RegionStop final : public Terminate {
 public:
  RegionStop(const mjModel *model, int body, const std::array<double, 3> &lower,
             const std::array<double, 3> &upper, int reason = 1, bool every_step = true);
  std::unique_ptr<Terminate> clone() const override;
  int check(const StepView &v) noexcept override;
  bool every_step() const noexcept override { return every_step_; }
  std::uint64_t model_id() const noexcept override { return model_id_; }

 private:
  int body_;
  std::array<double, 3> lower_, upper_;
  int reason_;
  bool every_step_;
  std::uint64_t model_id_;
};

}  // namespace mj_franka
