// Python bindings (nanobind). Models and data are the `mujoco` package's own MjModel and MjData,
// passed by their addresses: the library runs on the caller's objects, never copies of them.
// Native work releases the GIL; a whole batch is one call.
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/optional.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <span>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/pool.hpp"

namespace nb = nanobind;
using namespace nb::literals;
using namespace mj_franka;

namespace {

template <class T>
T *address_of(nb::handle obj, const char *what) {
  if (!nb::hasattr(obj, "_address"))
    throw nb::type_error((std::string("expected a mujoco.") + what).c_str());
  return reinterpret_cast<T *>(nb::cast<std::uintptr_t>(obj.attr("_address")));
}

using In = nb::ndarray<const double, nb::c_contig, nb::device::cpu>;
using Out = nb::ndarray<nb::numpy, double>;

template <class T>
nb::ndarray<nb::numpy, T> owned(std::initializer_list<size_t> shape) {
  size_t n = 1;
  for (size_t s : shape) n *= s;
  T *data = new T[n]();
  nb::capsule owner(data, [](void *p) noexcept { delete[] static_cast<T *>(p); });
  return nb::ndarray<nb::numpy, T>(data, shape, owner);
}

// The Panda in a MuJoCo model; keeps the model object alive.
struct Panda {
  Panda(nb::object model, PandaConfig config)
      : model_obj(std::move(model)),
        panda(address_of<const mjModel>(model_obj, "MjModel"), std::move(config)) {}
  nb::object model_obj;
  PandaModel panda;
};

struct PyController {
  explicit PyController(Panda &p) : controller(p.panda) {}
  Controller controller;
};

struct PyPool {
  PyPool(Panda &p, int workers, bool pin) : pool(p.panda, workers, pin), nint(pool.state_size()) {}
  Pool pool;
  int nint;
};

std::span<const double> span_of(const std::optional<In> &a) {
  if (!a) return {};
  if (a->ndim() != 1) throw nb::value_error("expected a 1-D array");
  return {a->data(), a->shape(0)};
}

nb::ndarray<nb::numpy, double> copy_of(std::span<const double> s) {
  auto out = owned<double>({s.size()});
  std::copy(s.begin(), s.end(), out.data());
  return out;
}

void check_shape(const In &a, std::initializer_list<long> shape, const char *name) {
  bool ok = a.ndim() == shape.size();
  size_t i = 0;
  for (long s : shape) {
    if (ok && s >= 0 && a.shape(i) != static_cast<size_t>(s)) ok = false;
    ++i;
  }
  if (!ok) throw nb::value_error((std::string("bad shape for ") + name).c_str());
}

}  // namespace

NB_MODULE(_core, m) {
  m.doc() = "mj_franka: Franka Panda joint-target control and rollouts in MuJoCo";
  m.attr("STATE_SIZE") = kStateSize;

  nb::enum_<TargetMapping>(m, "TargetMapping", nb::is_arithmetic())
      .value("DIRECT", TargetMapping::kDirect)
      .value("AFFINE", TargetMapping::kAffine);
  nb::enum_<Stop>(m, "Stop", nb::is_arithmetic())
      .value("NONE", Stop::kNone)
      .value("REFLEX", Stop::kReflex)
      .value("TASK", Stop::kTask)
      .value("LIMIT", Stop::kLimit);

  nb::class_<PandaConfig>(m, "Config")
      .def(nb::init<>())
      .def_static("assembly_m1", &PandaConfig::assembly_m1)
      .def_rw("joints", &PandaConfig::joints)
      .def_rw("actuators", &PandaConfig::actuators)
      .def_rw("fingers", &PandaConfig::fingers)
      .def_rw("grasp_force", &PandaConfig::grasp_force)
      .def_rw("tick", &PandaConfig::tick)
      .def_rw("substeps", &PandaConfig::substeps)
      .def_rw("mapping", &PandaConfig::mapping)
      .def_rw("interpolate", &PandaConfig::interpolate)
      .def_rw("feedforward", &PandaConfig::feedforward)
      .def_rw("reflex", &PandaConfig::reflex)
      .def_rw("reflex_site", &PandaConfig::reflex_site)
      .def_rw("reflex_thresholds", &PandaConfig::reflex_thresholds)
      .def_rw("limits", &PandaConfig::limits)
      .def_rw("max_velocity", &PandaConfig::max_velocity)
      .def_rw("max_acceleration", &PandaConfig::max_acceleration)
      .def_rw("max_jerk", &PandaConfig::max_jerk)
      .def_rw("max_torque", &PandaConfig::max_torque)
      .def_rw("max_torque_rate", &PandaConfig::max_torque_rate);

  nb::class_<TickResult>(m, "TickResult")
      .def_ro("reflex", &TickResult::reflex)
      .def_ro("substeps", &TickResult::substeps)
      .def_ro("reflex_use", &TickResult::reflex_use)
      .def_ro("peak_torque", &TickResult::peak_torque)
      .def_ro("peak_torque_rate", &TickResult::peak_torque_rate)
      .def_ro("load", &TickResult::load);
  nb::class_<LimitUse>(m, "LimitUse")
      .def_ro("reference_velocity", &LimitUse::reference_velocity)
      .def_ro("reference_acceleration", &LimitUse::reference_acceleration)
      .def_ro("reference_jerk", &LimitUse::reference_jerk)
      .def_ro("torque", &LimitUse::torque)
      .def_ro("torque_rate", &LimitUse::torque_rate)
      .def_ro("measured_velocity", &LimitUse::measured_velocity);
  nb::class_<RunResult>(m, "RunResult")
      .def_ro("stop", &RunResult::stop)
      .def_ro("task_code", &RunResult::task_code)
      .def_ro("ticks", &RunResult::ticks)
      .def_ro("steps", &RunResult::steps)
      .def_ro("stop_substep", &RunResult::stop_substep);

  nb::class_<Panda>(m, "Panda")
      .def(nb::init<nb::object, PandaConfig>(), "model"_a, "config"_a = PandaConfig{},
           "The Panda of a mujoco.MjModel, its ids resolved once. Keeps the model alive.")
      .def_prop_ro("config", [](const Panda &p) { return p.panda.config(); })
      .def_prop_ro("model", [](const Panda &p) { return p.model_obj; });

  nb::class_<PyController>(m, "Controller")
      .def(nb::init<Panda &>(), "panda"_a, nb::keep_alive<1, 2>())
      .def("save",
           [](const PyController &c) {
             auto out = owned<double>({size_t(kStateSize)});
             c.controller.save(out.data());
             return out;
           })
      .def("restore",
           [](PyController &c, In s) {
             check_shape(s, {kStateSize}, "state");
             c.controller.restore(s.data());
           })
      .def("reset", [](PyController &c, In q) {
             check_shape(q, {7}, "q");
             c.controller.reset(q.data());
           })
      .def_prop_ro("command_q", [](const PyController &c) {
             return std::array<double, 7>{c.controller.command_q()[0], c.controller.command_q()[1],
                                          c.controller.command_q()[2], c.controller.command_q()[3],
                                          c.controller.command_q()[4], c.controller.command_q()[5],
                                          c.controller.command_q()[6]};
           })
      .def_prop_ro("stopped", [](const PyController &c) { return c.controller.stopped(); })
      .def_prop_ro("reflex_time", [](const PyController &c) { return c.controller.reflex_time(); })
      .def_prop_ro("last_tick", [](const PyController &c) { return c.controller.last_tick(); })
      .def_prop_ro("last_limits",
                   [](const PyController &c) -> LimitUse { return c.controller.last_limits(); })
      // The embedding path, for a caller that owns the step loop: per tick begin_tick, then per
      // physics step mj_step1, after_step1, mj_step2, and after_step2, which is True if the
      // reflex stopped the robot at that step (end the tick there).
      .def(
          "begin_tick",
          [](PyController &c, nb::object data, In q) {
            check_shape(q, {7}, "q");
            c.controller.begin_tick(address_of<mjData>(data, "MjData"), q.data());
          },
          "data"_a, "q"_a)
      .def(
          "after_step1",
          [](PyController &c, nb::object data) {
            c.controller.after_step1(address_of<mjData>(data, "MjData"));
          },
          "data"_a)
      .def(
          "after_step2",
          [](PyController &c, nb::object data) {
            return c.controller.after_step2(address_of<mjData>(data, "MjData"));
          },
          "data"_a)
      .def(
          "tick",
          [](PyController &c, nb::object data, In q, bool forward) {
            check_shape(q, {7}, "q");
            mjData *d = address_of<mjData>(data, "MjData");
            nb::gil_scoped_release release;
            return c.controller.tick(d, q.data(), forward);
          },
          "data"_a, "q"_a, "forward"_a = true, "Hold joint targets q for one tick.")
      .def(
          "limit_use",
          [](PyController &c, nb::object data) {
            return c.controller.limit_use(address_of<const mjData>(data, "MjData"));
          },
          "data"_a, "Limit use of the tick just run; advances the monitor (once per tick).")
      .def(
          "run",
          [](PyController &c, nb::object data, In targets, bool forward) {
            check_shape(targets, {-1, 7}, "targets");
            mjData *d = address_of<mjData>(data, "MjData");
            const int n = static_cast<int>(targets.shape(0));
            nb::gil_scoped_release release;
            return c.controller.run(d, targets.data(), n, forward);
          },
          "data"_a, "targets"_a, "forward"_a = true,
          "Run targets (n x 7), one per tick, to the first reflex or limit stop.");

  nb::class_<Checkpoint>(m, "Checkpoint",
                         "A world + controller + caller state at a tick boundary (docs/api.md).")
      .def_static(
          "capture",
          [](const Panda &p, nb::object data, const PyController &c, std::optional<In> extra) {
            return Checkpoint::capture(p.panda, address_of<const mjData>(data, "MjData"),
                                       c.controller, span_of(extra));
          },
          "panda"_a, "data"_a, "controller"_a, "extra"_a = nb::none())
      .def_static(
          "from_state",
          [](const Panda &p, In world, In controller, std::optional<In> extra) {
            check_shape(world, {-1}, "world"), check_shape(controller, {-1}, "controller");
            return Checkpoint::from_state(p.panda, {world.data(), world.shape(0)},
                                          {controller.data(), controller.shape(0)},
                                          span_of(extra));
          },
          "panda"_a, "world"_a, "controller"_a, "extra"_a = nb::none())
      .def(
          "restore",
          [](const Checkpoint &c, const Panda &p, nb::object data, PyController &ctl) {
            c.restore(p.panda, address_of<mjData>(data, "MjData"), ctl.controller);
          },
          "panda"_a, "data"_a, "controller"_a,
          "Restore data and controller; ValueError if panda's model or configuration differ.")
      .def("compatible", [](const Checkpoint &c, const Panda &p) { return c.compatible(p.panda); })
      .def_prop_ro("model_id", &Checkpoint::model_id)
      .def_prop_ro("config_id", &Checkpoint::config_id)
      .def_prop_ro("world", [](const Checkpoint &c) { return copy_of(c.world()); }, nb::rv_policy::move)
      .def_prop_ro("controller", [](const Checkpoint &c) { return copy_of(c.controller()); }, nb::rv_policy::move)
      .def_prop_ro("extra", [](const Checkpoint &c) { return copy_of(c.extra()); }, nb::rv_policy::move)
      .def("__eq__", [](const Checkpoint &a, const Checkpoint &b) { return a == b; });

  nb::class_<PyPool>(m, "Pool")
      .def(nb::init<Panda &, int, bool>(), "panda"_a, "workers"_a, "pin"_a = true,
           nb::keep_alive<1, 2>())
      .def_prop_ro("workers", [](const PyPool &p) { return p.pool.workers(); })
      .def_prop_ro("state_size", [](const PyPool &p) { return p.nint; })
      .def(
          "rollout",
          [](PyPool &p, const Checkpoint &parent, In targets,
             nb::ndarray<const int, nb::c_contig, nb::device::cpu> ticks, bool forward) {
            check_shape(targets, {-1, -1, 7}, "targets");
            const size_t B = targets.shape(0), T = targets.shape(1);
            if (ticks.ndim() != 1 || ticks.shape(0) != B)
              throw nb::value_error("ticks must have one entry per item");
            for (size_t i = 0; i < B; ++i)
              if (ticks.data()[i] < 0 || static_cast<size_t>(ticks.data()[i]) > T)
                throw nb::value_error("ticks out of range");
            std::vector<Checkpoint> children(B);
            std::vector<RunResult> res(B);
            {
              nb::gil_scoped_release release;
              p.pool.rollout(parent, targets.data(), T * 7, ticks.data(), static_cast<int>(B),
                             children, res.data(), forward);
            }
            auto stop = owned<std::int32_t>({B});
            auto ran = owned<std::int32_t>({B});
            auto steps = owned<std::int64_t>({B});
            auto sub = owned<std::int32_t>({B});
            for (size_t i = 0; i < B; ++i) {
              stop.data()[i] = static_cast<std::int32_t>(res[i].stop);
              ran.data()[i] = res[i].ticks;
              steps.data()[i] = res[i].steps;
              sub.data()[i] = res[i].stop_substep;
            }
            nb::dict out;
            out["children"] = std::move(children);
            out["stop"] = stop, out["ticks"] = ran, out["steps"] = steps, out["stop_substep"] = sub;
            return out;
          },
          "parent"_a, "targets"_a, "ticks"_a, "forward"_a = true,
          "Branch children from one parent Checkpoint (B x T x 7 targets, ticks[i] rows each): "
          "returns children (Checkpoints carrying the parent's extra) and results. ValueError if "
          "the parent is of another model or configuration. Releases the GIL.")
      .def(
          "rollout",
          [](PyPool &p, In parent_world, In parent_controller, In targets,
             nb::ndarray<const int, nb::c_contig, nb::device::cpu> ticks, bool forward) {
            check_shape(targets, {-1, -1, 7}, "targets");
            const size_t B = targets.shape(0), T = targets.shape(1), n = p.nint;
            const bool shared_world = parent_world.ndim() == 1;
            const bool shared_ctrl = parent_controller.ndim() == 1;
            if (shared_world) check_shape(parent_world, {long(n)}, "parent_world");
            else check_shape(parent_world, {long(B), long(n)}, "parent_world");
            if (shared_ctrl) check_shape(parent_controller, {kStateSize}, "parent_controller");
            else check_shape(parent_controller, {long(B), kStateSize}, "parent_controller");
            if (ticks.ndim() != 1 || ticks.shape(0) != B)
              throw nb::value_error("ticks must have one entry per item");
            for (size_t i = 0; i < B; ++i)
              if (ticks.data()[i] < 0 || static_cast<size_t>(ticks.data()[i]) > T)
                throw nb::value_error("ticks out of range");
            auto world = owned<double>({B, n});
            auto ctrl = owned<double>({B, size_t(kStateSize)});
            auto stop = owned<std::int32_t>({B});
            auto ran = owned<std::int32_t>({B});
            auto steps = owned<std::int64_t>({B});
            auto sub = owned<std::int32_t>({B});
            std::vector<RunResult> res(B);
            Batch b;
            b.size = static_cast<int>(B);
            b.parent_world = parent_world.data(), b.parent_world_stride = shared_world ? 0 : n;
            b.parent_controller = parent_controller.data();
            b.parent_controller_stride = shared_ctrl ? 0 : kStateSize;
            b.targets = targets.data(), b.targets_stride = T * 7;
            b.ticks = ticks.data();
            b.child_world = world.data(), b.child_controller = ctrl.data();
            b.results = res.data();
            b.forward = forward;
            {
              nb::gil_scoped_release release;
              p.pool.rollout(b);
            }
            for (size_t i = 0; i < B; ++i) {
              stop.data()[i] = static_cast<std::int32_t>(res[i].stop);
              ran.data()[i] = res[i].ticks;
              steps.data()[i] = res[i].steps;
              sub.data()[i] = res[i].stop_substep;
            }
            nb::dict out;
            out["world"] = world, out["controller"] = ctrl, out["stop"] = stop;
            out["ticks"] = ran, out["steps"] = steps, out["stop_substep"] = sub;
            return out;
          },
          "parent_world"_a, "parent_controller"_a, "targets"_a, "ticks"_a, "forward"_a = true,
          "Roll out a batch: each item restores its parent (shared if 1-D), runs its targets "
          "(B x T x 7; ticks[i] rows) to the first reflex or limit stop, and returns its child's "
          "world state (mjSTATE_INTEGRATION), controller state and result. Releases the GIL.");
}
