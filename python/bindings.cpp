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
#include "mj_franka/hardware.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/motion_session.hpp"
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

// ---- joint motion generators (docs/motion.md) ----

struct PyMotion {
  PyMotion(Panda &p, MotionConfig c) : motion(p.panda, c) {}
  Motion motion;
};

// A motion's trace as per-period arrays.
nb::dict trace_dict(const std::vector<MotionPeriod> &t) {
  const size_t n = t.size();
  auto period = owned<std::int64_t>({n});
  auto time = owned<double>({n});
  auto flags = owned<std::uint32_t>({n});
  auto status = owned<int>({n});
  nb::dict out;
  out["period"] = period, out["time"] = time, out["flags"] = flags, out["status"] = status;
  for (size_t i = 0; i < n; ++i) {
    period.data()[i] = t[i].period;
    time.data()[i] = t[i].time;
    flags.data()[i] = t[i].flags;
    status.data()[i] = static_cast<int>(t[i].status);
  }
  const std::pair<const char *, std::array<double, 7> MotionPeriod::*> fields[] = {
      {"command", &MotionPeriod::command}, {"published", &MotionPeriod::published},
      {"q_d", &MotionPeriod::q_d},         {"dq_d", &MotionPeriod::dq_d},
      {"ddq_d", &MotionPeriod::ddq_d},     {"q", &MotionPeriod::q},
      {"dq", &MotionPeriod::dq},           {"tau", &MotionPeriod::tau}};
  for (const auto &[name, field] : fields) {
    auto a = owned<double>({n, 7});
    for (size_t i = 0; i < n; ++i)
      std::copy((t[i].*field).begin(), (t[i].*field).end(), a.data() + 7 * i);
    out[name] = a;
  }
  return out;
}

void bind_motion(nb::module_ &m) {
  nb::enum_<MotionType>(m, "MotionType", nb::is_arithmetic())
      .value("JOINT_POSITION", MotionType::kJointPosition)
      .value("JOINT_VELOCITY", MotionType::kJointVelocity);
  nb::enum_<InternalController>(m, "InternalController", nb::is_arithmetic())
      .value("JOINT_IMPEDANCE", InternalController::kJointImpedance)
      .value("CARTESIAN_IMPEDANCE", InternalController::kCartesianImpedance);
  nb::enum_<MotionStatus>(m, "MotionStatus", nb::is_arithmetic())
      .value("IDLE", MotionStatus::kIdle)
      .value("RUNNING", MotionStatus::kRunning)
      .value("FINISHED", MotionStatus::kFinished)
      .value("STOPPED", MotionStatus::kStopped)
      .value("REFLEX", MotionStatus::kReflex)
      .value("FAULT", MotionStatus::kFault);
  m.attr("MOTION_FILTERED") = static_cast<std::uint32_t>(kMotionFiltered);
  m.attr("MOTION_LIMITED") = static_cast<std::uint32_t>(kMotionLimited);
  m.attr("MOTION_STOPPING") = static_cast<std::uint32_t>(kMotionStopping);
  m.attr("MOTION_LAST") = static_cast<std::uint32_t>(kMotionLast);

  nb::class_<MotionConfig>(m, "MotionConfig")
      .def(nb::init<>())
      .def(
          "__init__",
          [](MotionConfig *c, MotionType type) {
            new (c) MotionConfig{};
            c->type = type;
          },
          "type"_a)
      .def_rw("type", &MotionConfig::type)
      .def_rw("controller", &MotionConfig::controller)
      .def_rw("limit_rate", &MotionConfig::limit_rate)
      .def_rw("cutoff_frequency", &MotionConfig::cutoff_frequency)
      .def_rw("rest_velocity", &MotionConfig::rest_velocity)
      .def_rw("max_stop_periods", &MotionConfig::max_stop_periods);

  nb::class_<MotionPeriod>(m, "MotionPeriod")
      .def_ro("period", &MotionPeriod::period)
      .def_ro("time", &MotionPeriod::time)
      .def_ro("flags", &MotionPeriod::flags)
      .def_ro("status", &MotionPeriod::status)
      .def_ro("command", &MotionPeriod::command)
      .def_ro("published", &MotionPeriod::published)
      .def_ro("q_d", &MotionPeriod::q_d)
      .def_ro("dq_d", &MotionPeriod::dq_d)
      .def_ro("ddq_d", &MotionPeriod::ddq_d)
      .def_ro("q", &MotionPeriod::q)
      .def_ro("dq", &MotionPeriod::dq)
      .def_ro("tau", &MotionPeriod::tau);

  nb::class_<PyMotion>(m, "Motion")
      .def(nb::init<Panda &, MotionConfig>(), "panda"_a, "config"_a = MotionConfig{},
           nb::keep_alive<1, 2>(),
           "A joint-position or joint-velocity motion on a 1 ms Panda model (docs/motion.md).")
      .def_prop_ro("config", [](const PyMotion &p) { return p.motion.config(); })
      .def(
          "start",
          [](PyMotion &p, nb::object data) { p.motion.start(address_of<mjData>(data, "MjData")); },
          "data"_a, "Start at data's state: the desired state is the measured joints, at rest.")
      .def(
          "step",
          [](PyMotion &p, nb::object data, In command, bool finished) {
            check_shape(command, {7}, "command");
            mjData *d = address_of<mjData>(data, "MjData");
            nb::gil_scoped_release release;
            return p.motion.step(d, command.data(), finished);
          },
          "data"_a, "command"_a, "finished"_a = false,
          "One 1 ms control period; finished makes it the last.")
      .def("stop", [](PyMotion &p) { p.motion.stop(); },
           "Interrupt: from the next period, bring the joints to rest.")
      .def(
          "run",
          [](PyMotion &p, nb::object data, In commands, bool finish) {
            check_shape(commands, {-1, 7}, "commands");
            mjData *d = address_of<mjData>(data, "MjData");
            const int n = static_cast<int>(commands.shape(0));
            std::vector<MotionPeriod> trace;
            trace.reserve(n);
            {
              nb::gil_scoped_release release;
              p.motion.run(d, commands.data(), n, finish, &trace);
            }
            return trace_dict(trace);
          },
          "data"_a, "commands"_a, "finish"_a = true,
          "Step through commands (n x 7) until the motion ends; with finish, the last command "
          "finishes it. Returns per-period arrays: period, time, flags, status, command, "
          "published, q_d, dq_d, ddq_d, q, dq, tau. Releases the GIL.")
      .def_prop_ro("status", [](const PyMotion &p) { return p.motion.status(); })
      .def_prop_ro("reason", [](const PyMotion &p) { return p.motion.reason(); })
      .def_prop_ro("last", [](const PyMotion &p) { return p.motion.last(); });
}

// ---- the hardware session (docs/hardware.md) ----

template <size_t N>
void rows_into(nb::dict obs, const char *key, size_t n, std::vector<Observation> &out,
               std::array<double, N> Observation::*field, bool required) {
  if (!obs.contains(key)) {
    if (required) throw nb::key_error(key);
    return;
  }
  auto a = nb::cast<In>(obs[key]);
  if (a.ndim() != 2 || a.shape(0) != n || a.shape(1) != N)
    throw nb::value_error((std::string("bad shape for observations['") + key + "']").c_str());
  for (size_t i = 0; i < n; ++i)
    std::copy(a.data() + N * i, a.data() + N * (i + 1), (out[i].*field).begin());
}

template <class T, class F>
void column_into(nb::dict obs, const char *key, size_t n, std::vector<Observation> &out, F set) {
  if (!obs.contains(key)) return;
  auto a = nb::cast<nb::ndarray<const T, nb::c_contig, nb::device::cpu>>(obs[key]);
  if (a.ndim() != 1 || a.shape(0) != n)
    throw nb::value_error((std::string("bad shape for observations['") + key + "']").c_str());
  for (size_t i = 0; i < n; ++i) set(out[i], a.data()[i]);
}

std::vector<Observation> observations_of(nb::dict obs) {
  if (!obs.contains("q")) throw nb::key_error("q");
  const size_t n = nb::cast<In>(obs["q"]).shape(0);
  std::vector<Observation> out(n);
  for (size_t i = 0; i < n; ++i) out[i].period_steps = i == 0 ? 0 : 1;
  rows_into<7>(obs, "q", n, out, &Observation::q, true);
  rows_into<7>(obs, "dq", n, out, &Observation::dq, true);
  rows_into<7>(obs, "coriolis", n, out, &Observation::coriolis, true);
  rows_into<7>(obs, "tau_J", n, out, &Observation::tau_J, false);
  rows_into<7>(obs, "tau_J_d", n, out, &Observation::tau_J_d, false);
  rows_into<7>(obs, "tau_ext", n, out, &Observation::tau_ext, false);
  rows_into<6>(obs, "wrench_ext", n, out, &Observation::wrench_ext, false);
  column_into<double>(obs, "time", n, out, [](Observation &o, double v) { o.time = v; });
  column_into<std::int32_t>(obs, "period_steps", n, out,
                            [](Observation &o, std::int32_t v) { o.period_steps = v; });
  column_into<std::int32_t>(obs, "robot_mode", n, out,
                            [](Observation &o, std::int32_t v) { o.robot_mode = v; });
  column_into<bool>(obs, "joint_collision", n, out,
                    [](Observation &o, bool v) { o.joint_collision = v; });
  column_into<bool>(obs, "cartesian_collision", n, out,
                    [](Observation &o, bool v) { o.cartesian_collision = v; });
  column_into<double>(obs, "success_rate", n, out,
                      [](Observation &o, double v) { o.success_rate = v; });
  return out;
}

template <class T, class Row, class F>
nb::ndarray<nb::numpy, T> column_of(const std::vector<Row> &rows, F get) {
  auto a = owned<T>({rows.size()});
  for (size_t i = 0; i < rows.size(); ++i) a.data()[i] = static_cast<T>(get(rows[i]));
  return a;
}

template <size_t N, class Row>
nb::ndarray<nb::numpy, double> rows_of(const std::vector<Row> &rows,
                                       std::array<double, N> Row::*field) {
  auto a = owned<double>({rows.size(), N});
  for (size_t i = 0; i < rows.size(); ++i)
    std::copy((rows[i].*field).begin(), (rows[i].*field).end(), a.data() + N * i);
  return a;
}

// The trace schema (docs/hardware.md): one array per field, one row per control period.
nb::dict trace_of(const std::vector<TraceRow> &r) {
  nb::dict t;
  t["time"] = column_of<double>(r, [](const TraceRow &x) { return x.time; });
  t["step"] = column_of<std::int64_t>(r, [](const TraceRow &x) { return x.step; });
  t["tick"] = column_of<std::int64_t>(r, [](const TraceRow &x) { return x.tick; });
  t["period_steps"] = column_of<std::int32_t>(r, [](const TraceRow &x) { return x.period_steps; });
  t["flags"] = column_of<std::uint32_t>(r, [](const TraceRow &x) { return x.flags; });
  t["target_tick"] = column_of<std::int64_t>(r, [](const TraceRow &x) { return x.target_tick; });
  t["target"] = rows_of<7>(r, &TraceRow::target);
  t["q_ref"] = rows_of<7>(r, &TraceRow::q_ref);
  t["tau"] = rows_of<7>(r, &TraceRow::tau);
  t["q"] = rows_of<7>(r, &TraceRow::q);
  t["dq"] = rows_of<7>(r, &TraceRow::dq);
  t["coriolis"] = rows_of<7>(r, &TraceRow::coriolis);
  t["tau_J"] = rows_of<7>(r, &TraceRow::tau_J);
  t["tau_J_d"] = rows_of<7>(r, &TraceRow::tau_J_d);
  t["tau_ext"] = rows_of<7>(r, &TraceRow::tau_ext);
  t["wrench_ext"] = rows_of<6>(r, &TraceRow::wrench_ext);
  t["robot_mode"] = column_of<std::int32_t>(r, [](const TraceRow &x) { return x.robot_mode; });
  t["joint_collision"] = column_of<bool>(r, [](const TraceRow &x) { return x.joint_collision; });
  t["cartesian_collision"] =
      column_of<bool>(r, [](const TraceRow &x) { return x.cartesian_collision; });
  t["success_rate"] = column_of<double>(r, [](const TraceRow &x) { return x.success_rate; });
  return t;
}

// The motion session's trace (docs/hardware.md): one array per field, one row per period.
nb::dict motion_trace_of(const std::vector<MotionTraceRow> &r) {
  using R = MotionTraceRow;
  nb::dict t;
  t["time"] = column_of<double>(r, [](const R &x) { return x.time; });
  t["step"] = column_of<std::int64_t>(r, [](const R &x) { return x.step; });
  t["index"] = column_of<std::int64_t>(r, [](const R &x) { return x.index; });
  t["period_steps"] = column_of<std::int32_t>(r, [](const R &x) { return x.period_steps; });
  t["flags"] = column_of<std::uint32_t>(r, [](const R &x) { return x.flags; });
  t["values"] = rows_of<7>(r, &R::values);
  t["q"] = rows_of<7>(r, &R::q);
  t["dq"] = rows_of<7>(r, &R::dq);
  t["q_d"] = rows_of<7>(r, &R::q_d);
  t["dq_d"] = rows_of<7>(r, &R::dq_d);
  t["ddq_d"] = rows_of<7>(r, &R::ddq_d);
  t["tau_J"] = rows_of<7>(r, &R::tau_J);
  t["tau_ext"] = rows_of<7>(r, &R::tau_ext);
  t["wrench_ext"] = rows_of<6>(r, &R::wrench_ext);
  t["robot_mode"] = column_of<std::int32_t>(r, [](const R &x) { return x.robot_mode; });
  t["joint_collision"] = column_of<bool>(r, [](const R &x) { return x.joint_collision; });
  t["cartesian_collision"] = column_of<bool>(r, [](const R &x) { return x.cartesian_collision; });
  t["success_rate"] = column_of<double>(r, [](const R &x) { return x.success_rate; });
  return t;
}

void bind_motion_session(nb::module_ &h) {
  h.attr("MOTION_UNDERRUN") = static_cast<std::uint32_t>(kMotionUnderrun);
  h.attr("MOTION_REST") = static_cast<std::uint32_t>(kMotionRest);
  h.attr("MOTION_PERIOD_GAP") = static_cast<std::uint32_t>(kMotionPeriodGap);
  h.attr("MOTION_LAST") = static_cast<std::uint32_t>(kMotionTraceLast);

  nb::class_<MotionSessionConfig>(h, "MotionSessionConfig")
      .def(nb::init<>())
      .def(
          "__init__",
          [](MotionSessionConfig *c, MotionConfig motion) {
            new (c) MotionSessionConfig{};
            c->motion = motion;
          },
          "motion"_a)
      .def_rw("motion", &MotionSessionConfig::motion)
      .def_rw("alignment_tolerance", &MotionSessionConfig::alignment_tolerance)
      .def_rw("joint_reflex_nm", &MotionSessionConfig::joint_reflex_nm)
      .def_rw("cartesian_reflex", &MotionSessionConfig::cartesian_reflex)
      .def_rw("joint_impedance", &MotionSessionConfig::joint_impedance)
      .def_rw("max_commands", &MotionSessionConfig::max_commands)
      .def_rw("trace_steps", &MotionSessionConfig::trace_steps);

  nb::class_<MotionSession>(h, "MotionSession")
      .def(nb::init<const MotionSessionConfig &>(), "config"_a = MotionSessionConfig{})
      .def_prop_ro("config", &MotionSession::config)
      .def(
          "submit",
          [](MotionSession &s, In commands) {
            check_shape(commands, {-1, 7}, "commands");
            return s.submit(commands.data(), static_cast<int>(commands.shape(0)));
          },
          "commands"_a,
          "Queue n x 7 joint positions or velocities, one per control period. False (nothing "
          "queued) if the queue lacks room; ValueError if a command is not finite.")
      .def(
          "start",
          [](MotionSession &s, In q) {
            check_shape(q, {7}, "q");
            return s.start(q.data());
          },
          "q"_a,
          "Check the queue (and a position motion's first command against the measured joints) "
          "and start; REFUSED (reason in reason) commands nothing.")
      .def("finish", &MotionSession::finish, "After the queued commands, end at rest.")
      .def("stop", &MotionSession::stop, "End at rest from the next control period.")
      .def("fail", &MotionSession::fail, "status"_a, "reason"_a,
           "The backend's report of a robot error that ended control: status REFLEX or FAULT.")
      .def_prop_ro("status", &MotionSession::status)
      .def_prop_ro("reason", &MotionSession::reason)
      .def_prop_ro("dropped_rows", &MotionSession::dropped_rows)
      .def(
          "drain",
          [](MotionSession &s) {
            std::vector<MotionTraceRow> rows;
            constexpr int kChunk = 4096;
            for (;;) {
              const size_t at = rows.size();
              rows.resize(at + kChunk);
              const int got = s.drain(rows.data() + at, kChunk);
              rows.resize(at + got);
              if (got < kChunk) break;
            }
            return motion_trace_of(rows);
          },
          "The trace rows not yet drained, oldest first, as a dict of arrays (docs/hardware.md).");

  h.def(
      "run_simulated",
      [](MotionSession &s, PyMotion &m, nb::object data, int stop_at) {
        mjData *d = address_of<mjData>(data, "MjData");
        std::vector<MotionPeriod> trace;
        {
          nb::gil_scoped_release release;
          run_simulated(s, m.motion, d, stop_at, &trace);
        }
        return trace_dict(trace);
      },
      "session"_a, "motion"_a, "data"_a, "stop_at"_a = -1,
      "libfranka and the robot, simulated by motion (mj_franka.Motion, docs/motion.md): starts "
      "the session at data's joints and runs it to its end, each period's command taken by "
      "motion.step. stop_at >= 0 calls session.stop() before that period. Returns the motion's "
      "periods, as Motion.run does. Releases the GIL.");
}

void bind_hardware(nb::module_ &h) {
  h.doc() = "The real Panda's command path without libfranka: sessions, recorded observations, "
            "traces (docs/hardware.md)";
  h.attr("UNDERRUN") = static_cast<std::uint32_t>(kUnderrun);
  h.attr("PERIOD_GAP") = static_cast<std::uint32_t>(kPeriodGap);
  h.attr("NEW_TICK") = static_cast<std::uint32_t>(kNewTick);
  h.attr("SATURATED") = static_cast<std::uint32_t>(kSaturated);
  h.attr("HOLD") = static_cast<std::uint32_t>(kTraceHold);
  h.attr("LAST") = static_cast<std::uint32_t>(kLast);

  nb::enum_<SessionStatus>(h, "Status", nb::is_arithmetic())
      .value("IDLE", SessionStatus::kIdle)
      .value("REFUSED", SessionStatus::kRefused)
      .value("RUNNING", SessionStatus::kRunning)
      .value("FINISHED", SessionStatus::kFinished)
      .value("STOPPED", SessionStatus::kStopped)
      .value("REFLEX", SessionStatus::kReflex)
      .value("FAULT", SessionStatus::kFault);

  nb::class_<HardwareConfig>(h, "Config")
      .def(nb::init<>())
      .def_rw("stiffness", &HardwareConfig::stiffness)
      .def_rw("damping", &HardwareConfig::damping)
      .def_rw("max_servo_torque", &HardwareConfig::max_servo_torque)
      .def_rw("steps_per_tick", &HardwareConfig::steps_per_tick)
      .def_rw("alignment_tolerance", &HardwareConfig::alignment_tolerance)
      .def_rw("joint_reflex_nm", &HardwareConfig::joint_reflex_nm)
      .def_rw("cartesian_reflex", &HardwareConfig::cartesian_reflex)
      .def_rw("max_targets", &HardwareConfig::max_targets)
      .def_rw("trace_steps", &HardwareConfig::trace_steps);

  nb::class_<Session>(h, "Session")
      .def(nb::init<const HardwareConfig &>(), "config"_a = HardwareConfig{})
      .def_prop_ro("config", &Session::config)
      .def(
          "submit",
          [](Session &s, In targets) {
            check_shape(targets, {-1, 7}, "targets");
            return s.submit(targets.data(), static_cast<int>(targets.shape(0)));
          },
          "targets"_a,
          "Queue n x 7 joint targets for the next n ticks. False (nothing queued) if the queue "
          "lacks room; ValueError if a target is not finite.")
      .def(
          "start",
          [](Session &s, In q) {
            check_shape(q, {7}, "q");
            return s.start(q.data());
          },
          "q"_a,
          "Check the first queued target against the measured joints and start; REFUSED (reason "
          "in refusal) commands nothing.")
      .def("finish", &Session::finish, "hold_ticks"_a,
           "After the queued targets, hold the last one for hold_ticks ticks, then end.")
      .def(
          "step",
          [](Session &s, In q, In dq, In coriolis, double time, int period_steps,
             std::optional<In> tau_J, std::optional<In> tau_J_d, std::optional<In> tau_ext,
             std::optional<In> wrench_ext, int robot_mode, bool joint_collision,
             bool cartesian_collision, double success_rate) {
            Observation o;
            const auto put = [](const In &a, auto &field, const char *name) {
              check_shape(a, {static_cast<long>(field.size())}, name);
              std::copy(a.data(), a.data() + field.size(), field.begin());
            };
            put(q, o.q, "q"), put(dq, o.dq, "dq"), put(coriolis, o.coriolis, "coriolis");
            if (tau_J) put(*tau_J, o.tau_J, "tau_J");
            if (tau_J_d) put(*tau_J_d, o.tau_J_d, "tau_J_d");
            if (tau_ext) put(*tau_ext, o.tau_ext, "tau_ext");
            if (wrench_ext) put(*wrench_ext, o.wrench_ext, "wrench_ext");
            o.time = time, o.period_steps = period_steps, o.robot_mode = robot_mode;
            o.joint_collision = joint_collision, o.cartesian_collision = cartesian_collision;
            o.success_rate = success_rate;
            const Command c = s.step(o);
            return nb::make_tuple(copy_of(c.q_ref), copy_of(c.tau), c.finished);
          },
          "q"_a, "dq"_a, "coriolis"_a, "time"_a = 0.0, "period_steps"_a = 1,
          "tau_J"_a = nb::none(), "tau_J_d"_a = nb::none(), "tau_ext"_a = nb::none(),
          "wrench_ext"_a = nb::none(), "robot_mode"_a = 0, "joint_collision"_a = false,
          "cartesian_collision"_a = false, "success_rate"_a = 1.0,
          "One control period, for a backend that calls the session from its own control loop "
          "(mj_franka.franky_io): the robot's observation in, (q_ref, tau, finished) out. The "
          "same Session::step that run_recorded and the libfranka backend call.")
      .def("stop", &Session::stop, "End at the next control period, holding position.")
      .def("fail", &Session::fail, "status"_a, "reason"_a,
           "The backend's report of a robot error that ended control: status REFLEX or FAULT.")
      .def_prop_ro("status", &Session::status)
      .def_prop_ro("refusal", &Session::refusal)
      .def_prop_ro("dropped_rows", &Session::dropped_rows)
      .def(
          "drain",
          [](Session &s) {
            std::vector<TraceRow> rows;
            constexpr int kChunk = 4096;
            for (;;) {
              const size_t at = rows.size();
              rows.resize(at + kChunk);
              const int got = s.drain(rows.data() + at, kChunk);
              rows.resize(at + got);
              if (got < kChunk) break;
            }
            return trace_of(rows);
          },
          "The trace rows not yet drained, oldest first, as a dict of arrays (docs/hardware.md).");

  h.def(
      "run_recorded",
      [](Session &s, nb::dict observations, std::vector<int> error_at, SessionStatus error_status,
         std::string error_reason) {
        const auto obs = observations_of(observations);
        std::vector<Command> cmds;
        {
          nb::gil_scoped_release release;
          cmds = run_recorded(s, obs, error_at, {error_status, std::move(error_reason)});
        }
        const size_t n = cmds.size();
        auto q_ref = owned<double>({n, 7}), tau = owned<double>({n, 7});
        auto finished = owned<bool>({n});
        for (size_t i = 0; i < n; ++i) {
          std::copy(cmds[i].q_ref.begin(), cmds[i].q_ref.end(), q_ref.data() + 7 * i);
          std::copy(cmds[i].tau.begin(), cmds[i].tau.end(), tau.data() + 7 * i);
          finished.data()[i] = cmds[i].finished;
        }
        nb::dict out;
        out["q_ref"] = q_ref, out["tau"] = tau, out["finished"] = finished;
        return out;
      },
      "session"_a, "observations"_a, "error_at"_a = std::vector<int>{},
      "error_status"_a = SessionStatus::kFault, "error_reason"_a = std::string(),
      "Replay recorded observations (a dict of per-period arrays: q, dq, coriolis required, "
      "n x 7; optional time, period_steps, tau_J, tau_J_d, tau_ext, wrench_ext, robot_mode, "
      "joint_collision, cartesian_collision, success_rate) through a started session, as the "
      "robot would; at each index in error_at the robot raises error_status instead. Returns "
      "the issued q_ref, tau and finished per period. Releases the GIL.");
}

}  // namespace

NB_MODULE(_core, m) {
  m.doc() = "mj_franka: Franka Panda joint-target control and rollouts in MuJoCo";
  m.attr("STATE_SIZE") = kStateSize;
  nb::module_ hw = m.def_submodule("hardware");
  bind_hardware(hw);
  bind_motion(m);
  bind_motion_session(hw);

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
      .def_static("panda", &PandaConfig::panda)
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
