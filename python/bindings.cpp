// Python bindings (nanobind). Models and data are the `mujoco` package's own MjModel and MjData,
// passed by their addresses: the library runs on the caller's objects, never copies of them.
// Native work releases the GIL; a whole batch is one call.
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/tuple.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <dlfcn.h>
#include <stdexcept>
#include <string>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <thread>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/checkpoint.hpp"
#include "mj_franka/hardware.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/cartesian_session.hpp"
#include "mj_franka/motion_session.hpp"
#include "mj_franka/mpc.hpp"
#include "mj_franka/pool.hpp"
#include "mj_franka/build_config.hpp"
#include "mj_franka/select.hpp"
#include "mj_franka/terminate.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"
#include "mj_franka/torque_session.hpp"
#include "../src/cartesian_desired.hpp"  // the FCI shim's Cartesian desired state; internal
#include "../src/generator_checks.hpp"   // the FCI shim's motion generator checks; internal
#include "../src/impedance_batch.hpp"    // ImpedancePool in NumPy's layout; internal
#include "../src/kernel_batch.hpp"       // TorquePool and JointImpedancePool, likewise; internal
#include "../src/mpc_access.hpp"         // Mpc's tick layout and the tests' restore count; internal
#include "../src/internal_impedance.hpp"  // the FCI shim's internal Cartesian impedance; internal
#include "../src/outcome.hpp"        // the terminal record's and the controls' pose(); internal
#include "../src/trace_rows.hpp"     // the trace groups' names; internal
#include "../src/v5_velocity.hpp"        // the FCI shim's Panda torque control check; internal

namespace nb = nanobind;
using namespace nb::literals;
using namespace mj_franka;

namespace {

// Native work releases the GIL with gil_release, on whatever thread calls: the main thread, a
// planner= thread (python/mj_franka/mpc.py), or any thread of the application's, often a daemon.
// A daemon thread that takes the GIL back once the interpreter has begun to finalize is ended by
// CPython (pthread_exit, before 3.14), which on glibc unwinds this destructor's frame and the
// dispatcher's, and so std::terminate: a planner still in a rollout at exit aborted the process
// (exit 134). So the gate: an atexit hook, registered when this module is imported and so run
// after mj_franka.mpc's (atexit runs last-registered first; that hook gives planners their 1 s
// to return), closes it before finalization. From then on every thread but the one that closed
// it, which finalizes, parks here for good, without the GIL, and the process exits around it.
// A thread already taking the GIL back when the gate closes is waited for. The gate belongs to
// no one: allocated once and never freed, as parked threads wait on it through static
// destruction.
struct GilGate {
  std::mutex m;
  std::condition_variable cv;
  bool closed = false;
  int taking = 0;  // threads past the gate, taking the GIL back
  std::thread::id closer;
};

GilGate &gil_gate() {
  static GilGate *gate = new GilGate;
  return *gate;
}

class gil_release {
 public:
  gil_release() noexcept : state_(PyEval_SaveThread()) {}
  gil_release(const gil_release &) = delete;
  gil_release &operator=(const gil_release &) = delete;
  ~gil_release() {
    GilGate &g = gil_gate();
    {
      std::unique_lock<std::mutex> lock(g.m);
      while (g.closed && std::this_thread::get_id() != g.closer) g.cv.wait(lock);  // parked
      ++g.taking;
    }
    PyEval_RestoreThread(state_);
    std::lock_guard<std::mutex> lock(g.m);
    if (--g.taking == 0) g.cv.notify_all();
  }

 private:
  PyThreadState *state_;
};

// A batch kernel's calls, one at a time (#213). A rollout releases the GIL while its workers run,
// and writes through the pool's workers and its children buffer, so a second caller on another
// thread (a planner= thread still planning after its run ended, and the main thread or the next
// run's planner) would reuse them mid-batch. Each rollout first takes its pool's lock, waiting
// without the GIL, and holds it until it returns. Each call's results depend only on its own
// inputs, so the order the callers take turns in changes no result. Once the gate below has
// closed (the interpreter is finalizing), the thread holding the lock may be parked for good, so
// a call that would have to wait raises RuntimeError instead of waiting forever.
std::unique_lock<std::timed_mutex> one_call(std::timed_mutex &m, const char *kind) {
  std::unique_lock<std::timed_mutex> lock(m, std::defer_lock);
  if (lock.try_lock()) return lock;
  bool closed = false;
  {
    gil_release release;
    GilGate &g = gil_gate();
    while (!lock.try_lock_for(std::chrono::milliseconds(10))) {
      std::lock_guard<std::mutex> hold(g.m);
      if (g.closed) {
        closed = true;
        break;
      }
    }
  }
  if (closed)
    throw std::runtime_error(std::string(kind) +
                             ".rollout: the interpreter is shutting down, and another thread's "
                             "rollout on this pool has not returned; not waiting for it");
  return lock;
}

// The atexit hook: close the gate, then wait (without the GIL) for the threads past it.
void close_gil_gate() {
  nb::gil_scoped_release release;
  GilGate &g = gil_gate();
  std::unique_lock<std::mutex> lock(g.m);
  g.closed = true;
  g.closer = std::this_thread::get_id();
  g.cv.wait(lock, [&g] { return g.taking == 0; });
}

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

// As owned, but not initialized: for an array the native code writes in full.
template <class T>
nb::ndarray<nb::numpy, T> uninitialized(std::initializer_list<size_t> shape) {
  size_t n = 1;
  for (size_t s : shape) n *= s;
  T *data = new T[n];
  nb::capsule owner(data, [](void *p) noexcept { delete[] static_cast<T *>(p); });
  return nb::ndarray<nb::numpy, T>(data, shape, owner);
}

void deprecated(const std::string &what) {
  if (PyErr_WarnEx(PyExc_DeprecationWarning, what.c_str(), 1) < 0) throw nb::python_error();
}

// One batch's outcome, the same object from every kernel (docs/rollout.md). Subscripting gives
// 0.4's dict values, deprecated.
struct RolloutBatch {
  nb::object children = nb::none();  // a list of Checkpoint, or None with children=False
  nb::object status, reason, periods, steps, stop_step;
  nb::object trace = nb::none(), valid = nb::none();
  // docs/outcomes.md: the terminal record and the parent's (RolloutOutcome, or None with
  // terminal=False), and the candidates' ids (read-only int64, the batch's own copy).
  nb::object terminal = nb::none(), start = nb::none(), ids = nb::none();
  // docs/outcomes.md, "Selective traces": the trace's column names, and per group its first
  // column and width (a dict, for series()); None without a trace.
  nb::object trace_columns = nb::none(), groups = nb::none();
  nb::dict legacy;
};

// periods: n values in [0, T], int32 (other integer dtypes are range-checked, then cast; whole
// floats are 0.4's form, deprecated). None runs all T.
bool truthy(nb::handle h) {  // numpy's bool_ is not a Python bool
  const int r = PyObject_IsTrue(h.ptr());
  if (r < 0) throw nb::python_error();
  return r == 1;
}

std::vector<int> periods_of(nb::handle obj, size_t n, int T, const char *name) {
  std::vector<int> out(n, T);
  if (obj.is_none()) return out;
  using I32 = nb::ndarray<const std::int32_t, nb::c_contig, nb::device::cpu>;
  I32 a;
  nb::object held;
  if (!nb::try_cast(obj, a, false)) {
    nb::module_ np = nb::module_::import_("numpy");
    nb::object arr = np.attr("asarray")(obj);
    const std::string kind = nb::cast<std::string>(arr.attr("dtype").attr("kind"));
    if (kind == "f") {
      deprecated(std::string(name) + " as floats is 0.4's form; pass int32 (docs/rollout.md)");
      if (!truthy(np.attr("all")(np.attr("equal")(arr, np.attr("floor")(arr)))))
        throw nb::value_error((std::string(name) + " must be whole numbers in [0, T]").c_str());
    } else if (kind != "i" && kind != "u") {
      throw nb::type_error((std::string(name) + " must be integers (int32)").c_str());
    }
    if (nb::cast<size_t>(arr.attr("size")) > 0 &&
        (truthy(np.attr("any")(np.attr("less")(arr, 0))) ||
         truthy(np.attr("any")(np.attr("greater")(arr, T)))))
      throw nb::value_error((std::string(name) + " must be in [0, T]").c_str());
    held = arr.attr("astype")("int32");
    a = nb::cast<I32>(held);
  }
  if (a.ndim() != 1 || a.shape(0) != n)
    throw nb::value_error((std::string(name) + " must have one entry per item").c_str());
  for (size_t i = 0; i < n; ++i) {
    if (a.data()[i] < 0 || a.data()[i] > T)
      throw nb::value_error((std::string(name) + " must be in [0, T]").c_str());
    out[i] = a.data()[i];
  }
  return out;
}

// The contract's result arrays, filled from results.
void fill(RolloutBatch &b, const std::vector<RolloutResult> &r) {
  const size_t n = r.size();
  auto status = owned<std::int32_t>({n}), reason = owned<std::int32_t>({n});
  auto periods = owned<std::int32_t>({n}), stop_step = owned<std::int32_t>({n});
  auto steps = owned<std::int64_t>({n});
  for (size_t i = 0; i < n; ++i) {
    status.data()[i] = static_cast<std::int32_t>(r[i].status);
    reason.data()[i] = r[i].reason;
    periods.data()[i] = r[i].periods;
    steps.data()[i] = r[i].steps;
    stop_step.data()[i] = r[i].stop_step;
  }
  b.status = nb::cast(status), b.reason = nb::cast(reason), b.periods = nb::cast(periods);
  b.steps = nb::cast(steps), b.stop_step = nb::cast(stop_step);
}

// The trace's valid mask (n x T): candidate i's first periods rows. Two memsets a candidate, not a
// store a row, so the calling thread does no per-period work (#153).
nb::ndarray<nb::numpy, bool> valid_rows(const std::vector<RolloutResult> &r, int T) {
  auto valid = uninitialized<bool>({r.size(), size_t(T)});
  for (size_t i = 0; i < r.size(); ++i) {
    bool *row = valid.data() + i * size_t(T);
    const size_t k = std::min(size_t(r[i].periods), size_t(T));
    std::memset(row, 1, k), std::memset(row + k, 0, size_t(T) - k);
  }
  return valid;
}

// 0.4's ImpedanceResult status from the contract's.
MotionStatus motion_status(RolloutStatus s) {
  switch (s) {
    case RolloutStatus::kComplete: return MotionStatus::kRunning;
    case RolloutStatus::kFinished: return MotionStatus::kFinished;
    case RolloutStatus::kStopForce: return MotionStatus::kStopped;
    case RolloutStatus::kReflex: return MotionStatus::kReflex;
    default: return MotionStatus::kFault;
  }
}

nb::list names(std::span<const char *const> columns) {
  nb::list out;
  for (const char *c : columns) out.append(c);
  return out;
}

void to_row_major(const double *cols, double *rows);

// A terminal record as arrays (docs/outcomes.md): batch.terminal, one row per candidate, or
// batch.start, the parent's one record (scalars and arrays without the candidate axis).
struct PyOutcome {
  nb::object time, q, dq, ee, load, contact, message;
  nb::object app_reason = nb::none();  // a Terminate's code at the last step (int32), else 0
  // What ended it (RolloutCause, int32), where (int32, -1 for none) and how far (float64).
  nb::object cause = nb::none(), cause_index = nb::none(), cause_value = nb::none();
  nb::object bodies = nb::none();  // a PyBodies with bodies=, else None
};

// The requested bodies at a record's state (docs/outcomes.md), each of its body frame (xpos,
// xquat) in world axes: the origin's position (m), the quaternion (w, x, y, z), the origin's linear
// velocity then the angular velocity (m/s, rad/s), with the bodies' ids.
struct PyBodies {
  nb::object ids, pos, quat, vel;
};

// A rollout's trace= and bodies= (docs/outcomes.md, "Selective traces"): the groups, the bodies,
// and the arrays the workers write: the trace (n x T x the row's width), each candidate's bodies
// at its child, and the parent's.
struct Traced {
  bool on = false;
  TraceSpec spec;
  TraceLayout layout;
  std::vector<int> bodies;
  std::vector<std::string> names;  // the bodies' names, or body<id> for an unnamed one
  std::optional<nb::ndarray<nb::numpy, double>> rows;
  std::vector<double> terminal, start;  // n x k x kBodyValues, and k x kBodyValues
  double *trace() { return rows ? rows->data() : nullptr; }
  double *start_bodies() { return start.empty() ? nullptr : start.data(); }
};

constexpr const char *kGroups =
    "t, q, dq, ee, ee_rotation, contact, load, tau, command, desired, bodies";

// trace=: False or None (none), True (the default groups), or a list of group names.
TraceColumns columns_of(nb::handle trace, bool &on) {
  on = false;
  if (trace.is_none()) return kDefaultTrace;
  if (PyBool_Check(trace.ptr()) ||
      nb::cast<std::string>(nb::type_name(trace.type())) == "numpy.bool") {
    on = truthy(trace);
    return kDefaultTrace;
  }
  if (nb::isinstance<nb::str>(trace) || !PySequence_Check(trace.ptr()))
    throw nb::type_error("trace must be a bool or a list of group names");
  nb::list items = nb::steal<nb::list>(PySequence_List(trace.ptr()));
  if (!items.is_valid()) throw nb::python_error();
  TraceColumns out = 0;
  for (nb::handle h : items) {
    if (!nb::isinstance<nb::str>(h)) throw nb::type_error("trace's groups must be names (str)");
    const std::string name = nb::cast<std::string>(h);
    int g = 0;
    while (g < kTraceGroups && name != detail::group_name(TraceGroup(g))) ++g;
    if (g == kTraceGroups)
      throw nb::value_error(("unknown trace group '" + name + "'; the groups are " + kGroups)
                                .c_str());
    out |= 1u << g;
  }
  if (!out) throw nb::value_error("trace's list names no group");
  on = true;
  return out;
}

// bodies=: None, or a list of body names or ids of m, each checked here.
std::vector<int> bodies_of(nb::handle bodies, const mjModel *m, std::vector<std::string> &names) {
  std::vector<int> out;
  if (bodies.is_none()) return out;
  if (nb::isinstance<nb::str>(bodies) || !PySequence_Check(bodies.ptr()))
    throw nb::type_error("bodies must be a list of body names or ids");
  nb::list items = nb::steal<nb::list>(PySequence_List(bodies.ptr()));
  if (!items.is_valid()) throw nb::python_error();
  for (nb::handle h : items) {
    int id = -1;
    if (nb::isinstance<nb::str>(h)) {
      const std::string name = nb::cast<std::string>(h);
      id = mj_name2id(m, mjOBJ_BODY, name.c_str());
      if (id < 0) throw nb::value_error(("no body named '" + name + "' in the model").c_str());
    } else if (PyIndex_Check(h.ptr()) && !PyBool_Check(h.ptr()) &&
               nb::cast<std::string>(nb::type_name(h.type())) != "numpy.bool") {
      const long long v = nb::cast<long long>(nb::int_(h));
      if (v < 0 || v >= m->nbody)
        throw nb::value_error(("body " + std::to_string(v) + " is not a body of the model (" +
                               std::to_string(m->nbody) + " bodies)")
                                  .c_str());
      id = int(v);
    } else {
      throw nb::type_error("bodies must be body names (str) or ids (int)");
    }
    out.push_back(id);
    const char *name = mj_id2name(m, mjOBJ_BODY, id);
    names.push_back(name && *name ? name : "body" + std::to_string(id));
  }
  return out;
}

// The request, checked against the kernel k (a group it has not is a ValueError), before any
// worker is touched, with its arrays.
template <class Kernel>
Traced traced_of(const Kernel &k, const mjModel *m, nb::handle trace, nb::handle bodies, int n,
                 int T, bool terminal) {
  Traced t;
  t.spec.columns = columns_of(trace, t.on);
  t.bodies = bodies_of(bodies, m, t.names);
  t.spec.bodies = t.bodies;
  const size_t nb = t.bodies.size();
  if (t.on) {
    t.layout = k.trace_layout(t.spec.columns, int(nb));
    t.rows = uninitialized<double>({size_t(n), size_t(T), size_t(t.layout.row)});
    t.spec.rows = T;
  } else {
    t.spec.columns = kDefaultTrace;
  }
  if (terminal && nb) {
    t.terminal.resize(size_t(n) * nb * kBodyValues);
    t.start.resize(nb * kBodyValues);
    t.spec.terminal_bodies = t.terminal.data();
  }
  return t;
}

// k bodies' records (a block of rows x k x kBodyValues) as arrays of shape lead + (k, 3), ...
nb::object bodies_block(const double *v, size_t rows, const Traced &t, bool one) {
  const size_t k = t.bodies.size();
  auto shape = [&](size_t w) {
    return one ? std::vector<size_t>{k, w} : std::vector<size_t>{rows, k, w};
  };
  auto make = [&](size_t w) {
    const std::vector<size_t> sh = shape(w);
    size_t total = 1;
    for (size_t x : sh) total *= x;
    double *data = new double[total]();
    nb::capsule owner(data, [](void *p) noexcept { delete[] static_cast<double *>(p); });
    return nb::ndarray<nb::numpy, double>(data, sh.size(), sh.data(), owner);
  };
  auto pos = make(3), quat = make(4), vel = make(6);
  for (size_t r = 0; r < rows * k; ++r) {
    const double *b = v + r * kBodyValues;
    std::copy(b, b + 3, pos.data() + 3 * r);
    std::copy(b + 3, b + 7, quat.data() + 4 * r);
    std::copy(b + 7, b + 13, vel.data() + 6 * r);
  }
  auto ids = owned<std::int32_t>({k});
  std::copy(t.bodies.begin(), t.bodies.end(), ids.data());
  return nb::cast(PyBodies{nb::cast(ids), nb::cast(pos), nb::cast(quat), nb::cast(vel)});
}

// The trace's column names and groups.
void columns_into(RolloutBatch &b, const Traced &t) {
  nb::list names;
  nb::dict groups;
  static const char *const kBody[kBodyValues] = {"x",  "y",  "z",  "qw", "qx", "qy", "qz",
                                                 "vx", "vy", "vz", "wx", "wy", "wz"};
  for (int g = 0; g < kTraceGroups; ++g) {
    const TraceGroup group = TraceGroup(g);
    const int w = t.layout.width[g];
    if (!w) continue;
    const std::string gname = detail::group_name(group);
    groups[gname.c_str()] = nb::make_tuple(t.layout.offset[g], w);
    for (int c = 0; c < w; ++c) {
      std::string name;
      switch (group) {
        case TraceGroup::kT: name = "t"; break;
        case TraceGroup::kContact: name = "contact"; break;
        case TraceGroup::kEe: name = std::string(1, "xyz"[c]); break;
        case TraceGroup::kEeRotation:
          name = "r" + std::to_string(c / 3) + std::to_string(c % 3);
          break;
        case TraceGroup::kBodies:
          name = t.names[size_t(c / kBodyValues)] + "." + kBody[c % kBodyValues];
          break;
        default: name = gname + std::to_string(c); break;
      }
      names.append(name);
    }
  }
  b.trace_columns = names, b.groups = groups;
}

// The keywords every kernel's rollout takes after its own (docs/outcomes.md): the candidates'
// ids, validated and copied before any worker is touched; the terminal record; the children.
struct Outputs {
  nb::object ids;                        // n int64, read-only, the batch's own
  std::span<const std::int64_t> id_span;  // its values, for the callback's StepView::id
  // terminate= (docs/outcomes.md): the compiled callback, and the Python object that keeps it
  // alive for the call (the capsule, or the object whose __mj_franka_terminate__ returned it).
  const Terminate *terminate = nullptr;
  nb::object terminate_owner;
  bool keep = true;                      // children
  bool terminal = true;                  // the terminal record, and the parent's
  std::vector<RolloutOutcome> outcomes;  // n records, with the terminal record
  RolloutOutcome start;                  // the parent's, with the terminal record
  RolloutOutcome *data() { return terminal ? outcomes.data() : nullptr; }
};

// ids: None (arange(n)) or n distinct integers, copied into a read-only int64 array the batch
// owns. An integer array of another dtype is range-checked, then cast; any other is a TypeError;
// a wrong length or a repeated value is a ValueError naming it.
nb::object ids_of(nb::handle obj, size_t n) {
  auto out = owned<std::int64_t>({n});
  std::int64_t *v = out.data();
  if (obj.is_none()) {
    for (size_t i = 0; i < n; ++i) v[i] = static_cast<std::int64_t>(i);
  } else {
    nb::module_ np = nb::module_::import_("numpy");
    nb::object arr = np.attr("asarray")(obj);
    const std::string kind = nb::cast<std::string>(arr.attr("dtype").attr("kind"));
    if (kind != "i" && kind != "u") throw nb::type_error("ids must be integers (int64)");
    if (nb::cast<size_t>(arr.attr("ndim")) != 1 || nb::cast<size_t>(arr.attr("size")) != n)
      throw nb::value_error("ids must have one entry per item");
    if (kind == "u" && n > 0 &&
        truthy(np.attr("any")(np.attr("greater")(arr, std::numeric_limits<std::int64_t>::max()))))
      throw nb::value_error("ids must fit in int64");
    nb::object held = np.attr("ascontiguousarray")(arr.attr("astype")("int64"));
    const auto a = nb::cast<nb::ndarray<const std::int64_t, nb::c_contig, nb::device::cpu>>(held);
    std::copy(a.data(), a.data() + n, v);
    std::vector<std::int64_t> sorted(v, v + n);
    std::sort(sorted.begin(), sorted.end());
    const auto dup = std::adjacent_find(sorted.begin(), sorted.end());
    if (dup != sorted.end())
      throw nb::value_error(("ids must be distinct: " + std::to_string(*dup) +
                             " appears more than once").c_str());
  }
  nb::object ids = nb::cast(out);
  ids.attr("flags").attr("writeable") = false;
  return ids;
}

// The rollout keywords' outputs for n candidates, checked (ids) before any worker is touched.
// terminate=: None, a capsule named kTerminateCapsule (a TerminateHandle of this mj_franka
// version), or an object whose __mj_franka_terminate__() returns one. TypeError for anything else
// or a capsule of another name; ValueError for another version or a null callback. The model is
// checked by the kernel (std::invalid_argument, ValueError), before any worker is touched.
const Terminate *terminate_of(nb::handle obj, nb::object &owner) {
  if (obj.is_none()) return nullptr;
  nb::object cap = nb::borrow(obj);
  if (!PyCapsule_CheckExact(obj.ptr())) {
    if (!nb::hasattr(obj, "__mj_franka_terminate__"))
      throw nb::type_error(
          "terminate must be None, a compiled callback (mj_franka.stop_on_contact, "
          "stop_in_region, or an object with __mj_franka_terminate__()), or its "
          "\"mj_franka.terminate.v1\" capsule");
    cap = obj.attr("__mj_franka_terminate__")();
    if (!PyCapsule_CheckExact(cap.ptr()))
      throw nb::type_error("__mj_franka_terminate__() must return a \"mj_franka.terminate.v1\" "
                           "capsule");
  }
  const char *name = PyCapsule_GetName(cap.ptr());
  if (!name || std::strcmp(name, kTerminateCapsule) != 0) {
    PyErr_Clear();
    throw nb::type_error(("terminate's capsule is named \"" + std::string(name ? name : "") +
                          "\", not \"mj_franka.terminate.v1\"").c_str());
  }
  const auto *h = static_cast<const TerminateHandle *>(PyCapsule_GetPointer(cap.ptr(), name));
  if (!h) throw nb::python_error();
  if (!h->version || std::strcmp(h->version, MJF_VERSION) != 0)
    throw nb::value_error(("terminate was built against mj_franka " +
                           std::string(h->version ? h->version : "(none)") + ", not " +
                           MJF_VERSION + ": rebuild it against this version")
                              .c_str());
  if (!h->terminate) throw nb::value_error("terminate's capsule holds no callback");
  owner = cap;
  return h->terminate;
}

Outputs outputs_of(nb::handle ids, bool terminal, bool children, size_t n,
                   nb::handle terminate = nb::none()) {
  Outputs o;
  o.ids = ids_of(ids, n);
  const auto held = nb::cast<nb::ndarray<const std::int64_t, nb::c_contig, nb::device::cpu>>(o.ids);
  o.id_span = {held.data(), n};
  o.terminate = terminate_of(terminate, o.terminate_owner);
  o.keep = children;
  o.terminal = terminal;
  if (terminal) o.outcomes.resize(n);
  return o;
}

std::span<Checkpoint> children_of(std::vector<Checkpoint> &children, const Outputs &o, int n) {
  if (!o.keep) return {};
  if (static_cast<int>(children.size()) < n) children.resize(n);
  return {children.data(), size_t(n)};
}

// A control's fault_cause() as (RolloutCause, index, value).
nb::tuple cause_tuple(const StopCause &c) { return nb::make_tuple(c.cause, c.index, c.value); }

std::string message_of(const RolloutOutcome &r) {
  return std::string(r.message, strnlen(r.message, sizeof r.message));
}

// batch.terminal: the n records as arrays, filled per candidate on the calling thread.
nb::object terminal_of(const std::vector<RolloutOutcome> &r, const Traced &t) {
  const size_t n = r.size();
  auto time = owned<double>({n}), q = owned<double>({n, 7}), dq = owned<double>({n, 7});
  auto ee = owned<double>({n, 4, 4}), load = owned<double>({n, 13});
  auto contact = owned<bool>({n});
  auto app = owned<std::int32_t>({n});
  auto cause = owned<std::int32_t>({n}), cause_index = owned<std::int32_t>({n});
  auto cause_value = owned<double>({n});
  nb::list message;
  for (size_t i = 0; i < n; ++i) {
    app.data()[i] = r[i].app_reason;
    cause.data()[i] = static_cast<std::int32_t>(r[i].cause);
    cause_index.data()[i] = r[i].cause_index;
    cause_value.data()[i] = r[i].cause_value;
    time.data()[i] = r[i].time;
    std::copy(r[i].q.begin(), r[i].q.end(), q.data() + 7 * i);
    std::copy(r[i].dq.begin(), r[i].dq.end(), dq.data() + 7 * i);
    to_row_major(r[i].O_T_EE.data(), ee.data() + 16 * i);
    std::copy(r[i].load.begin(), r[i].load.end(), load.data() + 13 * i);
    contact.data()[i] = r[i].arm_contact;
    message.append(message_of(r[i]));
  }
  return nb::cast(PyOutcome{nb::cast(time), nb::cast(q), nb::cast(dq), nb::cast(ee),
                            nb::cast(load), nb::cast(contact), message, nb::cast(app),
                            nb::cast(cause), nb::cast(cause_index), nb::cast(cause_value),
                            t.terminal.empty() ? nb::none()
                                               : bodies_block(t.terminal.data(), n, t, false)});
}

// batch.start: the parent's record.
nb::object start_of(const RolloutOutcome &r, const Traced &t) {
  auto q = owned<double>({7}), dq = owned<double>({7}), ee = owned<double>({4, 4});
  auto load = owned<double>({13});
  std::copy(r.q.begin(), r.q.end(), q.data());
  std::copy(r.dq.begin(), r.dq.end(), dq.data());
  to_row_major(r.O_T_EE.data(), ee.data());
  std::copy(r.load.begin(), r.load.end(), load.data());
  return nb::cast(PyOutcome{nb::cast(r.time), nb::cast(q), nb::cast(dq), nb::cast(ee),
                            nb::cast(load), nb::cast(r.arm_contact), nb::cast(message_of(r)),
                            nb::cast(r.app_reason), nb::cast(static_cast<int>(r.cause)),
                            nb::cast(r.cause_index), nb::cast(r.cause_value),
                            t.start.empty() ? nb::none()
                                            : bodies_block(t.start.data(), 1, t, true)});
}

// The outputs into the batch: children (copies into a list, or None), ids, terminal and start.
void put(RolloutBatch &b, const std::vector<Checkpoint> &children, int n, Outputs &o,
         const Traced &t) {
  if (o.keep) {
    nb::list list;
    for (int i = 0; i < n; ++i) list.append(children[i]);
    b.children = list;
  }
  b.ids = o.ids;
  if (o.terminal) b.terminal = terminal_of(o.outcomes, t), b.start = start_of(o.start, t);
}

// The trace (every row written by the workers), its valid rows and its columns into b.
void trace_into(RolloutBatch &b, const std::vector<RolloutResult> &results, int T,
                const Traced &t) {
  if (!t.rows) return;
  auto valid = valid_rows(results, T);
  b.trace = nb::cast(*t.rows), b.valid = nb::cast(valid);
  columns_into(b, t);
}

// A 1 ms kernel's batch, with its trace (n x T x the row's width) when asked for, and the outputs
// the keywords asked for.
RolloutBatch batch_of(const std::vector<Checkpoint> &children,
                      const std::vector<RolloutResult> &results, int T, Outputs &o,
                      const Traced &t) {
  const int n = static_cast<int>(results.size());
  RolloutBatch out;
  put(out, children, n, o, t);
  fill(out, results);
  trace_into(out, results, T, t);
  return out;
}

// A control's pose(data) (docs/outcomes.md, E14): the end effector's pose in the base frame O
// (4 x 4) at data's measured joints, by the robot model's kinematics, as the kernels' terminal
// record and trace compute it. The Franka Hand's end effector for the controls that configure none.
const std::array<double, 16> kHandF_T_EE = end_effector(kFrankaHandF_T_NE, kIdentityTransform);
// The keywords every kernel's rollout shares (docs/outcomes.md, #101).
#define MJF_OUTCOMES_DOC                                                                          \
  "ids (n distinct integers, default arange(n)) are copied into batch.ids, read-only. terminal "  \
  "gives batch.terminal, each candidate's record of the state its child is captured from (time, " \
  "q, dq, ee, load, contact, message), and batch.start, the parent's; terminal=False gives None " \
  "for both. children=False gives batch.children None, everything else unchanged. trace= is "    \
  "False, True (the 25 default columns) or a list of groups (t, q, dq, ee, ee_rotation, "         \
  "contact, load, tau, command, desired, bodies; batch.series(group)); bodies= names or ids of "   \
  "bodies whose world pose and velocity after each period go into the bodies group and "          \
  "batch.terminal.bodies (docs/outcomes.md, \"Selective traces\")."
constexpr const char *kPoseDoc =
    "O_T_EE (4 x 4) at data's measured joints: this control's end effector in the base frame O, "
    "by the robot model's kinematics, as a batch's terminal record and trace compute it.";
// The Panda in a MuJoCo model; keeps the model object alive.
struct Panda {
  Panda(nb::object model, PandaConfig config)
      : model_obj(std::move(model)),
        panda(address_of<const mjModel>(model_obj, "MjModel"), std::move(config)) {}
  nb::object model_obj;
  PandaModel panda;
};

nb::ndarray<nb::numpy, double> matrix_of(const std::array<double, 16> &t);
nb::ndarray<nb::numpy, double> pose_of(const PandaModel &panda, nb::handle data,
                                       const std::array<double, 16> &F_T_EE) {
  return matrix_of(detail::pose(panda, address_of<const mjData>(data, "MjData"), F_T_EE));
}

struct PyController {
  explicit PyController(Panda &p) : controller(p.panda), panda(&p) {}
  Controller controller;
  Panda *panda;  // kept alive by the constructor's keep_alive
};

struct PyPool {
  PyPool(Panda &p, int workers, bool pin)
      : pool(p.panda, workers, pin), nint(pool.state_size()), model(p.panda.model()) {}
  Pool pool;
  int nint;
  const mjModel *model;  // bodies= names' (the Panda keeps it alive)
  std::timed_mutex calls;  // one_call's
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

// A 4 x 4 row-major matrix to 16 column-major values, and back.
void to_column_major(const double *rows, double *cols) {
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c) cols[4 * c + r] = rows[4 * r + c];
}
void to_row_major(const double *cols, double *rows) {
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c) rows[4 * r + c] = cols[4 * c + r];
}

nb::ndarray<nb::numpy, double> matrix_of(const std::array<double, 16> &t) {
  auto out = owned<double>({4, 4});
  to_row_major(t.data(), out.data());
  return out;
}

std::array<double, 16> transform_of(const In &a, const char *name) {
  check_shape(a, {4, 4}, name);
  std::array<double, 16> t;
  to_column_major(a.data(), t.data());
  return t;
}

// ---- joint motion generators (docs/motion.md) ----

struct PyMotion {
  PyMotion(Panda &p, MotionConfig c) : motion(p.panda, c), panda(&p) {}
  PyMotion(Panda &p, MotionConfig c, TorqueLaw &law)
      : motion(p.panda, c, law), width(law.target_width()), panda(&p), law(&law) {}
  Motion motion;
  int width = 0;  // the law's target width
  Panda *panda;             // kept alive by the constructor's keep_alive
  TorqueLaw *law = nullptr;  // likewise, with an external torque
};


// A batch kernel's laws from Python's one law: a copy per worker of a native law, taken as it is
// (docs/rollout.md: Python takes one native law and gives each worker a copy).
struct PoolLaws {
  std::vector<std::unique_ptr<TorqueLaw>> owned;
  std::vector<TorqueLaw *> laws;  // owned's, for the kernel
};
PoolLaws pool_laws(nb::handle law, int workers) {
  if (!nb::isinstance<TorqueLaw>(law))
    throw nb::type_error("laws must be a native law (JointImpedanceLaw or CartesianImpedanceLaw)");
  const bool joint = law.type().is(nb::type<JointImpedanceLaw>());
  const bool cartesian = law.type().is(nb::type<CartesianImpedanceLaw>());
  if (!joint && !cartesian)
    throw nb::value_error(
        "a batch takes a native law (JointImpedanceLaw or CartesianImpedanceLaw), not one "
        "defined in Python: its copies run natively");
  PoolLaws out;
  for (int w = 0; w < workers; ++w) {
    if (joint)
      out.owned.push_back(std::make_unique<JointImpedanceLaw>(nb::cast<const JointImpedanceLaw &>(law)));
    else
      out.owned.push_back(
          std::make_unique<CartesianImpedanceLaw>(nb::cast<const CartesianImpedanceLaw &>(law)));
    out.laws.push_back(out.owned.back().get());
  }
  return out;
}

// A batch's law targets: None, or n x T x the laws' target width, read in place.
const double *law_targets_of(const std::optional<In> &t, int n, int T, int width) {
  if (!t) return nullptr;
  if (width == 0) throw nb::value_error("law_targets need a pool with laws (an external torque)");
  check_shape(*t, {n, T, width}, "law_targets (n x T x the law's target_width)");
  return t->data();
}

struct PyMotionPool {
  PyMotionPool(Panda &p, MotionConfig c, int workers, bool pin)
      : pool(p.panda, c, workers, pin), model(p.panda.model()) {}
  PyMotionPool(Panda &p, MotionConfig c, PoolLaws l, bool pin)
      : laws(std::move(l)), width(laws.laws.empty() ? 0 : laws.laws[0]->target_width()),
        pool(p.panda, c, std::span<TorqueLaw *const>(laws.laws), pin), model(p.panda.model()) {}
  PoolLaws laws;
  int width = 0;  // the laws' target width, 0 without laws
  MotionPool pool;
  std::vector<Checkpoint> children;
  const mjModel *model;
  std::timed_mutex calls;  // one_call's
};

// A batch's finish flags: None, or n booleans (a bool array as given, else NumPy's copy).
struct FinishFlags {
  nb::ndarray<const bool, nb::c_contig, nb::device::cpu> a;
  nb::object held;
  const bool *data() const { return a.is_valid() ? a.data() : nullptr; }
};
FinishFlags finish_flags(nb::handle obj, size_t n) {
  FinishFlags f;
  if (obj.is_none()) return f;
  if (!nb::try_cast(obj, f.a, false)) {
    nb::module_ np = nb::module_::import_("numpy");
    nb::object arr = np.attr("asarray")(obj);
    if (nb::cast<std::string>(arr.attr("dtype").attr("kind")) != "b")
      throw nb::type_error("finish must be booleans (one per item)");
    f.held = np.attr("ascontiguousarray")(arr);
    f.a = nb::cast<nb::ndarray<const bool, nb::c_contig, nb::device::cpu>>(f.held);
  }
  if (f.a.ndim() != 1 || f.a.shape(0) != n)
    throw nb::value_error("finish must have one entry per item");
  return f;
}

// A motion's finish: a MotionFinish, or a bool (True: the generator's).
MotionFinish finish_of(nb::handle f) {
  if (nb::isinstance<MotionFinish>(f)) return nb::cast<MotionFinish>(f);
  return nb::cast<bool>(f) ? MotionFinish::kGenerator : MotionFinish::kNone;
}

// A target per period for a law of the given width: (n, width), or (width) for one period.
std::vector<double> targets_of(const In &a, int width, long n, const char *name) {
  if (n == 1 && a.ndim() == 1) check_shape(a, {static_cast<long>(width)}, name);
  else check_shape(a, {n, static_cast<long>(width)}, name);
  return std::vector<double>(a.data(), a.data() + size_t(n) * width);
}

// A motion's trace as per-period arrays.
nb::dict trace_dict(const std::vector<MotionPeriod> &t, bool external = false) {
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
  if (external) {
    const std::pair<const char *, std::array<double, 7> MotionPeriod::*> torques[] = {
        {"tau_task", &MotionPeriod::tau_task},
        {"tau_requested", &MotionPeriod::tau_requested},
        {"tau_published", &MotionPeriod::tau_published},
        {"coriolis", &MotionPeriod::coriolis}};
    for (const auto &[name, field] : torques) {
      auto a = owned<double>({n, 7});
      for (size_t i = 0; i < n; ++i)
        std::copy((t[i].*field).begin(), (t[i].*field).end(), a.data() + 7 * i);
      out[name] = a;
    }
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
  m.attr("MOTION_TORQUE_FILTERED") = static_cast<std::uint32_t>(kMotionTorqueFiltered);
  m.attr("MOTION_TORQUE_LIMITED") = static_cast<std::uint32_t>(kMotionTorqueLimited);
  m.attr("MOTION_LAW_SKIPPED") = static_cast<std::uint32_t>(kMotionLawSkipped);
  m.attr("MOTION_GENERATOR_SKIPPED") = static_cast<std::uint32_t>(kMotionGeneratorSkipped);
  nb::enum_<MotionFinish>(m, "MotionFinish", nb::is_arithmetic())
      .value("NONE", MotionFinish::kNone)
      .value("GENERATOR", MotionFinish::kGenerator)
      .value("CONTROLLER", MotionFinish::kController);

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
      .def_rw("max_stop_periods", &MotionConfig::max_stop_periods)
      .def_rw("external_torque", &MotionConfig::external_torque)
      .def_rw("torque", &MotionConfig::torque)
      .def_rw("add_coriolis", &MotionConfig::add_coriolis)
      .def_prop_rw(
          "F_T_NE", [](const MotionConfig &c) { return matrix_of(c.F_T_NE); },
          [](MotionConfig &c, In a) { c.F_T_NE = transform_of(a, "F_T_NE"); },
          nb::for_getter(nb::rv_policy::move),
          "With an external torque: the law's flange to nominal end effector, 4 x 4.")
      .def_prop_rw(
          "NE_T_EE", [](const MotionConfig &c) { return matrix_of(c.NE_T_EE); },
          [](MotionConfig &c, In a) { c.NE_T_EE = transform_of(a, "NE_T_EE"); },
          nb::for_getter(nb::rv_policy::move),
          "With an external torque: the law's nominal to actual end effector, 4 x 4.")
      .def_rw("cartesian_stiffness", &MotionConfig::cartesian_stiffness,
              "Under the internal Cartesian impedance controller: setCartesianImpedance's K_x "
              "(N/m, N m/rad), diagonal in the stiffness frame K (default libfranka's "
              "3000 x 3, 300 x 3).")
      .def_prop_rw(
          "EE_T_K", [](const MotionConfig &c) { return matrix_of(c.EE_T_K); },
          [](MotionConfig &c, In a) { c.EE_T_K = transform_of(a, "EE_T_K"); },
          nb::for_getter(nb::rv_policy::move),
          "Under the internal Cartesian impedance controller: setK's end effector to stiffness "
          "frame, 4 x 4 (default identity).");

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
      .def_ro("tau", &MotionPeriod::tau)
      .def_ro("tau_task", &MotionPeriod::tau_task)
      .def_ro("tau_requested", &MotionPeriod::tau_requested)
      .def_ro("tau_published", &MotionPeriod::tau_published)
      .def_ro("coriolis", &MotionPeriod::coriolis);

  nb::class_<PyMotion>(m, "Motion")
      .def(nb::init<Panda &, MotionConfig>(), "panda"_a, "config"_a = MotionConfig{},
           nb::keep_alive<1, 2>(),
           "A joint-position or joint-velocity motion on a 1 ms Panda model (docs/motion.md).")
      .def(nb::init<Panda &, MotionConfig, TorqueLaw &>(), "panda"_a, "config"_a, "law"_a,
           nb::keep_alive<1, 2>(), nb::keep_alive<1, 4>(),
           "With an external torque (config.external_torque): the generator and a native torque "
           "law (mj_franka.hardware.JointImpedanceLaw, CartesianImpedanceLaw) in one motion "
           "(docs/motion.md, 'With an external torque').")
      .def_prop_ro("config", [](const PyMotion &p) { return p.motion.config(); })
      .def_prop_ro(
          "panda", [](const PyMotion &c) -> Panda & { return *c.panda; },
          nb::rv_policy::reference,
          "The Panda this control was built on (read-only; make_pool reads it).")
      .def(
          "pose",
          [](const PyMotion &c, nb::object data) {
            return pose_of(c.panda->panda, data,
                end_effector(c.motion.config().F_T_NE, c.motion.config().NE_T_EE));
          },
          "data"_a, kPoseDoc)
      .def_prop_ro(
          "law", [](const PyMotion &c) { return c.law; }, nb::rv_policy::reference,
          "The torque law this motion was built with (config.external_torque), or None "
          "(read-only; make_pool reads it).")
      .def(
          "start",
          [](PyMotion &p, nb::object data) { p.motion.start(address_of<mjData>(data, "MjData")); },
          "data"_a, "Start at data's state: the desired state is the measured joints, at rest.")
      .def(
          "step",
          [](PyMotion &p, nb::object data, In command, nb::object finished,
             std::optional<In> target) {
            check_shape(command, {7}, "command");
            mjData *d = address_of<mjData>(data, "MjData");
            if (p.motion.config().external_torque) {
              if (!target) throw nb::value_error("a motion with an external torque needs a target");
              const int w = p.width;
              const std::vector<double> t = targets_of(*target, w, 1, "target");
              const MotionFinish f = finish_of(finished);
              gil_release release;
              return p.motion.step(d, command.data(), t.data(), f);
            }
            if (target) throw nb::value_error("a target needs an external torque");
            const bool f = nb::cast<bool>(finished);
            gil_release release;
            return p.motion.step(d, command.data(), f);
          },
          "data"_a, "command"_a, "finished"_a = false, "target"_a = nb::none(),
          "One 1 ms control period; finished makes it the last. With an external torque, target "
          "is the law's (target_width values) and finished a MotionFinish "
          "(True: the generator's).")
      .def("stop", [](PyMotion &p) { p.motion.stop(); },
           "Interrupt: from the next period, bring the joints to rest.")
      .def(
          "run",
          [](PyMotion &p, nb::object data, In commands, nb::object finish,
             std::optional<In> targets) {
            check_shape(commands, {-1, 7}, "commands");
            mjData *d = address_of<mjData>(data, "MjData");
            const int n = static_cast<int>(commands.shape(0));
            std::vector<MotionPeriod> trace;
            trace.reserve(n);
            if (p.motion.config().external_torque) {
              if (!targets) throw nb::value_error("a motion with an external torque needs targets");
              const std::vector<double> t = targets_of(*targets, p.width, n, "targets");
              const MotionFinish f = finish_of(finish);
              {
                gil_release release;
                p.motion.run(d, commands.data(), t.data(), n, f, &trace);
              }
              return trace_dict(trace, true);
            }
            if (targets) throw nb::value_error("targets need an external torque");
            const bool f = nb::cast<bool>(finish);
            {
              gil_release release;
              p.motion.run(d, commands.data(), n, f, &trace);
            }
            return trace_dict(trace, p.motion.config().controller ==
                                         InternalController::kCartesianImpedance);
          },
          "data"_a, "commands"_a, "finish"_a = true, "targets"_a = nb::none(),
          "Step through commands (n x 7) until the motion ends; with finish, the last command "
          "finishes it. Returns per-period arrays: period, time, flags, status, command, "
          "published, q_d, dq_d, ddq_d, q, dq, tau. With an external torque: targets (n x the "
          "law's width), finish a MotionFinish (True: the generator's), and also tau_task, "
          "tau_requested, tau_published and coriolis. Releases the GIL.")
      .def(
          "capture",
          [](const PyMotion &p, nb::object data) {
            return p.motion.capture(address_of<const mjData>(data, "MjData"));
          },
          "data"_a,
          "The motion's and data's whole state, a Checkpoint: layout motion_joint_impedance "
          "under the internal joint impedance controller, else motion.")
      .def(
          "restore",
          [](PyMotion &p, nb::object data, const Checkpoint &cp) {
            p.motion.restore(address_of<mjData>(data, "MjData"), cp);
          },
          "data"_a, "checkpoint"_a,
          "Restore a capture() of this motion: continuing is bitwise the same; data is current. "
          "ValueError for another motion's checkpoint (layout, model or configuration).")
      .def_prop_ro("status", [](const PyMotion &p) { return p.motion.status(); })
      .def_prop_ro("reason", [](const PyMotion &p) { return p.motion.reason(); })
      .def_prop_ro("fault_cause", [](const PyMotion &p) { return cause_tuple(p.motion.fault_cause()); },
                   "The check a fault ended the control with: (RolloutCause, index, value), as the terminal record's cause fields; (NONE, -1, 0.0) otherwise, and after start() or restore() (a checkpoint does not hold it; docs/api.md).")
      .def_prop_ro("last", [](const PyMotion &p) { return p.motion.last(); });

  nb::class_<PyMotionPool>(m, "MotionPool")
      .def(
          "__init__",
          [](PyMotionPool *self, Panda &p, MotionConfig c, int workers, bool pin, nb::object law) {
            if (law.is_none()) new (self) PyMotionPool(p, c, workers, pin);
            else new (self) PyMotionPool(p, c, pool_laws(law, workers), pin);
          },
          "panda"_a, "config"_a, "workers"_a, "pin"_a = true, "laws"_a = nb::none(),
          nb::keep_alive<1, 2>(),
          "Batches of Motion rollouts from one checkpoint on a worker pool (docs/rollout.md): "
          "joint position or velocity under the internal joint impedance or Cartesian "
          "impedance controller, or with an external torque (config.external_torque, #97): then "
          "laws is one native law (JointImpedanceLaw or CartesianImpedanceLaw), of which each "
          "worker gets its own copy, taken now. config as Motion's. ValueError for laws without "
          "external_torque, external_torque without laws, a law that leaves its state undeclared "
          "(state_size -1, D4) or one defined in Python.")
      .def_prop_ro("workers", [](const PyMotionPool &p) { return p.pool.workers(); })
      .def_prop_ro("config", [](const PyMotionPool &p) { return p.pool.config(); })
      .def_prop_ro("period_s", [](const PyMotionPool &p) { return p.pool.period_s(); })
      .def_prop_ro("steps_per_period",
                   [](const PyMotionPool &p) { return p.pool.steps_per_period(); })
      .def_prop_ro("trace_columns",
                   [](const PyMotionPool &) { return names(MotionPool::trace_columns()); })
      .def(
          "rollout",
          [](PyMotionPool &p, const Checkpoint &parent, In commands, nb::object periods,
             nb::object finish, nb::object trace, std::optional<In> law_targets, nb::object ids,
             bool terminal, bool children, nb::object bodies, nb::object terminate) {
            const auto turn = one_call(p.calls, "MotionPool");
            check_shape(commands, {-1, -1, 7}, "commands");
            const int n = static_cast<int>(commands.shape(0));
            const int T = static_cast<int>(commands.shape(1));
            const double *lt = law_targets_of(law_targets, n, T, p.width);
            const std::vector<int> per = periods_of(periods, n, T, "periods");
            const FinishFlags fin = finish_flags(finish, n);
            Outputs o = outputs_of(ids, terminal, children, size_t(n), terminate);
            const std::span<Checkpoint> kids = children_of(p.children, o, n);
            std::vector<RolloutResult> results(n);
            Traced tr = traced_of(p.pool, p.model, trace, bodies, n, T, terminal);
            {
              gil_release release;
              detail::KernelAccess::rollout(p.pool, parent, commands.data(), 7 * size_t(T),
                                            per.data(), n, kids, results.data(), lt,
                                            size_t(p.width) * T, fin.data(), tr.trace(), o.data(),
                                            tr.spec, o.terminate, o.id_span);
              if (o.terminal) o.start = p.pool.parent_outcome(parent, tr.bodies, tr.start_bodies());
            }
            return batch_of(p.children, results, T, o, tr);
          },
          "parent"_a, "commands"_a, "periods"_a = nb::none(), "finish"_a = nb::none(),
          "trace"_a = false, "law_targets"_a = nb::none(), nb::kw_only(), "ids"_a = nb::none(),
          "terminal"_a = true, "children"_a = true, "bodies"_a = nb::none(), "terminate"_a = nb::none(),
          "Candidate i steps commands[i] (n x T x 7 joint positions or velocities, by the "
          "config's type; its first periods[i] rows, int32) from parent, through the motion's "
          "filter, rate limiter, checks and internal controller. finish (n booleans) makes "
          "candidate i's last period its finishing one: finished at rest, else fault. With laws, "
          "law_targets (n x T x the law's target_width) are the law's targets per period, each "
          "checked by the law's check_target, and finish finishes the generator. Returns a "
          "RolloutBatch (docs/rollout.md); with trace, its trace (n x T x len(trace_columns)) "
          "and valid (n x T). ValueError, before any worker is touched, for a parent of another "
          "model, configuration or layout, a parent that cannot be branched from, or a "
          "malformed or nonfinite input. Releases the GIL. " MJF_OUTCOMES_DOC);
}

// ---- Cartesian motion generators (docs/cartesian.md) ----

struct PyCartesianMotionPool {
  PyCartesianMotionPool(Panda &p, CartesianConfig c, int workers, bool pin)
      : pool(p.panda, c, workers, pin), model(p.panda.model()) {}
  PyCartesianMotionPool(Panda &p, CartesianConfig c, PoolLaws l, bool pin)
      : laws(std::move(l)), width(laws.laws.empty() ? 0 : laws.laws[0]->target_width()),
        pool(p.panda, c, std::span<TorqueLaw *const>(laws.laws), pin), model(p.panda.model()) {}
  PoolLaws laws;
  int width = 0;
  CartesianMotionPool pool;
  std::vector<Checkpoint> children;
  const mjModel *model;
  std::timed_mutex calls;  // one_call's
};

struct PyCartesian {
  PyCartesian(Panda &p, CartesianConfig c) : motion(p.panda, c), panda(&p) {}
  PyCartesian(Panda &p, CartesianConfig c, TorqueLaw &law)
      : motion(p.panda, c, law), width(law.target_width()), panda(&p), law(&law) {}
  CartesianMotion motion;
  int width = 0;  // with an external torque: the law's target width
  Panda *panda;             // kept alive by the constructor's keep_alive
  TorqueLaw *law = nullptr;  // likewise, with an external torque
};

// A Cartesian motion's trace as per-period arrays: poses n x 4 x 4 (row-major), twists n x 6.
nb::dict cartesian_trace_dict(const std::vector<CartesianPeriod> &t, bool pose,
                             bool external = false) {
  using P = CartesianPeriod;
  const size_t n = t.size();
  nb::dict out;
  auto period = owned<std::int64_t>({n});
  auto time = owned<double>({n}), ik_residual = owned<double>({n});
  auto flags = owned<std::uint32_t>({n});
  auto status = owned<int>({n}), ik_iterations = owned<int>({n});
  auto elbow = owned<bool>({n});
  auto delbow = owned<double>({n}), ddelbow = owned<double>({n});
  for (size_t i = 0; i < n; ++i) {
    period.data()[i] = t[i].period, time.data()[i] = t[i].time;
    flags.data()[i] = t[i].flags, status.data()[i] = static_cast<int>(t[i].status);
    ik_iterations.data()[i] = t[i].ik_iterations, ik_residual.data()[i] = t[i].ik_residual;
    elbow.data()[i] = t[i].elbow;
    delbow.data()[i] = t[i].delbow_c, ddelbow.data()[i] = t[i].ddelbow_c;
  }
  out["period"] = period, out["time"] = time, out["flags"] = flags, out["status"] = status;
  out["ik_iterations"] = ik_iterations, out["ik_residual"] = ik_residual;
  out["elbow"] = elbow, out["delbow_c"] = delbow, out["ddelbow_c"] = ddelbow;
  const auto poses = [&](std::array<double, 16> P::*f) {
    auto a = owned<double>({n, 4, 4});
    for (size_t i = 0; i < n; ++i) to_row_major((t[i].*f).data(), a.data() + 16 * i);
    return a;
  };
  const auto twists = [&](std::array<double, 16> P::*f) {
    auto a = owned<double>({n, 6});
    for (size_t i = 0; i < n; ++i)
      std::copy((t[i].*f).begin(), (t[i].*f).begin() + 6, a.data() + 6 * i);
    return a;
  };
  if (pose) {
    out["command"] = poses(&P::command), out["published"] = poses(&P::published);
  } else {
    out["command"] = twists(&P::command), out["published"] = twists(&P::published);
  }
  out["O_T_EE_c"] = poses(&P::O_T_EE_c);
  out["O_T_EE"] = poses(&P::O_T_EE);
  const auto rows = [&](auto f, size_t width) {
    auto a = owned<double>({n, width});
    for (size_t i = 0; i < n; ++i) {
      const auto &v = t[i].*f;
      std::copy(v.begin(), v.end(), a.data() + width * i);
    }
    return a;
  };
  out["O_dP_EE_c"] = rows(&P::O_dP_EE_c, 6), out["O_ddP_EE_c"] = rows(&P::O_ddP_EE_c, 6);
  out["elbow_command"] = rows(&P::elbow_command, 2);
  out["elbow_published"] = rows(&P::elbow_published, 2);
  out["elbow_c"] = rows(&P::elbow_c, 2);
  out["q_d"] = rows(&P::q_d, 7), out["dq_d"] = rows(&P::dq_d, 7), out["ddq_d"] = rows(&P::ddq_d, 7);
  out["q"] = rows(&P::q, 7), out["dq"] = rows(&P::dq, 7), out["tau"] = rows(&P::tau, 7);
  if (external) {
    out["tau_task"] = rows(&P::tau_task, 7), out["tau_requested"] = rows(&P::tau_requested, 7);
    out["tau_published"] = rows(&P::tau_published, 7), out["coriolis"] = rows(&P::coriolis, 7);
  }
  return out;
}

void bind_cartesian(nb::module_ &m) {
  nb::enum_<CartesianType>(m, "CartesianType", nb::is_arithmetic())
      .value("POSE", CartesianType::kPose)
      .value("VELOCITY", CartesianType::kVelocity);

  nb::class_<CartesianConfig>(m, "CartesianConfig")
      .def(nb::init<>())
      .def(
          "__init__",
          [](CartesianConfig *c, CartesianType type) {
            new (c) CartesianConfig{};
            c->type = type;
          },
          "type"_a)
      .def_rw("type", &CartesianConfig::type)
      .def_rw("controller", &CartesianConfig::controller)
      .def_rw("limit_rate", &CartesianConfig::limit_rate)
      .def_rw("cutoff_frequency", &CartesianConfig::cutoff_frequency)
      .def_rw("rest_velocity", &CartesianConfig::rest_velocity)
      .def_rw("stop_deceleration", &CartesianConfig::stop_deceleration)
      .def_rw("max_stop_periods", &CartesianConfig::max_stop_periods)
      .def_prop_rw(
          "F_T_NE", [](const CartesianConfig &c) { return matrix_of(c.F_T_NE); },
          [](CartesianConfig &c, In a) { c.F_T_NE = transform_of(a, "F_T_NE"); },
          nb::for_getter(nb::rv_policy::move),
          "Flange to nominal end effector, 4 x 4 (default: the Franka Hand's).")
      .def_prop_rw(
          "NE_T_EE", [](const CartesianConfig &c) { return matrix_of(c.NE_T_EE); },
          [](CartesianConfig &c, In a) { c.NE_T_EE = transform_of(a, "NE_T_EE"); },
          nb::for_getter(nb::rv_policy::move),
          "Nominal to actual end effector, 4 x 4 (libfranka's setEE; default identity).")
      .def_rw("external_torque", &CartesianConfig::external_torque)
      .def_rw("torque", &CartesianConfig::torque)
      .def_rw("add_coriolis", &CartesianConfig::add_coriolis)
      .def_rw("cartesian_stiffness", &CartesianConfig::cartesian_stiffness,
              "Under the internal Cartesian impedance controller, as MotionConfig's.")
      .def_prop_rw(
          "EE_T_K", [](const CartesianConfig &c) { return matrix_of(c.EE_T_K); },
          [](CartesianConfig &c, In a) { c.EE_T_K = transform_of(a, "EE_T_K"); },
          nb::for_getter(nb::rv_policy::move),
          "Under the internal Cartesian impedance controller, as MotionConfig's.");

  nb::class_<PyCartesian>(m, "CartesianMotion")
      .def(nb::init<Panda &, CartesianConfig>(), "panda"_a, "config"_a = CartesianConfig{},
           nb::keep_alive<1, 2>(),
           "A Cartesian pose or Cartesian velocity motion on a 1 ms Panda model "
           "(docs/cartesian.md).")
      .def(nb::init<Panda &, CartesianConfig, TorqueLaw &>(), "panda"_a, "config"_a, "law"_a,
           nb::keep_alive<1, 2>(), nb::keep_alive<1, 4>(),
           "With an external torque (config.external_torque): the generator and a native torque "
           "law in one motion (docs/motion.md, 'With an external torque').")
      .def_prop_ro("config", [](const PyCartesian &p) { return p.motion.config(); })
      .def_prop_ro(
          "panda", [](const PyCartesian &c) -> Panda & { return *c.panda; },
          nb::rv_policy::reference,
          "The Panda this control was built on (read-only; make_pool reads it).")
      .def(
          "pose",
          [](const PyCartesian &c, nb::object data) {
            return pose_of(c.panda->panda, data,
                end_effector(c.motion.config().F_T_NE, c.motion.config().NE_T_EE));
          },
          "data"_a, kPoseDoc)
      .def_prop_ro(
          "law", [](const PyCartesian &c) { return c.law; }, nb::rv_policy::reference,
          "The torque law this motion was built with (config.external_torque), or None "
          "(read-only; make_pool reads it).")
      .def(
          "start",
          [](PyCartesian &p, nb::object data) {
            p.motion.start(address_of<mjData>(data, "MjData"));
          },
          "data"_a,
          "Start at data's state: the desired joints are the measured ones, the desired pose "
          "their forward kinematics, at rest.")
      .def(
          "step",
          [](PyCartesian &p, nb::object data, In command, std::optional<In> elbow,
             nb::object finished, std::optional<In> target) {
            const bool pose = p.motion.config().type == CartesianType::kPose;
            std::array<double, 16> c{};
            if (pose) {
              c = transform_of(command, "command");
            } else {
              check_shape(command, {6}, "command");
              std::copy(command.data(), command.data() + 6, c.begin());
            }
            std::array<double, 2> e{};
            if (elbow) {
              check_shape(*elbow, {2}, "elbow");
              e = {elbow->data()[0], elbow->data()[1]};
            }
            mjData *d = address_of<mjData>(data, "MjData");
            if (p.motion.config().external_torque) {
              if (!target) throw nb::value_error("a motion with an external torque needs a target");
              const std::vector<double> t = targets_of(*target, p.width, 1, "target");
              const MotionFinish f = finish_of(finished);
              gil_release release;
              p.motion.step(d, c.data(), elbow ? e.data() : nullptr, t.data(), f);
              return;
            }
            if (target) throw nb::value_error("a target needs an external torque");
            const bool f = nb::cast<bool>(finished);
            gil_release release;
            p.motion.step(d, c.data(), elbow ? e.data() : nullptr, f);
          },
          "data"_a, "command"_a, "elbow"_a = nb::none(), "finished"_a = false,
          "target"_a = nb::none(),
          "One 1 ms control period: a pose (4 x 4) or a twist (6), and optionally an elbow "
          "[q3, sign]; finished makes it the last. With an external torque, as Motion.step.")
      .def("stop", [](PyCartesian &p) { p.motion.stop(); },
           "Interrupt: from the next period, bring the motion to rest.")
      .def(
          "run",
          [](PyCartesian &p, nb::object data, In commands, std::optional<In> elbows,
             nb::object finish, std::optional<In> targets) {
            const bool pose = p.motion.config().type == CartesianType::kPose;
            std::vector<double> flat;
            int n;
            if (pose) {
              check_shape(commands, {-1, 4, 4}, "commands");
              n = static_cast<int>(commands.shape(0));
              flat.resize(16 * size_t(n));
              for (int k = 0; k < n; ++k)
                to_column_major(commands.data() + 16 * k, flat.data() + 16 * k);
            } else {
              check_shape(commands, {-1, 6}, "commands");
              n = static_cast<int>(commands.shape(0));
              flat.assign(commands.data(), commands.data() + 6 * size_t(n));
            }
            if (elbows) {
              check_shape(*elbows, {-1, 2}, "elbows");
              if (static_cast<int>(elbows->shape(0)) != n)
                throw nb::value_error("elbows must have one row per command");
            }
            mjData *d = address_of<mjData>(data, "MjData");
            std::vector<CartesianPeriod> trace;
            trace.reserve(n);
            if (p.motion.config().external_torque) {
              if (!targets) throw nb::value_error("a motion with an external torque needs targets");
              const std::vector<double> t = targets_of(*targets, p.width, n, "targets");
              const MotionFinish f = finish_of(finish);
              {
                gil_release release;
                p.motion.run(d, flat.data(), n, elbows ? elbows->data() : nullptr, t.data(), f,
                             &trace);
              }
              return cartesian_trace_dict(trace, pose, true);
            }
            if (targets) throw nb::value_error("targets need an external torque");
            const bool f = nb::cast<bool>(finish);
            {
              gil_release release;
              p.motion.run(d, flat.data(), n, elbows ? elbows->data() : nullptr, f, &trace);
            }
            return cartesian_trace_dict(trace, pose,
                                        p.motion.config().controller ==
                                            InternalController::kCartesianImpedance);
          },
          "data"_a, "commands"_a, "elbows"_a = nb::none(), "finish"_a = true,
          "targets"_a = nb::none(),
          "Step through commands (n x 4 x 4 poses or n x 6 twists) and optional elbows (n x 2) "
          "until the motion ends; with finish, the last command finishes it. Returns per-period "
          "arrays (docs/cartesian.md). With an external torque, as Motion.run. Releases the GIL.")
      .def(
          "capture",
          [](const PyCartesian &p, nb::object data) {
            return p.motion.capture(address_of<const mjData>(data, "MjData"));
          },
          "data"_a,
          "The motion's and data's whole state, a Checkpoint: layout cartesian_motion under the "
          "internal joint impedance controller, else cartesian_motion_external.")
      .def(
          "restore",
          [](PyCartesian &p, nb::object data, const Checkpoint &cp) {
            p.motion.restore(address_of<mjData>(data, "MjData"), cp);
          },
          "data"_a, "checkpoint"_a,
          "Restore a capture() of this motion's model: continuing is bitwise the same.")
      .def(
          "forward",
          [](const PyCartesian &p, In q) {
            check_shape(q, {7}, "q");
            std::array<double, 7> a;
            std::copy(q.data(), q.data() + 7, a.begin());
            return matrix_of(p.motion.forward(a));
          },
          "q"_a, "O_T_EE (4 x 4) of joints q: the robot model's kinematics and end effector.")
      .def_prop_ro("status", [](const PyCartesian &p) { return p.motion.status(); })
      .def_prop_ro("reason", [](const PyCartesian &p) { return p.motion.reason(); })
      .def_prop_ro("fault_cause", [](const PyCartesian &p) { return cause_tuple(p.motion.fault_cause()); },
                   "The check a fault ended the control with: (RolloutCause, index, value), as the terminal record's cause fields; (NONE, -1, 0.0) otherwise, and after start() or restore() (a checkpoint does not hold it; docs/api.md).")
      .def_prop_ro("q_d", [](const PyCartesian &p) { return p.motion.q_d(); });

  nb::class_<PyCartesianMotionPool>(m, "CartesianMotionPool")
      .def(
          "__init__",
          [](PyCartesianMotionPool *self, Panda &p, CartesianConfig c, int workers, bool pin,
             nb::object law) {
            if (law.is_none()) new (self) PyCartesianMotionPool(p, c, workers, pin);
            else new (self) PyCartesianMotionPool(p, c, pool_laws(law, workers), pin);
          },
          "panda"_a, "config"_a, "workers"_a, "pin"_a = true, "laws"_a = nb::none(),
          nb::keep_alive<1, 2>(),
          "Batches of CartesianMotion rollouts from one checkpoint on a worker pool "
          "(docs/rollout.md): poses or twists, with or without the elbow, under the internal "
          "joint impedance or Cartesian impedance controller, or with an external torque and "
          "laws as MotionPool's. config as CartesianMotion's.")
      .def_prop_ro("workers", [](const PyCartesianMotionPool &p) { return p.pool.workers(); })
      .def_prop_ro("config", [](const PyCartesianMotionPool &p) { return p.pool.config(); })
      .def_prop_ro("period_s", [](const PyCartesianMotionPool &p) { return p.pool.period_s(); })
      .def_prop_ro("steps_per_period",
                   [](const PyCartesianMotionPool &p) { return p.pool.steps_per_period(); })
      .def_prop_ro("trace_columns", [](const PyCartesianMotionPool &) {
        return names(CartesianMotionPool::trace_columns());
      })
      .def(
          "rollout",
          [](PyCartesianMotionPool &p, const Checkpoint &parent, In commands, nb::object periods,
             std::optional<In> elbows, nb::object finish, nb::object trace,
             std::optional<In> law_targets, nb::object ids, bool terminal, bool children,
             nb::object bodies, nb::object terminate) {
            const auto turn = one_call(p.calls, "CartesianMotionPool");
            const bool pose = p.pool.config().type == CartesianType::kPose;
            if (pose)
              check_shape(commands, {-1, -1, 4, 4}, "commands (n x T x 4 x 4 poses)");
            else
              check_shape(commands, {-1, -1, 6}, "commands (n x T x 6 twists)");
            const int n = static_cast<int>(commands.shape(0));
            const int T = static_cast<int>(commands.shape(1));
            if (elbows) check_shape(*elbows, {n, T, 2}, "elbows (n x T x 2)");
            const double *lt = law_targets_of(law_targets, n, T, p.width);
            const std::vector<int> per = periods_of(periods, n, T, "periods");
            const FinishFlags fin = finish_flags(finish, n);
            Outputs o = outputs_of(ids, terminal, children, size_t(n), terminate);
            const std::span<Checkpoint> kids = children_of(p.children, o, n);
            std::vector<RolloutResult> results(n);
            Traced tr = traced_of(p.pool, p.model, trace, bodies, n, T, terminal);
            {
              gil_release release;
              detail::KernelAccess::rollout(
                  p.pool, parent, commands.data(), size_t(pose ? 16 : 6) * T,
                  elbows ? elbows->data() : nullptr, 2 * size_t(T), per.data(), n, kids,
                  results.data(), lt, size_t(p.width) * T, fin.data(), tr.trace(), o.data(),
                  tr.spec, o.terminate, o.id_span);
              if (o.terminal) o.start = p.pool.parent_outcome(parent, tr.bodies, tr.start_bodies());
            }
            return batch_of(p.children, results, T, o, tr);
          },
          "parent"_a, "commands"_a, "periods"_a = nb::none(), "elbows"_a = nb::none(),
          "finish"_a = nb::none(), "trace"_a = false, "law_targets"_a = nb::none(), nb::kw_only(),
          "ids"_a = nb::none(), "terminal"_a = true, "children"_a = true, "bodies"_a = nb::none(), "terminate"_a = nb::none(),
          "Candidate i steps commands[i] (n x T x 4 x 4 poses, row-major, or n x T x 6 twists, "
          "by the config's type; its first periods[i] rows, int32) and, if given, elbows[i] "
          "(n x T x 2) from parent, through the motion's filter, rate limiter, checks, inverse "
          "kinematics and internal controller. finish and law_targets (a CartesianImpedanceLaw's: "
          "16 values column-major, as the law takes them) as MotionPool's. Returns a RolloutBatch "
          "(docs/rollout.md); with trace, its trace (n x T x len(trace_columns)) and valid "
          "(n x T). ValueError, before any worker is touched, for a parent of another model, "
          "configuration or layout, a parent that cannot be branched from, or a malformed or "
          "nonfinite input. Releases the GIL. " MJF_OUTCOMES_DOC);

  // Private, for the FCI shim (python/mj_franka/fci.py): the internal Cartesian impedance
  // controller's task and null-space torque (7, without Coriolis), as a native Motion or
  // CartesianMotion under it computes it (src/internal_impedance.hpp), on panda's servo gains.
  // Transforms are 16 column-major values, as on the wire.
  m.def(
      "_internal_cartesian_impedance",
      [](Panda &p, In q, In dq, In O_T_EE_d, In q_d, In dq_d, In K_x, In F_T_NE, In NE_T_EE,
         In EE_T_K) {
        const auto take = [](const In &a, auto &out, const char *name) {
          check_shape(a, {static_cast<long>(out.size())}, name);
          std::copy(a.data(), a.data() + out.size(), out.begin());
        };
        std::array<double, 16> f_t_ne, ne_t_ee, ee_t_k;
        std::array<double, 6> k;
        take(F_T_NE, f_t_ne, "F_T_NE"), take(NE_T_EE, ne_t_ee, "NE_T_EE");
        take(EE_T_K, ee_t_k, "EE_T_K"), take(K_x, k, "K_x");
        internal_impedance::check(k, ee_t_k, false);
        std::array<double, 7> a_q, a_dq, a_q_d, a_dq_d, tau{};
        std::array<double, 16> o_t_ee_d;
        take(q, a_q, "q"), take(dq, a_dq, "dq"), take(O_T_EE_d, o_t_ee_d, "O_T_EE_d");
        take(q_d, a_q_d, "q_d"), take(dq_d, a_dq_d, "dq_d");
        internal_impedance::torque(p.panda, end_effector(f_t_ne, ne_t_ee), ee_t_k, k, a_q, a_dq,
                                   o_t_ee_d, a_q_d, a_dq_d, tau.data());
        return tau;
      },
      "panda"_a, "q"_a, "dq"_a, "O_T_EE_d"_a, "q_d"_a, "dq_d"_a, "K_x"_a, "F_T_NE"_a,
      "NE_T_EE"_a, "EE_T_K"_a);

  // Private, for the FCI shim (python/mj_franka/fci.py): CartesianMotion's desired state for one
  // period, its steps 3 and 5 without their checks (src/cartesian_desired.hpp). Poses are 16
  // column-major values, as on the wire.
  m.def(
      "_cartesian_desired",
      [](bool pose, In published, std::optional<In> elbow, In F_T_NE, In NE_T_EE, In O_T_EE_c,
         In O_dP_EE_c,
         In elbow_c, double delbow_c, In q_d, In dq_d) {
        const auto take = [](const In &a, size_t n, const char *name) {
          check_shape(a, {static_cast<long>(n)}, name);
          return std::vector<double>(a.data(), a.data() + n);
        };
        const auto arr16 = [&](const In &a, const char *name) {
          std::array<double, 16> t;
          const auto v = take(a, 16, name);
          std::copy(v.begin(), v.end(), t.begin());
          return t;
        };
        std::array<double, 16> pub{};
        const auto v = take(published, pose ? 16 : 6, "published");
        std::copy(v.begin(), v.end(), pub.begin());
        std::array<double, 2> e{};
        if (elbow) {
          const auto w = take(*elbow, 2, "elbow");
          e = {w[0], w[1]};
        }
        std::array<double, 6> dP;
        std::array<double, 2> el;
        std::array<double, 7> q, dq;
        auto w = take(O_dP_EE_c, 6, "O_dP_EE_c");
        std::copy(w.begin(), w.end(), dP.begin());
        w = take(elbow_c, 2, "elbow_c");
        std::copy(w.begin(), w.end(), el.begin());
        w = take(q_d, 7, "q_d");
        std::copy(w.begin(), w.end(), q.begin());
        w = take(dq_d, 7, "dq_d");
        std::copy(w.begin(), w.end(), dq.begin());
        const CartesianDesired n =
            cartesian_desired(pose, pub, elbow ? e.data() : nullptr,
                              end_effector(arr16(F_T_NE, "F_T_NE"), arr16(NE_T_EE, "NE_T_EE")),
                              arr16(O_T_EE_c, "O_T_EE_c"), dP, el, delbow_c, q, dq);
        nb::dict out;
        out["O_T_EE_c"] = n.O_T_EE_c, out["O_dP_EE_c"] = n.O_dP_EE_c;
        out["O_ddP_EE_c"] = n.O_ddP_EE_c, out["elbow_c"] = n.elbow_c;
        out["delbow_c"] = n.delbow_c, out["ddelbow_c"] = n.ddelbow_c;
        out["q_d"] = n.q_d, out["dq_d"] = n.dq_d, out["ddq_d"] = n.ddq_d;
        out["ik_converged"] = n.ik_converged, out["ik_iterations"] = n.ik_iterations;
        out["ik_residual"] = n.ik_residual;
        return out;
      },
      "pose"_a, "published"_a, "elbow"_a.none(), "F_T_NE"_a, "NE_T_EE"_a, "O_T_EE_c"_a, "O_dP_EE_c"_a,
      "elbow_c"_a, "delbow_c"_a, "q_d"_a, "dq_d"_a);

  // Private, for the FCI shim (#79): the motion generator checks native Motion and
  // CartesianMotion run (src/generator_checks.hpp), on a desired state the shim derived. Each
  // returns libfranka's error name, or None.
  const auto arr = [](const In &a, const char *name, auto &out) {
    check_shape(a, {static_cast<long>(out.size())}, name);
    std::copy(a.data(), a.data() + out.size(), out.begin());
  };
  m.def(
      "_joint_generator_error",
      [arr](const Panda &p, In q_d, In dq_d, In ddq_d,
            In ddq_d_last) -> std::optional<std::string> {
        std::array<double, 7> q, dq, ddq, ddq_last;
        arr(q_d, "q_d", q), arr(dq_d, "dq_d", dq), arr(ddq_d, "ddq_d", ddq);
        arr(ddq_d_last, "ddq_d_last", ddq_last);
        const char *e =
            generator_checks::joint_error(p.panda, p.panda.config(), q, dq, ddq, ddq_last);
        if (!e) return std::nullopt;
        return std::string(e);
      },
      "panda"_a, "q_d"_a, "dq_d"_a, "ddq_d"_a, "ddq_d_last"_a);
  // Private, for the FCI shim (#97): the first joint whose joint velocity command no libfranka
  // 0.9.2 torque control could send from a state with these dq_d and ddq_d, or -1
  // (src/v5_velocity.hpp).
  m.def(
      "_torque_only_velocity_outside",
      [arr](In dq_c, In dq_d, In ddq_d) {
        std::array<double, 7> c, d, dd;
        arr(dq_c, "dq_c", c), arr(dq_d, "dq_d", d), arr(ddq_d, "ddq_d", dd);
        return fci_v5::torque_only_velocity_outside(c, d, dd);
      },
      "dq_c"_a, "dq_d"_a, "ddq_d"_a);
  m.def(
      "_cartesian_generator_error",
      [arr](const Panda &p, In O_dP_EE_c, In O_ddP_EE_c, In O_ddP_EE_c_last, double delbow_c,
            double ddelbow_c, double ddelbow_c_last, bool ik_converged, double elbow_sign,
            In q_d, In dq_d, In ddq_d) -> std::optional<std::string> {
        std::array<double, 6> dP, ddP, ddP_last;
        std::array<double, 7> q, dq, ddq;
        arr(O_dP_EE_c, "O_dP_EE_c", dP), arr(O_ddP_EE_c, "O_ddP_EE_c", ddP);
        arr(O_ddP_EE_c_last, "O_ddP_EE_c_last", ddP_last);
        arr(q_d, "q_d", q), arr(dq_d, "dq_d", dq), arr(ddq_d, "ddq_d", ddq);
        const PandaConfig &pc = p.panda.config();
        const char *e = generator_checks::cartesian_error(pc, dP, ddP, ddP_last, delbow_c,
                                                          ddelbow_c, ddelbow_c_last);
        // In the order native CartesianMotion reports them (its steps 4 and 5).
        if (!e && !ik_converged)
          e = "no inverse kinematics solution near the desired joints (model)";
        if (!e) e = generator_checks::cartesian_joint_error(p.panda, pc, elbow_sign, q, dq, ddq);
        if (!e) return std::nullopt;
        return std::string(e);
      },
      "panda"_a, "O_dP_EE_c"_a, "O_ddP_EE_c"_a, "O_ddP_EE_c_last"_a, "delbow_c"_a, "ddelbow_c"_a,
      "ddelbow_c_last"_a, "ik_converged"_a, "elbow_sign"_a, "q_d"_a, "dq_d"_a, "ddq_d"_a);
}

// ---- external torque control (docs/torque.md) ----

struct PyTorque {
  PyTorque(Panda &p, TorqueConfig c, bool check_rate)
      : control(p.panda, c, check_rate), panda(&p) {}
  TorqueControl control;
  Panda *panda;  // kept alive by the constructor's keep_alive
};

struct PyTorquePool {
  PyTorquePool(Panda &p, TorqueConfig c, int workers, bool pin, bool check_rate)
      : pool(p.panda, c, check_rate, workers, pin), model(p.panda.model()) {}
  TorquePool pool;
  std::vector<Checkpoint> children;
  const mjModel *model;
  std::timed_mutex calls;  // one_call's
};

struct PyJointImpedancePool {
  PyJointImpedancePool(Panda &p, int workers, bool pin)
      : pool(p.panda, workers, pin), model(p.panda.model()) {}
  JointImpedancePool pool;
  std::vector<Checkpoint> children;
  const mjModel *model;
  std::timed_mutex calls;  // one_call's
};

nb::dict torque_trace_dict(const std::vector<TorqueStep> &t) {
  using P = TorqueStep;
  const size_t n = t.size();
  nb::dict out;
  auto period = owned<std::int64_t>({n});
  auto time = owned<double>({n}), reflex_use = owned<double>({n});
  auto flags = owned<std::uint32_t>({n});
  auto status = owned<int>({n});
  for (size_t i = 0; i < n; ++i) {
    period.data()[i] = t[i].period, time.data()[i] = t[i].time;
    flags.data()[i] = t[i].flags, status.data()[i] = static_cast<int>(t[i].status);
    reflex_use.data()[i] = t[i].reflex_use;
  }
  out["period"] = period, out["time"] = time, out["flags"] = flags, out["status"] = status;
  out["reflex_use"] = reflex_use;
  const auto rows = [&](auto f, size_t width) {
    auto a = owned<double>({n, width});
    for (size_t i = 0; i < n; ++i) {
      const auto &v = t[i].*f;
      std::copy(v.begin(), v.end(), a.data() + width * i);
    }
    return a;
  };
  out["requested"] = rows(&P::requested, 7), out["published"] = rows(&P::published, 7);
  out["applied"] = rows(&P::applied, 7), out["coriolis"] = rows(&P::coriolis, 7);
  out["q"] = rows(&P::q, 7), out["dq"] = rows(&P::dq, 7), out["load"] = rows(&P::load, 13);
  return out;
}

void bind_torque(nb::module_ &m) {
  m.attr("TORQUE_FILTERED") = static_cast<std::uint32_t>(kTorqueFiltered);
  m.attr("TORQUE_LIMITED") = static_cast<std::uint32_t>(kTorqueLimited);
  m.attr("TORQUE_SATURATED") = static_cast<std::uint32_t>(kTorqueSaturated);

  nb::class_<TorqueConfig>(m, "TorqueConfig")
      .def(nb::init<>())
      .def(
          "__init__",
          [](TorqueConfig *c, bool limit_rate, double cutoff_frequency) {
            new (c) TorqueConfig{limit_rate, cutoff_frequency};
          },
          "limit_rate"_a, "cutoff_frequency"_a = 100.0)
      .def_rw("limit_rate", &TorqueConfig::limit_rate)
      .def_rw("cutoff_frequency", &TorqueConfig::cutoff_frequency);

  nb::class_<TorqueStep>(m, "TorqueStep")
      .def_ro("period", &TorqueStep::period)
      .def_ro("time", &TorqueStep::time)
      .def_ro("flags", &TorqueStep::flags)
      .def_ro("status", &TorqueStep::status)
      .def_ro("requested", &TorqueStep::requested)
      .def_ro("published", &TorqueStep::published)
      .def_ro("applied", &TorqueStep::applied)
      .def_ro("coriolis", &TorqueStep::coriolis)
      .def_ro("q", &TorqueStep::q)
      .def_ro("dq", &TorqueStep::dq)
      .def_ro("load", &TorqueStep::load)
      .def_ro("reflex_use", &TorqueStep::reflex_use);

  nb::class_<PyTorque>(m, "TorqueControl")
      .def(nb::init<Panda &, TorqueConfig, bool>(), "panda"_a, "config"_a = TorqueConfig{},
           "check_rate"_a = true, nb::keep_alive<1, 2>(),
           "External torque control (libfranka's Torques callback) on a 1 ms Panda model "
           "(docs/torque.md). check_rate: the robot's torque rate check (rate_error), on as on "
           "the robot.")
      .def_prop_ro("config", [](const PyTorque &p) { return p.control.config(); })
      .def_prop_ro(
          "panda", [](const PyTorque &c) -> Panda & { return *c.panda; },
          nb::rv_policy::reference,
          "The Panda this control was built on (read-only; make_pool reads it).")
      .def(
          "pose",
          [](const PyTorque &c, nb::object data) {
            return pose_of(c.panda->panda, data, kHandF_T_EE);
          },
          "data"_a, kPoseDoc)
      .def_prop_ro("check_rate", [](const PyTorque &p) { return p.control.check_rate(); })
      .def(
          "start",
          [](PyTorque &p, nb::object data, std::optional<In> tau_J_d) {
            mjData *d = address_of<mjData>(data, "MjData");
            if (!tau_J_d) return p.control.start(d);
            check_shape(*tau_J_d, {7}, "tau_J_d");
            std::array<double, 7> v;
            std::copy(tau_J_d->data(), tau_J_d->data() + 7, v.begin());
            p.control.start(d, v);
          },
          "data"_a, "tau_J_d"_a = nb::none(),
          "Start at data's state and make data current. tau_J_d: the torque the robot last "
          "reported publishing, which the filter, limiter and rate check start from (default: "
          "none published, zero).")
      .def(
          "rate_error",
          [](const PyTorque &p, In tau, std::optional<In> tau_J_d) -> nb::object {
            check_shape(tau, {7}, "tau");
            std::array<double, 7> v, last = p.control.tau_J_d();
            std::copy(tau.data(), tau.data() + 7, v.begin());
            if (tau_J_d) {
              check_shape(*tau_J_d, {7}, "tau_J_d");
              std::copy(tau_J_d->data(), tau_J_d->data() + 7, last.begin());
            }
            const char *e = p.control.rate_error(v, last);
            return e ? nb::object(nb::str(e)) : nb::object(nb::none());
          },
          "tau"_a, "tau_J_d"_a = nb::none(),
          "The robot's torque rate check on a torque it would receive next: "
          "'controller_torque_discontinuity' if it changes faster than max_torque_rate from "
          "the last published torque on any joint (tau_J_d: the one the robot reported; default "
          "this control's), otherwise None.")
      .def(
          "step",
          [](PyTorque &p, nb::object data, In tau) {
            check_shape(tau, {7}, "tau");
            mjData *d = address_of<mjData>(data, "MjData");
            gil_release release;
            return p.control.step(d, tau.data());
          },
          "data"_a, "tau"_a,
          "One 1 ms control period: seven joint torques without gravity (N m; Coriolis is the "
          "caller's). Leaves data current for the next.")
      .def(
          "run",
          [](PyTorque &p, nb::object data, In taus) {
            check_shape(taus, {-1, 7}, "taus");
            mjData *d = address_of<mjData>(data, "MjData");
            const int n = static_cast<int>(taus.shape(0));
            std::vector<TorqueStep> trace;
            trace.reserve(n);
            {
              gil_release release;
              p.control.run(d, taus.data(), n, &trace);
            }
            return torque_trace_dict(trace);
          },
          "data"_a, "taus"_a,
          "Step through torques (n x 7) until the control ends. Returns per-period arrays: "
          "period, time, flags, status, requested, published, applied, coriolis, q, dq, load, "
          "reflex_use. Releases the GIL.")
      .def(
          "coriolis",
          [](const PyTorque &p, nb::object data) {
            const auto c = p.control.coriolis(address_of<const mjData>(data, "MjData"));
            auto out = owned<double>({7});
            std::copy(c.begin(), c.end(), out.data());
            return out;
          },
          "data"_a, "The arm's Coriolis torque at data's state: qfrc_bias - qfrc_gravcomp.")
      .def(
          "capture",
          [](const PyTorque &p, nb::object data) {
            return p.control.capture(address_of<const mjData>(data, "MjData"));
          },
          "data"_a, "The control's and data's whole state, as a Checkpoint.")
      .def(
          "restore",
          [](PyTorque &p, nb::object data, const Checkpoint &cp) {
            p.control.restore(address_of<mjData>(data, "MjData"), cp);
          },
          "data"_a, "checkpoint"_a,
          "Restore a capture() of this control's model: continuing is bitwise the same.")
      .def_prop_ro("status", [](const PyTorque &p) { return p.control.status(); })
      .def_prop_ro("reason", [](const PyTorque &p) { return p.control.reason(); })
      .def_prop_ro("fault_cause", [](const PyTorque &p) { return cause_tuple(p.control.fault_cause()); },
                   "The check a fault ended the control with: (RolloutCause, index, value), as the terminal record's cause fields; (NONE, -1, 0.0) otherwise, and after start() or restore() (a checkpoint does not hold it; docs/api.md).")
      .def_prop_ro("last", [](const PyTorque &p) { return p.control.last(); })
      .def_prop_ro("tau_J_d", [](const PyTorque &p) { return p.control.tau_J_d(); });

  nb::class_<PyTorquePool>(m, "TorquePool")
      .def(nb::init<Panda &, TorqueConfig, int, bool, bool>(), "panda"_a, "config"_a, "workers"_a,
           "pin"_a = true, "check_rate"_a = true, nb::keep_alive<1, 2>(),
           "Batches of TorqueControl rollouts from one checkpoint on a worker pool "
           "(docs/rollout.md). config and check_rate as TorqueControl's.")
      .def_prop_ro("workers", [](const PyTorquePool &p) { return p.pool.workers(); })
      .def_prop_ro("config", [](const PyTorquePool &p) { return p.pool.config(); })
      .def_prop_ro("check_rate", [](const PyTorquePool &p) { return p.pool.check_rate(); })
      .def_prop_ro("period_s", [](const PyTorquePool &p) { return p.pool.period_s(); })
      .def_prop_ro("steps_per_period",
                   [](const PyTorquePool &p) { return p.pool.steps_per_period(); })
      .def_prop_ro("trace_columns",
                   [](const PyTorquePool &) { return names(TorquePool::trace_columns()); })
      .def(
          "rollout",
          [](PyTorquePool &p, const Checkpoint &parent, In commands, nb::object periods,
             nb::object trace, nb::object ids, bool terminal, bool children, nb::object bodies, nb::object terminate) {
            const auto turn = one_call(p.calls, "TorquePool");
            check_shape(commands, {-1, -1, 7}, "commands");
            const int n = static_cast<int>(commands.shape(0));
            const int T = static_cast<int>(commands.shape(1));
            const std::vector<int> per = periods_of(periods, n, T, "periods");
            Outputs o = outputs_of(ids, terminal, children, size_t(n), terminate);
            const std::span<Checkpoint> kids = children_of(p.children, o, n);
            std::vector<RolloutResult> results(n);
            Traced tr = traced_of(p.pool, p.model, trace, bodies, n, T, terminal);
            {
              gil_release release;
              detail::KernelAccess::rollout(p.pool, parent, commands.data(), 7 * size_t(T),
                                            per.data(), n, kids, results.data(), tr.trace(),
                                            o.data(), tr.spec, o.terminate, o.id_span);
              if (o.terminal) o.start = p.pool.parent_outcome(parent, tr.bodies, tr.start_bodies());
            }
            return batch_of(p.children, results, T, o, tr);
          },
          "parent"_a, "commands"_a, "periods"_a = nb::none(), "trace"_a = false, nb::kw_only(),
          "ids"_a = nb::none(), "terminal"_a = true, "children"_a = true, "bodies"_a = nb::none(), "terminate"_a = nb::none(),
          "Candidate i runs commands[i] (n x T x 7 joint torques without gravity, N m; its first "
          "periods[i] rows, int32) from parent, through its own filter, rate limiter, rate check "
          "and reflex. Returns a RolloutBatch (docs/rollout.md); with trace, its trace (n x T x "
          "len(trace_columns)) and valid (n x T). ValueError, before any worker is touched, for "
          "a parent of another model, configuration or layout, a parent that cannot be branched "
          "from, or a malformed or nonfinite input. Releases the GIL. " MJF_OUTCOMES_DOC);
}

// ---- the internal joint impedance controller, driven by a desired state (issue #58) ----

struct PyJointImpedance {
  explicit PyJointImpedance(Panda &p) : control(p.panda), panda(&p) {}
  JointImpedance control;
  Panda *panda;  // kept alive by the constructor's keep_alive
};

void bind_joint_impedance(nb::module_ &m) {
  nb::class_<JointImpedanceStep>(m, "JointImpedanceStep")
      .def_ro("period", &JointImpedanceStep::period)
      .def_ro("time", &JointImpedanceStep::time)
      .def_ro("status", &JointImpedanceStep::status)
      .def_ro("q_d", &JointImpedanceStep::q_d)
      .def_ro("dq_d", &JointImpedanceStep::dq_d)
      .def_ro("q", &JointImpedanceStep::q)
      .def_ro("dq", &JointImpedanceStep::dq)
      .def_ro("tau", &JointImpedanceStep::tau)
      .def_ro("load", &JointImpedanceStep::load)
      .def_ro("reflex_use", &JointImpedanceStep::reflex_use);

  nb::class_<PyJointImpedance>(m, "JointImpedance")
      .def(nb::init<Panda &>(), "panda"_a, nb::keep_alive<1, 2>(),
           "The robot's internal joint impedance controller tracking a desired state the caller "
           "supplies, on a 1 ms Panda model: Motion's step 4 alone, with no filter, rate "
           "limiter or command checks.")
      .def_prop_ro(
          "panda", [](const PyJointImpedance &c) -> Panda & { return *c.panda; },
          nb::rv_policy::reference,
          "The Panda this control was built on (read-only; make_pool reads it).")
      .def(
          "pose",
          [](const PyJointImpedance &c, nb::object data) {
            return pose_of(c.panda->panda, data, kHandF_T_EE);
          },
          "data"_a, kPoseDoc)
      .def(
          "start",
          [](PyJointImpedance &p, nb::object data) {
            p.control.start(address_of<mjData>(data, "MjData"));
          },
          "data"_a, "Start at data's state, holding its joints, and make data current.")
      .def(
          "step",
          [](PyJointImpedance &p, nb::object data, In q_d, In dq_d) {
            check_shape(q_d, {7}, "q_d");
            check_shape(dq_d, {7}, "dq_d");
            mjData *d = address_of<mjData>(data, "MjData");
            gil_release release;
            return p.control.step(d, q_d.data(), dq_d.data());
          },
          "data"_a, "q_d"_a, "dq_d"_a,
          "One 1 ms control period tracking the desired state (rad, rad/s). Leaves data current "
          "for the next.")
      .def(
          "capture",
          [](const PyJointImpedance &p, nb::object data) {
            return p.control.capture(address_of<const mjData>(data, "MjData"));
          },
          "data"_a, "The control's and data's whole state, as a Checkpoint.")
      .def(
          "restore",
          [](PyJointImpedance &p, nb::object data, const Checkpoint &cp) {
            p.control.restore(address_of<mjData>(data, "MjData"), cp);
          },
          "data"_a, "checkpoint"_a,
          "Restore a capture() of this control's model: continuing is bitwise the same.")
      .def_prop_ro("status", [](const PyJointImpedance &p) { return p.control.status(); })
      .def_prop_ro("reason", [](const PyJointImpedance &p) { return p.control.reason(); })
      .def_prop_ro("fault_cause", [](const PyJointImpedance &p) { return cause_tuple(p.control.fault_cause()); },
                   "The check a fault ended the control with: (RolloutCause, index, value), as the terminal record's cause fields; (NONE, -1, 0.0) otherwise, and after start() or restore() (a checkpoint does not hold it; docs/api.md).")
      .def_prop_ro("last", [](const PyJointImpedance &p) { return p.control.last(); });

  nb::class_<PyJointImpedancePool>(m, "JointImpedancePool")
      .def(nb::init<Panda &, int, bool>(), "panda"_a, "workers"_a, "pin"_a = true,
           nb::keep_alive<1, 2>(),
           "Batches of JointImpedance rollouts from one checkpoint on a worker pool "
           "(docs/rollout.md).")
      .def_prop_ro("workers", [](const PyJointImpedancePool &p) { return p.pool.workers(); })
      .def_prop_ro("period_s", [](const PyJointImpedancePool &p) { return p.pool.period_s(); })
      .def_prop_ro("steps_per_period",
                   [](const PyJointImpedancePool &p) { return p.pool.steps_per_period(); })
      .def_prop_ro("trace_columns", [](const PyJointImpedancePool &) {
        return names(JointImpedancePool::trace_columns());
      })
      .def(
          "rollout",
          [](PyJointImpedancePool &p, const Checkpoint &parent, std::optional<In> q_d_opt,
             std::optional<In> dq_d_opt, nb::object periods, nb::object trace, nb::object ids,
             bool terminal, bool children, nb::object bodies, nb::object terminate) {
            const auto turn = one_call(p.calls, "JointImpedancePool");
            if (!q_d_opt || !dq_d_opt) throw nb::type_error("rollout() needs q_d and dq_d");
            In q_d = *q_d_opt, dq_d = *dq_d_opt;
            check_shape(q_d, {-1, -1, 7}, "q_d");
            const int n = static_cast<int>(q_d.shape(0)), T = static_cast<int>(q_d.shape(1));
            check_shape(dq_d, {n, T, 7}, "dq_d (q_d's shape)");
            const std::vector<int> per = periods_of(periods, n, T, "periods");
            Outputs o = outputs_of(ids, terminal, children, size_t(n), terminate);
            const std::span<Checkpoint> kids = children_of(p.children, o, n);
            std::vector<RolloutResult> results(n);
            Traced tr = traced_of(p.pool, p.model, trace, bodies, n, T, terminal);
            {
              gil_release release;
              detail::KernelAccess::rollout(p.pool, parent, q_d.data(), 7 * size_t(T),
                                            dq_d.data(), 7 * size_t(T), per.data(), n, kids,
                                            results.data(), tr.trace(), o.data(), tr.spec,
                                            o.terminate, o.id_span);
              if (o.terminal) o.start = p.pool.parent_outcome(parent, tr.bodies, tr.start_bodies());
            }
            return batch_of(p.children, results, T, o, tr);
          },
          "parent"_a, "q_d"_a = nb::none(), "dq_d"_a = nb::none(), "periods"_a = nb::none(),
          "trace"_a = false, nb::kw_only(), "ids"_a = nb::none(),
          "terminal"_a = true, "children"_a = true, "bodies"_a = nb::none(), "terminate"_a = nb::none(),
          "Candidate i tracks q_d[i] and dq_d[i] (n x T x 7 each, rad and rad/s; its first "
          "periods[i] rows, int32) from parent. Returns a RolloutBatch (docs/rollout.md); with "
          "trace, its trace (n x T x len(trace_columns)) and valid (n x T). ValueError, before "
          "any worker is touched, for a parent of another model or layout, a parent that cannot "
          "be branched from, or a malformed or nonfinite input. Releases the GIL. "
          MJF_OUTCOMES_DOC);
}

// ---- external Cartesian impedance (docs/impedance.md) ----

nb::ndarray<nb::numpy, double> square6(const std::array<double, 36> &cols) {
  auto out = owned<double>({6, 6});
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 6; ++c) out.data()[6 * r + c] = cols[6 * c + r];
  return out;
}

std::array<double, 36> cols6(const In &a, const char *name) {
  check_shape(a, {6, 6}, name);
  std::array<double, 36> out;
  for (int r = 0; r < 6; ++r)
    for (int c = 0; c < 6; ++c) out[6 * c + r] = a.data()[6 * r + c];
  return out;
}

struct PyImpedance {
  PyImpedance(Panda &p, ImpedanceConfig c) : control(p.panda, c), panda(&p) {}
  CartesianImpedance control;
  Panda *panda;  // kept alive by the constructor's keep_alive
};

struct PyImpedancePool {
  PyImpedancePool(Panda &p, ImpedanceConfig c, int workers, bool pin)
      : pool(p.panda, c, workers, pin), model(p.panda.model()) {}
  ImpedancePool pool;
  std::vector<Checkpoint> children;
  const mjModel *model;
  std::timed_mutex calls;  // one_call's
};

nb::dict impedance_trace_dict(const std::vector<ImpedanceStep> &t) {
  std::vector<TorqueStep> rows;
  rows.reserve(t.size());
  for (const ImpedanceStep &s : t) rows.push_back(s.torque);
  nb::dict out = torque_trace_dict(rows);
  const size_t n = t.size();
  auto target = owned<double>({n, 4, 4}), pose = owned<double>({n, 4, 4});
  auto tau = owned<double>({n, 7});
  for (size_t i = 0; i < n; ++i) {
    to_row_major(t[i].target.data(), target.data() + 16 * i);
    to_row_major(t[i].O_T_EE.data(), pose.data() + 16 * i);
    std::copy(t[i].tau_task.begin(), t[i].tau_task.end(), tau.data() + 7 * i);
  }
  out["target"] = target, out["O_T_EE"] = pose, out["tau_task"] = tau;
  return out;
}

void bind_impedance(nb::module_ &m) {
  m.attr("IMPEDANCE_TRACE_WIDTH") = kImpedanceTraceWidth;
  m.def(
      "compliance_gains",
      [](std::array<double, 3> translational, std::array<double, 3> rotational,
         std::optional<In> frame) {
        std::array<double, 9> R{};
        if (frame) {
          check_shape(*frame, {3, 3}, "frame");
          for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) R[3 * c + r] = frame->data()[3 * r + c];
        }
        const ImpedanceGains g = compliance_gains(translational, rotational,
                                                  frame ? R.data() : nullptr);
        return nb::make_tuple(square6(g.stiffness), square6(g.damping));
      },
      "translational"_a, "rotational"_a, "frame"_a = nb::none(),
      "(K, D), 6 x 6: diagonal stiffness in the compliance frame (O_R_C, 3 x 3; identity by "
      "default), damping 2 sqrt(k) per axis, both rotated into the base frame.");

  nb::class_<ImpedanceConfig>(m, "ImpedanceConfig")
      .def(nb::init<>())
      .def_rw("torque", &ImpedanceConfig::torque)
      .def_rw("check_rate", &ImpedanceConfig::check_rate)
      .def_rw("stop_force", &ImpedanceConfig::stop_force)
      .def_prop_rw(
          "stiffness", [](const ImpedanceConfig &c) { return square6(c.gains.stiffness); },
          [](ImpedanceConfig &c, In a) { c.gains.stiffness = cols6(a, "stiffness"); },
          nb::for_getter(nb::rv_policy::move), "K, 6 x 6, base frame.")
      .def_prop_rw(
          "damping", [](const ImpedanceConfig &c) { return square6(c.gains.damping); },
          [](ImpedanceConfig &c, In a) { c.gains.damping = cols6(a, "damping"); },
          nb::for_getter(nb::rv_policy::move), "D, 6 x 6, base frame.")
      .def_prop_rw(
          "F_T_NE", [](const ImpedanceConfig &c) { return matrix_of(c.F_T_NE); },
          [](ImpedanceConfig &c, In a) { c.F_T_NE = transform_of(a, "F_T_NE"); },
          nb::for_getter(nb::rv_policy::move))
      .def_prop_rw(
          "NE_T_EE", [](const ImpedanceConfig &c) { return matrix_of(c.NE_T_EE); },
          [](ImpedanceConfig &c, In a) { c.NE_T_EE = transform_of(a, "NE_T_EE"); },
          nb::for_getter(nb::rv_policy::move));

  nb::class_<ImpedanceStep>(m, "ImpedanceStep")
      .def_prop_ro(
          "target", [](const ImpedanceStep &s) { return matrix_of(s.target); },
          nb::rv_policy::move)
      .def_prop_ro(
          "O_T_EE", [](const ImpedanceStep &s) { return matrix_of(s.O_T_EE); },
          nb::rv_policy::move)
      .def_ro("tau_task", &ImpedanceStep::tau_task)
      .def_ro("torque", &ImpedanceStep::torque);

  nb::class_<PyImpedance>(m, "CartesianImpedance")
      .def(nb::init<Panda &, ImpedanceConfig>(), "panda"_a, "config"_a = ImpedanceConfig{},
           nb::keep_alive<1, 2>(),
           "libfranka's Cartesian impedance example, native, on TorqueControl "
           "(docs/impedance.md).")
      .def_prop_ro("config", [](const PyImpedance &p) { return p.control.config(); })
      .def_prop_ro(
          "panda", [](const PyImpedance &c) -> Panda & { return *c.panda; },
          nb::rv_policy::reference,
          "The Panda this control was built on (read-only; make_pool reads it).")
      .def(
          "pose",
          [](const PyImpedance &c, nb::object data) {
            return pose_of(c.panda->panda, data,
                end_effector(c.control.config().F_T_NE, c.control.config().NE_T_EE));
          },
          "data"_a, kPoseDoc)
      .def(
          "set_gains",
          [](PyImpedance &p, In K, In D) {
            p.control.set_gains({cols6(K, "stiffness"), cols6(D, "damping")});
          },
          "stiffness"_a, "damping"_a, "Change the gains (6 x 6 each) between periods.")
      .def(
          "start",
          [](PyImpedance &p, nb::object data) {
            p.control.start(address_of<mjData>(data, "MjData"));
          },
          "data"_a)
      .def(
          "step",
          [](PyImpedance &p, nb::object data, In target) {
            const std::array<double, 16> t = transform_of(target, "target");
            mjData *d = address_of<mjData>(data, "MjData");
            gil_release release;
            return p.control.step(d, t.data());
          },
          "data"_a, "target"_a, "One 1 ms period toward target (O_T_EE_d, 4 x 4).")
      .def(
          "run",
          [](PyImpedance &p, nb::object data, In targets) {
            check_shape(targets, {-1, 4, 4}, "targets");
            const int n = static_cast<int>(targets.shape(0));
            std::vector<double> flat(16 * size_t(n));
            for (int k = 0; k < n; ++k) to_column_major(targets.data() + 16 * k, flat.data() + 16 * k);
            mjData *d = address_of<mjData>(data, "MjData");
            std::vector<ImpedanceStep> trace;
            trace.reserve(n);
            {
              gil_release release;
              p.control.run(d, flat.data(), n, &trace);
            }
            return impedance_trace_dict(trace);
          },
          "data"_a, "targets"_a,
          "Step through targets (n x 4 x 4) until the control ends. Returns per-period arrays: "
          "TorqueControl.run's, and target, O_T_EE, tau_task. Releases the GIL.")
      .def(
          "torque",
          [](const PyImpedance &p, In q, In dq, In target) {
            check_shape(q, {7}, "q");
            check_shape(dq, {7}, "dq");
            std::array<double, 7> a, b;
            std::copy(q.data(), q.data() + 7, a.begin());
            std::copy(dq.data(), dq.data() + 7, b.begin());
            const std::array<double, 16> t = transform_of(target, "target");
            const auto tau = p.control.torque(a, b, t.data());
            auto out = owned<double>({7});
            std::copy(tau.begin(), tau.end(), out.data());
            return out;
          },
          "q"_a, "dq"_a, "target"_a, "The law's task torque (without Coriolis) at (q, dq).")
      .def(
          "forward",
          [](const PyImpedance &p, In q) {
            check_shape(q, {7}, "q");
            std::array<double, 7> a;
            std::copy(q.data(), q.data() + 7, a.begin());
            return matrix_of(p.control.forward(a));
          },
          "q"_a, "O_T_EE (4 x 4) of joints q: the robot model's kinematics.")
      .def(
          "coriolis",
          [](const PyImpedance &p, nb::object data) {
            const auto c =
                p.control.torque_control().coriolis(address_of<const mjData>(data, "MjData"));
            auto out = owned<double>({7});
            std::copy(c.begin(), c.end(), out.data());
            return out;
          },
          "data"_a)
      .def(
          "capture",
          [](const PyImpedance &p, nb::object data) {
            return p.control.capture(address_of<const mjData>(data, "MjData"));
          },
          "data"_a, "A TorqueControl checkpoint: world, reflex state, tau_J_d (not the gains).")
      .def(
          "restore",
          [](PyImpedance &p, nb::object data, const Checkpoint &cp) {
            p.control.restore(address_of<mjData>(data, "MjData"), cp);
          },
          "data"_a, "checkpoint"_a)
      .def_prop_ro("status", [](const PyImpedance &p) { return p.control.status(); })
      .def_prop_ro("reason", [](const PyImpedance &p) { return p.control.reason(); })
      .def_prop_ro("fault_cause", [](const PyImpedance &p) { return cause_tuple(p.control.torque_control().fault_cause()); },
                   "The check a fault ended the control with: (RolloutCause, index, value), as the terminal record's cause fields; (NONE, -1, 0.0) otherwise, and after start() or restore() (a checkpoint does not hold it; docs/api.md).")
      .def_prop_ro("last", [](const PyImpedance &p) { return p.control.last(); });

  nb::class_<PyImpedancePool>(m, "ImpedancePool")
      .def(nb::init<Panda &, ImpedanceConfig, int, bool>(), "panda"_a, "config"_a, "workers"_a,
           "pin"_a = true, nb::keep_alive<1, 2>(),
           "Batches of CartesianImpedance rollouts from one checkpoint on a worker pool.")
      .def_prop_ro("workers", [](const PyImpedancePool &p) { return p.pool.workers(); })
      .def_prop_ro("period_s", [](const PyImpedancePool &p) { return p.pool.period_s(); })
      .def_prop_ro("steps_per_period",
                   [](const PyImpedancePool &p) { return p.pool.steps_per_period(); })
      .def_prop_ro("trace_columns", [](const PyImpedancePool &) {
        return names(ImpedancePool::trace_columns());
      })
      .def(
          "rollout",
          [](PyImpedancePool &p, nb::object parent_obj, std::optional<In> targets_opt,
             nb::object periods, std::optional<In> stiffness, std::optional<In> damping,
             nb::object trace, nb::object checkpoint, nb::object ids, bool terminal, bool children,
             nb::object bodies, nb::object terminate) {
            const auto turn = one_call(p.calls, "ImpedancePool");
            if (!checkpoint.is_none()) {
              if (!parent_obj.is_none())
                throw nb::type_error("give parent, not both parent and checkpoint");
              deprecated("ImpedancePool.rollout(checkpoint=) is 0.4's form; use parent= "
                         "(docs/rollout.md)");
              parent_obj = checkpoint;
            }
            if (parent_obj.is_none()) throw nb::type_error("rollout() needs a parent Checkpoint");
            if (!targets_opt) throw nb::type_error("rollout() needs targets");
            const Checkpoint &parent = nb::cast<const Checkpoint &>(parent_obj);
            In targets = *targets_opt;
            check_shape(targets, {-1, -1, 4, 4}, "targets");
            const int n = static_cast<int>(targets.shape(0)), T = static_cast<int>(targets.shape(1));
            const std::vector<int> per = periods_of(periods, n, T, "periods");
            std::vector<ImpedanceGains> gains;
            if (stiffness || damping) {
              if (!stiffness || !damping)
                throw nb::value_error("give both stiffness and damping, n x 6 x 6 each");
              check_shape(*stiffness, {n, 6, 6}, "stiffness");
              check_shape(*damping, {n, 6, 6}, "damping");
              gains.resize(n);
              for (int i = 0; i < n; ++i)
                for (int r = 0; r < 6; ++r)
                  for (int c = 0; c < 6; ++c) {
                    gains[i].stiffness[6 * c + r] = stiffness->data()[36 * i + 6 * r + c];
                    gains[i].damping[6 * c + r] = damping->data()[36 * i + 6 * r + c];
                  }
            }
            Outputs o = outputs_of(ids, terminal, children, size_t(n), terminate);
            const std::span<Checkpoint> kids = children_of(p.children, o, n);
            std::vector<RolloutResult> results(n);
            // Uninitialized: each candidate's worker writes all T of its rows (NaN past its end).
            Traced tr = traced_of(p.pool, p.model, trace, bodies, n, T, terminal);
            {
              gil_release release;
              detail::ImpedancePoolAccess::rollout_row_major(
                  p.pool, parent, targets.data(), 16 * size_t(T), per.data(), n, kids,
                  results.data(), gains.empty() ? nullptr : gains.data(), tr.trace(), o.data(),
                  tr.spec, o.terminate, o.id_span);
              if (o.terminal) o.start = p.pool.parent_outcome(parent, tr.bodies, tr.start_bodies());
            }
            RolloutBatch out;
            put(out, p.children, n, o, tr);
            fill(out, results);
            auto status = owned<int>({size_t(n)});
            for (int i = 0; i < n; ++i)
              status.data()[i] = static_cast<int>(motion_status(results[i].status));
            out.legacy["children"] = out.children, out.legacy["status"] = status;
            out.legacy["periods"] = out.periods;
            trace_into(out, results, T, tr);
            if (tr.on) out.legacy["trace"] = out.trace;
            return out;
          },
          "parent"_a = nb::none(), "targets"_a = nb::none(), "periods"_a = nb::none(),
          "stiffness"_a = nb::none(), "damping"_a = nb::none(), "trace"_a = false,
          "checkpoint"_a = nb::none(), nb::kw_only(), "ids"_a = nb::none(), "terminal"_a = true,
          "children"_a = true, "bodies"_a = nb::none(), "terminate"_a = nb::none(),
          "Candidate i runs targets[i] (n x T x 4 x 4 O_T_EE_d; its first periods[i] rows, int32) "
          "from parent, each period's feedback from its own state, with optional per-candidate "
          "gains (n x 6 x 6 each). Returns a RolloutBatch (docs/rollout.md); with trace, its "
          "trace (n x T x len(trace_columns)) and valid (n x T). ValueError, before any worker "
          "is touched, for a parent of another model, configuration or layout, a parent that "
          "cannot be branched from, or a malformed or nonfinite input. Releases the GIL. "
          MJF_OUTCOMES_DOC);
}

// ---- model-predictive control while the arm moves (docs/mpc.md) ----

// SphereMpc and the Panda it runs on: the native threads never take the GIL, and the destructor
// (which stops and joins them) runs without it.
struct PySphereMpc {
  PySphereMpc(Panda &p, MpcConfig c) : mpc(std::make_unique<SphereMpc>(p.panda, std::move(c))) {}
  ~PySphereMpc() {
    gil_release release;
    mpc.reset();
  }
  std::unique_ptr<SphereMpc> mpc;
};

template <class T>
nb::ndarray<nb::numpy, T> array_of(const std::vector<T> &v, std::initializer_list<size_t> shape) {
  auto a = owned<T>(shape);
  std::copy(v.begin(), v.end(), a.data());
  return a;
}

nb::dict decision_dict(const MpcDecision &d, int n, int H) {
  nb::dict o;
  o["generation"] = d.generation, o["snapshot"] = d.snapshot, o["handoff"] = d.handoff;
  o["delivered"] = d.delivered;
  o["wall_snapshot_ns"] = d.wall_snapshot_ns, o["wall_predicted_ns"] = d.wall_predicted_ns;
  o["wall_rolled_ns"] = d.wall_rolled_ns, o["wall_ready_ns"] = d.wall_ready_ns;
  o["winner"] = d.winner;
  o["reference"] = array_of(std::vector<double>(d.reference.begin(), d.reference.end()), {3});
  o["branched"] = array_of(d.branched, {d.branched.size()});
  o["q"] = array_of(std::vector<double>(d.q.begin(), d.q.end()), {7});
  o["dq"] = array_of(std::vector<double>(d.dq.begin(), d.dq.end()), {7});
  o["contact"] = d.contact;
  const size_t N = static_cast<size_t>(n), W = kImpedanceTraceWidth;
  o["behavior"] = array_of(d.behavior, {N}), o["rejected"] = array_of(d.rejected, {N});
  o["status"] = array_of(d.status, {N}), o["periods"] = array_of(d.periods, {N});
  o["score"] = array_of(d.score, {N});
  o["winner_trace"] = array_of(d.winner_trace, {size_t(H), W});
  if (!d.traces.empty()) o["traces"] = array_of(d.traces, {N, size_t(H), W});
  return o;
}

void bind_mpc(nb::module_ &m) {
  m.attr("MPC_SWITCH") = static_cast<std::uint32_t>(kMpcSwitch);
  m.attr("MPC_EXHAUSTED") = static_cast<std::uint32_t>(kMpcExhausted);
  m.attr("MPC_SNAPSHOT") = static_cast<std::uint32_t>(kMpcSnapshot);
  m.attr("MPC_REFLEX") = static_cast<std::uint32_t>(kMpcReflex);
  nb::enum_<MpcClock>(m, "MpcClock", nb::is_arithmetic())
      .value("REAL_TIME", MpcClock::kRealTime)
      .value("DETERMINISTIC", MpcClock::kDeterministic);
  nb::enum_<MpcStatus>(m, "MpcStatus", nb::is_arithmetic())
      .value("IDLE", MpcStatus::kIdle)
      .value("RUNNING", MpcStatus::kRunning)
      .value("REACHED", MpcStatus::kReached)
      .value("EXHAUSTED", MpcStatus::kExhausted)
      .value("REFLEX", MpcStatus::kReflex)
      .value("STOPPED", MpcStatus::kStopped)
      .value("TERMINATED", MpcStatus::kTerminated)
      .value("FAULT", MpcStatus::kFault)
      .value("ERROR", MpcStatus::kError)
      .value("TIMEOUT", MpcStatus::kTimeout)
      .value("UNOBSERVED", MpcStatus::kUnobserved)
      .value("MISMATCH", MpcStatus::kMismatch);
  nb::enum_<MpcEventKind>(m, "MpcEventKind", nb::is_arithmetic())
      .value("SWITCHED", MpcEventKind::kSwitched)
      .value("LATE", MpcEventKind::kLate)
      .value("STALE", MpcEventKind::kStale)
      .value("INVALID", MpcEventKind::kInvalid)
      .value("NO_WINNER", MpcEventKind::kNoWinner)
      .value("ERROR", MpcEventKind::kError)
      .value("CANCELLED", MpcEventKind::kCancelled)
      .value("DEFERRED", MpcEventKind::kDeferred);

  nb::class_<SphereTask>(m, "SphereTask", "#38's sphere reach: scene, candidates and scoring.")
      .def(nb::init<>())
      .def_rw("center", &SphereTask::center)
      .def_rw("radius", &SphereTask::radius)
      .def_rw("half", &SphereTask::half)
      .def_rw("heading", &SphereTask::heading)
      .def_rw("speed", &SphereTask::speed)
      .def_rw("offsets", &SphereTask::offsets)
      .def_rw("horizon", &SphereTask::horizon)
      .def_rw("goal_tolerance", &SphereTask::goal_tolerance)
      .def_rw("contact_gap", &SphereTask::contact_gap)
      .def_rw("slide_periods", &SphereTask::slide_periods)
      .def_rw("slide_progress", &SphereTask::slide_progress)
      .def_rw("stall", &SphereTask::stall)
      .def_rw("w_contact", &SphereTask::w_contact)
      .def_rw("w_motion", &SphereTask::w_motion)
      .def("start", &SphereTask::start)
      .def("goal", &SphereTask::goal);

  nb::class_<MpcTiming>(m, "MpcTiming")
      .def(nb::init<>())
      .def_rw("lead", &MpcTiming::lead)
      .def_rw("max_decisions", &MpcTiming::max_decisions);

  nb::class_<MpcConfig>(m, "MpcConfig")
      .def(nb::init<>())
      .def_rw("impedance", &MpcConfig::impedance)
      .def_rw("task", &MpcConfig::task)
      .def_rw("timing", &MpcConfig::timing)
      .def_rw("clock", &MpcConfig::clock)
      .def_rw("workers", &MpcConfig::workers)
      .def_rw("pin", &MpcConfig::pin)
      .def_rw("delay", &MpcConfig::delay)
      .def_rw("default_delay_ticks", &MpcConfig::default_delay_ticks)
      .def_rw("stale", &MpcConfig::stale)
      .def_rw("republish_stale_after", &MpcConfig::republish_stale_after)
      .def_rw("perturb_force", &MpcConfig::perturb_force)
      .def_rw("perturb_from", &MpcConfig::perturb_from)
      .def_rw("perturb_to", &MpcConfig::perturb_to)
      .def_rw("tick_log", &MpcConfig::tick_log)
      .def_rw("event_log", &MpcConfig::event_log)
      .def_rw("decision_log", &MpcConfig::decision_log)
      .def_rw("record_traces", &MpcConfig::record_traces);

  nb::class_<PySphereMpc>(m, "SphereMpc")
      .def(nb::init<Panda &, MpcConfig>(), "panda"_a, "config"_a = MpcConfig{},
           nb::keep_alive<1, 2>(),
           "#38's sphere reach with an executor and a planner thread (docs/mpc.md). The panda's "
           "model must be the sphere scene (mj_franka.sphere_scene).")
      .def_prop_ro("config", [](const PySphereMpc &p) { return p.mpc->config(); })
      .def("start", [](PySphereMpc &p) { p.mpc->start(); },
           "Start both threads from the home keyframe. Once.")
      .def("stop", [](PySphereMpc &p) { p.mpc->stop(); })
      .def(
          "wait",
          [](PySphereMpc &p, std::optional<double> timeout) {
            gil_release release;
            return p.mpc->wait(timeout ? *timeout : -1.0);
          },
          "timeout"_a = nb::none(),
          "Wait for the run to end (None: forever); True if it ended. Releases the GIL.")
      .def_prop_ro("status", [](const PySphereMpc &p) { return p.mpc->status(); })
      .def(
          "ticks",
          [](PySphereMpc &p) {
            const std::vector<MpcTick> t = p.mpc->ticks();
            const size_t n = t.size(), W = kImpedanceTraceWidth;
            auto tick = owned<std::int64_t>({n}), wall = owned<std::int64_t>({n});
            auto gen = owned<std::int64_t>({n}), index = owned<std::int64_t>({n});
            auto flags = owned<std::uint32_t>({n});
            auto target = owned<double>({n, 3}), row = owned<double>({n, W});
            for (size_t i = 0; i < n; ++i) {
              tick.data()[i] = t[i].tick, wall.data()[i] = t[i].wall_ns;
              gen.data()[i] = t[i].generation, index.data()[i] = t[i].index;
              flags.data()[i] = t[i].flags;
              std::copy(t[i].target.begin(), t[i].target.end(), target.data() + 3 * i);
              std::copy(t[i].row.begin(), t[i].row.end(), row.data() + W * i);
            }
            nb::dict o;
            o["tick"] = tick, o["wall_ns"] = wall, o["generation"] = gen, o["index"] = index;
            o["flags"] = flags, o["target"] = target, o["row"] = row;
            return o;
          },
          "The ticks logged since the last call, oldest first, as arrays: tick, wall_ns, "
          "generation, index, flags (MPC_*), target (n x 3) and row (n x IMPEDANCE_TRACE_WIDTH: "
          "time, q, tool position, arm contact, load).")
      .def(
          "events",
          [](PySphereMpc &p) {
            const std::vector<MpcEvent> e = p.mpc->events();
            const size_t n = e.size();
            auto kind = owned<int>({n});
            auto gen = owned<std::int64_t>({n}), tick = owned<std::int64_t>({n});
            auto handoff = owned<std::int64_t>({n}), delivered = owned<std::int64_t>({n});
            auto qe = owned<double>({n}), dqe = owned<double>({n});
            for (size_t i = 0; i < n; ++i) {
              kind.data()[i] = static_cast<int>(e[i].kind);
              gen.data()[i] = e[i].generation, tick.data()[i] = e[i].tick;
              handoff.data()[i] = e[i].handoff, delivered.data()[i] = e[i].delivered;
              qe.data()[i] = e[i].q_error, dqe.data()[i] = e[i].dq_error;
            }
            nb::dict o;
            o["kind"] = kind, o["generation"] = gen, o["tick"] = tick, o["handoff"] = handoff;
            o["delivered"] = delivered, o["q_error"] = qe, o["dq_error"] = dqe;
            return o;
          },
          "The plan events logged since the last call (kind: MpcEventKind), as arrays.")
      .def(
          "decisions",
          [](PySphereMpc &p) {
            const std::vector<MpcDecision> ds = p.mpc->decisions();
            const int n = static_cast<int>(p.mpc->config().task.offsets.size());
            const int H = p.mpc->config().task.horizon;
            nb::list out;
            for (const MpcDecision &d : ds) out.append(decision_dict(d, n, H));
            return out;
          },
          "The planner's decisions logged since the last call, one dict each.")
      .def_prop_ro("dropped_ticks", [](const PySphereMpc &p) { return p.mpc->dropped_ticks(); })
      .def_prop_ro("dropped_events", [](const PySphereMpc &p) { return p.mpc->dropped_events(); })
      .def_prop_ro("dropped_decisions",
                   [](const PySphereMpc &p) { return p.mpc->dropped_decisions(); })
      .def(
          "candidates",
          [](const PySphereMpc &p, std::array<double, 3> r0) {
            const std::vector<double> c = p.mpc->candidates(r0);
            const size_t n = p.mpc->config().task.offsets.size();
            const size_t H = static_cast<size_t>(p.mpc->config().task.horizon);
            auto out = owned<double>({n, H, 4, 4});
            for (size_t k = 0; k < n * H; ++k) to_row_major(c.data() + 16 * k, out.data() + 16 * k);
            return out;
          },
          "r0"_a, "The candidate targets from reference r0: n x horizon x 4 x 4.");
}

// ---- the task-independent executor (docs/async_mpc.md, #102) ----

// How a control's commands look in Python (docs/async_mpc.md, "Proposed API": the shape its
// pool takes for one candidate). Python's Mpc converts them to the C++ layout (n x
// command_width, mj_franka/mpc.py) before submit and start; requests' committed commands come
// back in this form.
enum class MpcCommands : int {
  kPoses = 0,     // n x 4 x 4 row-major poses (16 column-major values in C++)
  kJoints = 1,    // n x 7
  kTwists = 2,    // n x 6
  kDesired = 3,   // {"q_d": n x 7, "dq_d": n x 7} (q_d then dq_d in C++)
};

// One Mpc<Control>, held by shared ownership (docs/async_mpc.md, "Ownership and lifetime"). The
// Python Mpc holds the owner; its planner thread holds a handle (handle()). Destroying the owner
// stops and joins the executor, without waiting for any handle; the Mpc itself is freed by the
// last holder, after the join. Every native wait releases the GIL, and the executor never takes
// it.
template <class Control>
struct PyMpc {
  using M = Mpc<Control>;
  struct Shared {  // what every holder of the Mpc reads
    MpcCommands commands = MpcCommands::kPoses;
    nb::object columns;  // the tick log's row names
    // The row's poses, row-major in Python as a rollout's trace has them (their first columns,
    // else -1): the command group with pose commands, and CartesianMotion's desired pose.
    int pose_command = -1, pose_desired = -1;
  };
  PyMpc(nb::object panda, std::shared_ptr<M> m, std::shared_ptr<std::timed_mutex> w, bool own,
        std::shared_ptr<Shared> s)
      : panda_obj(std::move(panda)), mpc(std::move(m)), waiting(std::move(w)), owner(own),
        shared(std::move(s)) {}
  ~PyMpc() {
    gil_release release;
    if (owner && mpc && mpc->status() != MpcStatus::kIdle) {  // started: stop and join
      mpc->stop();
      wait(-1.0);
    }
    mpc.reset();  // the last holder frees the Mpc here; its executor is joined by then
  }
  // Mpc::wait joins the executor: one caller at a time.
  bool wait(double timeout_s) {
    const auto t0 = std::chrono::steady_clock::now();
    std::unique_lock<std::timed_mutex> lock(*waiting, std::defer_lock);
    if (timeout_s < 0)
      lock.lock();
    else if (!lock.try_lock_for(std::chrono::duration<double>(timeout_s)))
      return false;
    if (timeout_s < 0) return mpc->wait(-1.0);
    const double spent = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return mpc->wait(std::max(0.0, timeout_s - spent));
  }
  nb::object panda_obj;  // the Panda (its PandaModel and mjModel): released after mpc
  std::shared_ptr<M> mpc;
  std::shared_ptr<std::timed_mutex> waiting;
  bool owner;
  std::shared_ptr<Shared> shared;
  // The owner's terminate= (the capsule or its object): kept until the end, though start() has
  // cloned it.
  nb::object terminate_owner;
  PlanRequest buffer;  // next_request's, filled in place
};

// A request, copied out for Python: valid after its decision resolves and after the Mpc is gone.
struct PyPlanRequest {
  std::int64_t decision = 0, tick = 0, handoff = 0;
  double observed_time = 0.0, handoff_time = 0.0;
  nb::object observed;  // None in observation mode
  Checkpoint predicted;
  nb::object committed, start;
  bool running = true;
  // Observation mode (docs/observations.md): None otherwise.
  nb::object record = nb::none(), history = nb::none(), estimate = nb::none();
};

// HandoffCheck in Python: bodies as rollout's bodies= takes them (names or ids), resolved against
// the controller's model when an Mpc is built.
struct PyHandoffCheck {
  HandoffCheck check;
  nb::object bodies = nb::none();
};

// n commands in the C++ layout (n x W) as Python takes them.
nb::object commands_out(MpcCommands kind, const std::vector<double> &c, int W) {
  const size_t n = c.size() / size_t(W);
  switch (kind) {
    case MpcCommands::kPoses: {
      auto out = owned<double>({n, 4, 4});
      for (size_t k = 0; k < n; ++k) to_row_major(c.data() + 16 * k, out.data() + 16 * k);
      return nb::cast(out);
    }
    case MpcCommands::kDesired: {
      auto q_d = owned<double>({n, 7}), dq_d = owned<double>({n, 7});
      for (size_t k = 0; k < n; ++k) {
        std::copy(c.data() + 14 * k, c.data() + 14 * k + 7, q_d.data() + 7 * k);
        std::copy(c.data() + 14 * k + 7, c.data() + 14 * k + 14, dq_d.data() + 7 * k);
      }
      nb::dict d;
      d["q_d"] = q_d, d["dq_d"] = dq_d;
      return d;
    }
    default: {
      auto out = owned<double>({n, size_t(W)});
      std::copy(c.begin(), c.end(), out.data());
      return nb::cast(out);
    }
  }
}

// commands (n x W, the C++ layout: mj_franka.Mpc converts them), checked.
int commands_in(const In &a, int W, const char *name) {
  if (a.ndim() != 2 || a.shape(1) != size_t(W))
    throw nb::value_error((std::string("bad shape for ") + name).c_str());
  return static_cast<int>(a.shape(0));
}

nb::object outcome_of(const RolloutOutcome &r) {
  auto q = owned<double>({7}), dq = owned<double>({7}), ee = owned<double>({4, 4});
  auto load = owned<double>({13});
  std::copy(r.q.begin(), r.q.end(), q.data());
  std::copy(r.dq.begin(), r.dq.end(), dq.data());
  to_row_major(r.O_T_EE.data(), ee.data());
  std::copy(r.load.begin(), r.load.end(), load.data());
  return nb::cast(PyOutcome{nb::cast(r.time), nb::cast(q), nb::cast(dq), nb::cast(ee),
                            nb::cast(load), nb::cast(r.arm_contact), nb::cast(message_of(r)),
                            nb::cast(r.app_reason), nb::cast(static_cast<int>(r.cause)),
                            nb::cast(r.cause_index), nb::cast(r.cause_value)});
}

// Each control's Python object: its Panda, its configuration as Mpc<Control> takes it, and how
// its commands look.
template <class Control>
struct MpcBinding;
template <>
struct MpcBinding<CartesianImpedance> {
  using Py = PyImpedance;
  static constexpr const char *name = "_MpcCartesianImpedance";
  static ImpedanceConfig config(const Py &c) { return c.control.config(); }
  static MpcCommands commands(const Py &) { return MpcCommands::kPoses; }
  static std::shared_ptr<Mpc<CartesianImpedance>> make(const Py &c, MpcOptions o) {
    return std::make_shared<Mpc<CartesianImpedance>>(c.panda->panda, std::move(o), config(c));
  }
};
template <>
struct MpcBinding<Controller> {
  using Py = PyController;
  static constexpr const char *name = "_MpcController";
  static MpcCommands commands(const Py &) { return MpcCommands::kJoints; }
  static std::shared_ptr<Mpc<Controller>> make(const Py &c, MpcOptions o) {
    return std::make_shared<Mpc<Controller>>(c.panda->panda, std::move(o));
  }
};
template <>
struct MpcBinding<Motion> {
  using Py = PyMotion;
  static constexpr const char *name = "_MpcMotion";
  static MpcCommands commands(const Py &) { return MpcCommands::kJoints; }
  static std::shared_ptr<Mpc<Motion>> make(const Py &c, MpcOptions o) {
    return std::make_shared<Mpc<Motion>>(c.panda->panda, std::move(o), c.motion.config());
  }
};
template <>
struct MpcBinding<CartesianMotion> {
  using Py = PyCartesian;
  static constexpr const char *name = "_MpcCartesianMotion";
  static MpcCommands commands(const Py &c) {
    return c.motion.config().type == CartesianType::kPose ? MpcCommands::kPoses
                                                          : MpcCommands::kTwists;
  }
  static std::shared_ptr<Mpc<CartesianMotion>> make(const Py &c, MpcOptions o) {
    return std::make_shared<Mpc<CartesianMotion>>(c.panda->panda, std::move(o), c.motion.config());
  }
};
template <>
struct MpcBinding<TorqueControl> {
  using Py = PyTorque;
  static constexpr const char *name = "_MpcTorqueControl";
  static MpcCommands commands(const Py &) { return MpcCommands::kJoints; }
  static std::shared_ptr<Mpc<TorqueControl>> make(const Py &c, MpcOptions o) {
    return std::make_shared<Mpc<TorqueControl>>(c.panda->panda, std::move(o), c.control.config(),
                                                c.control.check_rate());
  }
};
template <>
struct MpcBinding<JointImpedance> {
  using Py = PyJointImpedance;
  static constexpr const char *name = "_MpcJointImpedance";
  static MpcCommands commands(const Py &) { return MpcCommands::kDesired; }
  static std::shared_ptr<Mpc<JointImpedance>> make(const Py &c, MpcOptions o) {
    return std::make_shared<Mpc<JointImpedance>>(c.panda->panda, std::move(o));
  }
};

// The tick log's column names, as a rollout's trace_columns for the same groups and bodies.
nb::object tick_columns(const TraceLayout &layout, const std::vector<std::string> &names) {
  Traced t;
  t.layout = layout;
  t.names = names;
  RolloutBatch b;
  columns_into(b, t);
  return b.trace_columns;
}

// A request copied out for Python (predicted: with its checkpoint and start).
template <class P>
nb::object request_out(P &p, bool predicted) {
  const PlanRequest &r = p.buffer;
  PyPlanRequest out;
  out.decision = r.decision, out.tick = r.tick, out.handoff = r.handoff;
  out.observed_time = r.observed_time, out.handoff_time = r.handoff_time;
  out.observed = r.observed.empty() ? nb::none() : nb::cast(r.observed);
  if (predicted) out.predicted = r.predicted;
  const int W = p.mpc->command_width();
  out.committed = commands_out(p.shared->commands, r.committed, W);
  out.start = predicted ? outcome_of(r.start) : nb::none();
  out.running = r.running;
  if (p.mpc->options().prediction == MpcPrediction::kObserved) {
    out.record = nb::cast(r.record);
    out.history = commands_out(p.shared->commands, r.history, W);
    out.estimate = predicted ? nb::cast(r.estimate) : nb::none();
  }
  return nb::cast(std::move(out));
}

template <class Control>
void bind_mpc_control(nb::module_ &m) {
  using B = MpcBinding<Control>;
  using P = PyMpc<Control>;
  using M = typename P::M;
  nb::class_<P>(m, B::name, "Mpc<Control>: mj_franka.Mpc's native core (docs/async_mpc.md).")
      .def(
          "__init__",
          [](P *self, typename B::Py &controller, int lead, int period, int horizon, int execute,
             MpcFallback fallback, MpcPrediction prediction, const PyHandoffCheck &check,
             int max_decisions, std::int64_t max_ticks, MpcClock clock, std::vector<int> delay,
             int default_delay, std::optional<int> executor_cpu, nb::object terminate,
             nb::object trace, nb::object bodies, nb::object faults, ObservationModel observe,
             ObservationPolicy policy, int observation_log) {
            const mjModel *model = controller.panda->panda.model();
            MpcOptions o;
            o.lead = lead, o.period = period, o.horizon = horizon, o.execute = execute;
            o.fallback = fallback, o.prediction = prediction, o.check = check.check;
            std::vector<std::string> unused;
            o.check.bodies = bodies_of(check.bodies, model, unused);
            o.max_decisions = max_decisions, o.max_ticks = max_ticks, o.clock = clock;
            o.delay = std::move(delay), o.default_delay = default_delay;
            o.observe = std::move(observe), o.policy = std::move(policy);
            o.observation_log = observation_log;
            nb::object terminate_owner;
            o.terminate = terminate_of(terminate, terminate_owner);
            bool on = false;
            const TraceColumns columns = columns_of(trace, on);
            std::vector<std::string> names;
            const std::vector<int> traced = bodies_of(bodies, model, names);
            if (!traced.empty() && !(on && (columns & (1u << unsigned(TraceGroup::kBodies)))))
              throw nb::value_error("bodies= are the tick log's bodies group: name it in trace=");
            o.trace.columns = on ? columns : 0;
            o.trace.bodies = traced;
            if (!faults.is_none()) {  // the tests' force on one body of the executor's world
              const auto f = nb::cast<std::tuple<int, std::array<double, 3>, std::int64_t,
                                                 std::int64_t>>(faults);
              o.faults.body = std::get<0>(f), o.faults.force = std::get<1>(f);
              o.faults.from = std::get<2>(f), o.faults.to = std::get<3>(f);
            }
            if (executor_cpu) {
              if (*executor_cpu < 0) throw nb::value_error("executor_cpu must be a CPU number");
#ifdef __linux__
              o.on_executor_start = [cpu = *executor_cpu] {
                cpu_set_t one;
                CPU_ZERO(&one);
                CPU_SET(cpu, &one);
                pthread_setaffinity_np(pthread_self(), sizeof(one), &one);
              };
#endif
            }
            auto shared = std::make_shared<typename P::Shared>();
            shared->commands = B::commands(controller);
            std::shared_ptr<M> mpc;
            {
              gil_release release;
              mpc = B::make(controller, std::move(o));  // copies the bodies
            }
            const TraceLayout &layout = detail::MpcAccess::layout(*mpc);
            shared->columns = tick_columns(layout, names);
            if (shared->commands == MpcCommands::kPoses && layout.has(TraceGroup::kCommand))
              shared->pose_command = layout.at(TraceGroup::kCommand);
            if (std::is_same_v<Control, CartesianMotion> && layout.has(TraceGroup::kDesired))
              shared->pose_desired = layout.at(TraceGroup::kDesired);
            new (self) P(nb::cast(controller.panda, nb::rv_policy::reference), std::move(mpc),
                         std::make_shared<std::timed_mutex>(), true, std::move(shared));
            self->terminate_owner = std::move(terminate_owner);
          },
          "controller"_a, "lead"_a, "period"_a, "horizon"_a, "execute"_a, "fallback"_a,
          "prediction"_a, "check"_a, "max_decisions"_a, "max_ticks"_a, "clock"_a, "delay"_a,
          "default_delay"_a, "executor_cpu"_a = nb::none(), "terminate"_a = nb::none(),
          "trace"_a = true, "bodies"_a = nb::none(), "faults"_a = nb::none(),
          "observe"_a = ObservationModel{}, "policy"_a = ObservationPolicy{},
          "observation_log"_a = 1 << 12,
          "Periods, as the C++ MpcOptions. Use mj_franka.Mpc, which takes seconds. faults, for "
          "the tests: (body, force, from, to), MpcFaults' force on the executor's world alone.")
      .def("handle",
           [](const P &p) { return new P(p.panda_obj, p.mpc, p.waiting, false, p.shared); },
           "A planner's handle: shares the Mpc, never stops it.")
      .def_prop_ro("command_width", [](const P &p) { return p.mpc->command_width(); })
      .def_prop_ro("commands", [](const P &p) { return static_cast<int>(p.shared->commands); },
                   "How commands look in Python (MpcCommands, mj_franka/mpc.py).")
      .def_prop_ro("period_s", [](const P &p) { return p.mpc->period_s(); })
      .def_prop_ro("trace_columns", [](const P &p) { return p.shared->columns; })
      .def(
          "start",
          [](P &p, const Checkpoint &parent, In initial) {
            const int n = commands_in(initial, p.mpc->command_width(), "initial");
            if (n < 1) throw nb::value_error("start needs at least one command");
            gil_release release;
            p.mpc->start(parent, initial.data(), n);
          },
          "parent"_a, "initial"_a)
      .def(
          "next_request",
          [](P &p, double timeout_s) -> nb::object {
            RequestStatus got;
            {
              gil_release release;
              got = p.mpc->next_request(p.buffer, timeout_s);
            }
            if (got != RequestStatus::kReady) return nb::make_tuple(got, nb::none());
            return nb::make_tuple(got, request_out(p, true));
          },
          "timeout_s"_a, "(RequestStatus, PlanRequest or None). Releases the GIL while waiting.")
      .def(
          "next_observation",
          [](P &p, double timeout_s) -> nb::object {
            RequestStatus got;
            {
              gil_release release;
              got = p.mpc->next_observation(p.buffer, timeout_s);
            }
            if (got != RequestStatus::kReady) return nb::make_tuple(got, nb::none());
            return nb::make_tuple(got, request_out(p, false));
          },
          "timeout_s"_a,
          "Observation mode: (RequestStatus, PlanRequest or None), without estimate or prediction "
          "(checkpoint None). Releases the GIL while waiting.")
      .def(
          "predict",
          [](P &p, std::int64_t decision, const Checkpoint &estimate) -> nb::object {
            if (decision != p.buffer.decision)
              throw nb::value_error("predict the request next_observation returned last");
            RequestStatus got;
            {
              gil_release release;
              got = p.mpc->predict(p.buffer, estimate);
            }
            if (got != RequestStatus::kReady) return nb::make_tuple(got, nb::none());
            return nb::make_tuple(got, request_out(p, true));
          },
          "decision"_a, "estimate"_a,
          "Observation mode: the request with estimate advanced to its handoff. Releases the GIL.")
      .def("observations",
           [](P &p) {
             std::vector<ObservationRecord> r;
             {
               gil_release release;
               r = p.mpc->observations();
             }
             return r;
           })
      .def("oracle",
           [](P &p) {
             nb::list out;
             for (const MpcOracle &o : p.mpc->oracle())
               out.append(nb::make_tuple(o.decision, o.tick, o.state));
             return out;
           })
      .def(
          "submit",
          [](P &p, std::int64_t decision, In commands) {
            const int n = commands_in(commands, p.mpc->command_width(), "commands");
            gil_release release;
            return p.mpc->submit(decision, commands.data(), n);
          },
          "decision"_a, "commands"_a)
      .def("decline", [](P &p, std::int64_t decision) { return p.mpc->decline(decision); },
           "decision"_a)
      .def(
          "fail",
          [](P &p, std::int64_t decision, const std::string &message, bool stop) {
            return p.mpc->fail(decision, message.c_str(), stop);
          },
          "decision"_a, "message"_a, "stop"_a = true)
      .def("stop", [](P &p) { p.mpc->stop(); })
      .def(
          "wait",
          [](P &p, std::optional<double> timeout) {
            gil_release release;
            return p.wait(timeout ? *timeout : -1.0);
          },
          "timeout"_a = nb::none())
      .def_prop_ro("status", [](const P &p) { return p.mpc->status(); })
      .def_prop_ro("reason", [](const P &p) { return p.mpc->reason(); })
      .def_prop_ro("robot_status", [](const P &p) { return p.mpc->robot_status(); })
      .def_prop_ro("error", [](const P &p) { return std::string(p.mpc->error()); })
      .def_prop_ro("dropped", [](const P &p) { return p.mpc->dropped(); })
      .def_prop_ro(
          "_executor_restores",
          [](const P &p) {
            if (p.mpc->status() == MpcStatus::kIdle || p.mpc->status() == MpcStatus::kRunning)
              throw nb::value_error("the run has not ended");
            return detail::MpcAccess::executor_restores(*p.mpc);
          },
          "For the tests: how often the executor's control was restored (once, at start).")
      .def("ticks",
           [](P &p) {
             std::vector<double> rows;
             const std::vector<MpcTickRecord> t = p.mpc->ticks(&rows);
             const size_t n = t.size(), W = static_cast<size_t>(p.mpc->row_width());
             auto tick = owned<std::int64_t>({n}), wall = owned<std::int64_t>({n});
             auto decision = owned<std::int64_t>({n}), index = owned<std::int64_t>({n});
             auto flags = owned<std::uint32_t>({n});
             auto row = owned<double>({n, W});
             for (size_t i = 0; i < n; ++i) {
               tick.data()[i] = t[i].tick, wall.data()[i] = t[i].wall_ns;
               decision.data()[i] = t[i].decision, index.data()[i] = t[i].index;
               flags.data()[i] = t[i].flags;
             }
             std::copy(rows.begin(), rows.end(), row.data());
             for (const int c : {p.shared->pose_command, p.shared->pose_desired})
               if (c >= 0)
                 for (size_t i = 0; i < n; ++i)
                   to_row_major(rows.data() + i * W + c, row.data() + i * W + c);
             nb::dict o;
             o["tick"] = tick, o["wall_ns"] = wall, o["decision"] = decision, o["index"] = index;
             o["flags"] = flags, o["row"] = row;
             return o;
           })
      .def("events",
           [](P &p) {
             const std::vector<MpcEvent> e = p.mpc->events();
             const size_t n = e.size();
             auto kind = owned<int>({n});
             auto decision = owned<std::int64_t>({n}), tick = owned<std::int64_t>({n});
             auto handoff = owned<std::int64_t>({n}), delivered = owned<std::int64_t>({n});
             auto qe = owned<double>({n}), dqe = owned<double>({n});
             auto pe = owned<double>({n}), oe = owned<double>({n}), ve = owned<double>({n, 2});
             auto reason = owned<int>({n}), evidence = owned<int>({n});
             auto record = owned<std::int64_t>({n}), measured = owned<std::int64_t>({n});
             auto command = owned<std::int64_t>({n, 2});
             auto unchecked = owned<int>({n});
             for (size_t i = 0; i < n; ++i) {
               kind.data()[i] = static_cast<int>(e[i].kind);
               decision.data()[i] = e[i].generation, tick.data()[i] = e[i].tick;
               handoff.data()[i] = e[i].handoff, delivered.data()[i] = e[i].delivered;
               qe.data()[i] = e[i].q_error, dqe.data()[i] = e[i].dq_error;
               pe.data()[i] = e[i].position_error, oe.data()[i] = e[i].orientation_error;
               ve.data()[2 * i] = e[i].velocity_error[0];
               ve.data()[2 * i + 1] = e[i].velocity_error[1];
               reason.data()[i] = static_cast<int>(e[i].reason);
               evidence.data()[i] = static_cast<int>(e[i].evidence);
               record.data()[i] = e[i].record, measured.data()[i] = e[i].measured;
               command.data()[2 * i] = e[i].command_decision;
               command.data()[2 * i + 1] = e[i].command_index;
               unchecked.data()[i] = e[i].bodies_unchecked;
             }
             nb::dict o;
             o["kind"] = kind, o["decision"] = decision, o["tick"] = tick, o["handoff"] = handoff;
             o["delivered"] = delivered, o["q_error"] = qe, o["dq_error"] = dqe;
             o["position_error"] = pe, o["orientation_error"] = oe, o["velocity_error"] = ve;
             o["reason"] = reason, o["evidence"] = evidence, o["record"] = record;
             o["measured"] = measured, o["command"] = command, o["bodies_unchecked"] = unchecked;
             return o;
           })
      .def("decisions",
           [](P &p) {
             const std::vector<MpcRecord> r = p.mpc->decisions();
             const size_t n = r.size();
             auto decision = owned<std::int64_t>({n}), tick = owned<std::int64_t>({n});
             auto handoff = owned<std::int64_t>({n}), delivered = owned<std::int64_t>({n});
             auto ws = owned<std::int64_t>({n}), wr = owned<std::int64_t>({n});
             auto wa = owned<std::int64_t>({n});
             auto answer = owned<int>({n}), length = owned<int>({n});
             auto q = owned<double>({n, 7}), dq = owned<double>({n, 7});
             auto contact = owned<bool>({n}), running = owned<bool>({n});
             for (size_t i = 0; i < n; ++i) {
               decision.data()[i] = r[i].decision, tick.data()[i] = r[i].tick;
               handoff.data()[i] = r[i].handoff, delivered.data()[i] = r[i].delivered;
               ws.data()[i] = r[i].wall_snapshot_ns, wr.data()[i] = r[i].wall_request_ns;
               wa.data()[i] = r[i].wall_answer_ns;
               answer.data()[i] = static_cast<int>(r[i].answer), length.data()[i] = r[i].length;
               std::copy(r[i].q.begin(), r[i].q.end(), q.data() + 7 * i);
               std::copy(r[i].dq.begin(), r[i].dq.end(), dq.data() + 7 * i);
               contact.data()[i] = r[i].contact, running.data()[i] = r[i].running;
             }
             nb::dict o;
             o["decision"] = decision, o["tick"] = tick, o["handoff"] = handoff;
             o["delivered"] = delivered, o["wall_snapshot_ns"] = ws, o["wall_request_ns"] = wr;
             o["wall_answer_ns"] = wa, o["answer"] = answer, o["length"] = length;
             o["q"] = q, o["dq"] = dq, o["contact"] = contact, o["running"] = running;
             return o;
           })
      .def("final_checkpoint", [](const P &p) { return p.mpc->final_checkpoint(); })
      .def("final_result", [](const P &p) { return p.mpc->final_result(); });
}

void bind_async_mpc(nb::module_ &m) {
  nb::enum_<MpcFallback>(m, "MpcFallback", nb::is_arithmetic())
      .value("HOLD", MpcFallback::kHold)
      .value("STOP", MpcFallback::kStop);
  nb::enum_<MpcPrediction>(m, "MpcPrediction", nb::is_arithmetic())
      .value("EXACT", MpcPrediction::kExact)
      .value("NONE", MpcPrediction::kNone)
      .value("OBSERVED", MpcPrediction::kObserved);
  nb::enum_<MpcReason>(m, "MpcReason", nb::is_arithmetic(),
                       "Observation mode: why a plan was refused or a request deferred "
                       "(docs/observations.md).")
      .value("NONE", MpcReason::kNone)
      .value("DRIFT", MpcReason::kDrift)
      .value("STALE", MpcReason::kStale)
      .value("MISMATCH", MpcReason::kMismatch);
  nb::enum_<MpcEvidence>(m, "MpcEvidence", nb::is_arithmetic(),
                         "Observation mode: the evidence a handoff had (docs/observations.md).")
      .value("EXACT", MpcEvidence::kExact)
      .value("FRESH", MpcEvidence::kFresh)
      .value("REPEATED", MpcEvidence::kRepeated)
      .value("NONE", MpcEvidence::kNone);
  nb::enum_<ObservationVerdict>(m, "ObservationVerdict", nb::is_arithmetic())
      .value("ACCEPTED", ObservationVerdict::kAccepted)
      .value("SUPERSEDED", ObservationVerdict::kSuperseded)
      .value("CLOCK", ObservationVerdict::kClock);
  auto vec = [](const auto &a) {
    auto out = owned<double>({a.size()});
    std::copy(a.begin(), a.end(), out.data());
    return nb::cast(out);
  };
  nb::class_<BodyEstimate>(m, "BodyEstimate",
                           "One camera frame of one body (docs/observations.md): its 13 body values "
                           "(position, quaternion w x y z, linear and angular velocity; world frame) "
                           "measured at the start of tick `tick`.")
      .def_ro("body", &BodyEstimate::body)
      .def_ro("tick", &BodyEstimate::tick)
      .def_ro("arrival", &BodyEstimate::arrival)
      .def_ro("valid", &BodyEstimate::valid)
      .def_prop_ro("values", [vec](const BodyEstimate &b) { return vec(b.values); })
      .def_prop_ro("position", [vec](const BodyEstimate &b) {
        return vec(std::array<double, 3>{b.values[0], b.values[1], b.values[2]});
      })
      .def_prop_ro("quaternion", [vec](const BodyEstimate &b) {
        return vec(std::array<double, 4>{b.values[3], b.values[4], b.values[5], b.values[6]});
      })
      .def_prop_ro("velocity", [vec](const BodyEstimate &b) {
        return vec(std::array<double, 6>{b.values[7], b.values[8], b.values[9], b.values[10],
                                         b.values[11], b.values[12]});
      });
  nb::class_<ObservationRecord>(
      m, "ObservationRecord",
      "One record of the arm, measured at the start of tick `tick` (docs/observations.md, \"The "
      "observation record\"). The ids and ticks are writable, so a test can make a timestamp "
      "fault in a recorded stream.")
      .def(nb::init<const ObservationRecord &>(), "other"_a)
      .def_rw("id", &ObservationRecord::id)
      .def_rw("tick", &ObservationRecord::tick)
      .def_rw("arrival", &ObservationRecord::arrival)
      .def_rw("time", &ObservationRecord::time)
      .def_prop_ro("q", [vec](const ObservationRecord &r) { return vec(r.q); })
      .def_prop_ro("dq", [vec](const ObservationRecord &r) { return vec(r.dq); })
      .def_prop_ro("finger_q", [vec](const ObservationRecord &r) { return vec(r.finger_q); })
      .def_prop_ro("finger_dq", [vec](const ObservationRecord &r) { return vec(r.finger_dq); })
      .def_prop_ro("load", [vec](const ObservationRecord &r) { return vec(r.load); })
      .def_prop_ro("contact",
                   [](const ObservationRecord &r) {
                     auto out = owned<bool>({13});
                     std::copy(r.contact.begin(), r.contact.end(), out.data());
                     return nb::cast(out);
                   })
      .def_ro("stopped", &ObservationRecord::stopped)
      .def_prop_ro("command",
                   [](const ObservationRecord &r) {
                     return nb::make_tuple(r.command_decision, r.command_index);
                   })
      .def_ro("host", &ObservationRecord::host)
      .def_ro("bodies", &ObservationRecord::bodies)
      .def_ro("arm", &ObservationRecord::arm)
      .def_ro("verdict", &ObservationRecord::verdict);
  nb::class_<ObservationModel>(m, "_ObservationModel",
                               "mpc.hpp's ObservationModel, in periods: use mj_franka.ObservationModel.")
      .def(nb::init<>())
      .def_rw("delay", &ObservationModel::delay)
      .def_rw("delays", &ObservationModel::delays)
      .def_rw("noise", &ObservationModel::noise)
      .def_rw("drop", &ObservationModel::drop)
      .def_rw("clock", &ObservationModel::clock)
      .def_rw("bodies", &ObservationModel::bodies)
      .def_rw("body_period", &ObservationModel::body_period)
      .def_rw("body_delay", &ObservationModel::body_delay)
      .def_rw("body_noise", &ObservationModel::body_noise)
      .def_rw("body_drop", &ObservationModel::body_drop)
      .def_rw("recorded", &ObservationModel::recorded);
  nb::class_<ObservationPolicy>(m, "_ObservationPolicy",
                                "mpc.hpp's ObservationPolicy, in periods: use "
                                "mj_franka.ObservationPolicy.")
      .def(nb::init<>())
      .def_rw("max_age", &ObservationPolicy::max_age)
      .def_rw("body_max_age", &ObservationPolicy::body_max_age)
      .def_rw("latency", &ObservationPolicy::latency)
      .def_rw("clock_tolerance", &ObservationPolicy::clock_tolerance)
      .def_rw("max_invalid", &ObservationPolicy::max_invalid)
      .def_rw("contact", &ObservationPolicy::contact);
  m.def(
      "_estimate",
      [](Panda &p, const ObservationRecord &record, std::vector<int> joints,
         std::vector<std::vector<double>> qpos, std::vector<std::vector<double>> qvel,
         std::vector<double> extra) {
        std::vector<JointEstimate> e(joints.size());
        for (size_t i = 0; i < joints.size(); ++i)
          e[i] = {joints[i], std::move(qpos[i]), std::move(qvel[i])};
        return estimate(p.panda, record, e, extra);
      },
      "panda"_a, "record"_a, "joints"_a, "qpos"_a, "qvel"_a, "extra"_a,
      "mpc.hpp's estimate(): use mj_franka.estimate.");
  nb::enum_<SubmitStatus>(m, "SubmitStatus", nb::is_arithmetic(),
                          "An answer's fate (docs/async_mpc.md).")
      .value("QUEUED", SubmitStatus::kQueued)
      .value("OBSOLETE", SubmitStatus::kObsolete)
      .value("ENDED", SubmitStatus::kEnded)
      .value("BUSY", SubmitStatus::kBusy);
  nb::enum_<RequestStatus>(m, "RequestStatus", nb::is_arithmetic())
      .value("READY", RequestStatus::kReady)
      .value("TIMEOUT", RequestStatus::kTimeout)
      .value("ENDED", RequestStatus::kEnded);
  nb::enum_<MpcAnswer>(m, "MpcAnswer", nb::is_arithmetic())
      .value("SUBMITTED", MpcAnswer::kSubmitted)
      .value("DECLINED", MpcAnswer::kDeclined)
      .value("FAILED", MpcAnswer::kFailed);
  nb::class_<PyHandoffCheck>(
      m, "HandoffCheck",
      "What the executor compares at a plan's handoff T with the state the plan was scored from "
      "(docs/async_mpc.md, \"The handoff check\"): the arm's joints and velocities (q, rad; dq, "
      "rad/s: the largest absolute difference per joint), the arm-contact flag, and for each of "
      "bodies (names or ids, as a rollout's bodies=) its position (m: the distance between "
      "origins), orientation (rad: the rotation angle between the two) and, with velocity a "
      "pair (m/s, rad/s), its linear and angular velocity (the norms of the differences). A "
      "tolerance of 0 is bitwise equality, and a NaN never passes. The default compares q, dq "
      "and the contact flag exactly.")
      .def(
          "__init__",
          [](PyHandoffCheck *c, double q, double dq, bool contact, nb::object bodies,
             double position, double orientation, std::optional<std::array<double, 2>> velocity) {
            new (c) PyHandoffCheck{};
            c->check.q = q, c->check.dq = dq, c->check.contact = contact;
            c->check.position = position, c->check.orientation = orientation;
            c->check.velocity = velocity;
            c->bodies = std::move(bodies);
          },
          nb::kw_only(), "q"_a = 0.0, "dq"_a = 0.0, "contact"_a = true, "bodies"_a = nb::none(),
          "position"_a = 0.0, "orientation"_a = 0.0, "velocity"_a = nb::none())
      .def_prop_rw(
          "q", [](const PyHandoffCheck &c) { return c.check.q; },
          [](PyHandoffCheck &c, double v) { c.check.q = v; })
      .def_prop_rw(
          "dq", [](const PyHandoffCheck &c) { return c.check.dq; },
          [](PyHandoffCheck &c, double v) { c.check.dq = v; })
      .def_prop_rw(
          "contact", [](const PyHandoffCheck &c) { return c.check.contact; },
          [](PyHandoffCheck &c, bool v) { c.check.contact = v; })
      .def_rw("bodies", &PyHandoffCheck::bodies)
      .def_prop_rw(
          "position", [](const PyHandoffCheck &c) { return c.check.position; },
          [](PyHandoffCheck &c, double v) { c.check.position = v; })
      .def_prop_rw(
          "orientation", [](const PyHandoffCheck &c) { return c.check.orientation; },
          [](PyHandoffCheck &c, double v) { c.check.orientation = v; })
      .def_prop_rw(
          "velocity", [](const PyHandoffCheck &c) { return c.check.velocity; },
          [](PyHandoffCheck &c, std::optional<std::array<double, 2>> v) { c.check.velocity = v; },
          nb::arg("value").none());
  nb::class_<RolloutResult>(m, "RolloutResult",
                            "One rollout's result (docs/rollout.md): status, reason, periods "
                            "attempted, physics steps, and the stopping step within the last "
                            "period (0 if none).")
      .def_ro("status", &RolloutResult::status)
      .def_ro("reason", &RolloutResult::reason)
      .def_ro("periods", &RolloutResult::periods)
      .def_ro("steps", &RolloutResult::steps)
      .def_ro("stop_step", &RolloutResult::stop_step);
  nb::class_<PyPlanRequest>(m, "PlanRequest",
                            "One decision's request (docs/async_mpc.md): copies, valid after "
                            "the decision resolves and after the Mpc is gone.")
      .def_ro("decision", &PyPlanRequest::decision, "n: the decision's id, from 1")
      .def_ro("tick", &PyPlanRequest::tick, "k: the observation's tick, in periods since start")
      .def_ro("handoff", &PyPlanRequest::handoff, "T = k + lead, in periods since start")
      .def_ro("observed_time", &PyPlanRequest::observed_time,
              "s: x(k)'s simulated time, data.time at the start of tick k")
      .def_ro("handoff_time", &PyPlanRequest::handoff_time,
              "s: the predicted simulated time at the start of tick T")
      .def_prop_ro(
          "checkpoint", [](const PyPlanRequest &r) { return r.predicted; },
          "x̂(T), the state predicted at the handoff: the parent for rollouts (x(k) with "
          "prediction=\"none\")")
      .def_ro("observed", &PyPlanRequest::observed,
              "x(k), the checkpoint the executor captured; None in observation mode")
      .def_ro("record", &PyPlanRequest::record,
              "observation mode: the ObservationRecord the estimate is built from (its bodies: "
              "the newest valid camera frame per body at k); None otherwise")
      .def_ro("history", &PyPlanRequest::history,
              "observation mode: c[m, k), the commands applied since the record, in the "
              "control's layout; None otherwise")
      .def_ro("estimate", &PyPlanRequest::estimate,
              "observation mode: x~(m), the checkpoint the prediction started from; None otherwise")
      .def_ro("committed", &PyPlanRequest::committed,
              "c[k, T): the commands that execute whatever the planner decides, lead of them in "
              "the control's layout (poses lead x 4 x 4; joint values lead x 7; twists lead x 6; "
              "JointImpedance's {'q_d', 'dq_d'}, each lead x 7)")
      .def_ro("start", &PyPlanRequest::start,
              "the arm at x̂(T), a RolloutOutcome of one, as batch.start")
      .def_ro("running", &PyPlanRequest::running,
              "False if the committed commands end in a robot stop before T");
  bind_mpc_control<CartesianImpedance>(m);
  bind_mpc_control<Controller>(m);
  bind_mpc_control<Motion>(m);
  bind_mpc_control<CartesianMotion>(m);
  bind_mpc_control<TorqueControl>(m);
  bind_mpc_control<JointImpedance>(m);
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
          gil_release release;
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

// The Cartesian session's trace (docs/hardware.md): poses n x 4 x 4 (row-major), twists n x 6.
nb::dict cartesian_session_trace_of(const std::vector<CartesianTraceRow> &r, bool pose) {
  using R = CartesianTraceRow;
  const size_t n = r.size();
  nb::dict t;
  t["time"] = column_of<double>(r, [](const R &x) { return x.time; });
  t["step"] = column_of<std::int64_t>(r, [](const R &x) { return x.step; });
  t["index"] = column_of<std::int64_t>(r, [](const R &x) { return x.index; });
  t["period_steps"] = column_of<std::int32_t>(r, [](const R &x) { return x.period_steps; });
  t["flags"] = column_of<std::uint32_t>(r, [](const R &x) { return x.flags; });
  const auto poses = [&](std::array<double, 16> R::*f) {
    auto a = owned<double>({n, 4, 4});
    for (size_t i = 0; i < n; ++i) to_row_major((r[i].*f).data(), a.data() + 16 * i);
    return a;
  };
  if (pose) {
    t["values"] = poses(&R::values);
  } else {
    auto a = owned<double>({n, 6});
    for (size_t i = 0; i < n; ++i)
      std::copy(r[i].values.begin(), r[i].values.begin() + 6, a.data() + 6 * i);
    t["values"] = a;
  }
  t["elbow"] = rows_of<2>(r, &R::elbow);
  t["has_elbow"] = column_of<bool>(r, [](const R &x) { return x.has_elbow; });
  t["q"] = rows_of<7>(r, &R::q);
  t["dq"] = rows_of<7>(r, &R::dq);
  t["q_d"] = rows_of<7>(r, &R::q_d);
  t["dq_d"] = rows_of<7>(r, &R::dq_d);
  t["tau_J"] = rows_of<7>(r, &R::tau_J);
  t["tau_ext"] = rows_of<7>(r, &R::tau_ext);
  t["O_T_EE"] = poses(&R::O_T_EE);
  t["O_T_EE_c"] = poses(&R::O_T_EE_c);
  t["O_dP_EE_c"] = rows_of<6>(r, &R::O_dP_EE_c);
  t["wrench_ext"] = rows_of<6>(r, &R::wrench_ext);
  t["elbow_c"] = rows_of<2>(r, &R::elbow_c);
  t["delbow_c"] = column_of<double>(r, [](const R &x) { return x.delbow_c; });
  t["robot_mode"] = column_of<std::int32_t>(r, [](const R &x) { return x.robot_mode; });
  t["joint_collision"] = column_of<bool>(r, [](const R &x) { return x.joint_collision; });
  t["cartesian_collision"] = column_of<bool>(r, [](const R &x) { return x.cartesian_collision; });
  t["success_rate"] = column_of<double>(r, [](const R &x) { return x.success_rate; });
  return t;
}

void bind_cartesian_session(nb::module_ &h) {
  h.attr("FRAME_TOLERANCE") = kFrameTolerance;
  nb::class_<CartesianSessionConfig>(h, "CartesianSessionConfig")
      .def(nb::init<>())
      .def(
          "__init__",
          [](CartesianSessionConfig *c, CartesianConfig motion, bool elbow) {
            new (c) CartesianSessionConfig{};
            c->motion = motion;
            c->elbow = elbow;
          },
          "motion"_a, "elbow"_a = false)
      .def_rw("motion", &CartesianSessionConfig::motion)
      .def_rw("elbow", &CartesianSessionConfig::elbow)
      .def_rw("alignment_translation", &CartesianSessionConfig::alignment_translation)
      .def_rw("alignment_rotation", &CartesianSessionConfig::alignment_rotation)
      .def_rw("joint_reflex_nm", &CartesianSessionConfig::joint_reflex_nm)
      .def_rw("cartesian_reflex", &CartesianSessionConfig::cartesian_reflex)
      .def_rw("joint_impedance", &CartesianSessionConfig::joint_impedance)
      .def_rw("max_commands", &CartesianSessionConfig::max_commands)
      .def_rw("trace_steps", &CartesianSessionConfig::trace_steps);

  nb::class_<CartesianSession>(h, "CartesianSession")
      .def(nb::init<const CartesianSessionConfig &>(), "config"_a = CartesianSessionConfig{})
      .def_prop_ro("config", &CartesianSession::config)
      .def(
          "submit",
          [](CartesianSession &s, In commands, std::optional<In> elbows) {
            const bool pose = s.config().motion.type == CartesianType::kPose;
            std::vector<double> flat;
            int n;
            if (pose) {
              check_shape(commands, {-1, 4, 4}, "commands");
              n = static_cast<int>(commands.shape(0));
              flat.resize(16 * size_t(n));
              for (int k = 0; k < n; ++k)
                to_column_major(commands.data() + 16 * k, flat.data() + 16 * k);
            } else {
              check_shape(commands, {-1, 6}, "commands");
              n = static_cast<int>(commands.shape(0));
              flat.assign(commands.data(), commands.data() + 6 * size_t(n));
            }
            if (elbows) {
              check_shape(*elbows, {-1, 2}, "elbows");
              if (static_cast<int>(elbows->shape(0)) != n)
                throw nb::value_error("elbows must have one row per command");
            }
            return s.submit(flat.data(), elbows ? elbows->data() : nullptr, n);
          },
          "commands"_a, "elbows"_a = nb::none(),
          "Queue n x 4 x 4 poses or n x 6 twists, one per control period, with n x 2 elbows when "
          "config.elbow. False (nothing queued) if the queue lacks room; ValueError for a "
          "non-finite value, a pose that is not a homogeneous transform, a bad elbow sign, or "
          "elbows given or missing against config.elbow.")
      .def("finish", &CartesianSession::finish, "After the queued commands, end at rest.")
      .def("stop", &CartesianSession::stop, "Stop from the next control period.")
      .def("fail", &CartesianSession::fail, "status"_a, "reason"_a,
           "The backend's report of a robot error that ended control: status REFLEX or FAULT.")
      .def_prop_ro("status", &CartesianSession::status)
      .def_prop_ro("reason", &CartesianSession::reason)
      .def_prop_ro("dropped_rows", &CartesianSession::dropped_rows)
      .def(
          "drain",
          [](CartesianSession &s) {
            std::vector<CartesianTraceRow> rows;
            constexpr int kChunk = 4096;
            for (;;) {
              const size_t at = rows.size();
              rows.resize(at + kChunk);
              const int got = s.drain(rows.data() + at, kChunk);
              rows.resize(at + got);
              if (got < kChunk) break;
            }
            return cartesian_session_trace_of(rows,
                                              s.config().motion.type == CartesianType::kPose);
          },
          "The trace rows not yet drained, oldest first, as a dict of arrays (docs/hardware.md).");

  h.def(
      "run_simulated",
      [](CartesianSession &s, PyCartesian &m, nb::object data, int stop_at) {
        mjData *d = address_of<mjData>(data, "MjData");
        std::vector<CartesianPeriod> trace;
        {
          gil_release release;
          run_simulated(s, m.motion, d, stop_at, &trace);
        }
        return cartesian_trace_dict(trace, m.motion.config().type == CartesianType::kPose);
      },
      "session"_a, "motion"_a, "data"_a, "stop_at"_a = -1,
      "libfranka and the robot, simulated by motion (mj_franka.CartesianMotion, docs/cartesian.md): "
      "starts the session at data's state and runs it to its end, each period's command taken by "
      "motion.step. stop_at >= 0 calls session.stop() before that period. Returns the motion's "
      "periods, as CartesianMotion.run does. Releases the GIL.");
}

// ---- torque laws on a robot (docs/hardware.md, issue #49) ----

nb::dict torque_session_trace_of(const std::vector<TorqueTraceRow> &r, int width) {
  using R = TorqueTraceRow;
  const size_t n = r.size();
  nb::dict t;
  t["time"] = column_of<double>(r, [](const R &x) { return x.time; });
  t["step"] = column_of<std::int64_t>(r, [](const R &x) { return x.step; });
  t["index"] = column_of<std::int64_t>(r, [](const R &x) { return x.index; });
  t["period_steps"] = column_of<std::int32_t>(r, [](const R &x) { return x.period_steps; });
  t["flags"] = column_of<std::uint32_t>(r, [](const R &x) { return x.flags; });
  auto target = owned<double>({n, size_t(width)});
  for (size_t i = 0; i < n; ++i)
    std::copy(r[i].target.begin(), r[i].target.begin() + width, target.data() + width * i);
  t["target"] = target;
  t["tau_task"] = rows_of<7>(r, &R::tau_task);
  t["tau"] = rows_of<7>(r, &R::tau);
  t["q"] = rows_of<7>(r, &R::q);
  t["dq"] = rows_of<7>(r, &R::dq);
  t["coriolis"] = rows_of<7>(r, &R::coriolis);
  t["tau_J"] = rows_of<7>(r, &R::tau_J);
  t["tau_J_d"] = rows_of<7>(r, &R::tau_J_d);
  t["tau_ext"] = rows_of<7>(r, &R::tau_ext);
  auto poses = owned<double>({n, 4, 4});
  for (size_t i = 0; i < n; ++i) to_row_major(r[i].O_T_EE.data(), poses.data() + 16 * i);
  t["O_T_EE"] = poses;
  t["wrench_ext"] = rows_of<6>(r, &R::wrench_ext);
  t["robot_mode"] = column_of<std::int32_t>(r, [](const R &x) { return x.robot_mode; });
  t["joint_collision"] = column_of<bool>(r, [](const R &x) { return x.joint_collision; });
  t["cartesian_collision"] = column_of<bool>(r, [](const R &x) { return x.cartesian_collision; });
  t["success_rate"] = column_of<double>(r, [](const R &x) { return x.success_rate; });
  return t;
}

void bind_torque_session(nb::module_ &h) {
  h.attr("MAX_TARGET_WIDTH") = kMaxTargetWidth;
  nb::class_<TorqueLaw>(h, "TorqueLaw", "A native torque law (C++ only; docs/hardware.md).")
      .def_prop_ro("target_width", &TorqueLaw::target_width)
      .def_prop_ro("state_size", &TorqueLaw::state_size,
                   "The doubles of state the law keeps across periods: 0 none, -1 undeclared "
                   "(docs/rollout.md, D4). A batch kernel refuses an undeclared law; a motion's "
                   "checkpoints hold a declared state in their law block (docs/outcomes.md).")
      .def_prop_ro("state_id", &TorqueLaw::state_id,
                   "The identity of what the law's state means, which a checkpoint's law block "
                   "records as its law_id: 0 for a law without state (docs/outcomes.md).");
  nb::class_<CartesianImpedanceLaw, TorqueLaw>(h, "CartesianImpedanceLaw")
      .def(
          "__init__",
          [](CartesianImpedanceLaw *l, std::optional<In> K, std::optional<In> D) {
            if (K.has_value() != D.has_value())
              throw nb::value_error("give both stiffness and damping, or neither");
            if (K)
              new (l) CartesianImpedanceLaw({cols6(*K, "stiffness"), cols6(*D, "damping")});
            else
              new (l) CartesianImpedanceLaw();
          },
          "stiffness"_a = nb::none(), "damping"_a = nb::none(),
          "libfranka's Cartesian impedance example as a torque law: the same function as "
          "CartesianImpedance. Gains 6 x 6 (default: 150 N/m, 10 N m/rad, damping 2 sqrt(k)).")
      .def_prop_ro(
          "stiffness", [](const CartesianImpedanceLaw &l) { return square6(l.gains().stiffness); },
          nb::rv_policy::move)
      .def_prop_ro(
          "damping", [](const CartesianImpedanceLaw &l) { return square6(l.gains().damping); },
          nb::rv_policy::move)
      .def(
          "set_gains",
          [](CartesianImpedanceLaw &l, In K, In D) {
            l.set_gains({cols6(K, "stiffness"), cols6(D, "damping")});
          },
          "stiffness"_a, "damping"_a, "Between sessions, never while one using this law runs.")
      .def_rw("alignment_translation", &CartesianImpedanceLaw::alignment_translation)
      .def_rw("alignment_rotation", &CartesianImpedanceLaw::alignment_rotation);

  nb::class_<JointImpedanceLaw, TorqueLaw>(h, "JointImpedanceLaw")
      .def(
          "__init__",
          [](JointImpedanceLaw *l, std::optional<In> K, std::optional<In> D) {
            std::array<double, 7> k = JointImpedanceLaw::kStiffness, d = JointImpedanceLaw::kDamping;
            if (K) {
              check_shape(*K, {7}, "stiffness");
              std::copy(K->data(), K->data() + 7, k.begin());
            }
            if (D) {
              check_shape(*D, {7}, "damping");
              std::copy(D->data(), D->data() + 7, d.begin());
            }
            new (l) JointImpedanceLaw(k, d);
          },
          "stiffness"_a = nb::none(), "damping"_a = nb::none(),
          "libfranka's joint impedance example law: K (q_d - q) - D dq toward the desired joints "
          "the robot reports, plus a feedforward target (7, N m). Default gains the example's.")
      .def_prop_ro("stiffness", &JointImpedanceLaw::stiffness)
      .def_prop_ro("damping", &JointImpedanceLaw::damping);

  nb::class_<TorqueSessionConfig>(h, "TorqueSessionConfig")
      .def(nb::init<>())
      .def_rw("torque", &TorqueSessionConfig::torque)
      .def_rw("add_coriolis", &TorqueSessionConfig::add_coriolis)
      .def_rw("rest_velocity", &TorqueSessionConfig::rest_velocity)
      .def_rw("max_stop_periods", &TorqueSessionConfig::max_stop_periods)
      .def_prop_rw(
          "F_T_NE", [](const TorqueSessionConfig &c) { return matrix_of(c.F_T_NE); },
          [](TorqueSessionConfig &c, In a) { c.F_T_NE = transform_of(a, "F_T_NE"); })
      .def_prop_rw(
          "NE_T_EE", [](const TorqueSessionConfig &c) { return matrix_of(c.NE_T_EE); },
          [](TorqueSessionConfig &c, In a) { c.NE_T_EE = transform_of(a, "NE_T_EE"); })
      .def_rw("joint_reflex_nm", &TorqueSessionConfig::joint_reflex_nm)
      .def_rw("cartesian_reflex", &TorqueSessionConfig::cartesian_reflex)
      .def_rw("max_commands", &TorqueSessionConfig::max_commands)
      .def_rw("trace_steps", &TorqueSessionConfig::trace_steps);

  nb::class_<TorqueSession>(h, "TorqueSession")
      .def(nb::init<TorqueLaw &, const TorqueSessionConfig &>(), "law"_a,
           "config"_a = TorqueSessionConfig{}, nb::keep_alive<1, 2>())
      .def_prop_ro("config", &TorqueSession::config)
      .def(
          "submit",
          [](TorqueSession &s, In targets) {
            const int width = s.law().target_width();
            std::vector<double> flat;
            int n;
            if (targets.ndim() == 3) {  // poses, n x 4 x 4, for a law whose target is one
              check_shape(targets, {-1, 4, 4}, "targets");
              if (width != 16) throw nb::value_error("this law's targets are not poses");
              n = static_cast<int>(targets.shape(0));
              flat.resize(16 * size_t(n));
              for (int k = 0; k < n; ++k)
                to_column_major(targets.data() + 16 * k, flat.data() + 16 * k);
            } else {
              check_shape(targets, {-1, width}, "targets");
              n = static_cast<int>(targets.shape(0));
              flat.assign(targets.data(), targets.data() + width * size_t(n));
            }
            return s.submit(flat.data(), width, n);
          },
          "targets"_a,
          "Queue targets, one per control period: n x target_width, or n x 4 x 4 poses for a law "
          "whose target is O_T_EE_d. False (nothing queued) if the queue lacks room; ValueError "
          "for a wrong width, a non-finite value or a target the law rejects.")
      .def("finish", &TorqueSession::finish, "After the queued targets, end at rest.")
      .def("stop", &TorqueSession::stop, "Hold the law's rest target from the next period, then end at rest.")
      .def("fail", &TorqueSession::fail, "status"_a, "reason"_a,
           "The backend's report of a robot error that ended control: status REFLEX or FAULT.")
      .def_prop_ro("status", &TorqueSession::status)
      .def_prop_ro("reason", &TorqueSession::reason)
      .def_prop_ro("dropped_rows", &TorqueSession::dropped_rows)
      .def(
          "drain",
          [](TorqueSession &s) {
            std::vector<TorqueTraceRow> rows;
            constexpr int kChunk = 4096;
            for (;;) {
              const size_t at = rows.size();
              rows.resize(at + kChunk);
              const int got = s.drain(rows.data() + at, kChunk);
              rows.resize(at + got);
              if (got < kChunk) break;
            }
            return torque_session_trace_of(rows, s.law().target_width());
          },
          "The trace rows not yet drained, oldest first, as a dict of arrays (docs/hardware.md).");

  h.def(
      "run_simulated",
      [](TorqueSession &s, PyTorque &c, nb::object data, int stop_at) {
        mjData *d = address_of<mjData>(data, "MjData");
        std::vector<TorqueStep> trace;
        {
          gil_release release;
          run_simulated(s, c.control, d, stop_at, &trace);
        }
        return torque_trace_dict(trace);
      },
      "session"_a, "control"_a, "data"_a, "stop_at"_a = -1,
      "libfranka and the robot, simulated by control (mj_franka.TorqueControl, docs/torque.md): "
      "starts the session at data's state and runs it to its end, each period's requested torque "
      "taken by control.step. stop_at >= 0 calls session.stop() before that period. Returns the "
      "control's periods, as TorqueControl.run does. Releases the GIL.");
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
          gil_release release;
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

// ---- application termination (docs/outcomes.md, "Application termination") ----

// A compiled callback built in Python: stop_on_contact's ContactStop or stop_in_region's
// RegionStop. Its __mj_franka_terminate__() is the capsule a kernel's terminate= reads.
struct PyTerminate {
  std::unique_ptr<Terminate> terminate;
  TerminateHandle handle;
  std::string kind;
  int reason = 1;
};

// The geoms of a side of stop_on_contact: a str or int, or an iterable of them. A str names a
// body (all its geoms) if the model has a body of that name, else a geom; an int is a body id.
std::vector<int> contact_geoms(const mjModel *m, nb::handle side, const char *what) {
  std::vector<nb::handle> items;
  nb::object held = nb::borrow(side);
  if (nb::isinstance<nb::str>(side) || PyLong_Check(side.ptr())) {
    items.push_back(side);
  } else {
    if (!nb::hasattr(side, "__iter__"))
      throw nb::type_error((std::string(what) + " must be a body or geom name, a body id, or a "
                            "list of them").c_str());
    held = nb::list(side);
    for (nb::handle h : held) items.push_back(h);
  }
  std::vector<int> geoms;
  const auto body_geoms = [&](int b) {
    for (int g = 0; g < m->ngeom; ++g)
      if (m->geom_bodyid[g] == b) geoms.push_back(g);
  };
  for (nb::handle h : items) {
    if (nb::isinstance<nb::str>(h)) {
      const std::string name = nb::cast<std::string>(h);
      if (const int b = mj_name2id(m, mjOBJ_BODY, name.c_str()); b >= 0) {
        body_geoms(b);
      } else if (const int g = mj_name2id(m, mjOBJ_GEOM, name.c_str()); g >= 0) {
        geoms.push_back(g);
      } else {
        throw nb::value_error((std::string(what) + ": the model has no body or geom named \"" +
                               name + "\"").c_str());
      }
    } else if (PyLong_Check(h.ptr()) && !PyBool_Check(h.ptr())) {
      const long b = nb::cast<long>(h);
      if (b < 0 || b >= m->nbody)
        throw nb::value_error((std::string(what) + ": body " + std::to_string(b) +
                               " is not a body of the model").c_str());
      body_geoms(int(b));
    } else {
      throw nb::type_error((std::string(what) + "'s entries must be names (str) or body ids "
                            "(int)").c_str());
    }
  }
  if (geoms.empty())
    throw nb::value_error((std::string(what) + " names no geom").c_str());
  return geoms;
}

std::array<double, 3> bound_of(nb::handle v, const char *what) {
  nb::module_ np = nb::module_::import_("numpy");
  nb::object a = np.attr("asarray")(v, "dtype"_a = "float64");
  if (nb::cast<size_t>(a.attr("size")) != 3 || nb::cast<size_t>(a.attr("ndim")) != 1)
    throw nb::value_error((std::string(what) + " must be 3 values (x, y, z; m)").c_str());
  std::array<double, 3> out;
  for (size_t i = 0; i < 3; ++i) out[i] = nb::cast<double>(a[nb::int_(i)]);
  return out;
}

void bind_terminate(nb::module_ &m) {
  nb::class_<PyTerminate>(m, "Terminate",
                          "A compiled callback that may stop a candidate during a rollout "
                          "(docs/outcomes.md, \"Application termination\"): pass it as a "
                          "kernel's terminate=. Built by stop_on_contact or stop_in_region.")
      .def_prop_ro("kind", [](const PyTerminate &t) { return t.kind; })
      .def_prop_ro("reason", [](const PyTerminate &t) { return t.reason; },
                   "the reason code it stops with")
      .def_prop_ro("every_step", [](const PyTerminate &t) { return t.terminate->every_step(); },
                   "True: checked after every physics step; False: after a period's last only")
      .def_prop_ro("model_id", [](const PyTerminate &t) { return t.terminate->model_id(); },
                   "the model it was built for (Checkpoint.model_id's identity)")
      .def(
          "__mj_franka_terminate__",
          [](nb::handle self) {
            PyTerminate &t = nb::cast<PyTerminate &>(self);
            PyObject *cap = PyCapsule_New(&t.handle, kTerminateCapsule, [](PyObject *c) {
              Py_XDECREF(static_cast<PyObject *>(PyCapsule_GetContext(c)));
            });
            if (!cap) throw nb::python_error();
            Py_INCREF(self.ptr());  // the capsule keeps this object, and so its callback, alive
            PyCapsule_SetContext(cap, self.ptr());
            return nb::steal(cap);
          },
          "The \"mj_franka.terminate.v1\" capsule of this callback (docs/api.md).")
      .def("__repr__", [](const PyTerminate &t) {
        return "<mj_franka.Terminate " + t.kind + " reason=" + std::to_string(t.reason) + ">";
      });

  m.def(
      "stop_on_contact",
      [](nb::object model, nb::handle a, nb::handle b, int reason, bool every_step) {
        const mjModel *mm = address_of<const mjModel>(model, "MjModel");
        const std::vector<int> ga = contact_geoms(mm, a, "a"), gb = contact_geoms(mm, b, "b");
        auto t = std::make_unique<PyTerminate>();
        t->terminate = std::make_unique<ContactStop>(mm, ga, gb, reason, every_step);
        t->handle = {MJF_VERSION, t->terminate.get()};
        t->kind = "stop_on_contact", t->reason = reason;
        return t.release();
      },
      "model"_a, "a"_a, "b"_a, nb::kw_only(), "reason"_a = 1, "every_step"_a = true,
      nb::rv_policy::take_ownership,
      "A compiled callback (Terminate) that stops a candidate with reason (>= 1) when a contact "
      "is between a geom of a and a geom of b. a and b are each a name or a list: a body's name "
      "(all its geoms) if the model has such a body, else a geom's name; or a body id. It reads "
      "mjData's contact list after the step, which holds the contacts detected at the step's "
      "start: the ones whose forces that step applied. every_step=False checks only after a "
      "period's last physics step. ValueError for a name or id the model has not.");
  m.def(
      "stop_in_region",
      [](nb::object model, nb::handle body, nb::handle lower, nb::handle upper, int reason,
         bool every_step) {
        const mjModel *mm = address_of<const mjModel>(model, "MjModel");
        int id = -1;
        if (nb::isinstance<nb::str>(body)) {
          const std::string name = nb::cast<std::string>(body);
          id = mj_name2id(mm, mjOBJ_BODY, name.c_str());
          if (id < 0)
            throw nb::value_error(("the model has no body named \"" + name + "\"").c_str());
        } else if (PyLong_Check(body.ptr()) && !PyBool_Check(body.ptr())) {
          id = nb::cast<int>(body);
        } else {
          throw nb::type_error("body must be a body's name (str) or id (int)");
        }
        auto t = std::make_unique<PyTerminate>();
        t->terminate = std::make_unique<RegionStop>(mm, id, bound_of(lower, "lower"),
                                                    bound_of(upper, "upper"), reason, every_step);
        t->handle = {MJF_VERSION, t->terminate.get()};
        t->kind = "stop_in_region", t->reason = reason;
        return t.release();
      },
      "model"_a, "body"_a, "lower"_a, "upper"_a, nb::kw_only(), "reason"_a = 1,
      "every_step"_a = true, nb::rv_policy::take_ownership,
      "A compiled callback (Terminate) that stops a candidate with reason (>= 1) when body's "
      "position after the step's integration is inside the box lower <= p <= upper (world "
      "frame, m; bounds may be infinite). It reads the post-integration pose "
      "(StepView::body), not mjData's xpos, which still describes the step's start. "
      "every_step=False checks only after a period's last physics step. ValueError for a body "
      "the model has not, a NaN bound or lower above upper.");
  m.def(
      "stop_near",
      [](nb::handle controller, nb::handle point, double radius, int reason, bool every_step) {
        // The control's end effector, as its pool's ee trace (NearStop, terminate.hpp).
        const Panda *panda = nullptr;
        std::array<double, 16> F_T_NE = kFrankaHandF_T_NE, NE_T_EE = kIdentityTransform;
        if (PyImpedance *c = nullptr; nb::try_cast<PyImpedance *>(controller, c) && c) {
          panda = c->panda, F_T_NE = c->control.config().F_T_NE, NE_T_EE = c->control.config().NE_T_EE;
        } else if (PyMotion *c = nullptr; nb::try_cast<PyMotion *>(controller, c) && c) {
          panda = c->panda, F_T_NE = c->motion.config().F_T_NE, NE_T_EE = c->motion.config().NE_T_EE;
        } else if (PyCartesian *c = nullptr; nb::try_cast<PyCartesian *>(controller, c) && c) {
          panda = c->panda, F_T_NE = c->motion.config().F_T_NE, NE_T_EE = c->motion.config().NE_T_EE;
        } else if (PyTorque *c = nullptr; nb::try_cast<PyTorque *>(controller, c) && c) {
          panda = c->panda;
        } else if (PyJointImpedance *c = nullptr; nb::try_cast<PyJointImpedance *>(controller, c) && c) {
          panda = c->panda;
        } else if (PyController *c = nullptr; nb::try_cast<PyController *>(controller, c) && c) {
          panda = c->panda;
        } else {
          throw nb::type_error("stop_near takes a Controller, Motion, CartesianMotion, "
                               "TorqueControl, JointImpedance or CartesianImpedance");
        }
        auto t = std::make_unique<PyTerminate>();
        t->terminate = std::make_unique<NearStop>(panda->panda, F_T_NE, NE_T_EE,
                                                  bound_of(point, "point"), radius, reason,
                                                  every_step);
        t->handle = {MJF_VERSION, t->terminate.get()};
        t->kind = "stop_near", t->reason = reason;
        return t.release();
      },
      "controller"_a, "point"_a, "radius"_a, nb::kw_only(), "reason"_a = 1,
      "every_step"_a = true, nb::rv_policy::take_ownership,
      "A compiled callback (Terminate) that stops with reason (>= 1) when the controller's end "
      "effector is within radius (m) of point: the origin of O_T_EE, the pose of the control's "
      "ee trace and terminal record, in the robot's base frame, from the measured joints after "
      "the step. Built for the controller's Panda and end effector (its configuration's F_T_NE "
      "and NE_T_EE; the Franka Hand's for Controller, TorqueControl and JointImpedance). "
      "TypeError for another controller type; ValueError for a non-finite point, or a radius "
      "that is negative or not finite.");
}

}  // namespace

NB_MODULE(_core, m) {
  m.doc() = "mj_franka: Franka Panda joint-target control and rollouts in MuJoCo";
  nb::module_::import_("atexit").attr("register")(nb::cpp_function(&close_gil_gate));
  m.attr("STATE_SIZE") = kStateSize;
  // The file of the MuJoCo library this extension calls (docs/cpp.md: one MuJoCo runtime per
  // process); private, for tests/wheel_consumer.
  m.def("_mujoco_library", [] {
    Dl_info info{};
    if (!dladdr(reinterpret_cast<void *>(&mj_step), &info) || !info.dli_fname)
      throw std::runtime_error("dladdr found no library for mj_step");
    return std::string(info.dli_fname);
  });
  m.def(
      "model_id",
      [](nb::object model) { return mj_franka::model_id(address_of<const mjModel>(model, "MjModel")); },
      "model"_a,
      "The compiled model's identity, as a checkpoint records it (Checkpoint.model_id): FNV-1a 64 "
      "over its mj_saveModel bytes. Computed on each call (tens of ms with meshes).");
  // Selection's native core (docs/outcomes.md, "Selection"); RolloutBatch.eligible, rank and
  // select in mj_franka/__init__.py check their arguments and call these. Private.
  using F64 = nb::ndarray<const double, nb::ndim<1>, nb::c_contig, nb::device::cpu>;
  using I64 = nb::ndarray<const std::int64_t, nb::ndim<1>, nb::c_contig, nb::device::cpu>;
  using I32 = nb::ndarray<const std::int32_t, nb::ndim<1>, nb::c_contig, nb::device::cpu>;
  using B1 = nb::ndarray<const bool, nb::ndim<1>, nb::c_contig, nb::device::cpu>;
  m.attr("_ELIGIBLE_BY_DEFAULT") = kEligibleByDefault;
  m.def("_eligible", [](I32 status, unsigned accept) {
    const size_t n = status.shape(0);
    std::vector<RolloutResult> r(n);
    for (size_t i = 0; i < n; ++i) r[i].status = RolloutStatus(status.data()[i]);
    auto out = owned<bool>({n});
    mj_franka::eligible(r, {out.data(), n}, accept);
    return out;
  });
  m.def("_rank", [](F64 scores, I64 ids, B1 ok, bool maximize) {
    const size_t n = scores.shape(0);
    std::vector<int> order(n);
    const int k = mj_franka::rank({scores.data(), n}, {ids.data(), ids.shape(0)},
                                  {ok.data(), ok.shape(0)}, order, maximize);
    auto out = owned<std::int64_t>({size_t(k)});
    std::copy(order.begin(), order.begin() + k, out.data());
    return out;
  });
  m.def("_select", [](F64 scores, I64 ids, B1 ok, bool maximize) {
    const size_t n = scores.shape(0);
    return mj_franka::select({scores.data(), n}, {ids.data(), ids.shape(0)},
                             {ok.data(), ok.shape(0)}, maximize);
  });
  nb::module_ hw = m.def_submodule("hardware");
  bind_hardware(hw);
  bind_motion(m);
  bind_motion_session(hw);
  bind_cartesian(m);
  bind_cartesian_session(hw);
  bind_torque_session(hw);
  bind_torque(m);
  bind_joint_impedance(m);
  bind_impedance(m);
  bind_mpc(m);
  bind_async_mpc(m);
  bind_terminate(m);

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
      .def_static("assembly_m1",
                  [] {
                    deprecated("Config.assembly_m1() is deprecated and removed in 0.7; set "
                               "grasp_force = 120.0 on a Config() instead (docs/api.md)");
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
                    return PandaConfig::assembly_m1();
#pragma GCC diagnostic pop
                  })
      .def_static("panda", &PandaConfig::panda)
      .def_static("fr3", &PandaConfig::fr3)
      .def_rw("robot", &PandaConfig::robot)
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
      .def_rw("reflex_offset", &PandaConfig::reflex_offset)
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
  nb::enum_<RolloutStatus>(m, "RolloutStatus", nb::is_arithmetic(),
                           "A candidate's outcome (docs/rollout.md).")
      .value("COMPLETE", RolloutStatus::kComplete)
      .value("FINISHED", RolloutStatus::kFinished)
      .value("REFLEX", RolloutStatus::kReflex)
      .value("LIMIT", RolloutStatus::kLimit)
      .value("JUDGE", RolloutStatus::kJudge)
      .value("STOP_FORCE", RolloutStatus::kStopForce)
      .value("FAULT", RolloutStatus::kFault)
      .value("JUDGE_STEP", RolloutStatus::kJudgeStep);
  using RC = RolloutCause;
  nb::enum_<RC>(m, "RolloutCause", nb::is_arithmetic(),
                "What ended a candidate, beyond its status: batch.terminal.cause, with "
                "cause_index and cause_value (docs/api.md, \"The terminal record\").")
      .value("NONE", RC::kNone)
      .value("APPLICATION", RC::kApplication)
      .value("REFLEX", RC::kReflex)
      .value("LIMIT_REFERENCE_VELOCITY", RC::kLimitReferenceVelocity)
      .value("LIMIT_REFERENCE_ACCELERATION", RC::kLimitReferenceAcceleration)
      .value("LIMIT_REFERENCE_JERK", RC::kLimitReferenceJerk)
      .value("LIMIT_TORQUE", RC::kLimitTorque)
      .value("LIMIT_TORQUE_RATE", RC::kLimitTorqueRate)
      .value("LIMIT_MEASURED_VELOCITY", RC::kLimitMeasuredVelocity)
      .value("STOP_FORCE", RC::kStopForce)
      .value("FAULT_NON_FINITE", RC::kFaultNonFinite)
      .value("FAULT_INVALID_COMMAND", RC::kFaultInvalidCommand)
      .value("FAULT_TORQUE_RATE", RC::kFaultTorqueRate)
      .value("FAULT_JOINT_POSITION", RC::kFaultJointPosition)
      .value("FAULT_JOINT_VELOCITY", RC::kFaultJointVelocity)
      .value("FAULT_JOINT_ACCELERATION", RC::kFaultJointAcceleration)
      .value("FAULT_JOINT_JERK", RC::kFaultJointJerk)
      .value("FAULT_CARTESIAN_VELOCITY", RC::kFaultCartesianVelocity)
      .value("FAULT_CARTESIAN_ACCELERATION", RC::kFaultCartesianAcceleration)
      .value("FAULT_CARTESIAN_JERK", RC::kFaultCartesianJerk)
      .value("FAULT_ELBOW", RC::kFaultElbow)
      .value("FAULT_ELBOW_SIGN", RC::kFaultElbowSign)
      .value("FAULT_INVERSE_KINEMATICS", RC::kFaultInverseKinematics)
      .value("FAULT_STOP_NOT_AT_REST", RC::kFaultStopNotAtRest)
      .value("FAULT_FINISHED_WHILE_MOVING", RC::kFaultFinishedWhileMoving);
  nb::class_<RolloutBatch>(m, "RolloutBatch",
                           "One batch's outcome, from either kernel (docs/rollout.md).")
      .def_ro("children", &RolloutBatch::children)
      .def_ro("status", &RolloutBatch::status)
      .def_ro("reason", &RolloutBatch::reason)
      .def_ro("periods", &RolloutBatch::periods)
      .def_ro("steps", &RolloutBatch::steps)
      .def_ro("stop_step", &RolloutBatch::stop_step)
      .def_ro("trace", &RolloutBatch::trace)
      .def_ro("valid", &RolloutBatch::valid)
      .def_ro("trace_columns", &RolloutBatch::trace_columns,
              "The trace's column names, in its order (a list), or None with no trace.")
      .def_ro("groups", &RolloutBatch::groups,
              "Each traced group's (offset, width) in a trace row (a dict in the fixed group "
              "order), or None with no trace (docs/outcomes.md).")
      .def_ro("terminal", &RolloutBatch::terminal,
              "Each candidate's terminal record (a RolloutOutcome of n rows), or None with "
              "terminal=False (docs/outcomes.md).")
      .def_ro("start", &RolloutBatch::start,
              "The parent's record (a RolloutOutcome of one), or None with terminal=False.")
      .def_ro("ids", &RolloutBatch::ids,
              "The candidates' ids: n int64, read-only, copied at the call (docs/outcomes.md).")
      .def("__len__", [](const RolloutBatch &b) { return nb::len(b.status); })
      .def("__getitem__", [](const RolloutBatch &b, const std::string &key) {
        deprecated("RolloutBatch['" + key + "'] is 0.4's dict form; use its attributes "
                   "(docs/rollout.md)");
        if (!b.legacy.contains(key.c_str())) throw nb::key_error(key.c_str());
        return nb::object(b.legacy[key.c_str()]);
      })
      .def("__contains__", [](const RolloutBatch &b, const std::string &key) {
        return b.legacy.contains(key.c_str());
      });
  nb::class_<PyOutcome>(m, "RolloutOutcome",
                        "A terminal record as arrays (docs/outcomes.md): batch.terminal has a row "
                        "per candidate, batch.start the parent's one record.")
      .def_ro("time", &PyOutcome::time, "s: the simulated time (n)")
      .def_ro("q", &PyOutcome::q, "rad: the arm's measured joints (n x 7)")
      .def_ro("dq", &PyOutcome::dq, "rad/s: their velocities (n x 7)")
      .def_ro("ee", &PyOutcome::ee,
              "O_T_EE, the kernel's end effector in the base frame O (n x 4 x 4, row-major)")
      .def_ro("load", &PyOutcome::load,
              "the reflex's load at the last physics step, as the trace's (n x 13); zero if none")
      .def_ro("contact", &PyOutcome::contact, "whether a contact involves an arm body (n, bool)")
      .def_ro("app_reason", &PyOutcome::app_reason,
              "a compiled callback's code if it fired at the last physics step: the reason of "
              "a judge or judge_step stop, or the code a robot stop at the same step overrode; "
              "else 0 (n int32)")
      .def_ro("cause", &PyOutcome::cause,
              "what ended it, a RolloutCause value (n int32; RolloutCause.NONE if nothing did)")
      .def_ro("cause_index", &PyOutcome::cause_index,
              "the cause's load channel, joint or axis (n int32; -1 for none; docs/api.md)")
      .def_ro("cause_value", &PyOutcome::cause_value,
              "how far: the cause's checked value (n float64; docs/api.md)")
      .def_ro("message", &PyOutcome::message,
              "a fault's check, as the control's reason (a list of n str; empty otherwise)")
      .def_ro("bodies", &PyOutcome::bodies,
              "the bodies= block (a RolloutBodies), or None without bodies=");
  nb::class_<PyBodies>(m, "RolloutBodies",
                       "The requested bodies at a record's state, in the world frame, after "
                       "the last physics step (docs/outcomes.md).")
      .def_ro("ids", &PyBodies::ids, "the bodies' ids, in the order given (k int32)")
      .def_ro("pos", &PyBodies::pos, "m: the body frame's origin (n x k x 3)")
      .def_ro("quat", &PyBodies::quat, "orientation as a unit quaternion w, x, y, z (n x k x 4)")
      .def_ro("vel", &PyBodies::vel,
              "the origin's linear (m/s) then the angular (rad/s) velocity, in world axes "
              "(n x k x 6)");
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
      .def_prop_ro(
          "panda", [](const PyController &c) -> Panda & { return *c.panda; },
          nb::rv_policy::reference,
          "The Panda this control was built on (read-only; make_pool reads it).")
      .def(
          "pose",
          [](const PyController &c, nb::object data) {
            return pose_of(c.panda->panda, data, kHandF_T_EE);
          },
          "data"_a, kPoseDoc)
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
            gil_release release;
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
            gil_release release;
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
      .def_prop_ro("layout", [](const Checkpoint &c) { return std::string(to_string(c.layout())); })
      .def_prop_ro("control", [](const Checkpoint &c) { return copy_of(c.control()); }, nb::rv_policy::move)
      .def_prop_ro("law", [](const Checkpoint &c) { return copy_of(c.law()); }, nb::rv_policy::move,
                   "The law block, a copy: a stateful torque law's state (docs/outcomes.md, "
                   "\"Stateful native laws\"); empty for every other checkpoint.")
      .def_prop_ro("law_id", &Checkpoint::law_id,
                   "The law block's identity, its law's state_id; 0 without a law block.")
      .def("__eq__", [](const Checkpoint &a, const Checkpoint &b) { return a == b; });

  nb::class_<PyPool>(m, "Pool")
      .def(nb::init<Panda &, int, bool>(), "panda"_a, "workers"_a, "pin"_a = true,
           nb::keep_alive<1, 2>())
      .def_prop_ro("workers", [](const PyPool &p) { return p.pool.workers(); })
      .def_prop_ro("state_size", [](const PyPool &p) { return p.nint; })
      .def_prop_ro("period_s", [](const PyPool &p) { return p.pool.period_s(); })
      .def_prop_ro("steps_per_period", [](const PyPool &p) { return p.pool.steps_per_period(); })
      .def_prop_ro("trace_columns", [](const PyPool &) { return names(Pool::trace_columns()); })
      .def(
          "rollout",
          [](PyPool &p, const Checkpoint &parent, In targets, nb::object periods, bool forward,
             nb::object ticks, nb::object ids, bool terminal, bool children, nb::object trace,
             nb::object bodies, nb::object terminate) {
            const auto turn = one_call(p.calls, "Pool");
            check_shape(targets, {-1, -1, 7}, "targets");
            const size_t B = targets.shape(0), T = targets.shape(1);
            if (!ticks.is_none()) {
              if (!periods.is_none()) throw nb::type_error("give periods, not both periods and ticks");
              deprecated("Pool.rollout(ticks=) is 0.4's form; use periods= (docs/rollout.md)");
              periods = ticks;
            }
            const std::vector<int> per = periods_of(periods, B, static_cast<int>(T), "periods");
            Outputs o = outputs_of(ids, terminal, children, B, terminate);
            std::vector<Checkpoint> kids(o.keep ? B : 0);
            std::vector<RolloutResult> results(B);
            Traced tr = traced_of(p.pool, p.model, trace, bodies, int(B), int(T), terminal);
            {
              gil_release release;
              p.pool.rollout(parent, targets.data(), T * 7, per.data(), static_cast<int>(B), kids,
                             results.data(), forward, o.data(), tr.trace(),
                             size_t(T) * size_t(tr.layout.row), &tr.spec, o.terminate,
                             o.id_span);
              if (o.terminal) o.start = p.pool.parent_outcome(parent, tr.bodies, tr.start_bodies());
            }
            RolloutBatch out;
            if (o.keep) {
              nb::list list;
              for (size_t i = 0; i < B; ++i) list.append(std::move(kids[i]));
              out.children = list;
            }
            o.keep = false;  // the list above holds them
            put(out, kids, static_cast<int>(B), o, tr);
            fill(out, results);
            trace_into(out, results, int(T), tr);
            // 0.4's result form, from the contract's (Pool::rollout_result's inverse): a tick runs
            // all its physics steps unless the reflex stops it, so a run that did not stop had
            // substeps in its last tick.
            auto stop = owned<std::int32_t>({B});
            auto sub = owned<std::int32_t>({B});
            const int substeps = p.pool.steps_per_period();
            for (size_t i = 0; i < B; ++i) {
              const RolloutResult &r = results[i];
              const Stop st = r.status == RolloutStatus::kReflex  ? Stop::kReflex
                              : r.status == RolloutStatus::kJudge ||
                                      r.status == RolloutStatus::kJudgeStep
                                  ? Stop::kTask
                              : r.status == RolloutStatus::kLimit ? Stop::kLimit
                                                                  : Stop::kNone;
              stop.data()[i] = static_cast<std::int32_t>(st);
              sub.data()[i] = st != Stop::kNone ? r.stop_step : r.periods > 0 ? substeps : 0;
            }
            out.legacy["children"] = out.children, out.legacy["stop"] = stop;
            out.legacy["ticks"] = out.periods, out.legacy["steps"] = out.steps;
            out.legacy["stop_substep"] = sub;
            return out;
          },
          "parent"_a, "targets"_a, "periods"_a = nb::none(), "forward"_a = true,
          "ticks"_a = nb::none(), nb::kw_only(), "ids"_a = nb::none(), "terminal"_a = true,
          "children"_a = true, "trace"_a = false, "bodies"_a = nb::none(), "terminate"_a = nb::none(),
          "Branch children from one parent Checkpoint: candidate i runs targets[i] (n x T x 7; "
          "its first periods[i] rows, int32, default T) to the first reflex or limit stop. "
          "Returns a RolloutBatch (docs/rollout.md); children carry the parent's extra. "
          "ValueError, before any worker is touched, for a parent of another model, "
          "configuration or layout, a parent that cannot be branched from, or a malformed or "
          "nonfinite input. Releases the GIL. " MJF_OUTCOMES_DOC)
      .def(
          "rollout",
          [](PyPool &p, In parent_world, In parent_controller, In targets,
             nb::ndarray<const int, nb::c_contig, nb::device::cpu> ticks, bool forward) {
            const auto turn = one_call(p.calls, "Pool");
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
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
            b.results = res.data();  // 0.4's raw form keeps 0.4's results
#pragma GCC diagnostic pop
            b.forward = forward;
            {
              gil_release release;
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
