// A downstream application stop (docs/outcomes.md, "Application termination", #101): a C++
// Terminate built against the installed mj_franka, handed to Python through the versioned capsule
// and used as a kernel's terminate= (tests/test_batch_kernels.py, section "terminate").
//
// ForbiddenContact stops a candidate with one of three reason codes, which the application, not
// mj_franka, interprets:
//   1 success    a body's post-integration position (StepView::body) is inside a goal box;
//   2 rejected   a contact between the two forbidden geom sets, in the step's contact list (the
//                contacts detected at the step's start), even inside one of Pool's ticks;
//   3 budget     the candidate has run more physics steps than its id's budget (per-candidate
//                state, reset in begin(id); ids without a budget have none).
// The checks run in that order: a step that both reaches the goal and touches is a rejection.
//
// The Python module is plain CPython, with no binding library:
//
//   import terminate_example
//   t = terminate_example.forbidden_contact(model, goal_body, goal_lower, goal_upper,
//                                           forbidden_a, forbidden_b, budgets={id: steps})
//   batch = pool.rollout(parent, targets, terminate=t)
//
// t is the "mj_franka.terminate.v1" capsule; it owns its callback. clones=k (a test's knob) lets
// clone() succeed k times and then throw std::runtime_error, as a callback whose copy runs out of
// memory would: the kernel must stay as it was. Build it with this directory's
// CMakeLists.txt (Python's development headers needed), and import it from the build directory.
#include <Python.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "mj_franka/build_config.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/terminate.hpp"

namespace {

using mj_franka::StepView;
using mj_franka::Terminate;

class ForbiddenContact final : public Terminate {
 public:
  enum : int { kSuccess = 1, kRejected = 2, kBudget = 3 };

  ForbiddenContact(const mjModel *m, int goal_body, std::array<double, 3> lower,
                   std::array<double, 3> upper, const std::vector<int> &a,
                   const std::vector<int> &b, std::vector<std::pair<std::int64_t, long long>> budgets)
      : side_(size_t(m->ngeom), 0), goal_(goal_body), lower_(lower), upper_(upper),
        budgets_(std::move(budgets)), model_id_(mj_franka::model_id(m)) {
    for (int g : a) side_[size_t(g)] |= 1;
    for (int g : b) side_[size_t(g)] |= 2;
    std::sort(budgets_.begin(), budgets_.end());
  }

  // On the calling thread, once per worker per batch: this is the only place that allocates.
  std::unique_ptr<Terminate> clone() const override {
    if (clones_ == 0) throw std::runtime_error("ForbiddenContact: clone() failed (clones=)");
    if (clones_ > 0) --clones_;
    return std::make_unique<ForbiddenContact>(*this);
  }
  void limit_clones(long long k) { clones_ = k; }

  // Before each candidate: its own budget, looked up without allocating, and a fresh count.
  void begin(std::int64_t id) noexcept override {
    steps_ = 0;
    budget_ = -1;
    const auto it = std::lower_bound(budgets_.begin(), budgets_.end(),
                                     std::pair<std::int64_t, long long>(id, -1));
    if (it != budgets_.end() && it->first == id) budget_ = it->second;
  }

  int check(const StepView &v) noexcept override {
    ++steps_;
    const mjData *d = v.data;
    for (int c = 0; c < d->ncon; ++c) {
      const int g1 = side_[size_t(d->contact[c].geom[0])], g2 = side_[size_t(d->contact[c].geom[1])];
      if (((g1 & 1) && (g2 & 2)) || ((g1 & 2) && (g2 & 1))) return kRejected;
    }
    const mj_franka::BodyPose p = v.body(goal_);
    bool inside = true;
    for (int i = 0; i < 3; ++i)
      inside = inside && p.pos[size_t(i)] >= lower_[size_t(i)] && p.pos[size_t(i)] <= upper_[size_t(i)];
    if (inside) return kSuccess;
    if (budget_ >= 0 && steps_ >= budget_) return kBudget;
    return 0;
  }

  std::uint64_t model_id() const noexcept override { return model_id_; }

 private:
  std::vector<unsigned char> side_;  // per geom: bit 0 in a, bit 1 in b
  int goal_;
  std::array<double, 3> lower_, upper_;
  std::vector<std::pair<std::int64_t, long long>> budgets_;  // sorted by id
  std::uint64_t model_id_;
  long long steps_ = 0, budget_ = -1;  // the candidate's
  mutable long long clones_ = -1;      // clones left before clone() throws; -1: no limit
};

// The capsule owns its handle and its callback.
struct Owned {
  mj_franka::TerminateHandle handle;
  std::unique_ptr<ForbiddenContact> terminate;
};

void release(PyObject *capsule) {
  delete static_cast<Owned *>(PyCapsule_GetPointer(capsule, mj_franka::kTerminateCapsule));
}

bool ints(PyObject *seq, int below, std::vector<int> &out, const char *what) {
  PyObject *fast = PySequence_Fast(seq, what);
  if (!fast) return false;
  for (Py_ssize_t i = 0; i < PySequence_Fast_GET_SIZE(fast); ++i) {
    const long v = PyLong_AsLong(PySequence_Fast_GET_ITEM(fast, i));
    if (v == -1 && PyErr_Occurred()) return Py_DECREF(fast), false;
    if (v < 0 || v >= below) {
      PyErr_Format(PyExc_ValueError, "%s: %ld is out of range", what, v);
      return Py_DECREF(fast), false;
    }
    out.push_back(int(v));
  }
  Py_DECREF(fast);
  return true;
}

bool point(PyObject *seq, std::array<double, 3> &out, const char *what) {
  PyObject *fast = PySequence_Fast(seq, what);
  if (!fast) return false;
  if (PySequence_Fast_GET_SIZE(fast) != 3) {
    PyErr_Format(PyExc_ValueError, "%s must have 3 values", what);
    return Py_DECREF(fast), false;
  }
  for (Py_ssize_t i = 0; i < 3; ++i) out[size_t(i)] = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(fast, i));
  Py_DECREF(fast);
  return !PyErr_Occurred();
}

PyObject *forbidden_contact(PyObject *, PyObject *args, PyObject *kwargs) {
  static const char *names[] = {"model", "goal_body", "goal_lower", "goal_upper",
                                "forbidden_a", "forbidden_b", "budgets", "clones", nullptr};
  PyObject *model, *lower_obj, *upper_obj, *a_obj, *b_obj, *budget_obj = nullptr;
  int goal;
  long long clones = -1;
  if (!PyArg_ParseTupleAndKeywords(args, kwargs, "OiOOOO|OL", const_cast<char **>(names), &model,
                                   &goal, &lower_obj, &upper_obj, &a_obj, &b_obj, &budget_obj,
                                   &clones))
    return nullptr;
  PyObject *address = PyObject_GetAttrString(model, "_address");  // mujoco.MjModel's pointer
  if (!address) return nullptr;
  const auto *m = static_cast<const mjModel *>(PyLong_AsVoidPtr(address));
  Py_DECREF(address);
  if (!m) return nullptr;
  if (goal < 0 || goal >= m->nbody) return PyErr_Format(PyExc_ValueError, "no body %d", goal);
  std::array<double, 3> lower, upper;
  std::vector<int> a, b;
  if (!point(lower_obj, lower, "goal_lower") || !point(upper_obj, upper, "goal_upper") ||
      !ints(a_obj, m->ngeom, a, "forbidden_a") || !ints(b_obj, m->ngeom, b, "forbidden_b"))
    return nullptr;
  std::vector<std::pair<std::int64_t, long long>> budgets;
  if (budget_obj && budget_obj != Py_None) {
    if (!PyDict_Check(budget_obj)) return PyErr_Format(PyExc_TypeError, "budgets must be a dict");
    PyObject *key, *value;
    Py_ssize_t pos = 0;
    while (PyDict_Next(budget_obj, &pos, &key, &value)) {
      const long long id = PyLong_AsLongLong(key), steps = PyLong_AsLongLong(value);
      if (PyErr_Occurred()) return nullptr;
      budgets.emplace_back(id, steps);
    }
  }
  auto owned = std::make_unique<Owned>();
  owned->terminate = std::make_unique<ForbiddenContact>(m, goal, lower, upper, a, b, budgets);
  owned->terminate->limit_clones(clones);
  owned->handle = {MJF_VERSION, owned->terminate.get()};
  PyObject *capsule = PyCapsule_New(owned.get(), mj_franka::kTerminateCapsule, release);
  if (capsule) owned.release();
  return capsule;
}

PyMethodDef methods[] = {
    {"forbidden_contact", reinterpret_cast<PyCFunction>(reinterpret_cast<void (*)()>(forbidden_contact)),
     METH_VARARGS | METH_KEYWORDS,
     "forbidden_contact(model, goal_body, goal_lower, goal_upper, forbidden_a, forbidden_b, "
     "budgets=None, clones=-1): the mj_franka.terminate.v1 capsule of a ForbiddenContact "
     "callback (codes: 1 success, 2 rejected, 3 budget); clones=k: clone() throws after k."},
    {nullptr, nullptr, 0, nullptr}};

PyModuleDef module = {PyModuleDef_HEAD_INIT, "terminate_example",
                      "A downstream mj_franka Terminate (examples/downstream/terminate.cpp).", -1,
                      methods};

}  // namespace

PyMODINIT_FUNC PyInit_terminate_example() { return PyModule_Create(&module); }
