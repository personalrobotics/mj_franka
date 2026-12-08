// The pre-extraction baseline: mj_assembly's Panda controller, unchanged, behind the operations
// that M1 freezes (issue #1) and later times against the extracted core.
//
// assembly::Scene (planner/arm.hpp at the commit in reference/pin.json) is included verbatim:
// its tick, external-load estimate, per-tick judgement, IK edge and node state. This file only
// drives it. The candidate loop is planner/assembly_env.h's Succ: each worker restores the parent
// into its own thread_local Scene (one mjData per worker over the shared model) and runs one edge.
//
//   baseline rollout  <scene_dir> <out_dir>   the committed plan from the start, then the hold
//   baseline reference <scene_dir> <out_dir>  the corpus (parents x actions) and reference traces
//   baseline bench <scene_dir> <ref_dir> <case> <workers> <reps> <warmup>
//
// Two edges are defined over the same parent and per-tick joint targets:
//   IK edge     Scene::edge: seeded SSIK per moving tick, then tick and judge (the planner's).
//   target edge set_state(parent); per tick: tick(q_k), judge(); get_state(child). This is the
//               joint-target operation mj_franka takes over; the targets are the IK edge's own.
// Their children agree except for the commanded TCP pose (12 scalars), which only the IK edge's
// command generator writes; the corpus checks this for every edge.
#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <filesystem>
#include <functional>

#include "arm.hpp"
#ifdef _OPENMP
#include <omp.h>
#endif

using assembly::Scene;

namespace {

// ---- .npy files (little-endian, C order) ------------------------------------------------------
template <class T> const char *descr();
template <> const char *descr<double>() { return "<f8"; }
template <> const char *descr<float>() { return "<f4"; }
template <> const char *descr<std::int32_t>() { return "<i4"; }

template <class T>
void write_npy(const std::string &path, const T *data, const std::vector<size_t> &shape) {
  std::string dims;
  size_t count = 1;
  for (size_t i = 0; i < shape.size(); ++i) {
    dims += std::to_string(shape[i]) + (shape.size() == 1 ? "," : i + 1 < shape.size() ? ", " : "");
    count *= shape[i];
  }
  std::string h = std::string("{'descr': '") + descr<T>() + "', 'fortran_order': False, 'shape': (" +
                  dims + "), }";
  while ((10 + h.size() + 1) % 64) h += ' ';
  h += '\n';
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("cannot write " + path);
  const std::uint16_t n = static_cast<std::uint16_t>(h.size());
  f.write("\x93NUMPY\x01\x00", 8);
  f.write(reinterpret_cast<const char *>(&n), 2);
  f.write(h.data(), h.size());
  f.write(reinterpret_cast<const char *>(data), count * sizeof(T));
  if (!f) throw std::runtime_error("cannot write " + path);
}

// Reads a C-order <f8 array written by write_npy; returns its shape.
std::vector<size_t> read_npy(const std::string &path, std::vector<double> &out) {
  std::ifstream f(path, std::ios::binary);
  char magic[8];
  std::uint16_t n = 0;
  f.read(magic, 8);
  f.read(reinterpret_cast<char *>(&n), 2);
  std::string h(n, '\0');
  f.read(h.data(), n);
  if (!f || std::memcmp(magic, "\x93NUMPY\x01\x00", 8) != 0 ||
      h.find("'descr': '<f8'") == std::string::npos ||
      h.find("'fortran_order': False") == std::string::npos)
    throw std::runtime_error("not a C-order float64 .npy: " + path);
  std::vector<size_t> shape;
  const size_t a = h.find('(') + 1, b = h.find(')');
  std::istringstream dims(h.substr(a, b - a));
  std::string tok;
  size_t count = 1;
  while (std::getline(dims, tok, ','))
    if (tok.find_first_not_of(' ') != std::string::npos) {
      shape.push_back(std::stoul(tok));
      count *= shape.back();
    }
  out.resize(count);
  f.read(reinterpret_cast<char *>(out.data()), count * sizeof(double));
  if (!f) throw std::runtime_error("truncated " + path);
  return shape;
}

// ---- inputs -----------------------------------------------------------------------------------
struct Reference {
  std::vector<std::array<double, 6>> deltas;
  std::vector<int> plan;
  int ticks = 0;
  double lo[3], hi[3], max_rotation, radius, contact_force;
};

Reference read_reference(const std::string &dir) {
  std::string unused1, unused2;
  const auto k = assembly::read_lines(dir + "/reference.txt", unused1, unused2);
  Reference r;
  const auto &d = k.at("action_deltas");
  for (size_t i = 0; i + 6 <= d.size(); i += 6)
    r.deltas.push_back({d[i], d[i + 1], d[i + 2], d[i + 3], d[i + 4], d[i + 5]});
  for (double a : k.at("plan_actions")) r.plan.push_back(static_cast<int>(a));
  r.ticks = static_cast<int>(k.at("action_ticks")[0]);
  for (int i = 0; i < 3; ++i) r.lo[i] = k.at("command_lo")[i], r.hi[i] = k.at("command_hi")[i];
  r.max_rotation = k.at("max_rotation")[0];
  r.radius = k.at("rotation_radius")[0];
  r.contact_force = k.at("contact_force")[0];
  return r;
}

std::string scene_file(const std::string &dir) { return dir + "/assembly.scene"; }

// Each worker's own Scene on the shared model (assembly::scene()).
Scene &worker(const std::string &path) {
  thread_local std::unique_ptr<Scene> s;
  if (!s || s->path() != path) s = std::make_unique<Scene>(path);
  return *s;
}

const char *kVerdictNames[] = {"ok",         "no_ik",          "reflex", "penetration",
                               "force",      "robot_fixture",  "grasp_lost", "limit",
                               "bounds",     "unfinished"};

long long steps_between(const Scene &s, double t0, double t1) {
  return std::llround((t1 - t0) / s.model()->opt.timestep);
}

// ---- the two edges ----------------------------------------------------------------------------
struct IkEdge {
  int verdict = 0, ticks = 0;
  long long steps = 0;
  std::vector<double> q, child;
};

IkEdge ik_edge(Scene &s, const double *parent, const Reference &r, int action) {
  s.set_state(parent);
  const double t0 = s.data()->time;
  assembly::Record rec;
  std::vector<float> poses(r.ticks * assembly::kPose);
  IkEdge e;
  e.verdict = s.edge(r.deltas[action].data(), r.lo, r.hi, r.max_rotation, r.radius, r.ticks,
                     poses.data(), &rec);
  e.q = rec.q;
  e.ticks = static_cast<int>(rec.q.size() / 7);
  e.steps = steps_between(s, t0, s.data()->time);
  e.child.resize(s.state_size());
  s.get_state(e.child.data());
  return e;
}

// The target edge: the operation the extracted core must reproduce and is timed against.
int target_edge(Scene &s, const double *parent, const double *q, int n, double *child,
                int *ticks_run) {
  s.set_state(parent);
  int v = assembly::kOk, k = 0;
  while (k < n) {
    s.tick(q + 7 * k);
    v = s.judge();
    ++k;
    if (v != assembly::kOk) break;
  }
  s.get_state(child);
  if (ticks_run) *ticks_run = k;
  return v;
}

// The physics floor of a target edge: the same restore, targets, grasp command and per-step
// Coriolis write, for exactly the physics steps the edge executed, with no external-load
// estimate, no closing mj_forward and no judgement. Its integration state ends equal to the
// edge child's (bench mode checks this), so it is the same physics minus the controller's checks.
struct FloorConstants {
  std::vector<int> acts, dadr, fingers;
  int substeps = 0;
  double grasp_force = 0;
};
FloorConstants floor_constants(const std::string &scene_dir) {
  std::string u1, u2;
  const auto k = assembly::read_lines(scene_file(scene_dir), u1, u2);
  FloorConstants f;
  for (double v : k.at("actuators")) f.acts.push_back(static_cast<int>(v));
  for (double v : k.at("dadr")) f.dadr.push_back(static_cast<int>(v));
  for (double v : k.at("fingers")) f.fingers.push_back(static_cast<int>(v));
  f.substeps = static_cast<int>(k.at("substeps")[0]);
  f.grasp_force = k.at("grasp_force")[0];
  return f;
}
void floor_edge(Scene &s, const FloorConstants &f, const double *parent, const double *q,
                long long steps, double *integration) {
  s.set_state(parent);
  const mjModel *m = s.model();
  mjData *d = s.data();
  long long done = 0;
  for (int k = 0; done < steps; ++k) {
    for (int j = 0; j < 7; ++j) d->ctrl[f.acts[j]] = q[7 * k + j];
    d->ctrl[f.fingers[0]] = -f.grasp_force;
    d->ctrl[f.fingers[1]] = -f.grasp_force;
    for (int sub = 0; sub < f.substeps && done < steps; ++sub, ++done) {
      mj_step1(m, d);
      for (int j = 0; j < 7; ++j)
        d->qfrc_applied[f.dadr[j]] = d->qfrc_bias[f.dadr[j]] - d->qfrc_gravcomp[f.dadr[j]];
      mj_step2(m, d);
    }
  }
  mj_getState(m, d, integration, mjSTATE_INTEGRATION);
}

// One tick of the target edge, instrumented. tick(q, true) is tick(q, false) then mj_forward;
// external() between them only reads, and returns the load of the tick's last physics step, as
// the reflex saw it.
struct TickRow {
  double time, load[13], contacts[4], peg[5];
  int verdict, substeps;
};
TickRow traced_tick(Scene &s, const double *q) {
  TickRow row;
  row.time = s.data()->time;
  s.tick(q, false);
  std::array<double, 13> load;
  s.external(load);
  mj_forward(s.model(), s.data());
  row.verdict = s.judge();
  row.substeps = static_cast<int>(steps_between(s, row.time, s.data()->time));
  std::copy(load.begin(), load.end(), row.load);
  const auto c = s.contacts();
  row.contacts[0] = c.peg_hole, row.contacts[1] = c.fixture_force;
  row.contacts[2] = c.penetration, row.contacts[3] = c.robot_fixture ? 1.0 : 0.0;
  double base[3], tilt;
  s.peg_in_hole(base, tilt);
  row.peg[0] = base[0], row.peg[1] = base[1], row.peg[2] = base[2], row.peg[3] = tilt;
  row.peg[4] = s.slip();
  return row;
}

bool in_contact(const TickRow &row, double threshold) {
  return row.contacts[0] > threshold || row.contacts[1] > threshold;
}

// ---- rollout: the committed plan, for the bitwise check against plans/rim_igha.npz -------------
int rollout(const std::string &scene_dir, const std::string &out) {
  const Reference r = read_reference(scene_dir);
  Scene &s = worker(scene_file(scene_dir));
  s.reset();
  assembly::Record rec;
  std::vector<float> poses(r.ticks * assembly::kPose);
  for (size_t i = 0; i < r.plan.size(); ++i) {
    const int v = s.edge(r.deltas[r.plan[i]].data(), r.lo, r.hi, r.max_rotation, r.radius,
                         r.ticks, poses.data(), &rec);
    if (v != assembly::kOk) {
      std::fprintf(stderr, "plan action %zu rejected: %s\n", i, kVerdictNames[v]);
      return 1;
    }
  }
  const bool held = s.hold(s.hold_ticks(), &rec);
  const size_t T = rec.q.size() / 7, nq = s.model()->nq, nv = s.model()->nv;
  write_npy(out + "/plan_q.npy", rec.q.data(), {T, 7});
  write_npy(out + "/plan_qpos.npy", rec.qpos.data(), {T, nq});
  write_npy(out + "/plan_qvel.npy", rec.qvel.data(), {T, nv});
  write_npy(out + "/plan_peg.npy", rec.peg.data(), {T, 4});
  std::printf("{\"ticks\": %zu, \"hold_success\": %s}\n", T, held ? "true" : "false");
  return 0;
}

// ---- reference: corpus and traces -------------------------------------------------------------
struct Trace {
  std::string name;
  int parent, action;
};

void write_trace(Scene &s, const std::string &dir, const std::vector<double> &parent,
                 const std::vector<double> &q, int n, const std::vector<double> &expect_child) {
  std::filesystem::create_directories(dir);
  const size_t S = s.state_size();
  std::vector<double> time, load, contacts, peg, states(parent);
  std::vector<std::int32_t> verdict, substeps;
  s.set_state(parent.data());
  std::vector<double> st(S);
  for (int k = 0; k < n; ++k) {
    const TickRow row = traced_tick(s, q.data() + 7 * k);
    time.push_back(row.time);
    load.insert(load.end(), row.load, row.load + 13);
    contacts.insert(contacts.end(), row.contacts, row.contacts + 4);
    peg.insert(peg.end(), row.peg, row.peg + 5);
    verdict.push_back(row.verdict);
    substeps.push_back(row.substeps);
    s.get_state(st.data());
    states.insert(states.end(), st.begin(), st.end());
    if (row.verdict != assembly::kOk) break;
  }
  if (std::memcmp(st.data(), expect_child.data(), S * sizeof(double)) != 0)
    throw std::runtime_error("an instrumented trace differs from its target edge: " + dir);
  const size_t T = verdict.size();
  write_npy(dir + "/tick_start_time.npy", time.data(), {T});
  write_npy(dir + "/q.npy", q.data(), {T, 7});
  // Row 0 is the parent; row k the node after tick k (integration state, then the 48 controller
  // scalars of docs/contract.md).
  write_npy(dir + "/state.npy", states.data(), {T + 1, S});
  write_npy(dir + "/external_load.npy", load.data(), {T, 13});
  write_npy(dir + "/contacts.npy", contacts.data(), {T, 4});
  write_npy(dir + "/peg.npy", peg.data(), {T, 5});
  write_npy(dir + "/verdict.npy", verdict.data(), {T});
  write_npy(dir + "/substeps.npy", substeps.data(), {T});
}

int reference(const std::string &scene_dir, const std::string &out) {
  const Reference r = read_reference(scene_dir);
  Scene &s = worker(scene_file(scene_dir));
  const size_t S = s.state_size();
  const int nint = static_cast<int>(S) - 48;
  const int A = static_cast<int>(r.deltas.size());
  std::filesystem::create_directories(out);

  // Parents: the start, the committed plan's nodes, and two children of the start. Every one is
  // a node the planner reaches.
  std::vector<std::string> names;
  std::vector<std::vector<double>> parents;
  std::vector<double> p(S);
  s.reset();
  s.get_state(p.data());
  names.push_back("start");
  parents.push_back(p);
  for (size_t i = 0; i < r.plan.size(); ++i) {
    const IkEdge e = ik_edge(s, parents.back().data(), r, r.plan[i]);
    if (e.verdict != assembly::kOk) throw std::runtime_error("a plan edge was rejected");
    names.push_back("plan" + std::to_string(i + 1));
    parents.push_back(e.child);
  }
  // Two accepted children of the start: +z lifts the peg clear (free motion); -z presses it
  // onto the rim, where further presses meet the reflex (early termination).
  for (const auto &[action, name] : {std::pair{11, "start-z"}, std::pair{10, "start+z"}}) {
    const IkEdge e = ik_edge(s, parents[0].data(), r, action);
    if (e.verdict != assembly::kOk)
      throw std::runtime_error(std::string("the start's edge to ") + name + " was rejected");
    names.push_back(name);
    parents.push_back(e.child);
  }
  const int P = static_cast<int>(parents.size());

  // Edges: every parent x every action.
  std::vector<double> targets(static_cast<size_t>(P) * A * r.ticks * 7, NAN), children(P * A * S);
  std::ostringstream edges;
  std::vector<std::string> strata(P * A);
  std::vector<int> verdicts(P * A);
  int mismatches = 0;
  for (int pi = 0; pi < P; ++pi)
    for (int a = 0; a < A; ++a) {
      const int idx = pi * A + a;
      const IkEdge e = ik_edge(s, parents[pi].data(), r, a);
      std::copy(e.q.begin(), e.q.end(), targets.begin() + static_cast<size_t>(idx) * r.ticks * 7);
      std::copy(e.child.begin(), e.child.end(), children.begin() + static_cast<size_t>(idx) * S);
      // The target edge on the same targets, instrumented for the contact classification.
      s.set_state(parents[pi].data());
      int contact = 0, tv = assembly::kOk, tt = 0;
      for (; tt < e.ticks && tv == assembly::kOk; ++tt) {
        const TickRow row = traced_tick(s, e.q.data() + 7 * tt);
        tv = row.verdict;
        contact += in_contact(row, r.contact_force);
      }
      std::vector<double> tc(S);
      s.get_state(tc.data());
      // Equal to the IK edge's child except the commanded TCP pose (controller scalars 7..18).
      bool same = std::memcmp(tc.data(), e.child.data(), (nint + 7) * sizeof(double)) == 0 &&
                  std::memcmp(tc.data() + nint + 19, e.child.data() + nint + 19,
                              (S - nint - 19) * sizeof(double)) == 0;
      // A judged verdict is the target edge's too; no_ik, bounds and unfinished are the command
      // generator's and leave the ticks run so far accepted.
      const bool generator = e.verdict == assembly::kNoIk || e.verdict == assembly::kBounds ||
                             e.verdict == assembly::kUnfinished;
      same = same && tv == (generator ? assembly::kOk : e.verdict);
      mismatches += !same;
      std::string stratum;
      if (e.ticks == 0)
        stratum = "rejected_before_motion";
      else if (e.verdict != assembly::kOk && e.verdict != assembly::kUnfinished)
        stratum = "early_termination";
      else if (e.verdict == assembly::kUnfinished)
        stratum = "unfinished";
      else
        stratum = contact == 0 ? "free" : contact == e.ticks ? "contact" : "mixed";
      strata[idx] = stratum;
      verdicts[idx] = e.verdict;
      edges << (idx ? ",\n" : "") << "    {\"parent\": \"" << names[pi] << "\", \"action\": " << a
            << ", \"verdict\": \"" << kVerdictNames[e.verdict] << "\", \"ticks\": " << e.ticks
            << ", \"physics_steps\": " << e.steps << ", \"contact_ticks\": " << contact
            << ", \"stratum\": \"" << stratum << "\", \"target_edge_equal\": "
            << (same ? "true" : "false") << "}";
    }

  // Reference traces and timed cases, chosen by fixed rules over the corpus.
  auto find = [&](const std::function<bool(int)> &pred) {
    for (int i = 0; i < P * A; ++i)
      if (pred(i)) return i;
    return -1;
  };
  // The free parent is start+z (the last); the contact parent is the one with the most children
  // in sustained contact (the first such on a tie).
  const int free_parent = P - 1;
  int contact_parent = 0, most = -1;
  for (int pi = 0; pi < P; ++pi) {
    int n = 0;
    for (int a = 0; a < A; ++a) n += strata[pi * A + a] == "contact";
    if (n > most) most = n, contact_parent = pi;
  }
  const int free_edge = find([&](int i) { return i / A == free_parent && strata[i] == "free"; });
  const int contact_edge =
      find([&](int i) { return i / A == contact_parent && strata[i] == "contact"; });
  const int reflex_edge = find([&](int i) { return verdicts[i] == assembly::kReflex; });
  const int limit_edge = find([&](int i) { return verdicts[i] == assembly::kLimit; });
  std::vector<Trace> traces;
  if (free_edge >= 0) traces.push_back({"free", free_edge / A, free_edge % A});
  // Distinct children of the rim-contact parent.
  for (const auto &[a, name] : {std::pair{8, "rim_child_+y"}, std::pair{5, "rim_child_-z_fine"},
                                std::pair{12, "rim_child_+rx"}})
    traces.push_back({name, contact_parent, a});
  if (reflex_edge >= 0) traces.push_back({"reflex", reflex_edge / A, reflex_edge % A});
  if (limit_edge >= 0) traces.push_back({"limit", limit_edge / A, limit_edge % A});
  for (const Trace &t : traces) {
    const int idx = t.parent * A + t.action;
    const std::vector<double> q(targets.begin() + static_cast<size_t>(idx) * r.ticks * 7,
                                targets.begin() + static_cast<size_t>(idx + 1) * r.ticks * 7);
    std::vector<double> child(S);
    int run = 0;
    target_edge(s, parents[t.parent].data(), q.data(), r.ticks, child.data(), &run);
    write_trace(s, out + "/traces/" + t.name, parents[t.parent], q, run, child);
  }

  std::vector<double> flat;
  for (const auto &v : parents) flat.insert(flat.end(), v.begin(), v.end());
  write_npy(out + "/parents.npy", flat.data(), {size_t(P), S});
  write_npy(out + "/targets.npy", targets.data(), {size_t(P), size_t(A), size_t(r.ticks), 7});
  write_npy(out + "/children.npy", children.data(), {size_t(P), size_t(A), S});

  std::ofstream j(out + "/corpus.json");
  j << "{\n  \"state_size\": " << S << ",\n  \"integration_state_size\": " << nint
    << ",\n  \"action_ticks\": " << r.ticks << ",\n  \"parents\": [";
  for (int i = 0; i < P; ++i) j << (i ? ", " : "") << '"' << names[i] << '"';
  j << "],\n  \"traces\": {";
  for (size_t i = 0; i < traces.size(); ++i)
    j << (i ? ", " : "") << '"' << traces[i].name << "\": [\"" << names[traces[i].parent] << "\", "
      << traces[i].action << "]";
  j << "},\n  \"bench\": {\"free_parent\": " << free_parent << ", \"contact_parent\": "
    << contact_parent << ", \"free_edge\": " << free_edge << ", \"contact_edge\": " << contact_edge
    << "},\n  \"target_edge_mismatches\": " << mismatches << ",\n  \"edges\": [\n"
    << edges.str() << "\n  ]\n}\n";
  // The timed cases, for bench mode (read with assembly::read_lines).
  std::ofstream b(out + "/bench_cases.txt");
  b << "free_parent " << free_parent << "\ncontact_parent " << contact_parent << "\nfree_edge "
    << free_edge << "\ncontact_edge " << contact_edge << "\n";
  std::printf("{\"parents\": %d, \"edges\": %d, \"target_edge_mismatches\": %d}\n", P, P * A,
              mismatches);
  return mismatches ? 1 : 0;
}

// ---- bench ------------------------------------------------------------------------------------
// One process: cold initialization, warmup, then reps timed repetitions of the case. A rep is the
// complete planner-facing operation: restore the parent into each worker, run the edge, and
// materialize the child state and verdict into preallocated result buffers.
int bench(const std::string &scene_dir, const std::string &ref, const std::string &kase,
          int workers, int reps, int warmup) {
  using clock = std::chrono::steady_clock;
  const auto c0 = clock::now();
  Scene &main_scene = worker(scene_file(scene_dir));
  const double cold = std::chrono::duration<double>(clock::now() - c0).count();
  const Reference r = read_reference(scene_dir);
  std::string u1, u2;
  const auto cases = assembly::read_lines(ref + "/bench_cases.txt", u1, u2);
  std::vector<double> parents, targets;
  const auto ps = read_npy(ref + "/parents.npy", parents);
  const auto ts = read_npy(ref + "/targets.npy", targets);
  const size_t S = ps[1], A = ts[1], T = ts[2];
  if (S != static_cast<size_t>(main_scene.state_size()))
    throw std::runtime_error("corpus state size does not match the scene");

  const bool ik = kase.rfind("ik-", 0) == 0, fl = kase.rfind("floor-", 0) == 0;
  const std::string base = ik ? kase.substr(3) : fl ? kase.substr(6) : kase;
  int parent;
  std::vector<int> actions;
  if (base == "edge-free" || base == "edge-contact") {
    const int e = static_cast<int>(cases.at(base == "edge-free" ? "free_edge" : "contact_edge")[0]);
    if (e < 0) throw std::runtime_error("no edge of that stratum in the corpus");
    parent = e / static_cast<int>(A);
    actions = {e % static_cast<int>(A)};
  } else if (base == "batch-free" || base == "batch-contact") {
    parent = static_cast<int>(cases.at(base == "batch-free" ? "free_parent" : "contact_parent")[0]);
    for (size_t a = 0; a < A; ++a) actions.push_back(static_cast<int>(a));
  } else {
    throw std::runtime_error("unknown case " + kase);
  }
#ifndef _OPENMP
  if (workers != 1) throw std::runtime_error("built without OpenMP: workers must be 1");
#endif
  const int n = static_cast<int>(actions.size());
  const std::string path = scene_file(scene_dir);
  const double *pp = parents.data() + parent * S;
  std::vector<std::vector<double>> child(n, std::vector<double>(S));
  std::vector<int> verdict(n), ticks(n);
  std::vector<std::string> errors(n);
  auto targets_of = [&](int i, int *len) {
    const double *q = targets.data() + (parent * A + actions[i]) * T * 7;
    *len = 0;
    while (*len < static_cast<int>(T) && !std::isnan(q[7 * *len])) ++*len;
    return q;
  };
  // The floor runs each edge's executed physics steps; the target edge supplies them and the
  // integration state the floor must reach.
  const FloorConstants fc = fl ? floor_constants(scene_dir) : FloorConstants{};
  const size_t nint = S - 48;
  std::vector<long long> steps(n);
  std::vector<std::vector<double>> expect(n);
  if (fl)
    for (int i = 0; i < n; ++i) {
      int len = 0;
      const double *q = targets_of(i, &len);
      main_scene.set_state(pp);
      const double t0 = main_scene.data()->time;
      verdict[i] = target_edge(main_scene, pp, q, len, child[i].data(), &ticks[i]);
      steps[i] = steps_between(main_scene, t0, main_scene.data()->time);
      expect[i].assign(child[i].begin(), child[i].begin() + nint);
    }

  auto run_once = [&]() {
#pragma omp parallel for schedule(dynamic) num_threads(workers)
    for (int i = 0; i < n; ++i) {
      try {
        Scene &s = worker(path);
        if (ik) {
          s.set_state(pp);
          std::vector<float> poses(r.ticks * assembly::kPose);
          verdict[i] = s.edge(r.deltas[actions[i]].data(), r.lo, r.hi, r.max_rotation, r.radius,
                              r.ticks, poses.data());
          s.get_state(child[i].data());
        } else if (fl) {
          int len = 0;
          floor_edge(s, fc, pp, targets_of(i, &len), steps[i], child[i].data());
        } else {
          int len = 0;
          const double *q = targets_of(i, &len);
          verdict[i] = target_edge(s, pp, q, len, child[i].data(), &ticks[i]);
        }
      } catch (const std::exception &e) {
        errors[i] = e.what();
      }
    }
    for (const auto &e : errors)
      if (!e.empty()) throw std::runtime_error(e);
  };
  for (int w = 0; w < warmup; ++w) run_once();
  std::vector<double> seconds(reps);
  for (int k = 0; k < reps; ++k) {
    const auto t0 = clock::now();
    run_once();
    seconds[k] = std::chrono::duration<double>(clock::now() - t0).count();
  }
  if (fl)
    for (int i = 0; i < n; ++i)
      if (std::memcmp(child[i].data(), expect[i].data(), nint * sizeof(double)) != 0)
        throw std::runtime_error("the floor's integration state differs from its edge's");
  // A digest of the outputs, so that two implementations can be shown to agree.
  std::uint64_t h = 1469598103934665603ull;
  auto mix = [&h](const void *p, size_t len) {
    const auto *b = static_cast<const unsigned char *>(p);
    for (size_t i = 0; i < len; ++i) h = (h ^ b[i]) * 1099511628211ull;
  };
  for (int i = 0; i < n; ++i) {
    mix(&verdict[i], sizeof(int));
    mix(child[i].data(), (fl ? nint : S) * sizeof(double));
  }
  std::printf("{\"case\": \"%s\", \"workers\": %d, \"edges\": %d, \"cold_init_s\": %.9g, "
              "\"output_fnv1a\": \"%016" PRIx64 "\", \"seconds\": [",
              kase.c_str(), workers, n, cold, h);
  for (int k = 0; k < reps; ++k) std::printf("%s%.9g", k ? ", " : "", seconds[k]);
  std::printf("]}\n");
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "rollout" && argc == 4) return rollout(argv[2], argv[3]);
    if (mode == "reference" && argc == 4) return reference(argv[2], argv[3]);
    if (mode == "bench" && argc == 8)
      return bench(argv[2], argv[3], argv[4], std::atoi(argv[5]), std::atoi(argv[6]),
                   std::atoi(argv[7]));
    std::fprintf(stderr,
                 "usage: baseline rollout <scene_dir> <out_dir>\n"
                 "       baseline reference <scene_dir> <out_dir>\n"
                 "       baseline bench <scene_dir> <ref_dir> <case> <workers> <reps> <warmup>\n"
                 "cases: edge-free edge-contact batch-free batch-contact\n"
                 "       (ik- prefix: assembly's IK edge; floor- prefix: physics floor)\n");
    return 2;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
