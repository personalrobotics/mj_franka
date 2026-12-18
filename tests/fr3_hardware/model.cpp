// The FR3 fixtures (tests/data/fr3_hw) replayed with libfranka 0.21.3's own franka::Model, built
// offline from libfranka's test/fr3.urdf (issue #95, P2; decision D8: Model(urdf) is marked
// internal and is used here as test-only evidence). Linux, linking the installed libfranka.
//
//   fr3_model <fixture dir> <fr3.urdf> <report.json>
//
// Each fixture holds the robot state the FR3 reported each period of a native rollout, the
// Coriolis the stand-in gave (MuJoCo's qfrc_bias - qfrc_gravcomp of the packaged FR3, the fingers
// as they moved), the torque the session sent, and MuJoCo's Coriolis with the hand rigid (fingers
// at home, at rest); its JSON gives the end effector and that rigid hand as the end effector load
// (m_ee, F_x_Cee, I_ee; no payload: total = end effector). A fresh franka::Model is built for
// each fixture's load.
//
// Declared before the first run:
//   coriolis   every period, |Model::coriolis(state) - MuJoCo's with the hand rigid| <= 1e-10 N m;
//              against the stand-in's (the fingers moving), reported only.
//   jacobian   every period, |Model::zeroJacobian(kEndEffector, state) - the kinematics'| <= 1e-12
//              (panda_kinematics::jacobian at the state's F_T_EE, the stand-in's).
//   pose       reported only: |Model::pose(kEndEffector, state) - the fixture's O_T_EE|.
//   session    the fixture's session (timed targets; Cartesian impedance, filter off) replayed on
//              the fixture's states through franka_adapters with the real Model: the same number
//              of periods, the last one finished, and every sent torque less the real Model's
//              Coriolis within 1e-9 N m of the fixture's torque less the stand-in's Coriolis (the
//              task torque: the law's or the servo's, through the real Model's Jacobian).
//   allocation gated: no allocation (operator new, malloc, calloc, realloc) by mj_franka's own
//              code in any period's observe -> step -> command, the Model's coriolis and
//              zeroJacobian calls excluded (counted apart). Planted defect A: one allocation per
//              period outside the Model's calls must fail this check.
//              measured, not gated: the allocations inside the Model's coriolis and zeroJacobian
//              calls in those periods, per call (minimum and maximum) and in total. They are
//              libfranka 0.21.3's (Pinocchio, linked into libfranka.so).
//   gravity    the session's torque holds no gravity. Planted defect N-g: the replay with
//              Model::gravity (earth's gravity, 9.81 m/s^2 down) added to every sent torque must
//              fail the session check.
//   cache      reported only: a Model first evaluated with no end effector load, then with the
//              fixture's, against the fresh Model (franka::Model caches the end effector inertia).
// Amended after the first CI run (run 50199481978, job fr3-libfranka): the Coriolis check and the
// replay compared against the stand-in's Coriolis, with the fingers moving, and failed by 1.1e-4
// and 2.0e-5 N m, which is MuJoCo's own difference between moving fingers and a rigid hand at
// those states (the same maxima); the check now uses the rigid hand, as libfranka's model has it,
// and the replay compares task torques. N-g used Model::gravity(state), whose gravity vector
// (RobotState::O_ddP_O) a fixture leaves zero, so it added nothing; it now passes earth's gravity.
// Amended after the second CI run (run 50200888624, job fr3-libfranka), which failed only the
// allocation check as first declared: 801 (timed) and 129048 (torque) allocations in the
// periods, all inside the Model's calls (1 per coriolis, 151 per zeroJacobian, counted alone at
// the first state; 1602 per run of the planted one-per-period allocation showed the Linux counter
// counted operator new twice, once through malloc, which count_alloc.hpp no longer does; counted
// once, zeroJacobian makes 130 allocations per call, CI run 50217144950). The
// check was split: mj_franka's own code is gated with the Model's calls excluded, and libfranka's
// allocations are measured and reported, as a property of libfranka 0.21.3 (docs/hardware.md).
// The report is byte-identical across runs on one host. Exits 1 if any check fails.
#include <franka/model.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <mj_franka/hardware.hpp>
#include <mj_franka/torque_session.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "count_alloc.hpp"
#include "fr3_cases.hpp"
#include "franka_adapters.hpp"
#include "panda_kinematics.hpp"

using namespace mj_franka;
using namespace mj_franka::fr3_cases;
namespace fa = mj_franka::franka_adapters;
namespace pk = mj_franka::panda_kinematics;

namespace {

std::string read(const std::string &path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot read " + path);
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}

// The numbers of a JSON array (or one number) after "key": in the fixture's own JSON.
std::vector<double> numbers(const std::string &json, const std::string &key) {
  const size_t at = json.find("\"" + key + "\":");
  if (at == std::string::npos) throw std::runtime_error("no " + key);
  size_t i = at + key.size() + 3;
  std::vector<double> out;
  const bool array = json[json.find_first_not_of(' ', i)] == '[';
  if (array) i = json.find('[', i) + 1;
  while (true) {
    char *end;
    out.push_back(std::strtod(json.c_str() + i, &end));
    i = end - json.c_str();
    i = json.find_first_not_of(' ', i);
    if (!array || json[i] != ',') break;
    ++i;
  }
  return out;
}
template <size_t N>
std::array<double, N> fixed(const std::vector<double> &v) {
  if (v.size() != N) throw std::runtime_error("expected " + std::to_string(N) + " numbers");
  std::array<double, N> a;
  std::copy(v.begin(), v.end(), a.begin());
  return a;
}

std::string num(double x) {
  char buf[40];
  std::snprintf(buf, sizeof buf, "%.17g", x);
  return buf;
}

struct Row {
  double time;
  A7 q, dq, tau_J, tau_J_d;
  T16 O_T_EE;
  A7 coriolis, tau, coriolis_rigid;
};

struct FixtureCase {
  std::string name, kind;
  T16 F_T_NE, NE_T_EE, F_T_EE;
  double m_ee;
  std::array<double, 3> F_x_Cee;
  std::array<double, 9> I_ee;
  std::vector<Row> rows;
};

FixtureCase load(const std::string &dir, const std::string &base) {
  FixtureCase f;
  const std::string json = read(dir + "/" + base + ".json");
  f.name = base;
  f.kind = json.find("\"kind\": \"timed\"") != std::string::npos ? "timed" : "torque";
  f.F_T_NE = fixed<16>(numbers(json, "F_T_NE"));
  f.NE_T_EE = fixed<16>(numbers(json, "NE_T_EE"));
  f.F_T_EE = fixed<16>(numbers(json, "F_T_EE"));
  f.m_ee = numbers(json, "m_ee").at(0);
  f.F_x_Cee = fixed<3>(numbers(json, "F_x_Cee"));
  f.I_ee = fixed<9>(numbers(json, "I_ee"));
  const std::string bin = read(dir + "/" + base + ".f64");
  if (bin.size() % (8 * kFixtureColumns)) throw std::runtime_error(base + ".f64: partial row");
  const double *v = reinterpret_cast<const double *>(bin.data());
  for (size_t r = 0; r < bin.size() / (8 * kFixtureColumns); ++r, v += kFixtureColumns) {
    Row row;
    const double *p = v;
    row.time = *p++;
    for (A7 *a : {&row.q, &row.dq, &row.tau_J, &row.tau_J_d}) {
      std::copy(p, p + 7, a->begin());
      p += 7;
    }
    std::copy(p, p + 16, row.O_T_EE.begin()), p += 16;
    std::copy(p, p + 7, row.coriolis.begin()), p += 7;
    std::copy(p, p + 7, row.tau.begin()), p += 7;
    std::copy(p, p + 7, row.coriolis_rigid.begin());
    f.rows.push_back(row);
  }
  return f;
}

franka::RobotState state(const FixtureCase &f, const Row &r, bool with_load = true) {
  franka::RobotState s;
  s.time = franka::Duration(static_cast<uint64_t>(std::llround(r.time * 1000)));
  s.q = r.q, s.dq = r.dq, s.tau_J = r.tau_J, s.tau_J_d = r.tau_J_d, s.O_T_EE = r.O_T_EE;
  s.F_T_NE = f.F_T_NE, s.NE_T_EE = f.NE_T_EE, s.F_T_EE = f.F_T_EE;
  s.EE_T_K = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
  if (with_load) {
    s.m_ee = s.m_total = f.m_ee;
    s.F_x_Cee = s.F_x_Ctotal = f.F_x_Cee;
    s.I_ee = s.I_total = f.I_ee;
  }
  return s;
}

template <size_t N>
double maxdiff(const std::array<double, N> &a, const std::array<double, N> &b) {
  double e = 0;
  for (size_t i = 0; i < N; ++i) {
    const double x = std::abs(a[i] - b[i]);
    e = std::isnan(x) ? INFINITY : std::max(e, x);
  }
  return e;
}

// The real Model, with the allocations inside its coriolis and zeroJacobian calls counted apart
// from the caller's (the observe -> step -> command around them).
struct Excluded {
  const franka::Model &model;
  mutable long own = 0, coriolis_calls = 0, coriolis_total = 0, jacobian_calls = 0,
               jacobian_total = 0;
  mutable long coriolis_min = -1, coriolis_max = 0, jacobian_min = -1, jacobian_max = 0;
  static void add(long n, long &calls, long &total, long &lo, long &hi) {
    ++calls, total += n, hi = std::max(hi, n), lo = lo < 0 ? n : std::min(lo, n);
  }
  A7 coriolis(const franka::RobotState &s) const {
    own += count_alloc::take();
    const A7 c = model.coriolis(s);
    if (count_alloc::counting) add(count_alloc::take(), coriolis_calls, coriolis_total, coriolis_min, coriolis_max);
    return c;
  }
  std::array<double, 42> zeroJacobian(franka::Frame frame, const franka::RobotState &s) const {
    own += count_alloc::take();
    const std::array<double, 42> j = model.zeroJacobian(frame, s);
    if (count_alloc::counting) add(count_alloc::take(), jacobian_calls, jacobian_total, jacobian_min, jacobian_max);
    return j;
  }
};

struct Replay {
  long periods = 0, allocations = 0;
  long coriolis_calls = 0, coriolis_total = 0, coriolis_min = -1, coriolis_max = 0;
  long jacobian_calls = 0, jacobian_total = 0, jacobian_min = -1, jacobian_max = 0;
  bool finished_last = false;
  double tau_err = 0;
  long first_over = -1;
};

// The fixture's session on its states, with the real Model; gravity adds Model::gravity to each
// sent torque (planted defect N-g); allocate allocates once per period outside the Model's calls
// (planted defect A).
Replay replay(const FixtureCase &f, const franka::Model &model, bool gravity, bool allocate = false) {
  Replay out;
  count_alloc::take();
  const Excluded counted{model};
  auto plant = [&](const A7 &tau) {
    if (allocate) delete new A7(tau);
  };
  auto period = [&](size_t k) {
    return franka::Duration(
        k == 0 ? 0 : static_cast<uint64_t>(std::llround((f.rows[k].time - f.rows[k - 1].time) * 1000)));
  };
  auto record = [&](size_t k, A7 tau, bool finished, const franka::RobotState &s) {
    const A7 g = model.gravity(s, {0.0, 0.0, -9.81});
    const A7 c = model.coriolis(s);
    A7 task, fixture_task;
    for (int j = 0; j < 7; ++j) {
      task[j] = tau[j] + (gravity ? g[j] : 0.0) - c[j];
      fixture_task[j] = f.rows[k].tau[j] - f.rows[k].coriolis[j];
    }
    const double e = maxdiff(task, fixture_task);
    out.tau_err = std::max(out.tau_err, e);
    if (!(e <= 1e-9) && out.first_over < 0) out.first_over = static_cast<long>(k);
    ++out.periods;
    out.finished_last = finished;
  };
  if (f.kind == "timed") {
    Session s;
    const std::vector<double> seq = timed_targets(f.rows.front().q, kTicks);
    s.submit(seq.data(), kTicks);
    s.finish(kHold);
    if (s.start(f.rows.front().q.data()) != SessionStatus::kRunning) return out;
    for (size_t k = 0; k < f.rows.size(); ++k) {
      const franka::RobotState st = state(f, f.rows[k]);
      count_alloc::counting = true;
      const franka::Torques t = fa::torques(s.step(fa::observe(st, period(k), counted)));
      plant(t.tau_J);
      counted.own += count_alloc::take();
      count_alloc::counting = false;
      record(k, t.tau_J, t.motion_finished, st);
      if (t.motion_finished) break;
    }
  } else {
    CartesianImpedanceLaw law;
    TorqueSession s(law, torque_config(false));
    const std::vector<double> targets = impedance_targets(f.rows.front().q);
    s.submit(targets.data(), 16, static_cast<int>(targets.size()) / 16);
    s.finish();
    if (s.start(fa::observe_torque(state(f, f.rows.front()), period(0), counted)) !=
        SessionStatus::kRunning)
      return out;
    for (size_t k = 0; k < f.rows.size(); ++k) {
      const franka::RobotState st = state(f, f.rows[k]);
      count_alloc::counting = true;
      const franka::Torques t = fa::torques(s.step(fa::observe_torque(st, period(k), counted)));
      plant(t.tau_J);
      counted.own += count_alloc::take();
      count_alloc::counting = false;
      record(k, t.tau_J, t.motion_finished, st);
      if (t.motion_finished) break;
    }
  }
  out.allocations = counted.own;
  out.coriolis_calls = counted.coriolis_calls, out.coriolis_total = counted.coriolis_total;
  out.coriolis_min = std::max(0L, counted.coriolis_min), out.coriolis_max = counted.coriolis_max;
  out.jacobian_calls = counted.jacobian_calls, out.jacobian_total = counted.jacobian_total;
  out.jacobian_min = std::max(0L, counted.jacobian_min), out.jacobian_max = counted.jacobian_max;
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 4) {
    std::fprintf(stderr, "usage: fr3_model <fixture dir> <fr3.urdf> <report.json>\n");
    return 2;
  }
  const std::string dir = argv[1], urdf = read(argv[2]);
  bool all = true;
  std::string json = "{\n \"test\": \"fr3_model\",\n \"issue\": 95,\n \"libfranka\": \"0.21.3\",\n"
                     " \"model\": \"franka::Model(test/fr3.urdf)\",\n \"cases\": [\n";
  const char *bases[] = {"timed_free_finished", "torque_impedance_filter_off_finished"};
  for (size_t i = 0; i < 2; ++i) {
    const FixtureCase f = load(dir, bases[i]);
    const franka::Model model(urdf);  // fresh, for this fixture's load
    double cor = 0, jac = 0, pose = 0, moving = 0;
    long cor_first = -1, jac_first = -1;
    for (size_t k = 0; k < f.rows.size(); ++k) {
      const franka::RobotState s = state(f, f.rows[k]);
      const double c = maxdiff(model.coriolis(s), f.rows[k].coriolis_rigid);
      moving = std::max(moving, maxdiff(model.coriolis(s), f.rows[k].coriolis));
      std::array<double, 42> J;
      Eigen::Map<Eigen::Matrix<double, 6, 7>>(J.data()) = pk::jacobian(s.q, pk::from_array(s.F_T_EE));
      const double j = maxdiff(model.zeroJacobian(franka::Frame::kEndEffector, s), J);
      pose = std::max(pose, maxdiff(model.pose(franka::Frame::kEndEffector, s), f.rows[k].O_T_EE));
      if (!(c <= 1e-10) && cor_first < 0) cor_first = static_cast<long>(k);
      if (!(j <= 1e-12) && jac_first < 0) jac_first = static_cast<long>(k);
      cor = std::max(cor, c), jac = std::max(jac, j);
    }
    // The cache: one Model, first with no load, then with the fixture's.
    const franka::Model cached(urdf);
    double cache = 0;
    for (const Row &r : f.rows) {
      (void)cached.coriolis(state(f, r, false));
      cache = std::max(cache, maxdiff(cached.coriolis(state(f, r)), model.coriolis(state(f, r))));
    }
    const Replay rep = replay(f, model, false), ng = replay(f, model, true),
                 pa = replay(f, model, false, true);
    std::vector<std::string> failures;
    if (cor_first >= 0) failures.push_back("coriolis over 1e-10 from period " + std::to_string(cor_first));
    if (jac_first >= 0) failures.push_back("jacobian over 1e-12 from period " + std::to_string(jac_first));
    if (rep.periods != static_cast<long>(f.rows.size()) || !rep.finished_last)
      failures.push_back("the replay ran " + std::to_string(rep.periods) + " of " +
                         std::to_string(f.rows.size()) + " periods");
    if (rep.first_over >= 0)
      failures.push_back("torque over 1e-9 from period " + std::to_string(rep.first_over));
    if (rep.allocations != 0)
      failures.push_back(std::to_string(rep.allocations) +
                         " allocations by mj_franka's code in the periods");
    const bool pa_detected = pa.allocations != 0;
    if (!pa_detected) failures.push_back("planted A (one allocation per period) not detected");
    const bool ng_detected = ng.first_over >= 0;
    if (!ng_detected) failures.push_back("planted N-g (gravity added) not detected");
    const bool pass = failures.empty();
    all = all && pass;
    std::printf("%-4s %-38s %4zu periods: coriolis %.3g, jacobian %.3g, pose %.3g, torque %.3g, "
                "%ld allocations by mj_franka; N-g %s (torque off by %.3g from period %ld); "
                "A %s (%ld); cache %.3g; coriolis vs moving fingers %.3g\n"
                "     libfranka's Model (measured, not gated): coriolis %ld calls, %ld-%ld "
                "allocations per call, %ld in all; zeroJacobian %ld calls, %ld-%ld per call, %ld in all\n",
                pass ? "ok" : "FAIL", f.name.c_str(), f.rows.size(), cor, jac, pose, rep.tau_err,
                rep.allocations, ng_detected ? "detected" : "NOT DETECTED", ng.tau_err,
                ng.first_over, pa_detected ? "detected" : "NOT DETECTED", pa.allocations, cache,
                moving, rep.coriolis_calls, rep.coriolis_min, rep.coriolis_max, rep.coriolis_total,
                rep.jacobian_calls, rep.jacobian_min, rep.jacobian_max, rep.jacobian_total);
    for (const std::string &e : failures) std::printf("       %s\n", e.c_str());
    json += "  {\"fixture\": \"" + f.name + "\", \"kind\": \"" + f.kind +
            "\", \"periods\": " + std::to_string(f.rows.size()) + ",\n   \"coriolis_max_error\": " +
            num(cor) + ", \"coriolis_vs_moving_fingers\": " + num(moving) +
            ", \"jacobian_max_error\": " + num(jac) + ", \"pose_max_error\": " +
            num(pose) + ",\n   \"replay\": {\"periods\": " + std::to_string(rep.periods) +
            ", \"finished\": " + (rep.finished_last ? "true" : "false") +
            ", \"torque_max_error\": " + num(rep.tau_err) +
            ", \"allocations_mj_franka\": " + std::to_string(rep.allocations) +
            "},\n   \"libfranka_model_allocations\": {\"gated\": false, \"coriolis\": {\"calls\": " +
            std::to_string(rep.coriolis_calls) + ", \"per_call_min\": " +
            std::to_string(rep.coriolis_min) + ", \"per_call_max\": " +
            std::to_string(rep.coriolis_max) + ", \"total\": " +
            std::to_string(rep.coriolis_total) + "}, \"zeroJacobian\": {\"calls\": " +
            std::to_string(rep.jacobian_calls) + ", \"per_call_min\": " +
            std::to_string(rep.jacobian_min) + ", \"per_call_max\": " +
            std::to_string(rep.jacobian_max) + ", \"total\": " +
            std::to_string(rep.jacobian_total) + "}},\n   \"planted_allocation\": {\"detected\": " +
            (pa_detected ? "true" : "false") + ", \"allocations\": " + std::to_string(pa.allocations) +
            "},\n   \"planted_gravity\": {\"detected\": " + (ng_detected ? "true" : "false") +
            ", \"first_period\": " + std::to_string(ng.first_over) +
            ", \"torque_max_error\": " + num(ng.tau_err) + "},\n   \"cache_max_difference\": " +
            num(cache) + ",\n   \"failures\": [";
    for (size_t e = 0; e < failures.size(); ++e) json += (e ? ", \"" : "\"") + failures[e] + "\"";
    json += std::string("], \"pass\": ") + (pass ? "true" : "false") + "}" + (i == 0 ? ",\n" : "\n");
  }
  json += std::string(" ],\n \"allocation_counters\": ") +
          (count_alloc::kMallocCounted ? "\"operator new, malloc, calloc, realloc\"" : "\"operator new\"") +
          ",\n \"pass\": " + (all ? "true" : "false") + "\n}\n";
  std::ofstream(argv[3]) << json;
  std::printf("%s\n", all ? "PASS" : "FAIL");
  return all ? 0 : 1;
}
