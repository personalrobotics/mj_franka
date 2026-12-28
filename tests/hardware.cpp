// The hardware command path against recorded observations, without a robot (issue #6).
//
//   hardware <scene_dir> <reference_dir> <report.json>
//
// Records a 1 ms simulation of the reference's contact edge and free edge (10 physics steps per
// 10 ms tick, interpolated targets, Coriolis feedforward, then a hold): per physics step, the
// measured joints, velocities and MuJoCo's Coriolis force, and the simulated reference (ctrl) and
// torque (actuator force + feedforward). The observations then drive a Session as the robot
// would, and:
//   law       every issued reference equals the simulated ctrl bitwise, and every torque equals
//             the simulated torque within 1e-12 N*m (the first difference is reported); the
//             session ends exactly after the hold, with status finished
//   gains     HardwareConfig's K, D and servo torque limits are the simulated actuators'
//   gap       a lost control period (period 2) keeps the reference on the step clock: the
//             commands after the gap equal the simulation's at the same step, flagged
//   underrun  with no target queued at a tick, the last target is held exactly, flagged
//   stop      stop() ends at the next period: last command finished, status stopped
//   reflex    a reflex error from the robot ends the session with status reflex and its reason;
//             the trace keeps every period up to it
//   refuse    a first target 0.1 rad off on joint 3, a non-finite reading of joint 1 (joints 2-7
//             aligned), and an empty queue, are refused before any
//             command; a non-finite target and an overfull queue are rejected at submit
//   setup     run_session reads the joints, starts, then sets the collision behavior: a refused
//             start never changes the settings; an error reading the joints or setting the
//             behavior ends the session as fault with its message; an error in the control loop
//             ends it as reflex or fault by the robot's error flags
//   alloc     step() makes no C++ allocation
// Writes the report and exits 1 if any case fails.
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#include "mj_franka/controller.hpp"
#include "mj_franka/hardware.hpp"
#include "support.hpp"

namespace {
std::atomic<long> news{0};
std::atomic<bool> counting{false};
}  // namespace

void *operator new(size_t n) {
  if (counting) ++news;
  if (void *p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void *operator new[](size_t n) { return operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }
void operator delete[](void *p, size_t) noexcept { std::free(p); }

namespace t = mjf_test;
using namespace mj_franka;

namespace {

constexpr int kSteps = 10, kHold = 20;

struct Recording {
  std::vector<double> targets;      // ticks x 7
  std::vector<Observation> obs;     // per physics step, (ticks + hold + 1) x kSteps
  std::vector<std::array<double, 7>> q_ref, tau;  // simulated, per step
  int ticks = 0;
  double misalignment = 0.0;        // first target vs the measured start (rad)
};

Recording record(const mjModel *m, const PandaModel &panda, const double *node, int nint,
                 const double *edge, int T) {
  Recording r;
  while (r.ticks < T && !std::isnan(edge[7 * r.ticks])) ++r.ticks;
  r.targets.assign(edge, edge + 7 * r.ticks);
  mjData *d = mj_makeData(m);
  mj_resetData(m, d);
  mj_setState(m, d, node, mjSTATE_INTEGRATION);
  mj_forward(m, d);
  Controller c(panda);
  double q0[7];
  for (int j = 0; j < 7; ++j) q0[j] = d->qpos[panda.qadr[j]];
  c.reset(q0);  // the robot starts holding where it is, as a session does
  for (int j = 0; j < 7; ++j)
    r.misalignment = std::max(r.misalignment, std::abs(edge[j] - q0[j]));
  const int total = r.ticks + kHold + 1;
  for (int k = 0; k < total; ++k) {
    const double *q = edge + 7 * std::min(k, r.ticks - 1);
    c.begin_tick(d, q);
    for (int s = 0; s < kSteps; ++s) {
      mj_step1(m, d);
      Observation o;
      o.time = d->time;
      o.period_steps = r.obs.empty() ? 0 : 1;
      for (int j = 0; j < 7; ++j) {
        const int a = panda.dadr[j];
        o.q[j] = d->qpos[panda.qadr[j]];
        o.dq[j] = d->qvel[a];
        o.coriolis[j] = d->qfrc_bias[a] - d->qfrc_gravcomp[a];
      }
      c.after_step1(d);
      std::array<double, 7> ref{}, tau{};
      for (int j = 0; j < 7; ++j) ref[j] = d->ctrl[panda.actuators[j]];
      mj_step2(m, d);
      if (c.after_step2(d)) throw std::runtime_error("the recording hit the reflex");
      for (int j = 0; j < 7; ++j)
        tau[j] = d->actuator_force[panda.actuators[j]] + d->qfrc_applied[panda.dadr[j]];
      r.obs.push_back(o);
      r.q_ref.push_back(ref);
      r.tau.push_back(tau);
    }
    c.limit_use(d);
    mj_forward(m, d);
  }
  mj_deleteData(d);
  return r;
}

struct Out {
  std::string json;
  int failures = 0;
  void add(const std::string &name, bool ok, const std::string &detail) {
    if (!json.empty()) json += ",\n";
    json += "  \"" + name + "\": {\"ok\": " + (ok ? "true" : "false") + ", " + detail + "}";
    std::printf("%s %s: {%s}\n", ok ? "ok" : "FAIL", name.c_str(), detail.c_str());
    failures += !ok;
  }
};

std::string num(double v) {
  char b[64];
  std::snprintf(b, sizeof b, "%.17g", v);
  return b;
}

HardwareConfig config_for(double tolerance) {
  HardwareConfig c;
  c.alignment_tolerance = tolerance;
  c.max_targets = 4096;
  c.trace_steps = 1 << 16;
  return c;
}

// The law case: the whole recording through a session.
void law_case(Out &out, const std::string &name, const Recording &r) {
  Session s(config_for(r.misalignment + 1e-9));
  s.submit(r.targets.data(), r.ticks);
  s.finish(kHold);
  const SessionStatus st = s.start(r.obs[0].q.data());
  const auto cmds = run_recorded(s, r.obs);
  const size_t expect = static_cast<size_t>(r.ticks + kHold) * kSteps + 1;
  long ref_diff = -1, tau_diff = -1;
  int tau_joint = -1;
  double worst = 0.0;
  for (size_t k = 0; k + 1 < cmds.size() && k < r.q_ref.size(); ++k) {
    for (int j = 0; j < 7; ++j) {
      if (ref_diff < 0 && cmds[k].q_ref[j] != r.q_ref[k][j]) ref_diff = static_cast<long>(k);
      const double e = std::abs(cmds[k].tau[j] - r.tau[k][j]);
      if (e != 0.0 && tau_diff < 0) tau_diff = static_cast<long>(k), tau_joint = j + 1;
      worst = std::max(worst, e);
    }
  }
  const bool ok = st == SessionStatus::kRunning && cmds.size() == expect &&
                  cmds.back().finished && s.status() == SessionStatus::kFinished &&
                  ref_diff < 0 && worst <= 1e-12;
  out.add(name, ok,
          "\"ticks\": " + std::to_string(r.ticks) + ", \"hold_ticks\": " + std::to_string(kHold) +
              ", \"steps\": " + std::to_string(cmds.size()) + ", \"expected_steps\": " +
              std::to_string(expect) + ", \"status\": \"" + to_string(s.status()) +
              "\", \"start_misalignment_rad\": " + num(r.misalignment) +
              ", \"reference_bitwise\": " + (ref_diff < 0 ? "true" : "false") +
              ", \"first_reference_difference_step\": " + std::to_string(ref_diff) +
              ", \"torque_bitwise\": " + (tau_diff < 0 ? "true" : "false") +
              ", \"first_torque_difference\": {\"step\": " + std::to_string(tau_diff) +
              ", \"joint\": " + std::to_string(tau_joint) +
              "}, \"max_torque_difference_nm\": " + num(worst));
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 4) {
    std::fprintf(stderr, "usage: hardware <scene_dir> <reference_dir> <report.json>\n");
    return 2;
  }
  const std::string scene = argv[1], ref = argv[2];
  mjModel *m = t::load_model(scene + "/assembly.mjb");
  if (!m) return 1;
  m->opt.timestep = 0.001;
  PandaConfig pc = PandaConfig::assembly_m1();
  pc.substeps = kSteps;
  pc.interpolate = true;
  pc.reflex = false;
  const PandaModel panda(m, pc);
  const auto cases = t::read_scene(ref + "/bench_cases.txt");
  const t::Array parents = t::read_npy(ref + "/parents.npy");
  const t::Array targets = t::read_npy(ref + "/targets.npy");
  const size_t S = parents.shape[1], A = targets.shape[1], T = targets.shape[2];
  const int nint = mj_stateSize(m, mjSTATE_INTEGRATION);
  auto rec = [&](const char *key) {
    const size_t e = static_cast<size_t>(cases.at(key)[0]), p = e / A, a = e % A;
    return record(m, panda, parents.f8.data() + p * S, nint,
                  targets.f8.data() + (p * A + a) * T * 7, static_cast<int>(T));
  };
  const Recording contact = rec("contact_edge"), free = rec("free_edge");
  Out out;

  law_case(out, "law_contact_edge", contact);
  law_case(out, "law_free_edge", free);

  {  // gains
    const HardwareConfig h;
    bool ok = true;
    for (int j = 0; j < 7; ++j) {
      const int a = panda.actuators[j];
      ok &= m->actuator_gainprm[a * mjNGAIN] == h.stiffness[j];
      ok &= m->actuator_biasprm[a * mjNBIAS + 1] == -h.stiffness[j];
      ok &= m->actuator_biasprm[a * mjNBIAS + 2] == -h.damping[j];
      ok &= m->actuator_forcerange[2 * a + 1] == h.max_servo_torque[j];
    }
    out.add("gains", ok, "\"source\": \"assembly.mjb arm actuators\"");
  }

  const Recording &r = contact;
  {  // gap: drop observation g; the next one reports two periods
    const int g = 5 * kSteps + 3;
    std::vector<Observation> obs(r.obs);
    obs.erase(obs.begin() + g);
    obs[g].period_steps = 2;
    Session s(config_for(r.misalignment + 1e-9));
    s.submit(r.targets.data(), r.ticks);
    s.finish(kHold);
    s.start(obs[0].q.data());
    const auto cmds = run_recorded(s, obs);
    bool ok = true;
    for (size_t k = 0; k + 1 < cmds.size(); ++k) {
      const size_t step = k < static_cast<size_t>(g) ? k : k + 1;
      ok &= cmds[k].q_ref == r.q_ref[step];
    }
    std::vector<TraceRow> rows(cmds.size());
    s.drain(rows.data(), static_cast<int>(rows.size()));
    ok &= (rows[g].flags & kPeriodGap) && rows[g].step == g + 1;
    ok &= cmds.size() == static_cast<size_t>(r.ticks + kHold) * kSteps;
    out.add("gap", ok, "\"dropped_step\": " + std::to_string(g) +
                           ", \"commands\": " + std::to_string(cmds.size()));
  }

  {  // underrun: only 3 targets queued, no finish
    Session s(config_for(r.misalignment + 1e-9));
    s.submit(r.targets.data(), 3);
    s.start(r.obs[0].q.data());
    std::vector<Observation> obs(r.obs.begin(), r.obs.begin() + 6 * kSteps);
    const auto cmds = run_recorded(s, obs);
    std::vector<TraceRow> rows(cmds.size());
    s.drain(rows.data(), static_cast<int>(rows.size()));
    bool ok = s.status() == SessionStatus::kRunning && cmds.size() == obs.size();
    for (size_t k = 3 * kSteps; k < cmds.size(); ++k)
      for (int j = 0; j < 7; ++j) ok &= cmds[k].q_ref[j] == r.targets[2 * 7 + j];
    ok &= (rows[3 * kSteps].flags & kUnderrun) && !(rows[3 * kSteps - 1].flags & kUnderrun);
    out.add("underrun", ok, "\"queued_ticks\": 3, \"run_ticks\": 6");
  }

  {  // stop before period 25
    Session s(config_for(r.misalignment + 1e-9));
    s.submit(r.targets.data(), r.ticks);
    s.start(r.obs[0].q.data());
    int n = 0;
    Command last;
    for (; n < 40; ++n) {
      if (n == 25) s.stop();
      last = s.step(r.obs[n]);
      if (last.finished) break;
    }
    const bool ok = n == 25 && last.finished && s.status() == SessionStatus::kStopped;
    out.add("stop", ok, "\"stopped_at_period\": " + std::to_string(n));
  }

  {  // reflex error from the robot at period 37
    Session s(config_for(r.misalignment + 1e-9));
    s.submit(r.targets.data(), r.ticks);
    s.start(r.obs[0].q.data());
    const auto cmds = run_recorded(s, r.obs, {37}, {SessionStatus::kReflex, "cartesian_reflex"});
    std::vector<TraceRow> rows(64);
    const int kept = s.drain(rows.data(), 64);
    const bool ok = cmds.size() == 37 && kept == 37 && s.status() == SessionStatus::kReflex &&
                    s.refusal() == "cartesian_reflex";
    out.add("reflex", ok, "\"commands\": " + std::to_string(cmds.size()) +
                              ", \"trace_rows\": " + std::to_string(kept));
  }

  {  // refusals
    std::vector<double> bad(r.targets);
    bad[2] += 0.1;
    Session s(config_for(0.01));
    s.submit(bad.data(), r.ticks);
    const SessionStatus st = s.start(r.obs[0].q.data());
    const Command c = s.step(r.obs[0]);
    bool ok = st == SessionStatus::kRefused && c.finished &&
              s.refusal().find("joint 3") != std::string::npos;
    Session empty(config_for(0.01));
    ok &= empty.start(r.obs[0].q.data()) == SessionStatus::kRefused;
    Session small(config_for(1.0));
    std::vector<double> nan(7, NAN);
    bool threw = false;
    try {
      small.submit(nan.data(), 1);
    } catch (const std::invalid_argument &) {
      threw = true;
    }
    ok &= threw;
    HardwareConfig tiny = config_for(1.0);
    tiny.max_targets = 2;
    Session full(tiny);
    ok &= full.submit(r.targets.data(), 2) && !full.submit(r.targets.data(), 1);
    // A non-finite reading on an early joint, the later joints aligned.
    Session unread(config_for(r.misalignment + 1e-9));
    unread.submit(r.targets.data(), r.ticks);
    std::array<double, 7> q = r.obs[0].q;
    q[0] = NAN;
    const bool nan_refused = unread.start(q.data()) == SessionStatus::kRefused &&
                             unread.refusal().find("joint 1") != std::string::npos;
    ok &= nan_refused;
    out.add("refuse", ok, "\"reason\": \"" + s.refusal() + "\", \"nan_joint_1\": \"" +
                              unread.refusal() + "\"");
  }

  {  // run_session's order and setup faults, on a robot that replays the recording
    struct FakeRobot : RobotOps {
      std::array<double, 7> q{};
      const std::vector<Observation> *obs = nullptr;
      bool fail_joints = false, fail_settings = false, reflex = false;
      int throw_at = -1, settings_calls = 0, control_calls = 0;
      std::array<double, 7> joints() override {
        if (fail_joints) throw std::runtime_error("read failed");
        return q;
      }
      void set_collision_behavior(const HardwareConfig &) override {
        ++settings_calls;
        if (fail_settings) throw std::runtime_error("settings rejected");
      }
      void control(Session &session) override {
        ++control_calls;
        for (size_t k = 0; k < obs->size(); ++k) {
          if (static_cast<int>(k) == throw_at) throw std::runtime_error("motion aborted");
          if (session.step((*obs)[k]).finished) return;
        }
      }
      bool reflex_stopped() override { return reflex; }
    };
    struct Run {
      SessionStatus status;
      std::string reason;
      int settings_calls, control_calls;
    };
    auto run = [&](auto setup) {
      FakeRobot robot;
      robot.q = r.obs[0].q;
      robot.obs = &r.obs;
      setup(robot);
      Session s(config_for(r.misalignment + 1e-9));
      s.submit(r.targets.data(), r.ticks);
      s.finish(kHold);
      const SessionStatus st = run_session(s, robot);
      return Run{st, s.refusal(), robot.settings_calls, robot.control_calls};
    };
    const Run normal = run([](FakeRobot &) {});
    const Run misaligned = run([](FakeRobot &f) { f.q[2] += 0.1; });
    const Run unread = run([](FakeRobot &f) { f.fail_joints = true; });
    const Run rejected = run([](FakeRobot &f) { f.fail_settings = true; });
    const Run reflex = run([](FakeRobot &f) { f.throw_at = 37, f.reflex = true; });
    const Run fault = run([](FakeRobot &f) { f.throw_at = 37; });
    const bool ok =
        normal.status == SessionStatus::kFinished && normal.settings_calls == 1 &&
        normal.control_calls == 1 &&
        misaligned.status == SessionStatus::kRefused && misaligned.settings_calls == 0 &&
        misaligned.control_calls == 0 &&
        unread.status == SessionStatus::kFault && unread.reason == "read failed" &&
        unread.settings_calls == 0 && unread.control_calls == 0 &&
        rejected.status == SessionStatus::kFault && rejected.reason == "settings rejected" &&
        rejected.control_calls == 0 &&
        reflex.status == SessionStatus::kReflex && reflex.reason == "motion aborted" &&
        fault.status == SessionStatus::kFault && fault.reason == "motion aborted";
    auto show = [](const char *name, const Run &x) {
      return std::string("\"") + name + "\": {\"status\": \"" + to_string(x.status) +
             "\", \"settings_calls\": " + std::to_string(x.settings_calls) +
             ", \"control_calls\": " + std::to_string(x.control_calls) + "}";
    };
    out.add("setup", ok,
            show("normal", normal) + ", " + show("misaligned", misaligned) + ", " +
                show("joints_fail", unread) + ", " + show("settings_fail", rejected) + ", " +
                show("control_reflex", reflex) + ", " + show("control_fault", fault));
  }

  {  // allocation-free stepping
    Session s(config_for(r.misalignment + 1e-9));
    s.submit(r.targets.data(), r.ticks);
    s.finish(kHold);
    s.start(r.obs[0].q.data());
    for (int k = 0; k < 10; ++k) s.step(r.obs[k]);  // warm
    news = 0;
    counting = true;
    for (size_t k = 10; k < r.obs.size(); ++k)
      if (s.step(r.obs[k]).finished) break;
    counting = false;
    out.add("alloc", news == 0, "\"cpp_allocations\": " + std::to_string(news.load()));
  }

  std::ofstream(argv[3]) << "{\n" << out.json << "\n}\n";
  std::printf("%s: %d case(s) failed; wrote %s\n", out.failures ? "FAIL" : "PASS", out.failures,
              argv[3]);
  mj_deleteModel(m);
  return out.failures ? 1 : 0;
}
