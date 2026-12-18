// One timed joint-target sequence through mj_franka's shipped Panda controller: natively in
// MuJoCo, and through the hardware Session that the libfranka backend runs (docs/guide.md,
// docs/hardware.md). The C++ counterpart of examples/franky_panda.py: the same sequence formula,
// the same configuration.
//
//   timed_targets [<panda.xml>]     offline: no robot, no libfranka
//   timed_targets --hardware HOST   only when built with libfranka (MJF_WITH_FRANKA): MOVES THE ARM
//
// Offline it runs the sequence natively (Controller on the packaged Panda, MuJoCo's position
// servos), records every 1 ms period's observation, reference (ctrl) and torque (actuator force +
// Coriolis feedforward), and replays the observations through a Session with run_recorded, as
// the robot's callback would call it. Every reference must equal the native one bitwise and every
// torque within 1e-12 N*m. Exits 1 on a difference.
//
// With --hardware, the same session runs on the Panda at HOST through FrankaRobot (libfranka's
// torque callback). The arm must already be at the home pose (0.01 rad per joint), or the session
// is refused and nothing moves.
#include <mj_franka/controller.hpp>
#include <mj_franka/hardware.hpp>
#ifdef MJF_WITH_FRANKA
#include <mj_franka/franka_io.hpp>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <vector>

namespace mjf = mj_franka;

namespace {

constexpr int kTicks = 200, kHold = 50;  // 2 s out and back, then 0.5 s holding home
constexpr std::array<double, 7> kHome{0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853};
constexpr std::array<double, 7> kAmplitude{0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3};  // rad
constexpr double kTolerance = 1e-12;  // N*m

// One target per 10 ms tick: each joint leaves home and returns along A sin^2(pi t / 2 s).
std::vector<double> targets() {
  std::vector<double> out(7 * kTicks);
  for (int k = 0; k < kTicks; ++k) {
    const double s = std::sin(std::numbers::pi * (k + 1) / kTicks);
    for (int j = 0; j < 7; ++j) out[7 * k + j] = kHome[j] + s * s * kAmplitude[j];
  }
  return out;
}

// Queue the sequence and the hold on a new session.
void queue(mjf::Session &s, const std::vector<double> &seq) {
  s.submit(seq.data(), kTicks);
  s.finish(kHold);
}

}  // namespace

int main(int argc, char **argv) {
  const std::vector<double> seq = targets();
  if (argc == 3 && std::strcmp(argv[1], "--hardware") == 0) {
#ifdef MJF_WITH_FRANKA
    mjf::Session s;
    queue(s, seq);
    mjf::FrankaRobot robot(argv[2], "panda");
    const mjf::SessionStatus status = robot.run(s);
    std::vector<mjf::TraceRow> rows(s.config().trace_steps);
    const int n = s.drain(rows.data(), static_cast<int>(rows.size()));
    std::printf("%s: %s; %d periods traced; libfranka %s, server version %d\n",
                mjf::to_string(status), s.refusal().c_str(), n,
                robot.info().libfranka_version.c_str(), robot.info().server_version);
    return status == mjf::SessionStatus::kFinished ? 0 : 1;
#else
    std::fprintf(stderr, "built without libfranka: --hardware needs MJF_WITH_FRANKA\n");
    return 2;
#endif
  }

  char err[1000] = "";
  mjModel *m = mj_loadXML(argc > 1 ? argv[1] : MJF_PANDA_XML, nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "cannot load the model: %s\n", err);
    return 1;
  }
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
  const mjf::HardwareConfig hw;
  for (int j = 0; j < 7; ++j) {
    const int a = panda.actuators[j];
    if (m->actuator_gainprm[a * mjNGAIN] != hw.stiffness[j] ||
        -m->actuator_biasprm[a * mjNBIAS + 2] != hw.damping[j] ||
        m->actuator_forcerange[2 * a + 1] != hw.max_servo_torque[j]) {
      std::fprintf(stderr, "FAIL: the hardware configuration is not the packaged Panda's servo\n");
      return 1;
    }
  }

  // ---- natively: the controller's embedding path, recording every period ----
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  mjf::Controller controller(panda);
  double q0[7];
  for (int j = 0; j < 7; ++j) q0[j] = d->qpos[panda.qadr[j]];
  controller.reset(q0);
  std::vector<mjf::Observation> obs;
  std::vector<std::array<double, 7>> ref, tau;
  for (int k = 0; k < kTicks + kHold + 1; ++k) {
    controller.begin_tick(d, seq.data() + 7 * std::min(k, kTicks - 1));
    for (int s = 0; s < hw.steps_per_tick; ++s) {
      mj_step1(m, d);
      mjf::Observation o;
      o.period_steps = obs.empty() ? 0 : 1;
      for (int j = 0; j < 7; ++j) {
        const int v = panda.dadr[j];
        o.q[j] = d->qpos[panda.qadr[j]], o.dq[j] = d->qvel[v];
        o.coriolis[j] = d->qfrc_bias[v] - d->qfrc_gravcomp[v];
      }
      obs.push_back(o);
      controller.after_step1(d);
      std::array<double, 7> r, t;
      for (int j = 0; j < 7; ++j) r[j] = d->ctrl[panda.actuators[j]];
      mj_step2(m, d);
      if (controller.after_step2(d)) {
        std::fprintf(stderr, "FAIL: the reflex stopped the native run\n");
        return 1;
      }
      for (int j = 0; j < 7; ++j)
        t[j] = d->actuator_force[panda.actuators[j]] + d->qfrc_applied[panda.dadr[j]];
      ref.push_back(r), tau.push_back(t);
    }
    controller.limit_use(d);
  }

  // ---- the same observations through the hardware session, as the robot's callback ----
  mjf::Session s;
  queue(s, seq);
  if (s.start(q0) != mjf::SessionStatus::kRunning) {
    std::fprintf(stderr, "FAIL: start refused: %s\n", s.refusal().c_str());
    return 1;
  }
  const std::vector<mjf::Command> out = mjf::run_recorded(s, obs);
  const int periods = (kTicks + kHold) * hw.steps_per_tick + 1;
  if (static_cast<int>(out.size()) != periods || s.status() != mjf::SessionStatus::kFinished) {
    std::fprintf(stderr, "FAIL: the session ended %s after %zu periods, expected finished after %d\n",
                 mjf::to_string(s.status()), out.size(), periods);
    return 1;
  }
  for (int i = 0; i + 1 < periods; ++i) {  // the last period is the session's end
    for (int j = 0; j < 7; ++j) {
      if (out[i].q_ref[j] != ref[i][j] || std::abs(out[i].tau[j] - tau[i][j]) > kTolerance) {
        std::fprintf(stderr, "FAIL: period %d joint %d: q_ref %.17g vs %.17g, tau %.17g vs %.17g\n",
                     i, j + 1, out[i].q_ref[j], ref[i][j], out[i].tau[j], tau[i][j]);
        return 1;
      }
    }
  }
  std::printf("native MuJoCo and the libfranka session path (offline): %d periods, reference "
              "bitwise, torque within the 1e-12 N*m tolerance; the session finished after its "
              "%d-tick hold\n", periods - 1, kHold);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
