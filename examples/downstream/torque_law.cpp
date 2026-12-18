// A user's own torque law, run natively and through the TorqueSession that the libfranka backend
// runs (docs/hardware.md, issue #49).
//
//   torque_law [<panda.xml>]              offline: no robot, no libfranka
//   torque_law --hardware HOST            only when built with libfranka (MJF_WITH_FRANKA):
//                                         MOVES THE ARM
//
// JointHoldLaw is a joint-space PD law, libfranka 0.9.2's joint impedance example's gains without
// its motion generator: tau = K (q_d - q) - D dq, its target q_d (7 values). Like any TorqueLaw,
// its torque() runs once per 1 ms period, inside the real-time loop: no allocation, lock or throw.
//
// Offline, the law runs natively (each period the law at the arm's state, plus
// TorqueControl::coriolis, through TorqueControl::step, on the packaged Panda) and through a
// TorqueSession with run_simulated, with libfranka's default filter and limiter. In every native
// period the requested, published and applied torque, q and dq must be equal bitwise, and the
// session must then hold the last target and end finished, at rest. Exits 1 on a difference.
//
// With --hardware, the session runs on the Panda at HOST through FrankaRobot (libfranka's torque
// control): from the measured joints, joint 7 turns 0.2 rad and joint 4 0.1 rad over 1.5 s, then
// holds for 1 s.
#include <mj_franka/torque.hpp>
#include <mj_franka/torque_session.hpp>
#ifdef MJF_WITH_FRANKA
#include <mj_franka/franka_io.hpp>
#endif

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

class JointHoldLaw final : public mjf::TorqueLaw {
 public:
  int target_width() const override { return 7; }
  void torque(const mjf::TorqueObservation &o, const double *q_d, double *tau) noexcept override {
    for (int j = 0; j < 7; ++j) tau[j] = kK[j] * (q_d[j] - o.q[j]) - kD[j] * o.dq[j];
  }
  // Refuse a first target more than 0.05 rad from the measured joints.
  std::string check_start(const mjf::TorqueObservation &o, const double *q_d) const override {
    for (int j = 0; j < 7; ++j)
      if (!(std::abs(q_d[j] - o.q[j]) <= 0.05))
        return "joint " + std::to_string(j + 1) + "'s first target is " +
               std::to_string(q_d[j] - o.q[j]) + " rad from the measured joint";
    return {};
  }

 private:
  // libfranka 0.9.2's examples/joint_impedance_control.cpp gains.
  static constexpr double kK[7] = {600, 600, 600, 600, 250, 150, 50};  // N m/rad
  static constexpr double kD[7] = {50, 50, 50, 50, 30, 25, 15};        // N m s/rad
};

constexpr int kMove = 1500, kHold = 1000;  // periods
constexpr double kTurn[7] = {0, 0, 0, 0.1, 0, 0, 0.2};  // rad

// Targets per period: from q0, kTurn along sin^2(pi t / 2) over kMove periods, then held.
std::vector<double> targets(const std::array<double, 7> &q0) {
  std::vector<double> out;
  for (int k = 1; k <= kMove + kHold; ++k) {
    const double s = std::sin(std::numbers::pi / 2 * std::min(k, kMove) / kMove);
    for (int j = 0; j < 7; ++j) out.push_back(q0[j] + s * s * kTurn[j]);
  }
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc == 3 && std::strcmp(argv[1], "--hardware") == 0) {
#ifdef MJF_WITH_FRANKA
    mjf::FrankaRobot robot(argv[2], "panda");
    JointHoldLaw law;
    mjf::TorqueSession s(law, mjf::TorqueSessionConfig{});
    const std::vector<double> t = targets(robot.joints());
    s.submit(t.data(), 7, static_cast<int>(t.size() / 7));
    s.finish();
    const mjf::SessionStatus status = robot.run(s);
    std::vector<mjf::TorqueTraceRow> rows(s.config().trace_steps);
    const int n = s.drain(rows.data(), static_cast<int>(rows.size()));
    std::printf("%s: %s; %d periods traced; libfranka %s, server version %d\n",
                mjf::to_string(status), s.reason().c_str(), n,
                robot.info().libfranka_version.c_str(), robot.info().server_version);
    return status == mjf::SessionStatus::kFinished ? 0 : 1;
#else
    std::fprintf(stderr, "built without libfranka: --hardware needs MJF_WITH_FRANKA\n");
    return 2;
#endif
  }
  if (argc > 1 && std::strncmp(argv[1], "--", 2) == 0) {
    std::fprintf(stderr, "usage: torque_law [<panda.xml>] | torque_law --hardware HOST\n");
    return 2;
  }

  char err[1000] = "";
  mjModel *m = mj_loadXML(argc > 1 ? argv[1] : MJF_PANDA_XML, nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "cannot load the model: %s\n", err);
    return 1;
  }
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
  mjData *native = mj_makeData(m);
  mj_resetDataKeyframe(m, native, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, native);
  mjData *d = mj_copyData(nullptr, m, native);
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = native->qpos[panda.qadr[j]];
  const std::vector<double> t = targets(q0);
  const int n = static_cast<int>(t.size() / 7);
  const mjf::TorqueSessionConfig c;  // libfranka's defaults: 100 Hz filter, rate limiter

  // ---- natively: the law at the arm's state, plus Coriolis, each period ----
  JointHoldLaw law;
  mjf::TorqueControl a(panda, c.torque);
  a.start(native);
  std::vector<mjf::TorqueStep> want;
  for (int k = 0; k < n && a.status() == mjf::MotionStatus::kRunning; ++k) {
    mjf::TorqueObservation o;
    for (int j = 0; j < 7; ++j) {
      o.q[j] = native->qpos[panda.qadr[j]];
      o.dq[j] = native->qvel[panda.dadr[j]];
    }
    std::array<double, 7> tau;
    law.torque(o, t.data() + 7 * k, tau.data());
    const std::array<double, 7> coriolis = a.coriolis(native);
    for (int j = 0; j < 7; ++j) tau[j] += coriolis[j];
    want.push_back(a.step(native, tau.data()));
  }

  // ---- through the session, libfranka and the robot simulated ----
  mjf::TorqueSession s(law, c);
  s.submit(t.data(), 7, n);
  s.finish();
  mjf::TorqueControl b(panda, c.torque);
  std::vector<mjf::TorqueStep> got;
  const mjf::SessionStatus status = mjf::run_simulated(s, b, d, -1, &got);

  if (want.size() != static_cast<size_t>(n) || status != mjf::SessionStatus::kFinished ||
      got.size() <= want.size()) {
    std::fprintf(stderr, "FAIL: native %zu of %d periods, session %s (%s) after %zu\n",
                 want.size(), n, mjf::to_string(status), s.reason().c_str(), got.size());
    return 1;
  }
  for (size_t i = 0; i < want.size(); ++i) {
    const mjf::TorqueStep &x = got[i], &y = want[i];
    if (x.requested != y.requested || x.published != y.published || x.applied != y.applied ||
        x.q != y.q || x.dq != y.dq) {
      std::fprintf(stderr, "FAIL: period %zu differs from the native law\n", i);
      return 1;
    }
  }
  std::printf("joint hold law: %zu periods natively and through the torque session, requested, "
              "published and applied torque, q and dq bitwise; the session then held the last target "
              "for %zu more period%s and finished at rest\n",
              want.size(), got.size() - want.size(), got.size() - want.size() == 1 ? "" : "s");
  mj_deleteData(d);
  mj_deleteData(native);
  mj_deleteModel(m);
  return 0;
}
