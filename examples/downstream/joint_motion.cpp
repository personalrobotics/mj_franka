// Joint-position and joint-velocity motions natively and through the MotionSession that the
// libfranka backend runs (docs/motion.md, docs/hardware.md, issue #34). The C++ counterpart of
// examples/joint_motion.py's position and velocity cases: the same command formulas.
//
//   joint_motion [<panda.xml>]                                   offline: no robot, no libfranka
//   joint_motion --hardware HOST --case position|velocity        only when built with libfranka
//                                                                (MJF_WITH_FRANKA): MOVES THE ARM
//
// Offline, each case runs natively (Motion::run on the packaged Panda) and through a
// MotionSession with run_simulated, which hands each period's command to Motion::step as
// libfranka's control loop would. In every native period the published command, q_d, q and dq
// must be equal bitwise, and the session must end with one more period: the rest command, marked
// finished. Exits 1 on a difference.
//
// With --hardware, the case's session runs on the Panda at HOST through FrankaRobot (libfranka's
// joint-position or joint-velocity motion generator). Position commands start at the measured
// joints; velocity commands need no alignment. The robot moves up to 0.3 rad per joint.
#include <mj_franka/motion.hpp>
#include <mj_franka/motion_session.hpp>
#ifdef MJF_WITH_FRANKA
#include <mj_franka/franka_io.hpp>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

constexpr std::array<double, 7> kAmplitude{0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3};  // rad
constexpr std::array<double, 7> kVelocity{0.5, 0.4, 0.0, -0.4, 0.0, 0.4, 0.5};    // rad/s, peak
constexpr int kMove = 1500, kHold = 1000;  // periods

// Joint positions per period: q0 + A sin^2(pi t / 2), t from 0 to 1 over kMove periods, then
// q0 + A for kHold periods (examples/joint_motion.py).
std::vector<double> position_commands(const std::array<double, 7> &q0) {
  std::vector<double> out;
  for (int k = 1; k <= kMove + kHold; ++k) {
    const double s = std::sin(std::numbers::pi * std::min(k, kMove) / kMove / 2);
    for (int j = 0; j < 7; ++j) out.push_back(q0[j] + s * s * kAmplitude[j]);
  }
  return out;
}

// Joint velocities per period: V sin^2(pi t), t from 0 to 1 over 1000 periods, then zero for
// kHold periods.
std::vector<double> velocity_commands() {
  std::vector<double> out;
  for (int k = 1; k <= 1000 + kHold; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (int j = 0; j < 7; ++j) out.push_back(s * s * kVelocity[j]);
  }
  return out;
}

mjf::MotionSessionConfig config_of(mjf::MotionType type) {
  mjf::MotionSessionConfig c;
  c.motion.type = type;
  return c;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc == 5 && std::strcmp(argv[1], "--hardware") == 0 && std::strcmp(argv[3], "--case") == 0) {
#ifdef MJF_WITH_FRANKA
    const bool position = std::strcmp(argv[4], "position") == 0;
    if (!position && std::strcmp(argv[4], "velocity") != 0) {
      std::fprintf(stderr, "--case is position or velocity\n");
      return 2;
    }
    mjf::FrankaRobot robot(argv[2], "panda");
    mjf::MotionSession s(config_of(position ? mjf::MotionType::kJointPosition
                                            : mjf::MotionType::kJointVelocity));
    const std::vector<double> cmd = position ? position_commands(robot.joints())
                                             : velocity_commands();
    s.submit(cmd.data(), static_cast<int>(cmd.size() / 7));
    s.finish();
    const mjf::SessionStatus status = robot.run(s);
    std::vector<mjf::MotionTraceRow> rows(s.config().trace_steps);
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

  char err[1000] = "";
  mjModel *m = mj_loadXML(argc > 1 ? argv[1] : MJF_PANDA_XML, nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "cannot load the model: %s\n", err);
    return 1;
  }
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
  const int home = mj_name2id(m, mjOBJ_KEY, "home");
  int total = 0;
  for (const mjf::MotionType type :
       {mjf::MotionType::kJointPosition, mjf::MotionType::kJointVelocity}) {
    const bool position = type == mjf::MotionType::kJointPosition;
    const char *name = position ? "position" : "velocity";
    mjData *native = mj_makeData(m);
    mj_resetDataKeyframe(m, native, home);
    mj_forward(m, native);
    mjData *d = mj_copyData(nullptr, m, native);
    std::array<double, 7> q0;
    for (int j = 0; j < 7; ++j) q0[j] = native->qpos[panda.qadr[j]];
    const std::vector<double> cmd = position ? position_commands(q0) : velocity_commands();
    const int n = static_cast<int>(cmd.size() / 7);

    // ---- natively ----
    const mjf::MotionSessionConfig c = config_of(type);
    std::vector<mjf::MotionPeriod> want, got;
    mjf::Motion a(panda, c.motion);
    a.start(native);
    a.run(native, cmd.data(), n, true, &want);

    // ---- through the session, libfranka and the robot simulated ----
    mjf::MotionSession s(c);
    s.submit(cmd.data(), n);
    s.finish();
    mjf::Motion b(panda, c.motion);
    const mjf::SessionStatus status = mjf::run_simulated(s, b, d, -1, &got);

    if (a.status() != mjf::MotionStatus::kFinished || status != mjf::SessionStatus::kFinished ||
        got.size() != want.size() + 1) {
      std::fprintf(stderr, "FAIL %s: native %s after %zu periods, session %s (%s) after %zu\n",
                   name, a.reason().c_str(), want.size(), mjf::to_string(status), s.reason().c_str(),
                   got.size());
      return 1;
    }
    for (size_t i = 0; i < want.size(); ++i) {
      for (int j = 0; j < 7; ++j) {
        if (got[i].published[j] != want[i].published[j] || got[i].q_d[j] != want[i].q_d[j] ||
            got[i].q[j] != want[i].q[j] || got[i].dq[j] != want[i].dq[j]) {
          std::fprintf(stderr, "FAIL %s: period %zu joint %d differs from the native motion\n",
                       name, i, j + 1);
          return 1;
        }
      }
    }
    std::printf("%s: %zu periods natively and through the motion session, published command, "
                "q_d, q and dq bitwise; the session finished one period later, at rest\n",
                name, want.size());
    total += static_cast<int>(want.size());
    mj_deleteData(d);
    mj_deleteData(native);
  }
  mj_deleteModel(m);
  return total > 0 ? 0 : 1;
}
