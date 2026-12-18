// Cartesian pose and Cartesian velocity motions natively and through the CartesianSession that the
// libfranka backend runs (docs/cartesian.md, docs/hardware.md, issue #50).
//
//   cartesian_motion [<panda.xml>]                               offline: no robot, no libfranka
//   cartesian_motion --hardware HOST --case pose|velocity        only when built with libfranka
//                                                                (MJF_WITH_FRANKA): MOVES THE ARM
//
// The end effector is the Franka Hand's (F_T_NE, which Desk must have) with a tool translated and
// rotated from it (NE_T_EE, which the session sets with setEE). Offline, each case runs natively
// (CartesianMotion::run on the packaged Panda) and through a CartesianSession with run_simulated,
// which hands each period's command to CartesianMotion::step as libfranka's control loop would.
// In every native period the published command, O_T_EE_c, q_d, q and dq must be equal bitwise,
// and the session must end one period later, finished. Exits 1 on a difference.
//
// With --hardware, the case's session runs on the Panda at HOST through FrankaRobot (libfranka's
// Cartesian pose or velocity motion generator). The pose case starts at the end effector pose of
// the measured joints; it moves the end effector about 9 cm and turns it 0.25 rad over 1.5 s. The
// velocity case's twist peaks at 9 cm/s and 0.35 rad/s.
#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/cartesian_session.hpp>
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

constexpr int kMove = 1500, kHold = 1000;  // periods
constexpr std::array<double, 3> kShift{0.05, -0.04, -0.06};      // m
constexpr std::array<double, 3> kAxis{0.3, -1.0, 0.5};           // turned about, in the base
constexpr double kAngle = 0.25;                                  // rad
constexpr std::array<double, 6> kTwist{0.075, -0.05, 0.05, 0.15, -0.2, 0.25};  // peak

// R(axis, angle) * a, a 3 x 3 column-major block of a 4 x 4 column-major transform.
void rotate(double angle, const double *a, double *out) {
  const double n = std::sqrt(kAxis[0] * kAxis[0] + kAxis[1] * kAxis[1] + kAxis[2] * kAxis[2]);
  const double x = kAxis[0] / n, y = kAxis[1] / n, z = kAxis[2] / n;
  const double c = std::cos(angle), s = std::sin(angle), t = 1 - c;
  const double r[3][3] = {{t * x * x + c, t * x * y - s * z, t * x * z + s * y},
                          {t * x * y + s * z, t * y * y + c, t * y * z - s * x},
                          {t * x * z - s * y, t * y * z + s * x, t * z * z + c}};
  for (int col = 0; col < 3; ++col)
    for (int row = 0; row < 3; ++row)
      out[4 * col + row] = r[row][0] * a[4 * col] + r[row][1] * a[4 * col + 1] +
                           r[row][2] * a[4 * col + 2];
}

// Poses per period: from t0, the end effector shifted by kShift and turned by kAngle about kAxis
// along sin^2(pi t / 2) over kMove periods, then held for kHold.
std::vector<double> pose_commands(const std::array<double, 16> &t0) {
  std::vector<double> out;
  for (int k = 1; k <= kMove + kHold; ++k) {
    const double s0 = std::sin(std::numbers::pi / 2 * std::min(k, kMove) / kMove), s = s0 * s0;
    std::array<double, 16> t = t0;
    rotate(kAngle * s, t0.data(), t.data());
    for (int i = 0; i < 3; ++i) t[12 + i] = t0[12 + i] + s * kShift[i];
    out.insert(out.end(), t.begin(), t.end());
  }
  return out;
}

// Twists per period: kTwist sin^2(pi t) over 1000 periods, then zero for kHold.
std::vector<double> twist_commands() {
  std::vector<double> out;
  for (int k = 1; k <= 1000 + kHold; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (double v : kTwist) out.push_back(s * s * v);
  }
  return out;
}

// NE_T_EE: 30 degrees about (1, 1, 1), then (2, -3, 5) cm (examples/cartesian_motion.py's tool).
mjf::CartesianSessionConfig config_of(mjf::CartesianType type) {
  mjf::CartesianSessionConfig c;
  c.motion.type = type;
  const double a = std::numbers::pi / 6, ca = std::cos(a), sa = std::sin(a), t = 1 - ca;
  const double u = 1 / std::sqrt(3.0);
  const double d = t * u * u, p = sa * u;
  c.motion.NE_T_EE = {d + ca, d + p, d - p, 0, d - p, d + ca, d + p, 0,
                      d + p,  d - p, d + ca, 0, 0.02, -0.03, 0.05, 1};
  return c;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc == 5 && std::strcmp(argv[1], "--hardware") == 0 && std::strcmp(argv[3], "--case") == 0) {
#ifdef MJF_WITH_FRANKA
    const bool pose = std::strcmp(argv[4], "pose") == 0;
    if (!pose && std::strcmp(argv[4], "velocity") != 0) {
      std::fprintf(stderr, "--case is pose or velocity\n");
      return 2;
    }
    char err[1000] = "";
    mjModel *m = mj_loadXML(MJF_PANDA_XML, nullptr, err, sizeof(err));
    if (!m) {
      std::fprintf(stderr, "cannot load the model: %s\n", err);
      return 1;
    }
    const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
    const mjf::CartesianSessionConfig c =
        config_of(pose ? mjf::CartesianType::kPose : mjf::CartesianType::kVelocity);
    mjf::FrankaRobot robot(argv[2], "panda");
    mjf::CartesianSession s(c);
    // The pose of the measured joints under the session's end effector, by the robot model's
    // kinematics; the session checks it against the robot's own at start.
    const std::vector<double> cmd =
        pose ? pose_commands(mjf::CartesianMotion(panda, c.motion).forward(robot.joints()))
             : twist_commands();
    s.submit(cmd.data(), nullptr, static_cast<int>(cmd.size() / (pose ? 16 : 6)));
    s.finish();
    const mjf::SessionStatus status = robot.run(s);
    std::vector<mjf::CartesianTraceRow> rows(s.config().trace_steps);
    const int n = s.drain(rows.data(), static_cast<int>(rows.size()));
    std::printf("%s: %s; %d periods traced; libfranka %s, server version %d\n",
                mjf::to_string(status), s.reason().c_str(), n,
                robot.info().libfranka_version.c_str(), robot.info().server_version);
    mj_deleteModel(m);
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
  for (const mjf::CartesianType type : {mjf::CartesianType::kPose, mjf::CartesianType::kVelocity}) {
    const bool pose = type == mjf::CartesianType::kPose;
    const char *name = pose ? "pose" : "velocity";
    mjData *native = mj_makeData(m);
    mj_resetDataKeyframe(m, native, home);
    mj_forward(m, native);
    mjData *d = mj_copyData(nullptr, m, native);
    const mjf::CartesianSessionConfig c = config_of(type);
    std::array<double, 7> q0;
    for (int j = 0; j < 7; ++j) q0[j] = native->qpos[panda.qadr[j]];
    const std::vector<double> cmd =
        pose ? pose_commands(mjf::CartesianMotion(panda, c.motion).forward(q0)) : twist_commands();
    const int n = static_cast<int>(cmd.size() / (pose ? 16 : 6));

    // ---- natively ----
    std::vector<mjf::CartesianPeriod> want, got;
    mjf::CartesianMotion a(panda, c.motion);
    a.start(native);
    a.run(native, cmd.data(), n, nullptr, true, &want);

    // ---- through the session, libfranka and the robot simulated ----
    mjf::CartesianSession s(c);
    s.submit(cmd.data(), nullptr, n);
    s.finish();
    mjf::CartesianMotion b(panda, c.motion);
    const mjf::SessionStatus status = mjf::run_simulated(s, b, d, -1, &got);

    if (a.status() != mjf::MotionStatus::kFinished || status != mjf::SessionStatus::kFinished ||
        got.size() != want.size() + 1) {
      std::fprintf(stderr, "FAIL %s: native %s after %zu periods, session %s (%s) after %zu\n",
                   name, a.reason().c_str(), want.size(), mjf::to_string(status),
                   s.reason().c_str(), got.size());
      return 1;
    }
    for (size_t i = 0; i < want.size(); ++i) {
      const mjf::CartesianPeriod &x = got[i], &y = want[i];
      if (x.published != y.published || x.O_T_EE_c != y.O_T_EE_c || x.q_d != y.q_d ||
          x.q != y.q || x.dq != y.dq) {
        std::fprintf(stderr, "FAIL %s: period %zu differs from the native motion\n", name, i);
        return 1;
      }
    }
    std::printf("%s: %zu periods natively and through the Cartesian session, published command, "
                "O_T_EE_c, q_d, q and dq bitwise; the session finished one period later, at "
                "rest\n",
                name, want.size());
    total += static_cast<int>(want.size());
    mj_deleteData(d);
    mj_deleteData(native);
  }
  mj_deleteModel(m);
  return total > 0 ? 0 : 1;
}
