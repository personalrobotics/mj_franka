// The gains and limits of the shipped controls, sessions and torque laws, refused where they are
// given (docs/api.md, "What each configuration accepts"; #177), on the packaged Panda:
//
//   gain_refusals <artifact.json>
//
// For every enumerated parameter, and every element of an array or 6 x 6 matrix, a default
// configuration with that one value replaced is given to each control that takes it: NaN, +inf and
// -inf, and the documented out-of-range values (0 and -1 where the range is > 0, -1 where it is
// >= 0). Each must throw std::invalid_argument whose message names the parameter (with its index)
// and the value ("got nan", "got -1"). The range's edge is accepted: 0 where it is >= 0, and +inf
// for ImpedanceConfig.stop_force, whose default it is. Also:
//   set_gains        CartesianImpedance::set_gains and CartesianImpedanceLaw::set_gains refuse as
//                    the constructors do and leave the gains as they were
//   alignment        CartesianImpedanceLaw's alignment tolerances, public members set after
//                    construction: check_start refuses the start naming them
//   unchanged        after every refusal, a TorqueControl, a CartesianImpedance and a Motion run
//                    bitwise as the same ones did before the first
// Pools are given one worker; their configuration is checked before the worker pool is built.
//
// Writes <artifact.json>: per control and parameter, the values tried, refused with the parameter
// named, and accepted, and the message for the first element's NaN; no timings, so two runs
// produce the same bytes (compare with cmp). Exits 1 if any expectation fails.
#include <mujoco/mujoco.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/cartesian_session.hpp"
#include "mj_franka/hardware.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/motion_session.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"
#include "mj_franka/torque_session.hpp"

using namespace mj_franka;

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

enum class Range { kFinite, kPositive, kNonNegative, kNonNegativeOrInf };

// The values each range refuses, and the edge values it accepts.
std::vector<double> refused_values(Range r) {
  switch (r) {
    case Range::kFinite: return {kNaN, kInf, -kInf};
    case Range::kPositive: return {kNaN, kInf, -kInf, 0.0, -1.0};
    case Range::kNonNegative: return {kNaN, kInf, -kInf, -1.0};
    case Range::kNonNegativeOrInf: return {kNaN, -kInf, -1.0};
  }
  return {};
}
std::vector<double> accepted_values(Range r) {
  switch (r) {
    case Range::kNonNegative: return {0.0};
    case Range::kNonNegativeOrInf: return {0.0, kInf};
    default: return {};
  }
}

std::string shown(double v) {
  if (std::isnan(v)) return "nan";
  if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
  char b[40];
  std::snprintf(b, sizeof b, "%.15g", v);
  return b;
}

struct Tally {
  int tried = 0, refused = 0, accepted = 0;
  std::string sample;  // the first element's NaN message
  std::vector<std::string> failures;
};
std::map<std::string, std::map<std::string, Tally>> report;  // control -> parameter -> tally
int failures = 0;

// The message thrown by f, or "" with *threw false.
template <class F>
std::string attempt(F &&f, bool *threw, bool *other) {
  *threw = false, *other = false;
  try {
    f();
  } catch (const std::invalid_argument &e) {
    *threw = true;
    return e.what();
  } catch (const std::exception &e) {
    *other = true;
    return e.what();
  }
  return {};
}

// Parameter `name` (n elements; a 6 x 6 matrix, column-major, when n is 36) of a control: for
// each element i and value v, make(i, v) builds the control from a default configuration with
// that element set to v.
void param(const std::string &control, const std::string &name, int n, Range r,
           const std::function<void(int, double)> &make) {
  Tally &t = report[control][name];
  for (int i = 0; i < n; ++i) {
    std::string element = name;
    if (n == 36)
      element += "[" + std::to_string(i % 6) + ", " + std::to_string(i / 6) + "]";
    else if (n > 1)
      element += "[" + std::to_string(i) + "]";
    for (double v : refused_values(r)) {
      ++t.tried;
      bool threw, other;
      const std::string m = attempt([&] { make(i, v); }, &threw, &other);
      const bool named =
          threw && m.find(element + " must be") != std::string::npos &&
          m.find("got " + shown(v)) != std::string::npos;
      if (named) ++t.refused;
      else
        t.failures.push_back(element + " = " + shown(v) + ": " +
                             (threw || other ? m : "accepted"));
      if (i == 0 && std::isnan(v)) t.sample = m;
    }
    for (double v : accepted_values(r)) {
      ++t.tried;
      bool threw, other;
      const std::string m = attempt([&] { make(i, v); }, &threw, &other);
      if (!threw && !other) ++t.accepted;
      else t.failures.push_back(element + " = " + shown(v) + " refused: " + m);
    }
  }
  failures += static_cast<int>(t.failures.size());
}

std::string json_string(const std::string &s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + "\"";
}

mjData *home(const mjModel *m) {
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  return d;
}

// What a short run of each control leaves: compared before and after the refusals.
std::vector<double> runs(const PandaModel &panda) {
  const mjModel *m = panda.model();
  std::vector<double> out;
  const auto keep = [&](const mjData *d) {
    out.insert(out.end(), d->qpos, d->qpos + m->nq);
    out.insert(out.end(), d->qvel, d->qvel + m->nv);
  };
  {
    mjData *d = home(m);
    TorqueControl c(panda);
    c.start(d);
    const double tau[7] = {1, -1, 0.5, 0, 0.2, 0, 0.1};
    for (int k = 0; k < 50; ++k) c.step(d, tau);
    keep(d);
    mj_deleteData(d);
  }
  {
    mjData *d = home(m);
    CartesianImpedance c(panda);
    c.start(d);
    std::array<double, 16> target = c.forward({d->qpos[0], d->qpos[1], d->qpos[2], d->qpos[3],
                                               d->qpos[4], d->qpos[5], d->qpos[6]});
    target[13] += 0.01;
    for (int k = 0; k < 50; ++k) c.step(d, target.data());
    keep(d);
    mj_deleteData(d);
  }
  {
    mjData *d = home(m);
    Motion c(panda);
    c.start(d);
    double q[7];
    for (int j = 0; j < 7; ++j) q[j] = d->qpos[j];
    for (int k = 0; k < 50; ++k) {
      q[0] += 1e-5;
      c.step(d, q);
    }
    keep(d);
    mj_deleteData(d);
  }
  return out;
}

bool bitwise(const std::vector<double> &a, const std::vector<double> &b) {
  return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: gain_refusals <artifact.json>\n");
    return 2;
  }
  const std::string artifact = argv[1];
  char err[1000] = "";
  mjModel *m = mj_loadXML(MJF_PANDA_XML, nullptr, err, sizeof err);
  if (!m) {
    std::fprintf(stderr, "cannot load %s: %s\n", MJF_PANDA_XML, err);
    return 1;
  }
  const PandaModel panda(m, PandaConfig::panda());
  const std::vector<double> before = runs(panda);
  using R = Range;

  // ---- TorqueConfig: TorqueControl, TorquePool -------------------------------------------------
  param("TorqueControl", "TorqueConfig.cutoff_frequency", 1, R::kPositive, [&](int, double v) {
    TorqueConfig c;
    c.cutoff_frequency = v;
    TorqueControl t(panda, c);
  });
  param("TorquePool", "TorqueConfig.cutoff_frequency", 1, R::kPositive, [&](int, double v) {
    TorqueConfig c;
    c.cutoff_frequency = v;
    TorquePool t(panda, c, true, 1, false);
  });

  // ---- ImpedanceConfig: CartesianImpedance, ImpedancePool --------------------------------------
  const auto impedance = [&](const char *control, auto build) {
    param(control, "ImpedanceConfig.torque.cutoff_frequency", 1, R::kPositive,
          [&](int, double v) {
            ImpedanceConfig c;
            c.torque.cutoff_frequency = v;
            build(c);
          });
    param(control, "ImpedanceConfig.gains.stiffness", 36, R::kFinite, [&](int i, double v) {
      ImpedanceConfig c;
      c.gains.stiffness[i] = v;
      build(c);
    });
    param(control, "ImpedanceConfig.gains.damping", 36, R::kFinite, [&](int i, double v) {
      ImpedanceConfig c;
      c.gains.damping[i] = v;
      build(c);
    });
    param(control, "ImpedanceConfig.stop_force", 1, R::kNonNegativeOrInf, [&](int, double v) {
      ImpedanceConfig c;
      c.stop_force = v;
      build(c);
    });
  };
  impedance("CartesianImpedance",
            [&](const ImpedanceConfig &c) { CartesianImpedance x(panda, c); });
  impedance("ImpedancePool",
            [&](const ImpedanceConfig &c) { ImpedancePool x(panda, c, 1, false); });
  {
    CartesianImpedance x(panda);
    const ImpedanceGains kept = x.config().gains;
    bool unchanged = true;
    const auto set = [&](bool stiffness, int i, double v) {
      ImpedanceGains g = kept;
      (stiffness ? g.stiffness : g.damping)[i] = v;
      try {
        x.set_gains(g);
      } catch (...) {
        unchanged = unchanged && x.config().gains.stiffness == kept.stiffness &&
                    x.config().gains.damping == kept.damping;
        throw;
      }
    };
    param("CartesianImpedance.set_gains", "CartesianImpedance.set_gains.stiffness", 36,
          R::kFinite, [&](int i, double v) { set(true, i, v); });
    param("CartesianImpedance.set_gains", "CartesianImpedance.set_gains.damping", 36, R::kFinite,
          [&](int i, double v) { set(false, i, v); });
    Tally &t = report["CartesianImpedance.set_gains"]["gains unchanged after each refusal"];
    t.tried = 1, t.accepted = unchanged;
    if (!unchanged) t.failures.push_back("the gains changed"), ++failures;
  }
  param("compliance_gains", "compliance_gains.translational", 3, R::kNonNegative,
        [&](int i, double v) {
          std::array<double, 3> k{150, 150, 150};
          k[i] = v;
          compliance_gains(k, {10, 10, 10});
        });
  param("compliance_gains", "compliance_gains.rotational", 3, R::kNonNegative,
        [&](int i, double v) {
          std::array<double, 3> k{10, 10, 10};
          k[i] = v;
          compliance_gains({150, 150, 150}, k);
        });

  // ---- MotionConfig: Motion, Motion with an external torque, MotionPool ------------------------
  JointImpedanceLaw law;
  const auto motion = [&](const char *control, const char *what, bool external, auto build) {
    const auto base = [&] {
      MotionConfig c;
      c.external_torque = external;
      return c;
    };
    const std::string w = what;
    param(control, w + ".cutoff_frequency", 1, R::kPositive, [&](int, double v) {
      MotionConfig c = base();
      c.cutoff_frequency = v;
      build(c);
    });
    param(control, w + ".rest_velocity", 1, R::kNonNegative, [&](int, double v) {
      MotionConfig c = base();
      c.rest_velocity = v;
      build(c);
    });
    param(control, w + ".torque.cutoff_frequency", 1, R::kPositive, [&](int, double v) {
      MotionConfig c = base();
      c.torque.cutoff_frequency = v;
      build(c);
    });
    param(control, w + ".cartesian_stiffness", 6, R::kPositive, [&](int i, double v) {
      MotionConfig c = base();
      c.cartesian_stiffness[i] = v;
      build(c);
    });
  };
  motion("Motion", "MotionConfig", false, [&](const MotionConfig &c) { Motion x(panda, c); });
  motion("Motion (external torque)", "MotionConfig", true,
         [&](const MotionConfig &c) { Motion x(panda, c, law); });
  motion("MotionPool", "MotionConfig", false,
         [&](const MotionConfig &c) { MotionPool x(panda, c, 1, false); });

  // ---- CartesianConfig: CartesianMotion, with an external torque, CartesianMotionPool ----------
  const auto cartesian = [&](const char *control, const char *what, bool external, auto build) {
    const auto base = [&] {
      CartesianConfig c;
      c.external_torque = external;
      return c;
    };
    const std::string w = what;
    param(control, w + ".cutoff_frequency", 1, R::kPositive, [&](int, double v) {
      CartesianConfig c = base();
      c.cutoff_frequency = v;
      build(c);
    });
    param(control, w + ".rest_velocity", 1, R::kNonNegative, [&](int, double v) {
      CartesianConfig c = base();
      c.rest_velocity = v;
      build(c);
    });
    param(control, w + ".stop_deceleration", 3, R::kPositive, [&](int i, double v) {
      CartesianConfig c = base();
      c.stop_deceleration[i] = v;
      build(c);
    });
    param(control, w + ".torque.cutoff_frequency", 1, R::kPositive, [&](int, double v) {
      CartesianConfig c = base();
      c.torque.cutoff_frequency = v;
      build(c);
    });
    param(control, w + ".cartesian_stiffness", 6, R::kPositive, [&](int i, double v) {
      CartesianConfig c = base();
      c.cartesian_stiffness[i] = v;
      build(c);
    });
  };
  cartesian("CartesianMotion", "CartesianConfig", false,
            [&](const CartesianConfig &c) { CartesianMotion x(panda, c); });
  cartesian("CartesianMotion (external torque)", "CartesianConfig", true,
            [&](const CartesianConfig &c) { CartesianMotion x(panda, c, law); });
  cartesian("CartesianMotionPool", "CartesianConfig", false,
            [&](const CartesianConfig &c) { CartesianMotionPool x(panda, c, 1, false); });

  // ---- PandaConfig: every control's model (JointImpedance and JointImpedancePool have no other
  // configuration) ------------------------------------------------------------------------------
  {
    const auto limits = [&](const char *name, int n, auto set) {
      param("PandaModel", std::string("PandaConfig.") + name, n, R::kPositive,
            [&](int i, double v) {
              PandaConfig c = PandaConfig::panda();
              set(c, i, v);
              PandaModel p(m, c);
            });
    };
    limits("reflex_thresholds", 13,
           [](PandaConfig &c, int i, double v) { c.reflex_thresholds[i] = v; });
    limits("max_velocity", 7, [](PandaConfig &c, int i, double v) { c.max_velocity[i] = v; });
    limits("max_acceleration", 7,
           [](PandaConfig &c, int i, double v) { c.max_acceleration[i] = v; });
    limits("max_jerk", 7, [](PandaConfig &c, int i, double v) { c.max_jerk[i] = v; });
    limits("max_torque", 7, [](PandaConfig &c, int i, double v) { c.max_torque[i] = v; });
    limits("max_torque_rate", 1, [](PandaConfig &c, int, double v) { c.max_torque_rate = v; });
  }

  // ---- The torque laws -------------------------------------------------------------------------
  param("JointImpedanceLaw", "JointImpedanceLaw.stiffness", 7, R::kNonNegative,
        [&](int i, double v) {
          std::array<double, 7> k = JointImpedanceLaw::kStiffness;
          k[i] = v;
          JointImpedanceLaw l(k);
        });
  param("JointImpedanceLaw", "JointImpedanceLaw.damping", 7, R::kNonNegative,
        [&](int i, double v) {
          std::array<double, 7> d = JointImpedanceLaw::kDamping;
          d[i] = v;
          JointImpedanceLaw l(JointImpedanceLaw::kStiffness, d);
        });
  const ImpedanceGains law_gains = compliance_gains({150, 150, 150}, {10, 10, 10});
  param("CartesianImpedanceLaw", "CartesianImpedanceLaw.stiffness", 36, R::kFinite,
        [&](int i, double v) {
          ImpedanceGains g = law_gains;
          g.stiffness[i] = v;
          CartesianImpedanceLaw l(g);
        });
  param("CartesianImpedanceLaw", "CartesianImpedanceLaw.damping", 36, R::kFinite,
        [&](int i, double v) {
          ImpedanceGains g = law_gains;
          g.damping[i] = v;
          CartesianImpedanceLaw l(g);
        });
  {
    CartesianImpedanceLaw l;
    bool unchanged = true;
    const auto set = [&](bool stiffness, int i, double v) {
      ImpedanceGains g = law_gains;
      (stiffness ? g.stiffness : g.damping)[i] = v;
      try {
        l.set_gains(g);
      } catch (...) {
        unchanged = unchanged && l.gains().stiffness == law_gains.stiffness &&
                    l.gains().damping == law_gains.damping;
        throw;
      }
    };
    param("CartesianImpedanceLaw.set_gains", "CartesianImpedanceLaw.set_gains.stiffness", 36,
          R::kFinite, [&](int i, double v) { set(true, i, v); });
    param("CartesianImpedanceLaw.set_gains", "CartesianImpedanceLaw.set_gains.damping", 36,
          R::kFinite, [&](int i, double v) { set(false, i, v); });
    Tally &t = report["CartesianImpedanceLaw.set_gains"]["gains unchanged after each refusal"];
    t.tried = 1, t.accepted = unchanged;
    if (!unchanged) t.failures.push_back("the gains changed"), ++failures;
  }
  {
    // check_start's refusal of a tolerance, as a std::invalid_argument, so that param() reads
    // its message. A tolerance of 0 passes the check; the start may still be refused as
    // misaligned by rounding (a rotation angle of about 1e-8 rad), which is not this check.
    mjData *d = home(m);
    TorqueObservation o;
    const std::array<double, 7> q{d->qpos[0], d->qpos[1], d->qpos[2], d->qpos[3],
                                  d->qpos[4], d->qpos[5], d->qpos[6]};
    o.O_T_EE = CartesianImpedance(panda).forward(q);
    mj_deleteData(d);
    const auto start = [&](bool translation, double v) {
      CartesianImpedanceLaw l;
      (translation ? l.alignment_translation : l.alignment_rotation) = v;
      const std::string why = l.check_start(o, o.O_T_EE.data());
      if (why.find(" must be ") != std::string::npos) throw std::invalid_argument(why);
    };
    param("CartesianImpedanceLaw.check_start", "CartesianImpedanceLaw.alignment_translation", 1,
          R::kNonNegative, [&](int, double v) { start(true, v); });
    param("CartesianImpedanceLaw.check_start", "CartesianImpedanceLaw.alignment_rotation", 1,
          R::kNonNegative, [&](int, double v) { start(false, v); });
  }

  // ---- The sessions (mj_franka.hardware) -------------------------------------------------------
  {
    const auto hw = [&](const char *name, int n, R r, auto set) {
      param("Session", std::string("HardwareConfig.") + name, n, r, [&](int i, double v) {
        HardwareConfig c;
        set(c, i, v);
        Session s(c);
      });
    };
    hw("stiffness", 7, R::kNonNegative,
       [](HardwareConfig &c, int i, double v) { c.stiffness[i] = v; });
    hw("damping", 7, R::kNonNegative, [](HardwareConfig &c, int i, double v) { c.damping[i] = v; });
    hw("max_servo_torque", 7, R::kPositive,
       [](HardwareConfig &c, int i, double v) { c.max_servo_torque[i] = v; });
    hw("alignment_tolerance", 1, R::kNonNegative,
       [](HardwareConfig &c, int, double v) { c.alignment_tolerance = v; });
    hw("joint_reflex_nm", 7, R::kPositive,
       [](HardwareConfig &c, int i, double v) { c.joint_reflex_nm[i] = v; });
    hw("cartesian_reflex", 6, R::kPositive,
       [](HardwareConfig &c, int i, double v) { c.cartesian_reflex[i] = v; });
  }
  {
    const auto ms = [&](const char *name, int n, R r, auto set) {
      param("MotionSession", std::string("MotionSessionConfig.") + name, n, r,
            [&](int i, double v) {
              MotionSessionConfig c;
              set(c, i, v);
              MotionSession s(c);
            });
    };
    ms("motion.cutoff_frequency", 1, R::kPositive,
       [](MotionSessionConfig &c, int, double v) { c.motion.cutoff_frequency = v; });
    ms("motion.rest_velocity", 1, R::kNonNegative,
       [](MotionSessionConfig &c, int, double v) { c.motion.rest_velocity = v; });
    ms("motion.torque.cutoff_frequency", 1, R::kPositive,
       [](MotionSessionConfig &c, int, double v) { c.motion.torque.cutoff_frequency = v; });
    ms("motion.cartesian_stiffness", 6, R::kPositive,
       [](MotionSessionConfig &c, int i, double v) { c.motion.cartesian_stiffness[i] = v; });
    ms("alignment_tolerance", 1, R::kNonNegative,
       [](MotionSessionConfig &c, int, double v) { c.alignment_tolerance = v; });
    ms("joint_reflex_nm", 7, R::kPositive,
       [](MotionSessionConfig &c, int i, double v) { c.joint_reflex_nm[i] = v; });
    ms("cartesian_reflex", 6, R::kPositive,
       [](MotionSessionConfig &c, int i, double v) { c.cartesian_reflex[i] = v; });
    ms("joint_impedance", 7, R::kNonNegative,
       [](MotionSessionConfig &c, int i, double v) { c.joint_impedance[i] = v; });
  }
  {
    const auto cs = [&](const char *name, int n, R r, auto set) {
      param("CartesianSession", std::string("CartesianSessionConfig.") + name, n, r,
            [&](int i, double v) {
              CartesianSessionConfig c;
              set(c, i, v);
              CartesianSession s(c);
            });
    };
    cs("motion.cutoff_frequency", 1, R::kPositive,
       [](CartesianSessionConfig &c, int, double v) { c.motion.cutoff_frequency = v; });
    cs("motion.rest_velocity", 1, R::kNonNegative,
       [](CartesianSessionConfig &c, int, double v) { c.motion.rest_velocity = v; });
    cs("motion.stop_deceleration", 3, R::kPositive,
       [](CartesianSessionConfig &c, int i, double v) { c.motion.stop_deceleration[i] = v; });
    cs("motion.torque.cutoff_frequency", 1, R::kPositive,
       [](CartesianSessionConfig &c, int, double v) { c.motion.torque.cutoff_frequency = v; });
    cs("motion.cartesian_stiffness", 6, R::kPositive,
       [](CartesianSessionConfig &c, int i, double v) { c.motion.cartesian_stiffness[i] = v; });
    cs("alignment_translation", 1, R::kNonNegative,
       [](CartesianSessionConfig &c, int, double v) { c.alignment_translation = v; });
    cs("alignment_rotation", 1, R::kNonNegative,
       [](CartesianSessionConfig &c, int, double v) { c.alignment_rotation = v; });
    cs("joint_reflex_nm", 7, R::kPositive,
       [](CartesianSessionConfig &c, int i, double v) { c.joint_reflex_nm[i] = v; });
    cs("cartesian_reflex", 6, R::kPositive,
       [](CartesianSessionConfig &c, int i, double v) { c.cartesian_reflex[i] = v; });
    cs("joint_impedance", 7, R::kNonNegative,
       [](CartesianSessionConfig &c, int i, double v) { c.joint_impedance[i] = v; });
  }
  {
    CartesianImpedanceLaw session_law;
    const auto ts = [&](const char *name, int n, R r, auto set) {
      param("TorqueSession", std::string("TorqueSessionConfig.") + name, n, r,
            [&](int i, double v) {
              TorqueSessionConfig c;
              set(c, i, v);
              TorqueSession s(session_law, c);
            });
    };
    ts("torque.cutoff_frequency", 1, R::kPositive,
       [](TorqueSessionConfig &c, int, double v) { c.torque.cutoff_frequency = v; });
    ts("rest_velocity", 1, R::kNonNegative,
       [](TorqueSessionConfig &c, int, double v) { c.rest_velocity = v; });
    ts("joint_reflex_nm", 7, R::kPositive,
       [](TorqueSessionConfig &c, int i, double v) { c.joint_reflex_nm[i] = v; });
    ts("cartesian_reflex", 6, R::kPositive,
       [](TorqueSessionConfig &c, int i, double v) { c.cartesian_reflex[i] = v; });
  }

  // ---- Nothing partly built --------------------------------------------------------------------
  {
    const bool same = bitwise(before, runs(panda));
    Tally &t = report["after the refusals"]
                     ["TorqueControl, CartesianImpedance and Motion runs bitwise as before"];
    t.tried = 1, t.accepted = same;
    if (!same) t.failures.push_back("a run differs"), ++failures;
  }

  std::ostringstream json;
  json << "{\n";
  int tried = 0, refused = 0, accepted = 0;
  bool first_control = true;
  for (const auto &[control, params] : report) {
    json << (first_control ? "" : ",\n") << "  " << json_string(control) << ": {";
    first_control = false;
    bool first = true;
    for (const auto &[name, t] : params) {
      tried += t.tried, refused += t.refused, accepted += t.accepted;
      const bool ok = t.failures.empty();
      std::printf("%-36s %-52s %s (%d tried, %d refused, %d accepted)\n", control.c_str(),
                  name.c_str(), ok ? "ok  " : "FAIL", t.tried, t.refused, t.accepted);
      for (const auto &f : t.failures) std::printf("    %s\n", f.c_str());
      json << (first ? "\n" : ",\n") << "    " << json_string(name) << ": {\"ok\": "
           << (ok ? "true" : "false") << ", \"tried\": " << t.tried
           << ", \"refused\": " << t.refused
           << ", \"accepted\": " << t.accepted;
      if (!t.sample.empty()) json << ", \"nan message\": " << json_string(t.sample);
      json << "}";
      first = false;
    }
    json << "\n  }";
  }
  json << ",\n  \"totals\": {\"tried\": " << tried << ", \"refused\": " << refused
       << ", \"accepted\": " << accepted << "},\n  \"pass\": " << (failures ? "false" : "true")
       << "\n}\n";
  mj_deleteModel(m);
  const std::string tmp = artifact + ".part";
  FILE *f = std::fopen(tmp.c_str(), "wb");
  if (!f) return 1;
  const std::string s = json.str();
  std::fwrite(s.data(), 1, s.size(), f);
  std::fclose(f);
  std::filesystem::rename(tmp, artifact);
  std::printf("%d tried, %d refused, %d accepted: %s\n", tried, refused, accepted,
              failures ? "FAIL" : "PASS");
  return failures ? 1 : 0;
}
