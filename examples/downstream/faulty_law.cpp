// A deliberately faulty torque law in a batch: what a batch reports when a law's torque is not
// finite (docs/outcomes.md, "Tests"; #174, #177). Test-only, like terminate.cpp's callback: the
// shipped laws refuse a non-finite gain, so only a law of your own can produce this cause.
//
//   faulty_law [--out <report.json>]        offline: the packaged Panda and FR3
//
// NonFiniteLaw's torque is NaN. Per arm, from a joint position motion with that law started at the
// home keyframe, a MotionPool candidate holding home for 5 periods must end FAULT at period 1 with
// cause FAULT_NON_FINITE, index -1, value 0. Prints one line per arm; writes the report (no
// timings: two runs give the same bytes, compare with cmp). Exits 1 unless both hold.
#include <mj_franka/motion.hpp>
#include <mj_franka/outcome.hpp>
#include <mj_franka/torque_law.hpp>

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <limits>
#include <span>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

class NonFiniteLaw final : public mjf::TorqueLaw {
 public:
  int target_width() const override { return 7; }
  void torque(const mjf::TorqueObservation &, const double *, double *tau) noexcept override {
    std::fill(tau, tau + 7, std::numeric_limits<double>::quiet_NaN());
  }
  int state_size() const override { return 0; }
};

struct Arm {
  bool ok = false;
  std::string status, cause;
  int periods = 0, index = 0;
  double value = 0;
};

Arm run(const char *xml, const mjf::PandaConfig &config) {
  char err[1000] = "";
  mjModel *m = mj_loadXML(xml, nullptr, err, sizeof err);
  if (!m) {
    std::fprintf(stderr, "cannot load %s: %s\n", xml, err);
    return {};
  }
  Arm out;
  {
    const mjf::PandaModel panda(m, config);
    mjf::MotionConfig ext;
    ext.external_torque = true;
    NonFiniteLaw standalone, l0, l1;
    mjData *d = mj_makeData(m);
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    mjf::Motion motion(panda, ext, standalone);
    motion.start(d);
    const mjf::Checkpoint parent = motion.capture(d);
    constexpr int T = 5;
    std::vector<double> commands, targets(7 * T, 0.0);
    for (int t = 0; t < T; ++t)
      for (int j = 0; j < 7; ++j) commands.push_back(d->qpos[panda.qadr[j]]);
    mj_deleteData(d);
    std::vector<mjf::TorqueLaw *> laws{&l0, &l1};
    mjf::MotionPool pool(panda, ext, std::span<mjf::TorqueLaw *const>(laws));
    std::vector<mjf::Checkpoint> children(1);
    mjf::RolloutResult r;
    mjf::RolloutOutcome o;
    pool.rollout(parent, commands.data(), 7 * T, &T, 1, children, &r, targets.data(), 7 * T,
                 nullptr, nullptr, 0, &o);
    out.status = r.status == mjf::RolloutStatus::kFault ? "fault" : "not fault";
    out.cause = o.cause == mjf::RolloutCause::kFaultNonFinite ? "FAULT_NON_FINITE" : "other";
    out.periods = r.periods, out.index = o.cause_index, out.value = o.cause_value;
    out.ok = r.status == mjf::RolloutStatus::kFault && r.periods == 1 &&
             o.cause == mjf::RolloutCause::kFaultNonFinite && o.cause_index == -1 &&
             o.cause_value == 0.0;
  }
  mj_deleteModel(m);
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  const char *report = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--out") && i + 1 < argc) report = argv[++i];
    else {
      std::fprintf(stderr, "usage: faulty_law [--out <report.json>]\n");
      return 2;
    }
  }
  const struct {
    const char *name, *xml;
    mjf::PandaConfig config;
  } arms[] = {{"panda", MJF_PANDA_XML, mjf::PandaConfig::panda()},
              {"fr3", MJF_FR3_XML, mjf::PandaConfig::fr3()}};
  bool ok = true;
  std::string json = "{\n";
  for (const auto &a : arms) {
    const Arm r = run(a.xml, a.config);
    ok = ok && r.ok;
    std::printf("%-5s MotionPool with a law whose torque is NaN: %s at period %d, %s, %d, %g: %s\n",
                a.name, r.status.c_str(), r.periods, r.cause.c_str(), r.index, r.value,
                r.ok ? "ok" : "FAIL");
    char line[256];
    std::snprintf(line, sizeof line,
                  "  \"%s\": {\"status\": \"%s\", \"periods\": %d, \"cause\": \"%s\", "
                  "\"cause_index\": %d, \"cause_value\": %g, \"ok\": %s},\n",
                  a.name, r.status.c_str(), r.periods, r.cause.c_str(), r.index, r.value,
                  r.ok ? "true" : "false");
    json += line;
  }
  json += std::string("  \"pass\": ") + (ok ? "true" : "false") + "\n}\n";
  if (report) {
    FILE *f = std::fopen(report, "wb");
    if (!f) return 1;
    std::fwrite(json.data(), 1, json.size(), f);
    std::fclose(f);
  }
  std::printf(ok ? "PASS\n" : "FAIL\n");
  return ok ? 0 : 1;
}
