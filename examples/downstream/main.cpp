// Headless: load a model with a Panda, optionally restore a world state (float64,
// mjSTATE_INTEGRATION), hold the arm's posture for 50 ticks, then step joint 7's target by +0.1
// rad and hold it for 50 more; write qpos after every tick (float64, ticks x nq) to <out>.
// The controller is the default PandaConfig with a 120 N total grasp, which needs a model with a
// 2 ms timestep (5 physics steps per 10 ms tick) and finger motors that reach 60 N each.
//
//   hold_and_step <model.mjb|model.xml> <out> [<state>]
#include <mj_franka/controller.hpp>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

int main(int argc, char **argv) {
  if (argc != 3 && argc != 4) {
    std::fprintf(stderr, "usage: hold_and_step <model> <out> [<state>]\n");
    return 2;
  }
  const std::string path = argv[1];
  char err[1000] = "";
  mjModel *m = path.ends_with(".mjb") ? mj_loadModel(path.c_str(), nullptr)
                                      : mj_loadXML(path.c_str(), nullptr, err, sizeof(err));
  if (!m) {
    std::fprintf(stderr, "cannot load %s: %s\n", path.c_str(), err);
    return 1;
  }
  mjData *d = mj_makeData(m);
  if (argc == 4) {
    std::vector<double> state(mj_stateSize(m, mjSTATE_INTEGRATION));
    std::ifstream in(argv[3], std::ios::binary);
    in.read(reinterpret_cast<char *>(state.data()), state.size() * sizeof(double));
    if (!in) {
      std::fprintf(stderr, "cannot read a world state from %s\n", argv[3]);
      return 1;
    }
    mj_setState(m, d, state.data(), mjSTATE_INTEGRATION);
  }
  mj_forward(m, d);
  mj_franka::PandaConfig config;
  config.grasp_force = 120.0;  // N, total
  const mj_franka::PandaModel panda(m, config);
  mj_franka::Controller controller(panda);
  double q[7];
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
  controller.reset(q);
  std::ofstream out(argv[2], std::ios::binary);
  for (int k = 0; k < 100; ++k) {
    if (k == 50) q[6] += 0.1;
    const auto &r = controller.tick(d, q);
    controller.limit_use(d);
    out.write(reinterpret_cast<const char *>(d->qpos), m->nq * sizeof(double));
    if (r.reflex) {
      std::fprintf(stderr, "reflex at tick %d\n", k + 1);
      break;
    }
  }
  std::printf("wrote 100 ticks of qpos (nq %lld) to %s\n", static_cast<long long>(m->nq), argv[2]);
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
