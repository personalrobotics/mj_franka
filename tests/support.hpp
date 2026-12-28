// Test support: .npy reading, the frozen reference's files, and mj_assembly's task judgement.
//
// The judgement (contacts, peg_in_hole, slip and judge's task checks) is copied from mj_assembly's
// planner/arm.hpp at the pinned commit (reference/pin.json). It is the task's, not the library's:
// the tests compose it with the library's controller to reproduce the reference's verdicts.
#pragma once

#include <mujoco/mujoco.h>

#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mjf_test {

// A C-order <f8 or <i4 .npy file.
struct Array {
  std::vector<size_t> shape;
  std::vector<double> f8;
  std::vector<int> i4;
  size_t size() const {
    size_t n = 1;
    for (size_t s : shape) n *= s;
    return n;
  }
};

inline Array read_npy(const std::string &path) {
  std::ifstream f(path, std::ios::binary);
  char magic[8];
  std::uint16_t n = 0;
  f.read(magic, 8);
  f.read(reinterpret_cast<char *>(&n), 2);
  std::string h(n, '\0');
  f.read(h.data(), n);
  if (!f || std::memcmp(magic, "\x93NUMPY\x01\x00", 8) != 0 ||
      h.find("'fortran_order': False") == std::string::npos)
    throw std::runtime_error("not a C-order .npy: " + path);
  Array a;
  const size_t l = h.find('(') + 1, r = h.find(')');
  std::istringstream dims(h.substr(l, r - l));
  std::string tok;
  while (std::getline(dims, tok, ','))
    if (tok.find_first_not_of(' ') != std::string::npos) a.shape.push_back(std::stoul(tok));
  if (h.find("'<f8'") != std::string::npos) {
    a.f8.resize(a.size());
    f.read(reinterpret_cast<char *>(a.f8.data()), a.size() * 8);
  } else if (h.find("'<i4'") != std::string::npos) {
    a.i4.resize(a.size());
    f.read(reinterpret_cast<char *>(a.i4.data()), a.size() * 4);
  } else {
    throw std::runtime_error("unsupported dtype: " + path);
  }
  if (!f) throw std::runtime_error("truncated " + path);
  return a;
}

// assembly.scene: "key v1 v2 ..." lines (mj_assembly planner/export.py).
inline std::map<std::string, std::vector<double>> read_scene(const std::string &path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::map<std::string, std::vector<double>> out;
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream in(line);
    std::string key, tok;
    in >> key;
    if (key == "mjb" || key == "ssik") continue;
    std::vector<double> v;
    while (in >> tok) v.push_back(std::strtod(tok.c_str(), nullptr));
    out[key] = std::move(v);
  }
  return out;
}

// The scene's model, or null after printing the path and MuJoCo's reason to stderr: mj_loadModel
// returns null for a missing, corrupt or other-version file and reports why as a warning.
inline mjModel *load_model(const std::string &path) {
  static std::string reason;
  reason.clear();
  void (*previous)(const char *) = mju_user_warning;
  mju_user_warning = [](const char *msg) { reason = msg; };
  mjModel *m = mj_loadModel(path.c_str(), nullptr);
  mju_user_warning = previous;
  if (!m)
    std::fprintf(stderr, "FAIL: cannot load %s: %s\n", path.c_str(),
                 reason.empty() ? "no reason given" : reason.c_str());
  return m;
}

// mj_assembly's verdict codes and names (arm.hpp's Verdict).
enum Verdict { kOk = 0, kNoIk, kReflex, kPenetration, kForce, kRobotFixture, kGraspLost, kLimit,
               kBounds, kUnfinished };
inline const char *verdict_name(int v) {
  static const char *names[] = {"ok",    "no_ik",         "reflex",     "penetration", "force",
                                "robot_fixture", "grasp_lost", "limit", "bounds", "unfinished"};
  return names[v];
}

// The task's per-tick checks after the controller's: penetration, net fixture force,
// robot-fixture contact and grasp slip (arm.hpp: contacts, slip, judge).
class AssemblyJudge {
 public:
  AssemblyJudge(const mjModel *m, const std::map<std::string, std::vector<double>> &k) : m_(m) {
    auto one = [&](const char *key) { return static_cast<int>(k.at(key).at(0)); };
    grasp_site_ = one("grasp_site"), peg_body_ = one("peg_body"), hole_body_ = one("hole_body");
    peg_base_site_ = one("peg_base_site");
    hand_.assign(m->nbody, false), robot_.assign(m->nbody, false);
    for (double b : k.at("hand_bodies")) hand_[static_cast<int>(b)] = true;
    for (double b : k.at("robot_bodies")) robot_[static_cast<int>(b)] = true;
    for (int i = 0; i < 3; ++i) {
      hole_p_[i] = k.at("hole_pos")[i];
      peg_grasp_[i] = k.at("peg_grasp")[i];
      slip0_[i] = k.at("slip0")[i];
      for (int j = 0; j < 3; ++j) hole_R_(i, j) = k.at("hole_rot")[3 * i + j];
    }
    max_penetration_ = k.at("max_penetration")[0];
    max_force_ = k.at("max_force")[0];
    grasp_lost_ = k.at("grasp_lost")[0];
  }

  struct Contacts {
    double peg_hole = 0, fixture_force = 0, penetration = 0;
    bool robot_fixture = false;
  };
  Contacts contacts(const mjData *d) const {
    Contacts c;
    double fixture[3] = {0, 0, 0}, f[6];
    for (int i = 0; i < d->ncon; ++i) {
      const mjContact &con = d->contact[i];
      const int b1 = m_->geom_bodyid[con.geom1], b2 = m_->geom_bodyid[con.geom2];
      mj_contactForce(m_, d, i, f);
      if (b1 == peg_body_ || b2 == peg_body_) {
        const int other = b1 == peg_body_ ? b2 : b1;
        if (!hand_[other]) {
          c.penetration = std::max(c.penetration, -con.dist);
          if (other == hole_body_) c.peg_hole += f[0];
          for (int r = 0; r < 3; ++r) {
            double v = 0;
            for (int q = 0; q < 3; ++q) v += con.frame[3 * q + r] * f[q];
            fixture[r] += b2 == peg_body_ ? v : -v;
          }
        }
      } else if (robot_[b1] || robot_[b2]) {
        c.robot_fixture = true;
      }
    }
    c.fixture_force =
        std::sqrt(fixture[0] * fixture[0] + fixture[1] * fixture[1] + fixture[2] * fixture[2]);
    return c;
  }
  double slip(const mjData *d) const {
    Eigen::Matrix3d G, P;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        G(i, j) = d->site_xmat[9 * grasp_site_ + 3 * i + j];
        P(i, j) = d->xmat[9 * peg_body_ + 3 * i + j];
      }
    const mjtNum *g = d->site_xpos + 3 * grasp_site_, *p = d->xpos + 3 * peg_body_;
    const Eigen::Vector3d point =
        Eigen::Vector3d(p[0], p[1], p[2]) + P * peg_grasp_ - Eigen::Vector3d(g[0], g[1], g[2]);
    return (G.transpose() * point - slip0_).norm();
  }
  // 0 if the tick passes the task's checks, else the verdict.
  int operator()(const mjData *d) const {
    const Contacts c = contacts(d);
    if (c.penetration > max_penetration_) return kPenetration;
    if (c.fixture_force > max_force_) return kForce;
    if (c.robot_fixture) return kRobotFixture;
    if (slip(d) > grasp_lost_) return kGraspLost;
    return kOk;
  }

 private:
  const mjModel *m_;
  int grasp_site_, peg_body_, hole_body_, peg_base_site_;
  std::vector<bool> hand_, robot_;
  Eigen::Matrix3d hole_R_;
  Eigen::Vector3d hole_p_, peg_grasp_, slip0_;
  double max_penetration_, max_force_, grasp_lost_;
};

// mj_assembly's 48 controller scalars after the integration state, and the library's 36.
//   assembly: command_q 7 | commanded TCP pose 12 | last_tau 7 | reflex 1 | previous targets 21
//   library:  command_q 7 | last_tau 7 | reflex 1 | previous targets 21
inline void assembly_to_library(const double *a, double *l) {
  std::copy(a, a + 7, l);
  std::copy(a + 19, a + 48, l + 7);
}
inline bool library_matches_assembly(const double *l, const double *a) {
  return std::memcmp(l, a, 7 * 8) == 0 && std::memcmp(l + 7, a + 19, 29 * 8) == 0;
}

}  // namespace mjf_test
