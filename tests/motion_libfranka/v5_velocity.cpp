// The FCI shim's Panda torque control check (src/v5_velocity.hpp, issue #97) against libfranka
// 0.9.2's own compiled lowpassFilter and limitRate. Under robot protocol v5, libfranka's torque
// control is a Move with a joint velocity generator returning zeros, which
// ControlLoop<JointVelocities>::convertMotion (src/control_loop.cpp:208-224, reproduced below
// line for line) filters against the state's dq_d and rate-limits against its dq_d and ddq_d.
// Every such command, from any state and with any cutoff_frequency and limit_rate, must be
// accepted (torque_only_velocity_outside == -1): otherwise the shim would refuse a torque control.
//
// The states: per joint, dq_d and ddq_d drawn from zero, the smallest subnormal and tiny values,
// uniform ranges past the limits, and exactly at libfranka's limits (seeded, reproducible). The
// cutoffs: 1e-9, 1e-6, 1e-3, 0.1, 1, 10, 100 (libfranka's default), 500, 999.999999, 1000 (off)
// and 5000 (off), plus one drawn log-uniformly from [1e-9, 2000] per state. limit_rate off and on.
//
// Planted (each must be refused): from rest (dq_d = ddq_d = 0), a joint velocity of 1e-12 on one
// joint; from each state, one joint's velocity a little past the larger end of what torque control
// can send there.
//
// Prints the counts and exits 1 on any failure.
#include <franka/lowpass_filter.h>
#include <franka/rate_limiting.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "../../src/v5_velocity.hpp"

namespace {

using Vec7 = std::array<double, 7>;

struct Rng {  // splitmix64: the same draws on every platform
  std::uint64_t s;
  std::uint64_t next() {
    std::uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
  }
  double unit() { return static_cast<double>(next() >> 11) * 0x1.0p-53; }  // [0, 1)
  double range(double a, double b) { return a + (b - a) * unit(); }
  int pick(int n) { return static_cast<int>(next() % static_cast<std::uint64_t>(n)); }
};

double draw(Rng &r, double limit) {
  switch (r.pick(8)) {
    case 0: return 0.0;
    case 1: return r.pick(2) ? 4.9406564584124654e-324 : -4.9406564584124654e-324;
    case 2: return r.range(-1e-9, 1e-9);
    case 3: return r.pick(2) ? limit : -limit;
    case 4: return (r.pick(2) ? 1 : -1) * std::nextafter(limit, 0.0);
    case 5: return r.range(-3 * limit, 3 * limit);
    default: return r.range(-1.1 * limit, 1.1 * limit);
  }
}

// ControlLoop<JointVelocities>::convertMotion for the zero generator.
Vec7 torque_only(const Vec7 &dq_d, const Vec7 &ddq_d, double cutoff, bool limit_rate) {
  Vec7 dq_c{};  // motion.dq: torque control's generator returns zeros
  if (cutoff < franka::kMaxCutoffFrequency) {
    for (size_t i = 0; i < 7; i++)
      dq_c[i] = franka::lowpassFilter(franka::kDeltaT, dq_c[i], dq_d[i], cutoff);
  }
  if (limit_rate)
    dq_c = franka::limitRate(franka::kMaxJointVelocity, franka::kMaxJointAcceleration,
                             franka::kMaxJointJerk, dq_c, dq_d, ddq_d);
  return dq_c;
}

}  // namespace

int main() {
  using mj_franka::fci_v5::torque_only_velocity_outside;
  const double fixed[] = {1e-9, 1e-6, 1e-3, 0.1, 1.0, 10.0, 100.0, 500.0, 999.999999, 1000.0,
                          5000.0};
  constexpr int kStates = 200000;
  Rng rng{97};
  long accepted = 0, refused = 0, planted = 0, caught = 0, filtered = 0, limited = 0;
  for (int n = 0; n < kStates; ++n) {
    Vec7 dq_d, ddq_d;
    for (int j = 0; j < 7; ++j) {
      dq_d[j] = draw(rng, franka::kMaxJointVelocity[j]);
      ddq_d[j] = draw(rng, franka::kMaxJointAcceleration[j]);
    }
    const double drawn = std::exp(rng.range(std::log(1e-9), std::log(2000.0)));
    for (int c = 0; c < 12; ++c) {
      const double cutoff = c < 11 ? fixed[c] : drawn;
      for (bool limit_rate : {false, true}) {
        const Vec7 dq_c = torque_only(dq_d, ddq_d, cutoff, limit_rate);
        const int j = torque_only_velocity_outside(dq_c, dq_d, ddq_d);
        if (j < 0) {
          ++accepted;
        } else if (++refused <= 5) {
          std::printf("FAIL torque control refused: joint %d, dq_c %.17g, dq_d %.17g, ddq_d %.17g, "
                      "cutoff %.17g, limit_rate %d\n",
                      j, dq_c[j], dq_d[j], ddq_d[j], cutoff, limit_rate);
        }
        filtered += cutoff < franka::kMaxCutoffFrequency;
        limited += limit_rate;
      }
    }
    // Planted: one joint a little past the larger end of what torque control can send here.
    const int j = rng.pick(7);
    Vec7 lo, hi;
    for (int k = 0; k < 7; ++k) lo[k] = std::min(0.0, dq_d[k]), hi[k] = std::max(0.0, dq_d[k]);
    const auto f = [&](const Vec7 &v) {
      return franka::limitRate(franka::kMaxJointVelocity, franka::kMaxJointAcceleration,
                               franka::kMaxJointJerk, v, dq_d, ddq_d);
    };
    const double top = std::max({hi[j], f(lo)[j], f(hi)[j]});
    Vec7 off{};
    off[j] = top + std::max(1e-9, 1e-9 * std::abs(top));
    ++planted;
    caught += torque_only_velocity_outside(off, dq_d, ddq_d) == j;
  }
  for (int j = 0; j < 7; ++j) {  // from rest: 1e-12 rad/s
    Vec7 off{};
    off[j] = 1e-12;
    ++planted;
    caught += torque_only_velocity_outside(off, Vec7{}, Vec7{}) == j;
  }
  std::printf("torque control commands from %d states x 12 cutoffs x limit_rate off/on: %ld "
              "accepted, %ld refused (%ld filtered, %ld rate-limited)\n",
              kStates, accepted, refused, filtered, limited);
  std::printf("planted velocities torque control cannot send: %ld of %ld refused\n", caught,
              planted);
  const bool ok = refused == 0 && caught == planted;
  std::printf("%s\n", ok ? "PASS: every command libfranka 0.9.2's torque control can send is "
                           "accepted, and every planted one refused"
                         : "FAIL");
  return ok ? 0 : 1;
}
