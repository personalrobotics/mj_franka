// The interpolated joint reference, shared by the simulated controller (Controller::after_step1)
// and the hardware impedance law (hardware.cpp), so both compute it with the same arithmetic.
// Internal: compiled only into this library, with its flags (-ffp-contract=off, no fast-math).
#pragma once

namespace mj_franka {

// Step s (0-based) of an n-step tick: from + (s + 1) / n * (to - from), for the 7 arm joints.
// The caller writes the target itself at the tick's last step (s + 1 == n), so the reference
// ends exactly on it.
inline void ramp(const double *from, const double *to, int s, int n, double *out) {
  const double a = static_cast<double>(s + 1) / n;
  for (int j = 0; j < 7; ++j) out[j] = from[j] + a * (to[j] - from[j]);
}

}  // namespace mj_franka
