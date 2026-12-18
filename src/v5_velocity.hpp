// The FCI shim's check for a Panda (robot protocol v5) Move under an external controller with a
// joint velocity generator (#97). libfranka 0.9.2's torque control is that Move: its generator
// returns zeros, which ControlLoop<JointVelocities>::convertMotion low-pass filters against the
// state's dq_d (if cutoff_frequency < 1000) and rate-limits against its dq_d and ddq_d (if
// limit_rate). Per joint, with I = [min(0, dq_d), max(0, dq_d)]:
//   - the filter returns gain * 0 + (1 - gain) * dq_d, gain in (0, 1): in I, rounding included
//     (a product by a factor in [0, 1] rounds to no more than |dq_d|); off, it leaves 0, in I;
//   - the limiter (limitRate) is a chain of subtractions of and divisions by constants,
//     multiplications by kDeltaT > 0 and clamps, each monotone non-decreasing in its input, IEEE
//     rounding included: it maps I into [f(min I), f(max I)].
// So whatever the client's cutoff and limit_rate, a torque control command's dq_c lies, per joint,
// in I or in [f(min I), f(max I)]; any other is a joint velocity generator's. Internal; not
// installed.
#pragma once

#include <array>

namespace mj_franka::fci_v5 {

// The first joint whose dq_c no libfranka 0.9.2 torque control can send from a state with these
// dq_d and ddq_d, or -1.
int torque_only_velocity_outside(const std::array<double, 7> &dq_c,
                                 const std::array<double, 7> &dq_d,
                                 const std::array<double, 7> &ddq_d);

}  // namespace mj_franka::fci_v5
