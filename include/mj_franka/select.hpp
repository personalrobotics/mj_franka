// Selection over a batch's scores (docs/outcomes.md, "Selection", #101): which candidates are
// eligible, their order by score, and the best one. Python's RolloutBatch.eligible, rank and
// select call these.
#pragma once

#include <cstdint>
#include <span>

#include "mj_franka/rollout.hpp"

namespace mj_franka {

// A set of statuses: bit int(s) set for each status s in it.
using StatusSet = unsigned;
constexpr StatusSet status_bit(RolloutStatus s) { return 1u << unsigned(s); }
// Eligible unless the caller says otherwise: complete or finished.
inline constexpr StatusSet kEligibleByDefault =
    status_bit(RolloutStatus::kComplete) | status_bit(RolloutStatus::kFinished);

// out[i] is whether results[i].status is in accept. out has results.size() entries.
// std::invalid_argument for another size.
void eligible(std::span<const RolloutResult> results, std::span<bool> out,
              StatusSet accept = kEligibleByDefault);

// The eligible candidates whose scores are finite, best first, written to out[0, k); returns k.
// n = scores.size(). Best is the lowest score, or with maximize the highest; equal scores (-0.0
// equals 0.0) go to the lower id, then the lower index. ids has n entries (distinct, as a batch's
// ids are) or none, which uses the index; eligible has n entries or none, which makes every
// candidate eligible. out has at least n entries. std::invalid_argument for another size. Does
// not allocate.
int rank(std::span<const double> scores, std::span<const std::int64_t> ids,
         std::span<const bool> eligible, std::span<int> out, bool maximize = false);

// rank(...)'s first index, or -1 if no candidate is eligible with a finite score (or n = 0). The
// same arguments without out; does not allocate.
int select(std::span<const double> scores, std::span<const std::int64_t> ids,
           std::span<const bool> eligible, bool maximize = false);

}  // namespace mj_franka
