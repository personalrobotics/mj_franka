#include "mj_franka/select.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace mj_franka {

namespace {

void check_sizes(std::span<const double> scores, std::span<const std::int64_t> ids,
                 std::span<const bool> eligible) {
  const size_t n = scores.size();
  if (!ids.empty() && ids.size() != n)
    throw std::invalid_argument("ids must have one entry per score (" + std::to_string(n) + ")");
  if (!eligible.empty() && eligible.size() != n)
    throw std::invalid_argument("eligible must have one entry per score (" + std::to_string(n) +
                                ")");
}

// Whether candidate a ranks before candidate b: the better score, then the lower id, then the
// lower index. Scores compare with < and ==, so -0.0 and 0.0 are equal.
struct Before {
  std::span<const double> scores;
  std::span<const std::int64_t> ids;
  bool maximize;
  bool operator()(int a, int b) const {
    const double sa = scores[a], sb = scores[b];
    if (sa != sb) return maximize ? sa > sb : sa < sb;
    const std::int64_t ia = ids.empty() ? a : ids[a], ib = ids.empty() ? b : ids[b];
    if (ia != ib) return ia < ib;
    return a < b;
  }
};

bool candidate(std::span<const double> scores, std::span<const bool> eligible, size_t i) {
  return (eligible.empty() || eligible[i]) && std::isfinite(scores[i]);
}

}  // namespace

void eligible(std::span<const RolloutResult> results, std::span<bool> out, StatusSet accept) {
  if (out.size() != results.size())
    throw std::invalid_argument("out must have one entry per result (" +
                                std::to_string(results.size()) + ")");
  for (size_t i = 0; i < results.size(); ++i) {
    const unsigned s = unsigned(results[i].status);  // no status lies outside the set's bits
    out[i] = s < 32 && (accept & (1u << s)) != 0;
  }
}

int rank(std::span<const double> scores, std::span<const std::int64_t> ids,
         std::span<const bool> eligible, std::span<int> out, bool maximize) {
  check_sizes(scores, ids, eligible);
  if (out.size() < scores.size())
    throw std::invalid_argument("out must have at least one entry per score (" +
                                std::to_string(scores.size()) + ")");
  int k = 0;
  for (size_t i = 0; i < scores.size(); ++i)
    if (candidate(scores, eligible, i)) out[k++] = int(i);
  std::sort(out.begin(), out.begin() + k, Before{scores, ids, maximize});
  return k;
}

int select(std::span<const double> scores, std::span<const std::int64_t> ids,
           std::span<const bool> eligible, bool maximize) {
  check_sizes(scores, ids, eligible);
  const Before before{scores, ids, maximize};
  int best = -1;
  for (size_t i = 0; i < scores.size(); ++i)
    if (candidate(scores, eligible, i) && (best < 0 || before(int(i), best))) best = int(i);
  return best;
}

}  // namespace mj_franka
