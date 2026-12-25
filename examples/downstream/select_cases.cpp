// Selection natively, against the installed package (docs/outcomes.md, "Selection"):
// mj_franka::eligible, rank and select on cases read from stdin, one per line, printed one line
// each. tests/test_selection.py writes the cases from real batches and compares these lines with
// RolloutBatch.eligible, rank and select in Python.
//
//   select_cases < cases.txt
//
// A case: n, maximize (0 or 1), then "D" (eligible by default), "S <bits>" (by a set of
// statuses, bit s for status s) or "M" with n 0/1 values (a mask), then n statuses, n ids and n
// scores (strtod's syntax: hexadecimal, inf, nan). Printed: "eligible <n 0/1> rank <k indices>
// select <index or -1>". A case the native code refuses prints "refused <the message>".
#include <mj_franka/rollout.hpp>
#include <mj_franka/select.hpp>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mjf = mj_franka;

int main() {
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.empty()) continue;
    std::istringstream in(line);
    size_t n = 0;
    int maximize = 0;
    std::string kind;
    in >> n >> maximize >> kind;
    unsigned bits = 0;
    std::unique_ptr<bool[]> ok(new bool[n + 1]);
    if (kind == "S") {
      in >> bits;
    } else if (kind == "M") {
      for (size_t i = 0; i < n; ++i) {
        int b = 0;
        in >> b;
        ok[i] = b != 0;
      }
    }
    std::vector<mjf::RolloutResult> results(n);
    for (auto &r : results) {
      int s = 0;
      in >> s;
      r.status = mjf::RolloutStatus(s);
    }
    std::vector<std::int64_t> ids(n);
    for (auto &id : ids) in >> id;
    std::vector<double> scores(n);
    for (auto &s : scores) {
      std::string word;
      in >> word;
      s = std::strtod(word.c_str(), nullptr);
    }
    if (!in) {
      std::fprintf(stderr, "a malformed case: %s\n", line.c_str());
      return 2;
    }
    try {
      if (kind == "S") mjf::eligible(results, {ok.get(), n}, bits);
      if (kind == "D") mjf::eligible(results, {ok.get(), n});
      std::vector<int> order(n);
      const int k = mjf::rank(scores, ids, {ok.get(), n}, order, maximize != 0);
      const int best = mjf::select(scores, ids, {ok.get(), n}, maximize != 0);
      std::printf("eligible");
      for (size_t i = 0; i < n; ++i) std::printf(" %d", ok[i] ? 1 : 0);
      std::printf(" rank");
      for (int i = 0; i < k; ++i) std::printf(" %d", order[i]);
      std::printf(" select %d\n", best);
    } catch (const std::invalid_argument &e) {
      std::printf("refused %s\n", e.what());
    }
  }
  return 0;
}
