// Process and thread probes for the Python/native gap study (bench/pygap/README.md). Linux only;
// elsewhere every probe reads zero. Read between timed repetitions, never inside one.
#pragma once

#include <dirent.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>
#include <string>
#include <vector>

namespace pygap {

// Every thread of this process except the caller: on-CPU and run-queue nanoseconds (schedstat),
// and the CPUs they last ran on.
struct Threads {
  long long run_ns = 0, wait_ns = 0;
  int count = 0;
  std::set<int> cpus;
};

inline Threads threads() {
  Threads t;
#ifdef __linux__
  const long self = syscall(SYS_gettid);
  DIR *dir = opendir("/proc/self/task");
  if (!dir) return t;
  while (dirent *e = readdir(dir)) {
    if (e->d_name[0] == '.') continue;
    ++t.count;
    if (std::atol(e->d_name) == self) continue;
    const std::string base = std::string("/proc/self/task/") + e->d_name;
    if (FILE *f = std::fopen((base + "/schedstat").c_str(), "r")) {
      long long run = 0, wait = 0;
      if (std::fscanf(f, "%lld %lld", &run, &wait) == 2) t.run_ns += run, t.wait_ns += wait;
      std::fclose(f);
    }
    if (FILE *f = std::fopen((base + "/stat").c_str(), "r")) {
      char buf[2048];
      const size_t n = std::fread(buf, 1, sizeof buf - 1, f);
      buf[n] = 0;
      std::fclose(f);
      // Field 39 (processor), counted after the ")" that ends field 2.
      const char *p = std::strrchr(buf, ')');
      for (int field = 2; p && field < 39; ++field) p = std::strchr(p + 1, ' ');
      if (p) t.cpus.insert(std::atoi(p + 1));
    }
  }
  closedir(dir);
#endif
  return t;
}

// The calling thread's own on-CPU and run-queue nanoseconds and its current CPU: at 1 worker a
// pool runs its candidates here.
struct Self {
  long long run_ns = 0, wait_ns = 0;
  int cpu = -1;
};

inline Self self() {
  Self s;
#ifdef __linux__
  if (FILE *f = std::fopen("/proc/thread-self/schedstat", "r")) {
    if (std::fscanf(f, "%lld %lld", &s.run_ns, &s.wait_ns) != 2) s.run_ns = s.wait_ns = 0;
    std::fclose(f);
  }
  s.cpu = sched_getcpu();
#endif
  return s;
}

// The mean of the kernel's average-frequency readout (kHz) over the given CPUs, or 0.
inline long avg_freq_khz(const std::set<int> &cpus) {
  long sum = 0, n = 0;
  for (int c : cpus) {
    const std::string p =
        "/sys/devices/system/cpu/cpu" + std::to_string(c) + "/cpufreq/cpuinfo_avg_freq";
    if (FILE *f = std::fopen(p.c_str(), "r")) {
      long v = 0;
      if (std::fscanf(f, "%ld", &v) == 1) sum += v, ++n;
      std::fclose(f);
    }
  }
  return n ? sum / n : 0;
}

inline unsigned mxcsr() {
#if defined(__x86_64__)
  return __builtin_ia32_stmxcsr();
#else
  return 0;
#endif
}

inline std::string affinity() {
#ifdef __linux__
  cpu_set_t s;
  CPU_ZERO(&s);
  if (sched_getaffinity(0, sizeof s, &s)) return "";
  std::string out;
  for (int c = 0; c < CPU_SETSIZE; ++c)
    if (CPU_ISSET(c, &s)) out += (out.empty() ? "" : ",") + std::to_string(c);
  return out;
#else
  return "";
#endif
}

// Shared objects mapped into this process, by path.
inline std::vector<std::string> libraries() {
  std::set<std::string> libs;
  if (FILE *f = std::fopen("/proc/self/maps", "r")) {
    char line[4096];
    while (std::fgets(line, sizeof line, f)) {
      const char *p = std::strchr(line, '/');
      if (!p || !std::strstr(p, ".so")) continue;
      std::string s(p);
      while (!s.empty() && (s.back() == '\n' || s.back() == ' ')) s.pop_back();
      libs.insert(s);
    }
    std::fclose(f);
  }
  return {libs.begin(), libs.end()};
}

}  // namespace pygap
