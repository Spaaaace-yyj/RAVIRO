#pragma once
// Linux CPU selection for the RAVIRO node process.
//
// The A7Z is heterogeneous (2 x Cortex-A76 + 6 x Cortex-A55).  A bursty
// vision worker that sleeps between image batches is commonly placed on an
// A55 after wake-up: the same work is about 2.7x slower there than on an A76.
// Pinning the node process to the highest-capacity CPUs keeps its estimator,
// callbacks and OpenCV helpers off the little cores; the little cores stay
// available to the camera driver, recorder and planner.  Selection is explicit,
// logged and rollbackable:
//   compute.cpu_affinity: ""     -> disabled (unchanged behaviour)
//   compute.cpu_affinity: "auto" -> highest-capacity CPUs in the current mask
//   compute.cpu_affinity: "6,7"  -> explicit CPU list / ranges
#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <fstream>
#include <sched.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace raviro {

inline bool parseCpuList(const std::string &text, std::vector<int> &cpus) {
  cpus.clear();
  if (text.empty() || text.front() == ',' || text.back() == ',' ||
      text.find(",,") != std::string::npos)
    return false;
  std::stringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ',')) {
    if (item.empty()) return false;
    const auto dash = item.find('-');
    auto parse = [](const std::string &part, int &value) {
      if (part.empty()) return false;
      char *end = nullptr;
      errno = 0;
      const long parsed = std::strtol(part.c_str(), &end, 10);
      if (errno || !end || *end != '\0' || parsed < 0 ||
          parsed >= CPU_SETSIZE)
        return false;
      value = int(parsed);
      return true;
    };
    int first = -1, last = -1;
    if (dash == std::string::npos) {
      if (!parse(item, first)) return false;
      cpus.push_back(first);
    } else {
      if (item.find('-', dash + 1) != std::string::npos ||
          !parse(item.substr(0, dash), first) ||
          !parse(item.substr(dash + 1), last) || first > last)
        return false;
      for (int cpu = first; cpu <= last; ++cpu) cpus.push_back(cpu);
    }
  }
  std::sort(cpus.begin(), cpus.end());
  cpus.erase(std::unique(cpus.begin(), cpus.end()), cpus.end());
  return !cpus.empty();
}

inline std::string formatCpuList(const std::vector<int> &cpus) {
  std::ostringstream out;
  for (size_t i = 0; i < cpus.size(); ++i) {
    if (i) out << ',';
    out << cpus[i];
  }
  return out.str();
}

// Affinity mask currently allowed for this thread (container/cpuset aware).
inline std::vector<int> currentThreadCpus() {
  std::vector<int> cpus;
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(0, sizeof(set), &set) != 0) return cpus;
  for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu)
    if (CPU_ISSET(cpu, &set)) cpus.push_back(cpu);
  return cpus;
}

// Per-CPU capacity from the kernel's EAS/CPU-capacity model.  Returns an empty
// vector when the files are absent (e.g. uniform x86 machines); callers must
// then leave affinity unchanged.
inline std::vector<int> readCpuCapacities(int cpu_count) {
  std::vector<int> capacities;
  if (cpu_count <= 0) return capacities;
  capacities.reserve(size_t(cpu_count));
  for (int cpu = 0; cpu < cpu_count; ++cpu) {
    std::ifstream file("/sys/devices/system/cpu/cpu" + std::to_string(cpu) +
                       "/cpu_capacity");
    int capacity = 0;
    if (!(file >> capacity) || capacity <= 0) return {};
    capacities.push_back(capacity);
  }
  return capacities;
}

// Resolve the requested specification to a CPU list.  Explicit lists must be
// available to the process; "auto" selects the highest-capacity CPUs within
// the current affinity mask.  Returns an empty list to mean "leave unchanged".
inline std::vector<int> resolveCpuAffinity(const std::string &request,
                                           const std::vector<int> &allowed,
                                           const std::vector<int> &capacities) {
  if (request.empty()) return {};
  if (request == "auto") {
    if (allowed.empty() || capacities.empty()) return {};
    int best = 0;
    for (int cpu : allowed)
      if (cpu < int(capacities.size())) best = std::max(best, capacities[cpu]);
    if (best <= 0) return {};
    std::vector<int> selected;
    for (int cpu : allowed)
      if (cpu < int(capacities.size()) && capacities[cpu] == best)
        selected.push_back(cpu);
    // Uniform capacities (or all allowed CPUs are already the fastest) need
    // no pinning; keeping the mask unchanged is a true no-op.
    if (selected.empty() || selected.size() == allowed.size()) return {};
    return selected;
  }
  std::vector<int> requested;
  if (!parseCpuList(request, requested))
    throw std::invalid_argument(
        "compute.cpu_affinity must be 'auto' or a CPU list like 6,7");
  std::vector<int> selected;
  for (int cpu : requested)
    if (std::find(allowed.begin(), allowed.end(), cpu) != allowed.end())
      selected.push_back(cpu);
  if (selected.empty())
    throw std::invalid_argument(
        "compute.cpu_affinity: no requested CPU is available to this process");
  if (selected.size() != requested.size())
    throw std::invalid_argument(
        "compute.cpu_affinity: requested CPUs are outside the current affinity mask");
  return selected;
}

// Pin the calling thread.  Threads it creates afterwards inherit the mask on
// Linux.
inline bool setCurrentThreadAffinity(const std::vector<int> &cpus) {
  if (cpus.empty()) return false;
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int cpu : cpus) {
    if (cpu < 0 || cpu >= CPU_SETSIZE) return false;
    CPU_SET(cpu, &set);
  }
  return sched_setaffinity(0, sizeof(set), &set) == 0;
}

// Pin every thread that already exists in this process (DDS/rclcpp threads
// created before the parameter was applied).  Later threads inherit from their
// creator, so pinning the existing set plus the main thread is sufficient.
inline int pinAllThreads(const std::vector<int> &cpus) {
  if (cpus.empty()) return 0;
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int cpu : cpus) {
    if (cpu < 0 || cpu >= CPU_SETSIZE) return 0;
    CPU_SET(cpu, &set);
  }
  int pinned = 0;
  DIR *dir = opendir("/proc/self/task");
  if (!dir) return 0;
  while (dirent *entry = readdir(dir)) {
    char *end = nullptr;
    const long tid = std::strtol(entry->d_name, &end, 10);
    if (!end || *end != '\0' || tid <= 0) continue;
    if (sched_setaffinity(pid_t(tid), sizeof(set), &set) == 0) ++pinned;
  }
  closedir(dir);
  return pinned;
}

} // namespace raviro
