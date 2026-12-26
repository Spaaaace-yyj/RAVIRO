#include "cpu_affinity.hpp"
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace {
void check(bool ok, const char *what) {
  if (!ok) throw std::runtime_error(what);
}
void expect_throw(const std::string &spec, const std::vector<int> &allowed) {
  bool threw = false;
  try {
    (void)resolveCpuAffinity(spec, allowed, {});
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  check(threw, "invalid cpu_affinity was accepted");
}
void expect_eq(const std::vector<int> &got, const std::vector<int> &want,
               const char *what) {
  if (got != want) throw std::runtime_error(what);
}
} // namespace

int main() {
  try {
    std::vector<int> cpus;
    check(parseCpuList("6,7", cpus), "parse 6,7");
    expect_eq(cpus, {6, 7}, "parse 6,7 value");
    check(parseCpuList("6-7", cpus), "parse 6-7");
    expect_eq(cpus, {6, 7}, "parse 6-7 value");
    check(parseCpuList("4-5,7", cpus), "parse 4-5,7");
    expect_eq(cpus, {4, 5, 7}, "parse 4-5,7 value");
    check(parseCpuList("7,7,6", cpus) && cpus.size() == 2, "deduplicate CPUs");
    for (const char *bad : {"", "x", "7-4", "6-", "-6", "6-7-8", "1,"})
      check(!parseCpuList(bad, cpus), bad);

    const std::vector<int> a7z{385, 385, 385, 385, 385, 385, 1024, 1024};
    const std::vector<int> all{0, 1, 2, 3, 4, 5, 6, 7};
    expect_eq(resolveCpuAffinity("auto", all, a7z), {6, 7},
              "auto selects A76 cores");
    expect_eq(resolveCpuAffinity("auto", {0, 6, 7}, a7z), {6, 7},
              "auto respects current affinity");
    expect_eq(resolveCpuAffinity("auto", {0, 1, 2, 3, 4, 5}, a7z), {},
              "auto leaves little-only mask unchanged");
    expect_eq(resolveCpuAffinity("auto", all,
                                {1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000}),
              {}, "uniform capacities are a no-op");
    expect_eq(resolveCpuAffinity("auto", all, {}), {},
              "missing capacities are a no-op");
    expect_eq(resolveCpuAffinity("", all, a7z), {},
              "empty request disables pinning");
    expect_eq(resolveCpuAffinity("6,7", all, {}), {6, 7},
              "explicit CPU list");
    expect_eq(resolveCpuAffinity("6-7", all, {}), {6, 7},
              "explicit CPU range");
    expect_throw("6,x", all);
    expect_throw("6,9", all);
    expect_throw("0", {6, 7});
    expect_throw("auto-", all);
    check(formatCpuList({6, 7}) == "6,7", "format CPU list");

    const auto current = currentThreadCpus();
    check(!current.empty(), "current affinity is readable");
    check(setCurrentThreadAffinity(current), "restoring current affinity");
    check(pinAllThreads(current) >= 1, "pinning all existing threads");
    std::cout << "CPU affinity helper PASS; current CPUs="
              << formatCpuList(current) << "\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "CPU affinity helper FAIL: " << e.what() << "\n";
    return 1;
  }
}
