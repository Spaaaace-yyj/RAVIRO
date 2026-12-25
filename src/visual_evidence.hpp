#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <unordered_map>
namespace raviro {
// Only committed, innovation-gated observations are entered. Separate
// health accounting from the actual state/covariance update.
struct VisualEvidence {
  static constexpr double horizon=.12;
  static constexpr size_t capacity=1024;
  std::unordered_map<uint64_t,double> latest;
  void prune(double now) {
    for(auto it=latest.begin();it!=latest.end();)
      if(now-it->second>horizon+1e-9) it=latest.erase(it);
      else ++it;
  }
  void admit(uint64_t id,double stamp,double now) {
    if(!std::isfinite(stamp)||stamp>now+1e-9||now-stamp>.05+1e-9) return;
    prune(now);
    auto it=latest.find(id);
    if(it!=latest.end()) { it->second=std::max(it->second,stamp); return; }
    if(latest.size()>=capacity) return;
    latest.emplace(id,stamp);
  }
  // Report the newest actual observation, not the current IMU/batch time.
  double qualified(double now) {
    prune(now);
    if(latest.size()<5) return -100.;
    double newest=-100.;
    for(const auto &entry:latest) newest=std::max(newest,entry.second);
    return newest;
  }
};
} // namespace raviro
