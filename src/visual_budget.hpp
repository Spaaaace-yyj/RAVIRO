#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace raviro {
// Timestamp-based policy; used only by the ordered estimator worker.
// Does not modify timestamps, IMU processing or the hard stale deadline.
struct VisualBudget {
  static constexpr int64_t front_period = 65000000; // target ~15 Hz if feasible
  static constexpr int64_t front_absent = 200000000;
  int64_t last_front = -1, last_down = -1;
  double front_ms = 45., down_ms = 20.;
  void reset() { *this = VisualBudget{}; }
  bool frontDue(int64_t stamp) const {
    return last_front < 0 || stamp-last_front >= front_period;
  }
  bool coalesce(int64_t stamp, bool superseded) const {
    return superseded && !frontDue(stamp);
  }
  int64_t downPeriod(int64_t stamp, int64_t nominal, bool pending_front) const {
    if (!pending_front && (last_front < 0 || stamp-last_front > front_absent))
      return nominal; // independent down fallback
    // Reserve front service plus 15% of wall time for IMU/other callbacks.
    // Lower bound keeps down from being starved by an EWMA spike.
    const double share=std::clamp(.85-front_ms/65., .12, .55);
    const auto adaptive=static_cast<int64_t>(std::clamp(down_ms/share, 0., 170.)*1e6);
    return std::max(nominal,adaptive);
  }
  bool allowDown(int64_t stamp, int64_t nominal, bool pending_front,
                 bool same_pair, bool front_good, bool lag_pressure) const {
    if(last_down < 0) return !(pending_front && !same_pair && frontDue(stamp));
    const auto age=stamp-last_down;
    if(age<nominal) return false;
    // If front geometry has failed, guarantee opportunities for independent
    // visual recovery rather than interpreting image arrival as healthy.
    if(!front_good && age>=150000000) return true;
    if(age<downPeriod(stamp,nominal,pending_front)) return false;
    // Skip the competing down job, not the due front pair. Bound starvation.
    if(!same_pair && pending_front && (frontDue(stamp) || lag_pressure) && age<200000000)
      return false;
    return true;
  }
  void observe(int64_t stamp, bool front, bool down, double ms) {
    if(front) last_front=stamp;
    if(down) last_down=stamp;
    if(!std::isfinite(ms) || ms<0.) return;
    // A combined batch cannot be attributed to a single camera.
    if(front && !down) front_ms=.85*front_ms+.15*ms;
    else if(down && !front) down_ms=.85*down_ms+.15*ms;
  }
};
} // namespace raviro
