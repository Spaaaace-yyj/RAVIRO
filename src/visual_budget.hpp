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

namespace raviro {
// P26-P: budget both streams before the queue becomes overloaded. Deadlines
// are in sensor time, cost estimates are in wall time. A missed slot is not
// accumulated as a debt (which would create a burst). Preserve hard lag cap
// outside this policy. No image is treated as a fusion update.
struct BalancedVisualBudget {
  static constexpr int64_t ms=1000000;
  int64_t last_front=-1,last_down=-1,next_front=-1,next_down=-1;
  double front_ms=45.,down_ms=20.;
  // Visual service budget per second, including the ~10 ms callback reserve
  // per front batch.  Default 820 ms/s leaves about 18% wall time for IMU,
  // ingress and reporting; configurable for platform A/B tests.
  double duty_ms=820.;
  void reset(){const double d=duty_ms;*this=BalancedVisualBudget{};duty_ms=d;}
  bool frontDue(int64_t stamp)const{return next_front<0||stamp+2*ms>=next_front;}
  bool downDue(int64_t stamp)const{return next_down<0||stamp+2*ms>=next_down;}
  bool frontPresent(int64_t stamp,bool pending)const{
    return pending||(last_front>=0 && stamp-last_front<250*ms);
  }
  // Reserve useful down cadence first. Budget is intentionally conservative:
  // actual rates depend on input cadence, backlog, hardware and geometry.
  double downRate(int64_t stamp,int64_t nominal,bool pending)const{
    const double target=1000./std::max(50.,double(nominal)/ms);
    if(!frontPresent(stamp,pending))return target;
    const double feasible=(duty_ms-10.*front_ms)/std::max(1.,down_ms);
    return std::clamp(feasible,std::min(7.5,target),target);
  }
  double frontRate(int64_t stamp,int64_t nominal,bool down_enabled)const{
    const bool recent_down=last_down<0||stamp-last_down<500*ms;
    const double down=down_enabled&&recent_down?downRate(stamp,nominal,true)*down_ms:0.;
    return std::clamp((duty_ms-down)/std::max(1.,front_ms),8.,30.);
  }
  static int64_t advance(int64_t due,int64_t stamp,double hz){
    const int64_t period=std::llround(1e9/hz);
    if(due<0)return stamp+period;
    return std::max(due+period,stamp+period/2);
  }
  void observe(int64_t stamp,bool front,bool down,double cost,int64_t nominal,
               bool down_enabled,bool pending_front){
    if(std::isfinite(cost)&&cost>=0.) {
      if(front&&!down)front_ms=.85*front_ms+.15*cost;
      else if(down&&!front)down_ms=.85*down_ms+.15*cost;
      // If same-stamp combined jobs occur, use the previous proportion.
      // Otherwise the individual estimates would remain stale indefinitely.
      else if(front&&down){
        const double fraction=front_ms/std::max(1.,front_ms+down_ms);
        front_ms=.85*front_ms+.15*cost*fraction;
        down_ms=.85*down_ms+.15*cost*(1.-fraction);
      }
    }
    if(front){last_front=stamp;next_front=advance(next_front,stamp,frontRate(stamp,nominal,down_enabled));}
    if(down){last_down=stamp;next_down=advance(next_down,stamp,downRate(stamp,nominal,pending_front));}
  }
};
} // namespace raviro
