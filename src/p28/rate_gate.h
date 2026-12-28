// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace raviro::p28 {
// Phase-locked sampling on sensor time. Small timestamp jitter around a
// nominal period must not discard every second frame. No catch-up bursts.
class RateGate {
 public:
  RateGate(double hz,double tolerance_sec):period_(1./hz),tol_(tolerance_sec) {
    if(!std::isfinite(hz)||hz<=0.||!std::isfinite(period_)||
       !std::isfinite(tol_)||tol_<0.||tol_>=period_*.25)
      throw std::invalid_argument("invalid phase rate gate");
  }
  bool accept(double stamp) {
    if(!std::isfinite(stamp)||stamp<=last_)return false;
    if(!std::isfinite(last_)){last_=stamp;next_=stamp+period_;return true;}
    if(stamp-last_<period_*.5 || stamp+tol_<next_)return false;
    // Skip elapsed phase slots in O(1), keep one frame, never replay slots.
    const double n=std::max(1.,std::floor((stamp+tol_-next_)/period_)+1.);
    next_+=n*period_;
    if(!std::isfinite(next_)||next_<=stamp)next_=stamp+period_;
    last_=stamp;
    return true;
  }
 private:
  double period_,tol_,last_=-std::numeric_limits<double>::infinity(),next_=0.;
};
} // namespace raviro::p28
