#pragma once
#include "raviro.hpp"
#include <optional>
#include <algorithm>
#include <utility>

namespace raviro {
struct TimedImu {
  int64_t stamp = -1; // exact sensor stamp, nanoseconds
  V gyro = V::Zero(), accel = V::Zero();
};
struct PredictionAnchor {
  int64_t stamp = -1, visual_stamp = -1;
  State state;
  M covariance;
  bool valid = false;
  int input_mask = 0;
  double input_age = 0.;
};

// Owned by the ingress/executor thread, not the visual worker. A delayed
// anchor contains the marginal body estimate, not a second independent VIO.
// Replaying the *same* IMU measurement model avoids fusing any sample twice.
class FastPredictor {
  Config cfg;
  std::deque<TimedImu> history;
  std::optional<PredictionAnchor> pending;
  int64_t latest = -1, anchor_stamp = -1, visual_stamp = -1;
  int64_t invalid_since = -1;
  bool valid = false;
  static constexpr int64_t max_gap = 50000000; // do not bridge missing IMU >50ms
  static constexpr int64_t max_anchor_age = 400000000;
  static constexpr int64_t max_visual_age = 600000000;
  bool apply(const TimedImu &m) {
    if (m.stamp <= stamp) return true;
    if (m.stamp - stamp > max_gap) return false;
    double dt = (m.stamp - stamp) * 1e-9;
    while (dt > 1e-10) {
      const double h = std::min(dt, .005);
      estimate.propagate(h, cfg);
      dt -= h;
    }
    stamp = m.stamp;
    if (estimate.updateImu(m.gyro, m.accel, cfg) != 63) {
      invalid_since = m.stamp;
      return false;
    }
    return estimate.P.allFinite() && estimate.x.p.allFinite() &&
           estimate.x.v.allFinite() && estimate.x.rot.allFinite() &&
           estimate.P.block<3,3>(3,3).trace() < 1.;
  }
public:
  explicit FastPredictor(Config c = {}) : cfg(c) {}
  Estimate estimate;
  int64_t stamp = -1;
  unsigned replayed = 0;
  int64_t anchorAgeNs() const { return anchor_stamp < 0 ? -1 : latest - anchor_stamp; }
  int64_t visualAgeNs() const { return visual_stamp < 0 ? -1 : latest - visual_stamp; }
  void reset() {
    history.clear();
    pending.reset();
    latest = anchor_stamp = visual_stamp = stamp = invalid_since = -1;
    valid = false;
    replayed = 0;
  }
  bool push(const TimedImu &m, std::optional<PredictionAnchor> anchor = {}) {
    if (anchor && anchor->stamp > anchor_stamp &&
        (!pending || anchor->stamp >= pending->stamp))
      pending = std::move(anchor);
    // Duplicate/backward messages must not be applied to a published state.
    if (m.stamp <= latest) return false;
    latest = m.stamp;
    history.push_back(m);
    while (history.size() > 512 || latest - history.front().stamp > 1000000000)
      history.pop_front();
    replayed = 0;
    if (pending && pending->stamp <= latest) {
      auto a = std::move(*pending);
      pending.reset();
      anchor_stamp = a.stamp;
      visual_stamp = a.visual_stamp;
      valid = a.valid && a.stamp >= invalid_since &&
              latest-a.stamp <= max_anchor_age &&
              a.covariance.rows() == 21 && a.covariance.cols() == 21 &&
              a.covariance.allFinite();
      if (valid) {
        estimate = Estimate();
        estimate.x = a.state;
        estimate.input_mask = a.input_mask;
        estimate.input_age = a.input_age;
        estimate.P.topLeftCorner(21,21) = a.covariance;
        stamp = a.stamp;
        for (const auto &sample : history) {
          if (sample.stamp <= stamp) continue;
          ++replayed;
          if (!apply(sample)) { valid = false; break; }
        }
      }
    } else if (valid) {
      valid = apply(m);
    }
    if (!valid || stamp != latest || stamp-anchor_stamp > max_anchor_age ||
        stamp-visual_stamp > max_visual_age)
      return false;
    return true;
  }
};
} // namespace raviro
