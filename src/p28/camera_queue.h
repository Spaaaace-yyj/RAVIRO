// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace raviro::p28 {
// Single-owner queue, timestamps in OpenVINS CAM0 clock. No requirement for
// every camera stream to remain alive. Capacity overflow is visible to callers.
template<class T> class CameraQueue {
 public:
  struct Entry { double stamp; int group; T value; };
  CameraQueue(double reorder_sec, std::size_t limit)
      : delay_(reorder_sec), limit_(limit) {
    if (!std::isfinite(delay_) || delay_ < 0 || limit_ == 0)
      throw std::invalid_argument("invalid camera queue limits");
  }
  static double retime(double raw, double offset, double common) {
    return raw + (offset - common);
  }
  bool push(double stamp, int group, T value) {
    if (!std::isfinite(stamp) || stamp < last_ ||
        (stamp == last_ && group <= last_group_)) { record_late(group); return false; }
    if (std::any_of(queue_.begin(), queue_.end(), [&](const auto &e) {
        return e.stamp == stamp && e.group == group;
    })) { record_late(group); return false; }
    Entry entry{stamp, group, std::move(value)};
    auto compare=[](const Entry &a, const Entry &b) {
      return a.stamp < b.stamp || (a.stamp == b.stamp && a.group < b.group);
    };
    queue_.insert(std::upper_bound(queue_.begin(), queue_.end(), entry, compare),
                  std::move(entry));
    if (queue_.size() > limit_) {
      const int victim=queue_.front().group;
      if(victim>=0 && victim<3) ++overflow_by_group[victim];
      queue_.pop_front(); ++overflow;
    }
    return true;
  }
  bool ready(double imu_cam_clock) const {
    return !queue_.empty() && queue_.front().stamp < imu_cam_clock-delay_;
  }
  std::optional<Entry> pop(double imu_cam_clock) {
    if (!ready(imu_cam_clock)) return std::nullopt;
    Entry next=std::move(queue_.front()); queue_.pop_front();
    last_=next.stamp; last_group_=next.group;
    return next;
  }
  // Deadline shedding is separate from late/overflow and never changes
  // the time of an accepted measurement. External owner holds the mutex.
  void discard_before(double cutoff) {
    while(!queue_.empty() && queue_.front().stamp<cutoff) {
      const int group=queue_.front().group;
      if(group>=0&&group<3)++stale_by_group[group];
      queue_.pop_front();++stale;
    }
  }
  std::size_t size() const { return queue_.size(); }
  std::size_t late=0, overflow=0, stale=0;
  std::array<std::size_t,3> late_by_group{}, overflow_by_group{}, stale_by_group{};
 private:
  void record_late(int group) {
    ++late; if(group>=0 && group<3)++late_by_group[group];
  }
  double delay_, last_=-std::numeric_limits<double>::infinity();
  int last_group_=-1;
  std::size_t limit_;
  std::deque<Entry> queue_;
};
}  // namespace raviro::p28
