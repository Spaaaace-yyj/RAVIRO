#pragma once
#include <cstdint>
#include <deque>
#include <limits>
#include <vector>
namespace raviro {
// Offline-only, bounded event ledger. Disabled by default; when disabled the
// estimator performs no state copies for diagnostics. Records are fixed-size
// little-endian binary so the ROS node can drain them after a batch without
// printf or an unbounded queue.
enum class EventKind : uint8_t {
  kUnknown = 0,
  kInitialize = 1,
  kPropagate = 2,
  kImuInput = 3,
  kLandmarkPromote = 4,
  kLandmarkObserve = 5,
  kMsckfFinal = 6,
  kZeroRate = 7,
  kAnchor = 8,
  kReset = 9,
  kRange = 10,
  kImpact = 11,
};
struct DiagnosticEvent {
  uint64_t seq = 0;
  uint64_t frame_seq = 0;
  int64_t stamp_ns = 0;
  double t = 0;
  double dt = 0;
  double nis = std::numeric_limits<double>::quiet_NaN();
  double innovation = std::numeric_limits<double>::quiet_NaN();
  double gauge_residual = std::numeric_limits<double>::quiet_NaN();
  double p_trace = 0;
  uint32_t reset_id = 0;
  uint32_t h_rows = 0;
  uint32_t poses = 0;
  uint32_t map_count = 0;
  uint32_t flags = 0;
  uint8_t kind = 0;
  uint8_t input_mask = 0;
  uint8_t reserved[2] = {0, 0};
  double q_before[4] = {0, 0, 0, 0};
  double q_after[4] = {0, 0, 0, 0};
  double p_before[3] = {0, 0, 0};
  double p_after[3] = {0, 0, 0};
  double v_before[3] = {0, 0, 0};
  double v_after[3] = {0, 0, 0};
  double a_before[3] = {0, 0, 0};
  double a_after[3] = {0, 0, 0};
  double w_before[3] = {0, 0, 0};
  double w_after[3] = {0, 0, 0};
  double bg_before[3] = {0, 0, 0};
  double bg_after[3] = {0, 0, 0};
  double ba_before[3] = {0, 0, 0};
  double ba_after[3] = {0, 0, 0};
  double P_diag[21] = {};
  // v2 context: available only for landmark events. Appending keeps all v1
  // field offsets stable so the Python reader can decode both versions.
  uint32_t landmark_index = 0;
  uint32_t track_id = 0;
  float depth = std::numeric_limits<float>::quiet_NaN();
  float depth_sigma = std::numeric_limits<float>::quiet_NaN();
  float track_age = 0.f;
  uint8_t camera = 255;
  uint8_t reserved2[3] = {0, 0, 0};
};
static_assert(sizeof(DiagnosticEvent) == 640,
              "DiagnosticEvent layout must match tools/analyze_p24_events.py");
constexpr uint32_t kDiagnosticFlagAccepted = 1u << 0;
constexpr uint32_t kDiagnosticFlagFinal = 1u << 1;
struct DiagnosticFileHeader {
  uint64_t magic;
  uint32_t version;
  uint32_t record_size;
};
constexpr uint64_t kDiagnosticMagic = 0x50495641524f5032ULL; // "2PROVAP"
constexpr uint32_t kDiagnosticVersion = 2;
static_assert(sizeof(DiagnosticFileHeader) == 16,
              "DiagnosticFileHeader must match the Python ledger reader");
class DiagnosticLedger {
public:
  void configure(bool enabled, size_t capacity, bool record_imu) {
    enabled_ = enabled;
    capacity_ = capacity;
    record_imu_ = record_imu;
  }
  bool enabled() const { return enabled_; }
  bool recordImu() const { return record_imu_; }
  size_t capacity() const { return capacity_; }
  void add(DiagnosticEvent event) {
    if (!enabled_)
      return;
    if (event.kind == static_cast<uint8_t>(EventKind::kPropagate) ||
        event.kind == static_cast<uint8_t>(EventKind::kImuInput)) {
      if (!record_imu_)
        return;
    }
    // Sequence numbers count attempts, including records dropped by the
    // bounded queue, so an offline reader can detect a gap.
    const uint64_t seq = produced_++;
    if (queue_.size() >= capacity_) {
      ++dropped_;
      return;
    }
    event.seq = seq;
    queue_.push_back(event);
  }
  void drain(std::vector<DiagnosticEvent> &out) {
    out.clear();
    if (queue_.empty())
      return;
    out.reserve(queue_.size());
    while (!queue_.empty()) {
      out.push_back(queue_.front());
      queue_.pop_front();
    }
  }
  uint64_t produced() const { return produced_; }
  uint64_t dropped() const { return dropped_; }
  void clear() {
    queue_.clear();
    produced_ = dropped_ = 0;
  }
private:
  bool enabled_ = false;
  bool record_imu_ = true;
  size_t capacity_ = 8192;
  std::deque<DiagnosticEvent> queue_;
  uint64_t produced_ = 0;
  uint64_t dropped_ = 0;
};
} // namespace raviro
