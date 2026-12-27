#include "raviro.hpp"
#include "p27_capture.hpp"
#include "p27_frontend.hpp"
#include "calibration.hpp"
#include "cpu_affinity.hpp"
#include "image_preprocess.hpp"
#include "pinhole.hpp"
#include "parallel.hpp"
#include "predictor.hpp"
#include "visual_budget.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <set>
#include <iterator>
#include <type_traits>
#include <optional>
#include <chrono>
#include <cstring>
#include <condition_variable>
#include <deque>
#include <functional>
#include <fstream>
#include <mutex>
#include <thread>
#include <iomanip>
#include <map>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sstream>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
namespace raviro {
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
using Info = sensor_msgs::msg::CameraInfo;
using Odom = nav_msgs::msg::Odometry;
using TF = tf2_msgs::msg::TFMessage;
using Status = std_msgs::msg::String;
using Clock = rosgraph_msgs::msg::Clock;
using Tick = std::chrono::steady_clock;
struct Batch {
  Tick::time_point arrival = Tick::now();
  Imu::ConstSharedPtr imu;
  std::array<Image::ConstSharedPtr, 4> image;
  std::array<ImagePrepPool::Ptr,3> prep;
};
class Node : public rclcpp::Node {
  Config cfg;
  std::string extrinsic_source = "tf", imu_frame = "imu_link";
  bool enabled(int i) const {
    return i == 4 || (i == 3 ? cfg.tof_enabled : cfg.camera_enabled[i]);
  }
  int enabled_mask() const {
    int mask = 0;
    for (int i = 0; i < 5; ++i)
      if (enabled(i))
        mask |= 1 << i;
    return mask;
  }
  template <class T> T startupParam(const std::string &name, const T &value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  Pose readMatrix(const std::string &name) {
    return poseFromMatrix(startupParam(name, std::vector<double>{}), name);
  }
  Estimator filter;
  p27::Capture p27_capture;
  std::string p27_frontend_mode="shared";
  p27::TrackingFrontend p27_frontend;
  std::array<p27::TrackingCamera,3> p27_native_cameras;
  std::ofstream ledger_file;
  std::vector<DiagnosticEvent> ledger_events;
  bool ledger_open = false;
  uint64_t ledger_written = 0;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  rclcpp::Publisher<Odom>::SharedPtr odom, fast_odom;
  rclcpp::Publisher<Status>::SharedPtr fast_status;
  // Worker writes only an anchor mailbox. ROS executor owns the predictor
  // and its input history; neither ever locks the visual state.
  std::mutex prediction_mutex;
  std::optional<PredictionAnchor> pending_anchor;
  Pose pending_mount, prediction_mount;
  uint64_t prediction_epoch = 0, executor_epoch = 0;
  int64_t last_anchor = -1;
  FastPredictor predictor;
  bool fast_enabled = false, last_fast_valid = false;
  int64_t last_fast_status = -1;
  rclcpp::Publisher<Status>::SharedPtr status;
  std::array<rclcpp::Publisher<Image>::SharedPtr,4> debug_pub;
  std::array<Tick::time_point,4> debug_last{};
  double debug_hz = 5.;
  unsigned requestedDebug() const {
    unsigned mask=0;
    const auto now=Tick::now();
    for(int i=0;i<4;++i)
      if(debug_pub[i] && (debug_pub[i]->get_subscription_count() ||
                         debug_pub[i]->get_intra_process_subscription_count()) &&
          std::chrono::duration<double>(now-debug_last[i]).count() >= 1./debug_hz)
        mask|=1u<<i;
    return mask;
  }
  void publishDebug(int64_t stamp,unsigned mask) {
    for(int i=0;i<4;++i) {
      if(!(mask&(1u<<i)))continue;
      const cv::Mat &im=i<3?filter.debug_images.eyes[i]:filter.debug_images.stereo;
      if(im.empty() || im.type()!=CV_8UC3)continue;
      Image msg;
      msg.header.stamp=rclcpp::Time(stamp);
      // These images are rectified overlays, not camera-geometry inputs.
      msg.header.frame_id=i<3?names[i]+"_raviro_debug":"raviro_stereo_debug";
      msg.width=im.cols;msg.height=im.rows;msg.encoding="bgr8";
      msg.is_bigendian=0;msg.step=3u*msg.width;
      msg.data.resize(size_t(msg.step)*msg.height);
      for(int row=0;row<im.rows;++row)
        std::memcpy(msg.data.data()+size_t(row)*msg.step,im.ptr(row),msg.step);
      debug_pub[i]->publish(std::move(msg));
      debug_last[i]=Tick::now();
    }
  }
  rclcpp::Publisher<TF>::SharedPtr tf;
  // Only the estimator worker may access filter, calibration and reorder queue.
  // The ROS executor enqueues immutable shared messages, regardless of vision load.
  struct Pending {
    Tick::time_point arrival;
    bool visual;
    std::function<void()> action;
  };
  std::mutex ingress_mutex;
  std::condition_variable ingress_cv;
  std::deque<Pending> ingress;
  std::thread worker;
  std::vector<int> cpu_cpus;
  ImagePrepPool prep_pool;
  int preprocess_threads=0;
  uint64_t prep_hits=0, prep_misses=0;
  double prep_worker_ms=0.;
  bool stop_worker = false, ingress_discontinuity = false;
  static constexpr size_t ingress_capacity = 1024;
  std::array<uint64_t, 5> rx_received{};
  std::array<Tick::time_point, 5> rx_seen{};
  uint64_t rx_dropped = 0;
  // Worker-owned snapshots for diagnostics.
  size_t ingress_depth = 0, ingress_peak = 0;
  uint64_t ingress_dropped = 0, visual_skipped = 0;
  double ingress_delay_ms = 0.;
  int64_t max_visual_lag = 0;
  Tick::time_point callback_arrival{};
  std::map<std::string, Pose> mounts;
  std::array<Info::ConstSharedPtr, 4> info;
  std::array<bool, 4> yaml_intrinsics{};
  std::array<ImageCalibration, 4> image_calibration;
  std::array<int64_t, 4> offset_ns{};
  int64_t stereo_tolerance = 0;
  uint64_t stereo_pairs = 0, async_pairs = 0, stereo_skipped = 0;
  int64_t mono_min_period = 0, last_mono_admitted = -1;
  uint64_t mono_budget_skipped = 0, mono_lag_skipped = 0;
  std::array<uint64_t, 5> late_by_stream{};
  // When recovering from load, retain the newest complete eligible pair
  // rather than spending the remaining budget on obsolete stereo work.
  bool coalesce_stereo = false, parallel_rectify = false, stereo_priority = false;
  VisualBudget visual_budget;
  BalancedVisualBudget balanced_budget;
  bool balanced_visual_budget=false;
  uint64_t stereo_budget_skipped=0;
  uint64_t stereo_protected = 0, mono_priority_skipped = 0;
  Pose imuFromSensor(int i) const {
    const auto &b = mounts.at(imu_frame);
    const auto &p = mounts.at(names[i]);
    return {b.rot.transpose() * p.rot, b.rot.transpose() * (p.p - b.p)};
  }
  void loadIntrinsics() {
    std::array<PinholeCalibration, 4> raw;
    const auto default_source = startupParam("intrinsics.source", std::string("camera_info"));
    if (default_source != "camera_info" && default_source != "yaml")
      throw std::invalid_argument("intrinsics.source must be camera_info or yaml");
    for (int i = 0; i < 4; ++i) {
      const std::string key = std::string("intrinsics.") + labels[i];
      const auto source = startupParam(key + ".source", default_source);
      if (source != "camera_info" && source != "yaml")
        throw std::invalid_argument(key + ".source must be camera_info or yaml");
      yaml_intrinsics[i] = source == "yaml";
      if (!enabled(i) || !yaml_intrinsics[i]) continue;
      if (extrinsic_source != "yaml")
        throw std::invalid_argument(key + ": YAML intrinsics require YAML extrinsics");
      int width = startupParam(key + ".width", 0);
      int height = startupParam(key + ".height", 0);
      auto k = startupParam(key + ".K", std::vector<double>{});
      auto d = startupParam(key + ".D", std::vector<double>{0.,0.,0.,0.});
      raw[i] = pinhole(width,height,k,d,i==3,key);
      image_calibration[i] = singleCalibration(raw[i],imuFromSensor(i),i==3);
      if(i<3&&p27_frontend_mode=="independent_native")
        p27_native_cameras[i]=p27::nativeCamera(raw[i],imuFromSensor(i));
    }
    if(p27_frontend_mode=="independent_native")
      for(int i=0;i<3;++i)if(enabled(i)&&!yaml_intrinsics[i])
        throw std::invalid_argument("P27 native frontend requires YAML intrinsics/extrinsics for every enabled camera");
    if (cfg.stereo_enabled()) {
      if (yaml_intrinsics[0] != yaml_intrinsics[1])
        throw std::invalid_argument("left and right must use the same intrinsics source");
      if (yaml_intrinsics[0]) {
        auto pair = stereoCalibration(raw[0],raw[1],imuFromSensor(0),imuFromSensor(1));
        image_calibration[0] = pair[0];
        image_calibration[1] = pair[1];
      }
    }
    for (int i=0; i<4; ++i) {
      if (!enabled(i) || !yaml_intrinsics[i]) continue;
      const auto &m = image_calibration[i];
      RCLCPP_INFO(get_logger(), "[CALIB] YAML %s %dx%d -> fx=%.3f fy=%.3f cx=%.3f cy=%.3f remap=%s",
                  labels[i],m.size.width,m.size.height,m.cam.fx,m.cam.fy,
                  m.cam.cx,m.cam.cy,m.map1.empty() ? "off" : "on");
    }
  }
  std::map<int64_t, Batch> queue;
  int64_t last = -1, latest = -1, clock_stamp = -1, published = -1, hold;
  int late = 0, resets = 0, overflow = 0;
  struct Input {
    uint64_t received = 0, previous = 0, rejected = 0;
    Tick::time_point seen{};
    std::string reason;
  };
  // Indices 0..3 match the camera/ToF array, 4 is IMU.
  std::array<Input, 5> input;
  const std::array<const char *, 5> labels = {"left", "right", "mono", "tof",
                                              "imu"};
  double log_period = 1.0;
  bool publish_prediction = false;
  Tick::time_point last_log = Tick::now();
  uint64_t odom_count = 0, previous_odom = 0, batches = 0;
  double total_ms = 0, max_ms = 0, visual_ms = 0, tof_ms = 0, decode_ms = 0;
  std::string previous_health;
  int previous_mask = -1, previous_events = 0, previous_confirmed = 0,
      previous_rejected = 0, previous_uncertain = 0;
  bool logged_ready = false, logged_scale = false, logged_stereo = false;
  V last_gyro = V::Zero(), last_accel = V::Zero();
  static double elapsed(Tick::time_point start) {
    return std::chrono::duration<double>(Tick::now() - start).count();
  }
  void reject(int i, const std::string &reason) {
    auto &d = input[i];
    d.rejected++;
    if (d.reason != reason) {
      d.reason = reason;
      RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 1000,
                           "[INPUT] %s rejected: %s", labels[i],
                           reason.c_str());
    }
  }
  void accepted(int i) {
    auto &d = input[i];
    if (!d.reason.empty()) {
      RCLCPP_DEBUG_THROTTLE(get_logger(), steady_clock_, 1000,
                            "[INPUT] %s accepted again", labels[i]);
      d.reason.clear();
    }
  }
  std::string input_age(int i) const {
    if (!input[i].received)
      return "never";
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(2) << elapsed(input[i].seen) << "s";
    return ss.str();
  }
  std::string waiting() const {
    if (!mounts.count(imu_frame))
      return extrinsic_source == "tf" ? "WAIT_IMU_TF" : "WAIT_IMU_EXTRINSICS";
    if (!input[4].received)
      return "WAIT_IMU";
    if (!filter.ready)
      return "WAIT_STATIONARY_IMU";
    if (!filter.scale)
      return cfg.stereo_enabled() ? "WAIT_STEREO_SCALE" : "WAIT_PLANE_VISUAL_SCALE";
    return "";
  }
  void transitions() {
    auto &s = filter.stats;
    const auto current = filter.health();
    if (current != previous_health) {
      if (current == "LOST" || current == "DEGRADED" || current == "COASTING")
        RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 250,
                             "[STATE] %s -> %s (see sensor/update summary)",
                             previous_health.c_str(), current.c_str());
      else
        RCLCPP_INFO_THROTTLE(
            get_logger(), steady_clock_, 250, "[STATE] %s -> %s",
            previous_health.empty() ? "STARTING" : previous_health.c_str(),
            current.c_str());
      previous_health = current;
    }
    if (filter.ready && !logged_ready) {
      logged_ready = true;
      RCLCPP_INFO(get_logger(),
                  "[INIT] Stationary IMU initialized (%d samples); waiting for "
                  "%s scale",
                  s.init_samples, cfg.stereo_enabled() ? "stereo" : "plane+visual");
    }
    if (filter.scale && !logged_scale) {
      logged_scale = true;
      RCLCPP_INFO(get_logger(), "[INIT] Metric %s scale established, "
                                "continuous odometry enabled",
                  s.scale_source == 1 ? "stereo" : "plane+visual");
    }
    if (filter.ready && s.mask != previous_mask) {
      // Saturation can chatter at sample rate. Always expose the first failure
      // and subsequent changes through the periodic summary.
      if (previous_mask < 0 || previous_mask == 63 || s.mask == 63) {
        if (s.mask != 63)
          RCLCPP_WARN_THROTTLE(
              get_logger(), steady_clock_, 500,
              "[IMU] Invalid/clipped axes: valid_mask=0x%02x (0x3f=all valid)",
              s.mask);
        else
          RCLCPP_DEBUG_THROTTLE(get_logger(), steady_clock_, 500,
                                "[IMU] All axes valid");
      }
      previous_mask = s.mask;
    }
    if (s.events != previous_events)
      RCLCPP_WARN(get_logger(),
                  "[IMPACT] Candidate #%d t=%.3f |a|=%.2f m/s^2 mask=0x%02x",
                  s.events, s.event, last_accel.norm(), s.mask);
    if (s.confirmed != previous_confirmed || s.rejected != previous_rejected ||
        s.uncertain != previous_uncertain)
      RCLCPP_INFO(
          get_logger(),
          "[IMPACT] Decision score=%.2f confirmed=%d rejected=%d uncertain=%d",
          s.score, s.confirmed, s.rejected, s.uncertain);
    previous_events = s.events;
    previous_confirmed = s.confirmed;
    previous_rejected = s.rejected;
    previous_uncertain = s.uncertain;
  }
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  void log_summary() {
    const double dt = elapsed(last_log);
    if (dt < log_period)
      return;
    last_log = Tick::now();
    const auto &s = filter.stats;
    const auto wait = waiting();
    if (!wait.empty()) {
      std::ostringstream missing;
      for (int i = 0; i < 4; ++i) {
        if (!enabled(i))
          continue;
        if (!mounts.count(names[i]))
          missing << labels[i] << "_extrinsic ";
        if (!yaml_intrinsics[i] && !info[i])
          missing << labels[i] << "_info ";
      }
      RCLCPP_INFO(get_logger(),
                  "[INIT] %s stationary_samples=%d stationary_restarts=%d "
                  "|gyro|=%.3f |acc|=%.3f missing=[%s] queue=%zu",
                  wait.c_str(), s.init_samples, s.init_resets, last_gyro.norm(),
                  last_accel.norm(), missing.str().c_str(), queue.size());
    }
    std::ostringstream silent;
    for (int i = 0; i < 5; ++i)
      if (enabled(i) && input[i].received && elapsed(input[i].seen) > 1.)
        silent << labels[i] << " ";
    if (!silent.str().empty())
      RCLCPP_WARN(
          get_logger(),
          "[RX] No messages for >1s wall time: %s (simulator may be paused)",
          silent.str().c_str());
    std::ostringstream streams;
    streams << std::fixed << std::setprecision(1);
    for (int i = 0; i < 5; ++i) {
      if (!enabled(i)) {
        streams << labels[i] << "=disabled ";
        continue;
      }
      auto &d = input[i];
      streams << labels[i] << "=" << (d.received - d.previous) / dt
              << "Hz(age=" << input_age(i) << ",bad=" << d.rejected;
      if (!d.reason.empty())
        streams << "," << d.reason;
      streams << ") ";
      d.previous = d.received;
    }
    RCLCPP_INFO(get_logger(), "[RX] %s", streams.str().c_str());
    RCLCPP_INFO(
        get_logger(),
        "[TRACK] %s scale=%d features(L/R/M)=%d/%d/%d visual=%d stereo=%d "
        "used(L/R/M)=%d/%d/%d plane_visual=%d map_visual=%d "
        "map(L/R/M)=%d/%d/%d blank(L/R/M)=%d/%d/%d "
        "candidates=%d (%s) ToF=%d/64 inliers=%d (%s) imu_mask=0x%02x clips=%d",
        filter.health().c_str(), int(filter.scale), s.features[0],
        s.features[1], s.features[2], s.visual_tracks, s.visual_stereo,
        s.visual_by_camera[0], s.visual_by_camera[1], s.visual_by_camera[2],
        s.visual_plane, s.visual_map, s.maps_by_camera[0], s.maps_by_camera[1],
        s.maps_by_camera[2], int(s.blank[0]), int(s.blank[1]), int(s.blank[2]),
        s.visual_candidates, s.visual_result.c_str(), s.tof_valid,
        s.tof_inliers, s.tof_result.c_str(), s.mask, s.clips);
    if (filter.ready && filter.scale && (filter.health() != "TRACKING")) {
      RCLCPP_WARN(
          get_logger(),
          "[HEALTH] fusion ages(s) visual=%.3f metric=%.3f imu=%.3f "
          "tof=%.3f plane_metric=%.3f pos_variance_sum=%.4f pending_impact=%d",
          filter.t - s.visual, filter.t - s.metric, filter.t - s.imu,
          filter.t - s.tof, filter.t - s.plane_metric,
          filter.output.P.block<3, 3>(3, 3).trace(),
          int(filter.output.jump.size() != 0));
    }
    RCLCPP_INFO(
        get_logger(),
        "[PERF] odom=%.1fHz queue=%zu late=%d overflow=%d batch_avg=%.3fms "
        "max=%.3fms last_visual=%.2fms last_tof=%.2fms last_decode=%.2fms "
        "ingress=%zu peak=%zu ingress_wait_max=%.2fms ingress_drop=%llu "
        "queue_lag=%.2fms visual_skipped=%llu",
        (odom_count - previous_odom) / dt, queue.size(), late, overflow,
        batches ? total_ms / batches : 0., max_ms, visual_ms, tof_ms, decode_ms,
        ingress_depth, ingress_peak, ingress_delay_ms,
        static_cast<unsigned long long>(ingress_dropped),
        (latest >= 0 && last >= 0) ? (latest-last)/1e6 : 0.,
        static_cast<unsigned long long>(visual_skipped));
    ingress_peak = 0;
    ingress_delay_ms = 0.;
    previous_odom = odom_count;
    batches = 0;
    total_ms = max_ms = 0;
    if (filter.ready) {
      const auto &x = filter.output.x;
      const auto sigma = filter.output.P.diagonal()
                             .segment<3>(3)
                             .cwiseMax(0.)
                             .cwiseSqrt()
                             .eval();
      RCLCPP_DEBUG(get_logger(),
                   "[EST] t=%.3f p=(%.3f %.3f %.3f)m v=(%.3f %.3f %.3f)m/s "
                   "sigma_p=(%.3f %.3f %.3f)m clones=%zu",
                   filter.t, x.p.x(), x.p.y(), x.p.z(), x.v.x(), x.v.y(),
                   x.v.z(), sigma.x(), sigma.y(), sigma.z(),
                   filter.output.poses.size());
    }
  }
  std::array<std::string, 4> names = {
      "stereo_left_optical_frame", "stereo_right_optical_frame",
      "mono_optical_frame", "tof_optical_frame"};
  void reset() {
    if(p27_capture.active()) {
      p27_capture.abort("time_reset");
      RCLCPP_WARN(get_logger(),"[P27] capture invalidated by time reset");
    }
    drainDiagnostics();
    filter = Estimator(cfg);
    {
      std::lock_guard<std::mutex> guard(prediction_mutex);
      ++prediction_epoch;
      pending_anchor.reset();
    }
    last_anchor = -1;
    prep_pool.clear();
    queue.clear();
    last = latest = published = -1;
    last_mono_admitted = -1;
    visual_budget.reset();
    balanced_budget.reset();
    resets++;
    logged_ready = logged_scale = logged_stereo = false;
    visual_ms = tof_ms = decode_ms = 0;
    previous_health.clear();
    previous_mask = -1;
    previous_events = previous_confirmed = previous_rejected =
        previous_uncertain = 0;
    RCLCPP_WARN(get_logger(), "Time discontinuity, resetting local frame (%d)",
                resets);
  }
  // Only immutable YAML camera calibration can be used before the ordered
  // worker validates the message. Dynamic CameraInfo/TF use the old path.
  ImagePrepPool::Ptr submitPrep(const Image::ConstSharedPtr &m,int i) {
    if(!preprocess_threads || i<0 || i>=3 || !yaml_intrinsics[i] ||
       m->header.frame_id!=names[i] || m->is_bigendian ||
       (m->encoding!="mono8" && m->encoding!="8UC1") ||
       m->width!=unsigned(image_calibration[i].size.width) ||
       m->height!=unsigned(image_calibration[i].size.height) ||
       m->step<m->width || m->data.size()!=size_t(m->step)*m->height) return {};
    // Copy the immutable map headers and retain raw buffer ownership.
    const auto cal=image_calibration[i];
    return prep_pool.submit(i,[m,cal]{
      cv::Mat input(m->height,m->width,CV_8UC1,
                    const_cast<uint8_t *>(m->data.data()),m->step);
      PreparedImage out;
      out.pyramid=buildImagePyramid(cal.rectify(input));
      return out;
    });
  }
  template <class Msg, class F>
  void listen(std::string topic, const rclcpp::QoS &qos, F fn, int stream = -1) {
    subs.push_back(create_subscription<Msg>(
        topic, qos, [this, fn, stream](typename Msg::ConstSharedPtr m) {
          const auto arrival = Tick::now();
          const bool visual = stream >= 0 && stream < 3;
          {
            std::lock_guard<std::mutex> lock(ingress_mutex);
            if (stop_worker) return;
            if (stream >= 0) {
              ++rx_received[stream];
              rx_seen[stream] = arrival;
            }
            if (ingress.size() >= ingress_capacity) {
              // Prefer sacrificing camera frames over IMU, ToF or calibration.
              auto victim = std::find_if(ingress.begin(), ingress.end(),
                                         [](const Pending &p) { return p.visual; });
              ++rx_dropped;
              if (victim != ingress.end()) ingress.erase(victim);
              else if (visual) return;
              else {
                ingress.pop_front();
                ingress_discontinuity = true;
              }
            }
            if constexpr (std::is_same_v<Msg, Image>) {
              auto ticket=submitPrep(m,stream);
              ingress.push_back({arrival, visual, [fn, m, ticket]() { fn(m,ticket); }});
            } else {
              ingress.push_back({arrival, visual, [fn, m]() { fn(m); }});
            }
          }
          ingress_cv.notify_one();
          if constexpr (std::is_same_v<Msg, Imu>) {
            if (fast_enabled && m->header.frame_id == imu_frame)
              fastPredict(*m);
          }
        }));
  }
  void runWorker() {
    while (rclcpp::ok()) {
      std::deque<Pending> pending;
      bool discontinuity = false;
      {
        std::unique_lock<std::mutex> lock(ingress_mutex);
        // If the ordered worker already has eligible work, don't insert a
        // 3 ms poll sleep between visual/IMU slices just because no new DDS
        // callback has arrived. Still service ingress on every iteration.
        const bool ready_work=balanced_visual_budget && mounts.count(imu_frame) &&
          !queue.empty() && (latest-queue.begin()->first>=hold ||
          std::chrono::duration_cast<std::chrono::nanoseconds>(
            Tick::now()-queue.begin()->second.arrival).count()>=hold*3);
        if(!ready_work)
          ingress_cv.wait_for(lock, std::chrono::milliseconds(3),
                              [&] { return stop_worker || !ingress.empty(); });
        if (stop_worker) return;
        pending.swap(ingress);
        ingress_depth = pending.size();
        ingress_peak = std::max(ingress_peak, ingress_depth);
        ingress_dropped = rx_dropped;
        discontinuity = ingress_discontinuity;
        ingress_discontinuity = false;
        for (size_t i = 0; i < input.size(); ++i) {
          input[i].received = rx_received[i];
          input[i].seen = rx_seen[i];
        }
      }
      try {
        if (discontinuity) {
          RCLCPP_ERROR(get_logger(), "[PERF] Ingress overflow lost nonvisual data; resetting estimation");
          reset();
        }
        for (auto &p : pending) {
          callback_arrival = p.arrival;
          ingress_delay_ms = std::max(ingress_delay_ms, elapsed(p.arrival) * 1000.);
          p.action();
        }
        drain();
        log_summary();
      } catch (const std::exception &ex) {
        RCLCPP_ERROR(get_logger(), "[WORKER] %s", ex.what());
        reset();
      }
    }
  }
  template <class Msg> void enqueue(std::shared_ptr<const Msg> m, int i,
                                   ImagePrepPool::Ptr ticket={}) {
    int64_t t = rclcpp::Time(m->header.stamp).nanoseconds();
    if constexpr (!std::is_same_v<Msg, Imu>)
      t += offset_ns.at(i);
    if (t < 0 || t <= last) {
      late++;
      if constexpr (std::is_same_v<Msg, Imu>) ++late_by_stream[4];
      else ++late_by_stream[i];
      return;
    }
    latest = std::max(latest, t);
    auto inserted = queue.try_emplace(t);
    auto &batch = inserted.first->second;
    if (inserted.second) batch.arrival = callback_arrival;
    if constexpr (std::is_same_v<Msg, Imu>)
      batch.imu = m;
    else {
      batch.image.at(i) = m;
      if(i<3)batch.prep.at(i)=std::move(ticket);
    }
    if (queue.size() > 2048) {
      auto victim = std::find_if(queue.begin(), queue.end(), [](const auto &entry) {
        return !entry.second.imu && !entry.second.image[3];
      });
      ++overflow;
      if (victim != queue.end()) {
        for (int j = 0; j < 3; ++j)
          visual_skipped += bool(victim->second.image[j]);
        queue.erase(victim);
      } else {
        RCLCPP_ERROR(get_logger(), "[PERF] Reorder queue overflow; resetting estimation");
        reset();
      }
    }
  }
  cv::Mat decode(const Image &m, int i, bool defer_rectification = false) {
    auto invalid = [&](const std::string &why) {
      reject(i, why);
      return cv::Mat{};
    };
    if (m.header.frame_id != names[i])
      return invalid("unexpected frame " + m.header.frame_id);
    if (!mounts.count(names[i]))
      return invalid("missing " + extrinsic_source + " extrinsics");
    if (!m.width || !m.height || m.is_bigendian ||
        (i == 3 ? m.encoding != "32FC1" :
                  (m.encoding != "mono8" && m.encoding != "8UC1")) ||
        m.step < size_t(m.width) * (i == 3 ? 4 : 1) ||
        m.data.size() != size_t(m.step) * m.height)
      return invalid("invalid image size, encoding or buffer");
    if (i == 3 && (m.width != 8 || m.height != 8))
      return invalid("ToF must be 8x8");
    cv::Mat input(m.height, m.width, i == 3 ? CV_32FC1 : CV_8UC1,
                  const_cast<uint8_t *>(m.data.data()), m.step);
    auto &c = filter.cam[i];
    if (yaml_intrinsics[i]) {
      const auto &cal = image_calibration[i];
      if (input.size() != cal.size)
        return invalid("image resolution differs from YAML calibration");
      c = cal.cam;
      accepted(i);
      return defer_rectification ? input : cal.rectify(input);
    }
    if (!info[i])
      return invalid("missing CameraInfo");
    const auto &ci = *info[i];
    const auto &k = ci.k;
    if (ci.width != m.width || ci.height != m.height ||
        !(k[0] > 0 && k[4] > 0) ||
        !std::isfinite(k[0] + k[4] + k[2] + k[5]) ||
        std::any_of(ci.d.begin(), ci.d.end(), [](double d) { return d != 0; }))
      return invalid("invalid CameraInfo resolution, intrinsics or nonzero distortion");
    const auto p = imuFromSensor(i);
    c.rot = p.rot;
    c.p = p.p;
    c.fx = k[0]; c.fy = k[4]; c.cx = k[2]; c.cy = k[5];
    accepted(i);
    return input;
  }

  void process(int64_t stamp, const Batch &batch) {
    double time = stamp * 1e-9;
    filter.setDiagnosticContext(stamp, uint32_t(resets));
    if (batch.imu) {
      auto &g = batch.imu->angular_velocity;
      auto &a = batch.imu->linear_acceleration;
      last_gyro = V(g.x, g.y, g.z);
      last_accel = V(a.x, a.y, a.z);
      filter.imu(time, last_gyro, last_accel);
      if(p27_capture.active() && !p27_capture.imu(time,last_gyro,last_accel,filter))
        RCLCPP_WARN(get_logger(),"[P27] capture stopped (I/O or capacity failure)");
    }
    std::array<cv::Mat, 3> frames;
    std::array<ImagePyramid,3> prepared;
    bool any = false;
    double decode_total = 0.;
    bool camera_received = false;
    for (int i = 0; i < 4; i++)
      if (batch.image[i]) {
        auto decode_start = Tick::now();
        PreparedImage cached;
        if(i<3 && batch.prep[i]) {
          cached=ImagePrepPool::take(batch.prep[i]);
          if(cached.pyramid.empty())++prep_misses;
          else {++prep_hits;prep_worker_ms=cached.ms;}
        }
        auto mat = decode(*batch.image[i], i,
                          i<3 && (parallel_rectify || !cached.pyramid.empty()));
        if (i < 3) {
          camera_received = true;
          decode_total += elapsed(decode_start) * 1000.;
        }
        if (mat.empty())
          continue;
        if (i == 3) {
          auto began = Tick::now();
          filter.range(time, mat);
          tof_ms = elapsed(began) * 1000;
        } else {
          if(!cached.pyramid.empty()) {
            prepared[i]=std::move(cached.pyramid);
            frames[i]=prepared[i][0];
          } else frames[i] = mat;
          any = true;
        }
      }
    if (parallel_rectify && any) {
      // Validation, logging and updates to camera models stay on the single
      // estimator thread. The immutable calibration maps and source buffers
      // can be remapped concurrently, one independent output per camera.
      const auto start = Tick::now();
      std::array<int,3> jobs{};
      int count=0;
      for (int i=0;i<3;++i)
        if (!frames[i].empty() && prepared[i].empty() && yaml_intrinsics[i] && !image_calibration[i].map1.empty())
          jobs[count++]=i;
      imageParallelFor(count,cfg.vision_threads,cfg.native_image_parallel,[&](int j){
        const int i=jobs[j];
        frames[i]=image_calibration[i].rectify(frames[i]);
      });
      decode_total+=elapsed(start)*1000.;
    }
    if (camera_received) decode_ms = decode_total;
    if (!frames[0].empty() && !frames[1].empty()) {
      auto &l = filter.cam[0];
      auto &r = filter.cam[1];
      V base = l.rot.transpose() * (r.p - l.p);
      if ((l.rot - r.rot).norm() > 1e-4 || base.x() <= 0 ||
          base.tail<2>().norm() > 1e-4 ||
          (!yaml_intrinsics[1] && std::abs(info[1]->p[3] + r.fx * base.x()) > .01) ||
          frames[0].size() != frames[1].size() ||
          std::abs(l.fx - r.fx) + std::abs(l.fy - r.fy) +
                  std::abs(l.cy - r.cy) + std::abs(l.cx - r.cx) >
              .01) {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), steady_clock_, 3000,
            "Stereo extrinsics/projection mismatch, ignoring right image");
        frames[1].release();
      } else {
        ++stereo_pairs;
        if (!logged_stereo) {
          RCLCPP_INFO(
            get_logger(),
            "[CALIB] Rectified stereo verified, baseline=%.4fm focal=%.2fpx",
            base.x(), l.fx);
          logged_stereo = true;
        }
      }
    }
    if (any) {
      auto began = Tick::now();
      const unsigned debug_mask=requestedDebug();
      // A diagnostic failure must not reset or invalidate the estimator.
      filter.images(time, frames,debug_mask,&prepared);
      visual_ms = elapsed(began) * 1000;
      if(p27_capture.active()&&p27_capture.initialized()) {
        try {
          unsigned mask=0;
          for(int i=0;i<3;++i)if(!frames[i].empty()&&cfg.camera_enabled[i])mask|=1u<<i;
          bool ok=true;
          if(mask&&p27_frontend_mode=="shared")ok=p27_capture.frame(time,mask,filter);
          else if(mask) {
            const bool native=p27_frontend_mode=="independent_native";
            std::array<cv::Mat,3> capture_images;
            std::array<p27::TrackingCamera,3> cameras;
            std::array<Camera,3> ideal;
            for(int i=0;i<3;++i)if(mask&(1u<<i)) {
              // The ordered decoder already validated the message; take a
              // temporary raw view backed by the still-live batch. Native
              // pyramids own their pixels; they never hold a ROS buffer.
              if(native) {
                const auto& m=*batch.image[i];
                capture_images[i]=cv::Mat(m.height,m.width,CV_8UC1,
                    const_cast<uint8_t*>(m.data.data()),m.step);
                cameras[i]=p27_native_cameras[i];
              } else {
                capture_images[i]=frames[i];cameras[i].ideal=filter.cam[i];
              }
              ideal[i]=cameras[i].ideal;
            }
            const auto pixels=p27_frontend.update(time,capture_images,cameras,native?nullptr:&prepared);
            ok=p27_capture.frame(time,mask,ideal,pixels);
          }
          if(!ok)RCLCPP_WARN(get_logger(),"[P27] capture stopped (I/O or capacity failure)");
        } catch(const std::exception& e) {
          p27_capture.abort("frontend_failure");
          RCLCPP_WARN(get_logger(),"[P27] independent capture stopped: %s",e.what());
        }
      }
      if(debug_mask) {
        try { publishDebug(stamp,debug_mask); }
        catch(const std::exception &e) {
          RCLCPP_WARN_THROTTLE(get_logger(),steady_clock_,3000,
                               "[DEBUG] image publish failed: %s",e.what());
        }
      }
    }
    transitions();
    drainDiagnostics();
    if (published < 0 || stamp - published >= 10000000 || any) {
      if (fast_enabled && (any || last_anchor < 0 || stamp-last_anchor >= 50000000LL))
        offerAnchor(stamp);
      report(stamp);
      published = stamp;
    }
  }
  void pairStereo(int64_t t, Batch &batch) {
    if (!cfg.stereo_enabled() || !stereo_tolerance ||
        bool(batch.image[0]) == bool(batch.image[1])) return;
    const int other = batch.image[0] ? 1 : 0;
    for (auto it = queue.begin(); it != queue.end() && it->first-t <= stereo_tolerance; ++it) {
      if (!it->second.image[other]) continue;
      // Never steal an already exact pair.
      if (it->second.image[1-other]) break;
      batch.image[other] = std::move(it->second.image[other]);
      batch.prep[other] = std::move(it->second.prep[other]);
      ++async_pairs;
      if (!it->second.imu && std::none_of(it->second.image.begin(),it->second.image.end(),
                                         [](const auto &m){return bool(m);}))
        queue.erase(it);
      return;
    }
  }
  bool newerStereoReady(int64_t stamp) const {
    if (!cfg.stereo_enabled()) return false;
    // queue contains corrected timestamps. Do not pair an image with itself.
    for (auto it = queue.upper_bound(stamp + stereo_tolerance);
         it != queue.end() && latest-it->first >= hold; ++it) {
      const auto &images = it->second.image;
      if (images[0] && images[1]) return true;
      if (bool(images[0]) == bool(images[1])) continue;
      const int other = images[0] ? 1 : 0;
      for (auto jt = std::next(it); jt != queue.end() &&
           jt->first-it->first <= stereo_tolerance; ++jt) {
        if (jt->second.image[other] && !jt->second.image[1-other]) return true;
      }
    }
    return false;
  }
  void drainDiagnostics() {
    if (!ledger_open)
      return;
    filter.diagnostics.drain(ledger_events);
    if (ledger_events.empty())
      return;
    ledger_file.write(reinterpret_cast<const char *>(ledger_events.data()),
                      std::streamsize(ledger_events.size() * sizeof(DiagnosticEvent)));
    if (!ledger_file) {
      RCLCPP_ERROR(get_logger(), "Diagnostic ledger write failed; disabling ledger");
      ledger_open = false;
      ledger_file.close();
      filter.diagnostics.clear();
      return;
    }
    ledger_written += ledger_events.size();
  }
  void drain() {
    if (!mounts.count(imu_frame))
      return;
    const auto slice = Tick::now();
    while (!queue.empty()) {
      auto it = queue.begin();
      if (latest - it->first < hold &&
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              Tick::now() - it->second.arrival)
                  .count() < hold * 3)
        break;
      auto entry = queue.extract(it);
      if (last >= 0 && entry.key() - last > 1000000000LL)
        reset();
      last = entry.key();
      pairStereo(last, entry.mapped());
      // On real hardware discard excessively old camera work as a whole
      // stereo pair, but retain IMU and ToF measurements at this timestamp.
      const bool old_pair = entry.mapped().image[0] && entry.mapped().image[1];
      const bool stale = max_visual_lag && latest-last > max_visual_lag;
      const bool would_coalesce = !balanced_visual_budget && coalesce_stereo && old_pair &&
          latest-last > hold + 33000000LL && newerStereoReady(last);
      // In balanced mode, reserve actual time slots for both cameras,
      // before accumulating a backlog. Hard stale drops still win.
      const bool budget_skip=balanced_visual_budget && old_pair && !balanced_budget.frontDue(last);
      const bool superseded = balanced_visual_budget ? budget_skip :
          (stereo_priority ? visual_budget.coalesce(last,would_coalesce) : would_coalesce);
      if(budget_skip && !stale) ++stereo_budget_skipped;
      if(!balanced_visual_budget && stereo_priority && would_coalesce && !superseded && !stale)
        ++stereo_protected;
      if (stale || superseded) {
        stereo_skipped += old_pair;
        for (int i = 0; i < 3; ++i) {
          if (!stale && i == 2) continue;
          visual_skipped += bool(entry.mapped().image[i]);
          if (i==2 && entry.mapped().image[i]) ++mono_lag_skipped;
          entry.mapped().image[i].reset();
          ImagePrepPool::cancel(entry.mapped().prep[i]);
          entry.mapped().prep[i].reset();
        }
        if (!entry.mapped().imu && !entry.mapped().image[2] && !entry.mapped().image[3]) {
          if (elapsed(slice) >= .004) break;
          continue;
        }
      }
      // Rate-limit only independent down-looking frames before rectification
      // and tracking. Preserve exact original stamps and every IMU sample.
      // Drop reason is distinct from overload, so A/B logs are auditable.
      if (entry.mapped().image[2]) {
        const bool base_skip=!balanced_visual_budget && mono_min_period && last_mono_admitted>=0 &&
            last-last_mono_admitted<mono_min_period;
        const bool same_pair=entry.mapped().image[0] && entry.mapped().image[1];
        const bool priority_skip=balanced_visual_budget ? !balanced_budget.downDue(last) :
            (stereo_priority && !base_skip &&
             !visual_budget.allowDown(last,mono_min_period,newerStereoReady(last),
               same_pair,filter.t-filter.stats.metric<.3,latest-last>hold+20000000LL));
        if (base_skip || priority_skip) {
          ++mono_budget_skipped;
          if(priority_skip) ++mono_priority_skipped;
          entry.mapped().image[2].reset();
          ImagePrepPool::cancel(entry.mapped().prep[2]);
          entry.mapped().prep[2].reset();
          if (!entry.mapped().imu &&
              std::none_of(entry.mapped().image.begin(),entry.mapped().image.end(),
                           [](const auto &m){return bool(m);})) {
            if (elapsed(slice)>=.004) break;
            continue;
          }
        } else last_mono_admitted=last;
      }
      try {
        auto began = Tick::now();
        const auto before_pairs=stereo_pairs;
        const auto before_mono=filter.stats.camera_frames[2];
        process(last, entry.mapped());
        double ms = elapsed(began) * 1000;
        if(balanced_visual_budget) {
          const bool front=stereo_pairs>before_pairs, down=filter.stats.camera_frames[2]>before_mono;
          if(front||down)
            balanced_budget.observe(last,front,down,ms,mono_min_period,
               cfg.camera_enabled[2],down && newerStereoReady(last));
        }
        else if(stereo_priority)
          visual_budget.observe(last,stereo_pairs>before_pairs,
             filter.stats.camera_frames[2]>before_mono,ms);
        ++batches;
        total_ms += ms;
        max_ms = std::max(ms, max_ms);
      } catch (const std::exception &ex) {
        RCLCPP_ERROR(get_logger(), "%s", ex.what());
        reset();
        break;
      }
      // Finish the current atomic state update before pulling fresh ingress.
      if (elapsed(slice) >= .004)
        break;
    }
  }
  void report(int64_t stamp) {
    auto &f = filter;
    auto &s = f.stats;
    std::ostringstream out;
    const auto health=f.healthReport();
    const std::string health_state=health.state;
    out << health.state << " health_reason=" << health.reason
        << " pos_variance_sum=" << f.output.P.block<3,3>(3,3).trace()
        << " pos_var_x=" << f.output.P(3,3)
        << " pos_var_y=" << f.output.P(4,4)
        << " pos_var_z=" << f.output.P(5,5)
        << " visual_tracks=" << s.visual_tracks
        << " visual_stereo=" << s.visual_stereo
        << " visual_candidates=" << s.visual_candidates
        << " features_left=" << s.features[0]
        << " features_right=" << s.features[1]
        << " features_mono=" << s.features[2]
        << " last_features_left=" << s.last_features[0]
        << " last_features_right=" << s.last_features[1]
        << " last_features_mono=" << s.last_features[2]
        << " left_frames=" << s.camera_frames[0]
        << " left_fused_tracks=" << s.camera_fused_tracks[0]
        << " left_fused_batches=" << s.camera_fused_batches[0]
        << " mono_frames=" << s.camera_frames[2]
        << " mono_fused_tracks=" << s.camera_fused_tracks[2]
        << " mono_fused_batches=" << s.camera_fused_batches[2]
        << " mono_map_count=" << s.maps_by_camera[2]
        << " mono_fusion_age=" << f.t-s.camera_fused_time[2]
        << " mono_budget_skipped=" << mono_budget_skipped
        << " mono_lag_skipped=" << mono_lag_skipped
        << " stereo_priority=" << stereo_priority
        << " stereo_budget_protected=" << stereo_protected
        << " mono_priority_skipped=" << mono_priority_skipped
        << " balanced_visual_budget=" << balanced_visual_budget
        << " stereo_budget_skipped=" << stereo_budget_skipped
        << " front_cost_ewma_ms=" << (balanced_visual_budget?balanced_budget.front_ms:visual_budget.front_ms)
        << " down_cost_ewma_ms=" << (balanced_visual_budget?balanced_budget.down_ms:visual_budget.down_ms)
        << " native_image_parallel=" << f.cfg.native_image_parallel
        << " opencv_threads=" << cv::getNumThreads()
        << " prune_reverse_lk=" << f.cfg.prune_reverse_lk
        << " prep_threads=" << preprocess_threads
        << " prep_submitted=" << prep_pool.submitted.load()
        << " prep_completed=" << prep_pool.completed.load()
        << " prep_evicted=" << prep_pool.evicted.load()
        << " prep_failed=" << prep_pool.failed.load()
        << " prep_hits=" << prep_hits << " prep_misses=" << prep_misses
        << " prep_worker_ms=" << prep_worker_ms
        << " batched_landmarks=" << f.cfg.batch_landmark_observations
        << " landmark_batches=" << s.landmark_batches
        << " landmark_batch_rows=" << s.landmark_batch_rows
        << " stereo_temporal_gate=" << f.cfg.stereo_temporal_gate
        << " stereo_temporal_pruned=" << s.stereo_temporal_pruned
        << " left_temporal_ms=" << s.camera_timing[0].temporal_ms
        << " left_detect_ms=" << s.camera_timing[0].detect_ms
        << " left_stereo_ms=" << s.camera_timing[0].stereo_ms
        << " left_pnp_ms=" << s.camera_timing[0].pnp_ms
        << " left_reverse_skipped=" << s.camera_timing[0].reverse_skipped
        << " mono_temporal_ms=" << s.camera_timing[2].temporal_ms
        << " mono_detect_ms=" << s.camera_timing[2].detect_ms
        << " mono_reverse_skipped=" << s.camera_timing[2].reverse_skipped
        << " rolling_visual_evidence=" << f.cfg.rolling_visual_evidence
        << " clone_horizon=" << f.cfg.clone_horizon
        << " mono_track_ms=" << s.camera_track_ms[2]
        << " left_track_ms=" << s.camera_track_ms[0]
        << " pyramid_ms=" << s.pyramid_ms
        << " decode_ms=" << decode_ms
        << " parallel_lk=" << f.cfg.parallel_lk
        << " parallel_rectify=" << parallel_rectify
        << " feature_lifecycle=" << f.cfg.feature_lifecycle
        << " two_view_mono=" << f.cfg.two_view_mono
        << " anchored_triangulation=" << f.cfg.anchored_triangulation
        << " flow_consensus=" << f.cfg.flow_consensus
        << " flow_consensus_pruned=" << s.flow_consensus_pruned[0] << "/" << s.flow_consensus_pruned[1] << "/" << s.flow_consensus_pruned[2]
        << " left_consensus_ms=" << s.camera_timing[0].consensus_ms
        << " mono_consensus_ms=" << s.camera_timing[2].consensus_ms
        << " robust_triangulation=" << f.cfg.robust_triangulation
        << " robust_track_innovation=" << f.cfg.robust_track_innovation
        << " robust_tracks=" << s.robust_tracks
        << " mono_pixel_sigma=" << f.cfg.pixelSigma(2)
        << " mono_parallax_gate=" << f.cfg.mono_parallax_gate
        << " mono_parallax_rejected=" << s.mono_parallax_rejected
        << " paired_landmark_update=" << f.cfg.paired_landmark_update
        << " paired_landmarks=" << s.paired_landmarks
        << " paired_rejected=" << s.paired_rejected
        << " reference_jacobians=" << f.cfg.reference_jacobians
        << " sparse_visual_covariance=" << f.cfg.sparse_visual_covariance
        << " track_segments=" << f.stats.track_segments[0] << "/" << f.stats.track_segments[1] << "/" << f.stats.track_segments[2]
        << " two_view_factors=" << f.stats.two_view_factors
        << " reference_factors=" << f.stats.reference_factors << "/" << f.stats.reference_fallbacks
        << " async_tracks=" << f.cfg.async_tracks
        << " blank_left=" << s.blank[0]
        << " blank_right=" << s.blank[1]
        << " blank_mono=" << s.blank[2]
        << " mode="
        << (f.output.jump.size() ? "SUSPECTED_IMPACT"
            : f.t - s.event < .2 ? "RECOVERY"
                                 : "SMOOTH")
        << " scale=" << f.scale << " scale_source=" << s.scale_source
        << " stereo_pairs=" << stereo_pairs << " async_pairs=" << async_pairs
        << " stereo_skipped=" << stereo_skipped
        << " late_left=" << late_by_stream[0] << " late_right=" << late_by_stream[1]
        << " late_imu=" << late_by_stream[4]
        << " visual_dp=" << s.visual_dp << " visual_dv=" << s.visual_dv
        << " visual_dr=" << s.visual_dr
        << " gauge_consistency=" << f.cfg.gauge_consistency
        << " transported_gauge=" << f.cfg.transported_gauge
        << " batch_gauge=" << f.cfg.batch_gauge
        << " fixed_linearization=" << f.cfg.fixed_linearization
        << " gyro_bias_gain=" << f.cfg.visual_gyro_bias_gain
        << " rotation_tracking=" << f.cfg.rotation_tracking
        << " gyro_bias_guard=" << f.cfg.gyro_bias_guard
        << " pnp_valid=" << s.rotation.valid
        << " pnp_matches=" << s.rotation.candidates
        << " pnp_inliers=" << s.rotation.inliers
        << " pnp_outliers=" << s.rotation.rejected
        << " pnp_reproj=" << s.rotation.reprojection
        << " temporal_flow_px=" << s.rotation.flow
        << " rotation_dt=" << s.rotation.to-s.rotation.from
        << " rotation_gyro_err_x=" << s.rotation_gyro_error.x()
        << " rotation_gyro_err_y=" << s.rotation_gyro_error.y()
        << " rotation_gyro_err_z=" << s.rotation_gyro_error.z()
        << " bias_anchor_x=" << s.bias_anchor.x()
        << " bias_anchor_y=" << s.bias_anchor.y()
        << " bias_anchor_z=" << s.bias_anchor.z()
        << " bias_candidate_x=" << s.bias_candidate.x()
        << " bias_candidate_y=" << s.bias_candidate.y()
        << " bias_candidate_z=" << s.bias_candidate.z()
        << " bias_uncertainty_x=" << s.bias_uncertainty.x()
        << " bias_uncertainty_y=" << s.bias_uncertainty.y()
        << " bias_uncertainty_z=" << s.bias_uncertainty.z()
        << " bias_evidence=" << s.bias_evidence
        << " bias_confirmed=" << s.bias_confirmed
        << " angular_static=" << s.angular_static
        << " zero_rate_updates=" << s.zero_rate_updates
        << " imu_input_mask=" << f.output.input_mask
        << " bg_x=" << f.output.x.bg.x() << " bg_y=" << f.output.x.bg.y()
        << " bg_z=" << f.output.x.bg.z()
        << " ba_x=" << f.output.x.ba.x() << " ba_y=" << f.output.x.ba.y()
        << " ba_z=" << f.output.x.ba.z()
        << " w_x=" << f.output.x.w.x() << " w_y=" << f.output.x.w.y()
        << " w_z=" << f.output.x.w.z()
        << " a_x=" << f.output.x.a.x() << " a_y=" << f.output.x.a.y()
        << " a_z=" << f.output.x.a.z()
        << " visual_dtheta_x=" << s.visual_dtheta.x()
        << " visual_dtheta_y=" << s.visual_dtheta.y()
        << " visual_dtheta_z=" << s.visual_dtheta.z()
        << " visual_dbg_x=" << s.visual_delta_bg.x()
        << " visual_dbg_y=" << s.visual_delta_bg.y()
        << " visual_dbg_z=" << s.visual_delta_bg.z()
        << " visual_dba_x=" << s.visual_delta_ba.x()
        << " visual_dba_y=" << s.visual_delta_ba.y()
        << " visual_dba_z=" << s.visual_delta_ba.z()
        << " geometry_rejected=" << s.geometry_rejected
        << " innovation_rejected=" << s.innovation_rejected
        << " correction_rejected=" << s.correction_rejected
        << " track_ms=" << s.tracking_ms << " factor_ms=" << s.factor_ms
        << " map_ms=" << s.map_ms
        << " enabled_mask=" << enabled_mask() << " stereo=" << s.stereo << " mono=" << s.mono
        << " right=" << s.right << " planes=" << s.planes
        << " clips=" << s.clips << " jumps=" << s.events
        << " confirmed=" << s.confirmed << " rejected=" << s.rejected
        << " uncertain=" << s.uncertain << " score=" << s.score
        << " late=" << late << " reset_id=" << resets << " imu_mask=" << s.mask
        << " ingress_drop=" << ingress_dropped
        << " visual_skipped=" << visual_skipped
        << " queue_lag_ms=" << (latest >= 0 && last >= 0 ? (latest-last)/1e6 : 0.)
        << " plane_visual=" << s.visual_plane << " map_visual=" << s.visual_map
        << " map_count=" << s.map_count << " map_added=" << s.map_added
        << " map_rejected=" << s.map_rejected
        << " retained_anchors=" << s.retained_anchors << " pose_valid="
        << (health_state == "TRACKING" || health_state == "DEGRADED")
        << " predicted=" << (health_state == "COASTING" || health_state == "LOST")
        << " mono_used=" << s.visual_by_camera[2]
        << " age_left=" << f.t - s.camera_time[0]
        << " age_right=" << f.t - s.camera_time[1]
        << " age_mono=" << f.t - s.camera_time[2] << " age_imu=" << f.t - s.imu
        << " age_visual=" << f.t - s.visual << " age_tof=" << f.t - s.tof;
    if (f.output.transported_gauge && f.output.gauge_reference.rows()==f.output.P.rows()) {
      const auto &N=f.output.gauge_reference;
      const V gravity=V::UnitZ();
      out << " gauge_rot_mismatch=" << (N.block<3,1>(0,3)-f.output.x.rot.transpose()*gravity).norm()
          << " gauge_vel_mismatch=" << (N.block<3,1>(6,3)-gravity.cross(f.output.x.v)).norm()
          << " gauge_acc_mismatch=" << (N.block<3,1>(9,3)-gravity.cross(f.output.x.a)).norm();
    }
    if (ledger_open)
      out << " ledger_written=" << ledger_written
          << " ledger_dropped=" << filter.diagnostics.dropped();
    Status st;
    st.data = out.str();
    status->publish(st);
    if (!f.ready || !f.scale ||
        (!publish_prediction &&
         (health_state == "LOST" || health_state == "COASTING")) ||
        std::abs(f.t - stamp * 1e-9) > 1e-6)
      return;
    if (publishOdom(f.output, mounts.at(imu_frame), stamp, odom, true))
      odom_count++;
  }
  bool publishOdom(const Estimate &estimate, const Pose &b, int64_t stamp,
                   const rclcpp::Publisher<Odom>::SharedPtr &pub, bool publish_transform) {
    const auto &x = estimate.x;
    V lever = -b.rot.transpose() * b.p;
    R U = x.rot * b.rot.transpose();
    V p = x.p + x.rot * lever, w = b.rot * x.w,
      v = b.rot * (x.rot.transpose() * x.v + x.w.cross(lever));
    Eigen::Quaterniond q(U);
    q.normalize();
    Odom msg;
    msg.header.stamp = rclcpp::Time(stamp);
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    auto &pose = msg.pose.pose;
    pose.position.x = p.x();
    pose.position.y = p.y();
    pose.position.z = p.z();
    pose.orientation.w = q.w();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    auto &twist = msg.twist.twist;
    twist.linear.x = v.x();
    twist.linear.y = v.y();
    twist.linear.z = v.z();
    twist.angular.x = w.x();
    twist.angular.y = w.y();
    twist.angular.z = w.z();
    M J = M::Zero(12, 21);
    J.block<3, 3>(0, 0) = -x.rot * skew(lever);
    J.block<3, 3>(0, 3) = R::Identity();
    J.block<3, 3>(3, 0) = x.rot;
    J.block<3, 3>(6, 0) = b.rot * skew(x.rot.transpose() * x.v);
    J.block<3, 3>(6, 6) = U.transpose();
    J.block<3, 3>(6, 12) = -b.rot * skew(lever);
    J.block<3, 3>(9, 12) = b.rot;
    M cov = J * estimate.P.topLeftCorner(21, 21) * J.transpose();
    if (!cov.allFinite() || !q.coeffs().allFinite() || !p.allFinite() ||
        !v.allFinite() || !w.allFinite()) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), steady_clock_, 1000,
          "[EST] Non-finite state/covariance, suppressing odometry");
      return false;
    }
    for (int i = 0; i < 6; i++)
      for (int j = 0; j < 6; j++) {
        msg.pose.covariance[6 * i + j] = cov(i, j);
        msg.twist.covariance[6 * i + j] = cov(i + 6, j + 6);
      }
    pub->publish(msg);
    if (publish_transform && tf) {
      TF t;
      t.transforms.resize(1);
      auto &tr = t.transforms[0];
      tr.header = msg.header;
      tr.child_frame_id = msg.child_frame_id;
      tr.transform.rotation = pose.orientation;
      tr.transform.translation.x = p.x();
      tr.transform.translation.y = p.y();
      tr.transform.translation.z = p.z();
      tf->publish(t);
    }
    return true;
  }

  void offerAnchor(int64_t stamp) {
    const auto health = filter.health();
    PredictionAnchor a;
    a.stamp = stamp;
    a.visual_stamp = std::llround(filter.stats.visual * 1e9);
    a.valid = filter.ready && filter.scale && filter.stats.mask == 63 &&
              (health == "TRACKING" || health == "DEGRADED") &&
              !filter.output.jump.size() &&
              std::abs(filter.t-stamp*1e-9) < 1e-6;
    if (a.valid) {
      a.state = filter.output.x;
      a.input_mask = filter.output.input_mask;
      a.input_age = filter.output.input_age;
      a.covariance = filter.output.P.topLeftCorner(21,21);
    }
    std::lock_guard<std::mutex> guard(prediction_mutex);
    pending_anchor = std::move(a);
    pending_mount = mounts.at(imu_frame);
    last_anchor = stamp;
  }
  void fastPredict(const Imu &m) {
    std::optional<PredictionAnchor> anchor;
    uint64_t epoch;
    {
      std::lock_guard<std::mutex> guard(prediction_mutex);
      epoch = prediction_epoch;
      if (executor_epoch != epoch) {
        predictor.reset();
        last_fast_status = -1;
        executor_epoch = epoch;
      }
      if (pending_anchor) {
        anchor = std::move(pending_anchor);
        pending_anchor.reset();
        prediction_mount = pending_mount;
      }
    }
    const auto &g = m.angular_velocity;
    const auto &a = m.linear_acceleration;
    const int64_t stamp = rclcpp::Time(m.header.stamp).nanoseconds();
    bool valid = predictor.push({stamp, V(g.x,g.y,g.z), V(a.x,a.y,a.z)},
                                std::move(anchor));
    // Reset can occur during replay; never publish a stale local frame.
    std::lock_guard<std::mutex> guard(prediction_mutex);
    if (epoch != prediction_epoch) return;
    if (valid) valid = publishOdom(predictor.estimate, prediction_mount, stamp, fast_odom, false);
    if (last_fast_status >= 0 && valid == last_fast_valid &&
        stamp-last_fast_status < 50000000LL) return;
    last_fast_status = stamp;
    last_fast_valid = valid;
    std::ostringstream ss;
    ss << "valid=" << valid << " imu_stamp_ns=" << stamp
       << " anchor_age_ms=" << predictor.anchorAgeNs()/1e6
       << " visual_age_ms=" << predictor.visualAgeNs()/1e6
       << " replayed=" << predictor.replayed;
    Status st;
    st.data = ss.str();
    fast_status->publish(st);
  }

public:
  Node() : rclcpp::Node("raviro") {
    // Apply CPU affinity before creating the worker, OpenCV team or any
    // rclcpp callback thread so new threads inherit the selected mask.
    const auto initial_allowed=currentThreadCpus();
    const std::string cpu_spec =
        startupParam("compute.cpu_affinity", std::string(""));
    if (!cpu_spec.empty()) {
      const auto &allowed = initial_allowed;
      const auto capacities = cpu_spec == "auto"
          ? readCpuCapacities(int(sysconf(_SC_NPROCESSORS_CONF)))
          : std::vector<int>{};
      if (cpu_spec == "auto" && capacities.empty())
        RCLCPP_WARN(get_logger(),
                    "[COMPUTE] cpu_capacity unavailable; cpu_affinity=auto is a no-op");
      cpu_cpus = resolveCpuAffinity(cpu_spec, allowed, capacities);
      if (!cpu_cpus.empty()) {
        if (!setCurrentThreadAffinity(cpu_cpus))
          RCLCPP_WARN(get_logger(), "[COMPUTE] cannot set CPU affinity %s: %s",
                      formatCpuList(cpu_cpus).c_str(), std::strerror(errno));
        else
          RCLCPP_INFO(get_logger(), "[COMPUTE] cpu_affinity=%s selected CPUs %s",
                      cpu_spec.c_str(), formatCpuList(cpu_cpus).c_str());
      } else {
        RCLCPP_INFO(get_logger(), "[COMPUTE] cpu_affinity=%s leaves CPUs unchanged",
                    cpu_spec.c_str());
      }
    }
    cfg.accel_limit = declare_parameter("accel_limit", cfg.accel_limit);
    cfg.gyro_limit = declare_parameter("gyro_limit", cfg.gyro_limit);
    cfg.window = declare_parameter("window", cfg.window);
    cfg.features = declare_parameter("features", cfg.features);
    cfg.landmarks_per_camera =
        declare_parameter("landmarks_per_camera", cfg.landmarks_per_camera);
    publish_prediction = declare_parameter("publish_prediction", false);
    cfg.jump = declare_parameter("jump", true);
    cfg.hybrid_imu = startupParam("imu.hybrid_input", false);
    cfg.gyro_sigma = startupParam("imu.gyro_sigma", .008);
    cfg.accel_sigma = startupParam("imu.accel_sigma", .12);
    cfg.init_duration = startupParam("imu.init_duration", .15);
    cfg.jerk = declare_parameter("jerk", cfg.jerk);
    cfg.angular = declare_parameter("angular", cfg.angular);
    cfg.pixel_sigma = declare_parameter("pixel_sigma", cfg.pixel_sigma);
    cfg.persistent_vision = startupParam("vision.persistent_updates", false);
    cfg.visual_innovation_gate = startupParam("vision.innovation_gate", false);
    cfg.gauge_consistency = startupParam("vision.gauge_consistency", false);
    cfg.gauge_projection = startupParam("vision.gauge_projection", true);
    cfg.transported_gauge = startupParam("vision.transported_gauge", false);
    cfg.batch_gauge = startupParam("vision.batch_gauge", false);
    cfg.fixed_linearization = startupParam("vision.fixed_linearization", false);
    cfg.feature_lifecycle = startupParam("vision.feature_lifecycle", false);
    cfg.two_view_mono = startupParam("vision.two_view_mono", false);
    cfg.anchored_triangulation = startupParam("vision.anchored_triangulation", false);
    cfg.reference_jacobians = startupParam("vision.reference_jacobians", false);
    cfg.sparse_visual_covariance = startupParam("vision.sparse_visual_covariance", false);
    cfg.flow_consensus = startupParam("vision.flow_consensus", false);
    cfg.robust_triangulation = startupParam("vision.robust_triangulation", false);
    cfg.robust_track_innovation = startupParam("vision.robust_track_innovation", false);
    cfg.mono_parallax_gate = startupParam("vision.mono_parallax_gate", false);
    cfg.paired_landmark_update = startupParam("vision.paired_landmark_update", false);
    cfg.mono_pixel_sigma = startupParam("vision.mono_pixel_sigma", -1.);
    if(cfg.robust_track_innovation&&!cfg.visual_innovation_gate)
      throw std::invalid_argument("robust_track_innovation requires innovation_gate");

    if(cfg.reference_jacobians && (!cfg.fixed_linearization || !cfg.batch_gauge || cfg.transported_gauge))
      throw std::invalid_argument("reference_jacobians requires fixed_linearization and batch_gauge, not transported_gauge");
    cfg.gauge_reset = startupParam("vision.gauge_reset", true);
    cfg.gauge_reset_landmarks = startupParam("vision.gauge_reset_landmarks", true);
    cfg.gauge_reset_msckf = startupParam("vision.gauge_reset_msckf", true);
    cfg.visual_gyro_bias_gain = startupParam("vision.gyro_bias_gain", 1.);
    cfg.rotation_tracking = startupParam("vision.rotation_tracking", false);
    cfg.gyro_bias_guard = startupParam("imu.gyro_bias_guard", false);
    cfg.zero_angular_rate_update = startupParam("imu.zero_angular_rate_update", true);
    cfg.gyro_bias_guard_band = startupParam("imu.gyro_bias_guard_band", .0005);
    cfg.gyro_bias_static_sigma = startupParam("imu.gyro_bias_static_sigma", .02);
    cfg.track_update_sec = startupParam("vision.track_update_sec", .12);
    cfg.max_factor_tracks = startupParam("vision.max_factor_tracks", 80);
    cfg.mono_features = startupParam("vision.mono_features", -1);
    cfg.mono_landmarks = startupParam("vision.mono_landmarks", -1);
    cfg.mono_factor_reserve = startupParam("vision.mono_factor_reserve", 0);
    cfg.mono_track_update_sec = startupParam("vision.mono_track_update_sec", -1.);
    cfg.async_tracks = startupParam("vision.async_tracks", false);
    cfg.retain_short_tracks = startupParam("vision.retain_short_tracks", false);
    cfg.rolling_visual_evidence = startupParam("vision.rolling_visual_evidence", false);
    cfg.batch_landmark_observations = startupParam("vision.batch_landmark_observations", false);
    cfg.stereo_temporal_gate = startupParam("vision.stereo_temporal_gate", false);
    if(cfg.paired_landmark_update&&cfg.batch_landmark_observations)
      throw std::invalid_argument("paired_landmark_update and batch_landmark_observations are exclusive");
    cfg.clone_horizon = startupParam("vision.clone_horizon", .32);
    stereo_priority = startupParam("compute.stereo_priority", false);
    balanced_visual_budget = startupParam("compute.balanced_visual_budget", false);
    cfg.native_image_parallel = startupParam("compute.native_image_parallel", false);
    cfg.prune_reverse_lk = startupParam("compute.prune_reverse_lk", false);
    cfg.parallel_lk = startupParam("compute.parallel_lk", false);
    parallel_rectify = startupParam("compute.parallel_rectify", false);
    cfg.refill_ratio = startupParam("compute.refill_ratio", 1.);
    const double mono_period = startupParam("compute.mono_min_period_ms",0.);
    if (!std::isfinite(mono_period) || mono_period<0. || mono_period>200.)
      throw std::invalid_argument("compute.mono_min_period_ms must be 0..200");
    mono_min_period=std::llround(mono_period*1e6);
    fast_enabled = startupParam("compute.fast_prediction", false);
    coalesce_stereo = startupParam("compute.coalesce_stereo", false);
    cfg.vision_threads = startupParam("compute.vision_threads", 1);
    const int opencv_threads = startupParam("compute.opencv_threads", 1);
    const double max_lag = startupParam("compute.max_visual_lag_ms", 0.);
    if (cfg.vision_threads < 1 || cfg.vision_threads > 8 ||
        opencv_threads < 1 || opencv_threads > 8 ||
        !std::isfinite(max_lag) || max_lag < 0 || max_lag > 5000)
      throw std::invalid_argument("compute: threads must be 1..8, max_visual_lag_ms 0..5000");
#ifndef _OPENMP
    if (cfg.vision_threads > 1)
      RCLCPP_WARN(get_logger(), "[COMPUTE] OpenMP unavailable; using serial visual jobs");
    cfg.vision_threads = 1;
#endif
    if(cfg.native_image_parallel && cfg.parallel_lk)
      throw std::invalid_argument("native image parallel and manual LK partition are mutually exclusive");
    cv::setNumThreads(opencv_threads);
    preprocess_threads=startupParam("compute.preprocess_threads",0);
    const std::string prep_affinity=startupParam("compute.preprocess_cpu_affinity",std::string("spare"));
    if(preprocess_threads<0 || preprocess_threads>3)
      throw std::invalid_argument("compute.preprocess_threads 0..3");
    std::vector<int> prep_cpus;
    if(preprocess_threads && prep_affinity=="spare" && !cpu_cpus.empty()) {
      for(int c:initial_allowed)
        if(std::find(cpu_cpus.begin(),cpu_cpus.end(),c)==cpu_cpus.end())prep_cpus.push_back(c);
      // Keep remaining little cores free for other applications; select up
      // to N spare cores rather than widening the estimator mask.
      if(prep_cpus.size()>size_t(preprocess_threads))
        prep_cpus.erase(prep_cpus.begin(),prep_cpus.end()-preprocess_threads);
    } else if(preprocess_threads && prep_affinity!="spare" && !prep_affinity.empty()) {
      prep_cpus=resolveCpuAffinity(prep_affinity,initial_allowed,
                                  readCpuCapacities(int(sysconf(_SC_NPROCESSORS_CONF))));
    }
    const double visual_budget_ms = startupParam("compute.visual_budget_ms", 820.);
    if (!std::isfinite(visual_budget_ms) || visual_budget_ms < 600. ||
        visual_budget_ms > 950.)
      throw std::invalid_argument("compute.visual_budget_ms must be 600..950");
    balanced_budget.duty_ms = visual_budget_ms;
    max_visual_lag = std::llround(max_lag * 1e6);
    cfg.camera_enabled[0] = startupParam("enable.left", true);
    cfg.camera_enabled[1] = startupParam("enable.right", true);
    cfg.camera_enabled[2] = startupParam("enable.mono", true);
    cfg.tof_enabled = startupParam("enable.tof", true);
    const std::string ledger_path =
        startupParam("diagnostics.ledger_path", std::string(""));
    const int ledger_capacity =
        startupParam("diagnostics.ledger_capacity", 8192);
    if (ledger_capacity < 64 || ledger_capacity > 1000000)
      throw std::invalid_argument(
          "diagnostics.ledger_capacity must be 64..1000000");
    cfg.diagnostic_ledger = !ledger_path.empty();
    cfg.diagnostic_capacity = size_t(ledger_capacity);
    cfg.diagnostic_record_imu =
        startupParam("diagnostics.record_imu", true);
    const auto p27_path=startupParam("p27.capture_path",std::string(""));
    p27_frontend_mode=startupParam("p27.frontend",std::string("shared"));
    if(p27_frontend_mode!="shared"&&p27_frontend_mode!="independent_rectified"&&
       p27_frontend_mode!="independent_native")
      throw std::invalid_argument("p27.frontend must be shared, independent_rectified or independent_native");
    if(p27_path.empty()&&p27_frontend_mode!="shared")
      throw std::invalid_argument("P27 independent frontend needs a capture path (offline only)");
    cfg.p27_capture=!p27_path.empty()&&p27_frontend_mode=="shared";
    if(!p27_path.empty()) {
      if(cfg.tof_enabled)throw std::invalid_argument("P27-A capture requires enable.tof=false");
      if(p27_path==ledger_path)throw std::invalid_argument("P27 capture and ledger paths must differ");
      p27_capture.open(p27_path,cfg);
      RCLCPP_WARN(get_logger(),"[P27] OFFLINE ONLY %s pixel/IMU capture: %s",p27_frontend_mode.c_str(),p27_path.c_str());
    }
    filter = Estimator(cfg);
    if (cfg.diagnostic_ledger) {
      ledger_file.open(ledger_path, std::ios::binary | std::ios::trunc);
      if (!ledger_file)
        throw std::runtime_error("cannot open diagnostic ledger: " + ledger_path);
      const DiagnosticFileHeader header{
          kDiagnosticMagic, kDiagnosticVersion, uint32_t(sizeof(DiagnosticEvent))};
      ledger_file.write(reinterpret_cast<const char *>(&header), sizeof(header));
      if (!ledger_file)
        throw std::runtime_error("cannot write diagnostic ledger header: " + ledger_path);
      ledger_open = true;
      RCLCPP_INFO(get_logger(), "[DIAG] ledger %s capacity=%d record_imu=%d",
                  ledger_path.c_str(), ledger_capacity,
                  int(cfg.diagnostic_record_imu));
    }
    predictor = FastPredictor(cfg);
    if (fast_enabled) {
      fast_odom = create_publisher<Odom>("/raviro/imu_propagate", 10);
      fast_status = create_publisher<Status>("/raviro/prediction_status", 10);
    }
    extrinsic_source = startupParam("extrinsics.source", std::string("tf"));
    if (extrinsic_source != "tf" && extrinsic_source != "yaml")
      throw std::invalid_argument("extrinsics.source must be tf or yaml");
    imu_frame = startupParam("frames.imu", imu_frame);
    if (imu_frame.empty())
      throw std::invalid_argument("frames.imu must be nonempty");
    std::set<std::string> frame_ids{imu_frame, "base_link"};
    for (int i = 0; i < 4; ++i) {
      names[i] = startupParam(std::string("frames.") + labels[i], names[i]);
      if (enabled(i) && (names[i].empty() || !frame_ids.insert(names[i]).second))
        throw std::invalid_argument(std::string("invalid/duplicate frame: ") + labels[i]);
    }
    if (extrinsic_source == "yaml") {
      mounts[imu_frame] = readMatrix("extrinsics.T_base_imu");
      const auto &base_imu = mounts.at(imu_frame);
      if (imu_frame == "base_link" &&
          ((base_imu.rot - R::Identity()).norm() > 1e-8 || base_imu.p.norm() > 1e-8))
        throw std::invalid_argument("IMU frame base_link requires identity T_base_imu");
      for (int i = 0; i < 4; ++i) {
        if (!enabled(i))
          continue;
        std::string key = std::string("extrinsics.T_imu_") + labels[i];
        mounts[names[i]] = compose(mounts.at(imu_frame), readMatrix(key));
        RCLCPP_INFO(get_logger(), "[CALIB] YAML %s loaded (IMU <- %s)",
                    key.c_str(), names[i].c_str());
      }
      RCLCPP_INFO(get_logger(), "[CALIB] YAML extrinsics loaded; static TF not required");
    } else if (imu_frame == "base_link") {
      mounts[imu_frame] = Pose{};
    }
    loadIntrinsics();
    for (int i=0; i<4; ++i) {
      const auto key = std::string("timing.") + labels[i] + "_offset_sec";
      double shift = startupParam(key,0.0);
      if (!std::isfinite(shift) || std::abs(shift) > .5)
        throw std::invalid_argument(key + ": expected finite offset within +/-0.5 s");
      offset_ns[i] = std::llround(shift * 1e9);
      if (enabled(i))
        RCLCPP_INFO(get_logger(), "[CALIB] %s stamp offset=%+.6fs", labels[i],shift);
    }
    const double tolerance = startupParam("timing.stereo_tolerance_ms",0.0);
    if (!std::isfinite(tolerance) || tolerance<0 || tolerance>10.)
      throw std::invalid_argument("timing.stereo_tolerance_ms must be 0..10");
    stereo_tolerance=std::llround(tolerance*1e6);
    RCLCPP_INFO(get_logger(), "[CALIB] stereo timestamp tolerance %.3f ms", tolerance);
    log_period = std::clamp(declare_parameter("log_period_sec", 1.0), .2, 60.);
    hold = 1000000LL *
           std::clamp<int64_t>(declare_parameter("reorder_ms", 40), 1, 300);
    if (max_visual_lag && max_visual_lag <= hold)
      throw std::invalid_argument("max_visual_lag_ms must be greater than reorder_ms (or zero)");
    if (stereo_tolerance >= hold)
      throw std::invalid_argument("stereo tolerance must be smaller than reorder_ms");
    odom = create_publisher<Odom>("/raviro/odometry", 10);
    status = create_publisher<Status>("/raviro/status", 10);
    const bool debug_enabled=startupParam("debug.images",false);
    debug_hz=startupParam("debug.image_hz",5.);
    if(!std::isfinite(debug_hz) || debug_hz<.1 || debug_hz>30.)
      throw std::invalid_argument("debug.image_hz must be 0.1..30");
    if(debug_enabled) {
      for(int i=0;i<4;++i)
        if(i<3 ? cfg.camera_enabled[i] : cfg.stereo_enabled())
          debug_pub[i]=create_publisher<Image>(std::string("/raviro/debug/")+
              (i<3?labels[i]:"stereo"),rclcpp::SensorDataQoS().keep_last(1));
    }
    if (declare_parameter("publish_tf", true))
      tf = create_publisher<TF>("/tf", 50);
    auto sensor = rclcpp::SensorDataQoS().keep_last(12);
    if (extrinsic_source == "tf") {
      listen<TF>(
        "/tf_static", rclcpp::QoS(50).reliable().transient_local(),
        [this](TF::ConstSharedPtr m) {
          for (auto &tr : m->transforms)
            if (tr.header.frame_id == "base_link" &&
                tr.child_frame_id != "base_link") {
              bool needed = tr.child_frame_id == imu_frame;
              for (int i = 0; i < 4; ++i)
                needed |= enabled(i) && tr.child_frame_id == names[i];
              if (!needed)
                continue;
              auto &p = tr.transform.translation;
              auto &q = tr.transform.rotation;
              Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
              if (std::abs(rot.norm() - 1) < .001 &&
                  V(p.x, p.y, p.z).allFinite()) {
                if (!mounts.count(tr.child_frame_id))
                  RCLCPP_INFO(get_logger(),
                              "[CALIB] TF base_link -> %s xyz=(%.3f %.3f %.3f)",
                              tr.child_frame_id.c_str(), p.x, p.y, p.z);
                mounts[tr.child_frame_id] = {
                    rot.normalized().toRotationMatrix(), V(p.x, p.y, p.z)};
              }
            }
        });
    }
    if (get_parameter("use_sim_time").as_bool())
      listen<Clock>("/clock", sensor, [this](Clock::ConstSharedPtr m) {
      int64_t ts = rclcpp::Time(m->clock).nanoseconds();
      if (ts + 100000000 < clock_stamp)
        reset();
      clock_stamp = ts;
    });
    listen<Imu>(startupParam("topics.imu", std::string("/imu/data")), rclcpp::SensorDataQoS().keep_last(512),
                [this](Imu::ConstSharedPtr m) {
                  if (m->header.frame_id == imu_frame) {
                    accepted(4);
                    enqueue<Imu>(m, 0);
                  } else
                    reject(4, "unexpected frame " + m->header.frame_id);
                }, 4);
    std::array<std::string, 4> topics = {"/sensors/stereo/left",
                                         "/sensors/stereo/right",
                                         "/sensors/mono", "/sensors/tof"};
    for (int i = 0; i < 4; i++) {
      const std::string prefix = std::string("topics.") + labels[i];
      const auto info_topic = startupParam(prefix + "_info", topics[i] + "/camera_info");
      const auto image_topic = startupParam(prefix + (i == 3 ? "_range" : "_image"),
                                            topics[i] + (i == 3 ? "/range" : "/image_raw"));
      if (!enabled(i))
        continue;
      if (!yaml_intrinsics[i])
        listen<Info>(
          info_topic, sensor,
          [this, i](Info::ConstSharedPtr m) {
            if (m->header.frame_id == names[i]) {
              if (!info[i])
                RCLCPP_INFO(get_logger(),
                            "[CALIB] %s CameraInfo %ux%u fx=%.1f fy=%.1f",
                            labels[i], m->width, m->height, m->k[0], m->k[4]);
              info[i] = m;
            } else {
              RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 3000,
                                   "[CALIB] %s CameraInfo frame mismatch: %s",
                                   labels[i], m->header.frame_id.c_str());
            }
          });
      listen<Image>(image_topic, sensor,
                    [this, i](Image::ConstSharedPtr m,ImagePrepPool::Ptr ticket) {
                      enqueue<Image>(m, i,std::move(ticket));
                    }, i);
    }
    RCLCPP_INFO(get_logger(),
                "[COMPUTE] dedicated ingress/estimator threads; vision_threads=%d "
                "opencv_threads=%d max_visual_lag=%.1fms budget_ms=%.0f cpu_cpus=%s",
                cfg.vision_threads, cv::getNumThreads(), max_lag,
                visual_budget_ms,
                cpu_cpus.empty() ? "unchanged" : formatCpuList(cpu_cpus).c_str());
    RCLCPP_INFO(get_logger(),
                "[START] hybrid_input=%d gauge_consistency=%d gyro_bias_gain=%.3f "
                "rotation_tracking=%d gyro_bias_guard=%d init_duration=%.2fs",
                int(cfg.hybrid_imu), int(cfg.gauge_consistency), cfg.visual_gyro_bias_gain,
                int(cfg.rotation_tracking), int(cfg.gyro_bias_guard), cfg.init_duration);
    RCLCPP_INFO(get_logger(),
                "[START] RAVIRO window=%d features=%d reorder=%.0fms "
                "accel_limit=%.2f gyro_limit=%.2f jump=%s log_period=%.1fs",
                cfg.window, cfg.features, hold / 1e6, cfg.accel_limit,
                cfg.gyro_limit, cfg.jump ? "on" : "off", log_period);
    RCLCPP_INFO(get_logger(),
                "[START] extrinsics=%s enabled_mask=0x%02x left=%d right=%d mono=%d tof=%d; "
                "initialization=%s",
                extrinsic_source.c_str(), enabled_mask(), int(enabled(0)),
                int(enabled(1)), int(enabled(2)), int(enabled(3)),
                cfg.stereo_enabled() ? "stereo+IMU" : "co-visible plane+visual+IMU");
    RCLCPP_INFO(get_logger(),
                "[START] Waiting for sensor images, required CameraInfo and stationary IMU%s. "
                "Output: /raviro/odometry, /raviro/status",
                extrinsic_source == "tf" ? " and static TF" : "");
    if (!cpu_cpus.empty()) {
      const int pinned = pinAllThreads(cpu_cpus);
      RCLCPP_INFO(get_logger(), "[COMPUTE] pinned %d existing node threads to CPUs %s",
                  pinned, formatCpuList(cpu_cpus).c_str());
    }
    if(preprocess_threads) {
      RCLCPP_INFO(get_logger(),"[COMPUTE] speculative image prep threads=%d cpu_cpus=%s (nonblocking fallback)",
                  preprocess_threads,prep_cpus.empty()?"inherited":formatCpuList(prep_cpus).c_str());
      prep_pool.start(preprocess_threads,[this,prep_cpus]{
        if(!prep_cpus.empty() && !setCurrentThreadAffinity(prep_cpus))
          RCLCPP_WARN(get_logger(),"[COMPUTE] prep affinity request failed");
      });
    }
    worker = std::thread([this] { runWorker(); });
  }
  ~Node() override {
    {
      std::lock_guard<std::mutex> lock(ingress_mutex);
      stop_worker = true;
    }
    ingress_cv.notify_one();
    if (worker.joinable()) worker.join();
    prep_pool.stop();
    p27_capture.finish();
    drainDiagnostics();
    if (ledger_file.is_open())
      ledger_file.close();
  }
};
} // namespace raviro
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<raviro::Node>());
  } catch (const std::exception &ex) {
    RCLCPP_FATAL(rclcpp::get_logger("raviro"), "[CONFIG] %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
