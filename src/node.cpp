#include "raviro.hpp"
#include "calibration.hpp"
#include "pinhole.hpp"
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <set>
#include <chrono>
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
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  rclcpp::Publisher<Odom>::SharedPtr odom;
  rclcpp::Publisher<Status>::SharedPtr status;
  rclcpp::Publisher<TF>::SharedPtr tf;
  rclcpp::TimerBase::SharedPtr timer;
  std::map<std::string, Pose> mounts;
  std::array<Info::ConstSharedPtr, 4> info;
  std::array<bool, 4> yaml_intrinsics{};
  std::array<ImageCalibration, 4> image_calibration;
  std::array<int64_t, 4> offset_ns{};
  int64_t stereo_tolerance = 0;
  uint64_t stereo_pairs = 0, async_pairs = 0;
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
    }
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
  double total_ms = 0, max_ms = 0, visual_ms = 0, tof_ms = 0;
  std::string previous_health;
  int previous_mask = -1, previous_events = 0, previous_confirmed = 0,
      previous_rejected = 0, previous_uncertain = 0;
  bool logged_ready = false, logged_scale = false, logged_stereo = false;
  V last_gyro = V::Zero(), last_accel = V::Zero();
  static double elapsed(Tick::time_point start) {
    return std::chrono::duration<double>(Tick::now() - start).count();
  }
  void receive(int i) {
    input[i].received++;
    input[i].seen = Tick::now();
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
        "max=%.3fms last_visual=%.2fms last_tof=%.2fms",
        (odom_count - previous_odom) / dt, queue.size(), late, overflow,
        batches ? total_ms / batches : 0., max_ms, visual_ms, tof_ms);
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
    filter = Estimator(cfg);
    queue.clear();
    last = latest = published = -1;
    resets++;
    logged_ready = logged_scale = logged_stereo = false;
    visual_ms = tof_ms = 0;
    previous_health.clear();
    previous_mask = -1;
    previous_events = previous_confirmed = previous_rejected =
        previous_uncertain = 0;
    RCLCPP_WARN(get_logger(), "Time discontinuity, resetting local frame (%d)",
                resets);
  }
  template <class Msg, class F>
  void listen(std::string topic, const rclcpp::QoS &qos, F fn) {
    subs.push_back(create_subscription<Msg>(
        topic, qos, [fn](typename Msg::ConstSharedPtr m) { fn(m); }));
  }
  template <class Msg> void enqueue(std::shared_ptr<const Msg> m, int i) {
    int64_t t = rclcpp::Time(m->header.stamp).nanoseconds();
    if constexpr (!std::is_same_v<Msg, Imu>)
      t += offset_ns.at(i);
    if (t < 0 || t <= last) {
      late++;
      return;
    }
    latest = std::max(latest, t);
    if constexpr (std::is_same_v<Msg, Imu>)
      queue[t].imu = m;
    else
      queue[t].image.at(i) = m;
    if (queue.size() > 512) {
      queue.erase(queue.begin());
      overflow++;
      late++;
    }
  }
  cv::Mat decode(const Image &m, int i) {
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
      return cal.rectify(input);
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
    if (batch.imu) {
      auto &g = batch.imu->angular_velocity;
      auto &a = batch.imu->linear_acceleration;
      last_gyro = V(g.x, g.y, g.z);
      last_accel = V(a.x, a.y, a.z);
      filter.imu(time, last_gyro, last_accel);
    }
    std::array<cv::Mat, 3> frames;
    bool any = false;
    for (int i = 0; i < 4; i++)
      if (batch.image[i]) {
        auto mat = decode(*batch.image[i], i);
        if (mat.empty())
          continue;
        if (i == 3) {
          auto began = Tick::now();
          filter.range(time, mat);
          tof_ms = elapsed(began) * 1000;
        } else {
          frames[i] = mat;
          any = true;
        }
      }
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
      filter.images(time, frames);
      visual_ms = elapsed(began) * 1000;
    }
    transitions();
    if (published < 0 || stamp - published >= 10000000 || any) {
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
      ++async_pairs;
      if (!it->second.imu && std::none_of(it->second.image.begin(),it->second.image.end(),
                                         [](const auto &m){return bool(m);}))
        queue.erase(it);
      return;
    }
  }
  void drain() {
    if (!mounts.count(imu_frame))
      return;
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
      try {
        auto began = Tick::now();
        process(last, entry.mapped());
        double ms = elapsed(began) * 1000;
        ++batches;
        total_ms += ms;
        max_ms = std::max(ms, max_ms);
      } catch (const std::exception &ex) {
        RCLCPP_ERROR(get_logger(), "%s", ex.what());
        reset();
        break;
      }
    }
  }
  void report(int64_t stamp) {
    auto &f = filter;
    auto &s = f.stats;
    std::ostringstream out;
    out << f.health() << " mode="
        << (f.output.jump.size() ? "SUSPECTED_IMPACT"
            : f.t - s.event < .2 ? "RECOVERY"
                                 : "SMOOTH")
        << " scale=" << f.scale << " scale_source=" << s.scale_source
        << " stereo_pairs=" << stereo_pairs << " async_pairs=" << async_pairs
        << " enabled_mask=" << enabled_mask() << " stereo=" << s.stereo << " mono=" << s.mono
        << " right=" << s.right << " planes=" << s.planes
        << " clips=" << s.clips << " jumps=" << s.events
        << " confirmed=" << s.confirmed << " rejected=" << s.rejected
        << " uncertain=" << s.uncertain << " score=" << s.score
        << " late=" << late << " reset_id=" << resets << " imu_mask=" << s.mask
        << " plane_visual=" << s.visual_plane << " map_visual=" << s.visual_map
        << " map_count=" << s.map_count << " map_added=" << s.map_added
        << " map_rejected=" << s.map_rejected
        << " retained_anchors=" << s.retained_anchors << " pose_valid="
        << (f.health() == "TRACKING" || f.health() == "DEGRADED")
        << " predicted=" << (f.health() == "COASTING" || f.health() == "LOST")
        << " mono_used=" << s.visual_by_camera[2]
        << " age_left=" << f.t - s.camera_time[0]
        << " age_right=" << f.t - s.camera_time[1]
        << " age_mono=" << f.t - s.camera_time[2] << " age_imu=" << f.t - s.imu
        << " age_visual=" << f.t - s.visual << " age_tof=" << f.t - s.tof;
    Status st;
    st.data = out.str();
    status->publish(st);
    if (!f.ready || !f.scale ||
        (!publish_prediction &&
         (f.health() == "LOST" || f.health() == "COASTING")) ||
        std::abs(f.t - stamp * 1e-9) > 1e-6)
      return;
    const auto &x = f.output.x;
    const auto &b = mounts.at(imu_frame);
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
    M cov = J * f.output.P.topLeftCorner(21, 21) * J.transpose();
    if (!cov.allFinite() || !q.coeffs().allFinite() || !p.allFinite() ||
        !v.allFinite() || !w.allFinite()) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), steady_clock_, 1000,
          "[EST] Non-finite state/covariance, suppressing odometry");
      return;
    }
    for (int i = 0; i < 6; i++)
      for (int j = 0; j < 6; j++) {
        msg.pose.covariance[6 * i + j] = cov(i, j);
        msg.twist.covariance[6 * i + j] = cov(i + 6, j + 6);
      }
    odom->publish(msg);
    odom_count++;
    if (tf) {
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
  }

public:
  Node() : rclcpp::Node("raviro") {
    cfg.accel_limit = declare_parameter("accel_limit", cfg.accel_limit);
    cfg.gyro_limit = declare_parameter("gyro_limit", cfg.gyro_limit);
    cfg.window = declare_parameter("window", cfg.window);
    cfg.features = declare_parameter("features", cfg.features);
    cfg.landmarks_per_camera =
        declare_parameter("landmarks_per_camera", cfg.landmarks_per_camera);
    publish_prediction = declare_parameter("publish_prediction", false);
    cfg.jump = declare_parameter("jump", true);
    cfg.jerk = declare_parameter("jerk", cfg.jerk);
    cfg.angular = declare_parameter("angular", cfg.angular);
    cfg.pixel_sigma = declare_parameter("pixel_sigma", cfg.pixel_sigma);
    cfg.camera_enabled[0] = startupParam("enable.left", true);
    cfg.camera_enabled[1] = startupParam("enable.right", true);
    cfg.camera_enabled[2] = startupParam("enable.mono", true);
    cfg.tof_enabled = startupParam("enable.tof", true);
    filter = Estimator(cfg);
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
    if (stereo_tolerance >= hold)
      throw std::invalid_argument("stereo tolerance must be smaller than reorder_ms");
    odom = create_publisher<Odom>("/raviro/odometry", 10);
    status = create_publisher<Status>("/raviro/status", 10);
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
                  receive(4);
                  if (m->header.frame_id == imu_frame) {
                    accepted(4);
                    enqueue<Imu>(m, 0);
                  } else
                    reject(4, "unexpected frame " + m->header.frame_id);
                });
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
                    [this, i](Image::ConstSharedPtr m) {
                      receive(i);
                      enqueue<Image>(m, i);
                    });
    }
    timer = create_wall_timer(std::chrono::milliseconds(3), [this]() {
      drain();
      log_summary();
    });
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
  }
};
} // namespace raviro
int main(int argc, char **argv) {
  cv::setNumThreads(1);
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
