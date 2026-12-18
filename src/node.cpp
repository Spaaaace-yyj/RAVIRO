#include "raviro.hpp"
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
  Estimator filter;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  rclcpp::Publisher<Odom>::SharedPtr odom;
  rclcpp::Publisher<Status>::SharedPtr status;
  rclcpp::Publisher<TF>::SharedPtr tf;
  rclcpp::TimerBase::SharedPtr timer;
  std::map<std::string, Pose> mounts;
  std::array<Info::ConstSharedPtr, 4> info;
  std::map<int64_t, Batch> queue;
  int64_t last = -1, latest = -1, clock_stamp = -1, published = -1, hold;
  int late = 0, resets = 0;
  const std::array<std::string, 4> names = {
      "stereo_left_optical_frame", "stereo_right_optical_frame",
      "mono_optical_frame", "tof_optical_frame"};
  void reset() {
    filter = Estimator(cfg);
    queue.clear();
    last = latest = published = -1;
    resets++;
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
    if (t <= last) {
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
      late++;
    }
  }
  cv::Mat decode(const Image &m, int i) {
    if (!info[i] || !mounts.count(names[i]) || m.header.frame_id != names[i])
      return {};
    auto &ci = *info[i];
    auto &k = ci.k;
    if (ci.width != m.width || ci.height != m.height || !m.width || !m.height ||
        m.is_bigendian || m.encoding != (i == 3 ? "32FC1" : "mono8") ||
        m.step < size_t(m.width) * (i == 3 ? 4 : 1) ||
        m.data.size() != size_t(m.step) * m.height || !(k[0] > 0 && k[4] > 0) ||
        !std::isfinite(k[0] + k[4] + k[2] + k[5]) ||
        std::any_of(ci.d.begin(), ci.d.end(), [](double d) { return d != 0; }))
      return {};
    if (i == 3 && (m.width != 8 || m.height != 8))
      return {};
    auto &c = filter.cam[i];
    const auto &b = mounts.at("imu_link");
    const auto &p = mounts.at(names[i]);
    c.rot = b.rot.transpose() * p.rot;
    c.p = b.rot.transpose() * (p.p - b.p);
    c.fx = k[0];
    c.fy = k[4];
    c.cx = k[2];
    c.cy = k[5];
    return cv::Mat(m.height, m.width, i == 3 ? CV_32FC1 : CV_8UC1,
                   const_cast<uint8_t *>(m.data.data()), m.step);
  }
  void process(int64_t stamp, const Batch &batch) {
    double time = stamp * 1e-9;
    if (batch.imu) {
      auto &g = batch.imu->angular_velocity;
      auto &a = batch.imu->linear_acceleration;
      filter.imu(time, V(g.x, g.y, g.z), V(a.x, a.y, a.z));
    }
    std::array<cv::Mat, 3> frames;
    bool any = false;
    for (int i = 0; i < 4; i++)
      if (batch.image[i]) {
        auto mat = decode(*batch.image[i], i);
        if (mat.empty())
          continue;
        if (i == 3)
          filter.range(time, mat);
        else {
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
          std::abs(info[1]->p[3] + r.fx * base.x()) > .01 ||
          frames[0].size() != frames[1].size() ||
          std::abs(l.fx - r.fx) + std::abs(l.fy - r.fy) +
                  std::abs(l.cy - r.cy) + std::abs(l.cx - r.cx) >
              .01) {
        RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 3000,
            "Stereo TF/projection mismatch, ignoring right image");
        frames[1].release();
      }
    }
    if (any)
      filter.images(time, frames);
    if (published < 0 || stamp - published >= 10000000 || any) {
      report(stamp);
      published = stamp;
    }
  }
  void drain() {
    if (!mounts.count("imu_link"))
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
      try {
        process(last, entry.mapped());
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
        << " scale=" << f.scale << " stereo=" << s.stereo << " mono=" << s.mono
        << " right=" << s.right << " planes=" << s.planes
        << " clips=" << s.clips << " jumps=" << s.events
        << " confirmed=" << s.confirmed << " rejected=" << s.rejected
        << " uncertain=" << s.uncertain << " score=" << s.score
        << " late=" << late << " reset_id=" << resets << " imu_mask=" << s.mask
        << " age_left=" << f.t - s.camera_time[0]
        << " age_right=" << f.t - s.camera_time[1]
        << " age_mono=" << f.t - s.camera_time[2] << " age_imu=" << f.t - s.imu
        << " age_visual=" << f.t - s.visual << " age_tof=" << f.t - s.tof;
    Status st;
    st.data = out.str();
    status->publish(st);
    if (!f.ready || !f.scale || f.health() == "LOST" ||
        std::abs(f.t - stamp * 1e-9) > 1e-6)
      return;
    const auto &x = f.output.x;
    const auto &b = mounts.at("imu_link");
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
    if (!cov.allFinite() || !p.allFinite() || !v.allFinite() || !w.allFinite())
      return;
    for (int i = 0; i < 6; i++)
      for (int j = 0; j < 6; j++) {
        msg.pose.covariance[6 * i + j] = cov(i, j);
        msg.twist.covariance[6 * i + j] = cov(i + 6, j + 6);
      }
    odom->publish(msg);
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
    cfg.jump = declare_parameter("jump", true);
    cfg.jerk = declare_parameter("jerk", cfg.jerk);
    cfg.angular = declare_parameter("angular", cfg.angular);
    cfg.pixel_sigma = declare_parameter("pixel_sigma", cfg.pixel_sigma);
    filter = Estimator(cfg);
    hold = 1000000LL *
           std::clamp<int64_t>(declare_parameter("reorder_ms", 40), 1, 300);
    odom = create_publisher<Odom>("/raviro/odometry", 10);
    status = create_publisher<Status>("/raviro/status", 10);
    if (declare_parameter("publish_tf", true))
      tf = create_publisher<TF>("/tf", 50);
    auto sensor = rclcpp::SensorDataQoS().keep_last(12);
    listen<TF>("/tf_static", rclcpp::QoS(50).reliable().transient_local(),
               [this](TF::ConstSharedPtr m) {
                 for (auto &tr : m->transforms)
                   if (tr.header.frame_id == "base_link") {
                     auto &p = tr.transform.translation;
                     auto &q = tr.transform.rotation;
                     Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
                     if (std::abs(rot.norm() - 1) < .001 &&
                         V(p.x, p.y, p.z).allFinite())
                       mounts[tr.child_frame_id] = {
                           rot.normalized().toRotationMatrix(),
                           V(p.x, p.y, p.z)};
                   }
               });
    listen<Clock>("/clock", sensor, [this](Clock::ConstSharedPtr m) {
      int64_t ts = rclcpp::Time(m->clock).nanoseconds();
      if (ts + 100000000 < clock_stamp)
        reset();
      clock_stamp = ts;
    });
    listen<Imu>("/imu/data", rclcpp::SensorDataQoS().keep_last(512),
                [this](Imu::ConstSharedPtr m) {
                  if (m->header.frame_id == "imu_link")
                    enqueue<Imu>(m, 0);
                });
    std::array<std::string, 4> topics = {"/sensors/stereo/left",
                                         "/sensors/stereo/right",
                                         "/sensors/mono", "/sensors/tof"};
    for (int i = 0; i < 4; i++) {
      listen<Info>(topics[i] + "/camera_info", sensor,
                   [this, i](Info::ConstSharedPtr m) {
                     if (m->header.frame_id == names[i])
                       info[i] = m;
                   });
      listen<Image>(
          topics[i] + (i == 3 ? "/range" : "/image_raw"), sensor,
          [this, i](Image::ConstSharedPtr m) { enqueue<Image>(m, i); });
    }
    timer =
        create_wall_timer(std::chrono::milliseconds(3), [this]() { drain(); });
  }
};
} // namespace raviro
int main(int argc, char **argv) {
  cv::setNumThreads(1);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<raviro::Node>());
  rclcpp::shutdown();
}
