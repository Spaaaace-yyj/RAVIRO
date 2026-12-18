#pragma once
#include <Eigen/Dense>
#include <array>
#include <deque>
#include <opencv2/core.hpp>
#include <string>
#include <vector>
namespace raviro {
using V = Eigen::Vector3d;
using R = Eigen::Matrix3d;
using M = Eigen::MatrixXd;
using D = Eigen::VectorXd;
struct Pose {
  R rot = R::Identity();
  V p = V::Zero();
};
struct Camera : Pose {
  double fx = 0, fy = 0, cx = 0, cy = 0;
  V ray(double x, double y) const { return V((x - cx) / fx, (y - cy) / fy, 1); }
};
struct Config {
  double accel_limit = 156.96, gyro_limit = 34.9, jerk = 10, angular = 3,
         pixel_sigma = .65;
  int features = 70, window = 8;
  bool jump = true;
};
struct State : Pose {
  V v = V::Zero(), a = V::Zero(), w = V::Zero(), bg = V::Zero(), ba = V::Zero();
};
struct Sample {
  double t;
  int camera;
  cv::Point2f pixel;
};
using Track = std::vector<Sample>;
struct Frontend {
  cv::Mat last;
  std::vector<Track> tracks;
  double stamp = -1;
  void track(double, int, const cv::Mat &, const cv::Mat &, int,
             std::vector<Track> &);
};
struct Clone : Pose {
  double t;
};
struct Estimate {
  State x;
  D jump;
  int firstPose() const { return 24 + jump.size(); }
  void propose();
  void resolve(bool keep);
  // [body(21), plane normal tangent + offset(3), camera-time body poses(6
  // each)]
  M P;
  V n = V::UnitZ();
  double d = 0;
  std::deque<Clone> poses;
  Estimate();
  void propagate(double dt, const Config &);
  void correct(const D &);
  void update(const M &, const D &, double sigma);
  void clone(double);
  void pop();
};
struct Stats {
  int clips = 0, events = 0, planes = 0, stereo = 0, mono = 0, right = 0,
      confirmed = 0, rejected = 0, uncertain = 0, used_axes = 0;
  double score = 0;
  // Latest frame diagnostics; do not affect fusion or covariance.
  int init_samples = 0, init_resets = 0, tof_valid = 0, tof_inliers = 0;
  int visual_tracks = 0, visual_stereo = 0, visual_candidates = 0;
  std::array<int, 3> features = {0, 0, 0};
  // Current-time accepted tracks, grouped by the reference camera.
  std::array<int, 3> visual_by_camera = {0, 0, 0};
  std::array<bool, 3> blank = {false, false, false};
  int visual_plane = 0;
  double plane_metric = -100, plane_since = -100;
  std::string tof_result = "waiting", visual_result = "waiting";
  std::array<double, 3> camera_time = {-100, -100, -100};
  int mask = 0;
  double visual = -100, metric = -100, tof = -100, imu = -100, event = -100;
};
struct Estimator {
  explicit Estimator(Config config = {});
  Config cfg;
  std::array<Camera, 4> cam;
  Estimate prior, output;
  Stats stats;
  double t = -1;
  bool ready = false, scale = false;
  void imu(double, const V &, const V &);
  void range(double, const cv::Mat &);
  void images(double, const std::array<cv::Mat, 3> &);
  std::string health() const;

private:
  std::array<Frontend, 3> front;
  V ga = V::Zero(), gw = V::Zero();
  int init = 0, bad_planes = 0;
  bool plane = false;
  double start = -1, last_init = -1;
  void advance(double);
  void decide();
  void fuse(Estimate &, const std::vector<Track> &, bool);
};
R skew(const V &);
R expSO3(const V &);
R jr(const V &);
} // namespace raviro
