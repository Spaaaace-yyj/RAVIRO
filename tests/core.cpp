#include "raviro.hpp"
#include "calibration.hpp"
#include <opencv2/imgproc.hpp>
#include <iostream>
using namespace raviro;
void check(bool ok, const char *detail) {
  if (!ok)
    throw std::runtime_error(detail);
}
static void optionalSensors(bool hybrid) {
  const std::vector<double> matrix{
      0., -1., 0., .1, 1., 0., 0., .2, 0., 0., 1., .3, 0., 0., 0., 1.};
  auto p = poseFromMatrix(matrix, "test");
  Pose child{R::Identity(), V(1, 0, 0)};
  check((compose(p, child).p - V(.1, 1.2, .3)).norm() < 1e-12,
        "row-major transform direction/composition");
  auto invalidMatrix = [](const std::vector<double> &v) {
    try { poseFromMatrix(v, "test"); }
    catch (const std::invalid_argument &) { return true; }
    return false;
  };
  auto reflection = matrix;
  reflection[10] = -1.;
  auto bad_row = matrix;
  bad_row[15] = 0.;
  check(invalidMatrix({1.}) && invalidMatrix(reflection) &&
            invalidMatrix(bad_row), "invalid YAML matrices rejected");

  Config stereo;
  stereo.hybrid_imu = hybrid;
  stereo.camera_enabled[2] = false;
  stereo.tof_enabled = false;
  Estimator s(stereo);
  s.ready = s.scale = true;
  s.t = s.stats.metric = s.stats.visual = s.stats.imu = 1.;
  s.stats.camera_time = {1., 1., -100.};
  s.stats.mask = 63;
  check(s.health() == "TRACKING", "disabled inputs do not degrade health");
  s.range(2., cv::Mat::ones(8, 8, CV_32FC1));
  s.images(2., {cv::Mat(), cv::Mat(), cv::Mat::ones(10, 10, CV_8UC1)});
  check(s.t == 1. && s.stats.planes == 0 && s.stats.tof_result == "disabled",
        "disabled sensors are ignored by core");
  s.stats.camera_time[1] = 0.;
  check(s.health() == "DEGRADED", "enabled camera timeout still degrades");

  Estimator stereo_only(stereo);
  cv::Mat left(240, 320, CV_8UC1), right;
  cv::RNG texture(7);
  texture.fill(left, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(left, left, {3, 3}, .6);
  cv::Mat translation = (cv::Mat_<double>(2, 3) << 1, 0, -8, 0, 1, 0);
  cv::warpAffine(left, right, translation, left.size());
  for (int i = 0; i < 2; ++i) {
    auto &c = stereo_only.cam[i];
    c.fx = c.fy = 200.;
    c.cx = 159.5; c.cy = 119.5;
    c.p.x() = .04 * i;
  }
  V gravity = 9.81 * V::UnitZ();
  for (int i = 0; i < 100; ++i)
    stereo_only.imu(.002 * i, V::Zero(), gravity);
  for (int i = 0; i < 15; ++i) {
    double t = .2 + i * .033;
    stereo_only.imu(t, V::Zero(), gravity);
    stereo_only.images(t, {left, right, cv::Mat()});
  }
  check(stereo_only.scale && stereo_only.stats.scale_source == 1 &&
            stereo_only.health() == "TRACKING",
        "stereo-only cold initialization without mono and ToF");

  Config plane;
  plane.hybrid_imu = hybrid;
  plane.camera_enabled = {false, false, true};
  plane.tof_enabled = false;
  bool rejected = false;
  try { Estimator invalid(plane); }
  catch (const std::invalid_argument &) { rejected = true; }
  check(rejected, "unsupported monocular IMU-only cold start rejected");
  plane.tof_enabled = true;
  auto simulate = [&](int camera, bool overlap) {
    plane.camera_enabled.fill(false);
    plane.camera_enabled[camera] = true;
    Estimator e(plane);
    V g = 9.81 * V::UnitZ();
    for (int i = 0; i < 100; ++i)
      e.imu(.002 * i, V::Zero(), g);
    auto &tof = e.cam[3], &c = e.cam[camera];
    tof.fx = tof.fy = 5.;
    tof.cx = tof.cy = 3.5;
    tof.rot = expSO3(V(std::acos(-1.), 0, 0));
    c.fx = c.fy = 200.;
    c.cx = 159.5; c.cy = 119.5;
    c.rot = overlap ? tof.rot : R::Identity();
    cv::Mat ranges(8, 8, CV_32FC1);
    for (int y = 0; y < 8; ++y)
      for (int x = 0; x < 8; ++x)
        ranges.at<float>(y, x) = tof.ray(x, y).norm();
    cv::Mat image(240, 320, CV_8UC1);
    cv::RNG rng(42);
    rng.fill(image, cv::RNG::UNIFORM, 0, 255);
    cv::GaussianBlur(image, image, {3, 3}, .6);
    std::array<cv::Mat, 3> frames;
    frames[camera] = image;
    for (int i = 0; i < 15; ++i) {
      double t = .2 + i * .033;
      e.imu(t, V::Zero(), g);
      e.range(t, ranges);
      e.images(t, frames);
    }
    if (overlap) {
      check(e.scale && e.stats.scale_source == 2 && e.health() == "TRACKING",
            "co-visible camera+ToF cold initialization");
      check(e.output.x.p.norm() < .02 && e.output.P.allFinite(),
            "stationary plane+visual pose remains finite and near origin");
    } else {
      check(!e.scale && e.health() == "INITIALIZING",
            "non-overlap must not fake metric initialization");
    }
  };
  simulate(2, true);
  simulate(0, true);
  simulate(1, true);
  simulate(2, false);
  std::cout << "YAML transform, disabled sensors, plane visual initialization passed\n";
}
static void parallelEquivalence(bool hybrid) {
  cv::setNumThreads(1);
  Config serial, multi;
  serial.hybrid_imu = multi.hybrid_imu = hybrid;
  serial.tof_enabled = multi.tof_enabled = false;
  multi.vision_threads = 3;
  Estimator a(serial), b(multi);
  cv::Mat left(240, 320, CV_8UC1), mono;
  cv::RNG rng(112);
  rng.fill(left, cv::RNG::UNIFORM, 0, 255);
  mono = left.clone();
  rng.fill(mono, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(left, left, {3,3}, .6);
  cv::GaussianBlur(mono, mono, {3,3}, .6);
  for (auto *e : {&a, &b}) {
    for (int i = 0; i < 3; ++i) {
      auto &c = e->cam[i];
      c.fx = c.fy = 200.;
      c.cx = 159.5;
      c.cy = 119.5;
      c.p.x() = i == 1 ? .04 : 0.;
    }
  }
  const V g = 9.81 * V::UnitZ();
  for (int i = 0; i < 100; ++i) {
    a.imu(i*.002, V::Zero(), g);
    b.imu(i*.002, V::Zero(), g);
  }
  bool exercised_factors = false;
  for (int i = 0; i < 30; ++i) {
    cv::Mat l, r, m;
    cv::Mat shift = (cv::Mat_<double>(2,3) << 1,0,-.15*i,0,1,0);
    cv::warpAffine(left, l, shift, left.size());
    shift.at<double>(0,2) -= 8.;
    cv::warpAffine(left, r, shift, left.size());
    cv::warpAffine(mono, m, shift, mono.size());
    if (i >= 15 && i < 20) r = cv::Mat::zeros(r.size(),r.type());
    const double t = .2 + .033*i;
    for (auto *e : {&a, &b}) {
      e->imu(t, V::Zero(), g);
      e->images(t, {l,r,m});
    }
    exercised_factors |= a.stats.visual_candidates >= 16;
    check(a.health() == b.health() && a.scale == b.scale &&
          a.stats.features == b.stats.features &&
          a.stats.visual_by_camera == b.stats.visual_by_camera &&
          a.stats.visual_candidates == b.stats.visual_candidates,
          "parallel diagnostics differ");
    check((a.output.x.p-b.output.x.p).norm() < 1e-9 &&
          (a.output.x.rot-b.output.x.rot).norm() < 1e-9 &&
          (a.output.x.v-b.output.x.v).norm() < 1e-9 &&
          a.output.P.rows() == b.output.P.rows() &&
          (a.output.P-b.output.P).norm() < 1e-9,
          "parallel state/covariance differs");
  }
  check(exercised_factors && a.scale && b.scale, "parallel stereo factors not exercised");
  std::cout << "1 vs 3 vision threads: state, covariance and diagnostics agree\n";
}
int main() {
  parallelEquivalence(false);
  parallelEquivalence(true);
  cv::setNumThreads(1);
  optionalSensors(false);
  optionalSensors(true);
  Estimate event;
  event.clone(0);
  auto origin = event.P;
  event.propose();
  event.resolve(false);
  check((event.P - origin).norm() < 1e-10,
        "conditioning on zero jump restores prior");
  // Insert and remove pose clones while landmarks retain the correct layout.
  Estimate map;
  map.clone(0);
  M W = M::Zero(3, map.P.rows());
  W.block<3, 3>(0, 3).setIdentity();
  M old = map.P;
  map.augmentLandmark({1, V(1, 2, 3), 0}, W, .01 * R::Identity());
  check((map.P.topLeftCorner(old.rows(), old.cols()) - old).norm() < 1e-12,
        "landmark augmentation preserves prior marginal");
  check((map.P.bottomLeftCorner(3, old.cols()) - W * old).norm() < 1e-12,
        "landmark augmentation keeps cross covariance");
  map.clone(1);
  check(map.landmarkIndex(1) == map.firstLandmark(), "landmark after clone");
  D dx = D::Zero(map.P.rows());
  dx.segment<3>(map.landmarkIndex(1)) = V(.1, .2, .3);
  map.correct(dx);
  check((map.landmarks[0].p - V(1.1, 2.2, 3.3)).norm() < 1e-12,
        "landmark correction");
  M before = map.P;
  map.propose();
  map.resolve(false);
  check((map.P - before).norm() < 1e-10, "landmark preserved across jump");
  map.pop();
  map.eraseLandmark(0);
  map.pop();
  check(map.P.rows() == 24, "landmark and clone removal");
  Estimate x;
  x.P.setZero();
  x.x.a = V(1, 0, 0);
  x.propagate(.1, Config{});
  check(std::abs(x.x.p.x() - .005) < 1e-10, "position");
  check(std::abs(x.P(3, 9) - .1 / 6) < 1e-10, "jerk covariance");
  check(std::abs(x.P(0, 12) - .045) < 1e-10, "rotation covariance");
  Estimator e;
  V g = 9.81 * V::UnitZ();
  for (int i = 0; i < 100; i++)
    e.imu(.002 * i, V::Zero(), g);
  check(e.ready && !e.scale, "startup");
  check(e.stats.init_samples >= 20, "initialization progress");
  e.imu(.2, V(35, 0, 0), g);
  check(e.stats.clips == 1 && e.stats.events == 0, "gyro saturation");
  e.imu(.202, V::Zero(), V(160, 0, 9.81));
  check(e.stats.events == 1 && e.stats.clips == 2 && e.output.x.v.norm() < 1e-6,
        "jump continuity");
  check(e.output.P(6, 6) > 3, "jump variance");
  auto &c = e.cam[3];
  c.fx = c.fy = 10;
  c.cx = c.cy = 3.5;
  c.rot = expSO3(V(std::acos(-1.), 0, 0));
  cv::Mat a(8, 8, CV_32FC1);
  for (int y = 0; y < 8; y++)
    for (int i = 0; i < 8; i++)
      a.at<float>(y, i) = c.ray(i, y).norm();
  auto P = e.output.P;
  e.range(.202, a);
  check(
      e.stats.planes == 1 &&
          (P.topLeftCorner(21, 21) - e.output.P.topLeftCorner(21, 21)).norm() <
              1e-9,
      "no information from new plane");
  check(e.stats.tof_valid == 64 && e.stats.tof_inliers == 64 &&
            e.stats.tof_result == "plane initialized",
        "plane diagnostics");
  e.range(.302, a * 1.06);
  check(e.stats.tof_result == "fused", "plane update diagnostics");
  check(e.output.x.p.z() > .04 && std::abs(e.output.x.p.x()) < .001,
        "range correction");
  e.range(.304, cv::Mat::zeros(8, 8, CV_32FC1));
  check(e.stats.tof_valid == 0 && e.stats.tof_inliers == 0 &&
            e.stats.tof_result == "too few valid ranges",
        "invalid range diagnostics");
  for (int i = 0; i < 10; i++) {
    e.output.clone(i);
    e.output.pop();
  }
  check(e.output.P.rows() == e.output.firstPose(), "marginal size");
  std::cout
      << "motion, saturation, plane augmentation, marginalization passed\n";
}
