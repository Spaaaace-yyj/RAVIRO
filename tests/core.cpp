#include "raviro.hpp"
#include <iostream>
using namespace raviro;
void check(bool ok, const char *detail) {
  if (!ok)
    throw std::runtime_error(detail);
}
int main() {
  Estimate event;
  event.clone(0);
  auto origin = event.P;
  event.propose();
  event.resolve(false);
  check((event.P - origin).norm() < 1e-10,
        "conditioning on zero jump restores prior");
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
