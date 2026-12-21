#include "raviro.hpp"
#include <random>
namespace raviro {
// Compress the valid ray endpoints to one local plane. Never add raw rays
// again.
void Estimator::range(double time, const cv::Mat &ranges) {
  if (!cfg.tof_enabled)
    return;
  stats.tof_valid = stats.tof_inliers = 0;
  stats.tof_result = "waiting for IMU initialization";
  if (!ready || ranges.type() != CV_32FC1 || ranges.total() != 64)
    return;
  advance(time);
  auto &c = cam[3];
  stats.tof_result = "invalid calibration";
  if (!(c.fx > 0 && c.fy > 0))
    return;
  std::vector<V> points;
  for (int y = 0; y < ranges.rows; y++)
    for (int x = 0; x < ranges.cols; x++) {
      float r = ranges.at<float>(y, x);
      if (r >= .05 && r <= 4.)
        points.push_back(c.p + c.rot * c.ray(x, y).normalized() * r);
    }
  stats.tof_valid = points.size();
  stats.tof_result = "too few valid ranges";
  if (points.size() < 16)
    return;
  std::mt19937 gen(42);
  std::vector<V> best;
  for (int k = 0; k < 48; k++) {
    auto pick = [&]() { return points[gen() % points.size()]; };
    V a = pick(), b = pick(), e = pick(), n = (b - a).cross(e - a);
    if (n.norm() < 1e-7)
      continue;
    n.normalize();
    std::vector<V> in;
    for (auto &p : points)
      if (std::abs(n.dot(p - a)) < .018)
        in.push_back(p);
    if (in.size() > best.size())
      best.swap(in);
  }
  stats.tof_inliers = best.size();
  stats.tof_result = "insufficient plane inliers";
  if (best.size() < 16 || best.size() * 2 < points.size())
    return;
  V center = V::Zero();
  for (auto &p : best)
    center += p;
  center /= best.size();
  R cov = R::Zero();
  for (auto &p : best)
    cov += (p - center) * (p - center).transpose() / best.size();
  Eigen::SelfAdjointEigenSolver<R> eig(cov);
  stats.tof_result = "degenerate plane";
  if (eig.eigenvalues()[1] < 1e-5)
    return;
  V nb = eig.eigenvectors().col(0);
  if (nb.dot(c.p - center) < 0)
    nb = -nb;
  double h = -nb.dot(center);
  double dist = .008 + std::sqrt(std::max(0., eig.eigenvalues()[0]));
  double angle =
      std::min(.2, .01 + dist * .2 / std::sqrt(eig.eigenvalues()[1]));
  V measured = output.x.rot * nb;
  if (plane && (measured.dot(output.n) < .95 ||
                std::abs(h - output.n.dot(output.x.p) - output.d) > .18)) {
    stats.tof_result = "plane mismatch";
    if (++bad_planes < 3)
      return;
    plane = false;
  }
  bad_planes = 0;
  for (auto *s : {&prior, &output}) {
    auto &X = s->x;
    V obs = X.rot * nb;
    if (!plane)
      s->n = obs;
    M B(3, 2);
    B.col(0) = s->n.unitOrthogonal();
    B.col(1) = s->n.cross(V(B.col(0)));
    M J = M::Zero(3, s->P.rows());
    J.block(0, 0, 2, 3) = -B.transpose() * X.rot * skew(nb);
    J.block(2, 3, 1, 3) = -s->n.transpose();
    if (!plane) {
      // d=h-n.p ; augment using both old state uncertainty and measurement
      // noise.
      s->d = h - s->n.dot(X.p);
      M W = M::Identity(3, 3);
      W.block(2, 0, 1, 2) = -X.p.transpose() * B;
      M A = W * J;
      M cross = A * s->P;
      R noise = V(angle * angle, angle * angle, dist * dist).asDiagonal();
      R S = cross * A.transpose() + W * noise * W.transpose();
      s->P.middleRows(21, 3) = cross;
      s->P.middleCols(21, 3) = cross.transpose();
      s->P.block<3, 3>(21, 21) = S;
    } else {
      J.block(0, 21, 2, 2) = -Eigen::Matrix2d::Identity();
      J.block(2, 21, 1, 2) = -X.p.transpose() * B;
      J(2, 23) = -1;
      V z;
      z.head<2>() = -B.transpose() * obs;
      z.z() = s->n.dot(X.p) + s->d - h;
      R W = V(1 / angle, 1 / angle, 1 / dist).asDiagonal();
      s->update(W * J, W * z, 1);
    }
  }
  stats.tof_result = plane ? "fused" : "plane initialized";
  if (!plane)
    stats.plane_since = time;
  plane = true;
  stats.tof = time;
  stats.planes++;
}
} // namespace raviro
