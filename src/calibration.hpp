#pragma once
#include "raviro.hpp"
#include <stdexcept>
namespace raviro {
// Row-major homogeneous matrix T_parent_child maps child coordinates into
// the parent frame. Reject malformed/reflected rotations rather than silently
// orthogonalizing a bad calibration.
inline Pose poseFromMatrix(const std::vector<double> &values,
                           const std::string &name) {
  if (values.size() != 16)
    throw std::invalid_argument(name + ": expected 16 row-major doubles");
  Eigen::Matrix4d T;
  for (int i = 0; i < 16; ++i)
    T(i / 4, i % 4) = values[i];
  if (!T.allFinite() ||
      (T.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-8)
    throw std::invalid_argument(name + ": invalid homogeneous matrix");
  Pose p{T.topLeftCorner<3, 3>(), T.topRightCorner<3, 1>()};
  if ((p.rot.transpose() * p.rot - R::Identity()).norm() > 1e-4 ||
      std::abs(p.rot.determinant() - 1.) > 1e-4)
    throw std::invalid_argument(name + ": rotation must be in SO(3)");
  return p;
}
inline Pose compose(const Pose &a, const Pose &b) {
  return {a.rot * b.rot, a.p + a.rot * b.p};
}
} // namespace raviro
