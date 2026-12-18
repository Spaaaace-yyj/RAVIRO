#include "raviro.hpp"
namespace raviro {
namespace {
struct View {
  int index;
  const Camera *c;
  const Clone *pose;
  Eigen::Vector2d pixel;
};
bool factor(const Estimate &s, const std::array<Camera, 4> &cams,
            const Track &tr, M &H, D &z, bool &stereo) {
  if (tr.size() < 3 || tr.front().t == tr.back().t)
    return false;
  std::vector<View> views;
  R A = R::Zero();
  V b = V::Zero();
  stereo = false;
  for (auto &u : tr) {
    auto it = std::find_if(s.poses.begin(), s.poses.end(),
                           [&](auto &p) { return p.t == u.t; });
    if (it == s.poses.end())
      return false;
    const Camera &c = cams[u.camera];
    V dir = it->rot * c.rot * c.ray(u.pixel.x, u.pixel.y).normalized(),
      o = it->p + it->rot * c.p;
    R N = R::Identity() - dir * dir.transpose();
    A += N;
    b += N * o;
    views.push_back({s.firstPose() + 6 * int(it - s.poses.begin()),
                     &c,
                     &*it,
                     {u.pixel.x, u.pixel.y}});
    if (u.camera != tr.front().camera)
      stereo = true;
  }
  if (A.determinant() < 1e-6 * views.size() * views.size() * views.size())
    return false;
  V X = A.ldlt().solve(b);
  const int m = 2 * int(views.size()), n = s.P.cols();
  M G(m, 3), J = M::Zero(m, n);
  D r(m);
  for (int iter = 0; iter < 4; iter++) {
    int row = 0;
    for (auto &view : views) {
      const auto &c = *view.c;
      const auto &p = *view.pose;
      V y = p.rot.transpose() * (X - p.p), q = c.rot.transpose() * (y - c.p);
      if (!(q.z() > .07 && q.z() < 65))
        return false;
      double x = q.x() / q.z(), v = q.y() / q.z();
      Eigen::Matrix<double, 2, 3> L;
      L << c.fx, 0, -x * c.fx, 0, c.fy, -v * c.fy;
      L = (L * c.rot.transpose() / q.z()).eval();
      G.middleRows(row, 2) = L * p.rot.transpose();
      J.block(row, view.index, 2, 3) = L * skew(y);
      J.block(row, view.index + 3, 2, 3) = -G.middleRows(row, 2);
      r.segment<2>(row) =
          view.pixel - Eigen::Vector2d(c.fx * x + c.cx, c.fy * v + c.cy);
      row += 2;
    }
    if (iter < 3)
      X += (G.transpose() * G).ldlt().solve(G.transpose() * r);
  }
  if (!r.allFinite() || r.cwiseAbs().maxCoeff() > 15)
    return false;
  // Huber IRLS on each two-dimensional feature, followed by landmark
  // elimination.
  for (int k = 0; k < m; k += 2) {
    double w = std::sqrt(1. / std::max(1., r.segment<2>(k).norm() / 1.8));
    r.segment<2>(k) *= w;
    G.middleRows(k, 2) *= w;
    J.middleRows(k, 2) *= w;
  }
  Eigen::HouseholderQR<M> qr(G);
  M projected = qr.householderQ().adjoint() * J;
  D residual = qr.householderQ().adjoint() * r;
  H = projected.bottomRows(m - 3);
  z = residual.tail(m - 3);
  return true;
}
} // namespace
void Estimator::fuse(Estimate &s, const std::vector<Track> &tracks,
                     bool final) {
  stats.visual_candidates += tracks.size();
  if (tracks.empty())
    return;
  Estimate base = s;
  int n = s.P.rows();
  D delta = D::Zero(n);
  int rows = 0;
  for (auto &tr : tracks)
    rows += 2 * tr.size();
  M H(rows, n);
  D z(rows);
  for (int pass = 0; pass < 2; pass++) {
    int k = 0, st = 0, mo = 0, rt = 0, current = 0, now_stereo = 0;
    for (auto &tr : tracks) {
      M J;
      D r;
      bool stereo;
      if (!factor(s, cam, tr, J, r, stereo))
        continue;
      if (pass) {
        for (int j = s.firstPose(); j < n; j += 6)
          J.middleCols(j, 3) =
              (J.middleCols(j, 3) * jr(delta.segment<3>(j))).eval();
      }
      H.middleRows(k, r.size()) = J;
      z.segment(k, r.size()) = r + J * delta;
      k += r.size();
      if (stereo)
        st++;
      else if (tr.front().camera == 2)
        mo++;
      else if (tr.front().camera == 1)
        rt++;
      if (tr.back().t == t) {
        current++;
        if (stereo)
          now_stereo++;
      }
    }
    if (k < 3) {
      s = base;
      return;
    }
    // QR compress only the clone columns. Correlation carries corrections to
    // a,w,v and biases.
    int d = n - s.firstPose(), l = std::min(k, d);
    Eigen::HouseholderQR<M> qr(H.topRightCorner(k, d));
    M B = M::Zero(l, n);
    B.rightCols(d) = qr.matrixQR().topRows(l).triangularView<Eigen::Upper>();
    D y = qr.householderQ().adjoint() * z.head(k);
    M C = base.P * B.transpose(), S = B * C;
    S.diagonal().array() += cfg.pixel_sigma * cfg.pixel_sigma;
    Eigen::LDLT<M> solve(S);
    if (!solve.isPositive()) {
      stats.visual_result = "non-positive innovation covariance";
      s = base;
      return;
    }
    delta = C * solve.solve(y.head(l));
    if (!delta.allFinite() || delta.head<3>().norm() > .55 ||
        delta.segment<3>(3).norm() > 1.5) {
      stats.visual_result = "correction rejected";
      s = base;
      return;
    }
    s = base;
    if (pass) {
      s.P.noalias() -= C * solve.solve(C.transpose());
      s.P = ((s.P + s.P.transpose()) * .5).eval();
      stats.visual_tracks += current;
      stats.visual_stereo += now_stereo;
      if (current >= 5)
        stats.visual_result = "fused";
      if (current >= 5)
        stats.visual = t;
      if (now_stereo >= 5) {
        stats.metric = t;
        scale = true;
      }
      if (final) {
        stats.stereo += st;
        stats.mono += mo;
        stats.right += rt;
      }
    }
    s.correct(delta);
  }
}
} // namespace raviro
