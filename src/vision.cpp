#include "raviro.hpp"
#include "parallel.hpp"
namespace raviro {
namespace {
struct View {
  int index;
  const Camera *c;
  const Clone *pose;
  Eigen::Vector2d pixel;
};
// The plane is a correlated state variable, never a fixed depth image.
// Only associate a co-visible point if it lies inside the ToF ray footprint
// and reprojection agrees throughout the track. This is a local coplanarity
// hypothesis, not a known correspondence between a camera pixel and a ray.
bool planeSeed(const Estimate &s, const std::array<Camera, 4> &cams,
               const std::vector<View> &views, V &X) {
  const auto &tof = cams[3];
  const auto &v = views.front();
  const auto &c = *v.c;
  if (!(tof.fx > 0 && tof.fy > 0) || c.rot.col(2).dot(tof.rot.col(2)) < .8)
    return false;
  V o = v.pose->p + v.pose->rot * c.p;
  V ray = v.pose->rot * c.rot * c.ray(v.pixel.x(), v.pixel.y());
  double denom = s.n.dot(ray);
  if (std::abs(denom) < .25)
    return false;
  double depth = -(s.n.dot(o) + s.d) / denom;
  if (!(depth > .07 && depth < 4.))
    return false;
  X = o + ray * depth;
  for (const auto &view : views) {
    V q = tof.rot.transpose() *
          (view.pose->rot.transpose() * (X - view.pose->p) - tof.p);
    if (!(q.z() > .07 && q.norm() < 4.))
      return false;
    double u = tof.fx * q.x() / q.z() + tof.cx;
    double y = tof.fy * q.y() / q.z() + tof.cy;
    // Stay within the interior of the 8x8 measured field.
    if (u < .5 || u > 6.5 || y < .5 || y > 6.5)
      return false;
  }
  return true;
}
bool factor(const Estimate &s, const std::array<Camera, 4> &cams,
            const Track &tr, M &H, D &z, bool &stereo, bool &on_plane,
            bool allow_plane, double pixel_sigma, bool prefer_plane = false,
            double gross_gate = 15.) {
  if (tr.size() < 3 || tr.front().t == tr.back().t)
    return false;
  std::vector<View> views;
  R A = R::Zero();
  V b = V::Zero();
  stereo = on_plane = false;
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
  // Near hover temporal rays are almost parallel. A plane provides a
  // physical depth constraint for co-visible monocular observations.
  const bool triangulable =
      A.determinant() >= 1e-6 * views.size() * views.size() * views.size();
  V X;
  double span = (views.front().pose->p - views.back().pose->p).norm();
  if (!stereo && allow_plane && (prefer_plane || !triangulable || span < .08) &&
      planeSeed(s, cams, views, X)) {
    on_plane = true;
  } else {
    if (!triangulable)
      return false;
    X = A.ldlt().solve(b);
  }
  const int pixels = 2 * int(views.size());
  const int m = pixels + int(on_plane), n = s.P.cols();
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
    if (on_plane) {
      // Soft surface membership. The normal/offset uncertainty remains in P;
      // 6 cm is conditional surface roughness, not independent ToF noise.
      const double w = pixel_sigma / .06;
      V normal = s.n;
      V b0 = normal.unitOrthogonal(), b1 = normal.cross(b0);
      G.row(pixels) = w * normal.transpose();
      J(pixels, 21) = w * X.dot(b0);
      J(pixels, 22) = w * X.dot(b1);
      J(pixels, 23) = w;
      r[pixels] = -w * (normal.dot(X) + s.d);
    }
    if (iter < 3)
      X += (G.transpose() * G).ldlt().solve(G.transpose() * r);
  }
  if (!r.allFinite() ||
      r.head(pixels).cwiseAbs().maxCoeff() > (on_plane ? 4. : gross_gate) ||
      (on_plane && std::abs(r[pixels]) > 2. * pixel_sigma))
    return false;
  // Huber IRLS on each two-dimensional feature, followed by landmark
  // elimination.
  for (int k = 0; k < pixels; k += 2) {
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
  const State before_fuse = base.x;
  bool diag_applied = false;
  int diag_rows = 0;
  double diag_nis = std::numeric_limits<double>::quiet_NaN();
  double diag_innovation = std::numeric_limits<double>::quiet_NaN();
  double diag_gauge_residual = std::numeric_limits<double>::quiet_NaN();
  int n = s.P.rows();
  // Only plane+clone columns are directly measured by structureless tracks.
  // Each pass projects in the gauge coordinates of the state where factor()
  // is evaluated, then maps the Jacobian into the prior error coordinates
  // before compressing it with QR.
  int gauge_dim = s.firstLandmark()-21;
  D delta = D::Zero(n);
  int rows = 0;
  for (auto &tr : tracks)
    rows += 2 * tr.size();
  M H(rows, n);
  D z(rows);
  std::vector<uchar> accepted(tracks.size(), 1);
  for (int pass = 0; pass < 2; pass++) {
    // The gauge basis must belong to the state where factor() is evaluated.
    // Pass 0 uses the prior; pass 1 uses the updated nominal iterate. Keep
    // the prior origin so the four unobservable directions stay anchored.
    M N;
    if (cfg.gauge_consistency || cfg.diagnostic_ledger)
      N = s.gaugeBasis(base.x.p).middleRows(21, gauge_dim);
    int k = 0, st = 0, mo = 0, rt = 0, current = 0, now_stereo = 0, planar = 0;
    std::array<int, 3> used{};
    double newest = -100., newest_metric = -100.;
    bool allow_plane = cfg.tof_enabled && s.poses.size() && t - stats.tof < .12 &&
                       stats.tof_valid >= 56 && stats.tof_inliers >= 56 &&
                       (stats.tof_result == "fused" ||
                        stats.tof_result == "plane initialized");
    struct Result {
      M J;
      D r;
      D z;
      bool stereo = false, on_plane = false, valid = false, geometry_failed = false;
    };
    std::vector<Result> results(tracks.size());
    // Both iterated passes use an immutable snapshot for their own
    // per-track work; pass 1 relinearizes at the updated nominal iterate
    // and maps its Jacobian back to the prior error coordinates.
    // Per-track work is independent; stack results in original order.
    parallelFor(int(tracks.size()), tracks.size() >= 16 ? cfg.vision_threads : 1,
                [&](int index) {
      if (pass && !accepted[index]) return;
      const auto &tr = tracks[index];
      auto &result = results[index];
      auto &J = result.J;
      auto &r = result.r;
      auto &stereo = result.stereo;
      auto &on_plane = result.on_plane;
      if (!factor(s, cam, tr, J, r, stereo, on_plane,
                  allow_plane && tr.front().t >= stats.plane_since,
                  cfg.pixel_sigma, !scale && !cfg.stereo_enabled(),
                  cfg.visual_innovation_gate ? 6. : 15.) &&
          !(on_plane &&
            factor(s, cam, tr, J, r, stereo, on_plane, false, cfg.pixel_sigma, false,
                   cfg.visual_innovation_gate ? 6. : 15.))) {
        if (!pass) result.geometry_failed = true;
        if (!pass && cfg.visual_innovation_gate) accepted[index] = 0;
        return;
      }
      if (!pass && cfg.visual_innovation_gate) {
        M S = J * base.P * J.transpose();
        S.diagonal().array() += cfg.pixel_sigma * cfg.pixel_sigma;
        Eigen::LDLT<M> solve(S);
        const double dof = r.size();
        // Wilson-Hilferty approximation to chi-square 99.9% threshold.
        const double threshold = dof * std::pow(1. - 2./(9.*dof) +
                                   3.0902*std::sqrt(2./(9.*dof)), 3);
        if (!solve.isPositive() || !r.allFinite() ||
            r.dot(solve.solve(r)) > threshold) {
          accepted[index] = 0;
          return;
        }
      }
      // Keep the unprojected current-state Jacobian for reconstructing the
      // prior-coordinate residual in z. Gauge projection changes only the
      // measurement Jacobian used for H/QR, not the residual model.
      const M raw_current = J;
      if (pass && cfg.diagnostic_ledger) {
        const double residual =
            (J.middleCols(21,gauge_dim)*N).norm();
        if (!std::isfinite(diag_gauge_residual))
          diag_gauge_residual = residual;
        else
          diag_gauge_residual = std::max(diag_gauge_residual, residual);
      }
      if (pass && cfg.gauge_consistency && cfg.gauge_projection) {
        // Minimum-norm adjustment on the measured subspace only, in the
        // error coordinates of the state where factor() was evaluated.
        auto measured = J.middleCols(21,gauge_dim);
        // Do not invent a direct measurement of an unused plane, jump,
        // or clone just to satisfy the gauge constraint.
        M support = N;
        if (!on_plane) support.topRows(3).setZero();
        const int first = s.firstPose()-21;
        if (first>3) support.middleRows(3,first-3).setZero();
        for (int j=first; j<gauge_dim; j+=6)
          if (measured.middleCols(j,6).squaredNorm() == 0.)
            support.middleRows(j,6).setZero();
        const M plus = (support.transpose()*support).ldlt().solve(support.transpose());
        measured -= (measured*support*plus).eval();
      }
      auto map_to_base = [&](M &Jm) {
        if (on_plane) {
          M B0(3, 2), B1(3, 2);
          B0.col(0) = base.n.unitOrthogonal();
          B0.col(1) = base.n.cross(V(B0.col(0)));
          B1.col(0) = s.n.unitOrthogonal();
          B1.col(1) = s.n.cross(V(B1.col(0)));
          V raw = base.n + B0 * delta.segment<2>(21);
          Jm.middleCols(21, 2) =
              (Jm.middleCols(21, 2) * B1.transpose() * B0 / raw.norm()).eval();
        }
        for (int j = s.firstPose(); j < s.firstLandmark(); j += 6)
          Jm.middleCols(j, 3) =
              (Jm.middleCols(j, 3) * jr(delta.segment<3>(j))).eval();
      };
      if (pass) {
        map_to_base(J);
        M raw = raw_current;
        map_to_base(raw);
        result.z = r + raw * delta;
      } else {
        result.z = r;
      }
      result.valid = true;
    });
    for (size_t index = 0; index < tracks.size(); ++index) {
      const auto &tr = tracks[index];
      const auto &result = results[index];
      if (!pass && result.geometry_failed) ++stats.geometry_rejected;
      else if (!pass && !accepted[index]) ++stats.innovation_rejected;
      if (!result.valid) continue;
      const auto &J = result.J;
      const auto &r = result.r;
      const bool stereo = result.stereo, on_plane = result.on_plane;
      H.middleRows(k, r.size()) = J;
      z.segment(k, r.size()) = result.z;
      k += r.size();
      if (stereo)
        st++;
      else if (tr.front().camera == 2)
        mo++;
      else if (tr.front().camera == 1)
        rt++;
      if (tr.back().t == t || (cfg.persistent_vision && t-tr.back().t <= .05)) {
        current++;
        newest = std::max(newest, tr.back().t);
        used[tr.front().camera]++;
        if (on_plane)
          planar++;
        if (stereo) {
          now_stereo++;
          newest_metric = std::max(newest_metric, tr.back().t);
        }
      }
    }
    if (k < 3) {
      s = base;
      return;
    }
    // Retain plane columns as well as pose columns for plane-assisted tracks.
    int d = s.firstLandmark() - 21, l = std::min(k, d);
    Eigen::HouseholderQR<M> qr(H.block(0, 21, k, d));
    M B = M::Zero(l, n);
    B.middleCols(21, d) =
        qr.matrixQR().topRows(l).triangularView<Eigen::Upper>();
    D y = qr.householderQ().adjoint() * z.head(k);
    M C = base.P * B.transpose(), S = B * C;
    S.diagonal().array() += cfg.pixel_sigma * cfg.pixel_sigma;
    Eigen::LDLT<M> solve(S);
    if (!solve.isPositive()) {
      stats.visual_result = "non-positive innovation covariance";
      s = base;
      return;
    }
    // The score and update use the same gain. Bias attenuation must not
    // shrink its covariance as though the full Kalman update were applied.
    // The provisional iterate needs only a residual solve; do the
    // full gain/covariance solve once, on the accepted final pass.
    delta = C*solve.solve(y.head(l));
    double final_nis=y.head(l).dot(solve.solve(y.head(l)));
    // Robust covariance scaling of the combined structureless batch: a
    // high-NIS final update inflates its own noise instead of hard-locking
    // the state or silently dropping an accepted observation.
    if (cfg.msckf_final_robust && l > 0 &&
        final_nis > cfg.msckf_final_nis_ratio * double(l)) {
      const double factor = final_nis /
          (cfg.msckf_final_nis_ratio * double(l));
      M robust = S * factor;
      solve.compute(robust);
      if (!solve.isPositive()) {
        stats.visual_result = "non-positive robust innovation covariance";
        s = base;
        return;
      }
      delta = C * solve.solve(y.head(l));
      final_nis = y.head(l).dot(solve.solve(y.head(l)));
    }
    const V bias_gain=visualBiasGain(base,delta);
    base.limitGyroBiasDelta(delta,bias_gain);
    if (!delta.allFinite() || delta.head<3>().norm() > .55 ||
        delta.segment<3>(3).norm() > 1.5) {
      stats.visual_result = "correction rejected";
      ++stats.correction_rejected;
      s = base;
      return;
    }
    s = base;
    if (pass) {
      diag_applied = true;
      diag_rows = l;
      diag_nis = final_nis;
      diag_innovation = y.head(l).norm();
      M KT = solve.solve(C.transpose());
      s.P.noalias() -= C * KT;
      base.limitGyroBiasGain(KT,S,bias_gain,&s.P);
      s.P = ((s.P + s.P.transpose()) * .5).eval();
      stats.visual_tracks += current;
      stats.visual_stereo += now_stereo;
      stats.visual_plane += planar;
      for (int i = 0; i < 3; ++i)
        stats.visual_by_camera[i] += used[i];
      if (planar >= 5)
        stats.plane_metric = t;
      if (stats.visual_tracks >= 5)
        stats.visual_result = "fused";
      if (stats.visual_tracks >= 5)
        stats.visual = std::max(stats.visual, newest);
      if (stats.visual_stereo >= 5) {
        stats.metric = std::max(stats.metric, newest_metric);
        scale = true;
        stats.scale_source = 1;
      }
      if (final) {
        stats.stereo += st;
        stats.mono += mo;
        stats.right += rt;
      }
    }
    // Pass 0 is a nominal linearization point, not a posterior. Its
    // covariance is not used by factor(); keep the original prior.
    s.correct(delta,pass!=0,cfg.gauge_reset_msckf);
  }
  if (cfg.diagnostic_ledger && diag_applied && &s == &prior)
    recordDiagnostic(EventKind::kMsckfFinal, before_fuse, s, 0., diag_nis,
                     diag_innovation, uint32_t(diag_rows),
                     kDiagnosticFlagAccepted, diag_gauge_residual);
}
} // namespace raviro
