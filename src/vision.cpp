#include "raviro.hpp"
#include "parallel.hpp"
#include "feature_geometry.hpp"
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
            bool allow_plane, double pixel_sigma, bool prefer_plane,
            double gross_gate, const Config &cfg, bool &reference_used, bool &parallax_rejected) {
  parallax_rejected=false;
  reference_used=false;
  if (tr.reference_only || tr.size() < (cfg.two_view_mono ? 2u : 3u) ||
      tr.front().t == tr.back().t ||
      (tr.size()==2 && tr.front().camera!=tr.back().camera))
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
  bool refined=false;
  std::vector<FeatureView> obs;
  if ((cfg.anchored_triangulation || cfg.robust_triangulation ||
       (cfg.mono_parallax_gate && !stereo)) && !on_plane) {
    obs.reserve(views.size());
    for (const auto &v:views) obs.push_back({v.pose->rot*v.c->rot,
        v.pose->p+v.pose->rot*v.c->p,v.c,v.pixel});
    if(cfg.anchored_triangulation||cfg.robust_triangulation)
      refined=refineInverseDepth(obs,X,cfg.robust_triangulation?1.8*(pixel_sigma/cfg.pixel_sigma):0.);
    // A failed robust refine is not a license to use an unvalidated fit.
    if(cfg.robust_triangulation&&!refined)return false;
  }
  const int iterations=refined?1:4;
  const int pixels = 2 * int(views.size());
  const int m = pixels + int(on_plane), n = s.P.cols();
  M G(m, 3), J = M::Zero(m, n);
  D r(m);
  for (int iter = 0; iter < iterations; iter++) {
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
    if (iter+1 < iterations)
      X += (G.transpose() * G).ldlt().solve(G.transpose() * r);
  }
  if(cfg.mono_parallax_gate && !stereo && !on_plane &&
      !sufficientMonoParallax(obs,X,pixel_sigma)) {
    parallax_rejected=true;return false;
  }
  if (!r.allFinite() ||
      r.head(pixels).cwiseAbs().maxCoeff() > (on_plane ? 4. : gross_gate) ||
      (on_plane && std::abs(r[pixels]) > 2. * pixel_sigma))
    return false;
  // Optional first-estimate clone geometry with a current residual.
  // Keep the point local to its anchor. If any reference is too far from
  // the nominal measurement, use the complete current Jacobian instead.
  if (cfg.reference_jacobians && cfg.fixed_linearization && !on_plane &&
      std::all_of(views.begin(),views.end(),[](const View &v){return v.pose->first_valid;})) {
    const auto &a=*views.front().pose;
    const V Xref=a.first.p+a.first.rot*a.rot.transpose()*(X-a.p);
    M Gr=G,Jr=J;
    bool good=true; int row=0;
    for (const auto &v:views) {
      Eigen::Matrix<double,2,3> g,j;
      Eigen::Vector2d pixel;
      if (!referenceProjection(*v.pose,*v.c,Xref,g,j,pixel) ||
          (pixel-(v.pixel-r.segment<2>(row))).norm()>20.) {
        good=false; break;
      }
      Gr.middleRows(row,2)=g;
      Jr.block<2,3>(row,v.index)=j;
      Jr.block<2,3>(row,v.index+3)=-g;
      row+=2;
    }
    if (good) {G.swap(Gr);J.swap(Jr);reference_used=true;}
  }
  // Guard rank explicitly, especially for a scalar two-view null-space.
  if (cfg.two_view_mono || cfg.reference_jacobians) {
    const R info=G.transpose()*G;
    Eigen::LDLT<R> rank(info);
    if (!rank.isPositive() || rank.vectorD().minCoeff()<1e-8 ||
        !rank.vectorD().allFinite()) return false;
  }
  // Huber IRLS on each two-dimensional feature, followed by landmark
  // elimination.
  for (int k = 0; k < pixels; k += 2) {
    double w = std::sqrt(1. / std::max(1., r.segment<2>(k).norm() / (1.8*(pixel_sigma/cfg.pixel_sigma))));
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
  s.ensureGauge();
  Estimate base = s;
  const State before_fuse = base.x;
  bool diag_applied = false;
  uint32_t diag_camera_flags=0;
  int diag_rows = 0;
  double diag_nis = std::numeric_limits<double>::quiet_NaN();
  double diag_innovation = std::numeric_limits<double>::quiet_NaN();
  double diag_gauge_residual = std::numeric_limits<double>::quiet_NaN();
  double diag_gauge_post = std::numeric_limits<double>::quiet_NaN();
  int n = s.P.rows();
  // Only plane+clone columns are directly measured by structureless tracks.
  // Keep the iterated pass in the ORIGINAL prior error coordinates and
  // enforce the same four-dimensional gauge there before compression.
  int gauge_dim = s.firstLandmark()-21;
  M N;
  if (cfg.gauge_consistency || cfg.diagnostic_ledger) {
    N = base.activeGaugeBasis().middleRows(21,gauge_dim);
  }
  D delta = D::Zero(n);
  int rows = 0;
  for (auto &tr : tracks)
    rows += 2 * tr.size();
  M H(rows, n);
  D z(rows);
  std::vector<uchar> accepted(tracks.size(), 1);
  std::vector<double> weights(tracks.size(),1.);
  const bool consistent_batch = cfg.transported_gauge || cfg.batch_gauge;
  const int passes = cfg.fixed_linearization ? 1 : 2;
  for (int pass = 0; pass < passes; pass++) {
    const bool commit = pass == passes-1;
    int k = 0, st = 0, mo = 0, rt = 0, current = 0, now_stereo = 0, planar = 0;
    std::array<int, 3> used{};
    double newest = -100., newest_metric = -100.;
    bool allow_plane = cfg.tof_enabled && s.poses.size() && t - stats.tof < .12 &&
                       stats.tof_valid >= 56 && stats.tof_inliers >= 56 &&
                       (stats.tof_result == "fused" ||
                        stats.tof_result == "plane initialized");
    struct Result {
      M J;
      D r, z;
      double gauge_raw=std::numeric_limits<double>::quiet_NaN();
      bool stereo = false, on_plane = false, valid = false, geometry_failed = false, reference_used = false, parallax_rejected=false;
    };
    std::vector<Result> results(tracks.size());
    // Both iterated passes linearize at one immutable state snapshot.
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
      const double sigma=cfg.pixelSigma(tr.front().camera);
      const double whiten=cfg.pixel_sigma/sigma;
      if (!factor(s, cam, tr, J, r, stereo, on_plane,
                  allow_plane && tr.front().t >= stats.plane_since,
                  sigma, !scale && !cfg.stereo_enabled(),
                  cfg.visual_innovation_gate ? 6. : 15.,cfg,result.reference_used,result.parallax_rejected) &&
          !(on_plane &&
            factor(s, cam, tr, J, r, stereo, on_plane, false, sigma, false,
                   cfg.visual_innovation_gate ? 6. : 15.,cfg,result.reference_used,result.parallax_rejected))) {
        if (!pass) result.geometry_failed = true;
        if (!pass && cfg.visual_innovation_gate) accepted[index] = 0;
        return;
      }
      // Bring this camera's Jacobian and residual to the common pixel
      // noise before prior gating, gauge projection and stacked QR.
      if(whiten!=1.) {J*=whiten;r*=whiten;}
      if (pass) {
        if (on_plane) {
          M B0(3, 2), B1(3, 2);
          B0.col(0) = base.n.unitOrthogonal();
          B0.col(1) = base.n.cross(V(B0.col(0)));
          B1.col(0) = s.n.unitOrthogonal();
          B1.col(1) = s.n.cross(V(B1.col(0)));
          V raw = base.n + B0 * delta.segment<2>(21);
          J.middleCols(21, 2) =
              (J.middleCols(21, 2) * B1.transpose() * B0 / raw.norm()).eval();
        }
        for (int j = s.firstPose(); j < s.firstLandmark(); j += 6)
          J.middleCols(j, 3) =
              (J.middleCols(j, 3) * jr(delta.segment<3>(j))).eval();
      }
      // z must be expressed in the prior error coordinates. Compute it
      // using the actual derivative; then project the measurement Jacobian.
      // Preserve legacy behavior when both P25 gauge modes are disabled for A/B.
      if (consistent_batch)
        result.z = r + J*delta;
      if (commit && cfg.diagnostic_ledger)
        result.gauge_raw = (J.middleCols(21,gauge_dim)*N).norm();
      if (consistent_batch) {
        M measured=J.middleCols(21,gauge_dim);
        projectGauge(measured,N);
        J.middleCols(21,gauge_dim)=measured;
      } else if (pass && cfg.gauge_consistency && cfg.gauge_projection) {
        // Legacy P24-D prior-coordinate OC; retained as a comparison.
        auto measured = J.middleCols(21,gauge_dim);
        M support=N;
        if (!on_plane) support.topRows(3).setZero();
        const int first=s.firstPose()-21;
        if (first>3) support.middleRows(3,first-3).setZero();
        for (int j=first; j<gauge_dim; j+=6)
          if (measured.middleCols(j,6).squaredNorm()==0.)
            support.middleRows(j,6).setZero();
        const M plus=(support.transpose()*support).ldlt().solve(support.transpose());
        measured-=(measured*support*plus).eval();
      }
      if (!consistent_batch) result.z=r+J*delta;
      if (!pass && cfg.visual_innovation_gate) {
        M S;
        if (cfg.sparse_visual_covariance) {
          const auto Hm=J.middleCols(21,gauge_dim);
          S=(Hm*base.P.block(21,21,gauge_dim,gauge_dim))*Hm.transpose();
        } else S=J*base.P*J.transpose();
        S.diagonal().array() += cfg.pixel_sigma * cfg.pixel_sigma;
        Eigen::LDLT<M> solve(S);
        const double dof = r.size();
        // Wilson-Hilferty approximation to chi-square 99.9% threshold.
        const double threshold = dof * std::pow(1. - 2./(9.*dof) +
                                   3.0902*std::sqrt(2./(9.*dof)), 3);
        const double nis=solve.isPositive()&&r.allFinite()?r.dot(solve.solve(r)):
                         std::numeric_limits<double>::infinity();
        if (!std::isfinite(nis) || nis<0. || nis > threshold) {
          accepted[index] = 0;
          return;
        }
        if(cfg.robust_track_innovation&&!on_plane)
          weights[index]=robustInnovationWeight(nis,int(dof));
      }
      if(cfg.robust_track_innovation&&weights[index]<1.) {
        const double w=std::sqrt(weights[index]);
        J*=w;r*=w;result.z*=w;
      }
      result.valid = true;
    });
    for (size_t index = 0; index < tracks.size(); ++index) {
      const auto &tr = tracks[index];
      const auto &result = results[index];
      if (!pass && result.geometry_failed) {
        ++stats.geometry_rejected;
        if(result.parallax_rejected)++stats.mono_parallax_rejected;
      }
      else if (!pass && !accepted[index]) ++stats.innovation_rejected;
      if (!result.valid) continue;
      if(commit&&final&&weights[index]<1.)++stats.robust_tracks;
      if(commit && cfg.diagnostic_ledger)
        for(const auto &sample:tr) diag_camera_flags|=diagnosticCameraFlag(sample.camera);
      const auto &J = result.J;
      const auto &r = result.r;
      const bool stereo = result.stereo, on_plane = result.on_plane;
      H.middleRows(k, r.size()) = J;
      z.segment(k, r.size()) = result.z;
      // Reduce thread-local diagnostics in deterministic track order.
      if (commit && cfg.diagnostic_ledger && std::isfinite(result.gauge_raw)) {
        if (!std::isfinite(diag_gauge_residual)) diag_gauge_residual=result.gauge_raw;
        else diag_gauge_residual=std::max(diag_gauge_residual,result.gauge_raw);
      }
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
    if (commit && cfg.diagnostic_ledger)
      diag_gauge_post=(B.middleCols(21,gauge_dim)*N).norm();
    M C,S;
    if (cfg.sparse_visual_covariance) {
      const auto Bm=B.middleCols(21,d);
      C=base.P.middleCols(21,d)*Bm.transpose();
      S=Bm*C.middleRows(21,d);
    } else { C=base.P*B.transpose(); S=B*C; }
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
    const double final_nis=y.head(l).dot(solve.solve(y.head(l)));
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
    if (commit) {
      diag_applied = true;
      diag_rows = l;
      diag_nis = final_nis;
      diag_innovation = y.head(l).norm();
      M KT = solve.solve(C.transpose());
      s.P.noalias() -= C * KT;
      base.limitGyroBiasGain(KT,S,bias_gain,&s.P);
      s.P = ((s.P + s.P.transpose()) * .5).eval();
      if (final) for (size_t i=0;i<tracks.size();++i) if(results[i].valid) {
        if(cfg.two_view_mono && tracks[i].size()==2 && !results[i].on_plane)
          ++stats.two_view_factors;
        if(cfg.reference_jacobians && !results[i].on_plane) {
          if(results[i].reference_used) ++stats.reference_factors;
          else ++stats.reference_fallbacks;
        }
      }
      stats.visual_tracks += current;
      stats.visual_stereo += now_stereo;
      stats.visual_plane += planar;
      for (int i = 0; i < 3; ++i)
        stats.visual_by_camera[i] += used[i];
      if (planar >= 5)
        stats.plane_metric = t;
      if (stats.visual_tracks >= 5)
        stats.visual_result = "fused";
      if (!cfg.rolling_visual_evidence && stats.visual_tracks >= 5)
        stats.visual = std::max(stats.visual, newest);
      if (final && &s == &prior && cfg.rolling_visual_evidence) {
        for(size_t i=0;i<tracks.size();++i)
          if(results[i].valid) acceptVisualEvidence(tracks[i].id,tracks[i].back().t);
      }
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
    s.correct(delta,commit,cfg.gauge_reset_msckf);
  }
  if (cfg.diagnostic_ledger && diag_applied && &s == &prior)
    recordDiagnostic(EventKind::kMsckfFinal, before_fuse, s, 0., diag_nis,
                     diag_innovation, uint32_t(diag_rows),
                     kDiagnosticFlagAccepted|diag_camera_flags, diag_gauge_residual, diag_gauge_post);
}
} // namespace raviro
