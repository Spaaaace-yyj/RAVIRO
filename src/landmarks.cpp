#include "raviro.hpp"
#include "feature_geometry.hpp"
#include <algorithm>
#include <unordered_set>
namespace raviro {
namespace {
// Linearization of one calibrated observation about a world landmark.
// Error coordinates agree with Estimate::correct (right body rotation).
bool project(const Camera &c, const Clone &p, const V &X, const Sample &u,
             Eigen::Matrix<double, 2, 3> &G, Eigen::Matrix<double, 2, 6> &J,
             Eigen::Vector2d &r) {
  V y = p.rot.transpose() * (X - p.p);
  V q = c.rot.transpose() * (y - c.p);
  if (!q.allFinite() || !(q.z() > .07 && q.z() < 65))
    return false;
  Eigen::Matrix<double, 2, 3> L;
  L << c.fx, 0, -c.fx * q.x() / q.z(), 0, c.fy, -c.fy * q.y() / q.z();
  L = (L * c.rot.transpose() / q.z()).eval();
  G = L * p.rot.transpose();
  J.leftCols<3>() = L * skew(y);
  J.rightCols<3>() = -G;
  r = Eigen::Vector2d(u.pixel.x, u.pixel.y) -
      Eigen::Vector2d(c.fx * q.x() / q.z() + c.cx, c.fy * q.y() / q.z() + c.cy);
  return r.allFinite();
}
} // namespace

bool Estimator::promote(const Track &tr) {
  if (!scale || tr.empty() || cfg.landmarkLimit(tr.front().camera) == 0 || tr.size() < 4 ||
      tr.back().t != t)
    return false;
  prior.ensureGauge();
  const int camera = tr.front().camera;
  const double sigma=cfg.pixelSigma(camera);
  int count = 0;
  for (const auto &lm : prior.landmarks)
    count += lm.camera == camera;
  if (count >= cfg.landmarkLimit(camera))
    return false;
  std::vector<int> ids;
  R A = R::Zero();
  V b = V::Zero(), o0 = V::Zero();
  for (const auto &u : tr) {
    auto it = std::find_if(prior.poses.begin(), prior.poses.end(),
                           [&](const Clone &p) { return p.t == u.t; });
    if (it == prior.poses.end())
      return false;
    ids.push_back(int(it - prior.poses.begin()));
    const auto &c = cam[u.camera];
    V o = it->p + it->rot * c.p;
    if (ids.size() == 1)
      o0 = o;
    V ray = it->rot * c.rot * c.ray(u.pixel.x, u.pixel.y).normalized();
    R N = R::Identity() - ray * ray.transpose();
    A += N;
    b += N * o;
  }
  // Reject poorly conditioned depth, including pure rotation.
  if (A.determinant() < 1e-6 * tr.size() * tr.size() * tr.size())
    return false;
  V X = A.ldlt().solve(b);
  bool refined=false;
  std::vector<FeatureView> views;
  const bool mono=std::all_of(tr.begin(),tr.end(),[camera](const Sample& u){return u.camera==camera;});
  if (cfg.anchored_triangulation || cfg.robust_triangulation ||
      (cfg.mono_parallax_gate&&mono)) {
    for (size_t i=0;i<tr.size();++i) {
      const auto &c=cam[tr[i].camera]; const auto &pose=prior.poses[ids[i]];
      views.push_back({pose.rot*c.rot,pose.p+pose.rot*c.p,&c,
                       {tr[i].pixel.x,tr[i].pixel.y}});
    }
    // Promotion uses a Gaussian covariance/decomposition; use the
    // ordinary least-squares LM fit, not data-dependent Huber weights.
    if(cfg.anchored_triangulation||cfg.robust_triangulation)
      refined=refineInverseDepth(views,X);
    if(cfg.robust_triangulation&&!refined)return false;
  }
  const int iterations=refined?1:4;
  M G(2 * tr.size(), 3), J = M::Zero(2 * tr.size(), prior.P.cols());
  D r(G.rows());
  for (int iter = 0; iter < iterations; ++iter) {
    for (size_t i = 0; i < tr.size(); ++i) {
      Eigen::Matrix<double, 2, 3> g;
      Eigen::Matrix<double, 2, 6> j;
      Eigen::Vector2d z;
      if (!project(cam[tr[i].camera], prior.poses[ids[i]], X, tr[i], g, j, z))
        return false;
      G.middleRows(2 * i, 2) = g;
      J.block(2 * i, prior.firstPose() + 6 * ids[i], 2, 6) = j;
      r.segment<2>(2 * i) = z;
    }
    if (iter+1 < iterations)
      X += (G.transpose() * G).ldlt().solve(G.transpose() * r);
  }
  if(cfg.mono_parallax_gate&&mono&&!sufficientMonoParallax(views,X,sigma))
    return false;
  if (!X.allFinite() || r.cwiseAbs().maxCoeff() > 2.5)
    return false;
  R info = G.transpose() * G;
  Eigen::SelfAdjointEigenSolver<R> eig(info);
  if (eig.eigenvalues()[0] < 1e-6)
    return false;
  // Orthogonal decomposition: augmentation consumes the landmark-column
  // component; the remaining independent component constrains the poses.
  R noise = sigma * sigma * info.ldlt().solve(R::Identity());
  M W = -info.ldlt().solve(G.transpose() * J);
  R rel = noise + W * prior.P * W.transpose();
  // Depth uncertainty relative to the anchor, not a world-frame prior.
  M wr = W;
  wr.block<3, 3>(0, prior.firstPose() + 6 * ids.front() + 3) -= R::Identity();
  R relative = noise + wr * prior.P * wr.transpose();
  double distance = (X - o0).norm();
  if (!rel.allFinite() || !relative.allFinite() || !(distance > .1) ||
      relative.trace() > .12 * .12 * distance * distance)
    return false;
  Eigen::HouseholderQR<M> qr(G);
  M Jp = qr.householderQ().adjoint() * J;
  D rp = qr.householderQ().adjoint() * r;
  int rows = int(G.rows()) - 3;
  M J0=Jp.bottomRows(rows);
  const double gauge_raw=cfg.diagnostic_ledger ?
      (J0*prior.activeGaugeBasis()).norm() : std::numeric_limits<double>::quiet_NaN();
  prior.constrainGauge(J0);
  if (cfg.visual_innovation_gate) {
    const D r0 = rp.tail(rows);
    M S = J0 * prior.P * J0.transpose();
    S.diagonal().array() += sigma * sigma;
    Eigen::LDLT<M> solver(S);
    const double dof = rows;
    const double threshold = dof * std::pow(1. - 2./(9.*dof) +
                              3.0902*std::sqrt(2./(9.*dof)), 3);
    if (!solver.isPositive() || r0.dot(solver.solve(r0)) > threshold) {
      ++stats.innovation_rejected;
      return false;
    }
  }
  const State before = prior.x;
  prior.augmentLandmark({tr.id, X, camera}, W, noise);
  M H = M::Zero(rows, prior.P.cols());
  H.leftCols(J.cols()) = J0;
  double gauge_post = std::numeric_limits<double>::quiet_NaN();
  if (cfg.diagnostic_ledger)
    gauge_post = (H*prior.activeGaugeBasis()).norm();
  double nis = std::numeric_limits<double>::quiet_NaN();
  const bool applied = visualUpdate(prior,H,rp.tail(rows),sigma,&nis);
  if (cfg.diagnostic_ledger && applied) {
    uint32_t cameras=0;
    for(const auto &sample:tr) cameras|=diagnosticCameraFlag(sample.camera);
    recordDiagnostic(EventKind::kLandmarkPromote, before, prior, 0., nis,
                     rp.tail(rows).norm(), uint32_t(rows),
                     kDiagnosticFlagAccepted|cameras, gauge_raw, gauge_post);
  }
  if(applied) acceptVisualEvidence(tr.id,tr.back().t);
  stats.map_added++;
  return true;
}

bool Estimator::observeLandmark(const Track &tr) {
  int index = prior.landmarkIndex(tr.id);
  if (index < 0 || tr.empty() || tr.back().t != t)
    return false;
  prior.ensureGauge();
  const int id = int((index - prior.firstLandmark()) / 3);
  int used = 0;
  bool stereo = false;
  // P26-U: both eyes of one existing landmark use the SAME prior.
  // Keep individual gating but reject incompatible pairs jointly. A valid
  // single eye remains useful when the other marginal gate fails.
  const bool paired=cfg.paired_landmark_update && prior.landmarks[id].camera!=2 &&
      std::count_if(tr.begin(),tr.end(),[&](const Sample& u){return u.t==t;})==2;
  M pairH;D pairR;
  double pair_gauge_raw=0.;
  uint32_t pair_flags=0;
  if(paired){pairH.resize(4,prior.P.cols());pairR.resize(4);}
  for (const auto &u : tr) {
    if (u.t != t)
      continue;
    Eigen::Matrix<double, 2, 3> G;
    Eigen::Matrix<double, 2, 6> J;
    Eigen::Vector2d r;
    if (!project(cam[u.camera], prior.poses.back(), prior.landmarks[id].p, u, G,
                 J, r))
      continue;
    M H = M::Zero(2, prior.P.cols());
    H.block(0, prior.firstLandmark() - 6, 2, 6) = J;
    H.block(0, index, 2, 3) = G;
    double gauge_raw = std::numeric_limits<double>::quiet_NaN();
    if (cfg.diagnostic_ledger)
      gauge_raw = (H*prior.activeGaugeBasis()).norm();
    prior.constrainGauge(H);
    const double sigma = cfg.pixelSigma(u.camera);
    Eigen::Matrix2d S = H * prior.P * H.transpose();
    S.diagonal().array() += sigma * sigma;
    Eigen::LDLT<Eigen::Matrix2d> solver(S);
    // 99% two-dimensional innovation gate, with an absolute gross match gate.
    if (!solver.isPositive() || r.norm() > 8 || r.dot(solver.solve(r)) > 9.21)
      continue;
    if(paired) {
      pairH.middleRows(2*used,2)=H;
      pairR.segment<2>(2*used)=r;
      ++used;stereo|=u.camera!=prior.landmarks[id].camera;
      if(cfg.diagnostic_ledger) {
        pair_gauge_raw=std::max(pair_gauge_raw,gauge_raw);
        pair_flags|=diagnosticCameraFlag(u.camera);
      }
      continue;
    }
    const State before = prior.x;
    double gauge_post = std::numeric_limits<double>::quiet_NaN();
    if (cfg.diagnostic_ledger)
      gauge_post = (H*prior.activeGaugeBasis()).norm();
    double nis = std::numeric_limits<double>::quiet_NaN();
    const bool applied = visualUpdate(prior,H,r,sigma,&nis);
    if (cfg.diagnostic_ledger && applied)
      recordDiagnostic(EventKind::kLandmarkObserve, before, prior, 0., nis,
                       r.norm(), 2, kDiagnosticFlagAccepted|diagnosticCameraFlag(u.camera), gauge_raw, gauge_post);
    if (!applied) continue;
    used++;
    stereo |= u.camera != prior.landmarks[id].camera;
  }
  if(paired&&used) {
    const M H=pairH.topRows(2*used);
    const D r=pairR.head(2*used);
    const double sigma=cfg.pixel_sigma;
    const State before=prior.x;
    double nis=std::numeric_limits<double>::quiet_NaN();
    bool compatible=true;
    if(used==2) {
      Eigen::Matrix4d S=H*prior.P*H.transpose();
      S.diagonal().array()+=sigma*sigma;
      Eigen::LDLT<Eigen::Matrix4d> solver(S);
      // Exact 99% chi-square for four independent scalar pixel noises,
      // with all predicted covariance cross terms retained.
      const double score=solver.isPositive()?r.dot(solver.solve(r)):
          std::numeric_limits<double>::infinity();
      compatible=std::isfinite(score)&&score>=0.&&score<=13.2767;
      if(!compatible)++stats.paired_rejected;
    }
    const double gauge_post=cfg.diagnostic_ledger?
        (H*prior.activeGaugeBasis()).norm():std::numeric_limits<double>::quiet_NaN();
    if(compatible&&visualUpdate(prior,H,r,sigma,&nis)) {
      if(used==2)++stats.paired_landmarks;
      if(cfg.diagnostic_ledger)
        recordDiagnostic(EventKind::kLandmarkObserve,before,prior,0.,nis,r.norm(),
            uint32_t(r.size()),kDiagnosticFlagAccepted|pair_flags,pair_gauge_raw,gauge_post);
    } else used=0;
  }
  if (!used) {
    stats.map_rejected++;
    return false;
  }
  acceptVisualEvidence(tr.id,tr.back().t);
  stats.visual_map++;
  stats.visual_tracks++;
  stats.visual_by_camera[prior.landmarks[id].camera]++;
  if (stereo && used >= 2)
    stats.visual_stereo++;
  return true;
}

// P26-S: existing landmarks at the same camera-time event share one
// nominal point, one covariance prior and one right-attitude retraction.
// Each two-pixel observation keeps the exact legacy marginal gate; the
// stacked innovation covariance retains ALL inter-observation cross terms.
// Promotions already consumed their pixels and are never in this list.
std::vector<bool> Estimator::observeLandmarksBatch(const std::vector<Track> &tracks) {
  std::vector<bool> accepted(tracks.size(),false);
  if(tracks.empty())return accepted;
  prior.ensureGauge();
  const int n=prior.P.cols();
  int capacity=0;
  for(const auto &tr:tracks)capacity+=2*int(tr.size());
  M H=M::Zero(capacity,n);
  D residual(capacity);
  std::vector<int> count(tracks.size()), camera(tracks.size(),-1);
  std::vector<bool> stereo(tracks.size(),false);
  uint32_t diag_flags=0;
  int rows=0;
  const double sigma=cfg.pixel_sigma;
  for(size_t k=0;k<tracks.size();++k) {
    const auto &tr=tracks[k];
    const int index=prior.landmarkIndex(tr.id);
    if(index<0||tr.empty()||tr.back().t!=t)continue;
    const int id=(index-prior.firstLandmark())/3;
    camera[k]=prior.landmarks[id].camera;
    for(const auto &u:tr) {
      if(u.t!=t)continue;
      Eigen::Matrix<double,2,3> G;
      Eigen::Matrix<double,2,6> J;
      Eigen::Vector2d r;
      if(!project(cam[u.camera],prior.poses.back(),prior.landmarks[id].p,u,G,J,r))
        continue;
      M h=M::Zero(2,n);
      h.block(0,prior.firstLandmark()-6,2,6)=J;
      h.block(0,index,2,3)=G;
      prior.constrainGauge(h);
      Eigen::Matrix2d S=h*prior.P*h.transpose();
      const double camera_sigma=cfg.pixelSigma(u.camera);
      S.diagonal().array()+=camera_sigma*camera_sigma;
      Eigen::LDLT<Eigen::Matrix2d> solver(S);
      if(!solver.isPositive()||r.norm()>8||r.dot(solver.solve(r))>9.21)continue;
      const double w=sigma/camera_sigma;
      H.middleRows(rows,2)=w*h;residual.segment<2>(rows)=w*r;rows+=2;
      ++count[k];stereo[k]=stereo[k]||(u.camera!=camera[k]);
      if(cfg.diagnostic_ledger)diag_flags|=diagnosticCameraFlag(u.camera);
    }
  }
  if(rows) {
    const State before=prior.x;
    double nis=std::numeric_limits<double>::quiet_NaN();
    const M h=H.topRows(rows);
    const D r=residual.head(rows);
    const double gauge=cfg.diagnostic_ledger?
        (h*prior.activeGaugeBasis()).norm():std::numeric_limits<double>::quiet_NaN();
    if(visualUpdate(prior,h,r,sigma,&nis)) {
      ++stats.landmark_batches;stats.landmark_batch_rows+=rows;
      if(cfg.diagnostic_ledger)
        recordDiagnostic(EventKind::kLandmarkObserve,before,prior,0.,nis,r.norm(),
            uint32_t(rows),kDiagnosticFlagAccepted|diag_flags,gauge,gauge);
      for(size_t k=0;k<tracks.size();++k) if(count[k]) {
        accepted[k]=true;
        acceptVisualEvidence(tracks[k].id,tracks[k].back().t);
        ++stats.visual_map;++stats.visual_tracks;
        ++stats.visual_by_camera[camera[k]];
        if(stereo[k]&&count[k]>=2)++stats.visual_stereo;
      }
    }
  }
  for(size_t k=0;k<tracks.size();++k)if(!accepted[k])++stats.map_rejected;
  return accepted;
}

void Estimator::pruneLandmarks() {
  std::unordered_set<uint64_t> live;
  for (const auto &f : front)
    for (const auto &tr : f.tracks)
      live.insert(tr.id);
  for (size_t i = prior.landmarks.size(); i-- > 0;)
    if (!live.count(prior.landmarks[i].id))
      prior.eraseLandmark(i);
  stats.map_count = prior.landmarks.size();
  stats.maps_by_camera.fill(0);
  for (const auto &lm : prior.landmarks)
    stats.maps_by_camera[lm.camera]++;
}
} // namespace raviro
