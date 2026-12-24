#include "raviro.hpp"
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
  if (!scale || cfg.landmarks_per_camera == 0 || tr.size() < 4 ||
      tr.back().t != t)
    return false;
  const int camera = tr.front().camera;
  int count = 0;
  for (const auto &lm : prior.landmarks)
    count += lm.camera == camera;
  if (count >= cfg.landmarks_per_camera)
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
  M G(2 * tr.size(), 3), J = M::Zero(2 * tr.size(), prior.P.cols());
  D r(G.rows());
  for (int iter = 0; iter < 4; ++iter) {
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
    if (iter < 3)
      X += (G.transpose() * G).ldlt().solve(G.transpose() * r);
  }
  if (!X.allFinite() || r.cwiseAbs().maxCoeff() > 2.5)
    return false;
  R info = G.transpose() * G;
  Eigen::SelfAdjointEigenSolver<R> eig(info);
  if (eig.eigenvalues()[0] < 1e-6)
    return false;
  // Orthogonal decomposition: augmentation consumes the landmark-column
  // component; the remaining independent component constrains the poses.
  R noise = cfg.pixel_sigma * cfg.pixel_sigma * info.ldlt().solve(R::Identity());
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
  if (cfg.visual_innovation_gate) {
    const M J0 = Jp.bottomRows(rows);
    const D r0 = rp.tail(rows);
    M S = J0 * prior.P * J0.transpose();
    S.diagonal().array() += cfg.pixel_sigma * cfg.pixel_sigma;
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
  prior.landmarks.back().t = t;
  M H = M::Zero(rows, prior.P.cols());
  H.leftCols(J.cols()) = Jp.bottomRows(rows);
  double gauge_residual = std::numeric_limits<double>::quiet_NaN();
  if (cfg.diagnostic_ledger)
    gauge_residual = (H*prior.gaugeBasis(prior.x.p)).norm();
  double nis = std::numeric_limits<double>::quiet_NaN();
  const bool applied = visualUpdate(prior,H,rp.tail(rows),cfg.pixel_sigma,&nis);
  if (cfg.diagnostic_ledger && applied) {
    const int lmidx = prior.landmarkIndex(tr.id);
    const double age = tr.back().t - tr.front().t;
    const double dsig = std::sqrt(relative.trace() / 3.);
    recordDiagnostic(EventKind::kLandmarkPromote, before, prior, 0., nis,
                     rp.tail(rows).norm(), uint32_t(rows),
                     kDiagnosticFlagAccepted, gauge_residual, camera,
                     distance, dsig, age, uint32_t(lmidx), tr.id);
  }
  stats.map_added++;
  return true;
}

bool Estimator::observeLandmark(const Track &tr) {
  int index = prior.landmarkIndex(tr.id);
  if (index < 0 || tr.empty() || tr.back().t != t)
    return false;
  const int id = int((index - prior.firstLandmark()) / 3);
  if (cfg.landmark_min_age > 0. &&
      t - prior.landmarks[id].t < cfg.landmark_min_age)
    return true;
  int used = 0;
  bool stereo = false;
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
    const bool sparse_map =
        cfg.sparse_observe_map_threshold > 0 &&
        int(prior.landmarks.size()) < cfg.sparse_observe_map_threshold;
    const double sigma =
        cfg.pixel_sigma *
        (sparse_map ? cfg.sparse_observe_sigma_scale : 1.0);
    Eigen::Matrix2d S = H * prior.P * H.transpose();
    S.diagonal().array() += sigma * sigma;
    Eigen::LDLT<Eigen::Matrix2d> solver(S);
    // 99% two-dimensional innovation gate, with an absolute gross match gate.
    if (!solver.isPositive() || r.norm() > 8 || r.dot(solver.solve(r)) > 9.21)
      continue;
    const State before = prior.x;
    double gauge_residual = std::numeric_limits<double>::quiet_NaN();
    if (cfg.diagnostic_ledger)
      gauge_residual = (H*prior.gaugeBasis(prior.x.p)).norm();
    double nis = std::numeric_limits<double>::quiet_NaN();
    const bool applied = visualUpdate(prior,H,r,sigma,&nis);
    if (cfg.diagnostic_ledger && applied) {
      const double depth =
          (prior.landmarks[id].p - prior.poses.back().p).norm();
      const double dsig = std::sqrt(
          std::max(0., prior.P.block<3, 3>(index, index).trace() / 3.));
      const double age = t - prior.landmarks[id].t;
      recordDiagnostic(EventKind::kLandmarkObserve, before, prior, 0., nis,
                       r.norm(), 2, kDiagnosticFlagAccepted, gauge_residual,
                       prior.landmarks[id].camera, depth, dsig, age,
                       uint32_t(index), tr.id);
    }
    used++;
    stereo |= u.camera != prior.landmarks[id].camera;
  }
  if (!used) {
    stats.map_rejected++;
    return false;
  }
  stats.visual_map++;
  stats.visual_tracks++;
  stats.visual_by_camera[prior.landmarks[id].camera]++;
  if (stereo && used >= 2)
    stats.visual_stereo++;
  return true;
}


void Estimator::observeLandmarksBatch(const std::vector<uint64_t> &skip) {
  struct Row {
    int index;
    Eigen::Matrix<double, 2, 6> J;
    Eigen::Matrix<double, 2, 3> G;
    Eigen::Vector2d r;
  };
  struct TrackState {
    uint64_t id;
    int index;
    int camera;
    bool stereo;
    int used;
  };
  std::vector<Row> rows;
  std::vector<TrackState> states;
  std::vector<uint64_t> rejected;
  const auto skipped = [&](uint64_t id) {
    return std::find(skip.begin(), skip.end(), id) != skip.end();
  };
  for (auto &f : front) {
    for (auto it = f.tracks.begin(); it != f.tracks.end(); ++it) {
      const int index = prior.landmarkIndex(it->id);
      if (index < 0 || skipped(it->id))
        continue;
      const int id = int((index - prior.firstLandmark()) / 3);
      if (it->empty())
        continue;
      if (it->back().t != t) {
        if (t - it->back().t > .25)
          rejected.push_back(it->id);
        continue;
      }
      int used = 0;
      bool stereo = false;
      for (const auto &u : *it) {
        if (u.t != t)
          continue;
        Eigen::Matrix<double, 2, 3> G;
        Eigen::Matrix<double, 2, 6> J;
        Eigen::Vector2d r;
        if (!project(cam[u.camera], prior.poses.back(), prior.landmarks[id].p, u,
                     G, J, r))
          continue;
        M H = M::Zero(2, prior.P.cols());
        H.block(0, prior.firstLandmark() - 6, 2, 6) = J;
        H.block(0, index, 2, 3) = G;
        const double sigma = cfg.pixel_sigma;
        Eigen::Matrix2d S = H * prior.P * H.transpose();
        S.diagonal().array() += sigma * sigma;
        Eigen::LDLT<Eigen::Matrix2d> solver(S);
        if (!solver.isPositive() || r.norm() > 8 ||
            r.dot(solver.solve(r)) > 9.21)
          continue;
        rows.push_back({index, J, G, r});
        used++;
        stereo |= u.camera != prior.landmarks[id].camera;
      }
      if (used)
        states.push_back({it->id, index, prior.landmarks[id].camera, stereo, used});
      else
        rejected.push_back(it->id);
    }
  }
  if (!rows.empty()) {
    M H = M::Zero(2 * rows.size(), prior.P.cols());
    D r = D::Zero(2 * rows.size());
    for (size_t i = 0; i < rows.size(); ++i) {
      H.block(2 * i, prior.firstLandmark() - 6, 2, 6) = rows[i].J;
      H.block(2 * i, rows[i].index, 2, 3) = rows[i].G;
      r.segment<2>(2 * i) = rows[i].r;
    }
    const State before = prior.x;
    double gauge_residual = std::numeric_limits<double>::quiet_NaN();
    if (cfg.diagnostic_ledger)
      gauge_residual = (H * prior.gaugeBasis(prior.x.p)).norm();
    double nis = std::numeric_limits<double>::quiet_NaN();
    const bool applied = visualUpdate(prior, H, r, cfg.pixel_sigma, &nis);
    if (!applied)
      return;
    if (cfg.diagnostic_ledger)
      recordDiagnostic(EventKind::kLandmarkObserve, before, prior, 0., nis,
                       r.norm(), uint32_t(H.rows()), kDiagnosticFlagAccepted,
                       gauge_residual);
    for (const auto &st : states) {
      stats.visual_map++;
      stats.visual_tracks++;
      stats.visual_by_camera[st.camera]++;
      if (st.stereo && st.used >= 2)
        stats.visual_stereo++;
    }
  }
  for (const auto &st : states) {
    for (auto &f : front) {
      if (f.tracks.empty()) continue;
      auto it = std::find_if(f.tracks.begin(), f.tracks.end(),
                             [&](const Track &tr) { return tr.id == st.id; });
      if (it == f.tracks.end())
        continue;
      auto cur = std::find_if(it->begin(), it->end(),
                              [&](const Sample &u) { return u.t == t; });
      if (cur != it->end())
        it->erase(it->begin(), cur);
    }
  }
  for (const auto &id : rejected) {
    stats.map_rejected++;
    for (auto &f : front) {
      auto it = std::find_if(f.tracks.begin(), f.tracks.end(),
                             [&](const Track &tr) { return tr.id == id; });
      if (it != f.tracks.end())
        f.tracks.erase(it);
    }
  }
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
