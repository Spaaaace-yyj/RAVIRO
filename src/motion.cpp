#include "raviro.hpp"
#include <algorithm>
#include <stdexcept>
namespace raviro {
R skew(const V &v) {
  R m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
R expSO3(const V &v) {
  double a = v.norm();
  if (a < 1e-10)
    return R::Identity() + skew(v);
  return Eigen::AngleAxisd(a, v / a).toRotationMatrix();
}
R jr(const V &v) {
  double a = v.norm();
  R s = skew(v);
  if (a < 1e-4)
    return R::Identity() - .5 * s + s * s / 6.;
  return R::Identity() - (1 - std::cos(a)) / (a * a) * s +
         (a - std::sin(a)) / (a * a * a) * s * s;
}
static M tangent(const V &n) {
  M b(3, 2);
  b.col(0) = n.unitOrthogonal();
  b.col(1) = n.cross(V(b.col(0)));
  return b;
}
Estimate::Estimate() {
  D s(24);
  s << .008, .008, .001, .001, .001, .001, .025, .025, .025, 1, 1, 1, .1, .1,
      .1, .003, .003, .003, .04, .04, .04, 1, 1, 1;
  P = s.array().square().matrix().asDiagonal();
}
void Estimate::propagate(double h, const Config &c) {
  ensureGauge();
  const R I = R::Identity();
  // Do not claim input-conditioned precision across a missing IMU interval.
  if (c.hybrid_imu && input_age >= .025) input_mask = 0;
  input_age += h;
  const double jerk = input_mask == 63 ? 0. : c.jerk;
  const double angular = (input_mask & 7) == 7 ? 0. : c.angular;
  V phi = x.w * h;
  R U = expSO3(phi);
  Eigen::Matrix<double, 21, 21> F = Eigen::Matrix<double, 21, 21>::Identity(), Q = Eigen::Matrix<double, 21, 21>::Zero();
  F.block<3, 3>(0, 0) = U.transpose();
  F.block<3, 3>(0, 12) = h * jr(phi);
  F.block<3, 3>(3, 6) = h * I;
  F.block<3, 3>(3, 9) = .5 * h * h * I;
  F.block<3, 3>(6, 9) = h * I;
  V a_mid = x.a, a_end = x.a;
  if (c.hybrid_imu && input_mask == 63) {
    // Hold the measured body specific force over this short IMU interval,
    // integrating translation at the midpoint attitude. Unlike a frozen
    // world acceleration, this respects gravity and rotating body axes.
    const V gravity = 9.81 * V::UnitZ();
    const V f = x.rot.transpose() * (x.a + gravity);
    auto linearize = [&](double dt, V &acc, R &Jtheta, R &Ja, R &Jw) {
      const V ph = dt*x.w;
      const R A = expSO3(ph);
      acc = x.rot*A*f - gravity;
      Jtheta = x.rot * (A*skew(f) - skew(A*f));
      Ja = x.rot*A*x.rot.transpose();
      Jw = -dt*x.rot*A*skew(f)*jr(ph);
    };
    R Jt, Ja, Jw;
    linearize(.5*h, a_mid, Jt, Ja, Jw);
    F.block<3,3>(3,0) = .5*h*h*Jt;
    F.block<3,3>(3,9) = .5*h*h*Ja;
    F.block<3,3>(3,12) = .5*h*h*Jw;
    F.block<3,3>(6,0) = h*Jt;
    F.block<3,3>(6,9) = h*Ja;
    F.block<3,3>(6,12) = h*Jw;
    linearize(h, a_end, Jt, Ja, Jw);
    F.block<3,3>(9,0) = Jt;
    F.block<3,3>(9,9) = Ja;
    F.block<3,3>(9,12) = Jw;
  }
  if (jerk > 0.) {
    R q;
    q << pow(h, 5) / 20, pow(h, 4) / 8, pow(h, 3) / 6, pow(h, 4) / 8,
        pow(h, 3) / 3, h * h / 2, pow(h, 3) / 6, h * h / 2, h;
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++)
        Q.block<3, 3>(3 + 3 * i, 3 + 3 * j) = jerk * jerk * q(i, j) * I;
  }
  // Gauss-Legendre quadrature for frozen non-zero angular rate.
  if (angular > 0.) {
    for (double u : {.5 - std::sqrt(1. / 12), .5 + std::sqrt(1. / 12)}) {
      R A = h * u * jr(u * phi);
      double w = h * .5 * angular * angular;
      Q.block<3, 3>(0, 0) += w * A * A.transpose();
      Q.block<3, 3>(0, 12) += w * A;
      Q.block<3, 3>(12, 0) += w * A.transpose();
      Q.block<3, 3>(12, 12) += w * I;
    }
  }
  Q.block<3, 3>(15, 15) = 1e-8 * h * I;
  Q.block<3, 3>(18, 18) = 1e-5 * h * I;
  if (transported_gauge)
    gauge_reference.topRows(21)=(F*gauge_reference.topRows(21)).eval();
  P.topRows(21) = (F * P.topRows(21)).eval();
  P.leftCols(21) = (P.leftCols(21) * F.transpose()).eval();
  P.topLeftCorner(21, 21) += Q;
  x.p += h * x.v + .5 * h * h * a_mid;
  x.v += h * a_mid;
  x.a = a_end;
  x.rot *= U;
}
// Four infinitesimal gauge transformations of a gravity-aligned local
// odometer: global translations and rotation about world gravity. The
// origin is held fixed across an update (changing it only changes the basis).
M Estimate::gaugeBasis(const V &origin) const {
  M N = M::Zero(P.rows(), 4);
  const V z = V::UnitZ();
  auto pose = [&](const Pose &p, int k) {
    N.block<3,1>(k,3) = p.rot.transpose()*z;
    N.block<3,3>(k+3,0).setIdentity();
    N.block<3,1>(k+3,3) = z.cross(p.p-origin);
  };
  pose(x,0);
  N.block<3,1>(6,3) = z.cross(x.v);
  N.block<3,1>(9,3) = z.cross(x.a);
  N.block<2,1>(21,3) = tangent(n).transpose()*z.cross(n);
  N.block<1,3>(23,0) = -n.transpose();
  N(23,3) = -z.cross(n).dot(origin);
  if (jump.size()) {
    N.block<3,1>(24,3) = z.cross(V(jump.head<3>()));
    N.block<3,1>(27,3) = z.cross(V(jump.segment<3>(3)));
  }
  int k=firstPose();
  for (const auto &p : poses) { pose(p,k); k+=6; }
  for (const auto &lm : landmarks) {
    N.block<3,3>(k,0).setIdentity();
    N.block<3,1>(k,3) = z.cross(lm.p-origin);
    k+=3;
  }
  return N;
}
void projectGauge(M &H, const M &N) {
  if (!H.rows() || H.cols()!=N.rows()) return;
  M support=N;
  std::vector<int> unused;
  for (int j=0; j<H.cols(); ++j)
    if (H.col(j).squaredNorm()==0.) { support.row(j).setZero(); unused.push_back(j); }
  // Rank-revealing orthogonal projection; zero rows stay zero. Avoid normal
  // equations on large position/yaw columns or rank-deficient supports.
  Eigen::ColPivHouseholderQR<M> qr(support);
  const int rank=qr.rank();
  if (!rank) return;
  M Q=qr.householderQ()*M::Identity(support.rows(),rank);
  H -= ((H*Q)*Q.transpose()).eval();
  for (int j : unused) H.col(j).setZero();
}
void Estimate::ensureGauge() {
  if (transported_gauge && !gauge_reference.size())
    gauge_reference=gaugeBasis(x.p);
}
M Estimate::activeGaugeBasis() const {
  return (transported_gauge && gauge_reference.size()) ?
      gauge_reference : gaugeBasis(x.p);
}
void Estimate::constrainGauge(M &H) const {
  if (transported_gauge) projectGauge(H,activeGaugeBasis());
}
void Estimate::correct(const D &dx, bool reset_covariance,
                       bool apply_gauge_reset) {
  if (reset_covariance) ensureGauge();
  const V origin = x.p;
  M G;
  const bool constrain = reset_covariance && !transported_gauge && gauge_consistency && gauge_reset &&
                         apply_gauge_reset;
  if (constrain) G = gaugeBasis(origin);

  auto rotate = [&](Pose &p, int k) {
    V u = dx.segment<3>(k);
    p.rot *= expSO3(u);
    p.p += dx.segment<3>(k + 3);
    if (reset_covariance && u.squaredNorm() > 1e-20) {
      R J = jr(u);
      if (constrain) G.middleRows(k,3) = (J*G.middleRows(k,3)).eval();
      if (transported_gauge)
        gauge_reference.middleRows(k,3)=(J*gauge_reference.middleRows(k,3)).eval();
      P.middleRows(k, 3) = (J * P.middleRows(k, 3)).eval();
      P.middleCols(k, 3) = (P.middleCols(k, 3) * J.transpose()).eval();
    }
  };
  rotate(x, 0);
  x.v += dx.segment<3>(6);
  x.a += dx.segment<3>(9);
  x.w += dx.segment<3>(12);
  x.bg += dx.segment<3>(15);
  x.ba += dx.segment<3>(18);
  if (dx.segment<2>(21).squaredNorm() > 1e-20) {
    M B = tangent(n);
    V raw = n + B * dx.segment<2>(21);
    n = raw.normalized();
    if (reset_covariance) {
      M J = tangent(n).transpose() * B / raw.norm();
      if (constrain) G.middleRows(21,2) = (J*G.middleRows(21,2)).eval();
      if (transported_gauge)
        gauge_reference.middleRows(21,2)=(J*gauge_reference.middleRows(21,2)).eval();
      P.middleRows(21, 2) = (J * P.middleRows(21, 2)).eval();
      P.middleCols(21, 2) = (P.middleCols(21, 2) * J.transpose()).eval();
    }
  }
  d += dx[23];
  if (jump.size())
    jump += dx.segment(24, 9);
  int k = firstPose();
  for (auto &pose : poses) {
    rotate(pose, k);
    k += 6;
  }
  for (auto &lm : landmarks) {
    lm.p += dx.segment<3>(k);
    k += 3;
  }
  if (constrain) {
    // The ordinary additive/right-SO(3) reset transports G=J*N_old,
    // not exactly N_new. Apply the minimum Frobenius-norm rank-four
    // correction A=I+(N_new-G)*G^+ so A*G=N_new.
    // This is an observability-constrained reset, not full FEJ.
    const M E = gaugeBasis(origin)-G;
    const Eigen::Matrix4d gram = G.transpose()*G;
    if (E.leftCols(3).isZero(0.)) {
      // Pure stereo / unchanged plane: translations are already transported
      // exactly. Only the yaw column differs. A is rank one, so apply its
      // covariance congruence as one symmetric rank-two update, not three
      // dense matrix products per landmark observation.
      const D u = E.col(3);
      const D b = G*gram.ldlt().solve(Eigen::Vector4d::Unit(3));
      D v = P*b;
      v += .5*b.dot(v)*u;
      P.selfadjointView<Eigen::Lower>().rankUpdate(u,v);
      for (int j=0; j<P.cols(); ++j)
        P.col(j).head(j) = P.row(j).head(j).transpose();
    } else {
      // The changing plane normal also changes the translation gauge.
      const M B = gram.ldlt().solve(G.transpose());
      const M C = P*B.transpose();
      P.noalias() += E*C.transpose();
      P.noalias() += C*E.transpose();
      P.noalias() += E*(B*C)*E.transpose();
      P = ((P+P.transpose())*.5).eval();
    }
  }
}
void Estimate::limitGyroBiasDelta(D &delta, const V &gain) const {
  if (gain.isOnes(0.)) return;
  const V diff = (gain.array()-1.)*delta.segment<3>(15).array();
  delta.segment<3>(15) += diff;
  if ((input_mask&7)==7) delta.segment<3>(12) -= diff;
}
void Estimate::limitGyroBiasGain(M &KT, const M &S, const V &gain, M *posterior) const {
  if (gain.isOnes(0.)) return;
  const M E = KT.middleCols(15,3)*(gain-V::Ones()).asDiagonal();
  KT.middleCols(15,3) += E;
  // In a healthy gyro group, w+bg is the latest measured input.
  // Preserve the sum of gains, including their covariance cross-blocks.
  const bool input = (input_mask & 7) == 7;
  if (input) KT.middleCols(12,3) -= E;
  if (posterior) {
    const R Q = E.transpose()*S*E;
    posterior->block<3,3>(15,15) += Q;
    if (input) {
      posterior->block<3,3>(12,12) += Q;
      posterior->block<3,3>(12,15) -= Q;
      posterior->block<3,3>(15,12) -= Q;
    }
  }
}
void Estimate::update(const M &H, const D &innovation, double sigma, double gyro_bias_gain,
                      bool apply_gauge_reset) {
  update(H,innovation,sigma,V::Constant(gyro_bias_gain),apply_gauge_reset);
}
void Estimate::update(const M &raw_H, const D &innovation, double sigma, const V &gyro_bias_gain,
                      bool apply_gauge_reset) {
  if (!raw_H.rows())
    return;
  ensureGauge();
  M corrected;
  if (transported_gauge) { corrected=raw_H; constrainGauge(corrected); }
  const M &H=transported_gauge ? corrected : raw_H;
  M C = P * H.transpose(), S = H * C;
  S.diagonal().array() += sigma * sigma;
  Eigen::LDLT<M> solver(S);
  if (!solver.isPositive())
    return;
  M KT = solver.solve(C.transpose());
  D dx = KT.transpose() * innovation;
  limitGyroBiasDelta(dx,gyro_bias_gain);
  if (!dx.allFinite())
    return;
  P.noalias() -= C * KT;
  // P(K')=P(K)+(K'-K)S(K'-K)^T, exact Joseph-form covariance.
  limitGyroBiasGain(KT,S,gyro_bias_gain,&P);
  P = ((P + P.transpose()) * .5).eval();
  correct(dx, true, apply_gauge_reset);
}
// A verified stationary interval provides the independent physical
// constraint true angular rate=0; the raw gyro sample was already used
// to construct w. Observe w, NOT the same raw gyro again as independent data.
bool Estimate::zeroAngularRate(double sigma, double *nis) {
  if ((input_mask & 7)!=7 || jump.size() || !x.w.allFinite()) return false;
  ensureGauge();
  const M C=P.middleCols(12,3);
  R S=P.block<3,3>(12,12); S.diagonal().array()+=sigma*sigma;
  Eigen::LDLT<R> solver(S);
  if (!solver.isPositive()) return false;
  const V residual=-x.w;
  const double score=residual.dot(solver.solve(residual));
  if (nis) *nis=score;
  // A sudden actual movement immediately disables the zero-rate update.
  if (score>11.35) return false;
  const M optimal=solver.solve(C.transpose());
  // A stationary-rate observation is local to the gyro calibration. Do
  // not retroactively rotate old clones / position using correlated
  // visual covariances. Keep that uncertainty through the exact partial
  // gain Joseph excess, not by pretending a full Kalman gain was used.
  M KT=M::Zero(optimal.rows(),optimal.cols());
  KT.middleCols(12,6)=optimal.middleCols(12,6);
  const D dx=KT.transpose()*residual;
  if (!dx.allFinite()) return false;
  P.noalias()-=C*optimal;
  const M excess=KT-optimal;
  P.noalias()+=excess.transpose()*S*excess;
  P=((P+P.transpose())*.5).eval();
  correct(dx);
  return true;
}
int Estimate::updateImu(const V &g, const V &a, const Config &cfg, double *nis) {
  ensureGauge();
  if (nis) *nis=std::numeric_limits<double>::quiet_NaN();
  // In the healthy group, replace the old rate with the current input
  // minus bias. This is a stochastic state transformation, not an EKF
  // measurement of the old rate. Preserve pose/bias/clone correlations and
  // add independent sample noise exactly once. No double fusion.
  int healthy = 0;
  for (int i = 0; i < 6; ++i) {
    const double val = i < 3 ? g[i] : a[i-3];
    if (std::isfinite(val) &&
        std::abs(val) < .995 * (i < 3 ? cfg.gyro_limit : cfg.accel_limit))
      healthy |= 1 << i;
  }
  if (cfg.hybrid_imu) {
    const int next = ((healthy & 7) == 7 ? 7 : 0) |
                     ((healthy & 56) == 56 ? 56 : 0);
    // At a healthy-to-clipped transition, release the previously precise
    // input rate BEFORE evaluating the still-valid axes as measurements.
    if ((input_mask & 7) && !(next & 7))
      P.diagonal().segment<3>(12).array() += cfg.angular * cfg.angular * .005;
    if ((input_mask & 56) && !(next & 56))
      P.diagonal().segment<3>(9).array() += cfg.jerk * cfg.jerk * .005;
    auto replace = [&](int row, const Eigen::Matrix<double,3,21> &J,
                       double sigma) {
      // Transform only affected rows/columns, including all cross terms.
      // Evaluate both products before assigning into aliases.
      if (transported_gauge)
        gauge_reference.middleRows(row,3)=(J*gauge_reference.topRows(21)).eval();
      P.middleRows(row, 3) = (J * P.topRows(21)).eval();
      P.middleCols(row, 3) = (P.leftCols(21) * J.transpose()).eval();
      P.block<3,3>(row,row).diagonal().array() += sigma*sigma;
    };
    if (next & 7) {
      Eigen::Matrix<double,3,21> J = Eigen::Matrix<double,3,21>::Zero();
      J.block<3,3>(0,15) = -R::Identity();
      replace(12, J, cfg.gyro_sigma);
      x.w = g - x.bg;
    }
    if (next & 56) {
      const V f = a - x.ba;
      Eigen::Matrix<double,3,21> J = Eigen::Matrix<double,3,21>::Zero();
      J.block<3,3>(0,0) = -x.rot * skew(f);
      J.block<3,3>(0,18) = -x.rot;
      replace(9, J, cfg.accel_sigma);
      x.a = x.rot * f - 9.81 * V::UnitZ();
    }
    input_mask = next;
    input_age = 0.;
  }
  // IMU observes only the 21-dimensional body. Avoid dense work on zero
  // Jacobian columns; retain every covariance cross-correlation.
  Eigen::Matrix<double, 6, 21> H = Eigen::Matrix<double, 6, 21>::Zero();
  Eigen::Matrix<double, 6, 1> z;
  const V f = x.rot.transpose() * (x.a + 9.81 * V::UnitZ());
  int k = 0, mask = input_mask;
  for (int i = 0; i < 6; ++i) {
    const int j = i % 3;
    const double val = i < 3 ? g[j] : a[j];
    if (!std::isfinite(val) ||
        std::abs(val) >= .995 * (i < 3 ? cfg.gyro_limit : cfg.accel_limit))
      continue;
    if (input_mask & (1 << i)) continue;
    mask |= 1 << i;
    if (i < 3) {
      H(k, 12+j) = H(k, 15+j) = 1;
      z(k) = val - x.w[j] - x.bg[j];
    } else {
      H.block<1, 3>(k, 0) = skew(f).row(j);
      H.block<1, 3>(k, 9) = x.rot.col(j).transpose();
      H(k, 18+j) = 1;
      z(k) = val - f[j] - x.ba[j];
    }
    const double sigma = i < 3 ? cfg.gyro_sigma : cfg.accel_sigma;
    H.row(k) /= sigma;
    z(k++) /= sigma;
  }
  if (!k) return mask;
  if (transported_gauge) {
    M measured=H.topRows(k);
    projectGauge(measured,gauge_reference.topRows(21));
    H.topRows(k)=measured;
  }
  const M C = P.leftCols(21) * H.topRows(k).transpose();
  M S = H.topRows(k) * C.topRows(21);
  S.diagonal().array() += 1.;
  Eigen::LDLT<M> solver(S);
  if (!solver.isPositive()) return 0;
  if (nis) *nis=z.head(k).dot(solver.solve(z.head(k)));
  const M KT = solver.solve(C.transpose());
  const D dx = KT.transpose() * z.head(k);
  if (!dx.allFinite()) return 0;
  P.noalias() -= C * KT;
  P = ((P + P.transpose()) * .5).eval();
  correct(dx);
  return mask;
}
void Estimate::clone(double time) {
  ensureGauge();
  int k = firstLandmark(), n = P.rows(), tail = n - k;
  if (transported_gauge) {
    M N(n+6,4);
    N.topRows(k)=gauge_reference.topRows(k);
    N.middleRows(k,6)=gauge_reference.topRows(6);
    N.bottomRows(tail)=gauge_reference.bottomRows(tail);
    gauge_reference.swap(N);
  }
  Clone c;
  c.t = time;
  c.rot = x.rot;
  c.p = x.p;
  c.first.rot = c.rot; c.first.p = c.p; c.first_valid = true;
  poses.push_back(c);
  M augmented(n + 6, n + 6);
  augmented.topLeftCorner(k, k) = P.topLeftCorner(k, k);
  augmented.topRightCorner(k, tail) = P.topRightCorner(k, tail);
  augmented.bottomLeftCorner(tail, k) = P.bottomLeftCorner(tail, k);
  augmented.bottomRightCorner(tail, tail) = P.bottomRightCorner(tail, tail);
  augmented.block(k, 0, 6, k) = P.topLeftCorner(6, k);
  augmented.block(0, k, k, 6) = P.topLeftCorner(k, 6);
  augmented.block(k, k, 6, 6) = P.topLeftCorner(6, 6);
  augmented.block(k, k + 6, 6, tail) = P.topRightCorner(6, tail);
  augmented.block(k + 6, k, tail, 6) = P.bottomLeftCorner(tail, 6);
  P.swap(augmented);
}
void Estimate::eraseBlock(int k, int count) {
  ensureGauge();
  int tail = P.rows() - k - count;
  if (transported_gauge) {
    gauge_reference.middleRows(k,tail)=gauge_reference.bottomRows(tail).eval();
    gauge_reference.conservativeResize(k+tail,4);
  }
  P.middleRows(k, tail) = P.bottomRows(tail).eval();
  P.middleCols(k, tail) = P.rightCols(tail).eval();
  P.conservativeResize(k + tail, k + tail);
}
void Estimate::pop() { erasePose(0); }
void Estimate::erasePose(size_t i) {
  eraseBlock(firstPose() + 6 * int(i), 6);
  poses.erase(poses.begin() + i);
}
int Estimate::landmarkIndex(uint64_t id) const {
  for (size_t i = 0; i < landmarks.size(); ++i)
    if (landmarks[i].id == id)
      return firstLandmark() + 3 * int(i);
  return -1;
}
void Estimate::augmentLandmark(const Landmark &lm, const M &A, const R &noise) {
  // Conditional augmentation: new landmark error A*dx + measurement noise.
  // Retains all cross-correlation; the old state's marginal is unchanged.
  ensureGauge();
  if (transported_gauge) {
    M New = A*gauge_reference;
    int old=gauge_reference.rows();
    gauge_reference.conservativeResize(old+3,4);
    gauge_reference.bottomRows(3)=New;
  }
  M cross = A * P;
  R variance = cross * A.transpose() + noise;
  int k = P.rows();
  P.conservativeResize(k + 3, k + 3);
  P.bottomLeftCorner(3, k) = cross;
  P.topRightCorner(k, 3) = cross.transpose();
  P.bottomRightCorner(3, 3) = variance;
  landmarks.push_back(lm);
}
void Estimate::eraseLandmark(size_t i) {
  eraseBlock(firstLandmark() + 3 * int(i), 3);
  landmarks.erase(landmarks.begin() + i);
}
Estimator::Estimator(Config c) : cfg(c) {
  if (!(cfg.accel_limit > 0 && cfg.gyro_limit > 0 && cfg.jerk > 0 &&
        cfg.angular > 0 && cfg.pixel_sigma > 0 &&
        (cfg.mono_pixel_sigma == -1. || (std::isfinite(cfg.mono_pixel_sigma) &&
           cfg.mono_pixel_sigma >= cfg.pixel_sigma && cfg.mono_pixel_sigma <= 5.)) &&
        (!cfg.robust_track_innovation || cfg.visual_innovation_gate) &&
        (!cfg.paired_landmark_update || !cfg.batch_landmark_observations) &&
        cfg.gyro_sigma > 0 && cfg.accel_sigma > 0 &&
        cfg.visual_gyro_bias_gain >= 0. && cfg.visual_gyro_bias_gain <= 1. &&
        cfg.gyro_bias_guard_band > 0. && cfg.gyro_bias_guard_band <= .01 &&
        cfg.gyro_bias_static_sigma > 0. &&
        (!cfg.gyro_bias_guard || (cfg.hybrid_imu && cfg.persistent_vision &&
                                  cfg.rotation_tracking && cfg.stereo_enabled())) &&
        cfg.init_duration >= .15 && cfg.init_duration <= 5. && cfg.window >= 3 &&
        cfg.window <= 30 && cfg.features >= 10 && cfg.features <= 500 &&
        cfg.landmarks_per_camera >= 0 && cfg.landmarks_per_camera <= 20 &&
        cfg.track_update_sec >= .06 && cfg.track_update_sec <= .32 &&
        cfg.clone_horizon >= .32 && cfg.clone_horizon <= .60 &&
        (!cfg.retain_short_tracks || (cfg.async_tracks && cfg.persistent_vision)) &&
        (!cfg.feature_lifecycle || (cfg.async_tracks && cfg.persistent_vision)) &&
        (!cfg.reference_jacobians || (cfg.fixed_linearization && cfg.batch_gauge &&
                                      !cfg.transported_gauge)) &&
        (!cfg.rolling_visual_evidence || (cfg.persistent_vision && cfg.visual_innovation_gate)) &&
        (!cfg.stereo_temporal_gate || (cfg.rotation_tracking && cfg.stereo_enabled())) &&
        (!cfg.batch_landmark_observations || (cfg.persistent_vision && cfg.visual_innovation_gate &&
                                              cfg.batch_gauge && !cfg.transported_gauge)) &&
        cfg.max_factor_tracks >= 10 && cfg.max_factor_tracks <= 500 &&
        (cfg.mono_features == -1 || (cfg.mono_features >= 10 && cfg.mono_features <= 500)) &&
        cfg.mono_landmarks >= -1 && cfg.mono_landmarks <= 20 &&
        cfg.mono_factor_reserve >= 0 && cfg.mono_factor_reserve < cfg.max_factor_tracks &&
        (cfg.mono_track_update_sec == -1. || (cfg.mono_track_update_sec >= .06 && cfg.mono_track_update_sec <= .27)) &&
        cfg.vision_threads >= 1 && cfg.vision_threads <= 8 &&
        (!cfg.native_image_parallel || !cfg.parallel_lk) &&
        cfg.refill_ratio >= .5 && cfg.refill_ratio <= 1. &&
        cfg.diagnostic_capacity >= 64 && cfg.diagnostic_capacity <= 1000000))
    throw std::invalid_argument("invalid estimator configuration");
  if (std::none_of(cfg.camera_enabled.begin(), cfg.camera_enabled.end(),
                   [](bool enabled) { return enabled; }))
    throw std::invalid_argument("at least one camera must be enabled");
  if (!cfg.stereo_enabled() && !cfg.tof_enabled)
    throw std::invalid_argument(
        "metric initialization requires stereo or a co-visible camera and ToF");
  if (cfg.transported_gauge && (!cfg.gauge_consistency || !cfg.gauge_projection ||
      !cfg.persistent_vision || !cfg.hybrid_imu || !cfg.stereo_enabled() || cfg.tof_enabled))
    throw std::invalid_argument("transported gauge requires persistent hybrid stereo and ToF disabled");
  if (cfg.batch_gauge && (cfg.transported_gauge || !cfg.gauge_consistency ||
      !cfg.gauge_projection || !cfg.hybrid_imu || !cfg.persistent_vision ||
      !cfg.stereo_enabled() || cfg.tof_enabled ||
      cfg.gauge_reset_landmarks || cfg.gauge_reset_msckf))
    throw std::invalid_argument("batch gauge requires persistent hybrid stereo, ToF and legacy resets disabled");
  prior.transported_gauge = output.transported_gauge = cfg.transported_gauge;
  prior.gauge_consistency = output.gauge_consistency = cfg.gauge_consistency;
  prior.gauge_projection = output.gauge_projection = cfg.gauge_projection;
  prior.gauge_reset = output.gauge_reset = cfg.gauge_reset;
  diagnostics.configure(cfg.diagnostic_ledger,cfg.diagnostic_capacity,cfg.diagnostic_record_imu);
  if (!cfg.tof_enabled)
    stats.tof_result = "disabled";
}
void Estimator::advance(double stamp, bool before_imu) {
  const State before = prior.x;
  if (t < 0)
    t = stamp;
  if (stamp < t || stamp - t > 1.)
    throw std::invalid_argument("unordered timestamp or >1s sensor gap");
  const double dt = stamp - t;
  double remaining = dt;
  while (remaining > 1e-10) {
    double h = std::min(remaining, .005);
    prior.propagate(h, cfg);
    if (!cfg.persistent_vision) output.propagate(h, cfg);
    remaining -= h;
  }
  t = stamp;
  // Record the complete propagation step before any measurement update.
  if (cfg.diagnostic_ledger && dt > 1e-10)
    recordDiagnostic(EventKind::kPropagate, before, prior, dt);
  // The next IMU update synchronizes output anyway. Avoid copying the
  // complete clone/landmark covariance twice per sample in persistent mode.
  if (cfg.persistent_vision && before_imu && !prior.jump.size()) return;
  if (cfg.persistent_vision) output = prior;
  decide();
}
void Estimator::imu(double time, const V &g, const V &a) {
  const State init_before = prior.x;
  if (cfg.gyro_bias_guard) gyro_guard.push(time,g,a,cfg);
  if (!ready && cfg.gyro_bias_guard) {
    V bg,acc;
    if (!gyro_guard.stationary(time,cfg.init_duration,bg,acc)) return;
    prior.x.rot=Eigen::Quaterniond::FromTwoVectors(acc,V::UnitZ()).toRotationMatrix();
    prior.x.bg=bg;
    gyro_guard.anchor=bg;
    gyro_guard.calibrated=true;
    stats.init_samples=int(gyro_guard.samples.size());
    output=prior; ready=true;t=time;
    if (cfg.diagnostic_ledger) recordDiagnostic(EventKind::kInitialize, init_before, prior);
  }
  if (!ready) {
    if (!a.allFinite() || !g.allFinite() || g.norm() > .08 ||
        std::abs(a.norm() - 9.81) > .22 || time - last_init > .05 ||
        (init && (a - ga / init).norm() > .25)) {
      if (init)
        stats.init_resets++;
      init = stats.init_samples = 0;
      ga.setZero();
      gw.setZero();
      start = time;
    }
    last_init = time;
    if (!a.allFinite() || !g.allFinite() || g.norm() > .08 ||
        std::abs(a.norm() - 9.81) > .22)
      return;
    ga += a;
    gw += g;
    init++;
    stats.init_samples = init;
    if (init < 20 || time - start < cfg.init_duration)
      return;
    prior.x.rot =
        Eigen::Quaterniond::FromTwoVectors(ga, V::UnitZ()).toRotationMatrix();
    prior.x.bg = gw / init;
    output = prior;
    ready = true;
    t = time;
    if (cfg.diagnostic_ledger) recordDiagnostic(EventKind::kInitialize, init_before, prior);
  }
  advance(time, true);
  stats.mask = 0;
  bool clipped = false;
  for (int i = 0; i < 3; i++)
    if (std::isfinite(a[i]) && std::abs(a[i]) >= .995 * cfg.accel_limit)
      clipped = true;
  // Saturation proposes an event. Never infer a signed impulse from a rail.
  if (cfg.jump && clipped && !prior.jump.size() && time - stats.event > .12) {
    stats.events++;
    stats.event = time;
    stats.score = 0;
    prior.propose();
    if (!cfg.persistent_vision) output.propose();
  }
  // During contact even a healthy accelerometer axis can carry a short
  // pulse. Let it reset at the next sample rather than fitting the pulse
  // with a fictitious attitude change when gyros are unavailable.
  for (auto *s : {&prior, &output}) {
    if (cfg.persistent_vision && s == &output) break;
    if (cfg.jump && time > stats.event && time - stats.event <= .012)
      s->P.diagonal().segment<3>(9).array() += 400.;
    const State before_update = s->x;
    double input_nis = std::numeric_limits<double>::quiet_NaN();
    const int mask = s->updateImu(g, a, cfg, &input_nis);
    if (s == &prior) {
      if (cfg.diagnostic_ledger)
        recordDiagnostic(EventKind::kImuInput, before_update, prior, 0.,
                         input_nis, std::numeric_limits<double>::quiet_NaN(), 0,
                         mask ? kDiagnosticFlagAccepted : 0);
      stats.mask = mask;
      for (int i = 0; i < 6; ++i) {
        const double val = i < 3 ? g[i] : a[i-3];
        if (!std::isfinite(val) ||
            std::abs(val) >= .995 * (i < 3 ? cfg.gyro_limit : cfg.accel_limit))
          ++stats.clips;
        if (mask & (1 << i)) ++stats.used_axes;
      }
      if (mask) stats.imu = time;
      if (cfg.gyro_bias_guard && cfg.zero_angular_rate_update &&
          mask==63 && !prior.jump.size() &&
          gyro_guard.staticReady(time) && time-gyro_guard.last_update>=.019 &&
          g.norm()<.08 && std::abs(a.norm()-9.81)<.30) {
        gyro_guard.last_update=time;
        const State before_zero = prior.x;
        double zero_nis = std::numeric_limits<double>::quiet_NaN();
        if (prior.zeroAngularRate(cfg.gyro_bias_static_sigma, &zero_nis)) {
          if (cfg.diagnostic_ledger)
            recordDiagnostic(EventKind::kZeroRate, before_zero, prior, 0.,
                             zero_nis, std::numeric_limits<double>::quiet_NaN(), 3);
          // Anchor must be independent of the visual posterior; otherwise
          // repeated small visual corrections can walk the trust region.
          V mean,acc;
          if(gyro_guard.stationary(time,.7,mean,acc))
            gyro_guard.anchor+=.02*(mean-gyro_guard.anchor);
          ++gyro_guard.static_updates;
        }
      }
      if (cfg.gyro_bias_guard) {
        stats.bias_anchor=gyro_guard.anchor;
        stats.angular_static=gyro_guard.staticReady(time);
        stats.zero_rate_updates=gyro_guard.static_updates;
      }
    }
  }
  if (cfg.persistent_vision) output = prior;
}
HealthReport Estimator::healthReport() const {
  if (!ready || !scale)
    return {"INITIALIZING", !ready ? "imu_initialization" : "metric_initialization"};
  if (!output.P.allFinite())
    return {"LOST", "nonfinite_covariance"};
  if (output.P.block<3, 3>(3, 3).trace() > 1)
    return {"LOST", "position_covariance_limit"};
  if (t - stats.visual > .6) {
    if (t - stats.visual <= 1.5 && t - stats.imu < .05 && stats.mask == 63)
      return {"COASTING", "visual_stale"};
    return {"LOST", "visual_stale"};
  }
  for (int i = 0; i < 3; ++i)
    if (cfg.camera_enabled[i] && t - stats.camera_time[i] > .15)
      return {"DEGRADED", "camera_stale"};
  double metric = cfg.stereo_enabled() ? stats.metric : stats.plane_metric;
  if (stats.mask != 63 || t - stats.imu > .05)
    return {"DEGRADED", "imu_unhealthy"};
  if (t - stats.visual > .12 || t - metric > .3)
    return {"DEGRADED", "geometry_stale"};
  if (cfg.tof_enabled && t - stats.tof > .25)
    return {"DEGRADED", "range_stale"};
  if (output.jump.size() || t - stats.event < .2)
    return {"DEGRADED", "impact"};
  return {"TRACKING", "ok"};
}
} // namespace raviro
