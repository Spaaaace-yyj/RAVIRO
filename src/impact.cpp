#include "raviro.hpp"
namespace raviro {
namespace {
// Covariance of the latent increments [dv_W, da_W, dw_B].
D variance() {
  D q(9);
  q << 4, 4, 4, 100, 100, 100, 9, 9, 9;
  return q;
}
} // namespace
void Estimate::propose() {
  // Insert after plane, before pose clones. The jump is independent of x^-.
  ensureGauge();
  int k = P.rows(), m = k - 24;
  if (transported_gauge) {
    M N=M::Zero(k+9,4);
    N.topRows(24)=gauge_reference.topRows(24);
    N.bottomRows(m)=gauge_reference.bottomRows(m);
    gauge_reference.swap(N);
  }
  M augmented = M::Zero(k + 9, k + 9);
  augmented.topLeftCorner(24, 24) = P.topLeftCorner(24, 24);
  augmented.topRightCorner(24, m) = P.topRightCorner(24, m);
  augmented.bottomLeftCorner(m, 24) = P.bottomLeftCorner(m, 24);
  augmented.bottomRightCorner(m, m) = P.bottomRightCorner(m, m);
  jump = D::Zero(9);
  M Q = variance().asDiagonal();
  augmented.block(6, 6, 9, 9) += Q;
  augmented.block(24, 24, 9, 9) = Q;
  augmented.block(6, 24, 9, 9) = Q;
  augmented.block(24, 6, 9, 9) = Q;
  P.swap(augmented);
}
void Estimate::resolve(bool keep) {
  if (!keep) {
    // The smooth hypothesis conditions all correlated variables on jump=0.
    M H = M::Zero(9, P.rows());
    H.middleCols(24, 9).setIdentity();
    update(H, -jump, 0);
  }
  eraseBlock(24,9);
  jump.resize(0);
}
void Estimator::decide() {
  if (!output.jump.size() || t - stats.event < .065)
    return;
  // Density ratio at zero for nested linear Gaussian models. With robust
  // weights and relinearization this is a score, not a calibrated probability.
  M post = output.P.block(24, 24, 9, 9);
  Eigen::LDLT<M> ldlt(post);
  if (!ldlt.isPositive() || ldlt.vectorD().minCoeff() <= 1e-15) {
    if (t - stats.event >= .28) {
      prior.resolve(true);
      output.resolve(true);
      stats.uncertain++;
    }
    return;
  }
  stats.score = .5 * (output.jump.dot(ldlt.solve(output.jump)) +
                      ldlt.vectorD().array().log().sum() -
                      variance().array().log().sum());
  bool evidence =
      stats.visual > stats.event + .04 && post.topLeftCorner(3, 3).trace() < 3.;
  bool confirmed = evidence && stats.score > 4.;
  bool rejected = evidence && stats.score < -2.;
  if (!confirmed && !rejected && t - stats.event < .28)
    return;
  if (confirmed)
    stats.confirmed++;
  else if (rejected)
    stats.rejected++;
  else
    stats.uncertain++;
  // If observations are insufficient, marginalize with broad uncertainty.
  prior.resolve(!rejected);
  output.resolve(!rejected);
}
} // namespace raviro
