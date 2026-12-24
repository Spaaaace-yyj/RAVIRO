#include "raviro.hpp"
#include <cmath>
namespace raviro {
namespace {
void storeState(const State &s, DiagnosticEvent &e, bool after) {
  Eigen::Quaterniond q(s.rot);
  q.normalize();
  double *quat = after ? e.q_after : e.q_before;
  quat[0] = q.w();
  quat[1] = q.x();
  quat[2] = q.y();
  quat[3] = q.z();
  double *p = after ? e.p_after : e.p_before;
  double *v = after ? e.v_after : e.v_before;
  double *a = after ? e.a_after : e.a_before;
  double *w = after ? e.w_after : e.w_before;
  double *bg = after ? e.bg_after : e.bg_before;
  double *ba = after ? e.ba_after : e.ba_before;
  for (int i = 0; i < 3; ++i) {
    p[i] = s.p[i];
    v[i] = s.v[i];
    a[i] = s.a[i];
    w[i] = s.w[i];
    bg[i] = s.bg[i];
    ba[i] = s.ba[i];
  }
}
} // namespace
void Estimator::setDiagnosticContext(int64_t stamp_ns, uint32_t reset_id) {
  diag_stamp_ns = stamp_ns;
  diag_reset_id = reset_id;
}
void Estimator::recordDiagnostic(EventKind kind, const State &before,
                                 const Estimate &after, double dt, double nis,
                                 double innovation, uint32_t h_rows,
                                 uint32_t flags, double gauge_residual,
                                 int landmark_camera, double landmark_depth,
                                 double landmark_depth_sigma,
                                 double landmark_age, uint32_t landmark_index,
                                 uint64_t landmark_track_id) {
  if (!diagnostics.enabled())
    return;
  if ((kind == EventKind::kPropagate || kind == EventKind::kImuInput) &&
      !diagnostics.recordImu())
    return;
  DiagnosticEvent e;
  e.frame_seq = diag_frame_seq;
  e.stamp_ns = diag_stamp_ns;
  e.t = t;
  e.dt = dt;
  e.nis = nis;
  e.innovation = innovation;
  e.gauge_residual = gauge_residual;
  e.reset_id = diag_reset_id;
  e.h_rows = h_rows;
  e.poses = uint32_t(after.poses.size());
  e.map_count = uint32_t(after.landmarks.size());
  e.flags = flags;
  e.kind = static_cast<uint8_t>(kind);
  e.input_mask = static_cast<uint8_t>(after.input_mask);
  e.landmark_index = landmark_index;
  e.track_id = uint32_t(landmark_track_id);
  e.depth = float(landmark_depth);
  e.depth_sigma = float(landmark_depth_sigma);
  e.track_age = float(landmark_age);
  e.camera = landmark_camera >= 0 ? uint8_t(landmark_camera) : uint8_t(255);
  storeState(before, e, false);
  storeState(after.x, e, true);
  if (after.P.rows() >= 21) {
    for (int i = 0; i < 21; ++i)
      e.P_diag[i] = after.P(i, i);
    e.p_trace = after.P.trace();
  }
  diagnostics.add(e);
}
} // namespace raviro
