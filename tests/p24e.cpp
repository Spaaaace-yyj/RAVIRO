#include "raviro.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace raviro {
struct P24ETestAccess {
  static void fuse(Estimator &e, const std::vector<Track> &tracks) {
    e.fuse(e.prior, tracks, true);
  }
};
}
namespace {
void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
Pose truth(double t) {
  Pose p;
  p.p = V(.5 * t, .1 * t, 0.);
  p.rot = expSO3(V(0, 0, .2 * t));
  return p;
}
Camera makeCamera(double x) {
  Camera c;
  c.rot << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  c.fx = c.fy = 220;
  c.cx = 159.5;
  c.cy = 119.5;
  c.p = c.rot * V(.06 * x, 0, 0);
  return c;
}
void msckfFixedLinearizationTest() {
  Config c;
  c.camera_enabled = {true, true, false};
  c.tof_enabled = false;
  c.gauge_consistency = true;
  c.gauge_projection = true;
  c.gauge_reset = true;
  c.gauge_reset_landmarks = true;
  c.gauge_reset_msckf = true;
  c.visual_innovation_gate = false;
  c.persistent_vision = false;
  c.vision_threads = 1;
  c.features = 10;
  c.landmarks_per_camera = 8;
  c.diagnostic_ledger = true;
  c.diagnostic_capacity = 256;
  c.diagnostic_record_imu = false;
  Estimator e(c);
  e.cam[0] = makeCamera(0);
  e.cam[1] = makeCamera(1);
  e.ready = true;
  e.scale = true;
  e.t = .2;
  for (int i = 0; i < 3; ++i) {
    const double t = .1 * i;
    Pose p = truth(t);
    if (i == 2) {
      p.rot *= expSO3(V(0, 0, .06));
      p.p += V(.01, -.005, 0);
    }
    e.prior.x.rot = p.rot;
    e.prior.x.p = p.p;
    e.prior.clone(t);
  }
  // Several stereo tracks across the field of view; both cameras observe
  // each world point.  The multi-track update exercises the same larger
  // pass-0 nominal change seen in the real structureless batches.
  const Pose final_truth = truth(.2);
  std::vector<Track> tracks;
  for (int k = 0; k < 5; ++k) {
    const V X = final_truth.p + final_truth.rot *
        (e.cam[0].rot * V(.5 * (k - 2), .3 * ((k & 1) ? 1 : -1), 2.5 + .4 * k));
    Track tr;
    tr.id = uint64_t(k + 1);
    for (int i = 0; i < 3; ++i) {
      const double t = .1 * i;
      const Pose p = truth(t);
      for (int cam = 0; cam < 2; ++cam) {
        const Camera &camera = e.cam[cam];
        const V y = p.rot.transpose() * (X - p.p);
        const V q = camera.rot.transpose() * (y - camera.p);
        Sample s;
        s.t = t;
        s.camera = cam;
        s.pixel = cv::Point2f(float(camera.fx * q.x() / q.z() + camera.cx),
                              float(camera.fy * q.y() / q.z() + camera.cy));
        tr.push_back(s);
      }
    }
    tracks.push_back(tr);
  }
  const State before_state = e.prior.x;
  P24ETestAccess::fuse(e, tracks);
  check(e.stats.correction_rejected == 0,
        "P24-E synthetic MSCKF update should not be rejected");
  const double state_delta =
      (e.prior.x.p - before_state.p).norm() +
      (e.prior.x.v - before_state.v).norm() +
      (e.prior.x.a - before_state.a).norm() +
      (e.prior.x.w - before_state.w).norm() +
      (e.prior.x.bg - before_state.bg).norm() +
      (e.prior.x.ba - before_state.ba).norm() +
      Eigen::AngleAxisd(before_state.rot.transpose() * e.prior.x.rot).angle();
  check(state_delta > 1e-7,
        "P24-E synthetic MSCKF update should change the posterior state");
  std::vector<DiagnosticEvent> events;
  e.diagnostics.drain(events);
  const DiagnosticEvent *msckf = nullptr;
  for (const auto &ev : events)
    if (ev.kind == static_cast<uint8_t>(EventKind::kMsckfFinal) &&
        (ev.flags & kDiagnosticFlagAccepted))
      msckf = &ev;
  check(msckf != nullptr, "P24-E synthetic MSCKF final event missing");
  check(msckf->h_rows >= 6, "P24-E synthetic MSCKF has too few rows");
  check(e.prior.P.allFinite() &&
            (e.prior.P - e.prior.P.transpose()).norm() < 1e-8,
        "P24-E synthetic posterior covariance finite/symmetric");
  Eigen::SelfAdjointEigenSolver<M> eig(e.prior.P);
  check(eig.info() == Eigen::Success && eig.eigenvalues().minCoeff() > -1e-8,
        "P24-E synthetic posterior covariance PSD");
  std::cout << "P24-E path residual=" << msckf->gauge_residual
            << " h_rows=" << msckf->h_rows << " nis=" << msckf->nis
            << " innov=" << msckf->innovation << "\n";
  check(std::isfinite(msckf->gauge_residual) &&
            msckf->gauge_residual < 1e-4,
        "P24-E structureless linearization keeps pre-projection gauge residual controlled");
}
} // namespace
int main() {
  try {
    msckfFixedLinearizationTest();
    std::cout << "P24-E fixed linearization audit passed\n";
  } catch (const std::exception &e) {
    std::cerr << "P24-E test failed: " << e.what() << "\n";
    return 1;
  }
}
