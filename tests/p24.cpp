#include "raviro.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace raviro;
namespace {
void check(bool ok, const char *message) {
  if (!ok)
    throw std::runtime_error(message);
}
bool hasKind(const std::vector<DiagnosticEvent> &events, EventKind kind,
             uint32_t *count = nullptr) {
  uint32_t n = 0;
  for (const auto &e : events)
    if (e.kind == static_cast<uint8_t>(kind))
      ++n;
  if (count)
    *count = n;
  return n != 0;
}
void testLedgerQueue() {
  DiagnosticLedger ledger;
  ledger.configure(true, 2, true);
  for (int i = 0; i < 3; ++i) {
    DiagnosticEvent e;
    e.kind = static_cast<uint8_t>(EventKind::kMsckfFinal);
    e.stamp_ns = i;
    ledger.add(e);
  }
  check(ledger.produced() == 3 && ledger.dropped() == 1,
        "ledger orders and counts drops");
  std::vector<DiagnosticEvent> out;
  ledger.drain(out);
  check(out.size() == 2 && out[0].seq == 0 && out[1].seq == 1,
        "ledger drains bounded queue with sequence numbers");
  DiagnosticEvent e;
  e.kind = static_cast<uint8_t>(EventKind::kMsckfFinal);
  ledger.add(e);
  check(ledger.produced() == 4 && ledger.dropped() == 1,
        "ledger continues sequence after drain");
}
Config ledgerConfig(bool enabled, size_t capacity = 256) {
  Config c;
  c.hybrid_imu = true;
  c.persistent_vision = true;
  c.diagnostic_ledger = enabled;
  c.diagnostic_capacity = capacity;
  return c;
}
void feedImu(Estimator &e, bool enabled) {
  e.ready = true;
  e.t = 10.;
  e.prior.x.rot = expSO3(V(.02, -.01, .03));
  e.prior.x.w = V::Zero();
  e.prior.x.bg = V(.001, -.002, .003);
  e.output = e.prior;
  if (enabled)
    e.setDiagnosticContext(123456789LL, 7);
  for (int i = 1; i <= 20; ++i) {
    const double time = 10. + i * .005;
    e.imu(time, V(.01, -.02, .03), V(.03, -.04, 9.82));
  }
}
void testEventsDoNotChangeEstimate() {
  Estimator off(ledgerConfig(false));
  Estimator on(ledgerConfig(true));
  feedImu(off, false);
  feedImu(on, true);
  check((off.prior.x.p - on.prior.x.p).norm() < 1e-12 &&
            (off.prior.x.rot - on.prior.x.rot).norm() < 1e-12 &&
            (off.prior.x.w - on.prior.x.w).norm() < 1e-12 &&
            (off.prior.P - on.prior.P).norm() < 1e-10,
        "disabled/enabled ledger must not alter estimator state or covariance");
  check(off.diagnostics.produced() == 0, "ledger is off by default/config");
  std::vector<DiagnosticEvent> events;
  on.diagnostics.drain(events);
  check(!events.empty(), "ledger records estimator input events");
  uint32_t propagate = 0, imu = 0;
  check(hasKind(events, EventKind::kPropagate, &propagate) &&
            hasKind(events, EventKind::kImuInput, &imu),
        "ledger records propagation and IMU input events");
  check(propagate == 20 && imu == 20, "one propagation and IMU event per sample");
  for (const auto &e : events) {
    check(e.stamp_ns == 123456789LL && e.reset_id == 7,
          "ledger carries integer timestamp and reset context");
    check(e.seq < on.diagnostics.produced(), "ledger sequence is monotonic");
    check(std::isfinite(e.p_trace) && e.p_trace >= 0, "ledger covariance summary");
    const double qn = std::sqrt(e.q_before[0] * e.q_before[0] +
                                e.q_before[1] * e.q_before[1] +
                                e.q_before[2] * e.q_before[2] +
                                e.q_before[3] * e.q_before[3]);
    const double qa = std::sqrt(e.q_after[0] * e.q_after[0] +
                                e.q_after[1] * e.q_after[1] +
                                e.q_after[2] * e.q_after[2] +
                                e.q_after[3] * e.q_after[3]);
    check(std::abs(qn - 1.) < 1e-12 && std::abs(qa - 1.) < 1e-12,
          "ledger stores unit quaternions, not Euler yaw");
    for (int j = 0; j < 21; ++j)
      check(std::isfinite(e.P_diag[j]), "ledger stores finite covariance diagonal");
  }
  // The last event must be the last IMU state, so offline composition matches
  // the live filter without re-fusing sensors.
  const auto &last = events.back();
  const Eigen::Quaterniond q(on.prior.x.rot);
  check(std::abs(last.q_after[0] - q.w()) < 1e-12 &&
            std::abs(last.q_after[1] - q.x()) < 1e-12 &&
            std::abs(last.q_after[2] - q.y()) < 1e-12 &&
            std::abs(last.q_after[3] - q.z()) < 1e-12,
        "last ledger quaternion equals live state");
}
void zeroRateConfig(Config &c, bool update, bool ledger) {
  c.hybrid_imu = true;
  c.persistent_vision = true;
  c.rotation_tracking = true;
  c.gyro_bias_guard = true;
  c.tof_enabled = false;
  c.zero_angular_rate_update = update;
  c.diagnostic_ledger = ledger;
  c.diagnostic_capacity = 256;
}
void prepareStaticEstimator(Estimator &e, double time) {
  e.ready = true;
  e.t = time;
  e.prior.x.rot = R::Identity();
  e.prior.x.w = V::Zero();
  e.prior.x.bg = V::Zero();
  e.output = e.prior;
  e.gyro_guard.calibrated = true;
  e.gyro_guard.anchor = V::Zero();
  e.gyro_guard.still_since = time - 1.;
  e.gyro_guard.still_last = time;
  RotationEvidence q;
  q.valid = true;
  q.from = time - .8;
  q.to = time;
  q.flow = .2;
  q.translation = 0.;
  q.delta = R::Identity();
  e.gyro_guard.quiet_rotations.push_back(q);
}
void testZeroRateAblation() {
  for (bool enabled : {true, false}) {
    Config c;
    zeroRateConfig(c, enabled, true);
    Estimator e(c);
    const double time = 10.;
    prepareStaticEstimator(e, time);
    e.setDiagnosticContext(987654321LL, 3);
    e.imu(time, V::Zero(), V(0, 0, 9.81));
    check(e.prior.input_mask == 63, "healthy input group in zero-rate test");
    check((e.stats.zero_rate_updates > 0) == enabled,
          "zero-rate ablation flag gates the stationary update");
    std::vector<DiagnosticEvent> events;
    e.diagnostics.drain(events);
    uint32_t zero = 0;
    const bool found = hasKind(events, EventKind::kZeroRate, &zero);
    check(found == enabled, "zero-rate ledger event follows ablation flag");
    if (enabled) {
      check(zero == 1, "one zero-rate event per stationary update");
      for (const auto &ev : events)
        if (ev.kind == static_cast<uint8_t>(EventKind::kZeroRate)) {
          check(ev.h_rows == 3 && (ev.flags & kDiagnosticFlagAccepted) != 0,
                "zero-rate event reports observation rows and acceptance");
          check(std::isfinite(ev.nis) && ev.nis >= 0,
                "zero-rate event reports NIS");
        }
    }
  }
}
void testUnguardedVisualGaugeResetFlag() {
  Config c;
  c.gauge_consistency = true;
  c.gauge_reset = true;
  c.gyro_bias_guard = false;
  Estimator enabled(c), disabled(c);
  disabled.cfg.gauge_reset_landmarks = false;
  M H = M::Zero(1, 24);
  H(0, 0) = 1.0;
  D r(1);
  r[0] = 1.0;
  check(enabled.visualUpdate(enabled.prior, H, r, 0.01),
        "unguarded visual update succeeds");
  check(disabled.visualUpdate(disabled.prior, H, r, 0.01),
        "unguarded visual update with landmark reset off succeeds");
  check((enabled.prior.P - disabled.prior.P).norm() > 1e-8,
        "gauge_reset_landmarks gates covariance reset in the unguarded path");
}
} // namespace
int main() {
  Config defaults;
  check(defaults.gauge_reset_landmarks && defaults.gauge_reset_msckf,
        "P24-D: historical defaults preserved; P23 YAML opts landmark reset out");
  testLedgerQueue();
  testEventsDoNotChangeEstimate();
  testZeroRateAblation();
  testUnguardedVisualGaugeResetFlag();
  std::cout << "P24 diagnostic ledger, bounded queue, SO(3) snapshots, zero-rate ablation passed\n";
}
