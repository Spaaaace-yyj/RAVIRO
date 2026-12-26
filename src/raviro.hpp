#pragma once
#include <Eigen/Dense>
#include "diagnostics.hpp"
#include "visual_evidence.hpp"
#include <array>
#include <algorithm>
#include <cstdint>
#include <deque>
#include <opencv2/core.hpp>
#include <string>
#include <vector>
namespace raviro {
using V = Eigen::Vector3d;
using R = Eigen::Matrix3d;
using M = Eigen::MatrixXd;
using D = Eigen::VectorXd;
struct Pose {
  R rot = R::Identity();
  V p = V::Zero();
};
struct Camera : Pose {
  double fx = 0, fy = 0, cx = 0, cy = 0;
  V ray(double x, double y) const { return V((x - cx) / fx, (y - cy) / fy, 1); }
};
struct Config {
  double accel_limit = 156.96, gyro_limit = 34.9, jerk = 10, angular = 3,
         pixel_sigma = .65;
  int features = 70, window = 8, landmarks_per_camera = 8;
  int vision_threads = 1; // independent tracking/factor jobs; 1 = serial
  bool parallel_lk = false; // deterministic point partitions, no nested teams
  bool native_image_parallel = false; // OpenCV team, no nested manual LK
  bool prune_reverse_lk = false; // identical final acceptance, skip impossible candidates
  double refill_ratio = 1.; // replenish below fraction of camera feature budget
  int mono_features = -1, mono_landmarks = -1; // -1 = legacy per-camera limits
  int mono_factor_reserve = 0; // reserved slots when front and down compete
  bool async_tracks = false; // do not retire a live track on another camera tick
  bool retain_short_tracks = false, rolling_visual_evidence = false;
  // P26-T: retain KLT continuity independently of consumed observations.
  bool feature_lifecycle = false, two_view_mono = false;
  bool anchored_triangulation = false, reference_jacobians = false;
  bool sparse_visual_covariance = false;
  // P26-U: independent, default-off robust visual options.
  bool flow_consensus = false, robust_triangulation = false;
  bool robust_track_innovation = false, mono_parallax_gate = false;
  bool paired_landmark_update = false;
  // Fixed, per-camera measurement noise (px). Negative uses common sigma.
  // Avoid treating a weak/down camera as calibrated to the same pixel error.
  double mono_pixel_sigma = -1.;
  double pixelSigma(int i) const {return i==2&&mono_pixel_sigma>0.?mono_pixel_sigma:pixel_sigma;}
  bool batch_landmark_observations = false; // common-prior updates for existing map points
  bool stereo_temporal_gate = false; // conservative metric temporal outlier validation
  double clone_horizon = .32;
  double mono_track_update_sec = -1.; // -1 = legacy maturity threshold
  double trackAge(int i) const { return i==2 && mono_track_update_sec>0 ? mono_track_update_sec : track_update_sec; }
  int featureLimit(int i) const { return i == 2 && mono_features >= 0 ? mono_features : features; }
  int landmarkLimit(int i) const { return i == 2 && mono_landmarks >= 0 ? mono_landmarks : landmarks_per_camera; }
  bool jump = true;
  // Healthy IMU as kinematic input; clipped groups revert to the
  // extended-state measurement model. Default false preserves P2 behavior.
  bool hybrid_imu = false;
  double gyro_sigma = .008, accel_sigma = .12; // per-sample std, not density
  double init_duration = .15;
  // Opt-in P2 mode: retire/consume tracks once instead of refitting provisional
  // active tracks against the persistent prior at every image.
  bool persistent_vision = false;
  bool visual_innovation_gate = false;
  // P2.2: preserve the translation/world-yaw gauge in visual relinearization
  // and covariance reset; conservative partial update of gyro bias.
  bool gauge_consistency = false;
  bool gauge_projection = true;
  // P25: transport one initialized unobservable basis through actual state
  // transformations instead of forcing the covariance to a new gauge.
  bool transported_gauge = false;
  // P25-R: constrain both MSCKF passes in the current batch prior only.
  bool batch_gauge = false;
  bool fixed_linearization = false; // one MSCKF update about the batch prior
  bool gauge_reset = true;
  // P24-D: landmark H has an exact gauge nullspace (measured |H*N| ~1e-11).
  // Keep the historical true default for P2.2/P2.3 synthetic compatibility;
  // the P2.3 real configuration explicitly disables this covariance-only reset
  // (it corrupted yaw on the real bag), while MSCKF reset stays enabled.
  bool gauge_reset_landmarks = true;
  bool gauge_reset_msckf = true;
  double visual_gyro_bias_gain = 1.;
  // P2.3: opt-in stereo relative-rotation verification,
  // stationary angular-rate updates, and corroboration of visual bias gains.
  bool rotation_tracking = false, gyro_bias_guard = false;
  // P24-D: optional offline event ledger and controlled zero-rate ablation.
  bool diagnostic_ledger = false;
  size_t diagnostic_capacity = 8192;
  bool diagnostic_record_imu = true;
  bool zero_angular_rate_update = true;
  double gyro_bias_guard_band = .0005; // rad/s: tolerated unsupported change
  double gyro_bias_static_sigma = .02; // rad/s: physical residual angular motion

  double track_update_sec = .12;
  int max_factor_tracks = 80;
  std::array<bool, 3> camera_enabled{true, true, true};
  bool tof_enabled = true;
  bool p27_capture = false; // replay-only pre-fusion pixel snapshot
  bool stereo_enabled() const { return camera_enabled[0] && camera_enabled[1]; }
};
struct State : Pose {
  V v = V::Zero(), a = V::Zero(), w = V::Zero(), bg = V::Zero(), ba = V::Zero();
};
struct Sample {
  double t;
  int camera;
  cv::Point2f pixel;
};
struct Track : std::vector<Sample> {
  using std::vector<Sample>::vector;
  uint64_t id = 0;
  // Last image pixels may remain for KLT/PnP only, NOT another EKF factor.
  bool reference_only = false;
  double next_promotion = -1.;
  void consumeSegment() {
    const double last = back().t;
    erase(begin(), std::find_if(begin(), end(),
                               [last](const Sample &u){ return u.t == last; }));
    reference_only = true;
    next_promotion = -1.;
  }
  void appendFresh(const Sample &sample) {
    if (reference_only) { clear(); reference_only = false; }
    push_back(sample);
  }
};
struct RotationEvidence {
  double from = -1., to = -1., flow = -1., reprojection = -1., translation = -1.;
  int matches = 0, candidates = 0, inliers = 0, rejected = 0, temporal_pruned = 0;
  bool valid = false;
  R delta = R::Identity(); // relative body rotation R_from^T R_to
};
struct TrackTiming {
  double temporal_ms=0., detect_ms=0., stereo_ms=0., pnp_ms=0.;
  unsigned reverse_skipped=0, consensus_pruned=0;
  double consensus_ms=0.;
};
struct Frontend {
  cv::Mat last;
  std::vector<cv::Mat> last_pyramid;
  std::vector<Track> tracks;
  double stamp = -1;
  uint64_t next_id = 0;
  RotationEvidence rotation;
  TrackTiming timing;
  void track(double, int, const std::vector<cv::Mat> &,
             const std::vector<cv::Mat> &, int, std::vector<Track> &,
             const Camera *camera = nullptr, const Camera *right = nullptr,
             const R *prediction = nullptr, int lk_threads = 1, double refill_ratio = 1., bool prune_reverse = false, bool temporal_gate = false, bool consensus_gate = false);
};
struct Clone : Pose {
  double t;
  // Immutable pose when this camera-time state was augmented.
  Pose first;
  bool first_valid = false;
};
struct Landmark {
  uint64_t id;
  V p;
  int camera;
};
struct Estimate {
  State x;
  // Groups driven by the most recent healthy sample (7=gyro, 56=accel).
  int input_mask = 0;
  double input_age = 0.;
  D jump;
  int firstPose() const { return 24 + jump.size(); }
  void propose();
  void resolve(bool keep);
  // [body(21), plane normal tangent + offset(3), camera-time body poses(6
  // each)]
  M P;
  V n = V::UnitZ();
  double d = 0;
  std::deque<Clone> poses;
  std::vector<Landmark> landmarks;
  int firstLandmark() const { return firstPose() + 6 * int(poses.size()); }
  int landmarkIndex(uint64_t id) const;
  void augmentLandmark(const Landmark &, const M &A, const R &noise);
  void eraseLandmark(size_t);
  void eraseBlock(int, int);
  Estimate();
  void propagate(double dt, const Config &);
  bool gauge_consistency = false;
  bool gauge_projection = true;
  bool gauge_reset = true;
  M gaugeBasis(const V &origin) const;
  bool transported_gauge = false;
  M gauge_reference;  // n x 4, in the SAME coordinates as P
  void ensureGauge();
  M activeGaugeBasis() const;
  void constrainGauge(M &H) const;
  void correct(const D &, bool reset_covariance = true,
               bool apply_gauge_reset = true);
  void limitGyroBiasDelta(D &delta, const V &gain) const;
  void limitGyroBiasDelta(D &delta, double gain) const { limitGyroBiasDelta(delta,V::Constant(gain)); }
  // KT is the unconstrained optimal gain transpose on entry. For visual
  // updates only, return a partial gain and add the exact Joseph excess
  // covariance on top of the optimal posterior (if posterior != nullptr).
  void limitGyroBiasGain(M &KT, const M &S, const V &gain, M *posterior) const;
  void limitGyroBiasGain(M &KT, const M &S, double gain, M *posterior) const {
    limitGyroBiasGain(KT,S,V::Constant(gain),posterior);
  }
  void update(const M &, const D &, double sigma, double gyro_bias_gain = 1.,
              bool apply_gauge_reset = true);
  void update(const M &, const D &, double sigma, const V &gyro_bias_gain,
              bool apply_gauge_reset = true);
  bool zeroAngularRate(double sigma, double *nis = nullptr);
  int updateImu(const V &gyro, const V &accel, const Config &,
                double *nis = nullptr);
  void clone(double);
  void pop();
  void erasePose(size_t);
};
// Bounded raw-IMU history and independent stereo rotation evidence. PnP
// never enters the EKF as an additional pose measurement (same pixels).
struct GyroReading { double t; V g, a; };
struct BiasEvidence { double t; V candidate; };
struct GyroGuard {
  std::deque<GyroReading> samples;
  std::deque<BiasEvidence> evidence;
  std::deque<RotationEvidence> quiet_rotations;
  V anchor = V::Zero(), candidate = V::Zero(), uncertainty = V::Constant(1.);
  bool calibrated = false, confirmed = false;
  double still_since = -1., still_last = -1., last_update = -1.;
  int static_updates = 0;
  void push(double, const V &, const V &, const Config &);
  bool integrate(double from, double to, const V &bias, R &delta, R &J) const;
  bool stationary(double, double duration, V &mean, V &acc_mean) const;
  void observe(const RotationEvidence &, const Config &);
  bool staticReady(double t) const;
  V gain(const V &bias, const V &delta, const Config &) const;
};
struct Stats {
  int clips = 0, events = 0, planes = 0, stereo = 0, mono = 0, right = 0,
      confirmed = 0, rejected = 0, uncertain = 0, used_axes = 0;
  double score = 0;
  // Latest frame diagnostics; do not affect fusion or covariance.
  int init_samples = 0, init_resets = 0, tof_valid = 0, tof_inliers = 0;
  int visual_tracks = 0, visual_stereo = 0, visual_candidates = 0;
  uint64_t landmark_batches = 0, landmark_batch_rows = 0, stereo_temporal_pruned = 0;
  std::array<uint64_t,3> track_segments{}, flow_consensus_pruned{};
  uint64_t robust_tracks=0, mono_parallax_rejected=0, paired_landmarks=0, paired_rejected=0;
  uint64_t two_view_factors=0, reference_factors=0, reference_fallbacks=0;
  uint64_t innovation_rejected = 0, geometry_rejected = 0,
           correction_rejected = 0;
  V visual_dtheta = V::Zero(), visual_delta_bg = V::Zero(),
    visual_delta_ba = V::Zero();
  double tracking_ms = 0, map_ms = 0, factor_ms = 0, pyramid_ms = 0;
  // Latest per-camera values survive asynchronous batches from other cameras.
  std::array<double,3> camera_track_ms{}, camera_fused_time{-100,-100,-100};
  std::array<TrackTiming,3> camera_timing{};
  std::array<int,3> last_features{};
  std::array<uint64_t,3> camera_frames{}, camera_fused_tracks{}, camera_fused_batches{};
  RotationEvidence rotation;
  V rotation_gyro_error = V::Zero(), bias_anchor = V::Zero(),
    bias_candidate = V::Zero(), bias_uncertainty = V::Zero();
  bool bias_confirmed = false, angular_static = false;
  int bias_evidence = 0, zero_rate_updates = 0;

  double visual_dp = 0, visual_dv = 0, visual_dr = 0;
  std::array<int, 3> features = {0, 0, 0};
  // Current-time accepted tracks, grouped by the reference camera.
  std::array<int, 3> visual_by_camera = {0, 0, 0};
  std::array<bool, 3> blank = {false, false, false};
  int visual_plane = 0, visual_map = 0, map_added = 0, map_rejected = 0;
  int map_count = 0, retained_anchors = 0;
  std::array<int, 3> maps_by_camera{};
  double plane_metric = -100, plane_since = -100;
  std::string tof_result = "waiting", visual_result = "waiting";
  std::array<double, 3> camera_time = {-100, -100, -100};
  int mask = 0, scale_source = 0; // 0=none, 1=stereo, 2=plane+vision
  double visual = -100, metric = -100, tof = -100, imu = -100, event = -100;
};
struct HealthReport { const char *state; const char *reason; };
struct Estimator {
  explicit Estimator(Config config = {});
  Config cfg;
  std::array<Camera, 4> cam;
  Estimate prior, output;
  Stats stats;
  double t = -1;
  bool ready = false, scale = false;
  void imu(double, const V &, const V &);
  // Single frame-level trust decision for each visual update; covariance
  // uses exactly the same partial gain as the nominal correction.
  V visualBiasGain(const Estimate &,const D &) const;
  bool visualUpdate(Estimate &,const M &,const D &,double,
                    double *nis = nullptr);
  GyroGuard gyro_guard;
  DiagnosticLedger diagnostics;
  void setDiagnosticContext(int64_t stamp_ns, uint32_t reset_id);
  void recordDiagnostic(EventKind, const State &, const Estimate &,
                        double dt = 0., double nis = std::numeric_limits<double>::quiet_NaN(),
                        double innovation = std::numeric_limits<double>::quiet_NaN(),
                        uint32_t h_rows = 0,
                        uint32_t flags = kDiagnosticFlagAccepted,
                        double gauge_residual =
                            std::numeric_limits<double>::quiet_NaN(),
                        double gauge_post = std::numeric_limits<double>::quiet_NaN());

  void range(double, const cv::Mat &);
  // Optional debug output is computed only for requested cameras, on the
  // estimator worker. mask bits 0..2 request single eyes, bit 3 stereo montage.
  struct FrontendDebug {
    std::array<cv::Mat,3> eyes;
    cv::Mat stereo;
  };
  void images(double, const std::array<cv::Mat, 3> &, unsigned debug_mask = 0,
              const std::array<std::vector<cv::Mat>,3> *prepared = nullptr);
  struct RawPixel { uint64_t id; int camera; cv::Point2f pixel; };
  std::vector<RawPixel> p27_pixels; // current-time pixels only, before EKF gating
  FrontendDebug debug_images; // bounded to latest requested frame; no fusion input
  HealthReport healthReport() const;
  std::string health() const { return healthReport().state; }

private:
  friend struct P25TestAccess;
  std::array<Frontend, 3> front;
  VisualEvidence visual_evidence;
  void acceptVisualEvidence(uint64_t id, double stamp) {
    if (cfg.rolling_visual_evidence) visual_evidence.admit(id,stamp,t);
  }
  V ga = V::Zero(), gw = V::Zero();
  int init = 0, bad_planes = 0, plane_init_frames = 0;
  double last_plane_init = -100;
  bool plane = false;
  double start = -1, last_init = -1;
  int64_t diag_stamp_ns = 0;
  uint32_t diag_reset_id = 0;
  uint64_t diag_frame_seq = 0;
  void advance(double, bool before_imu = false);
  void decide();
  void fuse(Estimate &, const std::vector<Track> &, bool);
  bool promote(const Track &);
  bool observeLandmark(const Track &);
  std::vector<bool> observeLandmarksBatch(const std::vector<Track> &);
  void pruneLandmarks();
};
R skew(const V &);
R expSO3(const V &);
R jr(const V &);
// Project only measured columns onto the complement of the supplied gauge.
void projectGauge(M &H, const M &N);
} // namespace raviro
