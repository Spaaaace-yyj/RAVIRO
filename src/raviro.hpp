#pragma once
#include <Eigen/Dense>
#include "diagnostics.hpp"
#include <array>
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
// Raw distorted pixel <-> common rectified pixel for one camera. Used only
// by the optional raw-image tracking frontend ablation; estimator factors
// always consume rectified coordinates.
struct PixelMap {
  cv::Matx33d K = cv::Matx33d::eye();
  cv::Vec4d D = cv::Vec4d(0, 0, 0, 0);
  cv::Matx33d R = cv::Matx33d::eye(); // raw -> rectified rotation
  cv::Matx33d Krect = cv::Matx33d::eye();
  bool valid = false;
  cv::Point2f toRect(cv::Point2f p) const;
  cv::Point2f toRaw(cv::Point2f p) const;
};
struct Config {
  double accel_limit = 156.96, gyro_limit = 34.9, jerk = 10, angular = 3,
         pixel_sigma = .65;
  int features = 70, window = 8, landmarks_per_camera = 8;
  // Minimum separation (px) for newly detected features. The 13 px default
  // preserves P2 behavior; VINS-Fusion uses 30 px. Exposed for controlled
  // frontend-alignment ablations, not as a calibration.
  int min_feature_distance = 13;
  // Optional frontend-equivalence diagnostic: track on the raw images and
  // convert accepted pixels into the existing rectified model frame. Off by
  // default; requires YAML intrinsics and does not change factor semantics.
  bool raw_tracking = false;
  std::array<PixelMap, 3> raw_maps;
  // Optional independent right-camera landmark maps. Normally right tracks
  // are transient stereo donors and all landmarks are left-anchored; mapping
  // both cameras is a diagnostic/ablation for camera-specific yaw bias.
  bool right_maps = false;
  // Optional single joint update for all current landmark observations in a
  // frame instead of one sequential EKF update per camera sample. Off by
  // default; intended to test whether sequential map updates bias yaw/NIS.
  bool batch_landmark_updates = false;
  // Optional guard time after landmark promotion before its map observation
  // factors are applied. Zero preserves the P2.3 default.
  double landmark_min_age = 0.0;
  // Optional covariance inflation for landmark observations while the live
  // map is sparse. Off by default; this is a diagnostic experiment, not a
  // hard observation lock.
  double sparse_observe_sigma_scale = 1.0;
  int sparse_observe_map_threshold = 0;
  // Track every image, but run landmark/MSCKF factors every Nth frame.
  // Intended to match VINS's tracking-all / factor-subsampling split without
  // discarding image history or features. Default 1 preserves P2 behavior.
  int fusion_stride = 1;
  int vision_threads = 1; // independent tracking/factor jobs; 1 = serial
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
  // Optional final MCSKF robust covariance scaling for high-NIS batches.
  // Off by default: P24-F keeps its exact known-yaw/high-NIS semantics.
  bool msckf_final_robust = false;
  double msckf_final_nis_ratio = 1.0;
  // P2.2: preserve the translation/world-yaw gauge in visual relinearization
  // and covariance reset; conservative partial update of gyro bias.
  bool gauge_consistency = false;
  bool gauge_projection = true;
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
};
struct RotationEvidence {
  double from = -1., to = -1., flow = -1., reprojection = -1., translation = -1.;
  int matches = 0, candidates = 0, inliers = 0, rejected = 0;
  bool valid = false;
  R delta = R::Identity(); // relative body rotation R_from^T R_to
};
struct Frontend {
  cv::Mat last;
  std::vector<cv::Mat> last_pyramid;
  std::vector<Track> tracks;
  double stamp = -1;
  uint64_t next_id = 0;
  std::array<PixelMap, 3> raw_maps;
  bool raw_tracking = false;
  RotationEvidence rotation;
  void track(double, int, const std::vector<cv::Mat> &,
             const std::vector<cv::Mat> &, int, std::vector<Track> &,
             const Camera *camera = nullptr, const Camera *right = nullptr,
             const R *prediction = nullptr, int min_feature_distance = 13);
};
struct Clone : Pose {
  double t;
};
struct Landmark {
  uint64_t id;
  V p;
  int camera;
  double t = 0.;  // promotion time for age diagnostics/guards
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
  uint64_t innovation_rejected = 0, geometry_rejected = 0,
           correction_rejected = 0;
  V visual_dtheta = V::Zero(), visual_delta_bg = V::Zero(),
    visual_delta_ba = V::Zero();
  double tracking_ms = 0, map_ms = 0, factor_ms = 0;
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
                        int landmark_camera = -1, double landmark_depth =
                            std::numeric_limits<double>::quiet_NaN(),
                        double landmark_depth_sigma =
                            std::numeric_limits<double>::quiet_NaN(),
                        double landmark_age = 0.,
                        uint32_t landmark_index = 0,
                        uint64_t landmark_track_id = 0);

  void range(double, const cv::Mat &);
  void images(double, const std::array<cv::Mat, 3> &);
  std::string health() const;

private:
  friend struct P24ETestAccess;
  std::array<Frontend, 3> front;
  V ga = V::Zero(), gw = V::Zero();
  int init = 0, bad_planes = 0, plane_init_frames = 0;
  int fusion_frames = 0;
  std::vector<Track> pending_done;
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
  void observeLandmarksBatch(const std::vector<uint64_t> &skip);
  void pruneLandmarks();
};
R skew(const V &);
R expSO3(const V &);
R jr(const V &);
} // namespace raviro
