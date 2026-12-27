#pragma once
#include "raviro.hpp"
#include <map>
#include <optional>
namespace raviro::p27 {
// Experimental independent offline fixed-lag estimator. No EKF posterior
// measurements, feedback, or control topics.
using Mat15 = Eigen::Matrix<double,15,15>;
using Vec15 = Eigen::Matrix<double,15,1>;
struct Noise {
  double gyro_density=.008*std::sqrt(.005), accel_density=.12*std::sqrt(.005);
  double gyro_walk=.0001, accel_walk=std::sqrt(1e-5);
  double gyro_limit=34.9, accel_limit=156.96, max_gap=.025;
  double pixel_sigma=1.3, mono_sigma=1.3;
};
struct Step { double dt; V gyro, accel; };
struct Preintegrated {
  double dt=0;
  R rot=R::Identity();
  V p=V::Zero(),v=V::Zero(),bg=V::Zero(),ba=V::Zero();
  Eigen::Matrix<double,9,6> J=Eigen::Matrix<double,9,6>::Zero();
  Mat15 cov=Mat15::Zero(), whiten=Mat15::Zero();
  bool integrate(const std::vector<Step>&,const V&,const V&,const Noise&);
  Vec15 residual(const State&,const State&) const;
  Vec15 linearize(const State&,const State&,Eigen::Matrix<double,15,30>&) const;
  State predict(const State&) const;
};
struct Frame { double t; State x; };
struct Pixel { uint64_t id; int camera; double u,v; };
struct Observation { double t; Pixel pixel; };
struct Options { int window=10, iterations=5, front_tracks=70, mono_tracks=35; bool temporal_tracks=false; };
// Conditional motion prior, not a global yaw/position measurement.
struct RestConstraint { bool zero_velocity=false; double rotation_from=-1.; };
V restRotation(const State&,const State&,R* =nullptr,R* =nullptr);
struct Report {
  int tracks=0, mono_tracks=0, stereo_tracks=0, current_tracks=0, steps=0;
  int marginalized=0, consumed=0, repropagated=0;
  bool zupt=false, still_rotation=false;
  double cost_before=0, cost_after=0, solve_ms=0;
  bool accepted=false;
};
Vec15 difference(const State&,const State&);
R inverseRightJacobian(const V&);
void retract(State&,const Vec15&);
bool project(const State&,const Camera&,const V&,Eigen::Vector2d&,
             Eigen::Matrix<double,2,15>* =nullptr,Eigen::Matrix<double,2,3>* =nullptr);
class Window {
public:
  Window(const Noise&,const Options&,const std::array<Camera,3>&);
  bool initialize(double,const State&);
  // Each interval is contiguous, non-overlapping, raw IMU only.
  bool add(double,const std::vector<Step>&,const std::vector<Pixel>&,Report&,const RestConstraint& ={});
  const std::deque<Frame>& frames() const {return frames_;}
  size_t observationCount() const;
  const M& priorH() const {return Hprior_;}
private:
  struct Feature {uint64_t id; V point; std::vector<Observation> obs;};
  Noise noise_;
  Options opt_;
  std::array<Camera,3> cams_;
  std::deque<Frame> frames_;
  std::deque<Preintegrated> imu_;
  std::deque<RestConstraint> rest_;
  std::deque<std::vector<Step>> imu_samples_;
  std::map<uint64_t,std::vector<Observation>> obs_;
  M Hprior_;
  D bprior_;
  std::vector<State> ref_;
  int index(double) const;
  std::vector<Feature> candidates() const;
  struct PointBlock { R A; V b; M C; };
  bool linearize(const std::vector<Feature>&,M&,D&,double&,std::vector<PointBlock>*,
                 bool marginal=false) const;
  bool marginalize(const std::vector<Feature>&,Report&);
};
// Bounded hold-buffer; input time must be ordered. Gap / rail / nonfinite
// fail closed rather than silently integrating a saturated vector.
class IntervalBuffer {
public:
  explicit IntervalBuffer(Noise n):noise_(n){}
  bool start(double,const V&,const V&);
  bool push(double,const V&,const V&);
  bool take(double,std::vector<Step>&);
private:
  Noise noise_;
  double cursor_=-1,last_=-1;
  V g_=V::Zero(),a_=V::Zero();
  std::vector<Step> steps_;
  bool valid_=false;
  bool extend(double);
  bool healthy(const V&,const V&) const;
};
}
