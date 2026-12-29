// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace raviro::p28 {
// Measurement uncertainty, not clipping detection. Raw means remain untouched.
// Multipliers are variance (not standard deviation) of native white noise.
struct ImpactNoise {
  double gyro=1., accel=1.;
  bool impact=false;
};
inline ImpactNoise impact_noise(const Eigen::Vector3d& w,const Eigen::Vector3d& a,
                                double accel_threshold=30.,double gyro_threshold=8.) {
  const double ratio=std::max(a.norm()/accel_threshold,w.norm()/gyro_threshold);
  if(ratio<1.)return {};
  const double severity=std::min(100.,ratio*ratio);
  return {1000.*severity,10000.*severity,true};
}

// Same global z/gravity convention as native static initialization. Yaw
// is an arbitrary gauge; choose a well-conditioned reference axis.
inline Eigen::Matrix3d stationary_rotation(const Eigen::Vector3d& specific_force) {
  const Eigen::Vector3d z=specific_force.normalized();
  const Eigen::Vector3d ref=std::abs(z.x())<.9?Eigen::Vector3d::UnitX():Eigen::Vector3d::UnitY();
  const Eigen::Vector3d x=(ref-ref.dot(z)*z).normalized();
  Eigen::Matrix3d R;R.col(0)=x;R.col(1)=z.cross(x);R.col(2)=z;
  return R;
}
enum class Health { WARMUP, TRACKING, DEGRADED, LOST };
inline const char* health_name(Health h) {
  switch(h){
    case Health::TRACKING:return "TRACKING";
    case Health::DEGRADED:return "DEGRADED";
    case Health::LOST:return "LOST";
    default:return "WARMUP";
  }
}
// Worker-owned, based on accepted MSCKF/SLAM corrections, not track counts.
// LOST is latched: no discontinuous automatic odom origin reset.
class HealthMonitor {
 public:
  Health observe(double t,size_t accepted,double shock,double gap,double pos_sigma,double vel_sigma,double tilt_sigma) {
    if(mode_==Health::LOST)return mode_;
    if(!std::isfinite(start_))start_=t;
    if(std::isfinite(gap) || !std::isfinite(pos_sigma)||!std::isfinite(vel_sigma)||!std::isfinite(tilt_sigma))
      return mode_=Health::LOST;
    if(shock>shock_){shock_=shock;streak_=0;last_support_=-INFINITY;}
    if(t-last_support_>.40)streak_=0;
    if(t>=shock_+.20 && accepted>=3){
      if(t-last_support_>.40)streak_=0;
      ++streak_;last_support_=t;
    }
    const bool covariance_ok=pos_sigma<2. && vel_sigma<.8 && tilt_sigma<.35;
    const double unsupported=t-std::max({start_,last_support_,shock_});
    if(unsupported>3. || pos_sigma>=5. || vel_sigma>=3. || tilt_sigma>=.8)
      return mode_=Health::LOST;
    if(covariance_ok&&t>=shock_+.20&&streak_>=3&&t-last_support_<=.40)
      return mode_=Health::TRACKING;
    if(mode_==Health::WARMUP && !std::isfinite(shock_) && t-start_<3.)return mode_;
    return mode_=Health::DEGRADED;
  }
  double last_support()const{return last_support_;}
 private:
  Health mode_=Health::WARMUP;
  double start_=-INFINITY,last_support_=-INFINITY,shock_=-INFINITY;
  size_t streak_=0;
};
} // namespace raviro::p28
