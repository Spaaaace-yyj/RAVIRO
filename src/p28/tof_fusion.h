// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "tof_geometry.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/Vec.h"
#include <Eigen/Cholesky>
#include <memory>

namespace raviro::p28 {
struct TofFusionOptions {
  Eigen::Matrix3d R_I_T=Eigen::Matrix3d::Identity();
  Eigen::Vector3d t_I_T=Eigen::Vector3d::Zero();
  double sigma_m=.045,stamp_sigma_sec=.025,match_sec=.018;
  double max_tilt_deg=12.,max_residual_m=.15,nis_limit=6.635;
  double max_update_hz=10.,forget_sec=.8,confirm_m=.08;
  double max_speed=3.,max_omega=2.;
  int confirm_count=3,reject_count=3;
};
inline bool valid_fusion(const TofFusionOptions& o) {
  if(!o.R_I_T.allFinite()||!o.t_I_T.allFinite()||
     (o.R_I_T.transpose()*o.R_I_T-Eigen::Matrix3d::Identity()).norm()>1e-4||
     std::abs(o.R_I_T.determinant()-1.)>1e-4||o.t_I_T.norm()>1.)return false;
  const double vals[]={o.sigma_m,o.stamp_sigma_sec,o.match_sec,o.max_tilt_deg,o.max_residual_m,
      o.nis_limit,o.max_update_hz,o.forget_sec,o.confirm_m,o.max_speed,o.max_omega};
  for(double x:vals)if(!std::isfinite(x)||x<=0)return false;
  return o.match_sec<=.05&&o.stamp_sigma_sec<=.15&&o.max_tilt_deg<=35.&&
      o.sigma_m>=.015&&o.max_update_hz<=30.&&o.forget_sec>=.3&&o.confirm_count>=2&&
      o.reject_count>=2&&o.confirm_count<=20&&o.reject_count<=20;
}
struct TofFusionStats {
  uint64_t geometry_reject=0,motion_reject=0,innovation_reject=0,rate_skip=0,init=0,updates=0,retire=0;
  double height_m=NAN,residual_m=NAN,nis=NAN,sigma_m=NAN,match_ms=NAN;
};
// One horizontal, unknown local surface height, augmented as a native Vec(1).
// All state correlations are maintained by StateHelper; there is no fixed
// world z prior, no independent height EKF and no direct pose overwrite.
class TofFusion {
 public:
  explicit TofFusion(TofFusionOptions o):o_(o){}
  const TofFusionStats& stats()const{return stats_;}
  bool active()const{return bool(plane_);}
  double plane_z()const{return active()?plane_->value()(0):NAN;}
  double match_sec()const{return o_.match_sec;}
  // Owner calls expire even when range becomes unavailable. The last valid
  // surface is NOT assumed to be the next surface after loss.
  bool expire(const std::shared_ptr<ov_msckf::State>& s,double t) {
    if(plane_&&t-last_good_>o_.forget_sec)return retire(s);
    if(!plane_&&t-last_candidate_>.25)candidate_count_=0;
    return false;
  }
  bool update(const std::shared_ptr<ov_msckf::State>& s,const TofPlane& p,
              double camera_imu_t,double omega,bool motion_safe) {
    using ov_msckf::StateHelper;
    const double dt=std::abs(p.stamp-camera_imu_t);
    stats_.match_ms=dt*1000.;
    if(p.stamp<=last_stamp_||!std::isfinite(p.stamp))return false;
    last_stamp_=p.stamp;
    bool changed=expire(s,camera_imu_t);
    auto imu=s->_imu;
    const auto R=imu->Rot();
    const auto R_fej=s->_options.do_fej?imu->Rot_fej():R;
    const Eigen::Vector3d v=imu->vel();
    if(!motion_safe||!std::isfinite(omega)||!v.allFinite()||v.norm()>o_.max_speed||
       omega>o_.max_omega||dt>o_.match_sec+1e-8) {
      ++stats_.motion_reject;candidate_count_=0;return changed;
    }
    const Eigen::Vector3d normal_G=R.transpose()*o_.R_I_T*p.normal;
    const Eigen::Vector3d sensor_axis_G=R.transpose()*o_.R_I_T*Eigen::Vector3d::UnitZ();
    constexpr double pi=3.141592653589793;
    if(!normal_G.allFinite()||normal_G.z()>-std::cos(o_.max_tilt_deg*pi/180.)||
       sensor_axis_G.z()>-.35||!std::isfinite(p.distance)||p.distance<=0||
       !std::isfinite(p.rms)) {
      ++stats_.geometry_reject;candidate_count_=0;return changed;
    }
    const Eigen::Vector3d q_I=o_.t_I_T+o_.R_I_T*p.closest();
    const double z=world_height(R,imu->pos(),q_I);
    const double height=-(R.transpose()*o_.R_I_T*p.closest()).z();
    if(!std::isfinite(z)||height<=.02) {++stats_.geometry_reject;candidate_count_=0;return changed;}
    const double sigma_t=(std::abs(v.z())+.1+omega*q_I.norm())*(dt+o_.stamp_sigma_sec);
    const double sigma=std::sqrt(o_.sigma_m*o_.sigma_m+p.rms*p.rms+sigma_t*sigma_t);
    if(!std::isfinite(sigma)||sigma>.25){++stats_.motion_reject;candidate_count_=0;return changed;}
    stats_.height_m=height;stats_.sigma_m=sigma;
    Eigen::Matrix<double,1,6> Hr=height_jacobian(R_fej,q_I);
    const Eigen::Matrix<double,1,1> noise=Eigen::Matrix<double,1,1>::Constant(sigma*sigma);
    if(!plane_) {
      // Confirmation measurements are only geometric gates. Only THIS
      // measurement is used to initialize the stochastic plane state.
      if(candidate_count_==0||p.stamp-last_candidate_>.25||
         std::abs(z-candidate_z_)>o_.confirm_m){candidate_z_=z;candidate_count_=1;}
      else ++candidate_count_;
      last_candidate_=p.stamp;
      if(candidate_count_<o_.confirm_count)return changed;
      auto h=std::make_shared<ov_type::Vec>(1);
      Eigen::Matrix<double,1,1> x=Eigen::Matrix<double,1,1>::Constant(z);
      h->set_value(x);h->set_fej(x);
      const Eigen::Matrix<double,1,1> Hl=Eigen::Matrix<double,1,1>::Constant(-1.);
      const Eigen::VectorXd residual=Eigen::VectorXd::Zero(1);
      StateHelper::initialize_invertible(s,h,{imu->pose()},Hr,Hl,noise,residual);
      plane_=h;last_update_=last_good_=camera_imu_t;candidate_count_=0;rejected_=0;
      stats_.residual_m=0.;stats_.nis=0.;++stats_.init;return true;
    }
    // Limit repeated correlated surface samples. A skipped frame is consumed
    // but NOT replayed later as an independent constraint.
    if(camera_imu_t-last_update_<1./o_.max_update_hz){++stats_.rate_skip;return changed;}
    Eigen::Matrix<double,1,7> H;H<<Hr,-1.;
    const std::vector<std::shared_ptr<ov_type::Type>> order{imu->pose(),plane_};
    const Eigen::MatrixXd P=StateHelper::get_marginal_covariance(s,order);
    const double res=plane_->value()(0)-z,S=(H*P*H.transpose())(0,0)+noise(0,0);
    stats_.residual_m=res;stats_.nis=S>0?res*res/S:NAN;
    if(!std::isfinite(res)||!std::isfinite(S)||S<=0||
       std::abs(res)>o_.max_residual_m||stats_.nis>o_.nis_limit){
      ++stats_.innovation_reject;
      if(++rejected_>=o_.reject_count)changed=retire(s)||changed;
      return changed;
    }
    Eigen::VectorXd residual(1);residual(0)=res;
    StateHelper::EKFUpdate(s,order,H,residual,noise);
    ++stats_.updates;rejected_=0;last_update_=last_good_=camera_imu_t;
    return true;
  }
 private:
  bool retire(const std::shared_ptr<ov_msckf::State>& s) {
    if(!plane_)return false;
    ov_msckf::StateHelper::marginalize(s,plane_);plane_.reset();
    ++stats_.retire;candidate_count_=rejected_=0;return true;
  }
  TofFusionOptions o_;TofFusionStats stats_;
  std::shared_ptr<ov_type::Vec> plane_;
  double last_stamp_=-INFINITY,last_good_=-INFINITY,last_update_=-INFINITY,
         last_candidate_=-INFINITY,candidate_z_=0.;
  int candidate_count_=0,rejected_=0;
};
} // namespace raviro::p28
