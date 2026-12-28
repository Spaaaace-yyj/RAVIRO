// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "state/Propagator.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include <cmath>
#include <deque>
#include <limits>

namespace raviro::p28 {
// Value-only handoff; never pass the mutable backend State / Propagator to
// another thread. Native fast propagation works on a private 15D IMU state.
struct FastSnapshot {
  double stamp=0., init_stamp=0.;  // both in IMU clock
  Eigen::Matrix<double,16,1> value;
  Eigen::Matrix<double,15,15> covariance;
  Eigen::Matrix<double,6,1> dw, da;
  Eigen::Matrix<double,9,1> tg;
  Eigen::Vector4d q_acc, q_gyro;
  static FastSnapshot capture(const std::shared_ptr<ov_msckf::State>& st,double init_cam) {
    FastSnapshot s;
    const double offset=st->_calib_dt_CAMtoIMU->value()(0);
    s.stamp=st->_timestamp+offset;s.init_stamp=init_cam+offset;
    s.value=st->_imu->value();
    s.covariance=ov_msckf::StateHelper::get_marginal_covariance(st,{st->_imu});
    s.dw=st->_calib_imu_dw->value();s.da=st->_calib_imu_da->value();
    s.tg=st->_calib_imu_tg->value();
    s.q_acc=st->_calib_imu_ACCtoIMU->value();s.q_gyro=st->_calib_imu_GYROtoIMU->value();
    return s;
  }
};
enum class FastResult { Ok, NotReady, Stale, Gap, Unbracketed };
class FastPrediction {
 public:
  FastPrediction(ov_msckf::StateOptions options,ov_msckf::NoiseManager noises,double gravity,
                 double max_age,double max_gap)
    :prop_(noises,gravity),max_age_(max_age),max_gap_(max_gap) {
    // No clones, cameras or online calibration in the output-only state.
    options.num_cameras=0;options.do_calib_camera_pose=false;
    options.do_calib_camera_intrinsics=false;options.do_calib_camera_timeoffset=false;
    options.do_calib_imu_intrinsics=false;options.do_calib_imu_g_sensitivity=false;
    state_=std::make_shared<ov_msckf::State>(options);
    state_->_calib_dt_CAMtoIMU->set_value(Eigen::VectorXd::Zero(1));
  }
  void feed(const ov_core::ImuData& imu) {
    if(std::isfinite(latest_)&&imu.timestamp-latest_>max_gap_)gap_end_=imu.timestamp;
    latest_=imu.timestamp;
    // Propagator subtracts another 100 ms from this cutoff. Keep the
    // identical cutoff for the explicit bracketing check.
    const double oldest=latest_-max_age_-.5;
    prop_.feed_imu(imu,oldest);
    stamps_.push_back(latest_);
    if(oldest-.1>=0.)
      while(!stamps_.empty()&&stamps_.front()<oldest-.1)stamps_.pop_front();
    // Additional hard memory bound for an abnormal IMU rate / stopped
    // clock. Old history is not a loss of raw samples in the EKF inbox.
    if(stamps_.size()>4096) {
      stamps_.pop_front();
      prop_.clean_old_imu_measurements(stamps_.front());
    }
  }
  void reset(const FastSnapshot& s) {
    state_->_timestamp=s.stamp;
    state_->_imu->set_value(s.value);
    state_->_imu->set_fej(s.value);
    ov_msckf::StateHelper::set_initial_covariance(state_,s.covariance,{state_->_imu});
    state_->_calib_imu_dw->set_value(s.dw);state_->_calib_imu_da->set_value(s.da);
    state_->_calib_imu_tg->set_value(s.tg);
    state_->_calib_imu_ACCtoIMU->set_value(s.q_acc);state_->_calib_imu_GYROtoIMU->set_value(s.q_gyro);
    // Both anchor and target now use IMU time; zero offset also avoids
    // upstream fast_state_propagate adding CAM offset to its first target.
    anchor_=s.stamp;init_=s.init_stamp;prop_.invalidate_cache();
  }
  FastResult predict(double t,Eigen::Matrix<double,13,1>& x,Eigen::Matrix<double,12,12>& c) {
    if(!std::isfinite(anchor_)||t-init_<1.||t<=anchor_)return FastResult::NotReady;
    if(t-anchor_>max_age_)return FastResult::Stale;
    if(gap_end_>anchor_)return FastResult::Gap;
    if(stamps_.empty()||stamps_.front()>anchor_||t>latest_)return FastResult::Unbracketed;
    return prop_.fast_state_propagate(state_,t,x,c)?FastResult::Ok:FastResult::Unbracketed;
  }
  double anchor() const {return anchor_;}
 private:
  std::shared_ptr<ov_msckf::State> state_;
  ov_msckf::Propagator prop_;
  double max_age_,max_gap_;
  double latest_=-INFINITY,gap_end_=-INFINITY,anchor_=-INFINITY,init_=-INFINITY;
  std::deque<double> stamps_;
};
} // namespace raviro::p28
