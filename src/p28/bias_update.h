// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "startup_bias.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include <Eigen/Cholesky>

namespace raviro::p28 {
// Caller guarantees the prior's samples precede the native initialization
// interval. One independent observation of raw gyro bias; no yaw lock,
// no duplicate IMU propagation, no adaptive gain or overwriting covariance.
inline bool apply_startup_gyro_prior(const std::shared_ptr<ov_msckf::State>& state,
    const GyroPrior& prior,const Eigen::Vector3d& variance,double& nis) {
  nis=NAN;
  if(!prior.mean.allFinite()||!variance.allFinite()||(variance.array()<=0.).any()||
     state->_options.do_calib_imu_intrinsics||state->_calib_imu_tg->value().norm()>1e-10)return false;
  const std::vector<std::shared_ptr<ov_type::Type>> order{state->_imu->bg()};
  const Eigen::Matrix3d P=ov_msckf::StateHelper::get_marginal_covariance(state,order);
  const Eigen::Matrix3d R=variance.asDiagonal();
  const Eigen::Vector3d residual=prior.mean-state->_imu->bias_g();
  const Eigen::Matrix3d S=P+R;
  if(!S.allFinite()||!residual.allFinite())return false;
  Eigen::LLT<Eigen::Matrix3d> chol(S);
  if(chol.info()!=Eigen::Success)return false;
  nis=residual.dot(chol.solve(residual));
  if(!std::isfinite(nis)||nis>11.345)return false; // 99% three-dimensional
  ov_msckf::StateHelper::EKFUpdate(state,order,Eigen::Matrix3d::Identity(),residual,R);
  return true;
}
} // namespace raviro::p28
