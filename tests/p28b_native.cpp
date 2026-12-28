// SPDX-License-Identifier: GPL-3.0-or-later
// Real native StateHelper augmentation/update/marginalization regression.
// This is synthetic state math, never an alternative ROS estimator.
#include "p28/tof_fusion.h"
#include "p28/bias_update.h"
#include <Eigen/Eigenvalues>
#include <iostream>
#include <stdexcept>
using namespace raviro::p28;
using ov_msckf::State;
using ov_msckf::StateHelper;
static void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
int main(){
  ov_msckf::StateOptions o;o.num_cameras=0;o.do_fej=true;
  o.do_calib_imu_intrinsics=false;o.do_calib_imu_g_sensitivity=false;o.do_calib_camera_timeoffset=false;
  auto s=std::make_shared<State>(o);
  Eigen::Matrix<double,15,15> P=Eigen::Matrix<double,15,15>::Identity()*.04;
  StateHelper::set_initial_covariance(s,P,{s->_imu});
  Eigen::Vector3d position(0.,0.,1.);
  s->_imu->p()->set_value(position);s->_imu->p()->set_fej(position);
  TofFusionOptions f;f.R_I_T=Eigen::Vector3d(1.,-1.,-1.).asDiagonal();
  check(valid_fusion(f),"valid fusion config");
  TofFusion tof(f);
  TofPlane p;p.distance=.7;p.normal=Eigen::Vector3d::UnitZ();p.inliers=p.valid=64;p.rms=.005;
  const auto before=StateHelper::get_full_covariance(s);
  p.stamp=100.;check(!tof.update(s,p,p.stamp,0.,true),"premature plane init");
  p.stamp=100.12;check(!tof.update(s,p,p.stamp,0.,true),"premature plane init");
  p.stamp=100.24;check(tof.update(s,p,p.stamp,0.,true)&&tof.active(),"native plane augmentation");
  check(std::abs(tof.plane_z()-.3)<1e-10,"plane has proper local height");
  auto Paug=StateHelper::get_full_covariance(s);
  check(Paug.rows()==before.rows()+1,"plane state dimension");
  check((Paug.topLeftCorner(before.rows(),before.cols())-before).norm()<1e-12,"augmentation changed old marginal");
  check(Paug.topRightCorner(before.rows(),1).norm()>.01,"plane cross covariance missing");
  // Simulate independently propagated vertical uncertainty and an erroneous
  // estimate at a later camera epoch with unchanged observed ground range.
  Eigen::Matrix<double,15,15> Q=Eigen::Matrix<double,15,15>::Zero();Q(5,5)=.01;
  StateHelper::EKFPropagation(s,{s->_imu},{s->_imu},Eigen::Matrix<double,15,15>::Identity(),Q);
  position.z()=1.04;s->_imu->p()->set_value(position);
  p.stamp=100.36;check(tof.update(s,p,p.stamp,0.,true)&&tof.stats().updates==1,"native range update");
  check(s->_imu->pos().z()<1.04&&s->_imu->pos().z()>.98,"height correction direction");
  auto Ppost=StateHelper::get_full_covariance(s);
  check(Ppost.allFinite()&&(Ppost-Ppost.transpose()).norm()<1e-8,"covariance symmetry");
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(Ppost);
  check(eig.info()==Eigen::Success&&eig.eigenvalues().minCoeff()>-1e-9,"covariance PSD");
  check(!tof.update(s,p,p.stamp,0.,true)&&tof.stats().updates==1,"duplicate range update");
  const Eigen::VectorXd prior_pose=s->_imu->value();
  for(int i=0;i<3;++i){p.stamp=100.48+i*.12;p.distance=.3;tof.update(s,p,p.stamp,0.,true);}
  check(!tof.active()&&tof.stats().retire==1,"step should retire stale floor");
  check((s->_imu->value()-prior_pose).norm()<1e-10,"rejected surface changed pose");
  check(StateHelper::get_full_covariance(s).rows()==before.rows(),"marginalize plane only");
  p.distance=.7;
  for(int i=0;i<3;++i){p.stamp=101.+.12*i;tof.update(s,p,p.stamp,0.,true);}
  check(tof.active(),"reacquire floor");
  check(tof.expire(s,103.)&&!tof.active(),"dropout retire");
  GyroPrior b;b.mean<<.001,-.002,.0004;
  const Eigen::Vector3d var=Eigen::Vector3d::Constant(1e-6);
  double nis;
  const auto bg_before=s->_imu->bias_g();
  check(apply_startup_gyro_prior(s,b,var,nis),"independent native bias EKF");
  check((s->_imu->bias_g()-b.mean).norm()<(bg_before-b.mean).norm(),"bias correction");
  check(StateHelper::get_marginal_covariance(s,{s->_imu->bg()}).diagonal().minCoeff()>0.,"bias not locked");
  std::cout<<"P28-B native height covariance, step/dropout and bias update passed\n";
}
