// SPDX-License-Identifier: GPL-3.0-or-later
#include "p28/fast_prediction.h"
#include <iostream>
#include <stdexcept>
using namespace raviro::p28;
using namespace ov_msckf;
static void require(bool v,const char* msg){if(!v)throw std::runtime_error(msg);}
int main(){
  StateOptions opt;opt.num_cameras=0;
  NoiseManager noise;
  constexpr double dt=.005,offset=.0033531012258391;
  constexpr double anchor=100.052;
  auto backend=std::make_shared<State>(opt);
  backend->_timestamp=anchor-offset;
  backend->_calib_dt_CAMtoIMU->set_value(Eigen::VectorXd::Constant(1,offset));
  Eigen::Matrix<double,16,1> v=backend->_imu->value();
  v.segment<3>(4)<<.4,-.2,.8;
  v.segment<3>(7)<<.2,.1,.0;
  v.segment<3>(10)<<.001,-.002,.003;
  backend->_imu->set_value(v);
  Eigen::Matrix<double,15,15> P=Eigen::Matrix<double,15,15>::Identity()*.002;
  P(0,9)=P(9,0)=.0001;P(3,6)=P(6,3)=.0002;
  StateHelper::set_initial_covariance(backend,P,{backend->_imu});
  auto snap=FastSnapshot::capture(backend,98.);
  require(std::abs(snap.stamp-anchor)<1e-10,"IMU anchor clock");
  FastPrediction test(opt,noise,9.81,.4,.08);
  Propagator reference(noise,9.81);
  auto feed=[&](double t){
    ov_core::ImuData d;d.timestamp=t;d.am<<.4,-.1,9.81;d.wm<<.02,-.03,.15;
    test.feed(d);reference.feed_imu(d);
  };
  for(int i=0;i<=40;++i)feed(100.+dt*i);
  test.reset(snap);
  Eigen::Matrix<double,13,1> x,y;
  Eigen::Matrix<double,12,12> c,d;
  require(test.predict(100.15,x,c)==FastResult::Ok,"first prediction");
  require(reference.fast_state_propagate(backend,100.15-offset,y,d),"native reference");
  require((x-y).norm()<1e-11&&(c-d).norm()<1e-11,"first timestamp and covariance");
  require(test.predict(100.19,x,c)==FastResult::Ok,"incremental prediction");
  require(reference.fast_state_propagate(backend,100.19,y,d),"native incremental");
  require((x-y).norm()<1e-11&&(c-d).norm()<1e-11,"incremental native equality");
  require(test.predict(100.205,x,c)==FastResult::Unbracketed,"no future extrapolation");
  // Reanchor from corrected backend posterior, without feeding predictions back.
  backend->_timestamp=100.17-offset;v(4)+=.1;backend->_imu->set_value(v);
  snap=FastSnapshot::capture(backend,98.);
  test.reset(snap);reference.invalidate_cache();
  require(test.predict(100.20,x,c)==FastResult::Ok,"reanchor");
  require(reference.fast_state_propagate(backend,100.20-offset,y,d),"native corrected reference");
  require((x-y).norm()<1e-11&&(c-d).norm()<1e-11,"corrected native equality");
  feed(100.35);
  require(test.predict(100.35,x,c)==FastResult::Gap,"IMU gap guard");
  feed(100.355);feed(100.36);
  backend->_timestamp=100.35-offset;
  test.reset(FastSnapshot::capture(backend,98.));
  require(test.predict(100.36,x,c)==FastResult::Ok,"fresh anchor after gap");
  for(int i=1;i<=100;++i)feed(100.36+dt*i);
  require(test.predict(100.86,x,c)==FastResult::Stale,"stale anchor guard");
  std::cout<<"P28-D native fast snapshot equality, calibrated clock, reanchor, gap/stale guards OK\n";
}
