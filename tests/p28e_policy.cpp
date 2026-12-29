// SPDX-License-Identifier: GPL-3.0-or-later
#include "p28/robust_policy.h"
#include "p28/startup_bias.h"
#include <iostream>
#include <stdexcept>
using namespace raviro::p28;
static void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
static StereoPixels pix(double shift,bool shared=true){
  StereoPixels p;
  for(size_t c=0;c<2;++c)for(size_t i=0;i<20;++i)
    p[c].emplace(i+(!shared&&c?100:0),Eigen::Vector2d(15.+25*(i%5)+shift,20.+25*(i/5)));
  return p;
}
int main(){
  Eigen::Vector3d w(.002,-.001,.003),a(.1,.2,9.81);
  check(!impact_noise(w,a).impact&&impact_noise(w,a).gyro==1.,"nominal IMU");
  auto hit=impact_noise(w,Eigen::Vector3d(187,0,9.81));
  check(hit.impact&&hit.accel>100000&&hit.gyro>10000,"impact covariance inflation");
  check(impact_noise(Eigen::Vector3d(25,0,0),a).impact,"high angular rate");
  auto seed=[&](int scenario){
    BiasPriorOptions o;o.window_sec=1.4;o.search_sec=INFINITY;o.require_shared_tracks=true;
    o.camera_gap=.16;o.imu_gap=.03;o.endpoint_gap=.025;
    StartupBias b(o);
    for(int i=0;i<500;++i){
      const double t=100.+.005*i;
      if(scenario==4&&i>=200&&i<=209)continue;
      Eigen::Vector3d sample=a;
      if(scenario==3&&i==210)sample.x()+=100.;
      b.imu(t,w,sample);
      if(i%14==0)b.front(t,pix(scenario==1?.13*(i/14):0.,scenario!=2),9.81);
    }
    return b.prior();
  };
  for(const Eigen::Vector3d& force:std::array<Eigen::Vector3d,3>{a,Eigen::Vector3d(9.81,.001,0),Eigen::Vector3d(0,0,-9.81)}){
    const auto R=stationary_rotation(force);
    check((R.transpose()*R-Eigen::Matrix3d::Identity()).norm()<1e-12&&R.determinant()>.999999,"valid gravity rotation");
    check((R.col(2)-force.normalized()).norm()<1e-12,"gravity sign");
  }
  auto p=seed(0);check(bool(p),"static seed");
  check((p->mean-w).norm()<1e-10&&(p->accel_mean-a).norm()<1e-10,"mean");
  check(p->end-p->start>1.36,"full stationary IMU episode");
  for(int i=1;i<=4;++i)check(!seed(i),"motion/shared tracks/impact/gap rejected");
  HealthMonitor h;
  auto step=[&](double t,size_t n,double shock=-INFINITY,double gap=-INFINITY){
    return h.observe(t,n,shock,gap,.2,.15,.06);
  };
  check(step(10.,0)==Health::WARMUP,"wait for corrections");
  check(step(10.1,3)==Health::WARMUP&&step(10.2,3)==Health::WARMUP,"two updates insufficient");
  check(step(10.3,3)==Health::TRACKING,"qualified");
  check(step(10.4,9,10.45)==Health::DEGRADED,"future shock blocks older camera");
  check(step(10.6,6,10.45)==Health::DEGRADED,"quiet period");
  check(step(10.7,6,10.45)==Health::DEGRADED,"one supported epoch");
  check(step(10.8,6,10.45)==Health::DEGRADED,"two supported epochs");
  check(step(10.9,6,10.45)==Health::TRACKING,"qualified after shock");
  check(step(11.4,0,10.45)==Health::DEGRADED,"no visual update");
  check(step(14.,0,10.45)==Health::LOST&&step(14.1,100,10.45)==Health::LOST,"latched loss");
  HealthMonitor g;check(g.observe(10.,10,-INFINITY,9.99,.2,.1,.1)==Health::LOST,"IMU gap since seed");
  std::cout<<"P28-E stationary evidence, impact uncertainty, health recovery/loss passed\n";
}
