#include "raviro.hpp"
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace {
void need(bool ok,const char *reason){if(!ok)throw std::runtime_error(reason);}
Config config() {
  Config c;
  c.camera_enabled={true,true,false};c.tof_enabled=false;
  c.hybrid_imu=c.persistent_vision=c.gauge_consistency=c.gauge_projection=c.batch_gauge=true;
  c.gauge_reset_landmarks=c.gauge_reset_msckf=false;
  c.visual_innovation_gate=true;c.features=60;
  return c;
}
void healthReasons() {
  Estimator e(config());
  need(e.health()=="INITIALIZING","initializing");
  e.ready=e.scale=true;e.t=10.;
  e.stats.camera_time={10.,10.,0.};
  e.stats.visual=e.stats.metric=e.stats.imu=10.;e.stats.mask=63;
  need(e.health()=="TRACKING","healthy");
  e.output.P.block<3,3>(3,3)=R::Identity()*.34;
  need(e.health()=="LOST"&&std::string(e.healthReport().reason)=="position_covariance_limit",
       "fresh pixels do not hide over-limit global position uncertainty");
  e.output.P.block<3,3>(3,3)=R::Identity()*.1;
  e.stats.visual=8.;
  need(e.health()=="LOST"&&std::string(e.healthReport().reason)=="visual_stale","true occlusion LOST");
  e.stats.visual=e.stats.metric=10.;
  need(e.health()=="TRACKING","fresh valid geometry recovers when covariance is healthy");
  Config c=config();c.transported_gauge=true;
  bool rejected=false;
  try {Estimator invalid(c);}catch(const std::invalid_argument &){rejected=true;}
  need(rejected,"ambiguous transported/batch config rejected");
  std::cout<<"P25R health reason and unchanged safety limit passed\n";
}
// A structural counterexample (not a replay of the failed bag): an additive
// velocity correction changes the *physical* yaw tangent z×v, but the
// P25-A transported error basis keeps the old velocity rows. Later F maps
// that discrepancy into position. H*N=0 alone cannot catch this.
void transportCounterexample() {
  Config c=config();c.batch_gauge=false;c.transported_gauge=true;
  Estimate e;e.transported_gauge=true;e.input_mask=63;e.ensureGauge();
  D dx=D::Zero(e.P.rows());dx.segment<3>(6)=V(.5,0,0);
  e.correct(dx);
  double vdiff=(e.gauge_reference.block<3,1>(6,3)-V::UnitZ().cross(e.x.v)).norm();
  need(std::abs(vdiff-.5)<1e-12,"nominal velocity correction changes physical yaw action");
  e.clone(0.);
  for(int i=0;i<200;++i) {
    e.propagate(.005,c);
    e.updateImu(V::Zero(),V(0,0,9.81),c);
  }
  e.clone(1.);
  const int i=e.firstPose();
  const V transported=e.gauge_reference.block<3,1>(i+9,3)-e.gauge_reference.block<3,1>(i+3,3);
  const V physical=V::UnitZ().cross(e.poses.back().p-e.poses.front().p);
  need((transported-physical).norm()>.49,"transport discrepancy propagated into relative position");
  std::cout<<"P25A counterexample: velocity gauge mismatch "<<vdiff
           <<" m/s, relative position mismatch "<<(transported-physical).norm()<<" m\n";
}
void debugImages() {
  Estimator a(config()),b(config());
  for(auto *e:{&a,&b}) {
    for(int i=0;i<2;++i) {
      auto &c=e->cam[i];c.rot=R::Identity();c.p=V(.04*i,0,0);
      c.fx=c.fy=200;c.cx=159.5;c.cy=119.5;
    }
  }
  cv::Mat left(240,320,CV_8U);
  cv::RNG rng(123);rng.fill(left,cv::RNG::UNIFORM,0,255);
  cv::GaussianBlur(left,left,{3,3},.5);
  cv::Mat right=cv::Mat::zeros(left.size(),left.type());
  left(cv::Rect(8,0,312,240)).copyTo(right(cv::Rect(0,0,312,240)));
  auto left_before=left.clone(),right_before=right.clone();
  std::array<cv::Mat,3> frames{left,right,cv::Mat()};
  for(int k=0;k<=300;++k) {
    const double t=k*.005;
    a.imu(t,V::Zero(),V(0,0,9.81));b.imu(t,V::Zero(),V(0,0,9.81));
    if(k%8)continue;
    a.images(t,frames);b.images(t,frames,15);
    if(!b.ready)continue;
    need(a.debug_images.stereo.empty()&&a.debug_images.eyes[0].empty(),"disabled debug has no pixels");
    need(!b.debug_images.eyes[0].empty()&&!b.debug_images.eyes[1].empty()&&
         b.debug_images.eyes[2].empty(),"enabled camera overlays only");
    need(b.debug_images.stereo.size()==cv::Size(640,240)&&b.debug_images.stereo.type()==CV_8UC3,
         "stereo montage is BGR8 and full pair width");
    need((a.output.x.p-b.output.x.p).norm()<1e-12&&(a.output.x.rot-b.output.x.rot).norm()<1e-12&&
         (a.output.P-b.output.P).norm()<1e-12&&a.stats.visual_tracks==b.stats.visual_tracks,
         "debug cannot change state, covariance or accepted features");
    need(a.output.gauge_reference.size()==0&&b.output.gauge_reference.size()==0,"no indefinite gauge transport");
  }
  need(b.scale,"stereo initialized");
  need(cv::norm(left,left_before,cv::NORM_INF)==0.&&cv::norm(right,right_before,cv::NORM_INF)==0.,
       "debug not modifying source images");
  a.imu(1.55,V::Zero(),V(0,0,9.81));b.imu(1.55,V::Zero(),V(0,0,9.81));
  b.images(1.55,frames,8);
  need(!b.debug_images.stereo.empty()&&b.debug_images.eyes[0].empty()&&b.debug_images.eyes[1].empty(),
       "stereo-only subscription stops independent eye outputs");
  b.imu(1.60,V::Zero(),V(0,0,9.81));b.images(1.60,{left,cv::Mat(),cv::Mat()},3);
  need(!b.debug_images.eyes[0].empty()&&b.debug_images.eyes[1].empty()&&b.debug_images.stereo.empty(),
       "missing image never republishes old observation");
  b.imu(1.65,V::Zero(),V(0,0,9.81));b.images(1.65,frames,0);
  need(b.debug_images.eyes[0].empty()&&b.debug_images.stereo.empty(),"release latest debug when disabled");
  std::cout<<"P25R stereo debug size, missing eye, subscriber mask, state equivalence passed\n";
}
}
int main(){
  cv::setNumThreads(1);
  try{healthReasons();transportCounterexample();debugImages();}
  catch(const std::exception &e){std::cerr<<"P25R FAIL: "<<e.what()<<"\n";return 1;}
}
