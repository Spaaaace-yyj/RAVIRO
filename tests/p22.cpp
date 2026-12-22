#include "raviro.hpp"
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace {
void check(bool ok,const char *message) { if(!ok) throw std::runtime_error(message); }
void psd(const Estimate &e) {
  check(e.P.allFinite() && (e.P-e.P.transpose()).norm()<1e-8,"finite symmetric P");
  Eigen::SelfAdjointEigenSolver<M> eigen(e.P);
  check(eigen.info()==Eigen::Success && eigen.eigenvalues().minCoeff()>-1e-8,"PSD P");
}
void gauge_and_gain() {
  Estimate e;
  e.x.rot=expSO3(V(.2,.1,.8)); e.x.p=V(4,3,2);
  e.x.v=V(1,2,3); e.x.a=V(2,-1,.1);
  e.n=V(.1,.2,1).normalized(); e.d=-1.;
  e.clone(0);
  e.x.p+=V(.1,.3,.1); e.x.rot*=expSO3(V(.1,.05,-.3));
  e.clone(.1); e.propose();
  e.jump << .1,.2,.3,.4,.5,.6,.2,.1,.3;
  e.augmentLandmark({1,V(5,2,3),0},M::Zero(3,e.P.rows()),R::Identity());
  const V origin=e.x.p;
  const M N=e.gaugeBasis(origin);
  e.P=N*N.transpose();
  D dx=D::LinSpaced(e.P.rows(),-.08,.09);
  e.gauge_consistency=true;
  e.correct(dx);
  const M expected=e.gaugeBasis(origin)*e.gaugeBasis(origin).transpose();
  check((e.P-expected).norm()<1e-9,"reset transports all four gauge directions");
  psd(e);
  // The rank-one pure-stereo shortcut must equal the full gauge mapping.
  Estimate stereo;
  stereo.x.rot=expSO3(V(.2,.1,.8)); stereo.x.p=V(4,3,2);
  stereo.x.v=V(1,2,3); stereo.x.a=V(2,-1,.1);
  stereo.clone(0.); stereo.x.p+=V(.1,.3,.1); stereo.clone(.1);
  const V anchor=stereo.x.p;
  const M gauge=stereo.gaugeBasis(anchor);
  stereo.P=gauge*gauge.transpose();
  D d2=D::LinSpaced(stereo.P.rows(),-.05,.07);
  d2.segment<3>(21).setZero(); // fixed unused plane
  stereo.gauge_consistency=true;
  stereo.correct(d2);
  const M expected2=stereo.gaugeBasis(anchor)*stereo.gaugeBasis(anchor).transpose();
  check((stereo.P-expected2).norm()<1e-9,"rank-one pure stereo reset");
  psd(stereo);
  // Test gain and posterior against the direct Joseph form for both healthy
  // and clipped groups. Use a dense correlated covariance rather than a
  // diagonal artificial case where gyro bias gain would be zero.
  for(int mask:{0,63}) for(double gain:{0.,.25,1.}) {
    Estimate s; s.input_mask=mask;
    const M A=M::Random(24,24);
    s.P=A*A.transpose()+.1*M::Identity(24,24);
    const M H=M::Random(8,24);
    const M C=s.P*H.transpose();
    M S=H*C; S.diagonal().array()+=.5;
    const M optimal=S.ldlt().solve(C.transpose());
    M K=optimal;
    M post=s.P-C*optimal;
    s.limitGyroBiasGain(K,S,gain,&post);
    const M T=M::Identity(24,24)-K.transpose()*H;
    const M joseph=T*s.P*T.transpose()+.5*K.transpose()*K;
    check((post-joseph).norm()<1e-9,"partial gain Joseph identity");
    D r=D::Random(H.rows()), delta=optimal.transpose()*r;
    s.limitGyroBiasDelta(delta,gain);
    check((delta-K.transpose()*r).norm()<1e-10,"partial residual and gain agree");
    check((K.middleCols(15,3)-gain*optimal.middleCols(15,3)).norm()<1e-12,"gain");
    if(mask==63)
      check((K.middleCols(12,3)+K.middleCols(15,3)-optimal.middleCols(12,3)-optimal.middleCols(15,3)).norm()<1e-12,"healthy gyro rate+bias invariant");
    else
      check((K.middleCols(12,3)-optimal.middleCols(12,3)).norm()<1e-12,"clipped rate gain unmodified");
  }
  // Exercise a mixed healthy/clipped update with the new reset enabled.
  // A rail never supplies a signed impulse or a gyro measurement.
  Config c; c.hybrid_imu=true; c.gauge_consistency=true;
  Estimate impact; impact.gauge_consistency=true;
  impact.clone(0.);
  check(impact.updateImu(V(.1,.2,.3),V(0,0,9.81),c)==63,"impact initial healthy");
  impact.propose();
  impact.propagate(.005,c);
  check(impact.updateImu(V(.1,.2,.3),V(c.accel_limit,0,9.81),c)==55 &&
        impact.input_mask==7,"P2.2 accel clipping fallback");
  impact.propagate(.005,c);
  check(impact.updateImu(V(.1,.2,c.gyro_limit),V(0,0,9.81),c)==59 &&
        impact.input_mask==56,"P2.2 gyro clipping fallback");
  psd(impact);
  impact.resolve(true);
  check(impact.updateImu(V(.1,.2,.3),V(0,0,9.81),c)==63,"P2.2 saturation recovery");
  psd(impact);
  std::cout<<"gauge reset, covariance-consistent partial gyro gain and clipping fallback passed\n";
}
constexpr double pi=3.14159265358979323846;
Pose truth(double t) {
  const double u=std::clamp((t-1.)/10.,0.,2.);
  const double theta=2*pi*u-std::sin(2*pi*u);
  Pose p;
  p.p=V(.9*std::sin(theta),.9*(1-std::cos(theta)),0.);
  p.rot=expSO3(V(0,0,theta))*expSO3(V(.04*std::sin(theta),.05*std::sin(2*theta),0.));
  return p;
}
// Textured, genuinely three-dimensional forward-looking room, including
// corners and the floor. Same sensor inputs and images for every variant.
struct Room {
  cv::Mat atlas;
  Room() {
    atlas=cv::Mat(640,640*6,CV_8UC1);
    cv::RNG rng(77); rng.fill(atlas,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(atlas,atlas,{3,3},.6);
  }
  cv::Mat image(const Pose &p,const Camera &c) const {
    cv::Mat mapx(240,320,CV_32F),mapy(240,320,CV_32F),out;
    const R Rwc=p.rot*c.rot;
    const V o=p.p+p.rot*c.p;
    const V lo(-3,-3,-1.2),hi(4,4,2.);
    for(int y=0;y<240;++y) for(int x=0;x<320;++x) {
      const V r=Rwc*c.ray(x,y);
      double depth=1e20; int axis=0,face=0;
      for(int j=0;j<3;++j) if(std::abs(r[j])>1e-10) {
        const double d=((r[j]>0?hi[j]:lo[j])-o[j])/r[j];
        if(d>0&&d<depth) { depth=d; axis=j; face=2*j+int(r[j]>0); }
      }
      const V q=o+depth*r;
      const int a=(axis+1)%3,b=(axis+2)%3;
      mapx.at<float>(y,x)=face*640+2+635*std::clamp((q[a]-lo[a])/(hi[a]-lo[a]),0.,1.);
      mapy.at<float>(y,x)=2+635*std::clamp((q[b]-lo[b])/(hi[b]-lo[b]),0.,1.);
    }
    cv::remap(atlas,out,mapx,mapy,cv::INTER_LINEAR);
    return out;
  }
};
struct Result { double yaw=0., max_yaw=0., closure=0., rmse=0., ms=0., vision_p95=0., imu_ms=0.; int lost=0,fused=0,n=0; };
Result replay(bool oc,double gain) {
  Config c;
  c.hybrid_imu=true;c.persistent_vision=true;c.visual_innovation_gate=true;
  c.camera_enabled[2]=false;c.tof_enabled=false;c.features=90;c.window=10;
  c.landmarks_per_camera=18;c.gauge_consistency=oc;c.visual_gyro_bias_gain=gain;
  Estimator e(c);
  R camR;camR<<0,0,1,-1,0,0,0,-1,0;
  for(int i=0;i<2;++i) {
    auto &cam=e.cam[i];cam.rot=camR;cam.fx=cam.fy=210;cam.cx=159.5;cam.cy=119.5;
    cam.p=camR*V(.06*i,0,0);
  }
  Room room;cv::RNG rng(123);
  Result res;
  auto begin=std::chrono::steady_clock::now();
  double square=0.,ref_yaw=0.;
  std::vector<double> vision_ms;
  for(int i=0;i<=4400;++i) {
    const double t=.005*i,eps=1e-4;
    const Pose p=truth(t),a=truth(t-eps),b=truth(t+eps);
    Eigen::AngleAxisd d(a.rot.transpose()*b.rot);
    V w=d.axis()*d.angle()/(2*eps)+V(.002,-.001,.003+.0015*std::clamp((t-1.)/20.,0.,1.));
    V f=p.rot.transpose()*((b.p-2*p.p+a.p)/(eps*eps)+9.81*V::UnitZ())+V(.015,-.02,.01);
    for(int j=0;j<3;++j) { w[j]+=rng.gaussian(.002);f[j]+=rng.gaussian(.03); }
    auto phase=std::chrono::steady_clock::now();
    e.imu(t,w,f);
    res.imu_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-phase).count();
    if(i%8) continue;
    std::array<cv::Mat,3> frames{room.image(p,e.cam[0]),room.image(p,e.cam[1]),cv::Mat()};
    phase=std::chrono::steady_clock::now();
    e.images(t,frames);
    vision_ms.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-phase).count());
    const R error=p.rot.transpose()*e.output.x.rot;
    const double yaw=std::atan2(error(1,0),error(0,0))*180/pi;
    if(t<1.) {ref_yaw=yaw;continue;}
    res.yaw=std::remainder(yaw-ref_yaw,360.);
    res.max_yaw=std::max(res.max_yaw,std::abs(res.yaw));
    res.closure=(e.output.x.p-p.p).norm();
    square+=res.closure*res.closure;
    ++res.n;res.lost+=e.health()=="LOST";res.fused+=e.stats.visual_tracks>=5;
  }
  res.rmse=std::sqrt(square/res.n);
  res.ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  std::sort(vision_ms.begin(),vision_ms.end());
  res.vision_p95=vision_ms[size_t(.95*(vision_ms.size()-1))];
  psd(e.output);
  std::cout<<"room OC="<<oc<<" gain="<<gain<<" yaw_deg="<<res.yaw<<" max_yaw="<<res.max_yaw
           <<" closure_m="<<res.closure<<" rmse_m="<<res.rmse<<" lost="<<res.lost
           <<" fused="<<res.fused<<" wall_ms="<<res.ms<<" vision_p95_ms="<<res.vision_p95
           <<" imu_total_ms="<<res.imu_ms<<std::endl;
  check(e.scale&&res.fused>200&&res.lost==0&&res.rmse<.5&&res.max_yaw<12.,
        "forward-room tracking and bounded yaw");
  return res;
}
}
int main() {
  cv::setNumThreads(1);
  gauge_and_gain();
  const Result original=replay(false,1.);
  const Result corrected=replay(true,1.);
  replay(true,.25);
  check(corrected.max_yaw<3.5 && corrected.max_yaw<original.max_yaw,
        "observability correction improves two-loop relative yaw");
}
