#include "raviro.hpp"
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace {
void check(bool ok,const char *message) {if(!ok)throw std::runtime_error(message);}
void psd(const Estimate &e) {
  check(e.P.allFinite()&&(e.P-e.P.transpose()).norm()<1e-8,"finite symmetric covariance");
  Eigen::SelfAdjointEigenSolver<M> ev(e.P);
  check(ev.info()==Eigen::Success&&ev.eigenvalues().minCoeff()>-1e-8,"PSD covariance");
}
V logR(const R &delta) {Eigen::AngleAxisd d(delta);return d.angle()*d.axis();}
void guard_test() {
  Config c;GyroGuard guard;
  for(int i=0;i<=200;++i){
    double t=i*.005;guard.push(t,V(.12+.03*t,-.2+.01*t,.4-.15*t),V(0,0,9.81),c);
  }
  const V b(.002,-.003,.004); R d,J;
  check(guard.integrate(.613,.797,b,d,J),"raw preintegration");
  for(int k=0;k<3;++k) {
    V shifted=b;shifted[k]+=1e-6;R dk,Jk;
    check(guard.integrate(.613,.797,shifted,dk,Jk),"perturbed integration");
    check((logR(d.transpose()*dk)/1e-6-J.col(k)).norm()<1e-6,"SO3 bias Jacobian");
  }
  guard.calibrated=true;guard.anchor=b;
  V g=guard.gain(b,V(.01,.0001,-.002),c);
  check((g-V(.05,1.,.25)).norm()<1e-10,"axis-specific supported interval");
  check(guard.gain(b+V(.01,0,0),V(-.001,0,0),c).x()==1.,"allow correction inward");
  guard.push(1.005,V(0,0,c.gyro_limit),V(0,0,9.81),c);
  check(!guard.integrate(.613,.797,b,d,J),"rail clears evidence");
  // Quiet inertial data is insufficient if stereo observes slow rotation.
  GyroGuard still;
  for(int i=0;i<=600;++i) {
    const double t=.005*i;
    still.push(t,V(0,0,.02),V(0,0,9.81),c);
    if(i>0&&i%10==0) {
      RotationEvidence e;e.valid=true;e.matches=e.inliers=50;e.flow=.4;
      e.from=t-.05;e.to=t;e.delta=expSO3(V(0,0,.001));e.translation=0.;e.reprojection=.2;
      still.observe(e,c);
    }
  }
  check(!still.staticReady(3.),"slow physical yaw not stationary");
  check(still.confirmed,"sustained stereo corroboration");
  GyroGuard resting;
  for(int i=0;i<=600;++i) {
    const double t=.005*i;
    resting.push(t,b,V(0,0,9.81),c);
    if(i>0&&i%10==0) {
      RotationEvidence e;e.valid=true;e.matches=e.inliers=50;e.flow=.2;
      e.from=t-.05;e.to=t;e.translation=0.;e.reprojection=.2;
      resting.observe(e,c);
    }
  }
  check(resting.staticReady(3.),"verified stationary");
  check(!resting.staticReady(3.15),"stale camera cannot authorize stationary update");
  c.hybrid_imu=true; Estimate e; e.gauge_consistency=true;
  // Exact axis-specific gain covariance check.
  const M A=M::Random(24,24);e.P=A*A.transpose()+M::Identity(24,24);
  const M H=M::Random(8,24),C=e.P*H.transpose();
  M S=H*C;S.diagonal().array()+=.5;
  const M opt=S.ldlt().solve(C.transpose());M K=opt,P=e.P-C*opt;
  e.input_mask=63; e.limitGyroBiasGain(K,S,g,&P);
  M T=M::Identity(24,24)-K.transpose()*H;
  check((P-T*e.P*T.transpose()-.5*K.transpose()*K).norm()<1e-9,"axis Joseph identity");
  Estimate z;
  for(int i=0;i<400;++i) {
    z.propagate(.005,c);z.updateImu(b,V(0,0,9.81),c);
    if(i%4==0) {
      const Pose before=z.x;
      z.zeroAngularRate(.02);
      check((before.rot-z.x.rot).norm()<1e-12&&(before.p-z.x.p).norm()<1e-12,
            "zero-rate calibration does not revise pose");
    }
  }
  check((z.x.bg-b).norm()<b.norm(),"stationary bias learns");
  psd(z);
  z.updateImu(V(0,0,c.gyro_limit),V(0,0,9.81),c);
  check(!z.zeroAngularRate(.02),"clipped rate excluded");
  std::cout<<"P23 raw rotation Jacobian, slow yaw rejection, bias gate and covariance passed\n";
}
constexpr double pi=3.14159265358979323846;
Pose truth(double t,int loops=2) {
  const double u=std::clamp((t-3.)/10.,0.,double(loops));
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
struct Result { double yaw=0., max_yaw=0., closure=0., rmse=0., ms=0., vision_p95=0., imu_ms=0., max_pos_cov=0.; int lost=0,fused=0,n=0, pnp=0, statics=0; };
Result replay(bool p23,int p25_mode=0,bool long_run=false) {
  Config c;
  c.hybrid_imu=true;c.persistent_vision=true;c.visual_innovation_gate=true;
  c.camera_enabled[2]=false;c.tof_enabled=false;c.features=90;c.window=10;
  c.landmarks_per_camera=18;c.gauge_consistency=true;c.visual_gyro_bias_gain=1.;
  c.rotation_tracking=c.gyro_bias_guard=p23;c.init_duration=p23?1.:.15;
  c.gyro_bias_static_sigma=.1;
  if (p25_mode) {
    c.gauge_reset_landmarks=false;
    c.transported_gauge=p25_mode==2 || p25_mode==3;
    c.batch_gauge=p25_mode==4;
    c.gauge_reset_msckf=!c.transported_gauge && !c.batch_gauge;
    c.fixed_linearization=p25_mode==3;
  }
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
  double max_pos_cov=0.,max_gauge_velocity_error=0.,first_lost=-1.;
  const int loops=long_run?7:2;
  for(int i=0;i<=(long_run?16000:5200);++i) {
    const double t=.005*i,eps=1e-4;
    const Pose p=truth(t,loops),a=truth(t-eps,loops),b=truth(t+eps,loops);
    Eigen::AngleAxisd d(a.rot.transpose()*b.rot);
    V w=d.axis()*d.angle()/(2*eps)+V(.002,-.001,.003+.0015*std::clamp((t-3.)/20.,0.,1.));
    V f=p.rot.transpose()*((b.p-2*p.p+a.p)/(eps*eps)+9.81*V::UnitZ())+V(.015,-.02,.01);
    for(int j=0;j<3;++j) { w[j]+=rng.gaussian(.002);f[j]+=rng.gaussian(.03); }
    auto phase=std::chrono::steady_clock::now();
    e.imu(t,w,f);
    res.imu_ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-phase).count();
    if(long_run ? i%12!=0 : i%8!=0) continue;
    // Deterministic irregular skipped frames and short all-eye occlusions.
    if(long_run && (i/12)%17==8)continue;
    std::array<cv::Mat,3> frames{room.image(p,e.cam[0]),room.image(p,e.cam[1]),cv::Mat()};
    if((t>12.5 && t<12.7) || (long_run && ((t>34.5 && t<34.85) || (t>52. && t<52.4))))
      for(auto &im:frames)im=cv::Mat::zeros(im.size(),im.type());
    phase=std::chrono::steady_clock::now();
    e.images(t,frames);
    res.pnp+=e.stats.rotation.valid;res.statics=e.stats.zero_rate_updates;
    vision_ms.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-phase).count());
    const R error=p.rot.transpose()*e.output.x.rot;
    const double yaw=std::atan2(error(1,0),error(0,0))*180/pi;
    if(t<3.) {ref_yaw=yaw;continue;}
    res.yaw=std::remainder(yaw-ref_yaw,360.);
    res.max_yaw=std::max(res.max_yaw,std::abs(res.yaw));
    res.closure=(e.output.x.p-p.p).norm();
    square+=res.closure*res.closure;
    ++res.n;res.lost+=e.health()=="LOST";res.fused+=e.stats.visual_tracks>=5;
    max_pos_cov=std::max(max_pos_cov,e.output.P.block<3,3>(3,3).trace());
    if(e.health()=="LOST" && first_lost<0.)first_lost=t;
    if(e.output.transported_gauge && e.output.gauge_reference.rows()==e.output.P.rows())
      max_gauge_velocity_error=std::max(max_gauge_velocity_error,
        (e.output.gauge_reference.block<3,1>(6,3)-V::UnitZ().cross(e.output.x.v)).norm());
  }
  res.rmse=std::sqrt(square/res.n);
  res.ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  std::sort(vision_ms.begin(),vision_ms.end());
  res.vision_p95=vision_ms[size_t(.95*(vision_ms.size()-1))];
  psd(e.output);
  res.max_pos_cov=max_pos_cov;
  std::cout<<"P23 room p25_mode="<<p25_mode<<" guard="<<p23<<" yaw_deg="<<res.yaw<<" max_yaw="<<res.max_yaw
           <<" closure_m="<<res.closure<<" rmse_m="<<res.rmse<<" lost="<<res.lost
           <<" fused="<<res.fused<<" wall_ms="<<res.ms<<" vision_p95_ms="<<res.vision_p95
           <<" pnp="<<res.pnp<<" zero_rate_updates="<<res.statics<<" imu_total_ms="<<res.imu_ms
           <<" max_pos_cov="<<max_pos_cov<<" first_lost="<<first_lost
           <<" max_gauge_vel_mismatch="<<max_gauge_velocity_error<<std::endl;
  if(!long_run)check(e.scale&&res.fused>200&&res.lost==0&&res.rmse<.5&&res.max_yaw<12.,
        "forward-room tracking and bounded yaw");
  if(p23&&!p25_mode)check(res.pnp>100&&res.statics>0&&res.max_yaw<3.,"exercise rotation geometry and stationary update with bounded yaw");
  return res;
}
}
int main(int argc,char **argv) {
  cv::setNumThreads(1);
  if(argc==3 && std::string(argv[1])=="--p25r-long") {
    const int mode=std::stoi(argv[2]);check(mode==1||mode==2||mode==4,"mode 1,2,4");
    const auto result=replay(true,mode,true);
    // The failed version and baseline are measured, not forced to pass.
    if(mode==4)check(result.lost==0&&result.n>1000&&result.fused>600&&result.rmse<1.5&&
                     result.max_yaw<15.&&result.max_pos_cov<.1,
                     "long-run local gauge tracking/accuracy");
  } else if (argc==2 && std::string(argv[1])=="--p25r") {
    replay(true,4);
  } else if (argc==2 && std::string(argv[1])=="--p25") {
    replay(true,1);replay(true,2);replay(true,3);
  } else {guard_test();replay(false);replay(true);}
}
