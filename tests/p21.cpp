#include "predictor.hpp"
#include <chrono>
#include <cmath>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
using namespace raviro;
namespace {
void check(bool ok, const char *msg) {
  if (!ok) throw std::runtime_error(msg);
}
void covariance(Estimate &e) {
  check(e.P.allFinite() && (e.P-e.P.transpose()).norm()<1e-8,
        "finite symmetric covariance");
  Eigen::SelfAdjointEigenSolver<M> solver(e.P);
  check(solver.info()==Eigen::Success && solver.eigenvalues().minCoeff()>=-1e-8,
        "positive semidefinite covariance");
}
Config config(bool hybrid) {
  Config c;
  c.hybrid_imu=hybrid;
  c.persistent_vision=true;
  c.visual_innovation_gate=true;
  c.camera_enabled[2]=false;
  c.tof_enabled=false;
  c.features=90;
  c.window=10;
  c.landmarks_per_camera=18;
  return c;
}
void reset_and_replay() {
  auto c=config(true);
  Estimate e;
  e.x.rot=expSO3(V(.1,-.2,.3));
  e.x.bg=V(.01,-.02,.03);
  e.x.ba=V(.1,-.2,.3);
  e.clone(0.);
  e.propagate(.005,c);
  M before=e.P;
  const V g(.2,-.3,.4), a(.5,-.6,9.9);
  M J=M::Identity(before.rows(),before.cols());
  J.middleRows(9,6).setZero();
  J.block<3,3>(9,0)=-e.x.rot*skew(a-e.x.ba);
  J.block<3,3>(9,18)=-e.x.rot;
  J.block<3,3>(12,15)=-R::Identity();
  M expected=J*before*J.transpose();
  expected.diagonal().segment<3>(9).array()+=c.accel_sigma*c.accel_sigma;
  expected.diagonal().segment<3>(12).array()+=c.gyro_sigma*c.gyro_sigma;
  check(e.updateImu(g,a,c)==63 && e.input_mask==63, "healthy groups use input");
  check((e.P-expected).norm()<1e-10, "full stochastic reset incl clone cross-cov");
  check((e.x.w-(g-e.x.bg)).norm()<1e-12 &&
        (e.x.a-(e.x.rot*(a-e.x.ba)-9.81*V::UnitZ())).norm()<1e-12,
        "input rate identities");
  covariance(e);
  // Check the rotating-force midpoint propagation Jacobian by central
  // finite differences, including the state/clone cross-covariance.
  {
    const Estimate base=e;
    Estimate propagated=base;
    propagated.propagate(.005,c);
    M F=M::Identity(base.P.rows(),base.P.cols());
    constexpr double eps=1e-6;
    for(int j=0;j<21;++j) {
      Estimate plus=base, minus=base;
      D perturb=D::Zero(base.P.rows());
      perturb[j]=eps;
      plus.correct(perturb);
      minus.correct(-perturb);
      plus.propagate(.005,c);
      minus.propagate(.005,c);
      Eigen::AngleAxisd d(minus.x.rot.transpose()*plus.x.rot);
      F.block<3,1>(0,j)=d.axis()*d.angle()/(2*eps);
      F.block<3,1>(3,j)=(plus.x.p-minus.x.p)/(2*eps);
      F.block<3,1>(6,j)=(plus.x.v-minus.x.v)/(2*eps);
      F.block<3,1>(9,j)=(plus.x.a-minus.x.a)/(2*eps);
      F.block<3,1>(12,j)=(plus.x.w-minus.x.w)/(2*eps);
      F.block<3,1>(15,j)=(plus.x.bg-minus.x.bg)/(2*eps);
      F.block<3,1>(18,j)=(plus.x.ba-minus.x.ba)/(2*eps);
    }
    M expected=F*base.P*F.transpose();
    expected.diagonal().segment<3>(15).array()+=1e-8*.005;
    expected.diagonal().segment<3>(18).array()+=1e-5*.005;
    check((propagated.P-expected).norm()<1e-7,"midpoint covariance Jacobian");
  }
  // Delayed anchor includes the IMU model state. Compare the exact marginal.
  FastPredictor predictor(c);
  PredictionAnchor anchor;
  anchor.stamp=anchor.visual_stamp=5000000;
  anchor.state=e.x;
  anchor.covariance=e.P.topLeftCorner(21,21);
  anchor.input_mask=e.input_mask;
  anchor.input_age=e.input_age;
  anchor.valid=true;
  for (int i=2;i<=10;++i) {
    V gi=g+V(.01*i,0.,0.);
    e.propagate(.005,c);
    e.updateImu(gi,a,c);
    bool ok=predictor.push({int64_t(i)*5000000,gi,a},
        i==10 ? std::optional<PredictionAnchor>(anchor) : std::nullopt);
    check(ok==(i==10), "hybrid delayed replay");
  }
  check((e.x.p-predictor.estimate.x.p).norm()<1e-10 &&
        (e.x.rot-predictor.estimate.x.rot).norm()<1e-10 &&
        (e.P.topLeftCorner(21,21)-predictor.estimate.P.topLeftCorner(21,21)).norm()<1e-10,
        "hybrid fast predictor matches posterior body");
  // A rail on one accelerometer axis never becomes an input acceleration.
  e.propose();
  e.propagate(.005,c);
  check(e.updateImu(g,V(160.,0.,9.81),c)==55 && e.input_mask==7,
        "only healthy gyro group is input after accel clipping");
  check(e.x.a.norm()<100., "no signed rail impulse");
  covariance(e);
  check(!predictor.push({55000000,g,V(160,0,9.81)}), "clip invalidates fast output");
  for(int i=0;i<10;++i) {
    e.propagate(.005,c);
    e.updateImu(V(0.,0.,40.),a,c);
    check(e.input_mask==56, "gyro clipping uses state fallback");
  }
  covariance(e);
  check(e.updateImu(g,a,c)==63 && e.input_mask==63,"healthy group recovery");
  for(int i=0;i<7;++i) e.propagate(.005,c);
  check(e.input_mask==0,"old input releases process uncertainty");
  covariance(e);
  std::cout<<"hybrid covariance reset, saturation, recovery and replay passed\n";
}
// Analytic two-loop trajectory with genuinely rotating camera and gravity.
// The plane is a synthetic texture at z=3 m, not a real environment.
constexpr double pi=3.141592653589793;
constexpr double omega=2*pi/5.;
Pose truth(double time) {
  double u=std::clamp(time-1.,0.,10.);
  Pose p;
  p.p=V(.35*(1-std::cos(omega*u)), .20*std::pow(std::sin(omega*u),3), 0.);
  p.rot=expSO3(V(.09*std::sin(omega*u)*std::sin(omega*u),
                 .08*(1-std::cos(omega*u)), .32*(1-std::cos(omega*u))));
  return p;
}
cv::Mat render(const cv::Mat &texture, const Pose &p, const Camera &c) {
  R K;
  K<<c.fx,0,c.cx,0,c.fy,c.cy,0,0,1;
  R K0=K;
  K0(0,2)=(texture.cols-1)*.5; K0(1,2)=(texture.rows-1)*.5;
  V center=p.p+p.rot*c.p;
  R H=K*(p.rot*c.rot).transpose()*(R::Identity()-center*V::UnitZ().transpose()/3.)*K0.inverse();
  cv::Mat h(3,3,CV_64F);
  for(int i=0;i<3;++i) for(int j=0;j<3;++j) h.at<double>(i,j)=H(i,j);
  cv::Mat out;
  cv::warpPerspective(texture,out,h,{320,240},cv::INTER_LINEAR,cv::BORDER_CONSTANT,0);
  return out;
}
void trajectory(bool hybrid, bool inject=false) {
  Config c=config(hybrid);
  Estimator e(c);
  for(int i=0;i<2;++i) {
    auto &cam=e.cam[i];
    cam.fx=cam.fy=220; cam.cx=159.5; cam.cy=119.5;
    cam.p.x()=.06*i;
  }
  cv::Mat texture(720,960,CV_8UC1);
  cv::RNG random(42);
  random.fill(texture,cv::RNG::UNIFORM,0,255);
  cv::GaussianBlur(texture,texture,{3,3},.6);
  const V bg(.002,-.001,.003), ba(.015,-.02,.01);
  double sq=0., max_angle=0.;
  int n=0, lost=0, fused=0;
  auto begin=std::chrono::steady_clock::now();
  for(int i=0;i<=2300;++i) {
    const double t=i*.005;
    const Pose p=truth(t);
    constexpr double eps=.0001;
    Pose minus=truth(t-eps), plus=truth(t+eps);
    Eigen::AngleAxisd d(minus.rot.transpose()*plus.rot);
    const V w=d.axis()*d.angle()/(2*eps);
    const V acc=(plus.p-2*p.p+minus.p)/(eps*eps);
    V g=w+bg, a=p.rot.transpose()*(acc+9.81*V::UnitZ())+ba;
    for(int j=0;j<3;++j) {
      g[j]+=random.gaussian(.002);
      a[j]+=random.gaussian(.03);
    }
    if(inject && t>=3.5 && t<3.53) {
      g.z()=c.gyro_limit;
      a.x()=c.accel_limit;
    }
    e.imu(t,g,a);
    if(i%7) continue;
    e.images(t,{render(texture,p,e.cam[0]),render(texture,p,e.cam[1]),cv::Mat()});
    if(t<1.) continue;
    ++n;
    lost+=e.health()=="LOST";
    fused+=e.stats.visual_tracks>=5;
    sq+=(e.output.x.p-p.p).squaredNorm();
    max_angle=std::max(max_angle,Eigen::AngleAxisd(p.rot.transpose()*e.output.x.rot).angle());
  }
  double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  double rmse=std::sqrt(sq/n), closure=e.output.x.p.norm();
  double deg=Eigen::AngleAxisd(e.output.x.rot).angle()*180/pi;
  std::cout<<(hybrid?"hybrid":"P2")<<(inject?" rail injection":"")<<" two-loop RMSE="<<rmse<<" closure="<<closure
           <<" final_angle_deg="<<deg<<" max_angle_deg="<<max_angle*180/pi
           <<" lost="<<lost<<" fused="<<fused<<" wall_ms="<<ms<<std::endl;
  check(e.scale && fused>100 && lost==0 && rmse<.2 && closure<.25 &&
        max_angle<.2,"two-loop stereo tracking and bounded relative attitude");
  covariance(e.output);
  if(inject) check(e.stats.clips>0 && e.stats.events==1 && e.health()=="TRACKING",
                   "injected sensor rail recovered");
}
}
int main() {
  cv::setNumThreads(1);
  reset_and_replay();
  trajectory(false);
  trajectory(true);
  trajectory(true,true);
}
