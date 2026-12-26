#include "p27.hpp"
#include "p27_capture.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <iostream>
#include <random>
#include <stdexcept>
using namespace raviro;
using namespace raviro::p27;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
constexpr double pi=3.14159265358979323846,omega=2*pi/6.;
const V bg(.001,-.0015,.006),ba(.035,-.025,.045);
State truth(double t) {
  State x;double u=omega*t;
  x.rot=expSO3(V(0,0,.6*(1-std::cos(u))));
  x.p=V(.4*(1-std::cos(u)),.2*(std::sin(u)-.5*std::sin(2*u)),.12*(1-std::cos(u)));
  x.v=V(.4*omega*std::sin(u),.2*omega*(std::cos(u)-std::cos(2*u)),.12*omega*std::sin(u));
  x.a=V(.4*omega*omega*std::cos(u),.2*omega*omega*(-std::sin(u)+2*std::sin(2*u)),.12*omega*omega*std::cos(u));
  x.w=V(0,0,.6*omega*std::sin(u));return x;
}
Step sample(double t,double dt){auto x=truth(t);return {dt,x.w+bg,x.rot.transpose()*(x.a+9.81*V::UnitZ())+ba};}
std::array<Camera,3> cameras() {
  std::array<Camera,3> c;for(auto& k:c){k.fx=k.fy=300;k.cx=320;k.cy=240;}
  c[1].p.x()=.12;c[2].rot=expSO3(V(pi,0,0));c[2].p=V(.05,.02,-.05);return c;
}
std::vector<Pixel> pixels(double t,const std::array<Camera,3>& c,std::mt19937& gen,bool down) {
  std::normal_distribution<double> e(0,.22);auto x=truth(t);std::vector<Pixel> p;
  for(int i=0;i<36;++i) {
    V world((i%6-2.5)*.47,(i/6-2.5)*.37,3.4+.14*(i%4));
    for(int cam=0;cam<2;++cam){Eigen::Vector2d u;if(project(x,c[cam],world,u))
      p.push_back({uint64_t(3*(i+1)),cam,u.x()+e(gen)+(i==1&&int(t*20)%17==0&&cam==1?6.:0.),u.y()+e(gen)});}
  }
  if(down)for(int i=0;i<25;++i) {
    V world((i%5-2)*.8,(i/5-2)*.65,-2.5);Eigen::Vector2d u;
    if(project(x,c[2],world,u)&&u.x()>3&&u.x()<637&&u.y()>3&&u.y()<477)
      p.push_back({uint64_t(3*(i+101)+2),2,u.x()+e(gen),u.y()+e(gen)});
  }
  return p;
}
void math() {
  Noise n;std::vector<Step> steps;for(int i=0;i<20;++i)steps.push_back(sample(.3+.005*i,.005));
  Preintegrated z;require(z.integrate(steps,bg,ba,n),"preintegration");
  auto x=truth(.3);x.bg=bg;x.ba=ba;State y=z.predict(x);
  require(z.residual(x,y).norm()<1e-7,"prediction residual");
  const R yaw=expSO3(V(0,0,.7));State a=x,b=y;
  a.rot=yaw*x.rot;a.p=yaw*x.p+V(2,1,-3);a.v=yaw*x.v;
  b.rot=yaw*y.rot;b.p=yaw*y.p+V(2,1,-3);b.v=yaw*y.v;
  require((z.residual(a,b)-z.residual(x,y)).norm()<1e-6,"IMU gauge");
  Eigen::SelfAdjointEigenSolver<Mat15> ev(z.cov);
  require(ev.eigenvalues().minCoeff()>0&&z.cov.allFinite(),"IMU covariance SPD");
  double jac_error=0;
  for(int j=0;j<6;++j) {
    V g=bg,ac=ba;if(j<3)g[j]+=1e-6;else ac[j-3]+=1e-6;
    Preintegrated q;require(q.integrate(steps,g,ac,n),"perturbed preintegration");
    Eigen::AngleAxisd aa(z.rot.transpose()*q.rot);
    Eigen::Matrix<double,9,1> diff;diff<<aa.axis()*aa.angle(),q.p-z.p,q.v-z.v;
    jac_error=std::max(jac_error,(diff/1e-6-z.J.col(j)).norm());
  }
  require(jac_error<3e-5,"bias Jacobian");
  State ax=x,by=y;Vec15 perturb=Vec15::LinSpaced(-.008,.009);retract(ax,perturb);retract(by,-perturb);
  Eigen::Matrix<double,15,30> Ji;const Vec15 ri=z.linearize(ax,by,Ji);
  require((ri-z.residual(ax,by)).norm()<1e-8,"IMU linearized residual");
  double imu_jac_error=0;
  for(int j=0;j<30;++j) {
    Vec15 d=Vec15::Zero();d[j%15]=1e-6;State ap=ax,am=ax,bp=by,bm=by;
    if(j<15){retract(ap,d);retract(am,-d);}else{retract(bp,d);retract(bm,-d);}
    Vec15 num=(z.residual(ap,bp)-z.residual(am,bm))/(2e-6);
    imu_jac_error=std::max(imu_jac_error,(num-Ji.col(j)).norm()/std::max(1.,num.norm()));
  }
  require(imu_jac_error<1e-5,"analytic IMU residual Jacobian");

  auto c=cameras();V point(1,.3,4);Eigen::Vector2d u;Eigen::Matrix<double,2,15> J;Eigen::Matrix<double,2,3> P;
  require(project(x,c[1],point,u,&J,&P),"projection");
  double pixel_error=0;
  for(int j=0;j<15;++j){Vec15 d=Vec15::Zero();d[j]=1e-6;State xp=x;retract(xp,d);Eigen::Vector2d v;require(project(xp,c[1],point,v),"perturbed projection");
    pixel_error=std::max(pixel_error,((v-u)/1e-6-J.col(j)).norm());}
  for(int j=0;j<3;++j){V p=point;p[j]+=1e-6;Eigen::Vector2d v;require(project(x,c[1],p,v),"perturbed landmark");
    pixel_error=std::max(pixel_error,((v-u)/1e-6-P.col(j)).norm());}
  require(pixel_error<.001,"pixel Jacobian");
  IntervalBuffer buf(n);require(buf.start(10,bg,V(0,0,9.81)),"start");
  require(buf.push(10.005,bg,V(0,0,9.81)),"push");std::vector<Step> out;
  require(buf.take(10.007,out)&&out.size()==2,"time split");
  require(buf.push(10.010,bg,V(0,0,9.81))&&buf.take(10.012,out)&&out.size()==2,"disjoint split");
  require(!buf.push(10.060,bg,V(0,0,9.81)),"gap not rejected");
  require(buf.start(20,bg,V(0,0,9.81))&&!buf.push(20.005,bg,V(0,0,n.accel_limit)),"clip not rejected");
  std::cout<<"math: bias_J_error="<<jac_error<<" residual_J_relative_error="<<imu_jac_error<<" pixel_J_error="<<pixel_error<<" covariance_min="<<ev.eigenvalues().minCoeff()<<'\n';
}
void trajectory(const char* capture_path) {
  const auto c=cameras();Noise n;Options opt;opt.window=8;opt.iterations=5;Window w(n,opt,c);
  State initial=truth(0.);initial.bg.setZero();initial.ba.setZero();
  require(w.initialize(0.,initial),"init");
  std::mt19937 gen(93);double max_yaw=0,max_pos=0,mean_ms=0,max_ms=0;int consumed=0,mono=0;
  // Optional fixture uses exact same protocol as the ROS replay capture,
  // including clean footer and raw (not optimized) IMU/pixels.
  Capture cap; Config cfg;cfg.tof_enabled=false;Estimator est(cfg);
  est.ready=true;est.output.x=initial;for(int i=0;i<3;++i)est.cam[i]=c[i];
  if(capture_path){cap.open(capture_path,cfg);auto s=sample(.0025,.005);require(cap.imu(0,s.gyro,s.accel,est),"capture init");}
  for(int k=1;k<=120;++k) {
    double t=k*10*.005;std::vector<Step> steps;
    for(int i=0;i<10;++i){double start=((k-1)*10+i)*.005;Step s=sample(start+.0025,.005);steps.push_back(s);
      if(capture_path){auto next=sample(start+.0075,.005);require(cap.imu(((k-1)*10+i+1)*.005,next.gyro,next.accel,est),"capture imu");}}
    auto p=pixels(t,c,gen,!(t>2&&t<3));Report r;
    if(capture_path){est.p27_pixels.clear();for(auto& u:p)est.p27_pixels.push_back({u.id,u.camera,cv::Point2f(u.u,u.v)});
      require(cap.frame(t,7,est),"capture frame");}
    if(!w.add(t,steps,p,r)){std::cerr<<"failure at k="<<k<<" tracks="<<r.tracks<<" costs="<<r.cost_before<<","<<r.cost_after<<'\n';throw std::runtime_error("window solve");}
    require(r.accepted&&r.cost_after<=r.cost_before+1e-7,"LM monotonic");
    require(w.frames().size()<=size_t(opt.window)&&w.observationCount()<=size_t(512*opt.window),"window unbounded");
    if(k%10==0){Eigen::SelfAdjointEigenSolver<M> ev(w.priorH());require(ev.eigenvalues().minCoeff()>-1e-4,"prior PSD");}
    auto x=w.frames().back().x;auto gt=truth(t);Eigen::AngleAxisd angle(gt.rot.transpose()*x.rot);
    max_yaw=std::max(max_yaw,angle.angle()*180/pi);max_pos=std::max(max_pos,(x.p-gt.p).norm());
    consumed+=r.consumed;mono+=r.mono_tracks;mean_ms+=r.solve_ms;max_ms=std::max(max_ms,r.solve_ms);
  }
  cap.finish();
  auto x=w.frames().back().x;Eigen::AngleAxisd angle(x.rot);
  std::cout<<"trajectory: final_pos="<<x.p.norm()<<" final_angle_deg="<<angle.angle()*180/pi
           <<" max_pos="<<max_pos<<" max_angle_deg="<<max_yaw<<" consumed="<<consumed
           <<" mono_instances="<<mono<<" solve_mean_ms="<<mean_ms/120<<" max_ms="<<max_ms
           <<" bg="<<x.bg.transpose()<<" ba="<<x.ba.transpose()<<'\n';
  require(x.p.norm()<.12&&angle.angle()<.03&&consumed>0&&mono>0,"trajectory accuracy / factors");
}
}
int main(int argc,char** argv){try{math();trajectory(argc==2?argv[1]:nullptr);return 0;}catch(const std::exception& e){std::cerr<<"P27 test failed: "<<e.what()<<'\n';return 1;}}
