#include "p27_stationary.hpp"
#include <Eigen/Eigenvalues>
#include <iostream>
#include <stdexcept>
using namespace raviro;
using namespace raviro::p27;
namespace {
void require(bool b,const char* msg){if(!b)throw std::runtime_error(msg);}
std::array<Camera,3> cameras(){
  std::array<Camera,3> c;for(auto& a:c){a.fx=a.fy=400;a.cx=320;a.cy=240;}
  c[1].p.x()=.12;return c;
}
std::vector<Pixel> image(const std::array<Camera,3>& c,double shift=0){
  std::vector<Pixel> p;State x;
  for(int i=0;i<36;++i){
    const V point(.35*(i%6-2.5),.3*(i/6-2.5),2.5+.1*(i%4));
    for(int k=0;k<2;++k){Eigen::Vector2d u;require(project(x,c[k],point,u),"projection");
      p.push_back({uint64_t(i+1),k,u.x()+shift,u.y()});}
  }
  return p;
}
void gate(){
  Noise n;auto c=cameras();StationaryDetector d(n,c);
  int accepted=0;double t=0;
  auto phase=[&](int frames,unsigned mask,double speed,V g,V a){
    int count=0;for(int k=0;k<frames;++k){
      for(int m=0;m<6;++m){t+=.005;d.imu(t,g,a);}
      auto p=image(c,speed*k*.03+.15*std::sin(k));if(mask==1)p.resize(0);
      count+=d.observe(t,mask,p);
    }return count;
  };
  const V g(.002,-.002,.005),a(0,0,9.81);
  accepted=phase(70,3,0,g,a);require(accepted>40,"stationary evidence not detected");
  require(phase(50,3,40,g,a)<=2,"constant-speed image motion accepted");
  require(phase(50,3,0,V(0,0,.15),a)==0,"rotation accepted");
  require(phase(50,3,0,g,V(0,0,12))==0,"acceleration accepted");
  require(phase(50,1,0,g,a)==0,"one eye accepted");
  require(phase(50,4,0,g,a)==0,"down-only accepted");
  require(phase(70,3,0,g,a)>40,"no rearm after dropout");
  t+=.5;d.imu(t,g,a);require(!d.observe(t,3,image(c)),"timestamp gap accepted");
  require(phase(70,3,0,g,a)>40,"no rearm after gap");
  auto invalid=image(c);
  for(auto& p:invalid)if(p.camera==1)p.u+=100.; // behind-camera disparity
  for(int k=0;k<20;++k){
    for(int m=0;m<6;++m){t+=.005;d.imu(t,g,a);}
    require(!d.observe(t,3,invalid),"negative depth accepted");
  }
  d.imu(t+.005,g,V(0,0,200));require(!d.observe(t+.005,3,image(c)),"saturation accepted");
  std::cout<<"stationary gate: "<<accepted<<" accepted static frames, motion/rotation/one-eye/gap/rail rejection PASS\n";
}
void math(){
  State a,b;a.rot=expSO3(V(.4,.2,-.3));b.rot=a.rot*expSO3(V(.01,-.02,.03));
  R A,B;V r=restRotation(a,b,&A,&B);double err=0;
  for(int i=0;i<6;++i){
    Vec15 d=Vec15::Zero();d[i%3]=1e-6;
    State ap=a,am=a,bp=b,bm=b;
    if(i<3){retract(ap,d);retract(am,-d);}else{retract(bp,d);retract(bm,-d);}
    V num=(restRotation(ap,bp)-restRotation(am,bm))/(2e-6);
    err=std::max(err,(num-(i<3?A:B).col(i%3)).norm());
  }
  require(err<1e-8,"stationary rotation Jacobian");
  R yaw=expSO3(V(0,0,1.2));a.rot=yaw*a.rot;b.rot=yaw*b.rot;a.p+=V(9,8,7);b.p+=V(9,8,7);
  require((restRotation(a,b)-r).norm()<1e-12,"global gauge broken");
  std::cout<<"stationary rotation Jacobian error="<<err<<'\n';
}
void window(){
  Noise n;Options opt;opt.window=8;auto c=cameras();
  Window w(n,opt,c),base(n,opt,c);State start;require(w.initialize(0,start)&&base.initialize(0,start),"init");
  const V bg(0,0,.008);double anchor=-1;int factors=0,marg=0;
  for(int k=1;k<=160;++k){
    double t=k*.05;std::vector<Step> s(10,Step{.005,bg,V(0,0,9.81)});
    RestConstraint q;
    if(k%4==0){q.zero_velocity=true;if(anchor>=0)q.rotation_from=anchor;anchor=t;}
    Report r,b;
    require(w.add(t,s,{},r,q)&&base.add(t,s,{},b),"marginalized stationary window");
    require(r.accepted&&r.cost_after<=r.cost_before+1e-7,"LM monotonic");
    if(k%10==0){Eigen::SelfAdjointEigenSolver<M> eig(w.priorH());require(eig.eigenvalues().minCoeff()>-1e-4,"rest prior PSD");}
    require(w.frames().size()<=8,"window bound");factors+=r.still_rotation;marg+=r.marginalized;
  }
  const auto& x=w.frames().back().x;const auto& y=base.frames().back().x;
  const double error=Eigen::AngleAxisd(x.rot).angle(),old=Eigen::AngleAxisd(y.rot).angle();
  require(factors==39&&marg==153&&error<old*.35&&std::abs(x.bg.z()-bg.z())<.002,"rest bias observability");
  // Unknown/retired anchor must fail before changing the state.
  Report r;
  require(!w.add(8.05,std::vector<Step>(10,Step{.005,bg,V(0,0,9.81)}),{},r,{true,0.}),"retired anchor accepted");
  std::cout<<"static bias fixture: rotation prior edges="<<factors<<" marginalizations="<<marg
    <<" angle "<<old<<" -> "<<error<<" rad bg_z="<<x.bg.z()<<'\n';
}
void varyingBias(){
  // Known geometry with nonstationary body and changing bias. The lowered
  // random walk is an ablation, not a guarantee that a true bias can be held.
  const auto c=cameras();Options opt;opt.window=8;
  auto truth=[](double t){State x;
    x.rot=expSO3(V(0,0,.25*std::sin(t)));
    x.p=V(.3*std::sin(t),0,0);x.v=V(.3*std::cos(t),0,0);
    x.a=V(-.3*std::sin(t),0,0);x.w=V(0,0,.25*std::cos(t));
    return x;};
  for(double scale:{1.,.25}){
    Noise n;n.gyro_walk*=scale;Window w(n,opt,c);require(w.initialize(0,truth(0)),"walk init");
    double max_angle=0,max_pos=0;
    for(int k=1;k<=120;++k){
      double t=k*.05;std::vector<Step> s;
      for(int m=0;m<10;++m){
        double ti=(k-1)*.05+(m+.5)*.005;State x=truth(ti);
        s.push_back({.005,x.w+V(0,0,.001+.001*ti),x.rot.transpose()*(x.a+V(0,0,9.81))});
      }
      State gt=truth(t);std::vector<Pixel> p;
      for(int i=0;i<36;++i){
        V point(.35*(i%6-2.5),.3*(i/6-2.5),2.5+.1*(i%4));
        for(int cam=0;cam<2;++cam){Eigen::Vector2d u;require(project(gt,c[cam],point,u),"walk fixture projection");
          p.push_back({uint64_t(i+1),cam,u.x(),u.y()});}
      }
      Report r;require(w.add(t,s,p,r),"varying bias solve");
      auto& x=w.frames().back().x;
      max_angle=std::max(max_angle,Eigen::AngleAxisd(gt.rot.transpose()*x.rot).angle());
      max_pos=std::max(max_pos,(gt.p-x.p).norm());
    }
    require(max_angle<.05&&max_pos<.12,"moving bias finite accuracy");
    std::cout<<"varying bias fixture scale="<<scale<<" max_angle_rad="<<max_angle
      <<" max_pos_m="<<max_pos<<" end_bgz="<<w.frames().back().x.bg.z()<<'\n';
  }
}
}
int main(){try{gate();math();window();varyingBias();return 0;}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
