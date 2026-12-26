#include "p27.hpp"
#include <Eigen/Cholesky>
namespace raviro::p27 {
namespace {
V logR(const R& r) { Eigen::AngleAxisd a(r); return a.axis()*a.angle(); }
const V gravity=9.81*V::UnitZ();
}
R inverseRightJacobian(const V& e) {
  const double a=e.norm();const R E=skew(e);
  const double c=a<1e-4?1./12.+a*a/720.:(1.-.5*a/std::tan(.5*a))/(a*a);
  return R::Identity()+.5*E+c*E*E;
}
Vec15 difference(const State& a,const State& b) {
  Vec15 d;d<<logR(a.rot.transpose()*b.rot),b.p-a.p,b.v-a.v,b.bg-a.bg,b.ba-a.ba;return d;
}
void retract(State& x,const Vec15& d) {
  x.rot=x.rot*expSO3(d.head<3>());x.p+=d.segment<3>(3);x.v+=d.segment<3>(6);
  x.bg+=d.segment<3>(9);x.ba+=d.tail<3>();
}
bool Preintegrated::integrate(const std::vector<Step>& steps,const V& g0,const V& a0,const Noise& n) {
  *this=Preintegrated{};bg=g0;ba=a0;
  if(steps.empty()||steps.size()>4096) return false;
  const R I=R::Identity();
  Mat15 total=Mat15::Identity();
  for(const auto& s:steps) {
    const double h=s.dt;
    if(!(h>0&&h<=n.max_gap)||!s.gyro.allFinite()||!s.accel.allFinite()||
       s.gyro.cwiseAbs().maxCoeff()>=.995*n.gyro_limit||
       s.accel.cwiseAbs().maxCoeff()>=.995*n.accel_limit)return false;
    const V phi=h*(s.gyro-bg),f=s.accel-ba;
    const R U=expSO3(phi),half=expSO3(.5*phi),mid=rot*half;
    const V acc=mid*f;
    const R jt=-mid*skew(f)*half.transpose();
    const R jg=mid*skew(f)*jr(.5*phi)*(.5*h);
    Mat15 F=Mat15::Identity();
    F.block<3,3>(0,0)=U.transpose(); F.block<3,3>(0,9)=-h*jr(phi);
    F.block<3,3>(3,0)=.5*h*h*jt; F.block<3,3>(3,6)=h*I;
    F.block<3,3>(3,9)=.5*h*h*jg; F.block<3,3>(3,12)=-.5*h*h*mid;
    F.block<3,3>(6,0)=h*jt; F.block<3,3>(6,9)=h*jg; F.block<3,3>(6,12)=-h*mid;
    Eigen::Matrix<double,15,12> G=Eigen::Matrix<double,15,12>::Zero();
    // Continuous white measurement noise discretized on each disjoint hold.
    G.block<3,3>(0,0)=h*jr(phi);G.block<3,3>(3,0)=-.5*h*h*jg;
    G.block<3,3>(6,0)=-h*jg;G.block<3,3>(3,3)=.5*h*h*mid;
    G.block<3,3>(6,3)=h*mid;G.block<3,3>(9,6)=I;G.block<3,3>(12,9)=I;
    Eigen::Matrix<double,12,1> q;
    q<<V::Constant(n.gyro_density*n.gyro_density/h),V::Constant(n.accel_density*n.accel_density/h),
       V::Constant(n.gyro_walk*n.gyro_walk*h),V::Constant(n.accel_walk*n.accel_walk*h);
    cov=F*cov*F.transpose()+G*q.asDiagonal()*G.transpose();
    // Within-hold acceleration white-noise contribution not represented by
    // the shared average (Brownian bridge): makes one-hold p/v block full rank.
    cov.block<3,3>(3,3)+=I*(n.accel_density*n.accel_density*h*h*h/12.);
    total=F*total;
    p+=h*v+.5*h*h*acc;v+=h*acc;rot=rot*U;dt+=h;
  }
  J=total.block<9,6>(0,9);
  cov=(.5*(cov+cov.transpose())).eval();
  Eigen::LLT<Mat15> llt(cov);
  if(llt.info()!=Eigen::Success)return false;
  whiten=llt.matrixL().solve(Mat15::Identity());
  return whiten.allFinite()&&std::isfinite(dt);
}
Vec15 Preintegrated::residual(const State& a,const State& b) const {
  Eigen::Matrix<double,6,1> db;db<<a.bg-bg,a.ba-ba;
  const Eigen::Matrix<double,9,1> c=J*db;
  Vec15 r;
  r<<logR((rot*expSO3(c.head<3>())).transpose()*a.rot.transpose()*b.rot),
     a.rot.transpose()*(b.p-a.p-dt*a.v+.5*dt*dt*gravity)-p-c.segment<3>(3),
     a.rot.transpose()*(b.v-a.v+dt*gravity)-v-c.tail<3>(),
     b.bg-a.bg,b.ba-a.ba;
  return whiten*r;
}
Vec15 Preintegrated::linearize(const State& a,const State& b,Eigen::Matrix<double,15,30>& jac) const {
  Eigen::Matrix<double,6,1> db;db<<a.bg-bg,a.ba-ba;
  const Eigen::Matrix<double,9,1> c=J*db;
  const R B=rot*expSO3(c.head<3>()),Rt=a.rot.transpose(),I=R::Identity();
  const V e=logR(B.transpose()*Rt*b.rot);
  const V dp=Rt*(b.p-a.p-dt*a.v+.5*dt*dt*gravity),
          dv=Rt*(b.v-a.v+dt*gravity);
  const R left_inverse=inverseRightJacobian(-e);
  Eigen::Matrix<double,15,30> raw=Eigen::Matrix<double,15,30>::Zero();
  raw.block<3,3>(0,0)=-left_inverse*B.transpose();
  raw.block<3,3>(0,15)=inverseRightJacobian(e);
  raw.block<3,6>(0,9)=-left_inverse*jr(c.head<3>())*J.topRows<3>();
  raw.block<3,3>(3,0)=skew(dp);raw.block<3,3>(3,3)=-Rt;raw.block<3,3>(3,6)=-dt*Rt;
  raw.block<3,6>(3,9)=-J.middleRows<3>(3);raw.block<3,3>(3,18)=Rt;
  raw.block<3,3>(6,0)=skew(dv);raw.block<3,3>(6,6)=-Rt;raw.block<3,6>(6,9)=-J.bottomRows<3>();
  raw.block<3,3>(6,21)=Rt;
  raw.block<3,3>(9,9)=-I;raw.block<3,3>(9,24)=I;
  raw.block<3,3>(12,12)=-I;raw.block<3,3>(12,27)=I;
  Vec15 r;r<<e,dp-p-c.segment<3>(3),dv-v-c.tail<3>(),b.bg-a.bg,b.ba-a.ba;
  jac=whiten*raw;return whiten*r;
}
State Preintegrated::predict(const State& a) const {
  Eigen::Matrix<double,6,1> db;db<<a.bg-bg,a.ba-ba;
  const Eigen::Matrix<double,9,1> c=J*db;
  State b=a;b.rot=a.rot*rot*expSO3(c.head<3>());
  b.p=a.p+dt*a.v-.5*dt*dt*gravity+a.rot*(p+c.segment<3>(3));
  b.v=a.v-dt*gravity+a.rot*(v+c.tail<3>());return b;
}
bool IntervalBuffer::healthy(const V& g,const V& a) const {
  return g.allFinite()&&a.allFinite()&&g.cwiseAbs().maxCoeff()<.995*noise_.gyro_limit&&
    a.cwiseAbs().maxCoeff()<.995*noise_.accel_limit;
}
bool IntervalBuffer::start(double t,const V& g,const V& a) {
  steps_.clear();cursor_=last_=t;g_=g;a_=a;
  return valid_=std::isfinite(t)&&healthy(g,a);
}
bool IntervalBuffer::extend(double t) {
  if(!valid_||!std::isfinite(t)||t<cursor_||t-last_>noise_.max_gap||
     steps_.size()>=4096) return valid_=false;
  if(t>cursor_)steps_.push_back({t-cursor_,g_,a_});
  cursor_=t;return true;
}
bool IntervalBuffer::push(double t,const V& g,const V& a) {
  if(t<=last_||!healthy(g,a)||!extend(t))return valid_=false;
  g_=g;a_=a;last_=t;return true;
}
bool IntervalBuffer::take(double t,std::vector<Step>& out) {
  if(!extend(t))return false;
  out.clear();out.swap(steps_);return !out.empty();
}
bool project(const State& x,const Camera& c,const V& p,Eigen::Vector2d& u,
             Eigen::Matrix<double,2,15>* Jx,Eigen::Matrix<double,2,3>* Jp) {
  const V body=x.rot.transpose()*(p-x.p),q=c.rot.transpose()*(body-c.p);
  if(!q.allFinite()||q.z()<.15||q.z()>100.||c.fx<=0||c.fy<=0)return false;
  const double iz=1./q.z();
  u<<c.fx*q.x()*iz+c.cx,c.fy*q.y()*iz+c.cy;
  Eigen::Matrix<double,2,3> J;
  J<<c.fx*iz,0,-c.fx*q.x()*iz*iz,0,c.fy*iz,-c.fy*q.y()*iz*iz;
  const Eigen::Matrix<double,2,3> B=J*c.rot.transpose();
  if(Jx){Jx->setZero();Jx->block<2,3>(0,0)=B*skew(body);
    Jx->block<2,3>(0,3)=-B*x.rot.transpose();}
  if(Jp)*Jp=B*x.rot.transpose();
  return u.allFinite();
}
}
