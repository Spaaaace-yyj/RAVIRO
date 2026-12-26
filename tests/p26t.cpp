#include "feature_geometry.hpp"
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace raviro {
struct P25TestAccess {
  static void fuse(Estimator &e,const std::vector<Track>& tr){e.fuse(e.prior,tr,true);}
};
}
namespace {
void check(bool ok,const char *why){if(!ok)throw std::runtime_error(why);}
void lifecycle() {
  Track t{{0.,0,{1,2}},{0.,1,{3,2}},{.1,0,{2,2}},{.1,1,{4,2}}};
  t.id=23;
  Track done=t;
  t.consumeSegment();
  check(t.reference_only&&t.size()==2&&t.id==23,"KLT keeps the latest stereo pixels only");
  t.appendFresh({.2,0,{3,2}});
  check(!t.reference_only&&t.size()==1&&t.front().t==.2&&done.size()==4,"no consumed pixels re-enter history");
  t.push_back({.2,1,{5,2}});
  t.appendFresh({.3,0,{4,2}});
  check(t.size()==3&&t.front().t==.2,"new unconsumed segment");
}
Eigen::Vector2d project(const Pose &p,const Camera &c,const V &X) {
  const V q=c.rot.transpose()*(p.rot.transpose()*(X-p.p)-c.p);
  return {c.fx*q.x()/q.z()+c.cx,c.fy*q.y()/q.z()+c.cy};
}
void feature() {
  Camera c; c.fx=310;c.fy=320;c.cx=160;c.cy=120;c.p=V(.03,.01,.01);c.rot=expSO3(V(.05,-.06,.01));
  const V X(.22,.13,2.1);
  std::vector<FeatureView> obs;
  for(int i=0;i<3;++i) {
    Pose p;p.p=V(.06*i,-.04*i,0.);p.rot=expSO3(V(0.,.03*i,.04*i));
    obs.push_back({p.rot*c.rot,p.p+p.rot*c.p,&c,project(p,c,X)});
  }
  V initial=X+V(.12,-.09,.7);
  check(refineInverseDepth(obs,initial)&&(initial-X).norm()<1e-5,"inverse depth recovers metric point");
  Clone p;p.p=V(.12,.06,-.02);p.rot=expSO3(V(.02,-.04,.12));
  p.first.p=p.p+V(.01,-.02,.001);p.first.rot=p.rot*expSO3(V(.01,.009,-.006));p.first_valid=true;
  Eigen::Matrix<double,2,3> G,J;Eigen::Vector2d px;
  const V Xf(.21,.15,2.);
  check(referenceProjection(p,c,Xf,G,J,px),"valid reference geometry");
  // Common world yaw and translation must cancel with the point motion
  // even if the current and immutable reference poses differ.
  V z=V::UnitZ();
  const V point_yaw=z.cross(Xf);
  check((J*p.rot.transpose()*z-G*z.cross(p.p)+G*point_yaw).norm()<1e-9,
        "reference projection preserves physical world-yaw gauge");
  // Numerical derivative of the mapped tangent at the reference.
  const double eps=1e-7;
  for(int k=0;k<6;++k) {
    V a=V::Zero(),b=V::Zero();
    if(k<3)a[k]=1.;else b[k-3]=1.;
    Pose q=p.first;
    const V wf=p.first.rot.transpose()*p.rot*a;
    const V pf=b-skew(p.first.p-p.p)*p.rot*a;
    q.rot=q.rot*expSO3(eps*wf);q.p+=eps*pf;
    const Eigen::Vector2d fd=(project(q,c,Xf)-px)/eps;
    check((fd-(J*a-G*b)).norm()<2e-4,"reference Jacobian finite difference");
  }
}
void twoView(bool pure,bool enabled) {
  Config cfg;
  cfg.hybrid_imu=cfg.persistent_vision=cfg.batch_gauge=cfg.gauge_consistency=cfg.visual_innovation_gate=true;
  cfg.fixed_linearization=cfg.anchored_triangulation=cfg.reference_jacobians=cfg.sparse_visual_covariance=true;
  cfg.two_view_mono=enabled;cfg.gauge_reset_landmarks=cfg.gauge_reset_msckf=false;cfg.tof_enabled=false;
  Estimator e(cfg);e.scale=e.ready=true;e.t=.2;
  auto &cam=e.cam[2];cam.fx=cam.fy=300.;cam.cx=160.;cam.cy=120.;
  Pose a,b; b.rot=expSO3(V(.02,.01,.04));
  if(!pure)b.p=V(.1,.03,0.);
  for(int i=0;i<2;++i) {
    Pose p=i?b:a;
    e.prior.x.p=p.p;e.prior.x.rot=p.rot;e.prior.clone(.2*i);
  }
  std::vector<Track> tracks;
  for(int i=0;i<12;++i) {
    const V X(.13*(i%4-2),.19*(i/4-1),1.8+.07*i);
    Track tr; tr.id=i+1;
    for(int j=0;j<2;++j) {
      const Eigen::Vector2d px=project(j?b:a,cam,X);
      tr.push_back({.2*j,2,{float(px.x()),float(px.y())}});
    }
    tracks.push_back(tr);
  }
  // Reference-only segment must never become a factor.
  Track reference=tracks.back();reference.id=90;reference.consumeSegment();
  tracks.push_back(reference);
  const M prior=e.prior.P;
  const Pose first=e.prior.poses.back().first;
  P25TestAccess::fuse(e,tracks);
  if(pure||!enabled) {
    check(e.stats.two_view_factors==0&&(e.prior.P-prior).norm()==0.,
          "pure rotation or disabled two-view cannot add information");
  } else {
    check(e.stats.two_view_factors==12&&e.stats.reference_factors==12,"two-view genuine scalar factors");
    check((e.prior.P-prior).norm()>0.,"two-view covariance update");
    Eigen::SelfAdjointEigenSolver<M> eig(e.prior.P);
    check(eig.eigenvalues().minCoeff()>-1e-8,"two-view PSD");
  }
  check((e.prior.poses.back().first.p-first.p).norm()==0.&&
        (e.prior.poses.back().first.rot-first.rot).norm()==0.,"clone reference immutable");
}
}
int main(){try{lifecycle();feature();twoView(false,true);twoView(true,true);twoView(false,false);std::cout<<"P26T feature lifecycle, inverse depth and reference derivative PASS\n";}
catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}}
