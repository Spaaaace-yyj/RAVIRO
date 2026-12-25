#include "raviro.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace raviro;

namespace raviro {
struct P25TestAccess {
  static void fuse(Estimator &e, const std::vector<Track> &tracks) {
    e.fuse(e.prior,tracks,true);
  }
  static bool promote(Estimator &e,const Track &tr) {return e.promote(tr);}
  static bool observe(Estimator &e,const Track &tr) {return e.observeLandmark(tr);}
};
}
namespace {
void need(bool condition,const char *what) {if(!condition) throw std::runtime_error(what);}
void psd(const Estimate &e) {
  need(e.P.allFinite() && (e.P-e.P.transpose()).norm()<1e-8,"covariance finite symmetric");
  Eigen::SelfAdjointEigenSolver<M> eig(e.P);
  need(eig.info()==Eigen::Success&&eig.eigenvalues().minCoeff()>-1e-8,"covariance PSD");
  if(e.transported_gauge) {
    need(e.gauge_reference.rows()==e.P.rows()&&e.gauge_reference.cols()==4,"gauge dimension");
    need(Eigen::ColPivHouseholderQR<M>(e.gauge_reference).rank()==4,"four gauge dimensions");
  } else need(e.gauge_reference.size()==0,"no accumulated gauge basis in batch mode");
}
Config config(bool single=false) {
  Config c;
  c.camera_enabled={true,true,false};c.tof_enabled=false;
  c.hybrid_imu=c.persistent_vision=c.gauge_consistency=c.gauge_projection=c.transported_gauge=true;
  c.gauge_reset_landmarks=c.gauge_reset_msckf=false;
  c.fixed_linearization=single;c.vision_threads=3;c.features=24;
  c.diagnostic_ledger=true;c.diagnostic_capacity=256;c.diagnostic_record_imu=false;
  return c;
}
void testTransport() {
  Config c=config();
  Estimate e;e.transported_gauge=true;e.gauge_consistency=true;
  e.x.rot=expSO3(V(.1,.05,.2));e.x.p=V(.3,-.4,.2);e.x.v=V(.6,.1,-.1);
  e.x.w=V(.12,-.08,.2);e.x.a=V(.3,-.2,.1);e.input_mask=63;
  const V origin=e.x.p;
  e.ensureGauge();
  for(int k=0;k<5;++k) {
    e.propagate(.005,c);e.updateImu(V(.12,-.08,.2),V(.3,-.2,9.81),c);
  }
  need((e.gauge_reference-e.gaugeBasis(origin)).norm()<1e-9,"physical F*N and input replacement");
  e.clone(.03);e.clone(.04);
  need((e.gauge_reference-e.gaugeBasis(origin)).norm()<1e-9,"clone gauge");
  M A=M::Zero(3,e.P.rows());A.block<3,3>(0,3)=R::Identity();
  const M expected=A*e.gauge_reference;
  e.augmentLandmark({42,V(1.,2.,3.),0},A,R::Identity()*.02);
  need((e.gauge_reference.bottomRows(3)-expected).norm()<1e-12,"landmark conditional gauge");
  const M before=e.gauge_reference;
  D dx=D::Zero(e.P.rows());dx.head<3>()=V(.01,-.03,.025);dx.segment<3>(3)=V(.04,-.01,.02);
  dx.segment<3>(e.firstPose())=V(-.02,.025,.06);
  M expected_reset=before;
  expected_reset.topRows(3)=jr(V(dx.head<3>()))*before.topRows(3);
  expected_reset.middleRows(e.firstPose(),3)=jr(V(dx.segment<3>(e.firstPose())))*before.middleRows(e.firstPose(),3);
  e.correct(dx);
  need((e.gauge_reference-expected_reset).norm()<1e-10,"exact reset transport, no covariance-only correction");
  need((e.gauge_reference-e.gaugeBasis(origin)).norm()>1e-5,"does not silently replace fixed gauge by current gauge");
  M H=M::Zero(3,e.P.rows());
  H.middleCols(e.firstPose(),6)=M::Random(3,6);
  H.rightCols(3)=M::Random(3,3);
  projectGauge(H,e.gauge_reference);
  need((H*e.gauge_reference).norm()<1e-10,"prior-coordinate nullspace");
  need(H.leftCols(e.firstPose()).isZero(0.),"no invented measurement columns");
  need(H.middleCols(e.firstPose()+6,6).isZero(0.),"unused clone remains untouched");
  e.erasePose(1);e.eraseLandmark(0);
  M before_jump=e.gauge_reference;
  e.propose();need(e.gauge_reference.middleRows(24,9).isZero(0.),"independent jump gauge");
  e.resolve(true);
  need((before_jump-e.gauge_reference).norm()<1e-12,"jump marginalization");
  e.updateImu(V(c.gyro_limit,.02,.04),V(.2,-.1,9.8),c);
  psd(e);
  e.updateImu(V(.02,.03,.04),V(.2,-.1,9.8),c);psd(e);
  std::cout<<"P25 transport: F/input/clone/augment/reset/clip/jump/marginalize and rank passed\n";
}
Camera camera(int i) {
  Camera c;c.rot<<0,0,1,-1,0,0,0,-1,0;c.fx=c.fy=220;c.cx=159.5;c.cy=119.5;
  c.p=c.rot*V(.06*i,0,0);return c;
}
constexpr double pi=3.14159265358979323846;
double yaw(const R &r) {return std::atan2(r(1,0),r(0,0))*180./pi;}
Pose truth(double t,double g,bool pure) {
  Pose p;
  const R G=expSO3(V(0,0,g));
  p.p=pure?V::Zero():V(G*V(.5*t,.1*t,0));
  p.rot=G*expSO3(V(0,0,10.*pi/180.*t/.2));
  return p;
}
Sample sample(double t,int i,const Camera &c,const V &X,double g,bool pure) {
  const Pose p=truth(t,g,pure);
  const V q=c.rot.transpose()*(p.rot.transpose()*(X-p.p)-c.p);
  return {t,i,{float(c.fx*q.x()/q.z()+c.cx),float(c.fy*q.y()/q.z()+c.cy)}};
}
void testBatch(bool single,bool pure,double offset,bool batch=false) {
  Config c=config(single);
  c.transported_gauge=!batch;c.batch_gauge=batch;
  Estimator e(c);e.cam[0]=camera(0);e.cam[1]=camera(1);
  e.ready=e.scale=true;e.t=.2;
  const double g=offset*pi/180.;
  // A deliberately wrong relative yaw. Initialize the basis from this
  // prior for the isolated measurement test (propagation tested above).
  for(int i=0;i<3;++i) {
    double t=.1*i;Pose p=truth(t,g,pure);
    if(i==2)p.rot*=expSO3(V(0,0,3.*pi/180.));
    e.prior.x.rot=p.rot;e.prior.x.p=p.p;
    e.prior.P.block<3,3>(0,0)+=.0025*R::Identity();
    e.prior.clone(t);
  }
  if(!batch)e.prior.gauge_reference=e.prior.gaugeBasis(e.prior.x.p);
  std::vector<Track> tracks;
  for(int k=0;k<24;++k) {
    const Pose last=truth(.2,g,pure);
    V X=last.p+last.rot*(e.cam[0].rot*V(.19*(k%8-4),.23*(k/8-1),2.0+.08*k));
    Track tr;tr.id=k+1;
    for(int i=0;i<3;++i)for(int j=0;j<2;++j)tr.push_back(sample(.1*i,j,e.cam[j],X,g,pure));
    tracks.push_back(tr);
  }
  const Estimate before=e.prior;
  P25TestAccess::fuse(e,tracks);
  std::vector<DiagnosticEvent> events;e.diagnostics.drain(events);
  need(!events.empty(),"MSCKF final accepted");
  auto ev=events.back();
  need(ev.kind==uint8_t(EventKind::kMsckfFinal)&&ev.h_rows>6,"MSCKF final ledger");
  need(ev.gauge_post<1e-8,"actual compressed posterior Jacobian times prior gauge");
  need(std::isfinite(ev.nis),"finite NIS");
  need((e.prior.x.rot-before.x.rot).norm()>1e-7,"real state correction (not yaw lock)");
  const double rel=yaw(e.prior.poses.front().rot.transpose()*e.prior.poses.back().rot);
  const double global=yaw(e.prior.poses.back().rot);
  std::cout<<"P25 mode batch="<<batch<<" single="<<single<<" pure="<<pure<<" offset="<<offset
           <<" raw="<<ev.gauge_residual<<" post="<<ev.gauge_post<<" yaw_rel="<<rel
           <<" yaw_global="<<global<<" NIS="<<ev.nis<<" rows="<<ev.h_rows<<std::endl;
  need(std::abs(rel-10.)<.8 && std::abs(global-(offset+10.))<.8,
       "correct genuine relative yaw without canceling global yaw offset");
  psd(e.prior);
  for (auto &tr:tracks) {
    tr.id+=1000;
    for (auto &u:tr) u.pixel+=cv::Point2f(.07f,-.03f); // distinct synthetic observations
  }
  P25TestAccess::fuse(e,tracks);
  e.diagnostics.drain(events);need(!events.empty()&&events.back().gauge_post<1e-8,"second update gauge");
  psd(e.prior);
}

void testLandmark() {
  Estimator e(config());e.cam[0]=camera(0);e.cam[1]=camera(1);e.ready=e.scale=true;
  const V X(1.25,-.02,0.03);double g=0.;
  Track tr;tr.id=1234;
  for (int i=0;i<4;++i) {
    e.t=.1*i;const Pose p=truth(e.t,g,false);
    e.prior.x.rot=p.rot;e.prior.x.p=p.p;
    e.prior.P.topLeftCorner(21,21)=M::Identity(21,21)*1e-7;
    e.prior.clone(e.t);
    for(int j=0;j<2;++j)tr.push_back(sample(e.t,j,e.cam[j],X,g,false));
  }
  e.prior.P=M::Identity(e.prior.P.rows(),e.prior.P.cols())*1e-7;
  e.prior.gauge_reference=e.prior.gaugeBasis(e.prior.x.p);
  need(P25TestAccess::promote(e,tr),"real stereo landmark promotion");
  std::vector<DiagnosticEvent> events;e.diagnostics.drain(events);
  need(!events.empty()&&events.back().kind==uint8_t(EventKind::kLandmarkPromote)
       &&events.back().gauge_post<1e-8,"promote projected pose-only factor");
  e.t=.4;Pose p=truth(e.t,g,false);
  e.prior.x.rot=p.rot;e.prior.x.p=p.p;
  e.prior.clone(e.t);
  // Model a new prior followed by a coordinate reset (distinct pixels).
  D dx=D::Zero(e.prior.P.rows());dx.segment<3>(e.prior.firstLandmark()-6)=V(.002,-.001,.003);
  e.prior.correct(dx);
  Track obs;obs.id=tr.id;
  for(int j=0;j<2;++j)obs.push_back(sample(e.t,j,e.cam[j],X,g,false));
  need(P25TestAccess::observe(e,obs),"real stereo landmark observation");
  e.diagnostics.drain(events);
  need(!events.empty(),"observation ledger");
  for(const auto &ev:events)need(ev.kind==uint8_t(EventKind::kLandmarkObserve)
       &&ev.gauge_post<1e-8,"observed landmark constrained prior gauge");
  psd(e.prior);
  std::cout<<"P25 landmark promote/observe projected gauge passed\n";
}

}
int main() {
  try {
    testTransport();testLandmark();
    for (bool single:{false,true}) {testBatch(single,true,0.);testBatch(single,false,30.);}
    testBatch(false,true,0.,true);testBatch(false,false,30.,true);
  } catch(const std::exception &e){std::cerr<<"P25 FAIL: "<<e.what()<<"\n";return 1;}
}
