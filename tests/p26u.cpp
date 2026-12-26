#include "feature_geometry.hpp"
#include "flow_consensus.hpp"
#include <iostream>
#include <stdexcept>

using namespace raviro;
namespace raviro {
struct P25TestAccess {
  static bool observe(Estimator& e,const Track& tr){return e.observeLandmark(tr);}
  static void fuse(Estimator& e,const std::vector<Track>& tr){e.fuse(e.prior,tr,true);}
};
}
namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
Eigen::Vector2d px(const Pose& p,const Camera& c,const V& X) {
  const V q=c.rot.transpose()*(p.rot.transpose()*(X-p.p)-c.p);
  return {c.fx*q.x()/q.z()+c.cx,c.fy*q.y()/q.z()+c.cy};
}
cv::Point2f pixel(const Pose& p,const Camera& c,const V& X) {
  const auto v=px(p,c,X);return {float(v.x()),float(v.y())};
}
Camera camera() {
  Camera c;c.fx=c.fy=300;c.cx=160;c.cy=120;return c;
}
void consensus(bool plane,bool rotate) {
  Camera c=camera();Pose a,b;b.rot=expSO3(V(.01,.03,-.02));
  if(!rotate)b.p=V(.07,.01,.015);
  std::vector<cv::Point2f> first,second;
  for(int i=0;i<48;++i) {
    const double z=plane?2.:(1.5+.17*(i%7));
    const V X(z*.11*(i%8-3.5),z*.11*(i/8-2.5),z);
    first.push_back(pixel(a,c,X));second.push_back(pixel(b,c,X));
  }
  second[3]+=cv::Point2f(18,-22);second[15]+=cv::Point2f(-12,25);
  second[27]+=cv::Point2f(30,15);second[40]+=cv::Point2f(-20,-16);
  std::vector<uchar> ok(first.size(),1);
  const auto n=pruneFlowConsensus(first,second,ok,{320,240});
  std::cout<<"P26U consensus planar="<<plane<<" rotate="<<rotate<<" pruned="<<n<<std::endl;
  // A degenerate F can explain an otherwise bad planar match. The
  // conservative union deliberately fails open rather than remove a real
  // off-plane feature (e.g. furniture over a tiled floor).
  check(n<=4 && (plane||n>=3),"strong nonplanar consensus removes gross mismatches");
  for(int k=0;k<48;++k)if(k!=3&&k!=15&&k!=27&&k!=40)check(ok[k],"preserve clean tracks");
  first.resize(16);second.resize(16);ok.assign(16,1);
  check(pruneFlowConsensus(first,second,ok,{320,240})==0,"few matches fail open");
  // Spatially concentrated exact homography is not a reliable image-wide model.
  first.clear();second.clear();
  for(int k=0;k<30;++k){first.emplace_back(120+k%6,100+k/6);second.push_back(first.back()+cv::Point2f(1,2));}
  second[0]+=cv::Point2f(12,19);ok.assign(30,1);
  check(pruneFlowConsensus(first,second,ok,{320,240})==0,"concentrated consensus fails open");
}
void refinement() {
  Camera c=camera();const V X(.23,.14,2.3);
  std::vector<FeatureView> views;
  for(int i=0;i<9;++i) {
    Pose p;p.p=V(.025*i,.013*(i%3),0.);p.rot=expSO3(V(.005*i,.02*i,0.));
    auto z=px(p,c,X);
    if(i==8)z+=Eigen::Vector2d(5.,-4.);
    views.push_back({p.rot,p.p,&c,z});
  }
  V ls=X+V(.09,-.05,.25),robust=ls;
  check(refineInverseDepth(views,ls)&&refineInverseDepth(views,robust,1.8),"valid LM fits");
  std::cout<<"P26U triangulation point error LS="<<(ls-X).norm()<<" robust="<<(robust-X).norm()<<" m\n";
  check((robust-X).norm()<.65*(ls-X).norm(),"Huber improves fit with a gross outlier");
  check(sufficientMonoParallax(views,robust,.65),"genuine translating views");
  for(auto& v:views)v.origin=V::Zero();
  check(!sufficientMonoParallax(views,robust,.65),"pure rotation has no metric parallax");
  for(size_t i=0;i<views.size();++i)views[i].origin=V(.0001*i,0.,0.);
  check(!sufficientMonoParallax(views,robust,.65),"weak baseline rejected");
  check(robustInnovationWeight(1.,3)==1.&&robustInnovationWeight(12.,3)<1.&&
        robustInnovationWeight(20.,3)<robustInnovationWeight(12.,3),"NIS weight monotonic");
  // Scaling H and r together must equal changing R. Verify correction and covariance.
  Eigen::Matrix2d P;P<<.4,.1,.1,.2;
  Eigen::RowVector2d H(2.,-1.);
  double weight=robustInnovationWeight(12.,2),sigma=.65,r=2.;
  const Eigen::Vector2d C=P*H.transpose();
  const double innovation=(H*C)(0,0)+sigma*sigma/weight;
  const Eigen::RowVector2d Hw=std::sqrt(weight)*H;
  const Eigen::Vector2d Cw=P*Hw.transpose();
  const double sw=(Hw*Cw)(0,0)+sigma*sigma;
  check((C*r/innovation-Cw*(std::sqrt(weight)*r)/sw).norm()<1e-12 &&
        (C*C.transpose()/innovation-Cw*Cw.transpose()/sw).norm()<1e-12,
        "robust weighting equivalent to covariance inflation");
}
void paired(bool inconsistent,bool missing) {
  Config cfg;cfg.paired_landmark_update=true;cfg.tof_enabled=false;
  cfg.gauge_reset_landmarks=false;cfg.persistent_vision=true;
  Estimator e(cfg);e.ready=e.scale=true;e.t=.1;
  e.cam[0]=e.cam[1]=camera();e.cam[1].p=V(.07,0,0);
  e.prior.clone(.1);
  const V X(.1,.1,2.);
  e.prior.augmentLandmark({123,X,0},M::Zero(3,e.prior.P.cols()),.001*R::Identity());
  Track tr;tr.id=123;
  Pose p;
  for(int j=0;j<2;++j) {
    auto z=pixel(p,e.cam[j],X);
    z.x+=inconsistent?(j?-3.:3.):.2;
    if(missing&&j==1)z.y+=30.;
    tr.push_back({.1,j,z});
  }
  const M before=e.prior.P;
  const bool good=P25TestAccess::observe(e,tr);
  if(inconsistent) {
    check(!good&&e.stats.paired_rejected==1&&(before-e.prior.P).norm()==0.,"incompatible pair cannot change posterior");
  } else {
    check(good&&e.stats.paired_landmarks==unsigned(!missing)&&e.stats.visual_tracks==1,
          "pair contributes once, valid monocular fallback");
    check((before-e.prior.P).norm()>0.,"visual update applies");
    Eigen::SelfAdjointEigenSolver<M> solver(e.prior.P);
    check(solver.eigenvalues().minCoeff()>-1e-8,"paired posterior PSD");
  }
}
void cameraNoise() {
  auto make=[&](double common,double mono,int camera_id,bool factor) {
    Config cfg;cfg.pixel_sigma=common;cfg.mono_pixel_sigma=mono;
    cfg.tof_enabled=false;cfg.persistent_vision=cfg.visual_innovation_gate=true;
    cfg.hybrid_imu=cfg.batch_gauge=cfg.gauge_consistency=true;
    cfg.gauge_reset_landmarks=cfg.gauge_reset_msckf=false;
    Estimator e(cfg);e.ready=e.scale=true;e.t=.2;
    e.cam[camera_id]=camera();
    std::vector<Track> tracks;
    for(int i=0;i<3;++i) {
      Pose p;p.p=V(.06*i,.01*i,0.);
      e.prior.x.p=p.p;e.prior.clone(.1*i);
      for(int k=0;k<8;++k) {
        if(i==0) {Track tr;tr.id=uint64_t(k+1);tracks.push_back(tr);}
        auto z=pixel(p,e.cam[camera_id],V(.12*(k%4-1),.15*(k/4),2.+.03*k));
        z.x+=float(.04*(i%2));z.y+=float(.03*(k%3));
        tracks[k].push_back({.1*i,camera_id,z});
      }
    }
    if(factor) {
      P25TestAccess::fuse(e,tracks);
      check(e.stats.visual_tracks>=5,"camera-noise MSCKF factor exercised");
    } else {
      e.prior.augmentLandmark({123,V(.12,.1,2.),camera_id},
          M::Zero(3,e.prior.P.cols()),.001*R::Identity());
      Track tr;tr.id=123;
      const Pose p=e.prior.poses.back();
      auto z=pixel(p,e.cam[camera_id],V(.12,.1,2.));
      z.x+=.3f;tr.push_back({.2,camera_id,z});
      check(P25TestAccess::observe(e,tr),"camera-noise map factor exercised");
    }
    return e.prior;
  };
  for(bool factor:{false,true}) {
    const Estimate mono=make(.65,1.3,2,factor),global=make(1.3,-1.,2,factor);
    check((mono.P-global.P).norm()<1e-9 &&
          (mono.x.p-global.x.p).norm()<1e-9 &&
          (mono.x.rot-global.x.rot).norm()<1e-9,
          "mono-only posterior equals global sigma in isolated mono observation");
    const Estimate front=make(.65,1.3,0,factor),base=make(.65,-1.,0,factor);
    check((front.P-base.P).norm()<1e-12&&(front.x.p-base.x.p).norm()<1e-12,
          "mono sigma does not alter front-only posterior");
  }
}

}
int main() {
  try {
    consensus(false,false);consensus(true,false);consensus(true,true);
    refinement();paired(false,false);paired(true,false);paired(false,true);cameraNoise();
    std::cout<<"P26U robust geometry, innovation weighting and paired landmark PASS\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<"P26U FAIL: "<<e.what()<<"\n";return 1;}
}
