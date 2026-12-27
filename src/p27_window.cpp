#include "p27.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <chrono>
#include <set>
#include <stdexcept>
namespace raviro::p27 {
namespace {
constexpr double kHuber=3.;
double robustCost(double r) {return r<=kHuber?.5*r*r:kHuber*(r-.5*kHuber);}
double weight(double r) {return r<=kHuber?1.:kHuber/r;}
bool finiteState(const State& x) {
  return x.rot.allFinite()&&(x.rot.transpose()*x.rot-R::Identity()).norm()<1e-6&&
    std::abs(x.rot.determinant()-1)<1e-6&&x.p.allFinite()&&x.v.allFinite()&&x.bg.allFinite()&&x.ba.allFinite();
}
}
V restRotation(const State& a,const State& b,R* Ja,R* Jb) {
  const R rel=a.rot.transpose()*b.rot;
  const Eigen::AngleAxisd aa(rel);const V e=aa.axis()*aa.angle();
  if(Ja||Jb){const R J=inverseRightJacobian(e);if(Ja)*Ja=-J*rel.transpose();if(Jb)*Jb=J;}
  return e;
}
Window::Window(const Noise& n,const Options& o,const std::array<Camera,3>& c):noise_(n),opt_(o),cams_(c) {
  if(o.window<3||o.window>16||o.iterations<1||o.iterations>10||
     o.front_tracks<1||o.front_tracks>160||o.mono_tracks<0||o.mono_tracks>80||
     !(n.pixel_sigma>0&&n.mono_sigma>0&&n.gyro_density>0&&n.accel_density>0&&n.gyro_walk>0&&
       n.accel_walk>0&&n.max_gap>0&&n.gyro_limit>0&&n.accel_limit>0))
    throw std::invalid_argument("P27 options/noise outside bounded range");
}
bool Window::initialize(double t,const State& x) {
  if(!frames_.empty()||!std::isfinite(t)||!finiteState(x))return false;
  frames_.push_back({t,x});rest_.push_back({});ref_={x};
  // Define the arbitrary local origin/yaw once. Other components are finite
  // startup uncertainties, not zero-velocity or zero-yaw constraints at later stops.
  Vec15 stddev;stddev<<.02,.02,.001,.001,.001,.001,.04,.04,.04,.004,.004,.004,.15,.15,.15;
  Hprior_=stddev.cwiseInverse().array().square().matrix().asDiagonal();
  // Tight orientation gauge is world yaw, not the body's local Z axis.
  const R yaw_info=V(1./(.02*.02),1./(.02*.02),1./(.001*.001)).asDiagonal();
  Hprior_.topLeftCorner<3,3>()=x.rot.transpose()*yaw_info*x.rot;
  bprior_=D::Zero(15);return true;
}
size_t Window::observationCount() const {
  size_t n=0;for(const auto& p:obs_)n+=p.second.size();return n;
}
int Window::index(double t) const {
  for(size_t i=0;i<frames_.size();++i) if(frames_[i].t==t)return int(i);
  return -1;
}
std::vector<Window::Feature> Window::candidates() const {
  // Rank cheap metadata BEFORE expensive triangulation and local point LM.
  // With the legacy comparator this is identical to triangulate-all then
  // stable-sort/cap: invalid tracks are skipped without consuming the quota.
  using Entry=std::map<uint64_t,std::vector<Observation>>::value_type;
  struct Ranked {const Entry* entry;double score;};
  std::array<std::vector<Ranked>,2> ranked;
  for(const auto& pair:obs_) {
    const auto& obs=pair.second;
    if(obs.size()<2||obs.front().t==obs.back().t)continue;
    double score=double(obs.size());
    if(opt_.temporal_tracks){
      int epochs=1;for(size_t i=1;i<obs.size();++i)epochs+=obs[i].t!=obs[i-1].t;
      const double span=obs.back().t-obs.front().t,age=frames_.back().t-obs.back().t;
      // Temporal span improves separation of velocity/bias from short-lived
      // pixel noise. Keep recent endpoints competitive; do not let two
      // simultaneous cameras alone double the temporal support score.
      score=span/.05+double(epochs)*.25+double(obs.size()-epochs)*.10-age/.10;
    }
    ranked[obs.front().pixel.camera==2?1:0].push_back({&pair,score});
  }
  std::vector<Feature> result;
  for(int group=0;group<2;++group){
    auto& entries=ranked[group];
    std::stable_sort(entries.begin(),entries.end(),[](const Ranked& a,const Ranked& b){return a.score>b.score;});
    const int cap=group==0?opt_.front_tracks:opt_.mono_tracks;
    int count=0;
    for(const auto& e:entries){
      if(count>=cap)break;
      const auto& [id,obs]=*e.entry;
      R A=R::Zero();V b=V::Zero();
      for(const auto& o:obs) {
        const auto& x=frames_[index(o.t)].x;const auto& c=cams_[o.pixel.camera];
        const V center=x.p+x.rot*c.p,ray=(x.rot*c.rot*c.ray(o.pixel.u,o.pixel.v)).normalized();
        const R Q=R::Identity()-ray*ray.transpose();
        A+=Q;b+=Q*center;
      }
      Eigen::SelfAdjointEigenSolver<R> eig(A);
      if(eig.info()!=Eigen::Success||eig.eigenvalues()[0]<.00005*eig.eigenvalues()[2])continue;
      V point=A.ldlt().solve(b);
      // Robust point-only refinement (not a separate observation). Reject
      // invalid/weak triangulation rather than fabricating depth.
      bool good=point.allFinite();std::vector<double> errors;
      for(int k=0;k<4&&good;++k) {
        A.setZero();b.setZero();errors.clear();
        for(const auto& o:obs) {
          const auto& x=frames_[index(o.t)].x;const int c=o.pixel.camera;
          const double sig=c==2?noise_.mono_sigma:noise_.pixel_sigma;
          Eigen::Vector2d u;Eigen::Matrix<double,2,3> J;
          if(!project(x,cams_[c],point,u,nullptr,&J)){good=false;break;}
          const Eigen::Vector2d r=(u-Eigen::Vector2d(o.pixel.u,o.pixel.v))/sig;J/=sig;
          const double w=weight(r.norm());errors.push_back(r.norm());A+=w*J.transpose()*J;b+=w*J.transpose()*r;
        }
        if(!good)break;
        Eigen::LDLT<R> ldlt(A);
        if(ldlt.info()!=Eigen::Success||!ldlt.isPositive()){good=false;break;}
        if(k!=3)point-=ldlt.solve(b);
        if(!point.allFinite())good=false;
      }
      if(!good||errors.empty())continue;
      std::sort(errors.begin(),errors.end());
      if(errors[errors.size()/2]>6.||errors.back()>40.)continue;
      result.push_back({id,point,obs});++count;
    }
  }
  return result;
}
bool Window::linearize(const std::vector<Feature>& features,M& H,D& b,double& cost,
                       std::vector<PointBlock>* points,bool marginal) const {
  const int n=int(frames_.size())*15;
  H=M::Zero(n,n);b=D::Zero(n);cost=0.;
  // Frozen marginalization reference; transport rotation tangent on each
  // evaluation instead of treating different local rotation charts as equal.
  const int pn=int(ref_.size())*15;
  D d(pn);M T=M::Identity(pn,pn);
  for(size_t i=0;i<ref_.size();++i) {
    const State& x=frames_[i].x;d.segment<15>(15*i)=difference(ref_[i],x);
    T.block<3,3>(15*i,15*i)=inverseRightJacobian(d.segment<3>(15*i));
  }
  cost+=.5*d.dot(Hprior_*d)+bprior_.dot(d);
  H.topLeftCorner(pn,pn)=T.transpose()*Hprior_*T;
  b.head(pn)=T.transpose()*(Hprior_*d+bprior_);
  const size_t nf=marginal?std::min(size_t(1),imu_.size()):imu_.size();
  for(size_t i=0;i<nf;++i) {
    const auto& f=imu_[i];const State& a=frames_[i].x,&z=frames_[i+1].x;
    Eigen::Matrix<double,15,30> J;
    const Vec15 r=f.linearize(a,z,J);
    H.block(15*i,15*i,30,30)+=J.transpose()*J;b.segment(15*i,30)+=J.transpose()*r;
    cost+=.5*r.squaredNorm();
  }
  // Finite and robust physical motion priors only. No raw gyro or visual
  // residual is added a second time. A relative rotation is yaw-gauge invariant.
  for(size_t j=0;j<rest_.size();++j) {
    if(rest_[j].zero_velocity&&(!marginal||j==0)) {
      constexpr double sigma=.05;
      const V r=frames_[j].x.v/sigma;const double w=weight(r.norm());
      H.block<3,3>(15*j+6,15*j+6).diagonal().array()+=w/(sigma*sigma);
      b.segment<3>(15*j+6)+=w*r/sigma;cost+=robustCost(r.norm());
    }
    if(rest_[j].rotation_from<0)continue;
    const int i=index(rest_[j].rotation_from);
    if(i<0||i>=int(j))return false;
    if(marginal&&i!=0)continue;
    constexpr double sigma=.002;
    R A,B;const V r=restRotation(frames_[i].x,frames_[j].x,&A,&B)/sigma;
    A/=sigma;B/=sigma;const double w=weight(r.norm());
    H.block<3,3>(15*i,15*i)+=w*A.transpose()*A;
    H.block<3,3>(15*j,15*j)+=w*B.transpose()*B;
    H.block<3,3>(15*i,15*j)+=w*A.transpose()*B;
    H.block<3,3>(15*j,15*i)+=w*B.transpose()*A;
    b.segment<3>(15*i)+=w*A.transpose()*r;b.segment<3>(15*j)+=w*B.transpose()*r;
    cost+=robustCost(r.norm());
  }
  if(points)points->clear();
  for(const auto& f:features) {
    if(marginal&&f.obs.front().t!=frames_.front().t)continue;
    R A=R::Zero();V g=V::Zero();M C=M::Zero(n,3);
    for(const auto& o:f.obs) {
      const int i=index(o.t),c=o.pixel.camera;
      const double sigma=c==2?noise_.mono_sigma:noise_.pixel_sigma;
      Eigen::Vector2d u;Eigen::Matrix<double,2,15> Jx;Eigen::Matrix<double,2,3> Jp;
      if(i<0||!project(frames_[i].x,cams_[c],f.point,u,&Jx,&Jp))return false;
      const Eigen::Vector2d r=(u-Eigen::Vector2d(o.pixel.u,o.pixel.v))/sigma;
      Jx/=sigma;Jp/=sigma;
      const double w=weight(r.norm());
      H.block<15,15>(15*i,15*i)+=w*Jx.transpose()*Jx;
      b.segment<15>(15*i)+=w*Jx.transpose()*r;
      C.block<15,3>(15*i,0)+=w*Jx.transpose()*Jp;
      A+=w*Jp.transpose()*Jp;g+=w*Jp.transpose()*r;cost+=robustCost(r.norm());
    }
    Eigen::LDLT<R> ldlt(A);
    if(ldlt.info()!=Eigen::Success||!ldlt.isPositive()||ldlt.vectorD().minCoeff()<1e-9)return false;
    const R inv=ldlt.solve(R::Identity());
    H.noalias()-=C*inv*C.transpose();b.noalias()-=C*inv*g;
    if(points)points->push_back({inv,g,std::move(C)});
  }
  H=(.5*(H+H.transpose())).eval();
  return H.allFinite()&&b.allFinite()&&std::isfinite(cost);
}
bool Window::marginalize(const std::vector<Feature>& features,Report& report) {
  M H;D b;double cost;
  if(!linearize(features,H,b,cost,nullptr,true))return false;
  const int n=int(H.rows())-15;
  Eigen::LDLT<Mat15> ldlt(H.topLeftCorner<15,15>());
  if(ldlt.info()!=Eigen::Success||!ldlt.isPositive()||ldlt.vectorD().minCoeff()<=0)return false;
  const M C=H.topRightCorner(15,n);
  M S=H.bottomRightCorner(n,n)-C.transpose()*ldlt.solve(C);
  D g=b.tail(n)-C.transpose()*ldlt.solve(b.head(15));
  S=(.5*(S+S.transpose())).eval();
  Eigen::SelfAdjointEigenSolver<M> eig(S);
  if(eig.info()!=Eigen::Success||!g.allFinite())return false;
  // No LM damping gets into the prior. Remove only numerical null modes.
  D val=eig.eigenvalues(),gb=eig.eigenvectors().transpose()*g;
  const double tol=std::max(1e-9,val.maxCoeff()*1e-12);
  if(val.minCoeff()<-std::max(1e-6,val.maxCoeff()*1e-9))return false;
  for(int i=0;i<val.size();++i)if(val[i]<tol){val[i]=0;gb[i]=0;}
  Hprior_=eig.eigenvectors()*val.asDiagonal()*eig.eigenvectors().transpose();
  Hprior_=(.5*(Hprior_+Hprior_.transpose())).eval();bprior_=eig.eigenvectors()*gb;
  // All observations of a selected feature touching the removed frame have
  // entered the Schur prior. Retire the entire segment, not just its oldest
  // pixel, so surviving observations cannot be counted a second time.
  for(const auto& f:features) if(f.obs.front().t==frames_.front().t) {
    report.consumed+=int(f.obs.size());obs_.erase(f.id);
  }
  const double old=frames_.front().t;
  for(auto it=obs_.begin();it!=obs_.end();) {
    auto& v=it->second;
    v.erase(std::remove_if(v.begin(),v.end(),[&](const Observation& o){return o.t==old;}),v.end());
    if(v.empty())it=obs_.erase(it);else ++it;
  }
  // A relative rest edge touching the discarded frame is already in the
  // prior. Do not reapply it on subsequent optimizations/marginalizations.
  for(auto& r:rest_)if(r.rotation_from==old)r.rotation_from=-1.;
  rest_.pop_front();
  frames_.pop_front();imu_.pop_front();imu_samples_.pop_front();ref_.clear();
  for(const auto& f:frames_)ref_.push_back(f.x);
  ++report.marginalized;return true;
}
bool Window::add(double t,const std::vector<Step>& samples,const std::vector<Pixel>& pixels,Report& report,const RestConstraint& rest) {
  using Clock=std::chrono::steady_clock;const auto begin=Clock::now();report={};
  if(frames_.empty()||pixels.size()>512||!(t>frames_.back().t)||t-frames_.back().t>.5)return false;
  if(!std::isfinite(rest.rotation_from)||(rest.rotation_from>=0&&
     (!rest.zero_velocity||index(rest.rotation_from)<0||t-rest.rotation_from<.15||
      t-rest.rotation_from>.4)))return false;
  std::set<std::pair<uint64_t,int>> keys;
  for(const auto& p:pixels)if(p.camera<0||p.camera>2||p.id==0||
     !std::isfinite(p.u)||!std::isfinite(p.v)||!keys.insert({p.id,p.camera}).second||
     cams_[p.camera].fx<=0||cams_[p.camera].fy<=0)return false;
  const State from=frames_.back().x;Preintegrated im;
  if(!im.integrate(samples,from.bg,from.ba,noise_)||
     std::abs(im.dt-(t-frames_.back().t))>1e-6)return false;
  frames_.push_back({t,im.predict(from)});rest_.push_back(rest);
  report.zupt=rest.zero_velocity;report.still_rotation=rest.rotation_from>=0;imu_.push_back(im);imu_samples_.push_back(samples);
  for(const auto& p:pixels)obs_[p.id].push_back({t,p});
  auto f=candidates();M H;D b;double cost;std::vector<PointBlock> point;
  if(!linearize(f,H,b,cost,&point))return false;
  report.cost_before=cost;
  double lambda=1e-4;
  for(int iter=0;iter<opt_.iterations;++iter) {
    M damp=H;damp.diagonal().array()+=lambda*H.diagonal().cwiseAbs().array().max(1.);
    Eigen::LDLT<M> ldlt(damp);
    if(ldlt.info()!=Eigen::Success||!ldlt.isPositive()){lambda*=10;continue;}
    const D dx=-ldlt.solve(b);
    if(!dx.allFinite())return false;
    const auto old=frames_;auto trial=f;
    for(size_t i=0;i<frames_.size();++i)retract(frames_[i].x,dx.segment<15>(15*i));
    for(size_t i=0;i<f.size();++i)
      trial[i].point-=point[i].A*(point[i].b+point[i].C.transpose()*dx);
    M nextH;D nextb;double nextcost;std::vector<PointBlock> nextpoint;
    const bool valid=std::all_of(frames_.begin(),frames_.end(),[](const Frame& z){return finiteState(z.x);});
    if(valid&&linearize(trial,nextH,nextb,nextcost,&nextpoint)&&nextcost<=cost+1e-9) {
      const double improvement=cost-nextcost;cost=nextcost;
      H=std::move(nextH);b=std::move(nextb);point=std::move(nextpoint);f=std::move(trial);
      ++report.steps;lambda=std::max(1e-8,lambda*.3);
      if(dx.norm()<1e-6||improvement<1e-7)break;
    } else {frames_=old;lambda*=10;}
  }
  report.cost_after=cost;
  // Repropagate only active intervals at their updated starting bias.
  // Marginalized factors remain frozen in the prior; no IMU reused as a
  // second constraint. LM before/after costs refer to the same preintegration.
  for(size_t i=0;i<imu_.size();++i) {
    const auto& x=frames_[i].x;
    if((x.bg-imu_[i].bg).norm()>.01||(x.ba-imu_[i].ba).norm()>.1) {
      if(!imu_[i].integrate(imu_samples_[i],x.bg,x.ba,noise_))return false;
      ++report.repropagated;
    }
  }
  for(const auto& x:f) {
    if(x.obs.front().pixel.camera==2)++report.mono_tracks;
    if(x.obs.back().t==t)++report.current_tracks;
    bool l=false,r=false;for(const auto& o:x.obs){l|=o.pixel.camera==0;r|=o.pixel.camera==1;}
    if(l&&r)++report.stereo_tracks;
  }
  report.tracks=int(f.size());
  if(frames_.size()>size_t(opt_.window)&&!marginalize(f,report))return false;
  report.accepted=true;
  report.solve_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
  return true;
}
}
