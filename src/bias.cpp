#include "raviro.hpp"
#include <algorithm>
#include <cmath>
namespace raviro {
namespace {
double median(std::vector<double> v) {
  if(v.empty()) return 0.;
  const size_t m=v.size()/2;
  std::nth_element(v.begin(),v.begin()+m,v.end());
  return v[m];
}
}
void GyroGuard::push(double t,const V &g,const V &a,const Config &c) {
  if (!g.allFinite() || !a.allFinite() ||
      g.cwiseAbs().maxCoeff()>=.995*c.gyro_limit ||
      a.cwiseAbs().maxCoeff()>=.995*c.accel_limit ||
      (!samples.empty() && (t<=samples.back().t || t-samples.back().t>.05))) {
    samples.clear(); evidence.clear();quiet_rotations.clear();confirmed=false;
    still_since=still_last=-1.;
    return;
  }
  samples.push_back({t,g,a});
  while(samples.size()>2 && t-samples.front().t>std::max(1.3,c.init_duration+.10))
    samples.pop_front();
}
bool GyroGuard::stationary(double t,double duration,V &mean,V &acc) const {
  mean.setZero();acc.setZero();
  if(samples.size()<20 || t-samples.back().t>.025 ||
     samples.front().t>t-duration+.015) return false;
  auto first=std::lower_bound(samples.begin(),samples.end(),t-duration,
    [](const GyroReading &s,double x){return s.t<x;});
  double n=0.,gs=0.,as=0.;
  for(auto it=first;it!=samples.end();++it) {
    mean+=it->g;acc+=it->a;gs+=it->g.squaredNorm();as+=it->a.squaredNorm();++n;
  }
  if(n<20) return false;
  mean/=n;acc/=n;
  return mean.norm()<.035 && std::abs(acc.norm()-9.81)<.22 &&
         gs/n-mean.squaredNorm()<.055*.055 &&
         as/n-acc.squaredNorm()<.28*.28;
}
bool GyroGuard::integrate(double from,double to,const V &bias,R &delta,R &J) const {
  delta.setIdentity();J.setZero();
  if(samples.size()<2 || from<samples.front().t || from>=to ||
     to-from>.25 || to-samples.back().t>.025) return false;
  auto it=std::upper_bound(samples.begin(),samples.end(),from,
    [](double t,const GyroReading &s){return t<s.t;});
  if(it==samples.begin())return false;
  --it;
  double now=from;
  while(now<to-1e-10) {
    auto next=std::next(it);
    const double stop=next==samples.end()?to:std::min(to,next->t);
    const double h=stop-now;
    if(h<=0. || h>.05)return false;
    V g=it->g;
    // Interpolate between available neighbouring readings. No future sample
    // beyond the current camera event is assumed.
    if(next!=samples.end()) {
      const double u=(.5*(now+stop)-it->t)/(next->t-it->t);
      g=(1-u)*it->g+u*next->g;
    }
    const V phi=(g-bias)*h;
    const R U=expSO3(phi);
    J=U.transpose()*J-h*jr(phi);
    delta*=U; now=stop;
    if(next!=samples.end() && now>=next->t-1e-10) it=next;
  }
  return true;
}
void GyroGuard::observe(const RotationEvidence &v,const Config &c) {
  const double t=v.to,dt=v.to-v.from;
  // A verified low-image-motion interval AND quiet rolling IMU. Require
  // repeated evidence and immediately leave on an occlusion/motion/gap.
  V g,a;
  bool quiet=v.valid && v.matches>=20 && v.flow>=0. && v.flow<1.2 &&
             dt>0. && v.translation/dt<.12 &&
             Eigen::AngleAxisd(v.delta).angle()/dt<.10 &&
             stationary(t,.7,g,a);
  if(quiet) {
    if(still_since<0 || t-still_last>.15 || std::abs(v.from-still_last)>1e-5) {
      still_since=v.from;quiet_rotations.clear();
    }
    quiet_rotations.push_back(v);
    while(quiet_rotations.size()>1 && t-quiet_rotations.front().from>.95)
      quiet_rotations.pop_front();
    still_last=t;
  } else { still_since=still_last=-1.;quiet_rotations.clear(); }
  // Geometry is ONLY a corroborating signal, not another EKF observation.
  // Allow slow bias learning from robust short preintegrated rotations.
  R raw,J;
  while(!evidence.empty() && t-evidence.front().t>4.) evidence.pop_front();
  if(v.valid && dt>=.025 && dt<=.20 && v.inliers>=20 &&
     v.reprojection<1.25 && Eigen::AngleAxisd(v.delta).angle()/dt<1.0 &&
     v.translation/dt<1.0 && integrate(v.from,t,anchor,raw,J)) {
    Eigen::AngleAxisd err(raw.transpose()*v.delta);
    V change=J.fullPivLu().solve(err.axis()*err.angle());
    // Gross model/calibration disagreement is not credible rate bias.
    if(change.allFinite() && change.norm()<.10)
      evidence.push_back({t,anchor+change});
  }
  confirmed=evidence.size()>=20 && evidence.back().t-evidence.front().t>=1.5 &&
            t-evidence.back().t<.25;
  if(confirmed) for(int j=0;j<3;++j) {
    std::vector<double> a,d,early,late;
    for(size_t i=0;i<evidence.size();++i) {
      const double b=evidence[i].candidate[j];
      a.push_back(b);
      (i<evidence.size()/2?early:late).push_back(b);
    }
    candidate[j]=median(a);
    for(double x:a)d.push_back(std::abs(x-candidate[j]));
    // Correlated pair estimates: pessimistic effective sample count.
    uncertainty[j]=std::max(.0007,1.4826*median(d)/std::sqrt(std::max(1.,a.size()/4.)));
    const double b1=median(early)-anchor[j], b2=median(late)-anchor[j];
    // Both halves must independently support the same sign of change.
    if(b1*b2<=0. || std::min(std::abs(b1),std::abs(b2))<2.*uncertainty[j])
      uncertainty[j]=1.;
  }
  // A new stationary calibration supersedes old dynamic evidence.
  if(staticReady(t)) { evidence.clear();confirmed=false; }
}
bool GyroGuard::staticReady(double t) const {
  if(still_since<0. || quiet_rotations.empty() ||
     still_last-quiet_rotations.front().from<.65 ||
     t-still_last< -1e-7 || t-still_last>=.10)return false;
  R delta=R::Identity();
  for(const auto &q:quiet_rotations)delta*=q.delta;
  // Reject sustained slow rotation even if individual frames are subpixel.
  return Eigen::AngleAxisd(delta).angle()<.008;
}
V GyroGuard::gain(const V &bias,const V &delta,const Config &c) const {
  V gain=V::Constant(c.visual_gyro_bias_gain);
  if(!calibrated) return gain;
  for(int j=0;j<3;++j) {
    double lo=anchor[j]-c.gyro_bias_guard_band, hi=anchor[j]+c.gyro_bias_guard_band;
    // Expand the region only in the direction actually corroborated by the
    // robust PnP/IMU bias interval; never contract over a current estimate.
    if(confirmed && uncertainty[j]<.006) {
      const double diff=candidate[j]-anchor[j];
      if(diff>2.5*uncertainty[j])
        hi=std::max(hi,std::min(anchor[j]+.002,candidate[j]+uncertainty[j]));
      if(diff< -2.5*uncertainty[j])
        lo=std::min(lo,std::max(anchor[j]-.002,candidate[j]-uncertainty[j]));
    }
    double d=delta[j];
    if(d>0.) gain[j]=std::min(gain[j],std::max(0.,hi-bias[j])/d);
    else if(d<0.) gain[j]=std::min(gain[j],std::max(0.,bias[j]-lo)/(-d));
  }
  return gain;
}
V Estimator::visualBiasGain(const Estimate &state,const D &delta) const {
  if(!cfg.gyro_bias_guard) return V::Constant(cfg.visual_gyro_bias_gain);
  // Impacts/invalid gyro: do not learn long-term calibration from a rail
  // or poorly constrained transient, while pose/rate updates remain active.
  if((state.input_mask&7)!=7 || state.jump.size() || t-stats.event<.15 ||
     gyro_guard.staticReady(t))
    return V::Zero();
  return gyro_guard.gain(state.x.bg,delta.segment<3>(15),cfg);
}
bool Estimator::visualUpdate(Estimate &s,const M &H,const D &r,double sigma,double *nis) {
  if(!H.rows()) return false;
  if(!cfg.gyro_bias_guard) {
    s.update(H,r,sigma,cfg.visual_gyro_bias_gain,cfg.gauge_reset_landmarks);
    return true;
  }
  const M C=s.P*H.transpose();
  M S=H*C;S.diagonal().array()+=sigma*sigma;
  Eigen::LDLT<M> solve(S);
  if(!solve.isPositive())return false;
  if(nis) *nis=r.dot(solve.solve(r));
  M KT=solve.solve(C.transpose());
  D dx=KT.transpose()*r;
  const V gain=visualBiasGain(s,dx);
  s.limitGyroBiasDelta(dx,gain);
  if(!dx.allFinite())return false;
  s.P.noalias()-=C*KT;
  s.limitGyroBiasGain(KT,S,gain,&s.P);
  s.P=((s.P+s.P.transpose())*.5).eval();
  s.correct(dx, true, cfg.gauge_reset_landmarks);
  return true;
}
} // namespace raviro
