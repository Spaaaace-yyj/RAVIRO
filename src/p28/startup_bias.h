// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <vector>

namespace raviro::p28 {
// An independent early static episode, NOT an additional observation of an
// IMU interval which has already propagated the filter. Used once, after a
// later native static initialization whose input interval is disjoint.
struct GyroPrior {
  double start=0., end=0.;
  Eigen::Vector3d mean=Eigen::Vector3d::Zero(), variance=Eigen::Vector3d::Zero();
  size_t samples=0;
  Eigen::Vector3d accel_mean=Eigen::Vector3d::Zero();
};
using Pixels=std::map<size_t,Eigen::Vector2d>;
using StereoPixels=std::array<Pixels,2>;
struct BiasPriorOptions {
  double window_sec=.9, search_sec=4., sigma_floor=.0007, age_sigma=.00015;
  double median_px=1., p90_px=2.5;
  size_t min_tracks=12;
  double camera_gap=.10, imu_gap=.04, endpoint_gap=INFINITY;
  bool require_shared_tracks=false;
  double gyro_mean_max=.025, gyro_rms_max=.055, gyro_peak_max=.18;
  double accel_rms_max=.30, accel_peak_max=.8, gravity_error=.25;
};
// Cumulative evidence counters, diagnostic only. No gate threshold is changed.
struct BiasEvidence {
  size_t stereo_frames=0,anchor_resets=0,time_gaps=0,track_reject=0,pixel_reject=0,
         imu_span_reject=0,imu_gap_reject=0,imu_motion_reject=0,imu_other_reject=0;
};
class StartupBias {
 public:
  explicit StartupBias(BiasPriorOptions o={}):o_(o){}
  void imu(double t,const Eigen::Vector3d& w,const Eigen::Vector3d& a) {
    if(done_||!std::isfinite(t)||!w.allFinite()||!a.allFinite())return;
    if(!std::isfinite(first_))first_=t;
    if(t-first_>o_.search_sec+.25){samples_.clear();done_=true;return;}
    if(!samples_.empty()&&t<=samples_.back().t)return;
    samples_.push_back({t,w,a});
    while(samples_.size()>4096||(!samples_.empty()&&samples_.front().t<t-o_.window_sec-.45))
      samples_.pop_front();
  }
  void front(double t,const StereoPixels& px,double gravity) {
    if(done_||!std::isfinite(first_)||!std::isfinite(t)||t<first_)return;
    if(t-first_>o_.search_sec){done_=true;samples_.clear();return;}
    ++evidence_.stereo_frames;
    // In addition to frame-to-frame quietness, compare against the original
    // anchor, so persistent slow translation is not treated as immobility.
    bool reset=!std::isfinite(anchor_t_);
    if(!reset&&(t<=last_t_||t-last_t_>o_.camera_gap)){
      ++evidence_.time_gaps;reset=true;
    }
    if(!reset)reset=!quiet(anchor_,px)||!quiet(last_,px);
    if(reset) {
      ++evidence_.anchor_resets;anchor_=px;last_=px;anchor_t_=last_t_=t;return;
    }
    last_=px;last_t_=t;
    if(t-anchor_t_<o_.window_sec)return;
    const double begin=t-o_.window_sec;
    std::vector<Imu> v;
    for(const auto& s:samples_)if(s.t>=begin&&s.t<=t&&(!o_.require_shared_tracks||s.t<t-1e-6))v.push_back(s);
    if(v.size()<30||v.back().t-v.front().t<o_.window_sec-.04||t-v.back().t>o_.endpoint_gap) {
      ++evidence_.imu_span_reject;anchor_=px;anchor_t_=t;return;
    }
    auto p=estimate(v,gravity);
    if(p){prior_=p;done_=true;samples_.clear();}
    else {anchor_=px;anchor_t_=t;}
  }
  const std::optional<GyroPrior>& prior()const{return prior_;}
  const BiasEvidence& evidence()const{return evidence_;}
  bool finished()const{return done_;}
  // Native static initialization selects <= init_window of IMU plus an
  // extra buffer. Require a deliberately larger exclusion margin. A dynamic
  // initializer or overlapping times must never apply this prior.
  static bool independent(const GyroPrior& p,double init_imu_t,double init_window,double max_age=60.) {
    double age=init_imu_t-p.end;
    return std::isfinite(age)&&std::isfinite(init_window)&&init_window>0&&
      age>2.*init_window+.25&&age<=max_age;
  }
  Eigen::Vector3d aged_variance(const GyroPrior& p,double current_t,double native_rw)const {
    const double age=std::max(0.,current_t-p.end);
    double rw=std::max(o_.age_sigma,native_rw);
    return p.variance.array()+age*rw*rw;
  }
 private:
  struct Imu {double t;Eigen::Vector3d w,a;};
  bool quiet(const StereoPixels& a,const StereoPixels& b){
    if(o_.require_shared_tracks){
      size_t shared=0;
      for(const auto& p:a[0])if(a[1].count(p.first)&&b[0].count(p.first)&&b[1].count(p.first))++shared;
      if(shared<o_.min_tracks){++evidence_.track_reject;return false;}
    }
    for(size_t cam=0;cam<2;++cam){
      std::vector<double> d;
      for(const auto& p:a[cam]) {
        auto it=b[cam].find(p.first);
        if(it!=b[cam].end()&&p.second.allFinite()&&it->second.allFinite())d.push_back((p.second-it->second).norm());
      }
      if(d.size()<o_.min_tracks||d.size()*2<std::max(a[cam].size(),b[cam].size())){++evidence_.track_reject;return false;}
      std::sort(d.begin(),d.end());
      if(d[d.size()/2]>o_.median_px||d[std::min(d.size()-1,size_t(.9*d.size()))]>o_.p90_px){++evidence_.pixel_reject;return false;}
    }
    return true;
  }
  std::optional<GyroPrior> estimate(const std::vector<Imu>& v,double gravity) {
    // Reject gaps, impacts, vibration and sustained angular rate. Average
    // time-weighted samples, and use sub-interval means to conservatively
    // approximate correlated sample uncertainty instead of 1/sqrt(N).
    Eigen::Vector3d w=Eigen::Vector3d::Zero(),a=w;
    double sum=0.;size_t n=v.size();
    for(size_t i=1;i<n;++i){
      double dt=v[i].t-v[i-1].t;
      if(!(dt>0&&dt<=o_.imu_gap)){++evidence_.imu_gap_reject;return {};}
      w+=dt*.5*(v[i-1].w+v[i].w);a+=dt*.5*(v[i-1].a+v[i].a);sum+=dt;
    }
    if(sum<=0){++evidence_.imu_other_reject;return {};}
    w/=sum;a/=sum;
    if(w.norm()>o_.gyro_mean_max||std::abs(a.norm()-gravity)>o_.gravity_error){++evidence_.imu_motion_reject;return {};}
    double wg=0.,ag=0.;
    std::array<Eigen::Vector3d,6> bm;
    std::array<size_t,6> count{};
    for(auto& b:bm)b.setZero();
    for(const auto& s:v) {
      if(s.w.norm()>o_.gyro_peak_max||(s.a-a).norm()>o_.accel_peak_max){++evidence_.imu_motion_reject;return {};}
      wg+=(s.w-w).squaredNorm();ag+=(s.a-a).squaredNorm();
      size_t b=std::min(size_t(5),size_t(6*(s.t-v.front().t)/sum));
      bm[b]+=s.w;++count[b];
    }
    if(std::sqrt(wg/n)>o_.gyro_rms_max||std::sqrt(ag/n)>o_.accel_rms_max){++evidence_.imu_motion_reject;return {};}
    Eigen::Vector3d vv=Eigen::Vector3d::Zero();size_t k=0;
    for(size_t i=0;i<bm.size();++i)if(count[i]){vv+=(bm[i]/count[i]-w).cwiseAbs2();++k;}
    if(k<4){++evidence_.imu_other_reject;return {};}
    vv/=double(k*(k-1));
    vv=vv.array().max(o_.sigma_floor*o_.sigma_floor);
    return GyroPrior{v.front().t,v.back().t,w,vv,n,a};
  }
  BiasPriorOptions o_;
  BiasEvidence evidence_;
  std::deque<Imu> samples_;
  StereoPixels anchor_,last_;
  double first_=NAN,anchor_t_=NAN,last_t_=NAN;
  bool done_=false;
  std::optional<GyroPrior> prior_;
};
} // namespace raviro::p28
