#pragma once
#include "p27.hpp"
#include <limits>
namespace raviro::p27 {
// Independent, conservative stationary hypothesis from BOTH front cameras and
// raw IMU. No filter posterior, map point, or commanded stop is consulted.
// Image displacements use a normalized equivalent 400px focal length.
class StationaryDetector {
  struct Sample {double t; V g,a;};
  struct Stereo {double t; std::array<std::map<uint64_t,Eigen::Vector2d>,2> uv;};
  std::deque<Sample> imu_;
  std::deque<Stereo> history_;
  double since_=-1,last_good_=-1;
  const Noise noise_;
  const std::array<Camera,3> cams_;
  void interrupt(){since_=last_good_=-1;}
  bool inertiallyQuiet(double t) const {
    if(imu_.size()<20||t-imu_.back().t>noise_.max_gap||
       t-imu_.front().t<.35)return false;
    V g=V::Zero(),a=V::Zero(),g2=V::Zero(),a2=V::Zero();
    int n=0;
    for(const auto& s:imu_)if(s.t<=t&&s.t>=t-.42) {
      g+=s.g;a+=s.a;g2+=s.g.cwiseAbs2();a2+=s.a.cwiseAbs2();++n;
    }
    if(n<20)return false;
    g/=n;a/=n;g2/=n;a2/=n;
    return g.norm()<.025&&std::abs(a.norm()-9.81)<.35&&
      (g2-g.cwiseAbs2()).cwiseMax(0.).sum()<.05*.05&&
      (a2-a.cwiseAbs2()).cwiseMax(0.).sum()<.25*.25;
  }
  bool depth(const Eigen::Vector2d& l,const Eigen::Vector2d& r) const {
    const V d0=(cams_[0].rot*V(l.x(),l.y(),1)).normalized();
    const V d1=(cams_[1].rot*V(r.x(),r.y(),1)).normalized();
    const V b=cams_[1].p-cams_[0].p;
    const double cos=d0.dot(d1),det=1-cos*cos;
    if(!(det>1e-6))return false;
    const double z0=(d0.dot(b)-cos*d1.dot(b))/det;
    const double z1=(cos*d0.dot(b)-d1.dot(b))/det;
    return z0>.15&&z0<10&&z1>.15&&z1<10&&
      (z0*d0-z1*d1-b).norm()<.025;
  }
  bool visuallyQuiet(const Stereo& old,const Stereo& now) const {
    std::array<std::vector<double>,2> displacements;
    Eigen::Vector2d lo=Eigen::Vector2d::Constant(std::numeric_limits<double>::infinity()),hi=-lo;
    int metric=0;
    for(const auto& [id,l]:now.uv[0]) {
      const auto r=now.uv[1].find(id),ol=old.uv[0].find(id),orr=old.uv[1].find(id);
      if(r==now.uv[1].end()||ol==old.uv[0].end()||orr==old.uv[1].end()||
         !depth(l,r->second)||!depth(ol->second,orr->second))continue;
      ++metric;lo=lo.cwiseMin(l);hi=hi.cwiseMax(l);
      displacements[0].push_back(400*(l-ol->second).norm());
      displacements[1].push_back(400*(r->second-orr->second).norm());
    }
    if(metric<12||(hi-lo).x()<.25||(hi-lo).y()<.15)return false;
    // Both eyes independently agree, so missing right images or a static
    // foreground patch cannot supply a stationary hypothesis by themselves.
    for(auto& d:displacements) {
      std::sort(d.begin(),d.end());
      if(d[d.size()/2]>=1.5||d[(d.size()-1)*4/5]>=3.)return false;
    }
    return true;
  }
public:
  StationaryDetector(const Noise& n,const std::array<Camera,3>& c):noise_(n),cams_(c){}
  void imu(double t,const V& g,const V& a) {
    if(!std::isfinite(t)||!g.allFinite()||!a.allFinite()||
       g.cwiseAbs().maxCoeff()>=.995*noise_.gyro_limit||
       a.cwiseAbs().maxCoeff()>=.995*noise_.accel_limit) {
      imu_.clear();history_.clear();interrupt();return;
    }
    if(!imu_.empty()&&(!(t>imu_.back().t)||t-imu_.back().t>noise_.max_gap)){
      imu_.clear();history_.clear();interrupt();
    }
    imu_.push_back({t,g,a});
    while(imu_.size()>256||t-imu_.front().t>.42)imu_.pop_front();
    // Gross motion/impact invalidates the continuity immediately rather than
    // waiting for the next image or the window mean.
    if(g.norm()>.12||std::abs(a.norm()-9.81)>.8)interrupt();
  }
  bool observe(double t,unsigned mask,const std::vector<Pixel>& pixels) {
    if(!(mask&3))return false; // a down-only event cannot create a constraint
    if((mask&3)!=3||!std::isfinite(t)||cams_[0].fx<=0||cams_[1].fx<=0||
       cams_[0].fy<=0||cams_[1].fy<=0||pixels.size()>512||
       (!history_.empty()&&(!(t>history_.back().t)||t-history_.back().t>.12))){
      history_.clear();interrupt();return false;
    }
    Stereo now;now.t=t;
    for(const auto& p:pixels)if(p.camera==0||p.camera==1) {
      if(!p.id||!std::isfinite(p.u)||!std::isfinite(p.v)||
         !now.uv[p.camera].emplace(p.id,cams_[p.camera].ray(p.u,p.v).head<2>()).second){
        history_.clear();interrupt();return false;
      }
    }
    while(history_.size()>1&&t-history_[1].t>=.25)history_.pop_front();
    const bool good=!history_.empty()&&t-history_.front().t>=.22&&
      t-history_.front().t<=.36&&inertiallyQuiet(t)&&visuallyQuiet(history_.front(),now);
    history_.push_back(std::move(now));
    while(history_.size()>16)history_.pop_front();
    if(!good){interrupt();return false;}
    if(since_<0||last_good_<0||t-last_good_>.10)since_=t;
    last_good_=t;
    return t-since_>=.25;
  }
  double since()const{return since_;}
};
}
