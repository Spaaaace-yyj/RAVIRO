// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <random>
#include <vector>

namespace raviro::p28 {
enum class DistanceModel {Axial,Radial};
struct TofGeometryOptions {
  DistanceModel model=DistanceModel::Axial;
  double fov_x=45.,fov_y=45.,min_range=.05,max_range=3.,scale=1.,offset=0.;
  double inlier_m=.03,max_rms_m=.018,coverage=.55;
  bool flip_u=false,flip_v=false,transpose=false;
  std::array<double,4> K{}; // fx fy cx cy, optional
  int calibration_size=0;
};
struct TofPlane {
  double stamp=0.,distance=0.,rms=0.;
  Eigen::Vector3d normal=Eigen::Vector3d::Zero(); // toward surface: n dot p = distance > 0
  size_t valid=0,inliers=0;
  Eigen::Vector3d closest()const{return normal*distance;}
};
inline bool valid_geometry(const TofGeometryOptions& o) {
  const auto f=[](double v){return std::isfinite(v);};
  if(!f(o.fov_x)||!f(o.fov_y)||o.fov_x<=0||o.fov_x>=120||o.fov_y<=0||o.fov_y>=120||
     !f(o.min_range)||!f(o.max_range)||o.min_range<=0||o.max_range<=o.min_range||
     !f(o.scale)||o.scale<=0||!f(o.offset)||!f(o.inlier_m)||o.inlier_m<=0||
     !f(o.max_rms_m)||o.max_rms_m<=0||o.max_rms_m>o.inlier_m||
     !f(o.coverage)||o.coverage<.5||o.coverage>1.)return false;
  if(o.calibration_size==0)return true;
  return (o.calibration_size==4||o.calibration_size==8)&&
     f(o.K[0])&&f(o.K[1])&&f(o.K[2])&&f(o.K[3])&&o.K[0]>0&&o.K[1]>0&&
     o.K[2]>=0&&o.K[3]>=0&&o.K[2]<o.calibration_size&&o.K[3]<o.calibration_size;
}
inline Eigen::Vector3d ray(int u,int v,int n,const TofGeometryOptions& o) {
  if(o.transpose)std::swap(u,v);
  if(o.flip_u)u=n-1-u;
  if(o.flip_v)v=n-1-v;
  constexpr double pi=3.141592653589793;
  const double fx=o.calibration_size?o.K[0]:(.5*n)/std::tan(.5*o.fov_x*pi/180.),
               fy=o.calibration_size?o.K[1]:(.5*n)/std::tan(.5*o.fov_y*pi/180.),
               cx=o.calibration_size?o.K[2]:.5*(n-1),cy=o.calibration_size?o.K[3]:.5*(n-1);
  Eigen::Vector3d r((u-cx)/fx,(v-cy)/fy,1.);
  if(o.model==DistanceModel::Radial)r.normalize();
  return r;
}
// No native ROS or driver dependency. Decode standard 32FC1 including stride,
// endian and NaNs. Driver already rejects status !=0 in this image.
inline std::optional<std::vector<float>> decode_depth(const std::vector<uint8_t>& data,
    int width,int height,size_t step,bool bigendian) {
  if((width!=4&&width!=8)||height!=width||step<size_t(width)*4||
     step>data.size()/size_t(height))return {};
  std::vector<float> result;result.reserve(width*height);
  for(int v=0;v<height;++v)for(int u=0;u<width;++u){
    const auto* p=data.data()+v*step+4*u;
    uint32_t bits=0;
    for(int i=0;i<4;++i)bits|=uint32_t(p[i])<<(8*(bigendian?3-i:i));
    float x;std::memcpy(&x,&bits,4);result.push_back(x);
  }
  return result;
}
inline std::optional<TofPlane> fit_plane(double stamp,int n,const std::vector<float>& depth,
    const TofGeometryOptions& o) {
  if(!valid_geometry(o)||!std::isfinite(stamp)||(n!=4&&n!=8)||depth.size()!=size_t(n*n)||
     (o.calibration_size&&o.calibration_size!=n))return {};
  std::vector<Eigen::Vector3d> p;std::vector<int> q;
  for(int v=0;v<n;++v)for(int u=0;u<n;++u){
    double d=depth[v*n+u];if(!std::isfinite(d)||d<=0)continue;
    d=o.scale*d+o.offset;if(d<o.min_range||d>o.max_range)continue;
    p.push_back(d*ray(u,v,n,o));q.push_back((u>=n/2?1:0)+(v>=n/2?2:0));
  }
  const size_t required=std::max<size_t>(6,size_t(std::ceil(o.coverage*n*n)));
  if(p.size()<required)return {};
  std::mt19937 rng(42);std::uniform_int_distribution<size_t> pick(0,p.size()-1);
  std::vector<size_t> best;double best_error=INFINITY;
  // Deterministic bounded RANSAC; fit one plane only, no independent use of
  // its 64 correlated zone measurements as 64 height updates.
  auto inliers=[&](const Eigen::Vector3d& norm,double d) {
    std::vector<size_t> ids;double sq=0.;
    for(size_t i=0;i<p.size();++i){double e=norm.dot(p[i])-d;
      if(std::abs(e)<=o.inlier_m){ids.push_back(i);sq+=e*e;}}
    return std::make_pair(ids,sq);
  };
  for(int k=0;k<96;++k) {
    size_t a=pick(rng),b=pick(rng),c=pick(rng);
    Eigen::Vector3d norm=(p[b]-p[a]).cross(p[c]-p[a]);
    if(norm.norm()<1e-6)continue;
    norm.normalize();auto [ids,err]=inliers(norm,norm.dot(p[a]));
    if(ids.size()>best.size()||(ids.size()==best.size()&&err<best_error)){best=std::move(ids);best_error=err;}
  }
  if(best.size()<required)return {};
  Eigen::Vector3d norm,center;double d=0.;
  for(int pass=0;pass<2;++pass){
    center.setZero();for(size_t i:best)center+=p[i];center/=best.size();
    Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();
    for(size_t i:best){Eigen::Vector3d x=p[i]-center;cov+=x*x.transpose();}
    cov/=best.size();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
    if(eig.info()!=Eigen::Success||eig.eigenvalues()[1]<1e-6)return {};
    norm=eig.eigenvectors().col(0);d=norm.dot(center);
    if(d<0){norm=-norm;d=-d;}
    auto [ids,err]=inliers(norm,d);best=std::move(ids);best_error=err;
    if(best.size()<required)return {};
  }
  unsigned quadrants=0;for(size_t i:best)quadrants|=1u<<q[i];
  int covered=0;for(int i=0;i<4;++i)if(quadrants&(1u<<i))++covered;
  double rms=std::sqrt(best_error/best.size());
  if(covered<3||!std::isfinite(d)||d<=0||!std::isfinite(rms)||rms>o.max_rms_m)return {};
  return TofPlane{stamp,d,rms,norm,p.size(),best.size()};
}
inline Eigen::Matrix3d skew(const Eigen::Vector3d& p) {
  Eigen::Matrix3d s;s<<0.,-p.z(),p.y(),p.z(),0.,-p.x(),-p.y(),p.x(),0.;return s;
}
// OpenVINS JPL left perturbation: R_GI' = Exp(-delta theta) R_GI.
// q_I is a measured point expressed in IMU. The unknown ground height
// h is itself a stochastic state; residual is -(p_G.z+...-h).
inline double world_height(const Eigen::Matrix3d& R_GI,const Eigen::Vector3d& p_G,
    const Eigen::Vector3d& q_I) {
  return p_G.z()+(R_GI.transpose()*q_I).z();
}
inline Eigen::Matrix<double,1,6> height_jacobian(const Eigen::Matrix3d& R_GI,
    const Eigen::Vector3d& q_I) {
  Eigen::Matrix<double,1,6> H=Eigen::Matrix<double,1,6>::Zero();
  H.head<3>()=-Eigen::Vector3d::UnitZ().transpose()*R_GI.transpose()*skew(q_I);
  H(5)=1.;return H;
}
// Single-worker queue with bounded storage and monotonically consumed stamps.
// Each ToF frame can be matched at most once to one native camera epoch.
class TofQueue {
 public:
  explicit TofQueue(size_t limit=32):limit_(std::max<size_t>(1,limit)){}
  bool push(TofPlane value){
    if(!std::isfinite(value.stamp)||value.stamp<=last_consumed_||
       std::any_of(q_.begin(),q_.end(),[&](const auto& p){return p.stamp==value.stamp;})){++duplicates;return false;}
    q_.insert(std::upper_bound(q_.begin(),q_.end(),value.stamp,[](double t,const auto& p){return t<p.stamp;}),value);
    if(q_.size()>limit_){last_consumed_=std::max(last_consumed_,q_.front().stamp);q_.erase(q_.begin());++overflow;}
    return true;
  }
  std::optional<TofPlane> match(double camera,double tolerance,double imu_watermark) {
    while(!q_.empty()&&q_.front().stamp<camera-tolerance){
      last_consumed_=q_.front().stamp;q_.erase(q_.begin());++stale;
    }
    size_t best=q_.size();double delta=tolerance+1e-12;
    for(size_t i=0;i<q_.size();++i){
      if(q_[i].stamp>camera+tolerance||q_[i].stamp>imu_watermark)break;
      double d=std::abs(q_[i].stamp-camera);if(d<delta){delta=d;best=i;}
    }
    if(best==q_.size())return {};
    TofPlane p=q_[best];last_consumed_=p.stamp;stale+=best;
    q_.erase(q_.begin(),q_.begin()+best+1);++matched;return p;
  }
  size_t size()const{return q_.size();}
  size_t duplicates=0,overflow=0,stale=0,matched=0;
 private:
  size_t limit_;double last_consumed_=-INFINITY;
  std::vector<TofPlane> q_;
};
} // namespace raviro::p28
