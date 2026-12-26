#pragma once
#include "raviro.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace raviro {
// Original implementation inspired by inverse-depth refinement in OpenVINS.
// No upstream implementation is copied. Retain all existing triangulation
// conditioning, cheirality and reprojection gates at the caller.
struct FeatureView {
  R Rwc;
  V origin;
  const Camera *camera;
  Eigen::Vector2d pixel;
};
// Angular baseline of fitted point, independent of apparent image motion
// (pure rotation / pixel noise do not supply translation parallax).  Compare
// against calibrated pixel angular uncertainty, not a fixed floor height.
inline bool sufficientMonoParallax(const std::vector<FeatureView>& views,
                                   const V& X,double pixel_sigma) {
  if(views.size()<3||!X.allFinite())return false;
  std::vector<V> rays; rays.reserve(views.size());
  double min_focal=std::numeric_limits<double>::infinity();
  for(const auto& v:views) {
    const V ray=X-v.origin;
    if(!ray.allFinite()||ray.norm()<.07)return false;
    rays.push_back(ray.normalized());
    min_focal=std::min({min_focal,v.camera->fx,v.camera->fy});
  }
  if(!(min_focal>0))return false;
  const double threshold=4.*pixel_sigma/min_focal;
  for(size_t i=0;i<rays.size();++i)for(size_t j=0;j<i;++j)
    if(rays[i].dot(rays[j])>0. && rays[i].cross(rays[j]).norm()>=threshold)
      return true;
  return false;
}

// Huber-IRLS weight is evaluated at the nominal fit. Scaling the complete
// projected track by sqrt(weight) later is equivalent to increasing its
// measurement covariance (not applying a partial/incorrect Kalman gain).
inline double robustInnovationWeight(double nis,int dof) {
  if(!std::isfinite(nis)||nis<0.||dof<1)return 0.;
  const double q=dof*std::pow(1.-2./(9.*dof)+1.64485*std::sqrt(2./(9.*dof)),3);
  return nis>q?std::sqrt(q/nis):1.;
}

inline bool refineInverseDepth(const std::vector<FeatureView> &views, V &X,
                               double huber=0.) {
  if (views.size()<2 || !X.allFinite()) return false;
  const auto &anchor=views.front();
  const V xyz=anchor.Rwc.transpose()*(X-anchor.origin);
  if (!(xyz.z()>.07 && xyz.z()<65.)) return false;
  V u(xyz.x()/xyz.z(),xyz.y()/xyz.z(),1./xyz.z());
  auto linearize=[&](const V &v,R &A,V &b,double &cost) {
    if (!(v.z()>1./65. && v.z()<1./.07) || !v.allFinite()) return false;
    A.setZero(); b.setZero(); cost=0.;
    for (const auto &obs:views) {
      const auto &c=*obs.camera;
      const R B=obs.Rwc.transpose()*anchor.Rwc;
      const V d=obs.Rwc.transpose()*(anchor.origin-obs.origin);
      const V q=B*V(v.x(),v.y(),1.)+v.z()*d;
      if (!(q.z()/v.z()>.07 && q.z()/v.z()<65.)) return false;
      const double x=q.x()/q.z(),y=q.y()/q.z();
      const Eigen::Vector2d r=obs.pixel-Eigen::Vector2d(c.fx*x+c.cx,c.fy*y+c.cy);
      Eigen::Matrix<double,2,3> L;
      L<<c.fx,0.,-c.fx*x,0.,c.fy,-c.fy*y;
      R Jq=B; Jq.col(2)=d;
      const Eigen::Matrix<double,2,3> J=L*Jq/q.z();
      const double norm=r.norm();
      const double weight=huber>0.&&norm>huber?huber/norm:1.;
      A.noalias()+=weight*J.transpose()*J; b.noalias()+=weight*J.transpose()*r;
      cost+=weight<1.?2.*huber*norm-huber*huber:r.squaredNorm();
    }
    return std::isfinite(cost)&&A.allFinite()&&b.allFinite();
  };
  R A; V b; double cost;
  if (!linearize(u,A,b,cost)) return false;
  double lambda=1e-3;
  for (int k=0;k<6;++k) {
    R Q=A; Q.diagonal().array()+=lambda*A.diagonal().array().max(1.);
    Eigen::LDLT<R> solver(Q);
    if (!solver.isPositive()) break;
    const V du=solver.solve(b);
    if (!du.allFinite() || du.norm()<1e-8) break;
    R nextA; V nextB; double nextCost;
    if (linearize(u+du,nextA,nextB,nextCost) && nextCost<cost) {
      u+=du; A=nextA; b=nextB; cost=nextCost; lambda=std::max(1e-8,lambda/3.);
    } else lambda*=10.;
  }
  X=anchor.origin+anchor.Rwc*V(u.x(),u.y(),1.)/u.z();
  return X.allFinite();
}

// A reference Jacobian in current right-local pose coordinates.  The
// differential matches a common world rigid motion at both nominal poses:
// dtheta_f=Rf^T Rc dtheta_c,
// dp_f=dp_c-[pf-pc]x Rc dtheta_c.  It is deliberately NOT full FEJ
// propagation/augmentation; the hybrid IMU remains unchanged.
inline bool referenceProjection(const Clone &pose,const Camera &c,const V &Xref,
                                Eigen::Matrix<double,2,3> &G,
                                Eigen::Matrix<double,2,3> &Jrot,
                                Eigen::Vector2d &pixel) {
  const Pose &f=pose.first;
  const V y=f.rot.transpose()*(Xref-f.p),q=c.rot.transpose()*(y-c.p);
  if (!(q.z()>.07 && q.z()<65.)) return false;
  const double x=q.x()/q.z(),v=q.y()/q.z();
  Eigen::Matrix<double,2,3> L;
  L<<c.fx,0.,-x*c.fx,0.,c.fy,-v*c.fy;
  L=(L*c.rot.transpose()/q.z()).eval();
  G=L*f.rot.transpose();
  Jrot=L*skew(y)*f.rot.transpose()*pose.rot+G*skew(f.p-pose.p)*pose.rot;
  pixel=Eigen::Vector2d(c.fx*x+c.cx,c.fy*v+c.cy);
  return G.allFinite()&&Jrot.allFinite()&&pixel.allFinite();
}
} // namespace raviro
