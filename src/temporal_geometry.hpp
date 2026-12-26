#pragma once
#include <algorithm>
#include "raviro.hpp"
#include <cmath>
namespace raviro {
// Use only high-confidence metric stereo PnP consensus to reject a current
// temporal observation. PnP is not a state update or additional measurement.
// Previous stereo disparity has finite uncertainty: check the predicted
// pixel interval from +/-1.5px disparity before a conservative gross gate.
inline bool stereoTemporalOutlier(const Camera &c, const V &X, double disparity,
                                  const R &current_from_previous, const V &translation,
                                  const cv::Point2f &pixel, bool ransac_inlier,
                                  int inliers,int candidates,double median_reprojection) {
  if(ransac_inlier || inliers<25 || candidates<25 ||
     double(inliers)<.8*candidates || !std::isfinite(median_reprojection) ||
     median_reprojection>1.0 || disparity<8. ||
     !X.allFinite() || !translation.allFinite())return false;
  auto project=[&](double d,Eigen::Vector2d &p){
    V q=current_from_previous*(X*(disparity/d))+translation;
    if(!q.allFinite() || q.z()<.15)return false;
    p=Eigen::Vector2d(c.fx*q.x()/q.z()+c.cx,c.fy*q.y()/q.z()+c.cy);
    return p.allFinite();
  };
  Eigen::Vector2d mid,lo,hi;
  if(!project(disparity,mid)||!project(disparity-1.5,lo)||!project(disparity+1.5,hi))return false;
  Eigen::Vector2d measured(pixel.x,pixel.y);
  const double uncertainty=std::max((lo-mid).norm(),(hi-mid).norm());
  // Never cull from very uncertain depth or a weak/degenerate PnP model.
  return measured.allFinite() && (measured-mid).norm()>4.+uncertainty;
}
} // namespace raviro
