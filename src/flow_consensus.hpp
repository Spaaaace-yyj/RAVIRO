#pragma once
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <limits>

namespace raviro {
// Calibrated/rectified image-plane matches only. This estimates no additional
// measurement: it merely vetoes a gross mismatched current KLT pixel.
// Strong consensus in BOTH images is required; a weak/degenerate fit fails
// open. Homography protects planar floors and rotation-dominant views from an
// unjustified fundamental-matrix veto. Neither model is inserted into the EKF.
inline unsigned pruneFlowConsensus(const std::vector<cv::Point2f> &prev,
                                   const std::vector<cv::Point2f> &next,
                                   std::vector<uchar> &ok, cv::Size size) {
  std::vector<cv::Point2f> a,b;
  std::vector<size_t> ids;
  for (size_t i=0;i<ok.size();++i) if(ok[i]) {
    a.push_back(prev[i]);b.push_back(next[i]);ids.push_back(i);
  }
  if(a.size()<24 || size.width<=0 || size.height<=0) return 0;
  const double inf=std::numeric_limits<double>::infinity();
  auto consensus=[&](const std::vector<double>& errors) {
    unsigned support=0;
    cv::Rect2f bounds[2];
    for(size_t j=0;j<a.size();++j) if(errors[j]<1.5) {
      const cv::Rect2f r1(a[j].x,a[j].y,1,1),r2(b[j].x,b[j].y,1,1);
      bounds[0]=support?bounds[0]|r1:r1;bounds[1]=support?bounds[1]|r2:r2;
      ++support;
    }
    return support>=20 && support>=.80*a.size() &&
        bounds[0].width>.25*size.width && bounds[1].width>.25*size.width &&
        bounds[0].height>.25*size.height && bounds[1].height>.25*size.height;
  };
  std::vector<double> f(a.size(),inf),h(a.size(),inf);
  bool strong_f=false,strong_h=false;
  try {
    cv::Mat F=cv::findFundamentalMat(a,b,cv::FM_RANSAC,1.5,.995,64);
    if(F.rows==3&&F.cols==3&&cv::checkRange(F)) {
      cv::Matx33d m; F.convertTo(cv::Mat(m,false),CV_64F);
      for(size_t j=0;j<a.size();++j) {
        const cv::Vec3d x(a[j].x,a[j].y,1),y(b[j].x,b[j].y,1);
        const auto l=m*x,k=m.t()*y;
        const double den=std::min(std::hypot(l[0],l[1]),std::hypot(k[0],k[1]));
        if(den>1e-12) f[j]=std::abs(y.dot(l))/den;
      }
      strong_f=consensus(f);
    }
    // No need for a second model when the first model would veto no point.
    if(strong_f&&std::none_of(f.begin(),f.end(),[](double d){return d>3.5;}))return 0;
    cv::Mat H=cv::findHomography(a,b,cv::RANSAC,1.5,cv::noArray(),64,.995);
    cv::Mat Hi;
    if(H.rows==3&&H.cols==3&&cv::checkRange(H)&&cv::invert(H,Hi,cv::DECOMP_LU)) {
      cv::Matx33d m,mi;H.convertTo(cv::Mat(m,false),CV_64F);Hi.convertTo(cv::Mat(mi,false),CV_64F);
      for(size_t j=0;j<a.size();++j) {
        const cv::Vec3d x(a[j].x,a[j].y,1),y(b[j].x,b[j].y,1);
        const auto p=m*x,q=mi*y;
        if(std::abs(p[2])>1e-12&&std::abs(q[2])>1e-12)
          h[j]=std::max(std::hypot(p[0]/p[2]-y[0],p[1]/p[2]-y[1]),
                        std::hypot(q[0]/q[2]-x[0],q[1]/q[2]-x[1]));
      }
      strong_h=consensus(h);
    }
  } catch(const cv::Exception &) { return 0; }
  if(!strong_f&&!strong_h)return 0;
  unsigned pruned=0;
  for(size_t j=0;j<ids.size();++j)
    if((!strong_f||f[j]>3.5)&&(!strong_h||h[j]>3.5)) {
      ok[ids[j]]=0;++pruned;
    }
  return pruned;
}
}
