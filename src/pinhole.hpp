#pragma once
#include "calibration.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace raviro {
// Calibration describes the actual pixels delivered by the driver, even if
// the driver calls its stream image_rect_raw. Distortion is OpenCV radtan.
struct PinholeCalibration {
  cv::Size size;
  cv::Matx33d K;
  std::vector<double> D;
};
inline PinholeCalibration pinhole(int width, int height,
                                 const std::vector<double> &k,
                                 const std::vector<double> &d,
                                 bool range, const std::string &name) {
  if (width <= 0 || height <= 0 || width > 8192 || height > 8192 ||
      k.size() != 4 || !std::all_of(k.begin(), k.end(), [](double v) {
        return std::isfinite(v);
      }) || k[0] <= 0 || k[1] <= 0 ||
      (d.size() != 4 && d.size() != 5) ||
      !std::all_of(d.begin(), d.end(), [](double v) { return std::isfinite(v); }))
    throw std::invalid_argument(name + ": invalid pinhole size, [fx,fy,cx,cy] or radtan D");
  if (range && (width != 8 || height != 8 ||
                std::any_of(d.begin(), d.end(), [](double v) { return v != 0.; })))
    throw std::invalid_argument(name + ": ToF requires 8x8 and zero distortion (no range resampling)");
  return {{width, height}, cv::Matx33d(k[0],0,k[2],0,k[1],k[3],0,0,1), d};
}
struct ImageCalibration {
  Camera cam; // rectified optical -> IMU
  cv::Size size;
  PinholeCalibration raw; // pixels as delivered
  cv::Matx33d rectification = cv::Matx33d::eye();
  cv::Matx33d rectified_K = cv::Matx33d::eye();
  cv::Mat map1, map2;
  cv::Mat rectify(const cv::Mat &input) const {
    if (map1.empty()) return input;
    // A deliberately blank/occluded input must stay blank after remapping.
    cv::Scalar mean, stddev;
    cv::meanStdDev(input, mean, stddev);
    if (stddev[0] < 2.) return input;
    cv::Mat result;
    cv::remap(input, result, map1, map2, cv::INTER_LINEAR);
    return result;
  }
};
inline cv::Matx33d cvRotation(const R &r) {
  cv::Matx33d out;
  for (int y=0;y<3;++y)
    for (int x=0;x<3;++x) out(y,x)=r(y,x);
  return out;
}
inline ImageCalibration makeImageCalibration(const PinholeCalibration &raw,
      const Pose &imu_from_raw, const cv::Matx33d &rect, const cv::Matx33d &K,
      bool remap) {
  ImageCalibration out;
  out.size=raw.size;
  out.raw=raw;
  out.rectification=rect;
  out.rectified_K=K;
  R rect_eigen;
  for(int y=0;y<3;++y)
    for(int x=0;x<3;++x) rect_eigen(y,x)=rect(y,x);
  // x_rect = R_rect_raw * x_raw => R_imu_rect = R_imu_raw * R_rect_raw^T.
  out.cam.rot=imu_from_raw.rot * rect_eigen.transpose();
  out.cam.p=imu_from_raw.p;
  out.cam.fx=K(0,0); out.cam.fy=K(1,1);
  out.cam.cx=K(0,2); out.cam.cy=K(1,2);
  if(remap)
    cv::initUndistortRectifyMap(raw.K, raw.D, rect, K, raw.size,
                              CV_16SC2, out.map1, out.map2);
  return out;
}
inline ImageCalibration singleCalibration(const PinholeCalibration &raw,
                                            const Pose &p, bool range=false) {
  return makeImageCalibration(raw, p, cv::Matx33d::eye(), raw.K,
      !range && std::any_of(raw.D.begin(),raw.D.end(),[](double d){return d!=0.;}));
}
inline std::array<ImageCalibration,2> stereoCalibration(
    const PinholeCalibration &left, const PinholeCalibration &right,
    const Pose &imu_from_left, const Pose &imu_from_right) {
  if(left.size!=right.size)
    throw std::invalid_argument("stereo YAML cameras must have equal resolution");
  // OpenCV stereoRectify expects right_from_left.
  R rotation=imu_from_right.rot.transpose()*imu_from_left.rot;
  V translation=imu_from_right.rot.transpose()*(imu_from_left.p-imu_from_right.p);
  V baseline=imu_from_left.rot.transpose()*(imu_from_right.p-imu_from_left.p);
  if(baseline.x()<=.001 || std::abs(baseline.x())<=std::abs(baseline.y()))
    throw std::invalid_argument("stereo requires left/right order with horizontal positive baseline");
  cv::Matx33d R0,R1;
  cv::Matx34d P0,P1;
  cv::Matx44d Q;
  cv::stereoRectify(left.K,left.D,right.K,right.D,left.size,cvRotation(rotation),
       cv::Vec3d(translation.x(),translation.y(),translation.z()), R0,R1,P0,P1,Q,
       cv::CALIB_ZERO_DISPARITY,0.0,left.size);
  auto K=[](const cv::Matx34d &p) {
    return cv::Matx33d(p(0,0),p(0,1),p(0,2),p(1,0),p(1,1),p(1,2),p(2,0),p(2,1),p(2,2));
  };
  auto a=makeImageCalibration(left,imu_from_left,R0,K(P0),true);
  auto b=makeImageCalibration(right,imu_from_right,R1,K(P1),true);
  V aligned=a.cam.rot.transpose()*(b.cam.p-a.cam.p);
  if (!(a.cam.fx>0 && a.cam.fy>0 && b.cam.fx>0 && b.cam.fy>0) ||
      !a.cam.rot.allFinite() || !b.cam.rot.allFinite() ||
      (a.cam.rot-b.cam.rot).norm()>1e-4 || aligned.x()<=0 ||
      aligned.tail<2>().norm()>1e-4 || std::abs(P1(0,3)+b.cam.fx*aligned.x())>.01 ||
      std::abs(a.cam.fx-b.cam.fx)+std::abs(a.cam.fy-b.cam.fy)+
        std::abs(a.cam.cx-b.cam.cx)+std::abs(a.cam.cy-b.cam.cy)>.01)
    throw std::invalid_argument("stereo rectification did not produce horizontal common pinhole geometry");
  return {a,b};
}
} // namespace raviro
