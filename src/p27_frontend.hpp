#pragma once
#include "image_preprocess.hpp"
#include "pinhole.hpp"

namespace raviro::p27 {
// Offline candidate. No filter state, IMU-derived flow seed or EKF feature
// retirement. IDs belong only to this instance and never get recycled.
struct TrackingCamera {
  Camera ideal;                       // original optical axes for native mode
  std::vector<double> distortion;     // distortion of delivered pixels
};
TrackingCamera nativeCamera(const PinholeCalibration&, const Pose&);
std::vector<cv::Point2f> idealPixels(const TrackingCamera&,
                                    const std::vector<cv::Point2f>&);
class TrackingFrontend {
public:
  struct Track { uint64_t id; cv::Point2f pixel; unsigned age; };
  // Each camera has its own time and history. A stereo link is established
  // only inside the same validated front pair, never with a stale right image.
  std::vector<Estimator::RawPixel> update(double t,
      const std::array<cv::Mat,3>& images,
      const std::array<TrackingCamera,3>& cameras,
      const std::array<ImagePyramid,3>* prepared=nullptr);
  const std::vector<Track>& tracks(int camera) const { return eyes_.at(camera).tracks; }
  static constexpr std::array<int,3> capacity={120,120,72};
private:
  struct Eye { double t=-1; ImagePyramid pyramid; std::vector<Track> tracks; };
  std::array<Eye,3> eyes_;
  uint64_t next_=1;
  void temporal(int,double,const ImagePyramid&);
  void refill(int);
  void associate(const std::array<TrackingCamera,3>&);
};
}
