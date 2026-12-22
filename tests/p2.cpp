#include "predictor.hpp"
#include <chrono>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
using namespace raviro;
static void check(bool ok, const char *msg) {
  if (!ok) throw std::runtime_error(msg);
}
static void replay() {
  Config c;
  Estimate full;
  full.clone(0.);
  FastPredictor pred(c);
  PredictionAnchor delayed;
  delayed.stamp = delayed.visual_stamp = 10000000;
  const V g(0., 0., .1), a(.3, 0., 9.81);
  for (int i=1; i<=8; ++i) {
    full.propagate(.005, c);
    full.updateImu(g,a,c);
    if (i==2) {
      delayed.state = full.x;
      delayed.covariance = full.P.topLeftCorner(21,21);
      delayed.valid = true;
    }
    const TimedImu m{int64_t(i)*5000000,g,a};
    bool ok = pred.push(m, i==8 ? std::optional<PredictionAnchor>(delayed) : std::nullopt);
    if (i==8) check(ok && pred.replayed==6 && pred.stamp==m.stamp,
                   "delayed anchor replay to exact newest IMU");
    else check(!ok, "never publish uninitialized");
  }
  check((full.x.p-pred.estimate.x.p).norm()<1e-10 &&
        (full.x.v-pred.estimate.x.v).norm()<1e-10 &&
        (full.P.topLeftCorner(21,21)-pred.estimate.P.topLeftCorner(21,21)).norm()<1e-10,
        "body marginal prediction matches full-state propagation");
  check(!pred.push({40000000,g,a}), "duplicate input suppressed");
  check(!pred.push({45000000,g,V(160.,0.,9.81)}), "clipped input suppresses prediction");
  check(!pred.push({50000000,g,a},delayed), "old anchor cannot recover clipped state");
  delayed.stamp = delayed.visual_stamp = 50000000;
  check(pred.push({55000000,g,a},delayed), "fresh anchor resumes prediction");
  check(!pred.push({120000000,g,a}), "IMU gap suppresses prediction");
  pred.reset();
  check(!pred.push({1000000,g,a}), "reset clears local frame/history");
  std::cout << "fast replay, covariance equivalence, timing and invalidation passed\n";
}
struct Result {
  double rmse=0, closure=0, max_jump=0, ms=0;
  int samples=0, lost=0, fused=0;
};
static Result visual(bool persistent) {
  Config cfg;
  cfg.camera_enabled[2] = false;
  cfg.tof_enabled = false;
  cfg.persistent_vision = persistent;
  cfg.visual_innovation_gate = persistent;
  cfg.vision_threads = 1;
  cfg.features = 90;
  cfg.landmarks_per_camera = 18;
  Estimator e(cfg);
  cv::Mat texture(240,320,CV_8UC1);
  cv::RNG rng(8128);
  rng.fill(texture,cv::RNG::UNIFORM,0,255);
  cv::GaussianBlur(texture,texture,{3,3},.6);
  for (int i=0;i<2;++i) {
    auto &c=e.cam[i];
    c.fx=c.fy=200;
    c.cx=159.5; c.cy=119.5;
    c.p.x()=.04*i;
  }
  Result out;
  const auto begin=std::chrono::steady_clock::now();
  constexpr double A=.1, w=2.*3.141592653589793/4.;
  for (int i=0;i<=920;++i) {
    const double t=i*.005, u=std::clamp(t-.4,0.,4.);
    const double x=A*(1.-std::cos(w*u));
    const double ax=t>.4 && t<4.4 ? A*w*w*std::cos(w*u) : 0.;
    e.imu(t,V::Zero(),V(ax,0.,9.81));
    if (i%7) continue;
    cv::Mat l,r,shift=(cv::Mat_<double>(2,3)<<1,0,-200*x,0,1,0);
    cv::warpAffine(texture,l,shift,texture.size());
    shift.at<double>(0,2)-=8.;
    cv::warpAffine(texture,r,shift,texture.size());
    e.images(t,{l,r,cv::Mat()});
    if (i>90) {
      ++out.samples;
      out.rmse+=(e.output.x.p-V(x,0,0)).squaredNorm();
      out.lost += e.health()=="LOST";
      out.fused += e.stats.visual_tracks>=5;
      out.max_jump=std::max(out.max_jump,e.stats.visual_dp);
    }
  }
  out.rmse=std::sqrt(out.rmse/out.samples);
  out.closure=e.output.x.p.norm();
  out.ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
  check(e.scale && e.output.P.allFinite() && e.output.x.p.allFinite(), "metric stereo output");
  check(out.lost==0 && out.fused>10 && out.rmse<.15 && out.closure<.15, "synthetic closed translation tracking");
  return out;
}
int main() {
  cv::setNumThreads(1);
  replay();
  for (bool persistent : {false,true}) {
    auto r=visual(persistent);
    std::cout << (persistent?"persistent":"legacy") << " RMSE=" << r.rmse
              << " closure=" << r.closure << " max_visual_dp=" << r.max_jump
              << " lost=" << r.lost << " fused_frames=" << r.fused
              << " wall_ms=" << r.ms << '\n';
  }
}
