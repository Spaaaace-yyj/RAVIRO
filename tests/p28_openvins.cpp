// SPDX-License-Identifier: GPL-3.0-or-later
// Exercise the real upstream KLT dispatch, cloned state and mixed camera inputs.
// This uses known initialization for a deterministic smoke test, not a flight test.
#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "feat/FeatureDatabase.h"
#include "state/State.h"
#include "track/TrackBase.h"
#include "utils/sensor_data.h"
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <stdexcept>
#include <string>

void check(bool v,const char* message) { if(!v)throw std::runtime_error(message); }
class Probe:public ov_msckf::VioManager {
 public:
  explicit Probe(ov_msckf::VioManagerOptions& p):VioManager(p){}
  size_t camera_tracks(int camera) {
    auto observations=trackFEATS->get_last_obs();
    return observations.count(camera)?observations.at(camera).size():0;
  }
};
int main(int argc,char** argv) {
  check(argc==2,"P28 config directory missing");
  for(const std::string mode:{"stereo","three"}) {
    auto parser=std::make_shared<ov_core::YamlParser>(std::string(argv[1])+"/"+mode+"/estimator_config.yaml");
    ov_msckf::VioManagerOptions o;o.print_and_load(parser);
    check(parser->successful(),"config load failed");
    check(o.state_options.num_cameras==(mode=="three"?3:2),"camera count");
    check(o.use_stereo && o.use_klt && o.state_options.do_fej,"not native stereo FEJ");
    o.use_multi_threading_subs=false;o.record_timing_information=false;
    Probe manager(o);
    Eigen::Matrix<double,17,1> initial=Eigen::Matrix<double,17,1>::Zero();
    initial(0)=100.;initial(4)=1.; // timestamp and JPL xyzw
    manager.initialize_with_gt(initial);
    double ti=99.95;
    cv::Mat texture(480,640,CV_8UC1);
    cv::RNG rng(42);rng.fill(texture,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(texture,texture,cv::Size(3,3),.6);
    auto feed=[&](double t,std::vector<int> ids) {
      while(ti<t+o.calib_camimu_dt+.010) {
        ov_core::ImuData m;m.timestamp=ti; m.wm.setZero(); m.am<<0.,0.,o.gravity_mag;
        manager.feed_measurement_imu(m);ti+=.005;
      }
      ov_core::CameraData m;m.timestamp=t;m.sensor_ids=ids;
      for(int id:ids) {
        cv::Mat im=texture.clone();
        if(id==1) {
          cv::Mat A=(cv::Mat_<double>(2,3)<<1,0,-8,0,1,0);
          cv::warpAffine(texture,im,A,texture.size());
        }
        m.images.push_back(im);m.masks.push_back(cv::Mat::zeros(im.size(),CV_8UC1));
      }
      manager.feed_measurement_camera(m);
      check(std::abs(manager.get_state()->_timestamp-t)<1e-8,"camera not propagated");
      check(manager.get_state()->_clones_IMU.count(t)==1,"camera clone missing");
    };
    feed(100.04,{0,1});
    check(manager.camera_tracks(0)>0,"native left tracking empty");
    if(mode=="three") {
      feed(100.055,{2});
      check(manager.camera_tracks(2)>0,"down camera did not track in same database");
      feed(100.08,{0,1});
      check(manager.get_state()->_clones_IMU.count(100.055)==1,"down clone disappeared");
    }
    check(manager.get_state()->_imu->value().allFinite(),"nonfinite native state");
    std::cout<<mode<<" native image dispatch and shared clone smoke test passed\n";
  }
}
