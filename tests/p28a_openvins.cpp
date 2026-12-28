// SPDX-License-Identifier: GPL-3.0-or-later
// Real OpenVINS backend regression with projected, noise-free feature tracks.
// Known initialization is only for this synthetic test, never the ROS path.
#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "cam/CamBase.h"
#include "state/State.h"
#include "types/Landmark.h"
#include "types/PoseJPL.h"
#include "utils/sensor_data.h"
#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>
#include <vector>

static void check(bool v,const char* message){if(!v)throw std::runtime_error(message);}
int main(int argc,char** argv) {
  check(argc==2||(argc==3&&std::string(argv[2])=="--no-active-viz"),"P28 config directory missing / invalid flag");
  auto parser=std::make_shared<ov_core::YamlParser>(std::string(argv[1])+"/three/estimator_config.yaml");
  ov_msckf::VioManagerOptions o;o.print_and_load(parser);
  check(parser->successful(),"config load");
  o.use_multi_threading_subs=false;o.record_timing_information=false;
  o.state_options.max_slam_features+=10;
  o.try_zupt=false;
  ov_msckf::VioManager manager(o);
  manager.set_raviro_async_policy(true,10,10);
  if(argc==3)manager.set_raviro_active_visualization(false);
  auto state=manager.get_state();
  // A translation transverse to both rigs' optical axes at a constant
  // velocity, with points in each rig's field of view at the middle of
  // the trajectory. Both rigs have their real calibration.
  Eigen::Vector3d axis0=state->_calib_IMUtoCAM.at(0)->Rot().transpose().col(2);
  Eigen::Vector3d axis2=state->_calib_IMUtoCAM.at(2)->Rot().transpose().col(2);
  Eigen::Vector3d direction=axis0.cross(axis2);
  check(direction.norm()>.1,"expected non-overlapping calibrated rigs");
  const Eigen::Vector3d v=.4*direction.normalized();
  Eigen::Matrix<double,17,1> initial=Eigen::Matrix<double,17,1>::Zero();
  initial(0)=100.;initial(4)=1.;initial.segment<3>(8)=v;
  manager.initialize_with_gt(initial);
  std::vector<std::pair<size_t,Eigen::Vector3d>> scene[2];
  for(int g=0;g<2;++g){
    int cam=g==0?0:2;
    auto pose=state->_calib_IMUtoCAM.at(cam);
    for(int i=-5;i<=5;++i)for(int j=-4;j<=4;++j){
      const double z=2.+.1*((i+j+20)%5);
      Eigen::Vector3d q(.12*i,.12*j,z);
      Eigen::Vector3d p=pose->Rot().transpose()*(q-pose->pos())+1.5*v;
      scene[g].emplace_back(1000+g*1000+scene[g].size(),p);
    }
  }
  double ti=99.9;int front=0,down=0;
  // Non-coincident 30Hz (front) and 20Hz (down) events, with a period
  // of blank down images; camera timestamps are already on the common clock.
  for(;;) {
    double tf=100.04+front/30.,td=100.051+down/20.;
    bool is_down=td<tf;
    double t=is_down?td:tf;
    if(t>104.)break;
    if(is_down)++down;else ++front;
    while(ti<t+o.calib_camimu_dt+.012) {
      ov_core::ImuData m;m.timestamp=ti;m.wm.setZero();m.am<<0.,0.,o.gravity_mag;
      manager.feed_measurement_imu(m);ti+=.005;
    }
    const std::vector<int> ids=is_down?std::vector<int>{2}:std::vector<int>{0,1};
    std::vector<std::vector<std::pair<size_t,Eigen::VectorXf>>> features;
    for(int id:ids){
      features.emplace_back();
      if(is_down&&t>102.2&&t<103.0)continue;
      auto pose=state->_calib_IMUtoCAM.at(id);
      auto model=state->_cam_intrinsics_cameras.at(id);
      for(const auto& p:scene[is_down?1:0]){
        Eigen::Vector3d q=pose->Rot()*(p.second-(t-100.)*v)+pose->pos();
        if(q.z()<=.1)continue;
        Eigen::Vector2d uv=model->distort_d(q.head<2>()/q.z());
        if(uv.x()<10||uv.y()<10||uv.x()>model->w()-10||uv.y()>model->h()-10)continue;
        Eigen::VectorXf f=uv.cast<float>();
        features.back().emplace_back(p.first,f);
      }
    }
    manager.feed_measurement_simulation(t,ids,features);
    check(state->_imu->value().allFinite(),"nonfinite mixed state");
    check(state->_clones_IMU.size()<=22,"clone bound");
    check(state->_features_SLAM.size()<=60,"SLAM bound");
  }
  const auto& c=manager.get_raviro_fusion_counters();
  for(int g=0;g<2;++g){
    check(c.promotion_candidates[g]>0,"no eligible long tracks in one rig");
    check(c.msckf_accepted[g]+c.init_accepted[g]+c.slam_accepted[g]>0,"no accepted visual constraints in one rig");
  }
  std::cout<<"P28-A projected dual-rig fusion: MSCKF "<<c.msckf_accepted[0]<<","<<c.msckf_accepted[1]
           <<" SLAM init "<<c.init_accepted[0]<<","<<c.init_accepted[1]
           <<" SLAM updates "<<c.slam_accepted[0]<<","<<c.slam_accepted[1]<<std::endl;
}
