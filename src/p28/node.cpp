// SPDX-License-Identifier: GPL-3.0-or-later
// RAVIRO ROS 2 transport for OpenVINS with opt-in P28-A mixed-camera policy.
// See third_party/open_vins/LICENSE for the upstream implementation.
#include "camera_queue.h"
#include "rate_gate.h"
#include "fast_prediction.h"
#include "bias_update.h"
#include "robust_policy.h"
#include "track/TrackKLT.h"
#include "tof_fusion.h"
#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "feat/Feature.h"
#include "feat/FeatureDatabase.h"
#include "state/Propagator.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/Landmark.h"
#include "track/TrackBase.h"
#include "utils/print.h"
#include "utils/sensor_data.h"
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <array>
#include <atomic>
#include <cstdio>
#include <functional>
#include <mutex>
#include <chrono>
#include <condition_variable>
#include <iomanip>
#include <limits>
#include <sstream>
#include <thread>

namespace raviro::p28 {
using Image=sensor_msgs::msg::Image;
using Imu=sensor_msgs::msg::Imu;
using Odom=nav_msgs::msg::Odometry;
using Policy=message_filters::sync_policies::ApproximateTime<Image,Image>;
struct QueuedCamera {
  ov_core::CameraData data;
  // In mono8 shared-input mode cv::Mat alone does NOT retain the ROS
  // message; keep cv_bridge ownership until native preprocessing finishes.
  std::array<cv_bridge::CvImageConstPtr,2> owners;
};
using Queue=CameraQueue<QueuedCamera>;
using Clock=std::chrono::steady_clock;
double seconds(const builtin_interfaces::msg::Time& t) { return t.sec+t.nanosec*1e-9; }
builtin_interfaces::msg::Time timestamp(double t) {
  return rclcpp::Time(static_cast<int64_t>(std::llround(t*1e9)),RCL_ROS_TIME);
}

// Native tracker read-only access. P28-B updates use the same StateHelper.
class ObservableVio : public ov_msckf::VioManager {
 public:
  explicit ObservableVio(ov_msckf::VioManagerOptions& o):VioManager(o){}
  void enable_static_start(double window) {
    BiasPriorOptions o;
    o.window_sec=window;o.search_sec=INFINITY;
    o.require_shared_tracks=true;o.camera_gap=.16;o.imu_gap=.03;o.endpoint_gap=.025;
    o.gyro_rms_max=.025;o.gyro_peak_max=.12;o.accel_rms_max=.20;o.accel_peak_max=.60;
    o.sigma_floor=.003;
    static_start_=std::make_unique<StartupBias>(o);
    // Native jerk initializer only budgets 25 tracks/camera in three-camera
    // config. Keep more candidates for persistent common stereo evidence;
    // restore the exact native runtime budget when the seed is accepted.
    const int per_camera=params.num_pts/params.state_options.num_cameras;
    trackFEATS->set_num_features(std::max(params.init_options.init_max_features/params.state_options.num_cameras,
                                         std::min(50,per_camera)));
  }
  void static_imu(const ov_core::ImuData& imu) {
    if(static_start_&&!is_initialized_vio)static_start_->imu(imu.timestamp,imu.wm,imu.am);
  }
  const StartupBias* static_evidence()const{return static_start_.get();}
  StereoPixels stereo_pixels() {
    StereoPixels result;
    const auto obs=trackFEATS->get_last_obs();
    const auto ids=trackFEATS->get_last_ids();
    for(size_t cam=0;cam<2;++cam){
      auto a=obs.find(cam);auto b=ids.find(cam);
      if(a==obs.end()||b==ids.end()||a->second.size()!=b->second.size())continue;
      for(size_t i=0;i<a->second.size();++i)result[cam].emplace(b->second[i],
        Eigen::Vector2d(a->second[i].pt.x,a->second[i].pt.y));
    }
    return result;
  }
  std::array<size_t,3> tracks_at(double t) {
    std::array<size_t,3> counts{};
    for (const auto& f:trackFEATS->get_feature_database()->features_containing(t)) {
      for(const auto& c:f->timestamps)
        if(c.first<counts.size() && std::find(c.second.begin(),c.second.end(),t)!=c.second.end())
          ++counts[c.first];
    }
    return counts;
  }
 protected:
  bool try_to_initialize(const ov_core::CameraData& message) override {
    if(!static_start_)return VioManager::try_to_initialize(message);
    // Only front stereo, same calibrated IMU clock; do not initialize
    // from down-only frames, jerk, or IMU-only stillness.
    if(message.sensor_ids.size()!=2||message.sensor_ids[0]!=0||message.sensor_ids[1]!=1)return false;
    const double offset=state->_calib_dt_CAMtoIMU->value()(0);
    static_start_->front(message.timestamp+offset,stereo_pixels(),params.gravity_mag);
    const auto& prior=static_start_->prior();
    if(!prior)return false;
    const auto& p=*prior;
    const double t=p.end-offset;
    if(!(t<message.timestamp))throw std::runtime_error("static init requires preceding IMU anchor");
    const Eigen::Matrix3d R=stationary_rotation(p.accel_mean);
    const Eigen::Vector3d z=R.col(2);
    Eigen::Matrix<double,16,1> value=Eigen::Matrix<double,16,1>::Zero();
    value.head<4>()=ov_core::rot_2_quat(R);
    value.segment<3>(10)=p.mean;
    value.tail<3>()=p.accel_mean-params.gravity_mag*z;
    // Conservative tilt/bias covariance. Global p/yaw are arbitrary gauges,
    // not observed world coordinates. Cross-axis accel bias is unobservable.
    Eigen::Matrix<double,15,15> cov=Eigen::Matrix<double,15,15>::Zero();
    cov.diagonal().segment<3>(0).setConstant(.04*.04);
    cov.diagonal().segment<3>(3).setConstant(.05*.05);
    cov.diagonal().segment<3>(6).setConstant(.03*.03);
    cov.diagonal().segment<3>(9)=p.variance;
    cov.diagonal().segment<3>(12).setConstant(.15*.15);
    state->_imu->set_value(value);state->_imu->set_fej(value);
    ov_msckf::StateHelper::set_initial_covariance(state,cov,{state->_imu});
    state->_timestamp=t;startup_time=t;
    trackFEATS->get_feature_database()->cleanup_measurements(t);
    trackFEATS->set_num_features(params.num_pts/params.state_options.num_cameras);
    propagator->invalidate_cache();
    return true;
  }
 private:
  std::unique_ptr<StartupBias> static_start_;
};

class Node final:public rclcpp::Node {
 public:
  Node():rclcpp::Node("raviro_openvins") {
    const auto path=declare_parameter<std::string>("config_path","");
    if(path.empty())throw std::runtime_error("config_path must point to a P28 estimator_config.yaml");
    const auto parser=std::make_shared<ov_core::YamlParser>(path);
    std::string verbosity="INFO";
    parser->parse_config("verbosity",verbosity);
    ov_core::Printer::setPrintLevel(verbosity);
    options_.print_and_load(parser);
    ncam_=options_.state_options.num_cameras;
    if((ncam_!=2 && ncam_!=3)||!options_.use_stereo||!options_.use_klt||
       options_.state_options.do_calib_camera_timeoffset||options_.use_aruco||
       !std::isfinite(options_.track_frequency)||options_.track_frequency<=0.)
      throw std::runtime_error("P28 requires 2 or 3 cameras, stereo KLT, fixed time offset, no ArUco");
    // Serialize all calls into VioManager including its native initialization.
    // Its own OpenCV KLT parallelism is preserved.
    options_.use_multi_threading_subs=false;
    options_.use_multi_threading_pubs=false;
    common_=options_.calib_camimu_dt;
    async_landmarks_=declare_parameter<bool>("async_landmarks",ncam_==3);
    const auto requested_down_budget=declare_parameter<int>("down_slam_budget",10);
    const auto down_msckf_reserve=declare_parameter<int>("down_msckf_reserve",10);
    if ((async_landmarks_&&ncam_!=3)||requested_down_budget<0||requested_down_budget>30||
        down_msckf_reserve<0||down_msckf_reserve>40||
        options_.state_options.max_slam_features<0||options_.state_options.max_msckf_in_update<0)
      throw std::runtime_error("invalid P28-A mixed camera policy");
    // YAML max_slam remains the native front budget; add only reserved down
    // capacity in async mode. A max_slam=0 configuration still disables SLAM.
    const int effective_down_budget=async_landmarks_&&options_.state_options.max_slam_features>0?requested_down_budget:0;
    options_.state_options.max_slam_features+=effective_down_budget;
    const auto phase=declare_parameter<bool>("down_phase_gate",ncam_==3);
    const auto down_hz=declare_parameter<double>("down_rate_hz",options_.track_frequency);
    const auto jitter_ms=declare_parameter<double>("down_jitter_ms",3.);
    if(phase&&ncam_==3)down_rate_=std::make_unique<RateGate>(down_hz,jitter_ms*1e-3);
    const auto front_hz=declare_parameter<double>("front_rate_hz",0.);
    if(!std::isfinite(front_hz)||front_hz<0.||front_hz>options_.track_frequency)
      throw std::runtime_error("invalid front_rate_hz (0 keeps native throttle)");
    if(front_hz>0.)front_rate_=std::make_unique<RateGate>(front_hz,jitter_ms*1e-3);
    const auto reorder=declare_parameter<double>("reorder_ms",ncam_==3?70.:0.);
    if(!std::isfinite(reorder)||reorder<0.||reorder>150.)
      throw std::runtime_error("reorder_ms must be in [0,150]");
    const auto max_queue=declare_parameter<int>("camera_queue_limit",64);
    if (max_queue<1 || max_queue>512)throw std::runtime_error("invalid camera_queue_limit");
    queue_=std::make_unique<Queue>(reorder*1e-3,static_cast<size_t>(max_queue));
    const auto skew=declare_parameter<double>("stereo_max_skew_ms",3.);
    if(!std::isfinite(skew)||skew<=0.)throw std::runtime_error("invalid stereo_max_skew_ms");
    debug_=declare_parameter<bool>("debug_images",false);
    fast_hz_=declare_parameter<double>("fast_hz",120.);
    if(!std::isfinite(fast_hz_)||fast_hz_<0.)throw std::runtime_error("invalid fast_hz");
    imu_limit_=declare_parameter<int>("imu_queue_limit",2048);
    if(imu_limit_<20)throw std::runtime_error("invalid IMU queue limit");
    // Opt-in P28-D policy. Default retains P28-C scheduling and output.
    independent_fast_=declare_parameter<bool>("realtime.independent_fast",false)&&fast_hz_>0.;
    active_viz_=declare_parameter<bool>("realtime.active_visualization",true);
    parallel_input_=declare_parameter<bool>("realtime.parallel_input",false);
    share_input_=declare_parameter<bool>("realtime.share_input_images",false);
    // Native histogram/CLAHE allocate their own persistent tracking image.
    // NONE can retain ROS-backed pixels after this queue entry is destroyed.
    share_input_=share_input_&&options_.histogram_method!=ov_core::TrackBase::NONE;
    for(auto& x:prep_sum_)x.store(0.);
    for(auto& x:prep_count_)x.store(0);
    for(auto& x:prep_deadline_drop_)x.store(0);
    prepare_ahead_=declare_parameter<bool>("realtime.prepare_ahead",false);
    if(prepare_ahead_&&options_.downsample_cameras)
      throw std::runtime_error("prepared KLT requires native-resolution images");
    static_start_=declare_parameter<bool>("robust.static_start",false);
    static_window_=declare_parameter<double>("robust.static_window_sec",1.4);
    impact_adapt_=declare_parameter<bool>("robust.impact_noise",false);
    health_gate_=declare_parameter<bool>("robust.health_gate",false);
    candidates_=declare_parameter<bool>("robust.publish_candidates",false);
    impact_accel_=declare_parameter<double>("robust.impact_accel_mps2",30.);
    impact_gyro_=declare_parameter<double>("robust.impact_gyro_rad_s",8.);
    if(!std::isfinite(static_window_)||static_window_<.8||static_window_>2.||
       !std::isfinite(impact_accel_)||impact_accel_<15.||impact_accel_>100.||
       !std::isfinite(impact_gyro_)||impact_gyro_<3.||impact_gyro_>30.)
      throw std::runtime_error("invalid P28-E robust configuration");
    deadline_ms_=declare_parameter<double>("realtime.camera_deadline_ms",0.);
    imu_priority_ms_=declare_parameter<double>("realtime.imu_priority_ms",0.);
    fast_anchor_ms_=declare_parameter<double>("realtime.fast_anchor_max_ms",400.);
    fast_gap_ms_=declare_parameter<double>("realtime.fast_imu_gap_ms",80.);
    fast_lag_ms_=declare_parameter<double>("realtime.fast_publish_lag_ms",40.);
    if(!std::isfinite(deadline_ms_)||deadline_ms_<0.||
       (deadline_ms_>0.&&(deadline_ms_<reorder+40.||deadline_ms_>1000.))||
       !std::isfinite(imu_priority_ms_)||imu_priority_ms_<0.||imu_priority_ms_>1000.||
       !std::isfinite(fast_anchor_ms_)||fast_anchor_ms_<100.||fast_anchor_ms_>1000.||
       !std::isfinite(fast_gap_ms_)||fast_gap_ms_<20.||fast_gap_ms_>200.||
       !std::isfinite(fast_lag_ms_)||fast_lag_ms_<10.||fast_lag_ms_>200.)
      throw std::runtime_error("invalid P28-D realtime limits");
    std::string imu_topic;
    parser->parse_external("relative_config_imu","imu0","rostopic",imu_topic);
    for(int i=0;i<ncam_;++i) {
      const auto cam="cam"+std::to_string(i);
      parser->parse_external("relative_config_imucam",cam,"rostopic",topics_[i]);
      parser->parse_external("relative_config_imucam",cam,"timeshift_cam_imu",offset_[i]);
      std::vector<int> resolution{0,0};
      parser->parse_external("relative_config_imucam",cam,"resolution",resolution);
      if(resolution.size()!=2||resolution[0]<=0||resolution[1]<=0||topics_[i].empty()||!std::isfinite(offset_[i]))
        throw std::runtime_error("invalid camera calibration: "+cam);
      dimensions_[i]={resolution[0],resolution[1]};
      if(share_input_&&!options_.use_mask)
        empty_masks_[i]=cv::Mat::zeros(resolution[1],resolution[0],CV_8UC1);
    }
    if(!parser->successful()||imu_topic.empty()||!std::isfinite(common_)||
       std::abs(offset_[0]-common_)>1e-8||std::abs(offset_[1]-common_)>1e-4)
      throw std::runtime_error("invalid OpenVINS config/shared stereo clock");
    configure_extensions();
    if(independent_fast_&&(options_.state_options.do_calib_imu_intrinsics||
                          options_.try_zupt||tof_fusion_))
      throw std::runtime_error("P28-D independent prediction requires fixed IMU intrinsics, ZUPT off, ToF off/observe");
    if(static_start_&&(bias_prior_||options_.try_zupt||options_.init_options.init_dyn_use||
        options_.state_options.do_calib_imu_intrinsics||options_.state_options.do_calib_imu_g_sensitivity||
        (ov_msckf::State::Dm(options_.state_options.imu_model,options_.vec_dw)-Eigen::Matrix3d::Identity()).norm()>1e-8||
        (ov_msckf::State::Dm(options_.state_options.imu_model,options_.vec_da)-Eigen::Matrix3d::Identity()).norm()>1e-8||
        options_.vec_tg.norm()>1e-8||
        (ov_core::quat_2_Rot(options_.q_ACCtoIMU)-Eigen::Matrix3d::Identity()).norm()>1e-8||
        (ov_core::quat_2_Rot(options_.q_GYROtoIMU)-Eigen::Matrix3d::Identity()).norm()>1e-8))
      throw std::runtime_error("P28-E static start requires identity fixed IMU calibration, native ZUPT/dynamic init and startup prior off");
    if(health_gate_&&(!independent_fast_||tof_fusion_))
      throw std::runtime_error("P28-E health gate currently requires independent fast and ToF off/observe");
    app_=std::make_unique<ObservableVio>(options_);
    if(static_start_)app_->enable_static_start(static_window_);
    app_->set_raviro_active_visualization(active_viz_);
    if(independent_fast_)
      predictor_=std::make_unique<FastPrediction>(options_.state_options,options_.imu_noises,
                   options_.gravity_mag,fast_anchor_ms_*1e-3,fast_gap_ms_*1e-3);
    app_->set_raviro_async_policy(async_landmarks_,static_cast<size_t>(effective_down_budget),
                                  static_cast<size_t>(down_msckf_reserve));
    odom_=create_publisher<Odom>("/raviro/odometry",10);
    fast_=create_publisher<Odom>("/raviro/imu_propagate",10);
    diagnostics_=create_publisher<std_msgs::msg::String>("/raviro/p28_diagnostics",10);
    if(health_gate_)health_pub_=create_publisher<std_msgs::msg::String>("/raviro/p28_health",10);
    if(candidates_){
      candidate_odom_=create_publisher<Odom>("/raviro/odometry_untrusted",10);
      candidate_fast_=create_publisher<Odom>("/raviro/imu_propagate_untrusted",10);
    }
    tracks_=create_publisher<Image>("/raviro/debug/openvins_tracks",rclcpp::SensorDataQoS());
    rclcpp::SubscriptionOptions imu_options;
    if(parallel_input_) {
      imu_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      imu_options.callback_group=imu_group_;
    }
    imu_sub_=create_subscription<Imu>(imu_topic,rclcpp::SensorDataQoS(),
      [this](Imu::ConstSharedPtr m){receive_imu(m);},imu_options);
    // Same ROS2 ApproximateTime policy/queue as upstream native stereo; a
    // physical skew bound prevents accidental pairing with adjacent frames.
    left_=std::make_unique<message_filters::Subscriber<Image>>(this,topics_[0],rmw_qos_profile_sensor_data);
    right_=std::make_unique<message_filters::Subscriber<Image>>(this,topics_[1],rmw_qos_profile_sensor_data);
    sync_=std::make_unique<message_filters::Synchronizer<Policy>>(Policy(10),*left_,*right_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(skew*1e-3));
    sync_->registerCallback(std::bind(&Node::receive_stereo,this,std::placeholders::_1,std::placeholders::_2));
    if(ncam_==3)
      down_=create_subscription<Image>(topics_[2],rclcpp::SensorDataQoS(),
        [this](Image::ConstSharedPtr m){receive_camera(2,m,nullptr);});
    if(tof_mode_!="off") {
      if(tof_debug_||tof_mode_=="observe")
        tof_plane_pub_=create_publisher<std_msgs::msg::String>("/raviro/tof_plane",10);
      tof_sub_=create_subscription<Image>(tof_topic_,rclcpp::SensorDataQoS(),
        [this](Image::ConstSharedPtr m){receive_tof(m);});
    }
    RCLCPP_INFO(get_logger(),"P28-C bias_startup_prior=%d tof_mode=%s (not flight validated)",
      int(bool(bias_prior_)),tof_mode_.c_str());
    RCLCPP_INFO(get_logger(),"P28-A OpenVINS %s; common shift %.9f, down shift %.9f, reorder %.1f ms; async landmarks=%d front SLAM=%d down SLAM=%d; IMU pose, NOT flight validated",
      ncam_==2?"stereo":"stereo+down", common_,offset_[2],reorder,int(async_landmarks_),
      options_.state_options.max_slam_features-effective_down_budget,effective_down_budget);
    RCLCPP_INFO(get_logger(),"P28-D fast=%d active_viz=%d deadline=%.1f ms IMU priority=%.1f ms",
       int(independent_fast_),int(active_viz_),deadline_ms_,imu_priority_ms_);
    try {
      if(independent_fast_)fast_worker_=std::thread(&Node::work_fast,this);
      worker_=std::thread(&Node::work,this);
    } catch(...) {
      {std::lock_guard<std::mutex> l(mtx_);stop_=true;}
      fast_cv_.notify_all();
      if(fast_worker_.joinable())fast_worker_.join();
      throw;
    }
  }
  bool parallel_input_enabled() const {return parallel_input_;}
  ~Node() override {
    {std::lock_guard<std::mutex> l(mtx_); stop_=true;}
    cv_.notify_all();fast_cv_.notify_all();
    if(worker_.joinable())worker_.join();
    if(fast_worker_.joinable())fast_worker_.join();
  }
 private:
  void configure_extensions() {
    const bool bias_enable=declare_parameter<bool>("bias.startup_prior",false);
    BiasPriorOptions b;
    b.window_sec=declare_parameter<double>("bias.prior_window_sec",.9);
    b.search_sec=declare_parameter<double>("bias.prior_search_sec",4.);
    b.sigma_floor=declare_parameter<double>("bias.prior_sigma_rad_s",.0007);
    b.age_sigma=declare_parameter<double>("bias.prior_age_rw",.00015);
    if(!std::isfinite(b.window_sec)||b.window_sec<.6||b.window_sec>2.||
       !std::isfinite(b.search_sec)||b.search_sec<b.window_sec+.3||b.search_sec>10.||
       !std::isfinite(b.sigma_floor)||b.sigma_floor<.0003||
       !std::isfinite(b.age_sigma)||b.age_sigma<.00005)
      throw std::runtime_error("invalid startup gyro prior parameters");
    if(bias_enable){
      if(options_.init_options.init_dyn_use||options_.try_zupt||
         options_.state_options.do_calib_imu_intrinsics)
        throw std::runtime_error("startup prior requires native static initializer, fixed IMU calibration, ZUPT off");
      bias_prior_=std::make_unique<StartupBias>(b);bias_prior_status_="collecting";
    }

    tof_mode_=declare_parameter<std::string>("tof.mode","off");
    tof_topic_=declare_parameter<std::string>("tof.topic","/tofsense_m/depth_image");
    tof_frame_=declare_parameter<std::string>("tof.frame_id","tofsense_m_link");
    tof_debug_=declare_parameter<bool>("tof.debug",false);
    const auto model=declare_parameter<std::string>("tof.distance_model","axial");
    if(model=="axial")tof_geometry_.model=DistanceModel::Axial;
    else if(model=="radial")tof_geometry_.model=DistanceModel::Radial;
    else throw std::runtime_error("tof.distance_model must be axial or radial");
    tof_geometry_.fov_x=declare_parameter<double>("tof.fov_x_deg",45.);
    tof_geometry_.fov_y=declare_parameter<double>("tof.fov_y_deg",45.);
    tof_geometry_.min_range=declare_parameter<double>("tof.min_range_m",.05);
    tof_geometry_.max_range=declare_parameter<double>("tof.max_range_m",3.);
    tof_geometry_.scale=declare_parameter<double>("tof.range_scale",1.);
    tof_geometry_.offset=declare_parameter<double>("tof.range_offset_m",0.);
    tof_geometry_.inlier_m=declare_parameter<double>("tof.inlier_m",.03);
    tof_geometry_.max_rms_m=declare_parameter<double>("tof.max_rms_m",.018);
    tof_geometry_.coverage=declare_parameter<double>("tof.min_coverage",.55);
    tof_geometry_.flip_u=declare_parameter<bool>("tof.flip_u",false);
    tof_geometry_.flip_v=declare_parameter<bool>("tof.flip_v",false);
    tof_geometry_.transpose=declare_parameter<bool>("tof.transpose",false);
    const auto K=declare_parameter<std::vector<double>>("tof.K",std::vector<double>{});
    const auto K_size=declare_parameter<int>("tof.K_size",8);
    if(!K.empty()){
      if(K.size()!=4||(K_size!=4&&K_size!=8))throw std::runtime_error("tof.K must contain fx,fy,cx,cy with tof.K_size=4 or 8");
      std::copy(K.begin(),K.end(),tof_geometry_.K.begin());tof_geometry_.calibration_size=K_size;
    }
    tof_offset_=declare_parameter<double>("tof.timestamp_offset_sec",0.);
    if((tof_mode_!="off"&&tof_mode_!="observe"&&tof_mode_!="fuse")||
       !valid_geometry(tof_geometry_)||!std::isfinite(tof_offset_)||std::abs(tof_offset_)>.5||
       tof_topic_.empty()||tof_frame_.empty())
      throw std::runtime_error("invalid ToF mode, geometry or timestamp");
    TofFusionOptions f;
    f.sigma_m=declare_parameter<double>("tof.sigma_m",.045);
    f.stamp_sigma_sec=declare_parameter<double>("tof.stamp_sigma_ms",25.)*.001;
    f.match_sec=declare_parameter<double>("tof.match_ms",18.)*.001;
    f.max_tilt_deg=declare_parameter<double>("tof.max_floor_tilt_deg",12.);
    f.max_residual_m=declare_parameter<double>("tof.max_residual_m",.15);
    f.max_update_hz=declare_parameter<double>("tof.max_update_hz",10.);
    f.forget_sec=declare_parameter<double>("tof.forget_sec",.8);
    const bool confirmed=declare_parameter<bool>("tof.extrinsic_confirmed",false);
    const auto T=declare_parameter<std::vector<double>>("tof.T_imu_tof",std::vector<double>{});
    if(!T.empty()){
      if(T.size()!=16||!std::all_of(T.begin(),T.end(),[](double x){return std::isfinite(x);})||
         std::abs(T[12])+std::abs(T[13])+std::abs(T[14])+std::abs(T[15]-1.)>1e-8)
        throw std::runtime_error("tof.T_imu_tof must be a row-major 4x4 transform");
      for(int r=0;r<3;++r){
        for(int c=0;c<3;++c)f.R_I_T(r,c)=T[4*r+c];
        f.t_I_T(r)=T[4*r+3];
      }
    }
    if(!valid_fusion(f))throw std::runtime_error("invalid ToF fusion noise or extrinsics");
    if(tof_mode_=="fuse"){
      if(!confirmed||T.size()!=16)throw std::runtime_error("ToF fusion requires explicit T_imu_tof and extrinsic_confirmed=true; use observe for calibration");
      if(options_.try_zupt)throw std::runtime_error("ToF candidate requires ZUPT-off native camera epochs");
      tof_fusion_=std::make_unique<TofFusion>(f);
    }
  }
  void receive_tof(const Image::ConstSharedPtr& m) {
    const auto begin=Clock::now();
    const double t=seconds(m->header.stamp)+tof_offset_;
    std::optional<TofPlane> plane;
    const char* reason="format_or_frame";
    if(m->encoding=="32FC1"&&m->header.frame_id==tof_frame_&&
       (m->width==4||m->width==8)&&m->height==m->width){
      auto depth=decode_depth(m->data,int(m->width),int(m->height),m->step,m->is_bigendian!=0);
      reason="decode";
      if(depth){plane=fit_plane(t,int(m->width),*depth,tof_geometry_);reason=plane?"ok":"plane";}
    }
    const double fit_ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
    {
      std::lock_guard<std::mutex> l(mtx_);
      if(stop_||failed_)return;
      ++tof_received_;
      tof_fit_ms_=fit_ms;tof_fit_max_ms_=std::max(tof_fit_max_ms_,fit_ms);tof_fit_total_ms_+=fit_ms;
      if(std::isfinite(last_imu_input_)&&std::isfinite(t)){
        tof_arrival_lag_ms_=(last_imu_input_-t)*1e3;
        tof_arrival_abs_max_ms_=std::max(tof_arrival_abs_max_ms_,std::abs(tof_arrival_lag_ms_));
      }
      if(plane) {
        ++tof_valid_;last_tof_plane_=*plane;
        if(tof_fusion_)tof_queue_.push(*plane);
      }else {
        ++tof_invalid_;
        if(std::string(reason)=="format_or_frame")++tof_format_reject_;
        else if(std::string(reason)=="decode")++tof_decode_reject_;
        else ++tof_plane_reject_;
      }
    }
    if(tof_plane_pub_) {
      std_msgs::msg::String msg;std::ostringstream out;
      out<<std::fixed<<std::setprecision(9)<<"stamp_imu="<<t<<" valid="<<int(bool(plane))
        <<" reason="<<reason<<" fit_ms="<<std::setprecision(3)<<fit_ms;
      if(plane)out<<std::setprecision(6)<<" normal_t="<<plane->normal.x()<<","<<plane->normal.y()<<","<<plane->normal.z()
        <<" distance_m="<<plane->distance<<" inliers="<<plane->inliers<<" valid_zones="<<plane->valid<<" rms_m="<<plane->rms;
      msg.data=out.str();tof_plane_pub_->publish(msg);
    }
  }
  void update_extensions(const Queue::Entry& cam) {
    auto st=app_->get_state();
    if(bias_prior_&&!bias_prior_done_){
      if(!app_->initialized()&&cam.group==0)
        bias_prior_->front(cam.stamp+common_,app_->stereo_pixels(),options_.gravity_mag);
      if(!app_->initialized()){
        if(bias_prior_->prior())bias_prior_status_="candidate_ready";
        else if(bias_prior_->finished())bias_prior_status_="search_expired";
      }
      if(app_->initialized()){
        bias_prior_done_=true;
        const auto& p=bias_prior_->prior();
        if(!p)bias_prior_status_="no_static_evidence";
        else if(!StartupBias::independent(*p,app_->initialized_time()+common_,options_.init_options.init_window_time))
          bias_prior_status_="overlap_or_old";
        else {
          const auto variance=bias_prior_->aged_variance(*p,st->_timestamp+common_,options_.imu_noises.sigma_wb);
          bias_prior_sigma_=variance.cwiseSqrt();
          bool accepted=apply_startup_gyro_prior(st,*p,variance,bias_prior_nis_);
          bias_prior_status_=accepted?"accepted":"rejected";
          if(accepted)app_->get_propagator()->invalidate_cache();
        }
      }
    }
    if(!tof_fusion_||!app_->initialized()||st->_timestamp!=cam.stamp||st->_timestamp<=last_backend_)return;
    const double t=st->_timestamp+common_;
    bool changed=tof_fusion_->expire(st,t);
    std::optional<TofPlane> match;
    {
      std::lock_guard<std::mutex> l(mtx_);
      match=tof_queue_.match(t,tof_fusion_->match_sec(),last_imu_);
    }
    if(match){
      double max_w=0.;bool safe=true;size_t n=0;double nearest=INFINITY;
      for(const auto& i:tof_motion_){
        const double diff=std::abs(i.timestamp-t);
        if(diff>.045)continue;
        ++n;nearest=std::min(nearest,diff);
        max_w=std::max(max_w,i.wm.norm());
        if(std::abs(i.am.norm()-options_.gravity_mag)>3.5)safe=false;
      }
      safe=safe&&n>=2&&nearest<.025;
      changed=tof_fusion_->update(st,*match,t,max_w,safe)||changed;
    }
    if(changed)app_->get_propagator()->invalidate_cache();
  }
  void receive_imu(const Imu::ConstSharedPtr& m) {
    ov_core::ImuData d;
    d.timestamp=seconds(m->header.stamp);
    d.wm<<m->angular_velocity.x,m->angular_velocity.y,m->angular_velocity.z;
    d.am<<m->linear_acceleration.x,m->linear_acceleration.y,m->linear_acceleration.z;
    {
      std::lock_guard<std::mutex> l(mtx_);
      if(stop_||failed_)return;
      if(!d.wm.allFinite()||!d.am.allFinite()||!std::isfinite(d.timestamp)||d.timestamp<=last_imu_input_) {
        ++imu_reject_; return;
      }
      if(imus_.size()>=static_cast<size_t>(imu_limit_)||
         (independent_fast_&&fast_imus_.size()>=static_cast<size_t>(imu_limit_))) {
        failed_=true;
        RCLCPP_ERROR(get_logger(),"P28 IMU queue overflow: stopping estimator, never skip IMU samples silently");
      }else{
        if(impact_adapt_||health_gate_){
          const auto noise=impact_noise(d.wm,d.am,impact_accel_,impact_gyro_);
          const bool gap=std::isfinite(last_imu_input_)&&d.timestamp-last_imu_input_>fast_gap_ms_*1e-3;
          if(noise.impact||gap){
            std::lock_guard<std::mutex> output(health_output_mtx_);
            if(noise.impact){latest_impact_=d.timestamp;++impact_samples_;}
            if(gap){latest_gap_=d.timestamp;++imu_gaps_;}
            const bool was_valid=pose_valid_.exchange(false);
            fast_valid_=false;
            if(was_valid&&health_pub_)send_health(d.timestamp,gap?"imu_gap_pending":"impact_pending");
          }
          if(impact_adapt_){
            d.raviro_gyro_var_scale=noise.gyro;d.raviro_accel_var_scale=noise.accel;
          }
        }
        last_imu_input_=d.timestamp;raw_time_=d.timestamp;imus_.push_back(d);
        if(independent_fast_)fast_imus_.push_back(d);
      }
    }
    cv_.notify_one();fast_cv_.notify_one();
  }
  void receive_stereo(const Image::ConstSharedPtr& a,const Image::ConstSharedPtr& b) {receive_camera(0,a,b);}
  void receive_camera(int group,const Image::ConstSharedPtr& a,const Image::ConstSharedPtr& b) {
    const double raw=seconds(a->header.stamp);
    ++received_[group];
    // Preserve exact native front throttle (and P28 ablation). Only down
    // uses the independent phase-locked gate, robust to timestamp jitter.
    if(group==2 && down_rate_) {
      if(!down_rate_->accept(raw)) {++rate_drop_[group];return;}
    } else if(group==0 && front_rate_) {
      if(!front_rate_->accept(raw)) {++rate_drop_[group];return;}
    } else {
      if(raw<last_camera_input_[group]+1./options_.track_frequency) {++rate_drop_[group];return;}
      last_camera_input_[group]=raw;
    }
    QueuedCamera queued; auto& d=queued.data;
    d.timestamp=group==0?raw:Queue::retime(raw,offset_[2],common_);
    if(prepare_ahead_&&deadline_ms_>0.){
      std::lock_guard<std::mutex> l(mtx_);
      if(stop_||failed_)return;
      if(last_imu_input_-(d.timestamp+common_)>deadline_ms_*1e-3){
        ++prep_deadline_drop_[group];return;
      }
    }
    try {
      for(int i=0;i<(b?2:1);++i) {
        const auto& msg=i==0?a:b;
        int id=group+i;
        const auto view=cv_bridge::toCvShare(msg,"mono8");
        if(view->image.cols!=dimensions_[id][0]||view->image.rows!=dimensions_[id][1])
          throw std::runtime_error("image dimensions differ from fixed calibration");
        d.sensor_ids.push_back(id);
        if(share_input_) {queued.owners[i]=view;d.images.push_back(view->image);}
        else d.images.push_back(view->image.clone());
        d.masks.push_back(options_.use_mask?options_.masks.at(id):
            (share_input_?empty_masks_[id]:cv::Mat(cv::Mat::zeros(view->image.size(),CV_8UC1))));
      }
      if(prepare_ahead_){
        const auto start=Clock::now();
        ov_core::TrackKLT::prepare_camera(d,options_.histogram_method);
        const double ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
        // Camera callbacks are serialized; atomics for worker diagnostics.
        prep_sum_[group].store(prep_sum_[group].load()+ms);
        ++prep_count_[group];
      }
    }catch(const std::exception& e){
      ++bad_image_[group]; RCLCPP_WARN(get_logger(),"P28 camera %d: %s",group,e.what());return;
    }
    {
      std::lock_guard<std::mutex> l(mtx_);
      if(stop_||failed_)return;
      if(std::isfinite(last_imu_input_)) {
        const double lag_ms=(last_imu_input_-(d.timestamp+common_))*1e3;
        arrival_lag_last_[group]=lag_ms;
        arrival_lag_max_[group]=std::max(arrival_lag_max_[group],lag_ms);
      }
      queue_->push(d.timestamp,group,std::move(queued));
      queue_max_=std::max(queue_max_,queue_->size());
    }
    cv_.notify_one();
  }
  // Single estimator owner. IMU samples are fed before matching camera events
  // and only a camera whose time is bracketed by received IMU is ever dequeued.
  void work() {
    try {
      while(true) {
        ov_core::ImuData imu;
        bool have_imu=false;
        std::optional<Queue::Entry> cam;
        {
          std::unique_lock<std::mutex> l(mtx_);
          cv_.wait(l,[&]{return stop_||failed_||!imus_.empty()||queue_->ready(last_imu_-common_);});
          if(stop_||failed_)break;
          // Deadline relative to newest accepted IMU (same calibrated
          // clock), never wall time; do not treat a stale frame as timely.
          if(deadline_ms_>0.&&std::isfinite(last_imu_input_))
            queue_->discard_before(last_imu_input_-common_-deadline_ms_*1e-3);
          const bool priority=imu_priority_ms_>0.&&!imus_.empty()&&
              (!std::isfinite(last_imu_)||last_imu_input_-last_imu_>imu_priority_ms_*1e-3);
          if(priority)++imu_priority_count_;
          else cam=queue_->pop(last_imu_-common_);
          if(!cam&&!imus_.empty()) {imu=imus_.front();imus_.pop_front();have_imu=true;}
        }
        if(cam) {
          if(cam->stamp+common_<first_imu_) {++unbracketed_;continue;}
          const auto begin=Clock::now();
          app_->feed_measurement_camera(cam->value.data);
          update_extensions(*cam);
          ++processed_[cam->group];
          const auto& stages=app_->get_raviro_stage_ms();
          for(size_t i=0;i<stages.size();++i)
            stage_sum_[cam->group][i]+=std::max(0.,stages[i]);
          if(!prepare_ahead_||cam->stamp-last_track_scan_[cam->group]>=.5) {
            const auto c=app_->tracks_at(cam->stamp);
            for(int id:cam->value.data.sensor_ids) track_counts_[id]=c[id];
            last_track_scan_[cam->group]=cam->stamp;
          }
          const auto s=app_->get_state();
          if(app_->initialized() && s->_timestamp>last_backend_) publish_backend();
          if(debug_&&tracks_->get_subscription_count()) {
            auto img=app_->get_historical_viz_image();
            if(!img.empty()){
              std_msgs::msg::Header header; header.stamp=timestamp(cam->stamp+common_);
              header.frame_id="openvins_tracks";
              tracks_->publish(*cv_bridge::CvImage(header,"bgr8",img).toImageMsg());
            }
          }
          const double ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
          last_camera_ms_=ms; max_camera_ms_=std::max(ms,max_camera_ms_);
          camera_total_ms_[cam->group]+=ms;
          camera_group_max_ms_[cam->group]=std::max(camera_group_max_ms_[cam->group],ms);
        }else if(have_imu) {
          if(!std::isfinite(last_imu_))first_imu_=imu.timestamp;
          last_imu_=imu.timestamp;
          app_->static_imu(imu);
          app_->feed_measurement_imu(imu);
          if(bias_prior_&&!bias_prior_done_&&!app_->initialized())bias_prior_->imu(imu.timestamp,imu.wm,imu.am);
          if(tof_fusion_){
            tof_motion_.push_back(imu);
            while(!tof_motion_.empty()&&(tof_motion_.size()>512||tof_motion_.front().timestamp<imu.timestamp-.3))
              tof_motion_.pop_front();
            if(app_->initialized()&&tof_fusion_->active()&&
               tof_fusion_->expire(app_->get_state(),imu.timestamp))
              app_->get_propagator()->invalidate_cache();
          }
          if(!independent_fast_&&fast_hz_>0.&&imu.timestamp>=last_fast_+1./fast_hz_) publish_fast(imu.timestamp);
        }
        if(last_imu_-last_diag_>=1.)publish_diagnostics();
      }
    }catch(const std::exception& e){
      {std::lock_guard<std::mutex> l(mtx_);failed_=true;}
      fast_cv_.notify_all();
      RCLCPP_ERROR(get_logger(),"P28 estimator stopped: %s",e.what());
    }
    if(failed_) {
      if(health_gate_){std::lock_guard<std::mutex> output(health_output_mtx_);pose_valid_=false;fast_valid_=false;send_health(last_imu_,"failed");}
      std_msgs::msg::String m;m.data="FAILED: estimator stopped, inspect log; no further odometry";diagnostics_->publish(m);
    }
  }
  static void pose(Odom& m,const Eigen::Vector4d& q,const Eigen::Vector3d& p,double t) {
    m.header.stamp=timestamp(t); m.header.frame_id="odom"; m.child_frame_id="imu";
    // Same JPL G->I to ROS Hamilton I->G convention as upstream ROS2Visualizer.
    m.pose.pose.orientation.x=q.x(); m.pose.pose.orientation.y=q.y();
    m.pose.pose.orientation.z=q.z(); m.pose.pose.orientation.w=q.w();
    m.pose.pose.position.x=p.x();m.pose.pose.position.y=p.y();m.pose.pose.position.z=p.z();
  }
  void send_health(double t,const char* reason) {
    if(!health_pub_)return;
    std_msgs::msg::String msg;
    std::ostringstream out;
    const auto mode=health_mode_.load();
    out<<std::fixed<<std::setprecision(6)<<"stamp_imu="<<std::max(t,raw_time_.load())<<" state="
       <<health_name(failed_?Health::LOST:(!pose_valid_.load()&&mode==Health::TRACKING?Health::DEGRADED:mode))
       <<" pose_valid="<<int(pose_valid_.load()&&!failed_)<<" prediction_valid="<<int(fast_valid_.load()&&!failed_)
       <<" epoch="<<health_epoch_.load()<<" reason="<<reason
       <<" last_support="<<support_stamp_.load()<<" last_impact="<<latest_impact_.load()
       <<" last_gap="<<latest_gap_.load()<<" approved_anchor="<<approved_anchor_.load();
    msg.data=out.str();health_pub_->publish(msg);
  }
  // Access only holding health_output_mtx_. No queue lock may be acquired here.
  bool trusted(double t,double anchor) {
    return !health_gate_||(pose_valid_.load()&&anchor>=approved_anchor_.load()&&
      latest_impact_.load()<=approved_anchor_.load()&&latest_gap_.load()<=approved_anchor_.load()&&
      t-support_stamp_.load()<=.40);
  }
  void publish_backend() {
    const auto s=app_->get_state();
    const auto q=s->_imu->quat(); const auto p=s->_imu->pos();
    const Eigen::Vector3d v=s->_imu->Rot()*s->_imu->vel();
    auto cov=ov_msckf::StateHelper::get_marginal_covariance(s,{s->_imu->pose()->p(),s->_imu->pose()->q()});
    auto vcov=ov_msckf::StateHelper::get_marginal_covariance(s,{s->_imu->v()});
    if(!q.allFinite()||!p.allFinite()||!v.allFinite()||!cov.allFinite()||!vcov.allFinite())
      throw std::runtime_error("nonfinite backend state, suppress odometry");
    Odom m; pose(m,q,p,s->_timestamp+common_);
    m.twist.twist.linear.x=v.x();m.twist.twist.linear.y=v.y();m.twist.twist.linear.z=v.z();
    Eigen::Matrix3d cv=s->_imu->Rot()*vcov*s->_imu->Rot().transpose();
    for(int r=0;r<6;++r)for(int c=0;c<6;++c)m.pose.covariance[6*r+c]=cov(r,c);
    for(int r=0;r<3;++r)for(int c=0;c<3;++c)m.twist.covariance[6*r+c]=cv(r,c);
    for(int i=3;i<6;++i)m.twist.covariance[6*i+i]=1e6; // angular rate not a backend state
    last_backend_=s->_timestamp;
    if(independent_fast_) {
      const auto snapshot=FastSnapshot::capture(s,app_->initialized_time());
      {std::lock_guard<std::mutex> l(mtx_);pending_fast_=snapshot;}
      fast_cv_.notify_one();
    }
    if(health_gate_){
      const auto& fc=app_->get_raviro_fusion_counters();
      const size_t total=fc.msckf_accepted[0]+fc.msckf_accepted[1]+fc.slam_accepted[0]+fc.slam_accepted[1];
      const size_t accepted=total-last_accepted_;last_accepted_=total;
      const double t=s->_timestamp+common_;
      if(!health_epoch_.load())health_epoch_=static_cast<int64_t>(std::llround((app_->initialized_time()+common_)*1e9));
      const Eigen::Vector3d gravity_axis=s->_imu->Rot().col(2);
      const Eigen::Matrix3d tilt_project=Eigen::Matrix3d::Identity()-gravity_axis*gravity_axis.transpose();
      const double tilt_var=(tilt_project*cov.bottomRightCorner<3,3>()*tilt_project).trace();
      std::lock_guard<std::mutex> output(health_output_mtx_);
      const double gap=latest_gap_.load();
      const auto mode=health_.observe(t,accepted,latest_impact_.load(),
          gap>app_->initialized_time()+common_?gap:-INFINITY,
          std::sqrt(cov.topLeftCorner<3,3>().trace()),
          std::sqrt(vcov.trace()),std::sqrt(std::max(0.,tilt_var)));
      health_mode_=mode;support_stamp_=health_.last_support();
      // The first newly qualified posterior is a barrier for the fast worker;
      // don't publish a prediction from a pre-recovery snapshot.
      const double now=raw_time_.load();
      const bool fresh=now-t<=fast_anchor_ms_*1e-3&&now-support_stamp_.load()<=.40;
      if(mode==Health::TRACKING&&fresh&&!pose_valid_.load())approved_anchor_=t;
      pose_valid_=mode==Health::TRACKING&&fresh;
      if(!pose_valid_)fast_valid_=false;
      if(!failed_&&trusted(t,t))odom_->publish(m);
      send_health(t,"backend");
    }else if(!failed_)odom_->publish(m);
    if(!failed_&&candidate_odom_&&candidate_odom_->get_subscription_count())candidate_odom_->publish(m);
  }
  void publish_fast(double t) {
    // Upstream fast propagation and native one-second post-init guard.
    if(!app_->initialized()||t-app_->initialized_time()<1.||t<=last_fast_)return;
    Eigen::Matrix<double,13,1> x;
    Eigen::Matrix<double,12,12> c;
    if(!app_->get_propagator()->fast_state_propagate(app_->get_state(),t,x,c))return;
    send_fast(t,x,c,t);
  }
  bool send_fast(double t,const Eigen::Matrix<double,13,1>& x,const Eigen::Matrix<double,12,12>& c,double anchor) {
    if(!x.allFinite()||!c.allFinite())throw std::runtime_error("nonfinite propagated state");
    Odom m; pose(m,x.segment<4>(0),x.segment<3>(4),t);
    m.twist.twist.linear.x=x(7);m.twist.twist.linear.y=x(8);m.twist.twist.linear.z=x(9);
    m.twist.twist.angular.x=x(10);m.twist.twist.angular.y=x(11);m.twist.twist.angular.z=x(12);
    constexpr int map[6]={3,4,5,0,1,2};
    for(int i=0;i<6;++i)for(int j=0;j<6;++j){
      m.pose.covariance[6*i+j]=c(map[i],map[j]);m.twist.covariance[6*i+j]=c(i+6,j+6);
    }
    if(failed_)return false;
    last_fast_=t;
    if(candidate_fast_&&candidate_fast_->get_subscription_count())candidate_fast_->publish(m);
    if(!health_gate_){fast_->publish(m);return true;}
    std::lock_guard<std::mutex> output(health_output_mtx_);
    if(!trusted(t,anchor)){
      const bool was_fast=fast_valid_.exchange(false);
      const bool expired=t-support_stamp_.load()>.40&&pose_valid_.exchange(false);
      if(was_fast||expired)send_health(t,"visual_support_or_anchor");
      return false;
    }
    if(failed_)return false;
    fast_->publish(m);
    if(!fast_valid_.exchange(true))send_health(t,"fast_requalified");
    return true;
  }
  void work_fast() {
    try {
      RateGate gate(fast_hz_,std::min(.001,.1/fast_hz_));
      while(true) {
        std::deque<ov_core::ImuData> batch;
        std::optional<FastSnapshot> snapshot;
        {
          std::unique_lock<std::mutex> l(mtx_);
          fast_cv_.wait(l,[&]{return stop_||failed_||!fast_imus_.empty()||pending_fast_.has_value();});
          if(stop_||failed_)break;
          batch.swap(fast_imus_);snapshot.swap(pending_fast_);
        }
        for(const auto& i:batch)predictor_->feed(i);
        if(snapshot){predictor_->reset(*snapshot);++fast_snapshots_;}
        if(batch.empty())continue;
        const double t=batch.back().timestamp;
        if(!gate.accept(t))continue;
        Eigen::Matrix<double,13,1> x;
        Eigen::Matrix<double,12,12> c;
        const auto start=Clock::now();
        const auto result=predictor_->predict(t,x,c);
        fast_anchor_age_.store((t-predictor_->anchor())*1e3);
        if(result!=FastResult::Ok) {
          if(result==FastResult::Stale)++fast_stale_;
          else if(result==FastResult::Gap)++fast_gap_;
          else if(result==FastResult::Unbracketed)++fast_unbracketed_;
          if(health_gate_){
            std::lock_guard<std::mutex> output(health_output_mtx_);
            const bool was_fast=fast_valid_.exchange(false);
            const bool expired=t-support_stamp_.load()>.40&&pose_valid_.exchange(false);
            if(was_fast||expired)send_health(t,"fast_prediction_unavailable");
          }
          continue;
        }
        // Suppress catch-up bursts when this worker itself gets descheduled.
        {std::lock_guard<std::mutex> l(mtx_);
          if(stop_||failed_)break;
          if(last_imu_input_-t>fast_lag_ms_*1e-3){
            ++fast_overage_;
            if(health_gate_){
              std::lock_guard<std::mutex> output(health_output_mtx_);
              if(fast_valid_.exchange(false))send_health(t,"fast_overage");
            }
            continue;
          }}
        fast_predict_ms_.store(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
        if(send_fast(t,x,c,predictor_->anchor()))++fast_published_;
      }
    }catch(const std::exception& e) {
      {std::lock_guard<std::mutex> l(mtx_);failed_=true;}
      cv_.notify_all();
      RCLCPP_ERROR(get_logger(),"P28-D independent prediction stopped: %s",e.what());
    }
  }
  void publish_diagnostics() {
    last_diag_=last_imu_;
    std::ostringstream s;
    const auto st=app_->get_state();
    const auto& fc=app_->get_raviro_fusion_counters();
    ov_msckf::raviro_async::Counts active{};
    for(const auto& l:st->_features_SLAM)
      if(l.second->_unique_camera_id>=0&&l.second->_unique_camera_id<3)
        ++active[l.second->_unique_camera_id==2?1:0];
    auto pair=[&](const char* label,const ov_msckf::raviro_async::Counts& v) {
      s<<" "<<label<<"="<<v[0]<<","<<v[1];
    };
    s<<std::fixed<<std::setprecision(3)<<"initialized="<<app_->initialized()
      <<" async_landmarks="<<int(async_landmarks_)
      <<" down_phase_gate="<<int(bool(down_rate_))
      <<" stereo_processed="<<processed_[0]<<" down_processed="<<processed_[2]
      <<" tracks_remaining="<<track_counts_[0]<<","<<track_counts_[1]<<","<<track_counts_[2]
      <<" native_msckf_points="<<app_->get_good_features_MSCKF().size()
      <<" slam_points="<<st->_features_SLAM.size()
      <<" cam_ms="<<last_camera_ms_<<" cam_max_ms="<<max_camera_ms_
      <<" unbracketed="<<unbracketed_
      <<" clones="<<st->_clones_IMU.size();
    if(!st->_clones_IMU.empty())
      s<<" clone_span_ms="<<(st->_clones_IMU.rbegin()->first-st->_clones_IMU.begin()->first)*1e3;
    const Eigen::Vector3d bg=st->_imu->bias_g(),ba=st->_imu->bias_a();
    s<<std::setprecision(6)<<" bg="<<bg.x()<<","<<bg.y()<<","<<bg.z()
      <<" ba="<<ba.x()<<","<<ba.y()<<","<<ba.z()<<std::setprecision(3);
    pair("promotion_candidates",fc.promotion_candidates);
    pair("msckf_attempted",fc.msckf_attempted);pair("msckf_accepted",fc.msckf_accepted);
    pair("msckf_pixels",fc.msckf_pixels);
    pair("slam_attempted",fc.slam_attempted);pair("slam_accepted",fc.slam_accepted);
    pair("slam_pixels",fc.slam_pixels);
    pair("slam_init_attempted",fc.init_attempted);pair("slam_init_accepted",fc.init_accepted);
    pair("slam_init_pixels",fc.init_pixels);pair("slam_active",active);
    s<<" bias_prior="<<bias_prior_status_<<" bias_prior_nis="<<bias_prior_nis_;
    if(bias_prior_){
      const auto& e=bias_prior_->evidence();
      s<<" bias_stereo_frames="<<e.stereo_frames<<" bias_anchor_resets="<<e.anchor_resets
       <<" bias_visual_gap="<<e.time_gaps<<" bias_track_reject="<<e.track_reject
       <<" bias_pixel_reject="<<e.pixel_reject<<" bias_imu_span_reject="<<e.imu_span_reject
       <<" bias_imu_gap_reject="<<e.imu_gap_reject<<" bias_imu_motion_reject="<<e.imu_motion_reject
       <<" bias_imu_other_reject="<<e.imu_other_reject;
    }
    s<<" cam_mean_ms_by_group="<<camera_total_ms_[0]/std::max(size_t(1),processed_[0])
     <<","<<camera_total_ms_[2]/std::max(size_t(1),processed_[2])
     <<" cam_max_ms_by_group="<<camera_group_max_ms_[0]<<","<<camera_group_max_ms_[2];
    s<<" realtime_fast="<<int(independent_fast_)<<" active_viz="<<int(active_viz_)
     <<" front_phase_gate="<<int(bool(front_rate_))<<" parallel_input="<<int(parallel_input_)<<" shared_input="<<int(share_input_)
     <<" imu_priority_count="<<imu_priority_count_
     <<" fast_snapshots="<<fast_snapshots_.load()<<" fast_published="<<fast_published_.load()
     <<" fast_stale="<<fast_stale_.load()<<" fast_gap="<<fast_gap_.load()
     <<" fast_unbracketed="<<fast_unbracketed_.load()<<" fast_overage="<<fast_overage_.load()
     <<" fast_anchor_age_ms="<<fast_anchor_age_.load()<<" fast_predict_ms="<<fast_predict_ms_.load();
    for(int group:{0,2}) {
      s<<" native_stage_mean_ms_"<<group<<"=";
      for(size_t i=0;i<6;++i)s<<(i?",":"")<<stage_sum_[group][i]/std::max(size_t(1),processed_[group]);
    }
    if(bias_prior_&&bias_prior_->prior()){
      const auto& prior=*bias_prior_->prior();
      s<<std::setprecision(6)<<" bias_prior_samples="<<prior.samples
        <<" bias_prior_start_s="<<(prior.start-first_imu_)<<" bias_prior_end_s="<<(prior.end-first_imu_)
        <<" bias_prior_mean="<<prior.mean.x()<<","<<prior.mean.y()<<","<<prior.mean.z()
        <<" bias_prior_sigma="<<bias_prior_sigma_.x()<<","<<bias_prior_sigma_.y()<<","<<bias_prior_sigma_.z()
        <<std::setprecision(3);
    }
    if(static_start_){
      const auto& e=app_->static_evidence()->evidence();
      const auto& p=app_->static_evidence()->prior();
      s<<" static_start="<<(p?"seeded":"waiting")<<" static_frames="<<e.stereo_frames
       <<" static_anchor_resets="<<e.anchor_resets<<" static_track_reject="<<e.track_reject
       <<" static_pixel_reject="<<e.pixel_reject<<" static_imu_motion_reject="<<e.imu_motion_reject
       <<" static_imu_span_reject="<<e.imu_span_reject<<" static_imu_gap_reject="<<e.imu_gap_reject;
      if(p)s<<" static_samples="<<p->samples<<" static_bg="<<p->mean.transpose();
    }
    s<<" health="<<(health_gate_?health_name(health_mode_.load()):"off")
     <<" pose_valid="<<int(pose_valid_.load())<<" impact_samples="<<impact_samples_.load()
     <<" imu_gaps="<<imu_gaps_.load()<<" prepared="<<int(prepare_ahead_)
     <<" prep_mean_ms_by_group="<<prep_sum_[0].load()/std::max(size_t(1),prep_count_[0].load())
     <<","<<prep_sum_[2].load()/std::max(size_t(1),prep_count_[2].load());
    s<<" prep_deadline_drop="<<prep_deadline_drop_[0].load()<<","<<prep_deadline_drop_[2].load()
     <<" prediction_valid="<<int(fast_valid_.load());
    if(health_gate_) {
      std::lock_guard<std::mutex> output(health_output_mtx_);
      send_health(last_imu_,app_->initialized()?"heartbeat":"initializing");
    }
    s<<" tof_mode="<<tof_mode_;
    if(tof_fusion_){
      const auto& f=tof_fusion_->stats();
      s<<" tof_active="<<int(tof_fusion_->active())<<" tof_init="<<f.init<<" tof_updates="<<f.updates
       <<" tof_retire="<<f.retire<<" tof_geometry_reject="<<f.geometry_reject
       <<" tof_motion_reject="<<f.motion_reject<<" tof_innovation_reject="<<f.innovation_reject
       <<" tof_rate_skip="<<f.rate_skip<<" tof_plane_z="<<tof_fusion_->plane_z()
       <<" tof_height_m="<<f.height_m<<" tof_residual_m="<<f.residual_m<<" tof_nis="<<f.nis
       <<" tof_sigma_m="<<f.sigma_m<<" tof_match_ms="<<f.match_ms;
    }
    {
      std::lock_guard<std::mutex> l(mtx_);
      s<<" cam_queue="<<queue_->size()<<" imu_queue="<<imus_.size()
        <<" late="<<queue_->late<<" overflow="<<queue_->overflow<<" imu_reject="<<imu_reject_
        <<" stale="<<queue_->stale<<" stale_by_group="<<queue_->stale_by_group[0]<<","<<queue_->stale_by_group[2]
        <<" fast_imu_queue="<<fast_imus_.size()
        <<" late_by_group="<<queue_->late_by_group[0]<<","<<queue_->late_by_group[2]
        <<" overflow_by_group="<<queue_->overflow_by_group[0]<<","<<queue_->overflow_by_group[2]
        <<" cam_queue_max="<<queue_max_
        <<" arrival_lag_ms="<<arrival_lag_last_[0]<<","<<arrival_lag_last_[2]
        <<" arrival_lag_max_ms="<<arrival_lag_max_[0]<<","<<arrival_lag_max_[2];
      if(tof_mode_!="off"){
        s<<" tof_received="<<tof_received_<<" tof_valid="<<tof_valid_<<" tof_invalid="<<tof_invalid_
         <<" tof_matched="<<tof_queue_.matched<<" tof_stale="<<tof_queue_.stale
         <<" tof_duplicates="<<tof_queue_.duplicates<<" tof_overflow="<<tof_queue_.overflow
         <<" tof_queue="<<tof_queue_.size()
         <<" tof_format_reject="<<tof_format_reject_<<" tof_decode_reject="<<tof_decode_reject_
         <<" tof_plane_reject="<<tof_plane_reject_
         <<" tof_fit_ms="<<tof_fit_ms_<<" tof_fit_max_ms="<<tof_fit_max_ms_
         <<" tof_fit_mean_ms="<<tof_fit_total_ms_/std::max(size_t(1),tof_received_)
         <<" tof_arrival_lag_ms="<<tof_arrival_lag_ms_
         <<" tof_arrival_abs_max_ms="<<tof_arrival_abs_max_ms_;
        if(last_tof_plane_) {
          const auto& p=*last_tof_plane_;
          s<<" tof_last_age_ms="<<(last_imu_-p.stamp)*1e3<<" tof_inliers="<<p.inliers
           <<" tof_rms_m="<<p.rms<<" tof_normal_t="<<p.normal.x()<<","<<p.normal.y()<<","<<p.normal.z()
           <<" tof_distance_m="<<p.distance;
        }
      }
    }
    s<<" received="<<received_[0].load()<<","<<received_[2].load()
      <<" dropped_rate="<<rate_drop_[0].load()<<","<<rate_drop_[2].load()<<" bad_image="<<bad_image_[0].load()<<","<<bad_image_[2].load();
    std_msgs::msg::String m;m.data=s.str();diagnostics_->publish(m);
    RCLCPP_INFO(get_logger(),"%s",m.data.c_str());
  }
  ov_msckf::VioManagerOptions options_;
  std::unique_ptr<ObservableVio> app_;
  std::unique_ptr<Queue> queue_;
  int ncam_=0,imu_limit_=2048;
  double common_=0.,fast_hz_=120.;
  bool debug_=false,stop_=false,async_landmarks_=false;
  std::unique_ptr<RateGate> front_rate_,down_rate_;
  bool independent_fast_=false,active_viz_=true,parallel_input_=false,share_input_=false;
  bool static_start_=false,impact_adapt_=false,health_gate_=false,candidates_=false,prepare_ahead_=false;
  double static_window_=1.4,impact_accel_=30.,impact_gyro_=8.;
  HealthMonitor health_;
  size_t last_accepted_=0;
  std::atomic<Health> health_mode_{Health::WARMUP};
  std::atomic<bool> pose_valid_{false},fast_valid_{false};
  std::atomic<int64_t> health_epoch_{0};
  std::atomic<double> latest_impact_{-INFINITY},latest_gap_{-INFINITY},raw_time_{-INFINITY},approved_anchor_{-INFINITY},support_stamp_{-INFINITY};
  std::atomic<size_t> impact_samples_{0},imu_gaps_{0};
  std::mutex health_output_mtx_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::Publisher<Odom>::SharedPtr candidate_odom_,candidate_fast_;
  std::array<std::atomic<double>,3> prep_sum_{};
  std::array<std::atomic<size_t>,3> prep_count_{},prep_deadline_drop_{};
  std::array<double,3> last_track_scan_{-INFINITY,-INFINITY,-INFINITY};
  std::array<cv::Mat,3> empty_masks_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  double deadline_ms_=0.,imu_priority_ms_=0.,fast_anchor_ms_=400.,fast_gap_ms_=80.,fast_lag_ms_=40.;
  size_t imu_priority_count_=0;
  std::array<std::array<double,6>,3> stage_sum_{};
  std::unique_ptr<FastPrediction> predictor_;
  std::optional<FastSnapshot> pending_fast_;
  std::deque<ov_core::ImuData> fast_imus_;
  std::condition_variable fast_cv_;
  std::thread fast_worker_;
  std::atomic<size_t> fast_snapshots_{0},fast_published_{0},fast_stale_{0},
                      fast_gap_{0},fast_unbracketed_{0},fast_overage_{0};
  std::atomic<double> fast_anchor_age_{NAN},fast_predict_ms_{NAN};
  std::unique_ptr<StartupBias> bias_prior_;
  bool bias_prior_done_=false;
  std::string bias_prior_status_="off";
  double bias_prior_nis_=NAN;
  Eigen::Vector3d bias_prior_sigma_=Eigen::Vector3d::Constant(NAN);
  std::string tof_mode_="off",tof_topic_,tof_frame_;
  bool tof_debug_=false;
  double tof_offset_=0.;
  TofGeometryOptions tof_geometry_;
  TofQueue tof_queue_;
  std::unique_ptr<TofFusion> tof_fusion_;
  std::optional<TofPlane> last_tof_plane_;
  size_t tof_received_=0,tof_valid_=0,tof_invalid_=0,tof_format_reject_=0,tof_decode_reject_=0,tof_plane_reject_=0;
  double tof_fit_ms_=0.,tof_fit_max_ms_=0.,tof_fit_total_ms_=0.;
  double tof_arrival_lag_ms_=NAN,tof_arrival_abs_max_ms_=0.;
  std::deque<ov_core::ImuData> tof_motion_;
  rclcpp::Subscription<Image>::SharedPtr tof_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tof_plane_pub_;
  std::atomic<bool> failed_{false};
  std::array<std::string,3> topics_;
  std::array<double,3> offset_{};
  std::array<std::array<int,2>,3> dimensions_{};
  const double neg_inf_=-std::numeric_limits<double>::infinity();
  std::array<double,3> last_camera_input_{neg_inf_,neg_inf_,neg_inf_};
  double last_imu_input_=neg_inf_,last_imu_=neg_inf_,first_imu_=neg_inf_,
    last_diag_=neg_inf_,last_backend_=neg_inf_,last_fast_=neg_inf_;
  std::array<std::atomic<size_t>,3> received_{},rate_drop_{},bad_image_{};
  std::array<size_t,3> processed_{},track_counts_{};
  size_t imu_reject_=0,unbracketed_=0,queue_max_=0;
  std::array<double,3> arrival_lag_last_{},arrival_lag_max_{};
  double last_camera_ms_=0.,max_camera_ms_=0.;
  std::array<double,3> camera_total_ms_{},camera_group_max_ms_{};
  std::mutex mtx_;std::condition_variable cv_;std::deque<ov_core::ImuData> imus_;std::thread worker_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Image>::SharedPtr down_;
  std::unique_ptr<message_filters::Subscriber<Image>> left_,right_;
  std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
  rclcpp::Publisher<Odom>::SharedPtr odom_,fast_;
  rclcpp::Publisher<Image>::SharedPtr tracks_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_;
};
} // namespace raviro::p28
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  int result=0;
  try {
    auto node=std::make_shared<raviro::p28::Node>();
    if(node->parallel_input_enabled()) {
      // Only separate the IMU callback from image/ToF callbacks. All camera
      // sync and phase gates remain mutually exclusive in the default group.
      rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
      executor.add_node(node);executor.spin();
    }else rclcpp::spin(node);
  }catch(const std::exception& e) {
    std::fprintf(stderr,"P28 startup failed: %s\n",e.what());result=1;
  }
  rclcpp::shutdown();return result;
}
