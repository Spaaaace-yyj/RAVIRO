#include "raviro.hpp"
#include "p27_capture.hpp"
#include "p27_frontend.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace {
void check(bool ok,const char *why){if(!ok) throw std::runtime_error(why);}
constexpr double pi=3.14159265358979323846;
Pose truth(double t,int loops=2) {
  const double u=std::clamp((t-3.)/10.,0.,double(loops));
  const double theta=2*pi*u-std::sin(2*pi*u);
  Pose p;
  p.p=V(.9*std::sin(theta),.9*(1-std::cos(theta)),0.);
  p.rot=expSO3(V(0,0,theta))*expSO3(V(.04*std::sin(theta),.05*std::sin(2*theta),0.));
  return p;
}
// Textured, genuinely three-dimensional forward-looking room, including
// corners and the floor. Same sensor inputs and images for every variant.
struct Room {
  cv::Mat atlas;
  Room(bool tiles=false) {
    atlas=cv::Mat(640,640*6,CV_8UC1);
    cv::RNG rng(77); rng.fill(atlas,cv::RNG::UNIFORM,0,255);
    cv::GaussianBlur(atlas,atlas,{3,3},.6);
    if(tiles) {
      // Smooth, largely uniform ceramic floor; repetitive grout and two
      // small intermittent textured patches. Walls/ceiling unchanged.
      auto floor=atlas(cv::Rect(4*640,0,640,640));
      cv::Mat textured=floor.clone();floor.setTo(170);
      for(int x=0;x<640;x+=80)cv::line(floor,{x,0},{x,639},cv::Scalar(164),2);
      for(int y=0;y<640;y+=80)cv::line(floor,{0,y},{639,y},cv::Scalar(164),2);
      for(auto rect:{cv::Rect(310,270,85,85),cv::Rect(410,415,70,75)})
        textured(rect).copyTo(floor(rect));
    }
  }
  cv::Mat image(const Pose &p,const Camera &c) const {
    cv::Mat mapx(240,320,CV_32F),mapy(240,320,CV_32F),out;
    const R Rwc=p.rot*c.rot;
    const V o=p.p+p.rot*c.p;
    const V lo(-3,-3,-1.2),hi(4,4,2.);
    for(int y=0;y<240;++y) for(int x=0;x<320;++x) {
      const V r=Rwc*c.ray(x,y);
      double depth=1e20; int axis=0,face=0;
      for(int j=0;j<3;++j) if(std::abs(r[j])>1e-10) {
        const double d=((r[j]>0?hi[j]:lo[j])-o[j])/r[j];
        if(d>0&&d<depth) { depth=d; axis=j; face=2*j+int(r[j]>0); }
      }
      const V q=o+depth*r;
      const int a=(axis+1)%3,b=(axis+2)%3;
      mapx.at<float>(y,x)=face*640+2+635*std::clamp((q[a]-lo[a])/(hi[a]-lo[a]),0.,1.);
      mapy.at<float>(y,x)=2+635*std::clamp((q[b]-lo[b])/(hi[b]-lo[b]),0.,1.);
    }
    cv::remap(atlas,out,mapx,mapy,cv::INTER_LINEAR);
    return out;
  }
};

Config configuration(bool down) {
  Config c;
  c.hybrid_imu=c.persistent_vision=c.visual_innovation_gate=c.gauge_consistency=c.gauge_projection=c.batch_gauge=true;
  c.gauge_reset_landmarks=c.gauge_reset_msckf=false;
  c.camera_enabled={true,true,down};c.tof_enabled=false;
  c.rotation_tracking=c.gyro_bias_guard=true;c.init_duration=1.;
  c.gyro_bias_static_sigma=.1;c.features=90;c.window=down?14:10;c.landmarks_per_camera=18;
  if(down) {
    c.mono_features=72;c.mono_landmarks=6;c.mono_factor_reserve=24;
    c.mono_track_update_sec=.18;c.async_tracks=true;
    c.vision_threads=3;c.parallel_lk=true;
  }
  return c;
}
void setup(Estimator &e) {
  R camR;camR<<0,0,1,-1,0,0,0,-1,0;
  for(int i=0;i<3;++i) {
    auto &c=e.cam[i];c.fx=c.fy=210;c.cx=159.5;c.cy=119.5;
    if(i<2){c.rot=camR;c.p=camR*V(.06*i,0,0);}
    else { c.rot=R::Identity();c.rot(1,1)=c.rot(2,2)=-1.;c.p=V(.02,0,-.03); }
  }
}
struct Result {
  int lost=0, down_only_updates=0, front_only_updates=0, mono_frames=0,
      mono_fused=0, front_frames=0, max_clones=0, max_mono_landmarks=0;
  double yaw=0, max_yaw=0, closure=0, rmse=0, trace=0, p95_ms=0;
};
Result replay(bool down,bool occlusion,double refill=1.,bool stability=false,bool both_blind=false,bool performance=false,bool native=true,bool batched=false,bool temporal_gate=false,int candidate=-1,int uvariant=-1,bool tiles=false,bool high_rate=false,const char* capture_path=nullptr,bool independent=false) {
  Config cfg=configuration(down);cfg.refill_ratio=refill;
  cfg.batch_landmark_observations=batched;cfg.stereo_temporal_gate=temporal_gate;
  if(stability) {
    cfg.retain_short_tracks=cfg.rolling_visual_evidence=true;
    cfg.clone_horizon=.45;cfg.mono_features=60;cfg.parallel_lk=false;
  }
  if(performance) {
    cfg.native_image_parallel=native;cfg.prune_reverse_lk=true;
    cfg.parallel_lk=false;
    cfg.diagnostic_ledger=true;cfg.diagnostic_record_imu=false;
    cv::setNumThreads(native?3:1);
  }
  if(candidate>=0) cv::setNumThreads(4);
  if(candidate>0) {
    cfg.feature_lifecycle=cfg.two_view_mono=cfg.anchored_triangulation=cfg.sparse_visual_covariance=true;
    cfg.fixed_linearization=candidate>=2;
    cfg.reference_jacobians=candidate>=3;
    if(candidate==4) cfg.landmarks_per_camera=cfg.mono_landmarks=0;
  }
  if(uvariant>=0) {
    cfg.sparse_visual_covariance=true;cv::setNumThreads(4);
    cfg.flow_consensus=uvariant==1||uvariant==2;
    cfg.robust_triangulation=cfg.robust_track_innovation=cfg.mono_parallax_gate=uvariant==1||uvariant==3;
    cfg.paired_landmark_update=uvariant==1||uvariant==4;
    // Separate higher-baseline candidate, never part of the frozen A/B.
    if(uvariant==5||uvariant==8) {cfg.window=18;cfg.track_update_sec=.18;cfg.mono_track_update_sec=.25;}
    if(uvariant==6||uvariant==8)cfg.pixel_sigma=1.;
    if(uvariant==7)cfg.pixel_sigma=1.3;
    if(uvariant==9)cfg.mono_pixel_sigma=1.;
    if(uvariant==10)cfg.mono_pixel_sigma=1.5;
    if(uvariant==11){cfg.mono_pixel_sigma=1.;cfg.robust_triangulation=true;cfg.mono_parallax_gate=true;}
    if(uvariant==12){cfg.pixel_sigma=1.;cfg.mono_pixel_sigma=1.5;}
    if(uvariant==13){cfg.pixel_sigma=1.3;cfg.mono_pixel_sigma=1.8;}
  }
  cfg.p27_capture=capture_path!=nullptr&&!independent;
  Estimator e(cfg); setup(e);
  p27::Capture capture;
  p27::TrackingFrontend tracker;
  if(capture_path)capture.open(capture_path,cfg);
  std::vector<DiagnosticEvent> events; unsigned front_events=0,down_events=0,mixed_events=0;
  Room room(tiles);cv::RNG rng(123);Result r;
  double ref_yaw=0.,ss=0.;int n=0; std::vector<double> times;
  using Clock=std::chrono::steady_clock;
  for(int i=0;i<=5200;++i) {
    const double t=.005*i,eps=1e-4;
    const Pose p=truth(t),a=truth(t-eps),b=truth(t+eps);
    const Eigen::AngleAxisd d(a.rot.transpose()*b.rot);
    V w=d.axis()*d.angle()/(2*eps)+V(.002,-.001,.003+.0015*std::clamp((t-3.)/20.,0.,1.));
    V f=p.rot.transpose()*((b.p-2*p.p+a.p)/(eps*eps)+9.81*V::UnitZ())+V(.015,-.02,.01);
    for(int j=0;j<3;++j){w[j]+=rng.gaussian(.002);f[j]+=rng.gaussian(.03);}
    e.imu(t,w,f);
    if(capture_path)check(capture.imu(t,w,f,e),"P27 capture IMU");
    std::array<cv::Mat,3> frames;
    // 10 Hz front with deterministic burst drops; camera timestamps remain real.
    const bool stereo_tick=high_rate?(i%7==0):stability?(i%20==0 && (i%240!=100)):i%8==0;
    // Different corrected timestamps; no forced synchronization or copied
    // pixel/pose. Down-view never sees the front camera's same image.
    const bool mono_tick=down&&(high_rate?i%18==3:stability?i%24==3:i%12==3)&&t>=3.5;
    const bool both_out=both_blind&&t>18.&&t<20.2;
    const bool front_blind=both_out||(occlusion&&t>8.4&&t<9.8);
    const bool down_blind=both_out||(occlusion&&t>15.2&&t<16.5);
    if(stereo_tick) for(int j=0;j<2;++j) frames[j]=front_blind?
       cv::Mat::zeros(240,320,CV_8U):room.image(p,e.cam[j]);
    if(mono_tick) frames[2]=down_blind?cv::Mat::zeros(240,320,CV_8U):room.image(p,e.cam[2]);
    if(stereo_tick||mono_tick) {
      auto start=Clock::now();e.images(t,frames);
      if(capture_path) {
        unsigned mask=(stereo_tick?3u:0u)|(mono_tick?4u:0u);
        if(independent&&capture.initialized()) {
          std::array<p27::TrackingCamera,3> cams;
          std::array<Camera,3> ideal;
          for(int j=0;j<3;++j)cams[j].ideal=ideal[j]=e.cam[j];
          check(capture.frame(t,mask,ideal,tracker.update(t,frames,cams)),"P27B capture pixels");
        } else check(capture.frame(t,mask,e),"P27 capture pixels");
      }
      if(performance) {
        e.diagnostics.drain(events);
        for(const auto &event:events) {
          if(event.kind<4||event.kind>6) continue;
          const unsigned mask=(event.flags>>8)&7;
          check(mask!=0,"accepted visual event camera mask");
          if((mask&3)&&(mask&4))mixed_events++;
          else if(mask&4)down_events++;
          else front_events++;
        }
      }
      times.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
      if(front_blind && t>8.65 && mono_tick && e.stats.visual_by_camera[2]>0)++r.down_only_updates;
      if(down_blind && stereo_tick && e.stats.visual_by_camera[0]>0)++r.front_only_updates;
      r.max_clones=std::max(r.max_clones,int(e.output.poses.size()));
      r.max_mono_landmarks=std::max(r.max_mono_landmarks,e.stats.maps_by_camera[2]);
    }
    if(t<3.) {ref_yaw=std::atan2((p.rot.transpose()*e.output.x.rot)(1,0),(p.rot.transpose()*e.output.x.rot)(0,0))*180/pi;continue;}
    const R error=p.rot.transpose()*e.output.x.rot;
    r.yaw=std::remainder(std::atan2(error(1,0),error(0,0))*180/pi-ref_yaw,360.);
    r.max_yaw=std::max(r.max_yaw,std::abs(r.yaw));r.closure=(e.output.x.p-p.p).norm();
    ss+=r.closure*r.closure;++n;r.lost+=(e.health()=="LOST");
    r.trace=std::max(r.trace,e.output.P.block<3,3>(3,3).trace());
  }
  capture.finish();
  r.rmse=std::sqrt(ss/n);std::sort(times.begin(),times.end());r.p95_ms=times[size_t(.95*(times.size()-1))];
  r.mono_frames=int(e.stats.camera_frames[2]);r.mono_fused=int(e.stats.camera_fused_tracks[2]);
  r.front_frames=int(e.stats.camera_frames[0]);
  check(e.ready&&e.scale&&e.output.P.allFinite()&&r.trace<1.,"bounded valid posterior");
  Eigen::SelfAdjointEigenSolver<M> solver(e.output.P);
  check(solver.info()==Eigen::Success&&solver.eigenvalues().minCoeff()>-1e-8,"posterior PSD");
  check(r.max_clones<=e.cfg.window,"bounded clone budget");
  check(e.health()=="TRACKING"||e.health()=="DEGRADED","valid recovery after test");
  if(candidate>0) {
    check(e.stats.track_segments[0]>0 && e.stats.track_segments[2]>0,"feature segments exercised");
    check(e.stats.two_view_factors>0,"two-view features exercised");
    if(cfg.reference_jacobians)check(e.stats.reference_factors>0,"reference Jacobians exercised");
    std::cout<<"P26T candidate="<<candidate<<" segments="<<e.stats.track_segments[0]<<"/"<<e.stats.track_segments[2]
      <<" two_view="<<e.stats.two_view_factors<<" reference="<<e.stats.reference_factors<<"/"<<e.stats.reference_fallbacks
      <<" geom_reject="<<e.stats.geometry_rejected<<" innovation_reject="<<e.stats.innovation_rejected<<"\n";
  }
  if(uvariant>=0)std::cout<<"P26U variant="<<uvariant<<" tiles="<<tiles<<" high_rate="<<high_rate
    <<" consensus="<<e.stats.flow_consensus_pruned[0]<<"/"<<e.stats.flow_consensus_pruned[2]
    <<" robust="<<e.stats.robust_tracks<<" parallax_reject="<<e.stats.mono_parallax_rejected
    <<" paired="<<e.stats.paired_landmarks<<"/"<<e.stats.paired_rejected<<"\n";
  if(temporal_gate)std::cout<<"P26S stereo temporal pruned="<<e.stats.stereo_temporal_pruned<<"\n";
  if(batched) {check(e.stats.landmark_batches>0 && e.stats.landmark_batch_rows>0,"joint map updates exercised");
    std::cout<<"P26S map batches/rows="<<e.stats.landmark_batches<<"/"<<e.stats.landmark_batch_rows<<"\n";}
  if(performance) {
    check(front_events>0 && down_events>0,"camera-attributed committed visual events");
    std::cout<<"camera ledger events front/down/mixed="<<front_events<<"/"<<down_events<<"/"<<mixed_events<<"\n";
  }
  if(down) {
    check(r.mono_fused>(tiles?0:100),"independent mono pixels actually accepted");
    check(r.max_mono_landmarks<=e.cfg.mono_landmarks,"mono landmark quota");
    if(both_blind)check(r.lost>0,"total occlusion must expose actual LOST");
    else check(r.lost==0,"three-view replay must not lose tracking");
    if(occlusion)check(r.down_only_updates>5&&r.front_only_updates>5,"each camera contributes during other occlusion");
  }
  if(uvariant==7) {
    // Same deterministic input and evaluation as candidate A/B table.
    check(std::abs(r.yaw)<(tiles?1.:.25),"P26-U selected candidate relative yaw regression");
    check(r.closure<(tiles?.16:.07)&&r.rmse<(tiles?.12:.05),"P26-U selected candidate position regression");
  }
  std::cout<<"P26 down="<<down<<" occlusion="<<occlusion<<" refill="<<refill<<" yaw="<<r.yaw<<" max_yaw="<<r.max_yaw
   <<" native="<<(performance&&native)<<" performance="<<performance<<" both_blind="<<both_blind<<" stability="<<stability<<" closure="<<r.closure<<" rmse="<<r.rmse<<" max_trace="<<r.trace<<" lost_ticks="<<r.lost
   <<" mono_frames="<<r.mono_frames<<" mono_fused="<<r.mono_fused<<" front_frames="<<r.front_frames
   <<" mono_only_updates="<<r.down_only_updates<<" front_only_updates="<<r.front_only_updates
   <<" clones="<<r.max_clones<<" mono_landmarks="<<r.max_mono_landmarks<<" batch_p95_ms="<<r.p95_ms<<std::endl;
  return r;
}
std::vector<cv::Mat> pyr(const cv::Mat &im){
  std::vector<cv::Mat> p;cv::buildOpticalFlowPyramid(im,p,{19,19},3,true,
    cv::BORDER_REFLECT_101,cv::BORDER_CONSTANT,false);return p;
}
void flowTest(bool bench) {
  using Clock=std::chrono::steady_clock;
  cv::Mat tex(480,640,CV_8U);cv::RNG rng(935);
  rng.fill(tex,cv::RNG::UNIFORM,0,255);cv::GaussianBlur(tex,tex,{3,3},.6);
  Frontend serial,parallel;
  std::vector<double> t1,t2;
  const int N=bench?180:30;
  for(int i=0;i<N;++i) {
    cv::Mat l,r;
    cv::Mat affine=(cv::Mat_<double>(2,3)<<1,0,2.*(i%30),0,1,.7*(i%30));
    cv::warpAffine(tex,l,affine,tex.size());
    affine.at<double>(0,2)-=8.;
    cv::warpAffine(tex,r,affine,tex.size());
    auto a=pyr(l),b=pyr(r);
    std::vector<Track> done1,done2;
    auto run=[&](Frontend &f,int threads,std::vector<Track>&done,std::vector<double>&times){
      const auto start=Clock::now();
      f.track(i*.033,0,a,b,120,done,nullptr,nullptr,nullptr,threads,1.);
      times.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
    };
    if(i%2){run(parallel,3,done2,t2);run(serial,1,done1,t1);}
    else{run(serial,1,done1,t1);run(parallel,3,done2,t2);}
    auto eq=[](const std::vector<Track> &a,const std::vector<Track> &b) {
      check(a.size()==b.size(),"parallel LK feature count");
      for(size_t j=0;j<a.size();++j) {
        check(a[j].id==b[j].id&&a[j].size()==b[j].size(),"parallel LK identity");
        for(size_t k=0;k<a[j].size();++k)
          check(a[j][k].camera==b[j][k].camera&&cv::norm(a[j][k].pixel-b[j][k].pixel)<1e-4,
             "parallel LK pixel equivalence");
      }
    };eq(serial.tracks,parallel.tracks);eq(done1,done2);
  }
  auto percentile=[](std::vector<double> v,double q){std::sort(v.begin(),v.end());return v[size_t(q*(v.size()-1))];};
  std::cout<<"LK lanes=1/3 median_ms="<<percentile(t1,.5)<<"/"<<percentile(t2,.5)
    <<" p95_ms="<<percentile(t1,.95)<<"/"<<percentile(t2,.95)<<std::endl;
}
}
int main(int argc,char**argv) {
  cv::setNumThreads(1);
  try {
    if(argc>1&&std::string(argv[1])=="--bench"){flowTest(true);return 0;}
    if(argc>1&&std::string(argv[1])=="--refill"){replay(true,false,.85);return 0;}
    if(argc>2&&(std::string(argv[1])=="--p27-capture"||std::string(argv[1])=="--p27b-capture")) {
      const std::string scene=argc>3?argv[3]:"tiles";
      const bool tiles=scene=="tiles",blind=scene=="blind";
      replay(true,!tiles,1.,true,blind,true,true,false,true,-1,7,tiles,tiles,argv[2],std::string(argv[1])=="--p27b-capture");return 0;
    }
    if(argc>1&&std::string(argv[1])=="--p26u") {
      const int variant=argc>2?std::stoi(argv[2]):7;
      const std::string scene=argc>3?argv[3]:"tiles";
      const bool tiles=scene=="tiles",blind=scene=="blind";
      replay(true,!tiles,1.,true,blind,true,true,false,true,-1,variant,tiles,tiles||scene=="fast");return 0;
    }
    if(argc>1&&std::string(argv[1])=="--p26t") {
      const int variant=argc>2?std::stoi(argv[2]):2;
      const bool blind=argc>3 && std::string(argv[3])=="blind";
      replay(true,true,1.,true,blind,true,true,false,true,variant);return 0;
    }
    if(argc>1&&std::string(argv[1])=="--p26s-yaw"){replay(true,true,1.,true,false,true,true,false,true);return 0;}
    if(argc>1&&std::string(argv[1])=="--p26s-yaw-blind"){replay(true,true,1.,true,true,true,true,false,true);return 0;}
    if(argc>1&&std::string(argv[1])=="--p26s"){replay(true,true,1.,true,false,true,true,true);return 0;}
    if(argc>1&&std::string(argv[1])=="--p26s-blind"){replay(true,true,1.,true,true,true,true,true);return 0;}
    if(argc>1&&std::string(argv[1])=="--performance-default"){replay(true,true,1.,true,false,true,false);return 0;}
    if(argc>1&&std::string(argv[1])=="--performance"){replay(true,true,1.,true,false,true);return 0;}
    if(argc>1&&std::string(argv[1])=="--performance-blind"){replay(true,true,1.,true,true,true);return 0;}
    if(argc>1&&std::string(argv[1])=="--blind"){replay(true,true,1.,true,true);return 0;}
    if(argc>1&&std::string(argv[1])=="--stability"){replay(true,true,1.,true);return 0;}
    flowTest(false);
    replay(false,false);replay(true,false);replay(true,true);
  }catch(const std::exception &e){std::cerr<<"P26 FAIL: "<<e.what()<<std::endl;return 1;}
}
