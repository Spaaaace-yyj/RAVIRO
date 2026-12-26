#include "raviro.hpp"
#include "image_preprocess.hpp"
#include "temporal_geometry.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <future>
#include <stdexcept>
using namespace raviro;
namespace raviro {
struct P25TestAccess {
  static std::vector<bool> batch(Estimator &e,const std::vector<Track>&tracks) {
    return e.observeLandmarksBatch(tracks);
  }
};
}
namespace {
void check(bool ok,const char *why){if(!ok)throw std::runtime_error(why);}
using namespace std::chrono_literals;
bool waitReady(const ImagePrepPool::Ptr &p) {
  auto deadline=std::chrono::steady_clock::now()+3s;
  do {
    {
      std::lock_guard<std::mutex> lock(p->mutex);
      if(p->ready)return true;
      if(p->cancelled)return false;
    }
    std::this_thread::sleep_for(1ms);
  } while(std::chrono::steady_clock::now()<deadline);
  return false;
}
PreparedImage prep(const cv::Mat &im) {
  PreparedImage p;p.pyramid=buildImagePyramid(im);return p;
}
void poolTest() {
  ImagePrepPool pool;pool.start(2);
  cv::Mat im(240,320,CV_8U);cv::RNG rng(456);rng.fill(im,cv::RNG::UNIFORM,0,255);
  auto a=pool.submit(0,[im]{return prep(im);});
  check(waitReady(a),"prep completion");
  auto pre=ImagePrepPool::take(a);
  check(!pre.pyramid.empty()&&cv::norm(im,pre.pyramid[0],cv::NORM_INF)==0.,
        "prepared pixels identical");
  check(ImagePrepPool::take(a).pyramid.empty(),"ticket consumed once");
  // An actual ready result must be evictable even if its raw ticket lives.
  auto old=pool.submit(1,[im]{return prep(im);});
  check(waitReady(old),"ready before queue pressure");
  std::vector<ImagePrepPool::Ptr> tickets;
  for(int i=0;i<8;++i)tickets.push_back(pool.submit(1,[im]{return prep(im);}));
  check(ImagePrepPool::take(old).pyramid.empty()&&pool.evicted>0,"bounded per-stream results");
  auto latest=tickets.back();check(waitReady(latest),"newest candidate retained");
  pool.clear();check(ImagePrepPool::take(latest).pyramid.empty(),"reset clears completed tickets");
  // A worker that finishes AFTER ordered fallback must not resurrect a ticket.
  std::promise<void> started,release;
  auto signal=release.get_future().share();
  auto running=pool.submit(2,[&]{started.set_value();signal.wait();return prep(im);});
  auto begin=started.get_future();
  const bool entered=begin.wait_for(3s)==std::future_status::ready;
  auto miss=ImagePrepPool::take(running);
  release.set_value();
  check(entered&&miss.pyramid.empty(),"nonblocking fallback on in-flight work");
  pool.stop();
  check(ImagePrepPool::take(running).pyramid.empty(),"no result after fallback");
  std::cout<<"P26S bounded prep ticket identity, reset, eviction and fallback PASS\n";
}
Config configuration() {
  Config c;c.camera_enabled={true,true,false};c.tof_enabled=false;
  c.hybrid_imu=c.persistent_vision=c.gauge_consistency=c.gauge_projection=c.batch_gauge=true;
  c.gauge_reset_landmarks=c.gauge_reset_msckf=false;c.visual_innovation_gate=true;
  c.features=60;c.landmarks_per_camera=18;c.init_duration=.3;
  c.prune_reverse_lk=true;c.rolling_visual_evidence=true;c.retain_short_tracks=true;c.async_tracks=true;
  return c;
}
void setup(Estimator &e) {
  for(int i=0;i<2;++i) {
    auto &c=e.cam[i];c.rot=R::Identity();c.p=V(.06*i,0,0);
    c.fx=c.fy=200.;c.cx=159.5;c.cy=119.5;
  }
}
void prepEquivalence() {
  Estimator a(configuration()),b(configuration());setup(a);setup(b);
  cv::Mat texture(240,320,CV_8U);cv::RNG rng(52);rng.fill(texture,cv::RNG::UNIFORM,0,255);
  cv::GaussianBlur(texture,texture,{3,3},.5);
  ImagePrepPool pool;pool.start(2);
  for(int k=0;k<=300;++k) {
    double t=k*.005;a.imu(t,V::Zero(),V(0,0,9.81));b.imu(t,V::Zero(),V(0,0,9.81));
    if(k%8)continue;
    cv::Mat l,r;
    cv::Mat affine=(cv::Mat_<double>(2,3)<<1,0,.14*k,0,1,0.);
    cv::warpAffine(texture,l,affine,texture.size());
    affine.at<double>(0,2)-=12;
    cv::warpAffine(texture,r,affine,texture.size());
    if(k>=176&&k<200)r.setTo(0);
    std::array<cv::Mat,3> raw{l,r,cv::Mat()},frames=raw;
    std::array<ImagePyramid,3> prepared;
    for(int i=0;i<2;++i) {
      auto p=pool.submit(i,[im=raw[i]]{return prep(im);});
      check(waitReady(p),"equivalence ticket");
      auto v=ImagePrepPool::take(p);prepared[i]=std::move(v.pyramid);
      frames[i]=prepared[i][0];
    }
    // Alternate fully prepared and one synchronous fallback.
    if(k%16==0) {prepared[1].clear();frames[1]=raw[1];}
    a.images(t,raw);b.images(t,frames,0,&prepared);
    check((a.output.x.p-b.output.x.p).norm()<1e-11&&
          (a.output.x.rot-b.output.x.rot).norm()<1e-11&&
          (a.output.P-b.output.P).norm()<1e-10&&
          a.stats.visual_tracks==b.stats.visual_tracks&&a.health()==b.health(),
          "prepared/synchronous estimator equivalence");
  }
  check(a.scale&&b.scale,"equivalence metric initialization");
  std::cout<<"P26S prep vs sync full posterior, one-eye blank/fallback PASS\n";
}

double yaw(const R &r){return std::atan2(r(1,0),r(0,0));}
struct JointResult {double yaw_error;M P;R rot;};
JointResult joint(double global,bool reverse) {
  Config c=configuration();c.batch_landmark_observations=true;c.diagnostic_ledger=true;
  Estimator e(c);setup(e);e.ready=e.scale=true;e.t=1.;
  const double initial_error=.018;
  const R truth=expSO3(V(0,0,global));
  e.prior.x.rot=truth*expSO3(V(0,0,initial_error));
  e.prior.P=M::Identity(e.prior.P.rows(),e.prior.P.cols())*.0004;
  e.prior.clone(e.t);
  std::vector<Track> tracks;
  for(int i=0;i<9;++i) {
    V X=truth*V((i%3-1)*.65,(i/3-1)*.5,1.7+.1*i);
    uint64_t id=100+i;
    e.prior.augmentLandmark({id,X,0},M::Zero(3,e.prior.P.cols()),R::Identity()*1e-6);
    Track tr;tr.id=id;
    for(int j=0;j<2;++j) {
      auto &cam=e.cam[j];const V q=truth.transpose()*X-cam.p;
      cv::Point2f px(float(cam.fx*q.x()/q.z()+cam.cx),float(cam.fy*q.y()/q.z()+cam.cy));
      if(i==8)px+=cv::Point2f(55,30);
      tr.push_back({e.t,j,px});
    }
    tracks.push_back(tr);
  }
  if(reverse)std::reverse(tracks.begin(),tracks.end());
  auto accepted=P25TestAccess::batch(e,tracks);
  for(size_t k=0;k<tracks.size();++k)check(accepted[k]==(tracks[k].id!=108),"individual gates reject only gross wrong pixel");
  check(e.stats.landmark_batches==1&&e.stats.landmark_batch_rows==32&&e.stats.visual_tracks==8,
        "one joint update, independent pixels counted once");
  std::vector<DiagnosticEvent> ev;e.diagnostics.drain(ev);
  check(ev.size()==1&&ev[0].gauge_post<1e-8,"single factor with four-dimensional gauge nullspace");
  const double err=yaw(truth.transpose()*e.prior.x.rot);
  check(std::abs(err)<.5*initial_error,"genuine relative yaw correction, not yaw freeze");
  check(e.prior.P.allFinite()&&(e.prior.P-e.prior.P.transpose()).norm()<1e-10,"symmetric covariance");
  Eigen::SelfAdjointEigenSolver<M> eig(e.prior.P);
  check(eig.info()==Eigen::Success&&eig.eigenvalues().minCoeff()>-1e-9,"posterior PSD");
  return {err,e.prior.P,e.prior.x.rot};
}
void temporalGeometryTest() {
  Camera c;c.fx=c.fy=200.;c.cx=159.5;c.cy=119.5;
  V X(.15,.2,1.);R Rcp=expSO3(V(.05,-.1,.2));V tr(.08,0,0);
  const V y=Rcp*X+tr;cv::Point2f p(float(c.fx*y.x()/y.z()+c.cx),float(c.fy*y.y()/y.z()+c.cy));
  cv::Point2f wrong=p+cv::Point2f(35.,-20.);
  auto out=[&](double d,const cv::Point2f &x,bool inlier,int n,int total,double med){
    return stereoTemporalOutlier(c,X,d,Rcp,tr,x,inlier,n,total,med);
  };
  check(!out(12,p,false,40,45,.5),"valid temporal match retained");
  // +/-1.5 disparity uncertainty must be tolerated even during translation.
  V shifted=Rcp*(X*(12./10.5))+tr;
  cv::Point2f uncertain(float(c.fx*shifted.x()/shifted.z()+c.cx),float(c.fy*shifted.y()/shifted.z()+c.cy));
  check(!out(12,uncertain,false,40,45,.5),"uncertain stereo depth retained");
  check(out(12,wrong,false,40,45,.5),"verified gross temporal mismatch culled");
  check(!out(12,wrong,true,40,45,.5)&&!out(3,wrong,false,40,45,.5)&&
        !out(12,wrong,false,12,45,.5)&&!out(12,wrong,false,30,45,.5)&&
        !out(12,wrong,false,40,45,1.2),"inlier/low parallax/weak PnP never culled");
  std::cout<<"P26S stereo temporal geometry consensus/depth uncertainty PASS\n";
}
void jointTest() {
  auto a=joint(0,false),b=joint(0,true),c=joint(.6,false);
  check((a.rot-b.rot).norm()<1e-10&&(a.P-b.P).norm()<1e-10,"independent of map observation order");
  check(std::abs(a.yaw_error-c.yaw_error)<1e-8,"world yaw offset invariant");
  std::cout<<"P26S joint landmark yaw error "<<.018*180/3.141592653589793
           <<" -> "<<a.yaw_error*180/3.141592653589793<<" deg, order/gauge/PSD PASS\n";
}
}
int main() {
  cv::setNumThreads(1);
  try {poolTest();prepEquivalence();jointTest();temporalGeometryTest();}
  catch(const std::exception &e){std::cerr<<"P26S FAIL: "<<e.what()<<"\n";return 1;}
}
