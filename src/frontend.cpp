#include "raviro.hpp"
#include "parallel.hpp"
#include "image_preprocess.hpp"
#include "temporal_geometry.hpp"
#include "flow_consensus.hpp"
#include <algorithm>
#include <chrono>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <limits>
#include <unordered_set>
#include <sstream>
#include <iomanip>
#include <opencv2/video/tracking.hpp>
namespace raviro {
using Points = std::vector<cv::Point2f>;
static std::vector<uchar> flowSerial(const std::vector<cv::Mat> &a,
                               const std::vector<cv::Mat> &b,
                               const Points &p, Points &q, const Points *seed, bool prune, bool stereo, unsigned &skipped) {
  Points back;
  std::vector<uchar> ok, reverse;
  std::vector<float> err, err2;
  const int level=seed?1:3;
  if(seed) q=*seed;
  cv::calcOpticalFlowPyrLK(a, b, p, q, ok, err, {19, 19}, level,
                         cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.01),
                         seed?cv::OPTFLOW_USE_INITIAL_FLOW:0);
  const auto forward_valid=[&](size_t i) {
    return ok[i] && err[i]<24 && q[i].x>=4 && q[i].y>=4 &&
      q[i].x<b[0].cols-4 && q[i].y<b[0].rows-4 &&
      (!stereo || (std::abs(p[i].y-q[i].y)<.9 &&
                   p[i].x-q[i].x>.65 && p[i].x-q[i].x<.35*a[0].cols));
  };
  if(prune) {
    // Backward LK is independent for each point. A rejected forward point
    // (including the unchanged rectified stereo gate) can never be accepted
    // after a backward pass. Compact only these known-valid candidates,
    // retaining their original index and seed. No relaxed thresholds.
    Points candidates;
    std::vector<size_t> ids;
    candidates.reserve(p.size()); ids.reserve(p.size());
    for(size_t i=0;i<p.size();++i)
      if(forward_valid(i)) {
        candidates.push_back(q[i]); ids.push_back(i);
        if(seed) back.push_back(p[i]);
      }
    skipped+=unsigned(p.size()-ids.size());
    std::fill(ok.begin(),ok.end(),uchar(0));
    if(!ids.empty()) {
      cv::calcOpticalFlowPyrLK(b,a,candidates,back,reverse,err2,{19,19},level,
          cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.01),
          seed?cv::OPTFLOW_USE_INITIAL_FLOW:0);
      for(size_t j=0;j<ids.size();++j)
        ok[ids[j]]=reverse[j] && cv::norm(p[ids[j]]-back[j])<.8;
    }
  } else {
    if(seed) back=p;
    cv::calcOpticalFlowPyrLK(b, a, q, back, reverse, err2, {19, 19}, level,
                           cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.01),
                           seed?cv::OPTFLOW_USE_INITIAL_FLOW:0);
    for(size_t i=0;i<p.size();++i)
      ok[i]=ok[i] && reverse[i] && cv::norm(p[i]-back[i])<.8 &&
          err[i]<24 && q[i].x>=4 && q[i].y>=4 && q[i].x<b[0].cols-4 && q[i].y<b[0].rows-4;
  }
  return ok;
}
// LK operates independently per point. Each lane owns its output and reads
// immutable pyramids. Preserve original point order and the original forward/
// backward tests; no shallower pyramid, no changed matching thresholds.
static std::vector<uchar> flow(const std::vector<cv::Mat> &a,
                               const std::vector<cv::Mat> &b,
                               const Points &p, Points &q, const Points *seed,
                               int threads, bool prune, bool stereo, unsigned &skipped) {
  const int jobs = std::min(threads, std::max(1, int(p.size()/32)));
  if (jobs == 1) return flowSerial(a,b,p,q,seed,prune,stereo,skipped);
  q.resize(p.size());
  std::vector<uchar> valid(p.size());
  std::vector<unsigned> lane_skipped(jobs);
  parallelFor(jobs,threads,[&](int lane) {
    const size_t start=p.size()*lane/jobs, end=p.size()*(lane+1)/jobs;
    const Points points(p.begin()+start,p.begin()+end);
    Points out, initial;
    if(seed) initial.assign(seed->begin()+start,seed->begin()+end);
    auto ok=flowSerial(a,b,points,out,seed?&initial:nullptr,prune,stereo,lane_skipped[lane]);
    std::copy(out.begin(),out.end(),q.begin()+start);
    std::copy(ok.begin(),ok.end(),valid.begin()+start);
  });
  for(auto count:lane_skipped) skipped+=count;
  return valid;
}
// Independent metric PnP from PREVIOUS stereo depths and current left
// pixels. Used for diagnostics and bias corroboration only; no duplicate
// pose observation in the filter. Camera calibration is rectified here.
static void stereoRotation(const Camera &c,const Camera &right,
    const std::vector<Track> &tracks,const Points &p,const Points &q,
    std::vector<uchar> &ok,RotationEvidence &e,bool temporal_gate) {
  const V baseline=c.rot.transpose()*(right.p-c.p);
  if(baseline.x()<=.01 || baseline.tail<2>().norm()>.002 ||
     (c.rot.transpose()*right.rot-R::Identity()).norm()>.01 ||
     std::abs(c.fx-right.fx)>.1 || std::abs(c.cx-right.cx)>.1) return;
  std::vector<cv::Point3f> object;
  Points image;std::vector<size_t> ids;std::vector<double> errors,disparities;
  for(size_t i=0;i<tracks.size();++i) {
    if(!ok[i] || tracks[i].size()<2)continue;
    const auto &tr=tracks[i];const auto &r=tr.back();
    if(r.camera!=1 || r.t!=e.from)continue;
    const auto &l=tr[tr.size()-2];
    if(l.camera!=0 || l.t!=e.from)continue;
    const double disparity=l.pixel.x-r.pixel.x;
    if(disparity<2.5 || std::abs(l.pixel.y-r.pixel.y)>.9)continue;
    const V X=c.ray(p[i].x,p[i].y)*(c.fx*baseline.x()/disparity);
    if(X.z()<.15 || X.z()>10.)continue;
    object.emplace_back(X.x(),X.y(),X.z());image.push_back(q[i]);ids.push_back(i);disparities.push_back(disparity);
  }
  e.candidates=int(ids.size());if(ids.size()<20)return;
  cv::Mat rv,tv,inliers;
  const cv::Mat K=(cv::Mat_<double>(3,3)<<c.fx,0,c.cx,0,c.fy,c.cy,0,0,1);
  if(!cv::solvePnPRansac(object,image,K,cv::noArray(),rv,tv,false,35,2.5,.99,inliers,cv::SOLVEPNP_EPNP))return;
  e.inliers=inliers.rows;
  if(e.inliers<20 || e.inliers<.65*ids.size())return;
  std::vector<cv::Point3f> goodX;Points goodQ;
  double minx=1e9,maxx=-1e9,miny=1e9,maxy=-1e9;
  for(int i=0;i<inliers.rows;++i) {
    int j=inliers.at<int>(i);goodX.push_back(object[j]);goodQ.push_back(image[j]);
    minx=std::min(minx,double(image[j].x));maxx=std::max(maxx,double(image[j].x));
    miny=std::min(miny,double(image[j].y));maxy=std::max(maxy,double(image[j].y));
  }
  if(maxx-minx<.35*c.fx || maxy-miny<.25*c.fy)return;
  if(!cv::solvePnP(goodX,goodQ,K,cv::noArray(),rv,tv,true,cv::SOLVEPNP_ITERATIVE))return;
  cv::Mat rot;cv::Rodrigues(rv,rot);R Rcp;
  for(int i=0;i<3;++i)for(int j=0;j<3;++j)Rcp(i,j)=rot.at<double>(i,j);
  Points projected;cv::projectPoints(object,rv,tv,K,cv::noArray(),projected);
  for(int i=0;i<inliers.rows;++i) {
    int j=inliers.at<int>(i);errors.push_back(cv::norm(image[j]-projected[j]));
  }
  std::sort(errors.begin(),errors.end());
  e.reprojection=errors[errors.size()/2];e.translation=cv::norm(tv);
  e.delta=c.rot*Rcp.transpose()*c.rot.transpose();
  e.valid=e.delta.allFinite() && std::isfinite(e.translation) &&
          e.reprojection<1.5 && Eigen::AngleAxisd(e.delta).angle()<.7 &&
          e.translation<1.;
  if(e.valid) {
    std::vector<bool> consensus(ids.size(),false);
    for(int i=0;i<inliers.rows;++i)consensus[inliers.at<int>(i)]=true;
    const V translation(tv.at<double>(0),tv.at<double>(1),tv.at<double>(2));
    for(size_t j=0;j<ids.size();++j) {
      if(cv::norm(image[j]-projected[j])>4.) ++e.rejected;
      // Terminate only an incompatible *current* match; preserve preceding
      // track samples. PnP itself is still only a monitor/bias corroborator.
      const auto &x=object[j];
      if(temporal_gate && stereoTemporalOutlier(c,V(x.x,x.y,x.z),disparities[j],
          Rcp,translation,image[j],consensus[j],e.inliers,e.candidates,e.reprojection)) {
        ok[ids[j]]=0;++e.temporal_pruned;
      }
    }
  }
}
void Frontend::track(double time, int id, const std::vector<cv::Mat> &current_pyramid,
                     const std::vector<cv::Mat> &right_pyramid, int limit,
                     std::vector<Track> &done,const Camera *camera,
                     const Camera *right,const R *prediction,int lk_threads,double refill_ratio,bool prune_reverse,bool temporal_gate,bool consensus_gate) {
  using Clock=std::chrono::steady_clock;
  auto elapsed=[](Clock::time_point start){return std::chrono::duration<double,std::milli>(Clock::now()-start).count();};
  timing={};
  rotation=RotationEvidence{};
  rotation.from=stamp; rotation.to=time;
  if (current_pyramid.empty())
    return;
  const auto &img = current_pyramid[0];
  Points p, q;
  std::vector<Track> good;
  if (!tracks.empty() && last.size() == img.size() && time - stamp < .25) {
    for (auto &tr : tracks) {
      auto it = tr.rbegin();
      if (it->camera != id)
        ++it;
      p.push_back(it->pixel);
    }
    if (last_pyramid.empty()) last_pyramid = buildImagePyramid(last);
    Points seed;
    if(camera && prediction) {
      for(auto &pt:p) {
        const V ray=(*prediction)*camera->ray(pt.x,pt.y);
        cv::Point2f pred=pt;
        if(ray.z()>.1) {
          pred={float(camera->fx*ray.x()/ray.z()+camera->cx),
                float(camera->fy*ray.y()/ray.z()+camera->cy)};
          if(!std::isfinite(pred.x)||!std::isfinite(pred.y)||
             pred.x<0||pred.y<0||pred.x>=img.cols||pred.y>=img.rows)pred=pt;
        }
        seed.push_back(pred);
      }
    }
    const auto temporal_begin=Clock::now();
    auto ok = flow(last_pyramid, current_pyramid, p, q,seed.empty()?nullptr:&seed,lk_threads,
        prune_reverse,false,timing.reverse_skipped);
    // A stale or clipped prediction must not destroy otherwise valid tracks.
    if(!seed.empty() && std::count(ok.begin(),ok.end(),uchar(1))<.65*p.size())
      ok=flow(last_pyramid,current_pyramid,p,q,nullptr,lk_threads,prune_reverse,false,timing.reverse_skipped);
    timing.temporal_ms=elapsed(temporal_begin);
    if(consensus_gate) {
      const auto consensus_begin=Clock::now();
      timing.consensus_pruned=pruneFlowConsensus(p,q,ok,img.size());
      timing.consensus_ms=elapsed(consensus_begin);
    }
    std::vector<double> displacement;
    for(size_t i=0;i<p.size();++i)if(ok[i])displacement.push_back(cv::norm(p[i]-q[i]));
    rotation.matches=int(displacement.size());
    if(!displacement.empty()) {
      std::sort(displacement.begin(),displacement.end());
      rotation.flow=displacement[displacement.size()/2];
    }
    if(camera && right && id==0) {
      const auto pnp_begin=Clock::now();
      try { stereoRotation(*camera,*right,tracks,p,q,ok,rotation,temporal_gate); }
      catch(const cv::Exception &) { rotation.valid=false; }
      timing.pnp_ms=elapsed(pnp_begin);
    }
    for (size_t i = 0; i < tracks.size(); i++) {
      auto &tr = tracks[i];
      if (!ok[i]) {
        done.push_back(std::move(tr));
        continue;
      }
      tr.appendFresh({time, id, q[i]});
      good.push_back(std::move(tr));
    }
  } else
    for (auto &tr : tracks)
      done.push_back(std::move(tr));
  tracks.swap(good);
  if (int(tracks.size()) < int(std::ceil(refill_ratio*limit))) {
    const auto detect_begin=Clock::now();
    // Only allocate/paint a full-frame detection mask when replenishment
    // actually runs. Temporal tracks have the same current pixels/order.
    cv::Mat mask(img.size(), CV_8U, cv::Scalar(255));
    for (const auto &tr:tracks) cv::circle(mask,tr.back().pixel,12,0,-1);
    Points extra;
    cv::goodFeaturesToTrack(img, extra, limit - tracks.size(), .008, 13, mask);
    for (auto pt : extra) {
      Track tr{{time, id, pt}};
      tr.id = (++next_id) * 3 + id;
      tracks.push_back(std::move(tr));
    }
    timing.detect_ms=elapsed(detect_begin);
  }
  if (!tracks.empty() && !right_pyramid.empty() && right_pyramid[0].size() == img.size()) {
    const auto stereo_begin=Clock::now();
    p.clear();
    for (auto &tr : tracks)
      p.push_back(tr.back().pixel);
    auto ok = flow(current_pyramid, right_pyramid, p, q,nullptr,lk_threads,prune_reverse,true,timing.reverse_skipped);
    for (size_t i = 0; i < p.size(); i++)
      if (ok[i] && std::abs(p[i].y - q[i].y) < .9 && p[i].x - q[i].x > .65 &&
          p[i].x - q[i].x < .35 * img.cols)
        tracks[i].push_back({time, 1, q[i]});
    timing.stereo_ms=elapsed(stereo_begin);
  }
  last = current_pyramid[0];
  last_pyramid = current_pyramid;
  stamp = time;
}
namespace {
struct DebugPoint {
  cv::Point2f point, previous;
  uint64_t id;
  bool tracked, stereo, mapped;
};
struct StereoLink { cv::Point2f left, right; };
void snapshotTrack(const Track &tr, double time, bool mapped,
                   unsigned mask, std::array<std::vector<DebugPoint>,3> &points,
                   std::vector<StereoLink> &links) {
  const Sample *left=nullptr, *right=nullptr;
  for (auto it=tr.rbegin(); it!=tr.rend() && it->t==time; ++it) {
    if (it->camera==0) left=&*it;
    if (it->camera==1) right=&*it;
  }
  const bool stereo=left && right;
  if ((mask&8) && stereo) links.push_back({left->pixel,right->pixel});
  for (auto it=tr.rbegin(); it!=tr.rend() && it->t==time; ++it) {
    const int camera=it->camera;
    if (!(mask&(1u<<camera)) && !((mask&8) && camera<2)) continue;
    auto previous=std::find_if(it+1,tr.rend(),[&](const Sample &u){
      return u.camera==camera && u.t<time;
    });
    const bool tracked=previous!=tr.rend();
    points[camera].push_back({it->pixel,tracked?previous->pixel:it->pixel,
                              tr.id,tracked,stereo,mapped});
  }
}
void caption(cv::Mat &im,const std::string &text,int y) {
  cv::putText(im,text,{7,y},cv::FONT_HERSHEY_SIMPLEX,.43,cv::Scalar(0,0,0),3,cv::LINE_AA);
  cv::putText(im,text,{7,y},cv::FONT_HERSHEY_SIMPLEX,.43,cv::Scalar(255,255,255),1,cv::LINE_AA);
}
cv::Mat drawEye(const cv::Mat &frame,const std::vector<DebugPoint> &points,
                const std::unordered_set<uint64_t> &rejected,
                const std::string &label,const Stats &s,int camera,
                const char *health,const char *reason,double pos_cov) {
  if(frame.empty()) return {};
  cv::Mat im;
  cv::cvtColor(frame,im,cv::COLOR_GRAY2BGR);
  int tracked=0,stereo=0,mapped=0,nreject=0;
  for(const auto &p:points) {
    const bool reject=rejected.count(p.id);
    tracked+=p.tracked;stereo+=p.stereo;mapped+=p.mapped;nreject+=reject;
    const cv::Scalar color=reject?cv::Scalar(0,0,255):
      p.mapped?cv::Scalar(255,100,255):p.tracked?cv::Scalar(60,220,30):cv::Scalar(0,220,255);
    if(p.tracked)cv::line(im,p.previous,p.point,color,1,cv::LINE_AA);
    cv::circle(im,p.point,p.stereo?4:3,color,1,cv::LINE_AA);
    if(reject)cv::drawMarker(im,p.point,color,cv::MARKER_TILTED_CROSS,9,1,cv::LINE_AA);
    if(p.stereo)cv::circle(im,p.point,1,cv::Scalar(255,220,60),-1,cv::LINE_AA);
  }
  std::ostringstream top, middle, bottom;
  top<<label<<" | "<<health<<" "<<reason;
  middle<<"KLT "<<tracked<<" new "<<points.size()-tracked<<" stereo "<<stereo
        <<" mapped "<<mapped<<" map-fail "<<nreject;
  bottom<<"fused "<<s.visual_by_camera[camera]<<"/"<<s.visual_tracks<<" map "<<s.visual_map<<" Pxyz "<<std::fixed
        <<std::setprecision(3)<<pos_cov<<" blank "<<s.blank[camera];
  caption(im,top.str(),16);caption(im,middle.str(),32);caption(im,bottom.str(),48);
  return im;
}
} // namespace
void Estimator::images(double time, const std::array<cv::Mat, 3> &frames, unsigned debug_mask,
                       const std::array<std::vector<cv::Mat>,3> *prepared) {
  debug_images={};
  p27_pixels.clear();
  if (!ready)
    return;
  ++diag_frame_seq;
  auto usable = frames;
  for (int i = 0; i < 3; ++i)
    if (!cfg.camera_enabled[i])
      usable[i].release();
  if (std::all_of(usable.begin(), usable.end(),
                  [](const cv::Mat &im) { return im.empty(); }))
    return;
  advance(time);
  const State before = output.x;
  using Clock = std::chrono::steady_clock;
  auto phase = Clock::now();
  auto elapsed_ms = [&] { return std::chrono::duration<double, std::milli>(Clock::now()-phase).count(); };
  stats.tracking_ms = stats.map_ms = stats.factor_ms = stats.pyramid_ms = 0;
  std::array<std::vector<DebugPoint>,3> debug_points;
  std::vector<StereoLink> debug_links;
  std::unordered_set<uint64_t> debug_rejected;
  auto mapUpdate = [&](const Track &tr, bool is_promotion) {
    auto begin = Clock::now();
    bool ok = is_promotion ? promote(tr) : observeLandmark(tr);
    // Promotion failures can legitimately become MSCKF factors. Red means
    // existing map observation failed, not "all observations rejected".
    if (debug_mask && !is_promotion && !ok) debug_rejected.insert(tr.id);
    stats.map_ms += std::chrono::duration<double, std::milli>(Clock::now()-begin).count();
    return ok;
  };
  if (!prior.poses.empty() && time <= prior.poses.back().t)
    return;
  // A stream can be alive while its image is fully occluded. Reject uniform
  // images before choosing a stereo or independent-right tracking mode.
  for (int i = 0; i < 3; ++i) {
    if (usable[i].empty())
      continue;
    cv::Scalar mean, deviation;
    cv::meanStdDev(frames[i], mean, deviation);
    stats.blank[i] = deviation[0] < 2.;
    if (stats.blank[i])
      usable[i].release();
  }
  stats.features.fill(0);
  stats.visual_by_camera.fill(0);
  stats.visual_plane = stats.visual_map = 0;
  stats.visual_tracks = stats.visual_stereo = stats.visual_candidates = 0;
  stats.visual_result = "insufficient geometry";
  prior.clone(time);
  // In fallback, preserve ONE older geometric anchor (bounded by the same
  // clone budget) when the newer poses have small translation baseline.
  // Marginalize the next-oldest pose instead and discard its unused pixels.
  int live_map = 0;
  for (const auto &lm : prior.landmarks)
    live_map += !usable[lm.camera].empty();
  bool keep_anchor =
      !cfg.persistent_vision && scale && !prior.jump.size() && live_map < 5 &&
      t - (cfg.stereo_enabled() ? stats.metric : stats.plane_metric) > .12 &&
      prior.poses.size() > size_t(cfg.window) &&
      time - prior.poses.front().t < 1.2 &&
      (prior.poses.front().p - prior.poses.back().p).norm() < .12 &&
      std::any_of(
          usable.begin(), usable.end(),
          [](const cv::Mat &img) { return !img.empty(); });
  double victim = keep_anchor ? prior.poses[1].t : prior.poses.front().t;
  std::vector<Track> done, active, pending_landmark_observations;
  // If the reference eye disappears, hand off mature stereo landmarks to
  // their already-observed right pixels and previous right image. Do not
  // duplicate the landmark or its already-consumed image observation.
  if (usable[0].empty() && !usable[1].empty() && !front[1].last.empty()) {
    auto &left = front[0].tracks;
    auto &right = front[1];
    for (auto it = left.begin(); it != left.end();) {
      int k = prior.landmarkIndex(it->id);
      auto obs = std::find_if(it->rbegin(), it->rend(), [&](const Sample &u) {
        return u.camera == 1 && u.t == right.stamp;
      });
      if (k >= 0 && obs != it->rend()) {
        Track tr{*obs};
        tr.id = it->id;
        prior.landmarks[(k - prior.firstLandmark()) / 3].camera = 1;
        right.tracks.push_back(std::move(tr));
        it = left.erase(it);
      } else {
        ++it;
      }
    }
  }
  // Left (including stereo association) and mono have independent track
  // histories. The right-only fallback and all map/covariance updates remain
  // ordered on the estimator thread. Merge finished tracks in camera order.
  // Pyramids and gradients for each eye are independent; prepare both in
  // parallel even when the third camera is disabled. The stereo association
  // still follows temporal tracking, and the fallback reuses the right pyramid.
  std::array<std::vector<cv::Mat>, 3> pyramids;
  const std::vector<cv::Mat> empty_pyramid;
  std::array<int, 3> active_cameras{};
  int live_cameras = 0;
  for (int i=0; i<3; ++i)
    if (!usable[i].empty()) active_cameras[live_cameras++] = i;
  const auto pyramid_start = Clock::now();
  imageParallelFor(live_cameras, cfg.vision_threads,cfg.native_image_parallel,[&](int job) {
    const int i = active_cameras[job];
    if(prepared && !(*prepared)[i].empty() && (*prepared)[i][0].data==usable[i].data)
      pyramids[i]=(*prepared)[i];
    else pyramids[i]=buildImagePyramid(usable[i]);
  });
  stats.pyramid_ms=std::chrono::duration<double,std::milli>(Clock::now()-pyramid_start).count();
  std::array<std::vector<Track>, 3> finished;
  const bool parallel_tracking = cfg.vision_threads > 1 &&
                                 !usable[0].empty() && !usable[2].empty();
  auto track = [&](int i) {
    if (!usable[i].empty()) {
      // The rotation-seeded shallow LK prototype degraded heading in
      // the time-varying bias replay. Keep the proven P2.2 temporal
      // tracking path by default; geometry is independently monitored.
      const auto start=Clock::now();
      const R *seed=nullptr;
      front[i].track(time, i, pyramids[i], i == 0 ? pyramids[1] : empty_pyramid,
                     cfg.featureLimit(i), finished[i],cfg.rotation_tracking?&cam[i]:nullptr,
                     cfg.rotation_tracking && i==0 && !usable[1].empty()?&cam[1]:nullptr,seed,
                     cfg.parallel_lk && (!parallel_tracking || i==1)?cfg.vision_threads:1,
                     cfg.refill_ratio,cfg.prune_reverse_lk,cfg.stereo_temporal_gate,cfg.flow_consensus);
      stats.flow_consensus_pruned[i]+=front[i].timing.consensus_pruned;
      stats.camera_timing[i]=front[i].timing;
      stats.camera_track_ms[i]=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
    }
  };
  if (parallel_tracking)
    imageParallelFor(2, cfg.vision_threads,cfg.native_image_parallel,[&](int job) { track(job * 2); });
  for (int i = 0; i < 3; i++) {
    auto &f = front[i];
    if (!usable[i].empty())
      stats.camera_time[i] = time;
    // The right image supplies stereo residuals or independent time tracks,
    // never both.
    // Right-eye observations from stereo cannot also be consumed as separate
    // tracks. Flush right-only tracks when valid stereo matching resumes.
    bool stereo = stats.features[1] > 0;
    if (i == 1 && stereo) {
      for (auto &tr : f.tracks)
        done.push_back(std::move(tr));
      f.tracks.clear();
      f.last = pyramids[i][0];
      f.last_pyramid = pyramids[i];
      f.stamp = time;
    } else if (!usable[i].empty()) {
      if (!parallel_tracking || i == 1)
        track(i);
      for (auto &tr : finished[i])
        done.push_back(std::move(tr));
    } else if (stats.blank[i] && !frames[i].empty()) {
      // Explicit obscuration: terminate the old track, do not bridge it.
      for (auto &tr : f.tracks)
        done.push_back(std::move(tr));
      f.tracks.clear();
      f.last.release();
      f.last_pyramid.clear();
    }
    if(i==0 && cfg.rotation_tracking) {
      stats.rotation=usable[0].empty()?RotationEvidence{}:f.rotation;
      stats.stereo_temporal_pruned+=stats.rotation.temporal_pruned;
      if(usable[0].empty())stats.rotation.to=time;
      if(cfg.gyro_bias_guard) {
        // An independent down-camera tick is not a new invalid stereo
        // measurement. Preserve recent guard history, without counting it
        // twice. Explicitly blank front frames or a real front gap still
        // invalidate it as before.
        const bool independent_tick=cfg.retain_short_tracks &&
            frames[0].empty() && time-stats.camera_time[0]<=.15;
        if(!independent_tick) gyro_guard.observe(stats.rotation,cfg);
        stats.rotation_gyro_error.setZero();
        R raw,J;
        if(stats.rotation.valid && gyro_guard.integrate(stats.rotation.from,time,prior.x.bg,raw,J)) {
          Eigen::AngleAxisd d(raw.transpose()*stats.rotation.delta);
          stats.rotation_gyro_error=d.axis()*d.angle();
        }
        stats.bias_anchor=gyro_guard.anchor;
        stats.bias_candidate=gyro_guard.candidate;
        stats.bias_uncertainty=gyro_guard.uncertainty;
        stats.bias_evidence=int(gyro_guard.evidence.size());
        stats.bias_confirmed=gyro_guard.confirmed;
        stats.angular_static=gyro_guard.staticReady(time);
      }
    }
    if (cfg.p27_capture)
      for (const auto &tr : f.tracks)
        for (auto it=tr.rbegin();it!=tr.rend()&&it->t==time;++it)
          p27_pixels.push_back({tr.id,it->camera,it->pixel});
    if (debug_mask)
      for (const auto &tr : f.tracks)
        snapshotTrack(tr,time,prior.landmarkIndex(tr.id)>=0,debug_mask,debug_points,debug_links);
    for (const auto &tr : f.tracks)
      for (auto it = tr.rbegin(); it != tr.rend() && it->t == time; ++it)
        stats.features[it->camera]++;
    for (auto it = f.tracks.begin(); it != f.tracks.end();) {
      const bool mapped = prior.landmarkIndex(it->id) >= 0;
      if (mapped) {
        // Current observation only: old samples were consumed at promotion or
        // previous map updates, and must never enter the structureless factor.
        if (it->back().t == time) {
          if(cfg.batch_landmark_observations) {
            // Copy only current unconsumed pixels. Existing map points are
            // updated together after all camera track/maturity processing.
            Track obs;obs.id=it->id;
            for(const auto &sample:*it) if(sample.t==time)obs.push_back(sample);
            pending_landmark_observations.push_back(std::move(obs));
          } else if (!mapUpdate(*it, false)) {
            it = f.tracks.erase(it);
            continue;
          }
          it->erase(it->begin(),
                    std::find_if(it->begin(), it->end(),
                                 [&](const Sample &u) { return u.t == time; }));
        }
        if (time - it->back().t > .25) {
          it = f.tracks.erase(it);
          continue;
        }
      } else if (cfg.feature_lifecycle && cfg.persistent_vision) {
        // OpenVINS-inspired separation of image tracking from feature
        // marginalization. An expired segment cannot re-enter fusion.
        if (time-it->back().t > .25) {
          if (!it->reference_only) done.push_back(std::move(*it));
          it = f.tracks.erase(it);
          continue;
        }
        if (!it->reference_only) {
          const bool fresh = it->back().t == time;
          // If multiple clones must leave on this tick, the age check
          // also covers them. Never carry an unconsumed invalid clone.
          const bool eviction = (int(prior.poses.size()) > cfg.window &&
                                 it->front().t <= prior.poses.front().t) ||
                                time-it->front().t >= cfg.clone_horizon;
          const bool mature = fresh && time-it->front().t >=
              cfg.trackAge(i)+.025*((it->id/3)%3);
          bool promoted = false;
          if (fresh && (mature || eviction) && time>=it->next_promotion) {
            promoted = mapUpdate(*it,true);
            it->next_promotion = time+.12;
          }
          if (promoted) {
            it->erase(it->begin(),std::find_if(it->begin(),it->end(),
                [time](const Sample &u){return u.t==time;}));
          } else if (eviction || (mature && i==0 &&
                                    it->size()>=3 && it->front().t!=it->back().t)) {
            // Stereo can be finalized earlier; mono accumulates baseline
            // until clone eviction or natural tracking loss. Keep only the
            // latest pixels for KLT; appendFresh discards those before any
            // new measurement is appended. Even rejected/budget-dropped
            // segments are not reused.
            if (it->size()>=2 && it->front().t!=it->back().t) {
              done.push_back(*it);
              ++stats.track_segments[i];
            }
            it->consumeSegment();
          }
        }
      } else if (cfg.async_tracks && !keep_anchor && it->back().t != time &&
                 !(int(prior.poses.size()) > cfg.window && it->front().t <= prior.poses.front().t) &&
                 !(time-it->front().t >= cfg.clone_horizon) &&
                 time-it->back().t <= .25) {
        // Another camera tick must not terminate a still-live track merely
        // because its maturity threshold elapsed. Preserve its own KLT
        // reference and wait for a new measurement on that camera. If a
        // required clone is leaving the window, retire before marginalizing.
        ++it;
        continue;
      } else if (keep_anchor) {
        // The KLT reference pixel must still correspond to f.last. If the
        // removed clone is its last observation (asynchronous missing stream),
        // finish the track rather than track from a pixel in an older image.
        if (it->back().t == victim) {
          done.push_back(std::move(*it));
          it = f.tracks.erase(it);
          continue;
        }
        // For low parallax, try to mature the live track with old+new views.
        // Dropped pixels are not fused, and no map measurements are reused.
        if (time - it->front().t >= .20 && mapUpdate(*it, true)) {
          it->erase(it->begin(),
                    std::find_if(it->begin(), it->end(),
                                 [&](const Sample &u) { return u.t == time; }));
        } else {
          it->erase(
              std::remove_if(it->begin(), it->end(),
                             [&](const Sample &u) { return u.t == victim; }),
              it->end());
          if (it->empty()) {
            it = f.tracks.erase(it);
            continue;
          }
          if (!cfg.persistent_vision) active.push_back(*it);
        }
      } else if (time - it->front().t >=
                     (cfg.persistent_vision ? cfg.trackAge(i) + .025 * ((it->id / 3) % 3) : .32) ||
                 (int(prior.poses.size()) > cfg.window &&
                  it->front().t <= prior.poses.front().t) ||
                 (cfg.async_tracks && time-it->front().t>=cfg.clone_horizon)) {
        // A mature, live track becomes a correlated landmark instead of
        // being discarded. No old pixels may be fused again.
        if (mapUpdate(*it, true)) {
          it->erase(it->begin(),
                    std::find_if(it->begin(), it->end(),
                                 [&](const Sample &u) { return u.t == time; }));
        } else {
          // Age alone is not enough for a low-rate camera. If promotion
          // failed, wait for at least three actual camera timestamps, but
          // never retain a sample whose clone must be marginalized.
          int distinct=0;
          double previous=-1e100;
          for(const auto &sample:*it)
            if(sample.t!=previous) { ++distinct; previous=sample.t; }
          const bool eviction=int(prior.poses.size())>cfg.window &&
                              it->front().t<=prior.poses.front().t;
          if(cfg.retain_short_tracks && distinct<3 && !eviction &&
             time-it->front().t<cfg.clone_horizon &&
             time-it->back().t<=.25) {
            ++it;
            continue;
          }
          done.push_back(std::move(*it));
          it = f.tracks.erase(it);
          continue;
        }
      } else {
        if (!cfg.persistent_vision) active.push_back(*it);
      }
      ++it;
    }
  }
  if(!pending_landmark_observations.empty()) {
    auto begin=Clock::now();
    const auto accepted=observeLandmarksBatch(pending_landmark_observations);
    std::unordered_set<uint64_t> rejected;
    for(size_t i=0;i<accepted.size();++i) if(!accepted[i]) {
      const auto id=pending_landmark_observations[i].id;
      rejected.insert(id);
      if(debug_mask)debug_rejected.insert(id);
    }
    for(auto &f:front)
      f.tracks.erase(std::remove_if(f.tracks.begin(),f.tracks.end(),
          [&](const Track &tr){return rejected.count(tr.id)!=0;}),f.tracks.end());
    stats.map_ms+=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
  }
  stats.tracking_ms = std::max(0., elapsed_ms() - stats.map_ms);
  phase = Clock::now();
  done.erase(std::remove_if(done.begin(), done.end(),
                            [&](const Track &tr) {
                              return tr.reference_only || prior.landmarkIndex(tr.id) >= 0;
                            }),
             done.end());
  pruneLandmarks();
  if (!cfg.rolling_visual_evidence && stats.visual_tracks >= 5) {
    stats.visual = t;
    stats.visual_result = "map fused";
  }
  if (stats.visual_stereo >= 5) {
    stats.metric = t;
    scale = true;
    stats.scale_source = 1;
  }
  stats.map_ms += elapsed_ms();
  phase = Clock::now();
  // Long tracks are preferred when processing budget is limited.
  if (cfg.persistent_vision && int(done.size()) > cfg.max_factor_tracks) {
    std::stable_sort(done.begin(), done.end(), [](const Track &a, const Track &b) {
      return a.size() > b.size();
    });
    if (cfg.mono_factor_reserve && cfg.camera_enabled[2]) {
      // Stereo contains two samples per time. A raw track-length sort alone
      // can starve the independent down-looking camera. Reserve feasible
      // temporal tracks, then fill unused capacity with the longest remaining
      // tracks in deterministic order. No extra consumption or forced update.
      std::vector<Track> selected;
      selected.reserve(cfg.max_factor_tracks);
      int reserved=0;
      for (auto &tr:done) {
        if (reserved>=cfg.mono_factor_reserve) break;
        if (tr.size()>=(cfg.two_view_mono?2u:3u) && tr.front().camera==2 && tr.front().t!=tr.back().t) {
          selected.push_back(std::move(tr));
          tr.clear();
          ++reserved;
        }
      }
      for(auto &tr:done) {
        if(int(selected.size())>=cfg.max_factor_tracks) break;
        if(!tr.empty()) selected.push_back(std::move(tr));
      }
      done=std::move(selected);
    } else done.resize(cfg.max_factor_tracks);
  }
  // Persistent mode consumes each pixel once; legacy mode also refits open
  // tracks against the persistent prior for a provisional output.
  fuse(prior, done, true);
  if(cfg.rolling_visual_evidence) {
    const double qualified=visual_evidence.qualified(t);
    if(qualified>stats.visual) {
      stats.visual=qualified;
      stats.visual_result="rolling fused";
    }
  }
  if (keep_anchor) {
    prior.erasePose(1);
    stats.retained_anchors++;
  } else {
    while (prior.poses.size() > 1 && (int(prior.poses.size()) > cfg.window ||
                                      time - prior.poses.front().t >= cfg.clone_horizon))
      prior.pop();
  }
  output = prior;
  if (!cfg.persistent_vision) fuse(output, active, false);
  stats.factor_ms = elapsed_ms();
  for(int i=0;i<3;++i) {
    if (!frames[i].empty() && cfg.camera_enabled[i]) {
      ++stats.camera_frames[i];
      stats.last_features[i]=stats.features[i];
    }
    if (stats.visual_by_camera[i]>0) {
      stats.camera_fused_tracks[i]+=stats.visual_by_camera[i];
      ++stats.camera_fused_batches[i];
      stats.camera_fused_time[i]=t;
    }
  }
  stats.visual_dp = (output.x.p-before.p).norm();
  stats.visual_dv = (output.x.v-before.v).norm();
  const Eigen::AngleAxisd delta_rot(before.rot.transpose()*output.x.rot);
  stats.visual_dr = delta_rot.angle();
  stats.visual_dtheta = delta_rot.axis() * delta_rot.angle();
  stats.visual_delta_bg = output.x.bg-before.bg;
  stats.visual_delta_ba = output.x.ba-before.ba;
  // Planned non-stereo configurations can initialize from the existing
  // metric plane+visual factor, not from a range reading alone. Require
  // repeated successful current-time updates with fresh co-visible ranges.
  if (!scale && !cfg.stereo_enabled()) {
    if (stats.plane_metric == t && stats.visual_plane >= 5 &&
        t - stats.tof < .12 && output.P.allFinite() &&
        output.P.block<3, 3>(3, 3).trace() < 1. && !output.jump.size()) {
      if (t - last_plane_init > .15 || last_plane_init < stats.plane_since)
        plane_init_frames = 0;
      last_plane_init = t;
      if (++plane_init_frames >= 3) {
        scale = true;
        stats.scale_source = 2;
      }
    } else if (t - last_plane_init > .15) {
      plane_init_frames = 0;
    }
  }
  if (debug_mask) try {
    const auto health=healthReport();
    const double pos_cov=output.P.block<3,3>(3,3).trace();
    const std::array<const char*,3> labels{"LEFT","RIGHT","MONO"};
    for (int i=0;i<3;++i)
      if (cfg.camera_enabled[i] && ((debug_mask&(1u<<i)) || ((debug_mask&8) && i<2)))
        debug_images.eyes[i]=drawEye(frames[i],debug_points[i],debug_rejected,
                                      labels[i],stats,i,health.state,health.reason,pos_cov);
    if ((debug_mask&8) && !debug_images.eyes[0].empty() && !debug_images.eyes[1].empty()
        && debug_images.eyes[0].rows==debug_images.eyes[1].rows) {
      cv::hconcat(debug_images.eyes[0],debug_images.eyes[1],debug_images.stereo);
      const int width=debug_images.eyes[0].cols;
      for (const auto &link:debug_links)
        cv::line(debug_images.stereo,link.left,link.right+cv::Point2f(width,0),
                 cv::Scalar(255,190,50),1,cv::LINE_AA);
      // Preserve only requested individual images; montage owns its pixels.
      for (int i=0;i<2;++i) if (!(debug_mask&(1u<<i))) debug_images.eyes[i].release();
    }
  } catch(const cv::Exception &) {
    debug_images={}; // optional drawing cannot invalidate the posterior
  }

}
} // namespace raviro
