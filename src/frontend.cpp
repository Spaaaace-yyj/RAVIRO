#include "raviro.hpp"
#include "parallel.hpp"
#include <algorithm>
#include <chrono>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
namespace raviro {
using Points = std::vector<cv::Point2f>;
static std::vector<cv::Mat> pyramid(const cv::Mat &img) {
  std::vector<cv::Mat> out;
  // Own the pixels (input may be a ROS message buffer) and reuse gradients.
  cv::buildOpticalFlowPyramid(img, out, {19,19}, 3, true,
                             cv::BORDER_REFLECT_101, cv::BORDER_CONSTANT, false);
  return out;
}
static std::vector<uchar> flow(const std::vector<cv::Mat> &a,
                               const std::vector<cv::Mat> &b,
                               const Points &p, Points &q) {
  Points back;
  std::vector<uchar> ok, reverse;
  std::vector<float> err, err2;
  cv::calcOpticalFlowPyrLK(a, b, p, q, ok, err, {19, 19}, 3);
  cv::calcOpticalFlowPyrLK(b, a, q, back, reverse, err2, {19, 19}, 3);
  for (size_t i = 0; i < p.size(); i++)
    ok[i] = ok[i] && reverse[i] && cv::norm(p[i] - back[i]) < .8 &&
            err[i] < 24 && q[i].x >= 4 && q[i].y >= 4 && q[i].x < b[0].cols - 4 &&
            q[i].y < b[0].rows - 4;
  return ok;
}
void Frontend::track(double time, int id, const std::vector<cv::Mat> &current_pyramid,
                     const std::vector<cv::Mat> &right_pyramid, int limit,
                     std::vector<Track> &done) {
  if (current_pyramid.empty())
    return;
  const auto &img = current_pyramid[0];
  Points p, q;
  std::vector<Track> good;
  cv::Mat mask(img.size(), CV_8U, cv::Scalar(255));
  if (!tracks.empty() && last.size() == img.size() && time - stamp < .25) {
    for (auto &tr : tracks) {
      auto it = tr.rbegin();
      if (it->camera != id)
        ++it;
      p.push_back(it->pixel);
    }
    if (last_pyramid.empty()) last_pyramid = pyramid(last);
    auto ok = flow(last_pyramid, current_pyramid, p, q);
    for (size_t i = 0; i < tracks.size(); i++) {
      auto &tr = tracks[i];
      if (!ok[i]) {
        done.push_back(std::move(tr));
        continue;
      }
      tr.push_back({time, id, q[i]});
      good.push_back(std::move(tr));
      cv::circle(mask, q[i], 12, 0, -1);
    }
  } else
    for (auto &tr : tracks)
      done.push_back(std::move(tr));
  tracks.swap(good);
  if (int(tracks.size()) < limit) {
    Points extra;
    cv::goodFeaturesToTrack(img, extra, limit - tracks.size(), .008, 13, mask);
    for (auto pt : extra) {
      Track tr{{time, id, pt}};
      tr.id = (++next_id) * 3 + id;
      tracks.push_back(std::move(tr));
    }
  }
  if (!tracks.empty() && !right_pyramid.empty() && right_pyramid[0].size() == img.size()) {
    p.clear();
    for (auto &tr : tracks)
      p.push_back(tr.back().pixel);
    auto ok = flow(current_pyramid, right_pyramid, p, q);
    for (size_t i = 0; i < p.size(); i++)
      if (ok[i] && std::abs(p[i].y - q[i].y) < .9 && p[i].x - q[i].x > .65 &&
          p[i].x - q[i].x < .35 * img.cols)
        tracks[i].push_back({time, 1, q[i]});
  }
  last = current_pyramid[0];
  last_pyramid = current_pyramid;
  stamp = time;
}
void Estimator::images(double time, const std::array<cv::Mat, 3> &frames) {
  if (!ready)
    return;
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
  stats.tracking_ms = stats.map_ms = stats.factor_ms = 0;
  auto mapUpdate = [&](const Track &tr, bool is_promotion) {
    auto begin = Clock::now();
    bool ok = is_promotion ? promote(tr) : observeLandmark(tr);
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
  std::vector<Track> done, active;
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
  parallelFor(live_cameras, cfg.vision_threads, [&](int job) {
    const int i = active_cameras[job];
    pyramids[i] = pyramid(usable[i]);
  });
  std::array<std::vector<Track>, 3> finished;
  auto track = [&](int i) {
    if (!usable[i].empty())
      front[i].track(time, i, pyramids[i], i == 0 ? pyramids[1] : empty_pyramid,
                     cfg.features, finished[i]);
  };
  const bool parallel_tracking = cfg.vision_threads > 1 &&
                                 !usable[0].empty() && !usable[2].empty();
  if (parallel_tracking)
    parallelFor(2, cfg.vision_threads, [&](int job) { track(job * 2); });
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
    for (const auto &tr : f.tracks)
      for (auto it = tr.rbegin(); it != tr.rend() && it->t == time; ++it)
        stats.features[it->camera]++;
    for (auto it = f.tracks.begin(); it != f.tracks.end();) {
      const bool mapped = prior.landmarkIndex(it->id) >= 0;
      if (mapped) {
        // Current observation only: old samples were consumed at promotion or
        // previous map updates, and must never enter the structureless factor.
        if (it->back().t == time) {
          if (!mapUpdate(*it, false)) {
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
                     (cfg.persistent_vision ? cfg.track_update_sec + .025 * ((it->id / 3) % 3) : .32) ||
                 (int(prior.poses.size()) > cfg.window &&
                  it->front().t <= prior.poses.front().t)) {
        // A mature, live track becomes a correlated landmark instead of
        // being discarded. No old pixels may be fused again.
        if (mapUpdate(*it, true)) {
          it->erase(it->begin(),
                    std::find_if(it->begin(), it->end(),
                                 [&](const Sample &u) { return u.t == time; }));
        } else {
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
  stats.tracking_ms = std::max(0., elapsed_ms() - stats.map_ms);
  phase = Clock::now();
  done.erase(std::remove_if(done.begin(), done.end(),
                            [&](const Track &tr) {
                              return prior.landmarkIndex(tr.id) >= 0;
                            }),
             done.end());
  pruneLandmarks();
  if (stats.visual_tracks >= 5) {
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
    done.resize(cfg.max_factor_tracks);
  }
  // Persistent mode consumes each pixel once; legacy mode also refits open
  // tracks against the persistent prior for a provisional output.
  fuse(prior, done, true);
  if (keep_anchor) {
    prior.erasePose(1);
    stats.retained_anchors++;
  } else {
    while (prior.poses.size() > 1 && (int(prior.poses.size()) > cfg.window ||
                                      time - prior.poses.front().t >= .32))
      prior.pop();
  }
  output = prior;
  if (!cfg.persistent_vision) fuse(output, active, false);
  stats.factor_ms = elapsed_ms();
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
}
} // namespace raviro
