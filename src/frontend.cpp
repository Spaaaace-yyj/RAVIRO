#include "raviro.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
namespace raviro {
using Points = std::vector<cv::Point2f>;
static std::vector<uchar> flow(const cv::Mat &a, const cv::Mat &b,
                               const Points &p, Points &q) {
  Points back;
  std::vector<uchar> ok, reverse;
  std::vector<float> err, err2;
  cv::calcOpticalFlowPyrLK(a, b, p, q, ok, err, {19, 19}, 3);
  cv::calcOpticalFlowPyrLK(b, a, q, back, reverse, err2, {19, 19}, 3);
  for (size_t i = 0; i < p.size(); i++)
    ok[i] = ok[i] && reverse[i] && cv::norm(p[i] - back[i]) < .8 &&
            err[i] < 24 && q[i].x >= 4 && q[i].y >= 4 && q[i].x < b.cols - 4 &&
            q[i].y < b.rows - 4;
  return ok;
}
void Frontend::track(double time, int id, const cv::Mat &img,
                     const cv::Mat &right, int limit,
                     std::vector<Track> &done) {
  if (img.empty())
    return;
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
    auto ok = flow(last, img, p, q);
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
    for (auto pt : extra)
      tracks.push_back({{time, id, pt}});
  }
  if (!tracks.empty() && !right.empty() && right.size() == img.size()) {
    p.clear();
    for (auto &tr : tracks)
      p.push_back(tr.back().pixel);
    auto ok = flow(img, right, p, q);
    for (size_t i = 0; i < p.size(); i++)
      if (ok[i] && std::abs(p[i].y - q[i].y) < .9 && p[i].x - q[i].x > .65 &&
          p[i].x - q[i].x < .35 * img.cols)
        tracks[i].push_back({time, 1, q[i]});
  }
  last = img.clone();
  stamp = time;
}
void Estimator::images(double time, const std::array<cv::Mat, 3> &frames) {
  if (!ready)
    return;
  advance(time);
  if (!prior.poses.empty() && time <= prior.poses.back().t)
    return;
  // A stream can be alive while its image is fully occluded. Reject uniform
  // images before choosing a stereo or independent-right tracking mode.
  auto usable = frames;
  for (int i = 0; i < 3; ++i) {
    if (frames[i].empty())
      continue;
    cv::Scalar mean, deviation;
    cv::meanStdDev(frames[i], mean, deviation);
    stats.blank[i] = deviation[0] < 2.;
    if (stats.blank[i])
      usable[i].release();
  }
  stats.features.fill(0);
  stats.visual_by_camera.fill(0);
  stats.visual_plane = 0;
  stats.visual_tracks = stats.visual_stereo = stats.visual_candidates = 0;
  stats.visual_result = "insufficient geometry";
  prior.clone(time);
  std::vector<Track> done, active;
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
      f.last.release();
    } else if (!usable[i].empty()) {
      f.track(time, i, usable[i], i == 0 ? usable[1] : cv::Mat(), cfg.features,
              done);
    } else if (stats.blank[i] && !frames[i].empty()) {
      // Explicit obscuration: terminate the old track, do not bridge it.
      for (auto &tr : f.tracks)
        done.push_back(std::move(tr));
      f.tracks.clear();
      f.last.release();
    }
    for (const auto &tr : f.tracks)
      for (auto it = tr.rbegin(); it != tr.rend() && it->t == time; ++it)
        stats.features[it->camera]++;
    for (auto it = f.tracks.begin(); it != f.tracks.end();) {
      if (time - it->front().t >= .32 ||
          (int(prior.poses.size()) > cfg.window &&
           it->front().t <= prior.poses.front().t)) {
        done.push_back(std::move(*it));
        it = f.tracks.erase(it);
      } else {
        active.push_back(*it);
        ++it;
      }
    }
  }
  // Only terminated tracks enter the persistent prior. Refit open tracks from
  // scratch.
  fuse(prior, done, true);
  while (prior.poses.size() > 1 && (int(prior.poses.size()) > cfg.window ||
                                    time - prior.poses.front().t >= .32))
    prior.pop();
  output = prior;
  fuse(output, active, false);
}
} // namespace raviro
