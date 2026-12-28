// SPDX-License-Identifier: GPL-3.0-or-later
// RAVIRO P28-A: camera-local track lifetime and fair budgets for mixed
// front stereo {0,1} + independent down mono {2}. No estimator equations.
#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <vector>

namespace ov_msckf::raviro_async {

using Counts = std::array<std::uint64_t, 2>; // front pair, down mono
struct FusionCounters {
  Counts promotion_candidates{}, msckf_attempted{}, msckf_accepted{}, msckf_pixels{},
         slam_attempted{}, slam_accepted{}, slam_pixels{}, init_attempted{}, init_accepted{}, init_pixels{};
};

// A feature may have a front stereo counterpart, but never a cross-rig track.
// Count one track per contributing rig, and individual pixel observations.
template<class Tracks> void count(const Tracks& timestamps, Counts& features, Counts* pixels=nullptr) {
  Counts n{};
  for(const auto& p:timestamps)
    if(p.first<3) n[p.first==2?1:0]+=p.second.size();
  for(std::size_t i=0;i<2;++i) {
    if(n[i]) ++features[i];
    if(pixels) (*pixels)[i]+=n[i];
  }
}
template<class Tracks> bool down_only(const Tracks& timestamps) {
  Counts features{};
  count(timestamps,features);
  return features[1] && !features[0];
}

// The only times in this bounded map are actual propagated camera clones.
// At equal timestamps the two groups share the clone (union of camera bits).
class CloneCameraHistory {
 public:
  void observe(double stamp, const std::vector<int>& ids, double oldest) {
    frames_.erase(frames_.begin(),frames_.lower_bound(oldest));
    if(!std::isfinite(stamp)||stamp<oldest) return;
    unsigned mask=0;
    for(int id:ids) if(id>=0&&id<3) mask|=1u<<id;
    if(mask) frames_[stamp]|=mask;
  }
  std::size_t size() const {return frames_.size();}

  // Candidate from the marginalization set, not from a lost track alone.
  // A real long-lived track must cover >=70% of its own camera's opportunities,
  // still be present in that camera's latest frame, and have temporal baseline.
  // Front 8 and down 5 unique epochs are conservative minima; geometry and
  // innovation remain checked by the unmodified native delayed initializer.
  template<class Tracks> bool eligible(const Tracks& timestamps, double oldest) const {
    for(const auto& p:timestamps) {
      const auto id=p.first;
      if(id>=3||p.second.empty()) continue;
      std::size_t available=0, observed=0;
      double first=0.,last=0.,latest=0.;
      for(auto it=frames_.lower_bound(oldest);it!=frames_.end();++it) {
        if(!(it->second & (1u<<id))) continue;
        ++available;
        latest=it->first;
        if(std::find(p.second.begin(),p.second.end(),latest)==p.second.end()) continue;
        if(!observed) first=latest;
        last=latest; ++observed;
      }
      const std::size_t minimum=id==2?5:8;
      if(observed>=minimum && observed*10>=available*7 &&
          first==oldest && last==latest && last-first>=.12)
        return true;
    }
    return false;
  }
 private:
  std::map<double,unsigned> frames_;
};

// Input is in ascending native rank order; keep the best tracks subject to
// total budget and a minimum opportunity for down tracks when both compete.
// Unused reservation goes to the other group. Never duplicate an index or
// grow the original update bound.
template<class IsDown>
std::vector<std::size_t> balanced_indices(std::size_t count, std::size_t budget,
                                         std::size_t down_reserve, IsDown is_down) {
  budget=std::min(count,budget); down_reserve=std::min(budget,down_reserve);
  std::vector<unsigned char> keep(count,0);
  std::size_t selected=0, down=0;
  for(std::size_t i=count;i>0 && down<down_reserve;--i)
    if(is_down(i-1)) {keep[i-1]=1; ++selected; ++down;}
  for(std::size_t i=count;i>0 && selected<budget;--i)
    if(!keep[i-1]) {keep[i-1]=1; ++selected;}
  std::vector<std::size_t> result; result.reserve(selected);
  for(std::size_t i=0;i<count;++i) if(keep[i]) result.push_back(i);
  return result;
}
} // namespace ov_msckf::raviro_async
