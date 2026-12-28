// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/RaviroAsyncCamera.h"
#include "p28/camera_queue.h"
#include "p28/rate_gate.h"
#include <algorithm>
#include <iostream>
#include <map>
#include <stdexcept>
#include <vector>

using ov_msckf::raviro_async::CloneCameraHistory;
using ov_msckf::raviro_async::balanced_indices;
using ov_msckf::raviro_async::Counts;
using Tracks=std::map<std::size_t,std::vector<double>>;
using raviro::p28::RateGate;
using Q=raviro::p28::CameraQueue<int>;
void check(bool p,const char* context){if(!p)throw std::runtime_error(context);}

int main() {
  // 22 clones interleaved; upstream condition per-camera >22 is impossible
  // with 12 stereo and 11 separate down events, despite complete long tracks.
  CloneCameraHistory h;
  Tracks front,down;
  for(int i=0;i<23;++i) {
    double t=10.+i*.02;
    if(i%2==0){h.observe(t,{0,1},10.);front[0].push_back(t);front[1].push_back(t);}
    else {h.observe(t,{2},10.);down[2].push_back(t);}
  }
  check(front[0].size()==12 && front[0].size()<=22,"legacy unreachable threshold reproduction");
  check(h.eligible(front,10.),"front long history should promote");
  check(!h.eligible(down,10.),"down not at evicting clone must not promote");
  const double first_down=down[2].front();
  check(h.eligible(down,first_down),"down long history at own marginal clone should promote");
  auto short_track=front;short_track[0].resize(6);short_track[1].resize(6);
  check(!h.eligible(short_track,10.),"short/lost front cannot promote");
  auto stale=down;stale[2].pop_back();
  check(!h.eligible(stale,first_down),"stale down track cannot promote");
  // Duplicate times are not independent observations.
  Tracks repeated;repeated[0]=std::vector<double>(25,10.);
  check(!h.eligible(repeated,10.),"duplicate observation cannot pass");
  // Equal timestamps may contain both camera groups but only one clone.
  h.observe(10.44,{2},10.);
  check(h.size()==23,"equal clone timestamp merged");
  h.observe(10.46,{0,1},10.02);
  check(h.size()==23,"history pruned at marginalization");
  // Dropped down frames must not prevent front tracks from promoting.
  CloneCameraHistory only_front;Tracks f;
  for(int i=0;i<23;++i){const double t=20.+i*.033;only_front.observe(t,{0,1},20.);f[0].push_back(t);}
  check(only_front.eligible(f,20.),"missing down does not stall front");
  Counts feature{},pixels{};
  ov_msckf::raviro_async::count(front,feature,&pixels);
  ov_msckf::raviro_async::count(down,feature,&pixels);
  check(feature[0]==1&&feature[1]==1&&pixels[0]==24&&pixels[1]==11,"count each stereo track once");

  auto selected=balanced_indices(100,40,10,[](std::size_t i){return i<20;});
  check(selected.size()==40&&std::is_sorted(selected.begin(),selected.end()),"budget/order");
  check(std::count_if(selected.begin(),selected.end(),[](auto i){return i<20;})==10,"reserve prevents down starvation");
  check(std::adjacent_find(selected.begin(),selected.end())==selected.end(),"no duplicate selection");
  selected=balanced_indices(100,40,10,[](std::size_t){return false;});
  check(selected.size()==40&&selected.front()==60,"unused reservation returns to front");
  selected=balanced_indices(100,40,10,[](std::size_t i){return i>=5;});
  check(selected.size()==40&&selected.back()==99,"unused front capacity available to down");
  check(balanced_indices(4,0,10,[](std::size_t){return true;}).empty(),"zero budget");

  // Realistic 30 Hz timestamps oscillate around ±1 ms with an epoch-sized
  // ROS time value. Strict elapsed-time throttling systematically drops
  // frames on the negative jitter half. The phase gate does not.
  RateGate gate(30.,.003);
  double last=-1.;int native=0,phase=0;
  for(int i=0;i<3000;++i) {
    const double t=1.79791984e9+i/30.+((i%2)?-.001:.001);
    if(t>=last+1./30.) {++native;last=t;}
    if(gate.accept(t))++phase;
  }
  check(native<2300&&phase==3000,"phase rate gate restores jittered 30hz");
  RateGate gate60(30.,.003);int accepted=0;
  for(int i=0;i<600;++i)if(gate60.accept(100.+i/60.))++accepted;
  check(accepted==300,"true 60hz input bounded to 30hz");
  check(!gate60.accept(100.),"retrograde sample rejected");
  check(gate60.accept(120.)&&!gate60.accept(120.001),"no catch-up burst");

  // Reproduce the 25ms limiter dropping a down frame which arrives
  // 50ms behind the IMU watermark, after a newer stereo frame.
  Q old(.025,16),candidate(.070,16);
  old.push(30.033,0,0);candidate.push(30.033,0,0);
  check(old.pop(30.060).has_value()&&!candidate.ready(30.060),"old reorder prematurely commits");
  check(!old.push(30.010,2,2)&&old.late_by_group[2]==1,"old late down counted");
  check(candidate.push(30.010,2,2),"larger bounded reorder retains late down");
  check(candidate.pop(30.090)->group==2&&candidate.pop(30.120)->group==0,"mixed stamps ordered");
  check(!candidate.push(30.0,0,0)&&candidate.late_by_group[0]==1,"front late independently counted");
  candidate.push(31.,0,0);check(candidate.pop(31.1)->group==0,"no all-camera barrier");
  Q capped(.070,1);capped.push(50.,2,2);capped.push(51.,0,0);
  check(capped.overflow_by_group[2]==1&&capped.size()==1,"overflow accounting");
  std::cout<<"P28-A policy: native throttle "<<native<<"/3000 vs phase "<<phase
           <<"/3000; asynchronous promotion, reserved budget, lag and counters passed\n";
}
