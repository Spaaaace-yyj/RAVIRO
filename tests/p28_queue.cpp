// SPDX-License-Identifier: GPL-3.0-or-later
#include "p28/camera_queue.h"
#include <iostream>
#include <stdexcept>
using Q=raviro::p28::CameraQueue<int>;
void require(bool p){if(!p)throw std::runtime_error("P28 queue assertion");}
int main() {
  constexpr double common=.0033531012258391, down=-.005995879439673315;
  const auto t=Q::retime(10.,down,common);
  require(std::abs((t+common)-(10.+down))<1e-12);
  Q q(.025,4);
  require(q.push(10.010,0,0));
  require(q.push(t,2,2));
  require(!q.ready(10.01));
  auto d=q.pop(10.05); require(d && d->group==2);
  auto f=q.pop(10.05); require(f && f->group==0);
  require(!q.push(9.0,0,0)); require(q.late==1);
  // A missing down camera does not stall stereo, and vice versa.
  require(q.push(11.,0,0)); require(q.pop(11.1)->group==0);
  require(q.push(12.,2,2)); require(q.pop(12.1)->group==2);
  // Equal physical timestamps: one upstream clone, deterministic group order.
  q.push(13.,2,2); q.push(13.,0,0);
  require(q.pop(13.1)->group==0); require(q.pop(13.1)->group==2);
  for(int i=0;i<6;++i)q.push(14.+i,0,i);
  require(q.overflow==2 && q.size()==4); require(q.pop(20.)->value==2);
  Q rt(.07,8);
  rt.push(30.,0,1);rt.push(30.01,2,2);rt.push(30.2,0,3);
  rt.discard_before(30.15);
  require(rt.size()==1&&rt.stale==2&&rt.stale_by_group[0]==1&&rt.stale_by_group[2]==1);
  require(rt.overflow==0&&rt.late==0&&!rt.ready(30.25));
  require(rt.pop(30.28)->value==3);
  require(!rt.push(30.1,0,4)&&rt.late==1);
  std::cout<<"P28 queue: clock retiming, reorder, independent cameras, duplicate/overflow OK\n";
}
