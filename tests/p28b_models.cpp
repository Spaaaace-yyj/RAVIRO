// SPDX-License-Identifier: GPL-3.0-or-later
#include "p28/startup_bias.h"
#include "p28/tof_geometry.h"
#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>

using namespace raviro::p28;
static void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
static std::vector<float> plane_image(int n,TofGeometryOptions o,Eigen::Vector3d normal,double d){
  std::vector<float> depth;
  for(int v=0;v<n;++v)for(int u=0;u<n;++u)depth.push_back(float(d/normal.dot(ray(u,v,n,o))));
  return depth;
}
static StereoPixels pixels(double displacement=0.){
  StereoPixels p;
  for(int c=0;c<2;++c)for(size_t i=0;i<20;++i)p[c].emplace(i,Eigen::Vector2d(20.+(i%5)*30+displacement,30.+(i/5)*30));
  return p;
}
static std::optional<GyroPrior> bias_test(bool move,bool impact,bool noimage){
  StartupBias b;int frame=0;
  for(int i=0;i<240;++i){
    double t=100.+.005*i;
    Eigen::Vector3d w(.001,-.002,.0004),a(0,0,9.81);
    w.x()+=.003*std::sin(10*t);
    if(impact&&i==110)w.x()=1.;
    b.imu(t,w,a);
    if(i%6==0&&!noimage){b.front(t,pixels(move?.2*frame:0.),9.81);++frame;}
  }
  return b.prior();
}
int main(){
  TofGeometryOptions o;
  check(valid_geometry(o),"default geometry");
  auto axial=plane_image(8,o,Eigen::Vector3d::UnitZ(),1.);
  auto p=fit_plane(10.,8,axial,o);check(bool(p),"axial plane");
  check(std::abs(p->distance-1.)<1e-6&&p->inliers==64,"axial distance");
  check(std::abs(ray(0,0,8,o).x()+3.5/9.65685424949)<1e-8,"nominal 8x8 K");
  // An oblique plane with a compact foreground and invalid zones.
  Eigen::Vector3d normal(.14,-.08,1.);normal.normalize();
  for(int n:{4,8})for(auto model:{DistanceModel::Axial,DistanceModel::Radial}){
    o.model=model;auto d=plane_image(n,o,normal,.9);
    d[0]=NAN;d[1]=.3f;d[n]=.25f;
    if(n==8)for(int i=0;i<6;++i)d[56+i]=.5f;
    auto m=fit_plane(11.,n,d,o);
    check(m&&std::abs(m->distance-.9)<1e-6&&m->normal.dot(normal)>.99999,"robust oblique plane");
  }
  o.model=DistanceModel::Axial;
  std::vector<float> invalid(64,NAN);
  check(!fit_plane(10.,8,invalid,o),"invalid plane accepted");
  for(int i=0;i<20;++i)invalid[i]=1.;
  check(!fit_plane(10.,8,invalid,o),"weak coverage accepted");
  o.calibration_size=4;o.K={4.8284,4.8284,1.5,1.5};
  check(!fit_plane(10.,8,axial,o),"wrong calibrated size accepted");
  o=TofGeometryOptions{};
  // Raw image byte decoding with padding and byte order.
  for(bool big:{false,true}){
    std::vector<uint8_t> bytes(4*20);
    uint32_t bits=0x3f800000;
    for(int v=0;v<4;++v)for(int u=0;u<4;++u)
      for(int k=0;k<4;++k)bytes[v*20+u*4+k]=uint8_t(bits>>(8*(big?3-k:k)));
    auto a=decode_depth(bytes,4,4,20,big);
    check(a&&a->size()==16&&a->back()==1.f,"image endian/stride");
    check(!decode_depth(bytes,8,8,32,big),"short image accepted");
  }
  TofQueue q(3);
  auto sample=*p;sample.stamp=10.01;check(q.push(sample),"queue push");
  sample.stamp=10.04;check(q.push(sample),"queue push2");
  check(!q.push(sample),"duplicate accepted");
  auto m=q.match(10.012,.018,10.1);check(m&&m->stamp==10.01,"nearest match");
  check(!q.match(10.012,.018,10.1),"frame reused");
  check(!q.match(10.04,.018,10.035),"unbracketed frame consumed");
  check(q.match(10.04,.018,10.1).has_value(),"watermark match");
  sample.stamp=10.01;check(!q.push(sample),"late duplicate accepted");
  sample.stamp=11.;q.push(sample);check(!q.match(11.2,.018,11.3)&&q.stale==1,"stale range");
  for(int i=0;i<5;++i){sample.stamp=12.+.02*i;q.push(sample);}
  check(q.size()==3&&q.overflow==2,"queue bound");
  // Numerical derivatives for actual JPL left error and gauge directions.
  const Eigen::Matrix3d R=Eigen::AngleAxisd(.44,Eigen::Vector3d(.2,.4,.8).normalized()).toRotationMatrix();
  const Eigen::Vector3d pos(.3,-.7,1.5),pt(.15,.05,-1.1);
  auto H=height_jacobian(R,pt);
  double e=1e-6;
  for(int k=0;k<3;++k){
    Eigen::Vector3d u=Eigen::Vector3d::Unit(k);
    Eigen::Matrix3d rp=Eigen::AngleAxisd(-e,u).toRotationMatrix()*R,rm=Eigen::AngleAxisd(e,u).toRotationMatrix()*R;
    double v=(world_height(rp,pos,pt)-world_height(rm,pos,pt))/(2*e);
    check(std::abs(v-H(k))<1e-7,"JPL derivative sign");
  }
  check(std::abs((H.head<3>()*R*Eigen::Vector3d::UnitZ())(0))<1e-12,"yaw gauge");
  check(H(3)==0&&H(4)==0&&H(5)-1.==0,"translation gauge with unknown plane");
  Eigen::Matrix3d yaw=Eigen::AngleAxisd(.6,Eigen::Vector3d::UnitZ()).toRotationMatrix();
  check(std::abs(world_height(R*yaw.transpose(),yaw*pos+Eigen::Vector3d(.6,-.3,2),pt)-world_height(R,pos,pt)-2)<1e-12,"finite gauge");
  auto b=bias_test(false,false,false);check(b&&b->samples>100,"static gyro prior");
  check((b->mean-Eigen::Vector3d(.001,-.002,.0004)).norm()<.001,"gyro mean");
  check(!bias_test(true,false,false),"slow cumulative drift accepted");
  check(!bias_test(false,true,false),"impact accepted");
  check(!bias_test(false,false,true),"no-image accepted");
  check(!StartupBias::independent(*b,102.,2.),"overlap permitted");
  check(StartupBias::independent(*b,124.,2.),"disjoint prior rejected");
  check(!StartupBias::independent(*b,200.,2.),"stale prior permitted");
  StartupBias prior;check((prior.aged_variance(*b,124.,.00002).array()>b->variance.array()).all(),"age variance");
  // Instrumentation: no relaxation of static gates, explicit failure reasons.
  StartupBias moving;StartupBias sparse;StartupBias missing;
  for(int i=0;i<900;++i){
    double t=100.+.005*i;
    for(auto* f:{&moving,&sparse,&missing})f->imu(t,Eigen::Vector3d::Zero(),Eigen::Vector3d(0,0,9.81));
    if(i%6==0){moving.front(t,pixels(.2*i/6.),9.81);sparse.front(t,StereoPixels{},9.81);}
  }
  check(moving.evidence().pixel_reject>0&&!moving.prior()&&moving.finished(),"pixel reject counters");
  check(sparse.evidence().track_reject>0&&!sparse.prior(),"track reject counters");
  check(missing.finished()&&!missing.prior()&&missing.evidence().stereo_frames==0,"no frames expired");
  std::cout<<"P28-B ToF axial/radial, plane/outlier/queue/gauge/JPL and independent startup bias passed\n";
}
