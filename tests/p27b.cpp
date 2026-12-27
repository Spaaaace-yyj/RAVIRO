#include "p27_frontend.hpp"
#include <iostream>
#include <set>
#include <map>
#include <chrono>
using namespace raviro;
using namespace raviro::p27;
namespace {
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
std::set<uint64_t> ids(const std::vector<Estimator::RawPixel>& p,int camera){
  std::set<uint64_t> s;for(const auto& x:p)if(x.camera==camera)check(s.insert(x.id).second,"duplicate id per eye");return s;
}
size_t overlap(const std::set<uint64_t>& a,const std::set<uint64_t>& b){
  size_t n=0;for(auto id:a)n+=b.count(id);return n;
}
cv::Matx33d K(const Camera& c){return {c.fx,0,c.cx,0,c.fy,c.cy,0,0,1};}
// Generate each camera's delivered distorted pixels from one textured metric
// plane with independently calibrated intrinsics and nonhorizontal extrinsics.
struct Plane {
  cv::Mat texture;
  std::array<cv::Mat,3> mx,my;
  explicit Plane(const std::array<TrackingCamera,3>& cams) {
    texture.create(800,1000,CV_8U);cv::RNG rng(541);
    rng.fill(texture,cv::RNG::UNIFORM,0,255);cv::GaussianBlur(texture,texture,{5,5},.8);
    std::vector<cv::Point2f> pixels;
    for(int y=0;y<240;++y)for(int x=0;x<320;++x)pixels.emplace_back(x,y);
    for(int k=0;k<3;++k) {
      auto ideal=idealPixels(cams[k],pixels);const auto& c=cams[k].ideal;
      mx[k].create(240,320,CV_32F);my[k].create(240,320,CV_32F);
      for(size_t j=0;j<ideal.size();++j) {
        const V ray=c.rot*c.ray(ideal[j].x,ideal[j].y);
        const V point=c.p+(2.-c.p.z())/ray.z()*ray;
        mx[k].ptr<float>()[j]=float(500+210*point.x());
        my[k].ptr<float>()[j]=float(400+210*point.y());
      }
    }
  }
  cv::Mat image(int c,double t)const {
    cv::Mat out,map=mx[c]+float(60*t),mapy=my[c]+float(18*t);
    cv::remap(texture,out,map,mapy,cv::INTER_LINEAR);return out;
  }
};
}
int main(){
 try {
  cv::setNumThreads(4);
  std::array<TrackingCamera,3> cams;
  for(int i=0;i<3;++i) {
    const auto raw=pinhole(320,240,{250.+4*i,248.+2*i,158.+i,120.-i},
       {-.15,.035,.001,-.001,0.},false,"fixture");
    Pose pose;pose.p=V(.075*i,.005*i,0);
    pose.rot=Eigen::AngleAxisd(.012*i,V::UnitY()).toRotationMatrix();
    cams[i]=nativeCamera(raw,pose);
  }
  // Verify exported ideal pixels independently against projectPoints.
  std::vector<cv::Point3f> rays{{-.8f,-.6f,2.f},{.9f,.65f,2.f},{.1f,.2f,1.f}};
  std::vector<cv::Point2f> raw,exact;
  cv::projectPoints(rays,cv::Vec3d(),cv::Vec3d(),K(cams[0].ideal),cams[0].distortion,raw);
  cv::projectPoints(rays,cv::Vec3d(),cv::Vec3d(),K(cams[0].ideal),cv::noArray(),exact);
  const auto corrected=idealPixels(cams[0],raw);
  for(size_t j=0;j<raw.size();++j)check(cv::norm(exact[j]-corrected[j])<1e-3,"native projection");
  Plane plane(cams);TrackingFrontend tracker,repeat;
  std::set<uint64_t> initial_left,initial_down,previous_right,all_left,all_down;
  size_t paired=0;double ms=0;int updates=0;
  for(int k=0;k<42;++k) {
    const double t=1.+k*.033;
    std::array<cv::Mat,3> im;
    if(k<24||k>=28)im[0]=k==30?cv::Mat::zeros(240,320,CV_8U):plane.image(0,t);
    im[1]=k==30?cv::Mat::zeros(240,320,CV_8U):plane.image(1,t);
    const auto start=std::chrono::steady_clock::now();
    const auto p=tracker.update(t,im,cams);
    ms+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();++updates;
    std::array<ImagePyramid,3> prep;
    for(int i=0;i<3;++i)if(!im[i].empty())prep[i]=buildImagePyramid(im[i]);
    const auto q=repeat.update(t,im,cams,&prep);
    check(p.size()==q.size(),"prepared count");
    for(size_t j=0;j<p.size();++j)check(p[j].id==q[j].id&&p[j].camera==q[j].camera&&
       cv::norm(p[j].pixel-q[j].pixel)<1e-5,"prepared equivalence");
    auto l=ids(p,0),r=ids(p,1);
    check(l.size()<=120&&r.size()<=120&&p.size()<=312,"bounded front");
    if(k==0){initial_left=l;check(l.size()>70,"initial coverage");}
    if(k==20)check(overlap(l,initial_left)>45,"persistent left ids");
    if(k==24)check(l.empty()&&overlap(r,previous_right)>40,"right-only continuation");
    if(k==30)check(l.empty()&&r.empty(),"no blank features");
    if(k==31)check(overlap(l,all_left)==0,"no ID reuse after blank");
    if(k!=30&&!im[0].empty()) {
      paired+=overlap(l,r);
      std::map<uint64_t,cv::Point2f> left;
      for(const auto& x:p)if(x.camera==0)left[x.id]=x.pixel;
      for(const auto& x:p)if(x.camera==1&&left.count(x.id)) {
        const auto& a=cams[0].ideal;const auto& b=cams[1].ideal;const auto uv=left[x.id];
        const V ray=a.rot*a.ray(uv.x,uv.y);const V pt=a.p+(2.-a.p.z())/ray.z()*ray;
        const V right=b.rot.transpose()*(pt-b.p);
        const cv::Point2f expected(float(b.fx*right.x()/right.z()+b.cx),float(b.fy*right.y()/right.z()+b.cy));
        check(cv::norm(expected-x.pixel)<1.5,"stereo metric correspondence");
      }
    }
    previous_right=r;all_left.insert(l.begin(),l.end());
    if(k%3==0) {
      std::array<cv::Mat,3> down;
      down[2]=(k==15)?cv::Mat::zeros(240,320,CV_8U):plane.image(2,t+.011);
      auto y=tracker.update(t+.011,down,cams),z=repeat.update(t+.011,down,cams);
      auto d=ids(y,2);
      check(ids(y,0).empty()&&ids(y,1).empty()&&d.size()<=72,"async mono only");
      check(d==ids(z,2),"repeat mono IDs");
      if(k==0)initial_down=d;
      if(k==12)check(overlap(d,initial_down)>20,"persistent mono");
      if(k==15)check(d.empty(),"blank mono");
      if(k==18)check(overlap(d,all_down)==0,"mono recovery new IDs");
      all_down.insert(d.begin(),d.end());
    }
  }
  std::array<cv::Mat,3> gap;gap[0]=plane.image(0,3.);
  check(overlap(ids(tracker.update(3.,gap,cams),0),all_left)==0,"gap retirement");
  check(paired>2000,"stereo matches exercised");
  std::cout<<"P27B PASS native geometry, async, blank/gap, right-only, deterministic prepared. paired="<<paired
    <<" mean_front_ms="<<ms/updates<<" (x86 synthetic tracking only)\n";
  return 0;
 }catch(const std::exception& e){std::cerr<<"P27B FAIL "<<e.what()<<"\n";return 1;}
}
