#include "p27_frontend.hpp"
#include <opencv2/video/tracking.hpp>
#include <unordered_map>
#include <unordered_set>

namespace raviro::p27 {
namespace {
using Points=std::vector<cv::Point2f>;
constexpr float spacing=8.f;
constexpr double max_gap=.25;
cv::Matx33d K(const Camera& c) {
  return {c.fx,0,c.cx,0,c.fy,c.cy,0,0,1};
}
bool inside(const cv::Point2f& p,const cv::Mat& im) {
  return std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=5&&p.y>=5&&
    p.x<im.cols-5&&p.y<im.rows-5;
}
bool near(const cv::Point2f& a,const cv::Point2f& b,float radius) {
  const auto d=a-b;return d.dot(d)<radius*radius;
}
std::vector<uchar> flow(const ImagePyramid& a,const ImagePyramid& b,
                        const Points& p,Points& q,bool seeded=false) {
  std::vector<uchar> valid(p.size(),0);
  if(p.empty())return valid;
  std::vector<uchar> status,back_status;
  std::vector<float> errors,back_errors;
  const auto criteria=cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,30,.01);
  cv::calcOpticalFlowPyrLK(a,b,p,q,status,errors,{19,19},3,criteria,
                           seeded?cv::OPTFLOW_USE_INITIAL_FLOW:0);
  Points from,to;
  std::vector<size_t> indices;
  for(size_t i=0;i<p.size();++i)
    if(status[i]&&errors[i]<24&&inside(q[i],b[0])) {
      from.push_back(q[i]);to.push_back(p[i]);indices.push_back(i);
    }
  if(!from.empty()) {
    cv::calcOpticalFlowPyrLK(b,a,from,to,back_status,back_errors,{19,19},3,
                           criteria,seeded?cv::OPTFLOW_USE_INITIAL_FLOW:0);
    for(size_t j=0;j<indices.size();++j)
      valid[indices[j]]=back_status[j]&&back_errors[j]<24&&
        near(p[indices[j]],to[j],.8f);
  }
  return valid;
}
bool geometry(const Camera& a,const Camera& b,const cv::Point2f& u,
              const cv::Point2f& v) {
  // General calibrated epipolar/positive-depth check, not a horizontal
  // disparity test on native distorted pixels.
  const V r=a.ray(u.x,u.y).normalized();
  const V s=a.rot.transpose()*b.rot*b.ray(v.x,v.y).normalized();
  const V baseline=a.rot.transpose()*(b.p-a.p);
  const V n=baseline.cross(r);
  if(n.norm()<1e-9||std::abs(n.dot(s))/n.norm()*std::max(b.fx,b.fy)>1.3)return false;
  const double c=r.dot(s),det=1-c*c;
  if(det<1e-8)return false;
  const double depth_a=(r.dot(baseline)-c*s.dot(baseline))/det;
  const double depth_b=(c*r.dot(baseline)-s.dot(baseline))/det;
  // Require only resolvable disparity, not an invented measured depth.
  return depth_a>.10&&depth_b>.10&&
      std::sqrt(det)*std::min(a.fx,b.fx)>.65;
}
Points trackPixels(const std::vector<TrackingFrontend::Track>& tracks) {
  Points p;p.reserve(tracks.size());
  for(const auto& t:tracks)p.push_back(t.pixel);
  return p;
}
}
TrackingCamera nativeCamera(const PinholeCalibration& raw,const Pose& pose) {
  TrackingCamera c;
  c.ideal.rot=pose.rot;c.ideal.p=pose.p;
  c.ideal.fx=raw.K(0,0);c.ideal.fy=raw.K(1,1);
  c.ideal.cx=raw.K(0,2);c.ideal.cy=raw.K(1,2);
  c.distortion=raw.D;
  return c;
}
Points idealPixels(const TrackingCamera& c,const Points& raw) {
  if(raw.empty()||c.distortion.empty()||
      std::all_of(c.distortion.begin(),c.distortion.end(),[](double x){return x==0.;}))
    return raw;
  Points out;
  const auto matrix=K(c.ideal);
  cv::undistortPoints(raw,out,matrix,c.distortion,cv::noArray(),matrix,
    cv::TermCriteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,20,1e-9));
  return out;
}
void TrackingFrontend::temporal(int i,double t,const ImagePyramid& current) {
  auto& e=eyes_[i];
  if(e.t>=0&&t<=e.t)throw std::invalid_argument("P27-B nonmonotonic camera time");
  std::vector<Track> next;
  cv::Scalar mean,stddev;cv::meanStdDev(current[0],mean,stddev);
  if(stddev[0]>=2.&&e.t>=0&&t-e.t<=max_gap&&!e.pyramid.empty()&&
      e.pyramid[0].size()==current[0].size()) {
    Points p=trackPixels(e.tracks),q;
    const auto good=flow(e.pyramid,current,p,q);
    for(size_t j=0;j<p.size();++j)if(good[j]&&
        std::none_of(next.begin(),next.end(),[&](const auto& x){return near(x.pixel,q[j],4.f);}))
      next.push_back({e.tracks[j].id,q[j],e.tracks[j].age+1});
  }
  e.t=t;e.pyramid=current;e.tracks=std::move(next);
}
void TrackingFrontend::refill(int i) {
  auto& e=eyes_[i];const auto& im=e.pyramid[0];
  cv::Scalar mean,stddev;cv::meanStdDev(im,mean,stddev);
  if(stddev[0]<2.||im.cols<20||im.rows<20||int(e.tracks.size())>=capacity[i])return;
  // Detect globally once: using a per-cell relative corner threshold
  // promotes weak grout/noise in otherwise textureless cells. A common
  // quality floor retains genuinely textured patches even if clustered.
  const int distance=i==2?13:10;
  cv::Mat mask(im.size(),CV_8U,cv::Scalar(255));
  mask.rowRange(0,5).setTo(0);mask.rowRange(im.rows-5,im.rows).setTo(0);
  mask.colRange(0,5).setTo(0);mask.colRange(im.cols-5,im.cols).setTo(0);
  for(const auto& tr:e.tracks)cv::circle(mask,tr.pixel,distance,cv::Scalar(0),-1);
  Points corners;
  cv::goodFeaturesToTrack(im,corners,3*capacity[i],.008,distance,mask,3);
  constexpr int cols=4,rows=3;
  const int quota=(capacity[i]+cols*rows-1)/(cols*rows);
  std::array<int,cols*rows> occupied{};
  auto cell=[&](const cv::Point2f& p) {
    return std::clamp(int(p.y*rows/im.rows),0,rows-1)*cols+
           std::clamp(int(p.x*cols/im.cols),0,cols-1);
  };
  for(const auto& tr:e.tracks)++occupied[cell(tr.pixel)];
  std::vector<uchar> used(corners.size(),0);
  // First distribute globally strong corners over the image; then spend
  // unused capacity in textured regions. Never evict persistent tracks.
  for(int pass=0;pass<2;++pass)for(size_t j=0;j<corners.size();++j) {
    if(int(e.tracks.size())>=capacity[i])return;
    const auto p=corners[j];const int c=cell(p);
    if(used[j]||!inside(p,im)||(pass==0&&occupied[c]>=quota))continue;
    if(std::any_of(e.tracks.begin(),e.tracks.end(),[&](const auto& tr){return near(tr.pixel,p,float(distance));}))continue;
    e.tracks.push_back({next_++,p,1});++occupied[c];used[j]=1;
  }
}
void TrackingFrontend::associate(const std::array<TrackingCamera,3>& cameras) {
  auto& l=eyes_[0];auto& r=eyes_[1];
  if(l.tracks.empty()||l.pyramid.empty()||r.pyramid.empty()||
      l.pyramid[0].size()!=r.pyramid[0].size())return;
  cv::Scalar mean,stddev;cv::meanStdDev(r.pyramid[0],mean,stddev);
  if(stddev[0]<2.)return;
  const auto& a=cameras[0].ideal;const auto& b=cameras[1].ideal;
  const auto p=trackPixels(l.tracks);
  const auto u=idealPixels(cameras[0],p);
  std::unordered_map<uint64_t,Track> previous;
  for(const auto& tr:r.tracks)previous.emplace(tr.id,tr);
  // Existing right temporal tracks give a stereo seed. For new points,
  // project an approximate 2 m ray into right; LK estimates the actual match.
  // No assumed depth is written as a measurement.
  std::vector<cv::Point3f> seeds;
  for(const auto& px:u) {
    const V q=b.rot.transpose()*(a.rot*(2.*a.ray(px.x,px.y))+a.p-b.p);
    seeds.emplace_back(float(q.x()),float(q.y()),float(std::max(.01,q.z())));
  }
  Points q;
  cv::projectPoints(seeds,cv::Vec3d(),cv::Vec3d(),K(b),cameras[1].distortion,q);
  for(size_t j=0;j<p.size();++j) {
    auto it=previous.find(l.tracks[j].id);
    if(it!=previous.end())q[j]=it->second.pixel;
    if(!inside(q[j],r.pyramid[0]))q[j]=p[j];
  }
  const auto good=flow(l.pyramid,r.pyramid,p,q,true);
  const auto v=idealPixels(cameras[1],q);
  std::unordered_set<uint64_t> left_ids,linked;
  std::vector<Track> right;
  for(const auto& tr:l.tracks)left_ids.insert(tr.id);
  for(size_t j=0;j<p.size();++j) {
    const auto id=l.tracks[j].id;
    const auto old=previous.find(id);
    if(!good[j]||!geometry(a,b,u[j],v[j])||
      (old!=previous.end()&&!near(old->second.pixel,q[j],2.f))||
      std::any_of(right.begin(),right.end(),[&](const auto& tr){return near(tr.pixel,q[j],4.f);}))continue;
    right.push_back({id,q[j],old==previous.end()?1:old->second.age});
    linked.insert(id);
  }
  // Retain unmatched, temporally tracked right-only observations. If a
  // previous stereo link fails while both eyes are visible, split the track,
  // never attach different right points to a current left ID.
  for(auto tr:r.tracks) {
    if(int(right.size())>=capacity[1])break;
    if(linked.count(tr.id)||std::any_of(right.begin(),right.end(),
        [&](const auto& x){return near(x.pixel,tr.pixel,spacing);}))continue;
    if(left_ids.count(tr.id)){tr.id=next_++;tr.age=1;}
    right.push_back(tr);
  }
  r.tracks=std::move(right);
}
std::vector<Estimator::RawPixel> TrackingFrontend::update(double t,
    const std::array<cv::Mat,3>& images,const std::array<TrackingCamera,3>& cameras,
    const std::array<ImagePyramid,3>* prepared) {
  if(!std::isfinite(t))throw std::invalid_argument("P27-B invalid timestamp");
  for(int i=0;i<3;++i)if(!images[i].empty()) {
    if(images[i].type()!=CV_8UC1||cameras[i].ideal.fx<=0||cameras[i].ideal.fy<=0)
      throw std::invalid_argument("P27-B invalid camera image/model");
    const auto pyr=prepared&&!(*prepared)[i].empty()?(*prepared)[i]:buildImagePyramid(images[i]);
    temporal(i,t,pyr);
    if(i!=1)refill(i);
  }
  if(!images[0].empty()&&!images[1].empty())associate(cameras);
  if(!images[1].empty())refill(1);
  std::vector<Estimator::RawPixel> out;
  for(int i=0;i<3;++i)if(!images[i].empty()) {
    const auto points=idealPixels(cameras[i],trackPixels(eyes_[i].tracks));
    for(size_t j=0;j<points.size();++j) {
      if(!std::isfinite(points[j].x)||!std::isfinite(points[j].y))
        throw std::runtime_error("P27-B invalid undistorted pixel");
      out.push_back({eyes_[i].tracks[j].id,i,points[j]});
    }
  }
  return out;
}
}
