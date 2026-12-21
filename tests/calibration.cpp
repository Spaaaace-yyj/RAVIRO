#include "pinhole.hpp"
#include <iostream>
using namespace raviro;
static void check(bool ok,const char *msg) {
  if(!ok) throw std::runtime_error(msg);
}
static cv::Point2d project(const Camera &c,const V &x) {
  V q=c.rot.transpose()*(x-c.p);
  return {c.fx*q.x()/q.z()+c.cx,c.fy*q.y()/q.z()+c.cy};
}
int main() {
  // Regression using the supplied real D435 calibration (infra2 -> infra1).
  auto l=poseFromMatrix({0.014951396012,0.018262040657,0.999721438016,0.034886592472,
    -0.999884531189,-0.002443401972,0.014998469102,0.030151272510,
    0.002716623985,-0.999830249421,0.018223399690,0.025814356174,0.,0.,0.,1.},"left");
  auto r=poseFromMatrix({0.023055565700,0.018035276023,0.999571493045,0.036012206507,
    -0.999729514464,-0.002640337838,0.023106850171,-0.021186434240,
    0.003055944855,-0.999833864917,0.017969523259,0.025930811197,0.,0.,0.,1.},"right");
  auto kl=pinhole(640,480,{387.4960362105095,385.2324055812512,317.00416301685044,235.6869547919801},
    {0.0022644594892470902,-0.00022404584408437317,-0.0007393497537651941,-0.0004762722386786741},false,"left");
  auto kr=pinhole(640,480,{385.84369939532115,383.62156638657694,314.1686121552123,236.47845813877802},
    {0.01626761210222365,-0.019130277956705213,-0.00042924275671733054,-0.0005381481767409163},false,"right");
  auto rect=stereoCalibration(kl,kr,l,r);
  const auto &a=rect[0].cam,&b=rect[1].cam;
  double baseline=(r.p-l.p).norm();
  check(std::abs(baseline-.051350177244856)<1e-8,"baseline measured in metres");
  check((a.rot-b.rot).norm()<1e-8,"rectified orientations coincide");
  V x=a.p+a.rot*V(.14,.2,2.);
  auto u=project(a,x),v=project(b,x);
  check(std::abs(u.y-v.y)<1e-6,"epipolar y after rectification");
  check(std::abs(a.fx*baseline/(u.x-v.x)-2.)<1e-6,"positive metric disparity");
  auto verify_remap=[&](const Pose &pose,const PinholeCalibration &raw,
                        const ImageCalibration &dst,const V &point) {
    V raw_point=pose.rot.transpose()*(point-pose.p);
    std::vector<cv::Point3d> X{{raw_point.x(),raw_point.y(),raw_point.z()}};
    std::vector<cv::Point2d> input,output;
    cv::projectPoints(X,cv::Vec3d{},cv::Vec3d{},raw.K,raw.D,input);
    cv::Matx33d K(dst.cam.fx,0,dst.cam.cx,0,dst.cam.fy,dst.cam.cy,0,0,1);
    cv::undistortPoints(input,output,raw.K,raw.D,
        cvRotation(dst.cam.rot.transpose()*pose.rot),K);
    check(cv::norm(output[0]-project(dst.cam,point))<1e-5,"pixel/extrinsic consistency");
  };
  verify_remap(l,kl,rect[0],x);
  verify_remap(r,kr,rect[1],x);
  cv::Mat blank(480,640,CV_8UC1,cv::Scalar(255)), result=rect[0].rectify(blank);
  check(cv::countNonZero(result!=255)==0,"blank image remains blank");
  cv::Mat texture(480,640,CV_8UC1); cv::randu(texture,0,255);
  result=rect[0].rectify(texture);
  check(result.size()==texture.size() && cv::norm(result,texture)>0,"rectification map applied");
  auto mono=poseFromMatrix({-.70975591,.70419465,-.01887979,-.01013916,
    .70400882,.71000483,.01627014,-.00707389,.02486209,-.00174371,-.99968937,-.02125557,
    0.,0.,0.,1.},"mono");
  auto km=pinhole(640,480,{705.285021941711,700.5256276975501,319.1945355868069,234.5198267401506},
    {.12449881368444206,-.1572459420683636,-.0009874003610391587,.00015582338973292668},false,"mono");
  auto mc=singleCalibration(km,mono);
  check((mc.cam.rot-mono.rot).norm()<1e-10 && !mc.map1.empty(),"mono undistortion preserves axes");
  verify_remap(mono,km,mc,mono.p+mono.rot*V(.2,.1,1.));
  auto tof=singleCalibration(pinhole(8,8,{5.,5.,3.5,3.5},{0.,0.,0.,0.},true,"tof"),mono,true);
  check(tof.map1.empty(),"ToF ranges never interpolated");
  bool rejected=false;
  try { stereoCalibration(kr,kl,r,l); } catch(const std::invalid_argument &) {rejected=true;}
  check(rejected,"swapped stereo rejected");
  std::cout<<"Real calibration: baseline="<<baseline<<" m rectified fx="<<a.fx
           <<" fy="<<a.fy<<" cx="<<a.cx<<" cy="<<a.cy<<" epipolar and mono checks passed\n";
}
