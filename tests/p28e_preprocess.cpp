// SPDX-License-Identifier: GPL-3.0-or-later
#include "track/TrackKLT.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/video.hpp>
#include <iostream>
#include <stdexcept>
using namespace ov_core;
int main(){
  CameraData msg;
  msg.timestamp=100.;msg.sensor_ids={0,1};
  for(int i=0;i<2;++i){
    cv::Mat src(480,640,CV_8UC1);
    cv::RNG rng(775+i);rng.fill(src,cv::RNG::UNIFORM,0,256);
    msg.images.push_back(src);
  }
  const std::vector<cv::Mat> originals={msg.images[0].clone(),msg.images[1].clone()};
  for(auto method:{TrackBase::NONE,TrackBase::HISTOGRAM,TrackBase::CLAHE}){
    TrackKLT::prepare_camera(msg,method);
    for(size_t i=0;i<msg.images.size();++i){
      if(cv::norm(originals[i],msg.images[i],cv::NORM_INF)!=0)throw std::runtime_error("raw image mutated");
      cv::Mat ref;
      if(method==TrackBase::HISTOGRAM)cv::equalizeHist(msg.images[i],ref);
      else if(method==TrackBase::CLAHE)cv::createCLAHE(10.,cv::Size(8,8))->apply(msg.images[i],ref);
      else ref=msg.images[i];
      std::vector<cv::Mat> pyr;
      cv::buildOpticalFlowPyramid(ref,pyr,cv::Size(15,15),5);
      if(cv::norm(ref,msg.raviro_prepared_images.at(i),cv::NORM_INF)!=0||
         pyr.size()!=msg.raviro_pyramids.at(i).size())throw std::runtime_error("preprocessed image/levels differ");
      for(size_t level=0;level<pyr.size();++level)
        if(cv::norm(pyr[level],msg.raviro_pyramids[i][level],cv::NORM_INF)!=0)
          throw std::runtime_error("image or gradient pyramid differs");
    }
  }
  std::cout<<"P28-E native KLT pyramid and derivative equivalence passed\n";
}
