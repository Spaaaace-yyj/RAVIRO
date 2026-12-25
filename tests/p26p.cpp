#include "raviro.hpp"
#include "visual_budget.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace raviro;
namespace {
void check(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
using Clock=std::chrono::steady_clock;
using Pyramid=std::vector<cv::Mat>;
Pyramid pyramid(const cv::Mat &image){
  Pyramid p;cv::buildOpticalFlowPyramid(image,p,{19,19},3,true,
    cv::BORDER_REFLECT_101,cv::BORDER_CONSTANT,false);return p;
}
double quantile(std::vector<double> x,double q){
  std::sort(x.begin(),x.end());return x[size_t(q*(x.size()-1))];
}
struct Snapshot{std::vector<Track> live,finished;};
struct Profile{
  std::vector<Snapshot> frames;
  std::vector<double> total,temporal,detect,stereo;
  unsigned skipped=0;
};
Profile run(const std::vector<std::array<Pyramid,2>>& images,int native,bool prune){
  cv::setNumThreads(native);
  Profile r;
  Frontend f;
  for(size_t i=0;i<images.size();++i){
    std::vector<Track> finished;
    const auto start=Clock::now();
    f.track(i*.033,0,images[i][0],images[i][1],120,finished,
            nullptr,nullptr,nullptr,1,1.,prune);
    r.total.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
    r.temporal.push_back(f.timing.temporal_ms);
    r.detect.push_back(f.timing.detect_ms);
    r.stereo.push_back(f.timing.stereo_ms);
    r.skipped+=f.timing.reverse_skipped;
    r.frames.push_back({f.tracks,std::move(finished)});
  }
  return r;
}
void equivalent(const Profile&a,const Profile&b){
  check(a.frames.size()==b.frames.size(),"frame count");
  auto eq=[](const std::vector<Track>&x,const std::vector<Track>&y){
    check(x.size()==y.size(),"feature count mismatch");
    for(size_t i=0;i<x.size();++i){
      check(x[i].id==y[i].id && x[i].size()==y[i].size(),"track identity/length mismatch");
      for(size_t j=0;j<x[i].size();++j)
        check(x[i][j].t==y[i][j].t && x[i][j].camera==y[i][j].camera &&
              cv::norm(x[i][j].pixel-y[i][j].pixel)<1e-4,"pixel mismatch");
    }
  };
  for(size_t i=0;i<a.frames.size();++i){
    eq(a.frames[i].live,b.frames[i].live);eq(a.frames[i].finished,b.frames[i].finished);
  }
}
void bench(bool long_run){
  cv::setNumThreads(1);
  cv::Mat texture(480,640,CV_8U);cv::RNG rng(12539);
  rng.fill(texture,cv::RNG::UNIFORM,0,255);cv::GaussianBlur(texture,texture,{3,3},.6);
  std::vector<std::array<Pyramid,2>> images;
  const int N=long_run?90:36;
  for(int i=0;i<N;++i){
    cv::Mat l,r;
    cv::Mat affine=(cv::Mat_<double>(2,3)<<1,0,2.5*(i%30),0,1,.8*(i%30));
    cv::warpAffine(texture,l,affine,texture.size());
    affine.at<double>(0,2)-=8.+(i%5);
    cv::warpAffine(texture,r,affine,texture.size());
    if(i%12>7)cv::rectangle(r,cv::Rect(330,140,270,260),cv::Scalar(125),-1);
    if(i%15==8)cv::rectangle(l,cv::Rect(20,20,170,330),cv::Scalar(0),-1);
    images.push_back({pyramid(l),pyramid(r)});
  }
  const auto baseline=run(images,1,false), compact=run(images,1,true),
             native=run(images,3,true);
  equivalent(baseline,compact);equivalent(baseline,native);
  check(compact.skipped>0 && compact.skipped==native.skipped,"reverse skip count");
  auto report=[](const char* name,const Profile& p){
    std::cout<<name<<" median_ms="<<quantile(p.total,.5)
      <<" p95_ms="<<quantile(p.total,.95)<<" temporal_median="<<quantile(p.temporal,.5)
      <<" stereo_median="<<quantile(p.stereo,.5)<<" detect_median="<<quantile(p.detect,.5)
      <<" reverse_skipped="<<p.skipped<<"\n";
  };
  report("baseline 1 thread",baseline);report("compact 1 thread",compact);
  report("compact native 3 threads",native);
  std::cout<<"P26P pixel/track identity PASS, CV threads="<<cv::getNumThreads()<<"\n";
}
void budget(){
  using B=BalancedVisualBudget;
  constexpr int64_t ns=1000000, period=33333333, nominal=90*ns;
  // Actual ordered processing with a fixed service-cost model. Simulate
  // each asynchronous sensor slot, 15 ms reorder hold and 100 ms hard
  // visual deadline. Model only, not a measurement on A7Z.
  for(auto costs:{std::pair<double,double>{55.,20.},{35.,14.}}){
    B b;double wall=0.,max_mono_gap=0.;int front=0,down=0,stale=0;
    std::vector<std::pair<int64_t,bool>> frames;
    b.front_ms=costs.first;b.down_ms=costs.second;
    for(int k=0;k<900;k++){
      frames.emplace_back(k*period,true);frames.emplace_back(k*period+12*ns,false);
    }
    std::sort(frames.begin(),frames.end());
    for(auto [stamp,front_frame]:frames) {
      wall=std::max(wall,stamp/double(ns)+15.);
      if(wall-stamp/double(ns)>100.){stale++;continue;}
      if(front_frame?!b.frontDue(stamp):!b.downDue(stamp))continue;
      const double cost=front_frame?costs.first:costs.second;
      if(front_frame)front++;
      else{
        down++;if(b.last_down>=0)max_mono_gap=std::max(max_mono_gap,(stamp-b.last_down)/double(ns));
      }
      b.observe(stamp,front_frame,!front_frame,cost,nominal,true,true);
      wall+=cost;
    }
    std::cout<<"budget cost "<<costs.first<<"/"<<costs.second<<"ms: front="<<front/30.
      <<" Hz down="<<down/30.<<" Hz down_max_gap="<<max_mono_gap<<"ms stale="<<stale<<"\n";
    check(front>=285 && down>=215,"both streams retain useful rate under measured cost model");
    check(max_mono_gap<=200. && stale==0,"no down starvation or hard stale under cost model");
    if(costs.first<40.)check(front>=450,"faster frontend results in more front frames");
  }
  B b;
  b.observe(0,false,true,15.,nominal,true,false);
  check(b.downDue(90*ns),"down fallback without front");
  check(!b.downDue(50*ns),"down ignores too-early frame");
  b.reset();check(b.frontDue(0)&&b.downDue(0),"reset clears deadlines");
}
}
int main(int argc,char**argv){
  try{budget();bench(argc>1&&std::string(argv[1])=="--bench");}
  catch(const std::exception&e){std::cerr<<"P26P FAIL: "<<e.what()<<"\n";return 1;}
}
