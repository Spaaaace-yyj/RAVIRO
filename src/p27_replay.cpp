#include "p27.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
using namespace raviro;
using namespace raviro::p27;
namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
void vec(std::istream& s,V& v){s>>v.x()>>v.y()>>v.z();}
void rotation(std::istream& s,R& r){for(int i=0;i<3;++i)for(int j=0;j<3;++j)s>>r(i,j);}
void end(std::istream& s){check(bool(s),"malformed record");std::string extra;check(!(s>>extra),"extra field");}
void calibration(std::istream& s,std::array<Camera,3>& cameras,std::array<bool,3>& seen){
  int i=-1;Camera c;s>>i>>c.fx>>c.fy>>c.cx>>c.cy;rotation(s,c.rot);vec(s,c.p);end(s);
  check(i>=0&&i<3&&c.fx>0&&c.fy>0&&std::isfinite(c.fx+c.fy+c.cx+c.cy)&&c.p.allFinite()&&
    c.rot.allFinite()&&(c.rot.transpose()*c.rot-R::Identity()).norm()<1e-6&&
    std::abs(c.rot.determinant()-1)<1e-6,"invalid calibration");
  if(seen[i]){const auto& a=cameras[i];check((a.rot-c.rot).norm()<1e-8&&(a.p-c.p).norm()<1e-8&&
    std::abs(a.fx-c.fx)+std::abs(a.fy-c.fy)+std::abs(a.cx-c.cx)+std::abs(a.cy-c.cy)<1e-7,"calibration changed");}
  cameras[i]=c;seen[i]=true;
}
Noise header(std::istream& s){
  std::string magic;int version=0;double g=0,a=0;Noise n;s>>magic>>version>>g>>a>>n.gyro_limit>>n.accel_limit>>n.pixel_sigma>>n.mono_sigma;
  end(s);check(magic=="RAVIRO_P27"&&version==1&&g>0&&a>0,"wrong capture format/noise");
  // Match P26 per-sample noise at the nominal 200 Hz input rate; this is
  // explicitly a candidate noise model, not an Allan-variance calibration.
  n.gyro_density=g*std::sqrt(.005);n.accel_density=a*std::sqrt(.005);return n;
}
}
int main(int argc,char** argv) {
  const bool stereo_only=argc>=4&&std::string(argv[argc-1])=="--stereo-only";
  const int args=argc-int(stereo_only);
  if(args!=3&&args!=5) {
    std::cerr<<"usage: raviro_p27_replay capture.txt result.csv [window front_period_s] [--stereo-only]\n";return 2;
  }
  try {
    const std::string partial=std::string(argv[2])+".partial";
    check(!std::filesystem::exists(argv[2])&&!std::filesystem::exists(partial),"output exists; choose a new filename");
    check(std::filesystem::file_size(argv[1])<=256ull*1024*1024+1024,"capture too large");
    Options opt;double front_period=.05;
    if(args==5){opt.window=std::stoi(argv[3]);front_period=std::stod(argv[4]);}
    check(front_period>=.025&&front_period<=.15,"front period outside .025.. .15 s");
    std::ifstream in(argv[1]);check(bool(in),"capture not found");
    std::array<Camera,3> cams;std::array<bool,3> seen{};
    std::string line;check(bool(std::getline(in,line)),"empty capture");std::istringstream h(line);
    const Noise noise=header(h);
    uint64_t count=0;bool ended=false;
    while(std::getline(in,line)) {
      check(!ended&&line.size()<65536,"invalid capture length/footer");
      std::istringstream s(line);char kind;s>>kind;check(bool(s),"empty record");
      if(kind=='C')calibration(s,cams,seen);
      else if(kind=='F')++count;
      else if(kind=='E'){uint64_t total=0;s>>total;end(s);check(total==count&&total>0,"frame count mismatch");ended=true;}
      else if(kind=='X')throw std::runtime_error("capture aborted (reset/limit)");
      else check(kind=='I'||kind=='U',"unknown record");
    }
    check(ended&&count>0,"missing clean capture footer; Ctrl-C node cleanly");
    in.clear();in.seekg(0);std::getline(in,line);
    Window w(noise,opt,cams);IntervalBuffer buffer(noise);
    std::ofstream out(partial);check(bool(out),"cannot open result");
    out<<std::setprecision(17)<<"t,px,py,pz,qx,qy,qz,qw,vx,vy,vz,bgx,bgy,bgz,bax,bay,baz,tracks,mono_tracks,stereo_tracks,current_tracks,steps,consumed,repropagated,solve_ms,cost_before,cost_after,mode\n";
    bool initialized=false;double last_frame=-1,last_front=-1,last_mono=-1,last_selected=-1,last_visual=-1,last_event=-1;
    uint64_t solved=0,front=0,mono=0,weak=0,selected_front=0,selected_mono=0;
    while(std::getline(in,line)) {
      std::istringstream s(line);char kind;s>>kind;
      if(kind=='C'||kind=='E')continue;
      double t;s>>t;check(bool(s)&&std::isfinite(t)&&t>=last_event,"nonmonotonic event");
      last_event=t;
      if(kind=='I') {
        check(!initialized,"second initialization");State x;V g,a;
        rotation(s,x.rot);vec(s,x.p);vec(s,x.v);vec(s,x.bg);vec(s,x.ba);vec(s,g);vec(s,a);end(s);
        check(w.initialize(t,x)&&buffer.start(t,g,a),"invalid initialization");
        initialized=true;last_selected=last_visual=t;continue;
      }
      check(initialized,"record before initialization");
      if(kind=='U') {
        V g,a;vec(s,g);vec(s,a);end(s);
        if(!buffer.push(t,g,a))throw std::runtime_error("IMU gap, clip or invalid sample at "+std::to_string(t));
        continue;
      }
      check(kind=='F'&&t>last_frame,"duplicate/out-of-order frame");last_frame=t;
      unsigned mask=0;int size=-1;s>>mask>>size;check(bool(s)&&mask>0&&mask<8&&size>=0&&size<=512,"invalid frame");
      std::vector<Pixel> pixels;std::set<std::pair<uint64_t,int>> ids;
      bool use_front=(mask&3)&&(last_front<0||t-last_front>=front_period-1e-6);
      bool use_mono=(mask&4)&&(last_mono<0||t-last_mono>=.075-1e-6);
      for(int i=0;i<size;++i) {
        Pixel p{};s>>p.id>>p.camera>>p.u>>p.v;
        check(bool(s)&&p.camera>=0&&p.camera<3&&seen[p.camera]&&(mask&(1u<<p.camera))&&p.id&&
          std::isfinite(p.u)&&std::isfinite(p.v)&&ids.insert({p.id,p.camera}).second,"invalid pixel");
        if(p.camera==2?(use_mono&&!stereo_only):use_front)pixels.push_back(p);
      }
      end(s);
      if((!use_front&&!use_mono)||t-last_selected<.008)continue;
      if(use_front){last_front=t;++selected_front;}
      if(use_mono){last_mono=t;++selected_mono;}
      std::vector<Step> steps;
      if(!buffer.take(t,steps))throw std::runtime_error("IMU coverage missing at "+std::to_string(t));
      Report r;
      if(!w.add(t,steps,pixels,r))throw std::runtime_error("window invalid at "+std::to_string(t));
      last_selected=t;const auto& x=w.frames().back().x;Eigen::Quaterniond q(x.rot);
      if(r.current_tracks>=6)last_visual=t;
      const char* mode=t-last_visual>.3?"WEAK":"EXPERIMENTAL";
      weak+=t-last_visual>.3;front+=r.tracks-r.mono_tracks;mono+=r.mono_tracks;
      out<<t<<','<<x.p.x()<<','<<x.p.y()<<','<<x.p.z()<<','<<q.x()<<','<<q.y()<<','<<q.z()<<','<<q.w()<<','
         <<x.v.x()<<','<<x.v.y()<<','<<x.v.z()<<','<<x.bg.x()<<','<<x.bg.y()<<','<<x.bg.z()<<','
         <<x.ba.x()<<','<<x.ba.y()<<','<<x.ba.z()<<','<<r.tracks<<','<<r.mono_tracks<<','<<r.stereo_tracks<<','
         <<r.current_tracks<<','<<r.steps<<','<<r.consumed<<','<<r.repropagated<<','<<r.solve_ms<<','<<r.cost_before<<','<<r.cost_after<<','<<mode<<'\n';
      check(bool(out),"write failure");++solved;
    }
    check(initialized&&solved>0,"no solved frames");out.close();
    check(bool(out),"output close failed");
    std::filesystem::rename(partial,argv[2]);
    std::cout<<"P27-A OFFLINE ONLY: stereo_only="<<stereo_only<<" solved="<<solved<<" front_frames="<<selected_front
             <<" mono_frames="<<selected_mono<<" front_track_instances="<<front
             <<" mono_track_instances="<<mono<<" weak_frames="<<weak<<"\n";
    return 0;
  } catch(const std::exception& e) {
    std::cerr<<"P27-A FAILED (partial CSV is NOT a successful result): "<<e.what()<<'\n';return 1;
  }
}
