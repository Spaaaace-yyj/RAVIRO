#pragma once
#include "raviro.hpp"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
namespace raviro::p27 {
// Explicit offline recording only. Compact line protocol; every frame is
// bounded, no unbounded queue. I/O stays on the replay worker and must not be
// used for flight or performance benchmarking. No user data uploaded.
class Capture {
  std::ofstream file_;
  uint64_t bytes_=0,frames_=0;
  bool initialized_=false,failed_=false;
  static constexpr uint64_t limit=256ull*1024*1024;
  bool write(const std::string& s) {
    if(!active())return false;
    if(bytes_+s.size()>limit){abort("size_limit");return false;}
    file_<<s;bytes_+=s.size();
    if(!file_){failed_=true;file_.close();return false;}return true;
  }
  static std::ostringstream line() {std::ostringstream s;s<<std::setprecision(17);return s;}
  static void vec(std::ostream& o,const V& v){o<<' '<<v.x()<<' '<<v.y()<<' '<<v.z();}
  static void rot(std::ostream& o,const R& r){for(int i=0;i<3;++i)for(int j=0;j<3;++j)o<<' '<<r(i,j);}
public:
  bool active() const {return file_.is_open()&&!failed_;}
  void open(const std::string& path,const Config& cfg) {
    if(std::ifstream(path).good())throw std::runtime_error("P27 capture path already exists");
    file_.open(path,std::ios::out|std::ios::trunc);
    if(!file_)throw std::runtime_error("cannot open P27 capture");
    auto s=line();s<<"RAVIRO_P27 1 "<<cfg.gyro_sigma<<' '<<cfg.accel_sigma<<' '
      <<cfg.gyro_limit<<' '<<cfg.accel_limit<<' '<<cfg.pixel_sigma<<' '<<cfg.pixelSigma(2)<<'\n';
    if(!write(s.str()))throw std::runtime_error("cannot write P27 capture");
  }
  void abort(const char* reason) {
    if(active()){file_<<"X "<<reason<<'\n';file_.close();}failed_=true;
  }
  bool imu(double t,const V& g,const V& a,const Estimator& filter) {
    if(!active())return false;
    if(!filter.ready)return true;
    auto s=line();
    if(!initialized_) {
      // The only seed from RAVIRO: the stationary initialization before any
      // image can be fused. Startup IMU is not replayed as another factor.
      const auto& x=filter.output.x;
      s<<"I "<<t;rot(s,x.rot);vec(s,x.p);vec(s,x.v);vec(s,x.bg);vec(s,x.ba);vec(s,g);vec(s,a);s<<'\n';
      initialized_=true;
    } else {s<<"U "<<t;vec(s,g);vec(s,a);s<<'\n';}
    return write(s.str());
  }
  bool initialized() const {return initialized_;}
  bool frame(double t,unsigned mask,const std::array<Camera,3>& cameras,
             const std::vector<Estimator::RawPixel>& pixels) {
    if(!active())return false;
    if(!initialized_)return true;
    if(pixels.size()>512){abort("pixel_limit");return false;}
    auto s=line();
    for(int c=0;c<3;++c) if(mask&(1u<<c)) {
      const Camera& k=cameras[c];
      if(k.fx>0&&k.fy>0){s<<"C "<<c<<' '<<k.fx<<' '<<k.fy<<' '<<k.cx<<' '<<k.cy;rot(s,k.rot);vec(s,k.p);s<<'\n';}
    }
    s<<"F "<<t<<' '<<mask<<' '<<pixels.size();
    for(const auto& p:pixels)s<<' '<<p.id<<' '<<p.camera<<' '<<p.pixel.x<<' '<<p.pixel.y;
    s<<'\n';++frames_;return write(s.str());
  }
  bool frame(double t,unsigned mask,const Estimator& filter) {
    return frame(t,mask,{filter.cam[0],filter.cam[1],filter.cam[2]},filter.p27_pixels);
  }
  void finish() {
    if(active()){file_<<"E "<<frames_<<'\n';file_.close();}
  }
  ~Capture(){finish();}
};
}
