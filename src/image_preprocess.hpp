#pragma once
#include <opencv2/core.hpp>
#include <opencv2/video/tracking.hpp>
#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <utility>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <stdexcept>

namespace raviro {
using ImagePyramid = std::vector<cv::Mat>;
inline ImagePyramid buildImagePyramid(const cv::Mat &img) {
  ImagePyramid out;
  // Never borrow the raw ROS buffer. The pyramid owns its pixels/gradients.
  cv::buildOpticalFlowPyramid(img, out, {19,19}, 3, true,
      cv::BORDER_REFLECT_101, cv::BORDER_CONSTANT, false);
  return out;
}
struct PreparedImage {
  ImagePyramid pyramid;
  double ms=0.;
};
// Speculative, immutable image preparation. It knows nothing about time
// ordering, track IDs, health, IMU or estimator state. The raw-image ticket
// travels with its exact message; unused/evicted tickets never drop raw data.
class ImagePrepPool {
public:
  struct Ticket {
    std::mutex mutex;
    std::function<PreparedImage()> work;
    PreparedImage result;
    bool cancelled=false, ready=false;
  };
  using Ptr=std::shared_ptr<Ticket>;
  static constexpr size_t per_camera=3;
  std::atomic<uint64_t> submitted{0}, evicted{0}, completed{0}, failed{0};
  ImagePrepPool()=default;
  ImagePrepPool(const ImagePrepPool&)=delete;
  ImagePrepPool& operator=(const ImagePrepPool&)=delete;
  ~ImagePrepPool(){stop();}
  void start(int n, std::function<void()> on_thread={}) {
    if(n<1||n>3||!threads.empty()) throw std::invalid_argument("image prep threads 1..3");
    try {
      for(int i=0;i<n;++i)
        threads.emplace_back([this,on_thread]{
          if(on_thread) on_thread();
          run();
        });
    } catch(...) {stop();throw;}
  }
  Ptr submit(int camera,std::function<PreparedImage()> work) {
    if(camera<0||camera>=3) return {};
    auto t=std::make_shared<Ticket>();
    t->work=std::move(work);
    {
      std::lock_guard<std::mutex> lock(mutex);
      if(stopping||threads.empty())return {};
      auto &list=recent[camera];
      // Bounded result memory even if the estimator is blocked. Clearing
      // a ticket never mutates or discards its associated raw image.
      while(list.size()>=per_camera) {
        if(auto old=list.front().lock()) {cancel(old);++evicted;}
        list.pop_front();
      }
      list.emplace_back(t);
      // Remove dead or cancelled tasks before limiting pending work. Active
      // jobs are bounded by worker count, queued jobs by 3*per_camera.
      pending.erase(std::remove_if(pending.begin(),pending.end(),
          [](const auto &w){
            auto p=w.lock();
            if(!p)return true;
            std::lock_guard<std::mutex> g(p->mutex);
            return p->cancelled||!p->work;
          }),pending.end());
      if(pending.size()>=3*per_camera) {
        if(auto old=pending.front().lock()){cancel(old);++evicted;}
        pending.pop_front();
      }
      pending.emplace_back(t);
      ++submitted;
    }
    cv.notify_one();
    return t;
  }
  // Never wait for speculative work on the ordered estimator thread.
  // If unavailable, immediately use the old synchronous path.
  static PreparedImage take(const Ptr &p) {
    if(!p)return {};
    std::lock_guard<std::mutex> g(p->mutex);
    PreparedImage result;
    if(p->ready&&!p->cancelled) result=std::move(p->result);
    p->cancelled=true;p->work={};p->result={};p->ready=false;
    return result;
  }
  static void cancel(const Ptr&p) {
    if(!p)return;
    std::lock_guard<std::mutex> g(p->mutex);
    p->cancelled=true;p->work={};p->result={};p->ready=false;
  }
  void clear() {
    std::lock_guard<std::mutex> lock(mutex);
    clearLocked();
  }
  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stopping=true;clearLocked();
    }
    cv.notify_all();
    for(auto &t:threads) if(t.joinable())t.join();
    threads.clear();
  }
private:
  std::mutex mutex;
  std::condition_variable cv;
  bool stopping=false;
  std::vector<std::thread> threads;
  std::deque<std::weak_ptr<Ticket>> pending;
  std::array<std::deque<std::weak_ptr<Ticket>>,3> recent;
  void clearLocked() {
    for(auto &list:recent) {
      for(auto &w:list) if(auto p=w.lock()) cancel(p);
      list.clear();
    }
    pending.clear();
  }
  void run() {
    for(;;) {
      Ptr p;
      {
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait(lock,[&]{return stopping||!pending.empty();});
        if(stopping)return;
        p=pending.front().lock();pending.pop_front();
      }
      if(!p)continue;
      std::function<PreparedImage()> work;
      {
        std::lock_guard<std::mutex> g(p->mutex);
        if(p->cancelled||!p->work)continue;
        work=std::move(p->work);
      }
      try {
        auto start=std::chrono::steady_clock::now();
        auto result=work();
        result.ms=std::chrono::duration<double,std::milli>(
            std::chrono::steady_clock::now()-start).count();
        std::lock_guard<std::mutex> g(p->mutex);
        if(!p->cancelled&&!result.pyramid.empty()) {
          p->result=std::move(result);p->ready=true;++completed;
        }
      } catch(...) {
        // Failure in optional prep cannot invalidate the estimate; raw
        // synchronous fallback retains original validation/exception policy.
        ++failed;cancel(p);
      }
    }
  }
};
} // namespace raviro
