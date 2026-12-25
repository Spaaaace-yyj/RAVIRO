#pragma once
#include <algorithm>
#include <exception>
#include <vector>
#include <opencv2/core.hpp>

namespace raviro {
// Each job must own its output; shared estimator state is read-only.
// OpenMP exceptions must be caught on the executing thread.
template <class F> void parallelFor(int count, int threads, F &&job) {
#ifdef _OPENMP
  if (count > 1 && threads > 1) {
    std::vector<std::exception_ptr> errors(count);
    const int team = std::min(count, threads);
#pragma omp parallel for num_threads(team) schedule(static)
    for (int i = 0; i < count; ++i) {
      try {
        job(i);
      } catch (...) {
        errors[i] = std::current_exception();
      }
    }
    for (const auto &error : errors)
      if (error) std::rethrow_exception(error);
    return;
  }
#endif
  for (int i = 0; i < count; ++i) job(i);
}
// Native image kernels (LK, GFTT, remap) share OpenCV's bounded team.
// Use the same backend for independent image jobs, rather than nesting
// an OpenMP team around an internally parallel OpenCV kernel.
template <class F> void imageParallelFor(int count, int threads, bool native, F &&job) {
  if (!native) {
    parallelFor(count,threads,job);
    return;
  }
  if (count <= 1 || threads <= 1) {
    for(int i=0;i<count;++i) job(i);
    return;
  }
  std::vector<std::exception_ptr> errors(count);
  cv::parallel_for_(cv::Range(0,count), [&](const cv::Range &range) {
    for(int i=range.start;i<range.end;++i) {
      try { job(i); } catch(...) { errors[i]=std::current_exception(); }
    }
  },std::min(count,threads));
  for(const auto &error:errors) if(error) std::rethrow_exception(error);
}
} // namespace raviro
