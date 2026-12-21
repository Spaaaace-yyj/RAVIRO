#pragma once
#include <algorithm>
#include <exception>
#include <vector>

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
} // namespace raviro
