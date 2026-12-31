#pragma once

#include <algorithm>
#include <cstddef>
#include <exception>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace rog_map::detail {

// Work on disjoint ranges, then join before the next map operation. Do not
// change the OpenMP thread budget of the ROS executor or its other components.
template<class Function>
void parallelRanges(int count, int workers, const Function & run)
{
  if (count <= 0) {
    return;
  }
#ifdef _OPENMP
  const int jobs = std::min({workers, count, omp_get_num_procs(), omp_get_thread_limit()});
  if (jobs > 1 && !omp_in_parallel()) {
    std::vector<std::exception_ptr> errors(static_cast<std::size_t>(jobs));
#pragma omp parallel for schedule(static) num_threads(jobs)
    for (int i = 0; i < jobs; ++i) {
      // Partition by iteration, not thread ID. OpenMP may grant fewer workers.
      const int begin = static_cast<int>(static_cast<long long>(count) * i / jobs);
      const int end = static_cast<int>(static_cast<long long>(count) * (i + 1) / jobs);
      try {
        run(begin, end);
      } catch (...) {
        errors[i] = std::current_exception();
      }
    }
    for (const auto & error : errors) {
      if (error) {
        std::rethrow_exception(error);
      }
    }
    return;
  }
#else
  (void)workers;
#endif
  run(0, count);
}

}  // namespace rog_map::detail
