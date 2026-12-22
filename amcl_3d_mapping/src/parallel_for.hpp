// Internal helper: the one place that maps the thread_num parameters to OpenMP (as amcl_3d_core's).
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace amcl_3d
{
namespace mapping
{
namespace detail
{
/// Runs body(i), keeping the first exception thrown (an exception leaving an OpenMP loop
/// terminates the process); the indices after one are skipped.
class FirstException
{
public:
  template <typename Body>
  void run(const Body & body, int64_t i)
  {
    if (failed_.load(std::memory_order_relaxed)) {
      return;
    }
    try {
      body(i);
    } catch (...) {
#pragma omp critical(amcl_3d_mapping_first_exception)
      if (!error_) {
        error_ = std::current_exception();
      }
      failed_.store(true, std::memory_order_relaxed);
    }
  }
  void rethrow() const
  {
    if (error_) {
      std::rethrow_exception(error_);
    }
  }

private:
  std::atomic<bool> failed_{false};
  std::exception_ptr error_;
};

inline int ompThreadNum(size_t thread_num)
{
#ifdef _OPENMP
  return thread_num > 0 ? static_cast<int>(thread_num) : omp_get_max_threads();
#else
  static_cast<void>(thread_num);
  return 1;
#endif
}
}  // namespace detail

/// Calls body(i) for i in [0, count) on `thread_num` threads (0: all hardware threads); the first
/// exception a body throws is rethrown once the threads finish.
/// Static scheduling: each index is processed by one thread, so results written per index do not
/// depend on the thread count.
template <typename Body>
void parallelFor(int64_t count, size_t thread_num, const Body & body)
{
  detail::FirstException first;
  const int omp_thread_num = detail::ompThreadNum(thread_num);
  static_cast<void>(omp_thread_num);
#pragma omp parallel for schedule(static) num_threads(omp_thread_num)
  for (int64_t i = 0; i < count; ++i) {
    first.run(body, i);
  }
  first.rethrow();
}

/// parallelFor() with dynamic scheduling: the indices are handed out one by one in order, for
/// bodies of very different cost (e.g. ray casting the scans).
template <typename Body>
void parallelForDynamic(int64_t count, size_t thread_num, const Body & body)
{
  detail::FirstException first;
  const int omp_thread_num = detail::ompThreadNum(thread_num);
  static_cast<void>(omp_thread_num);
#pragma omp parallel for schedule(dynamic, 1) num_threads(omp_thread_num)
  for (int64_t i = 0; i < count; ++i) {
    first.run(body, i);
  }
  first.rethrow();
}

}  // namespace mapping
}  // namespace amcl_3d
