/**
 * @file parallel.hpp
 * @brief 按固定编号同步执行前端分区，保留各分区内的输入顺序。
 */
#pragma once

#include <array>
#include <cstddef>
#include <exception>
#include <stdexcept>

#include "execution.hpp"

namespace zlio::parallel {
constexpr std::size_t kMaximumWorkers = 16;

/// 每个里程计实例独立配置运行预算，不修改进程的 OpenMP 默认值。
inline std::size_t workers(int requested) {
    if (requested < 0 || requested > static_cast<int>(kMaximumWorkers))
        throw std::invalid_argument("worker count must be in [0, 16]");
    return requested == 0 ? 1 : static_cast<std::size_t>(requested);
}

template <class Task>
void lanes(std::size_t n, const Task& work) {
    if (n == 1) {
        work(0);
        return;
    }
    if (!n || n > kMaximumWorkers)
        throw std::invalid_argument("invalid parallel partition count");
    // 用分区编号而非线程编号分配工作，运行时缩减线程数时也会覆盖所有分区。
    std::array<std::exception_ptr, kMaximumWorkers> errors{};
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(n)
#endif
    for (int i = 0; i < static_cast<int>(n); ++i) {
        try {
            work(static_cast<std::size_t>(i));
        } catch (...) {
            errors[i] = std::current_exception();
        }
    }
    for (std::size_t i = 0; i < n; ++i)
        if (errors[i])
            std::rethrow_exception(errors[i]);
}

template <class Task>
void ranges(std::size_t count, std::size_t n, const Task& range) {
    lanes(n, [&](std::size_t i) {
        range(partitionBoundary(count, n, i), partitionBoundary(count, n, i + 1));
    });
}
}  // namespace zlio::parallel
