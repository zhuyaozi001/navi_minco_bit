/**
 * @file sampling.cpp
 * @brief 根据运动曲率选择观测时长，并按空间密度选择代表回波。
 */
#include "zlio/sampling.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "parallel.hpp"
#include "zlio/state.hpp"
#include "zlio/voxel.hpp"

namespace zlio {

/// 按当前观测信息度量下的二阶运动外推缺陷选择下一观测时长。
double observationInterval(const State& state, const Mat6& information, std::size_t matches,
                           const Vec6& curvature, const WindowConfig& config) {
    if (matches == 0)
        return config.maximum_interval;
    Mat6 transform = Mat6::Zero();
    const Mat3 rotation = state.pose.rotation.toRotationMatrix();
    transform.topLeftCorner<3, 3>() = rotation;
    transform.bottomRightCorner<3, 3>() = rotation;
    transform.topRightCorner<3, 3>() = skew(state.pose.position) * rotation;
    const Mat6 metric =
        transform.transpose() * information * transform / static_cast<double>(matches);
    const double coefficient = std::max(0., .25 * curvature.dot(metric * curvature));
    if (coefficient == 0.)
        return config.maximum_interval;
    const double budget = config.normalized_error * config.normalized_error;
    return std::clamp(std::pow(budget / coefficient, .25), config.minimum_interval,
                      config.maximum_interval);
}

// 每次选择中一个槽只对应一个完整体素键。先发布键与距离，随后只允许
// 更小的（距离，原输入下标）替换代表点。并发完成顺序不参与浮点归并。
struct AdaptiveSampler::Workspace {
    static constexpr auto empty = std::numeric_limits<std::size_t>::max();
    struct Row {
        VoxelKey key;
        double distance;
        std::size_t bucket;
    };
    std::vector<Row> rows;
    std::unique_ptr<std::atomic<std::size_t>[]> table;
    std::size_t capacity = 0;
    std::vector<std::size_t> fresh;

    void prepare(std::size_t n) {
        std::size_t needed = 16;
        while (needed / 2 < n) {
            if (needed > empty / 2)
                throw std::length_error("sampling index overflow");
            needed *= 2;
        }
        if (capacity < needed || capacity / 4 > std::max<std::size_t>(needed, 2048)) {
            table = std::make_unique<std::atomic<std::size_t>[]>(needed);
            capacity = needed;
            for (std::size_t i = 0; i < capacity; ++i)
                std::atomic_init(&table[i], empty);
            if (rows.capacity() > needed) {
                std::vector<Row>().swap(rows);
                std::vector<std::size_t>().swap(fresh);
            }
        }
        rows.resize(n);
    }

    void offer(const Vec3& p, double size, std::size_t i) {
        auto& row = rows[i];
        row.key = voxelKey(p, size);
        row.distance = (p - voxelCenter(row.key, size)).squaredNorm();
        auto bucket = VoxelHash{}(row.key) & (capacity - 1);
        for (;;) {
            auto other = table[bucket].load(std::memory_order_acquire);
            if (other != empty) {
                const auto& current = rows[other];
                if (!(row.key == current.key)) {
                    bucket = (bucket + 1) & (capacity - 1);
                    continue;
                }
                if (row.distance > current.distance ||
                    (row.distance == current.distance && i >= other))
                    break;
            }
            if (table[bucket].compare_exchange_weak(other, i, std::memory_order_acq_rel,
                                                    std::memory_order_acquire))
                break;
        }
        row.bucket = bucket;
    }

    template <class Index, class Emit>
    void select(const std::vector<SamplingPoint>& input, double size, std::size_t n,
                std::size_t workers, const Index& index, const Emit& emit) {
        if (!(size > 0) || !std::isfinite(size))
            throw std::invalid_argument("voxel size must be finite and positive");
        for (std::size_t i = 0; i < capacity; ++i)
            table[i].store(empty, std::memory_order_relaxed);
        parallel::ranges(n, n < 512 ? 1 : workers, [&](std::size_t a, std::size_t b) {
            for (auto j = a; j < b; ++j) {
                const auto i = index(j);
                offer(input[i].point, size, i);
            }
        });
        // 每个候选下标只出现一次，按递增下标收集，恢复原来的排序。
        for (std::size_t j = 0; j < n; ++j) {
            const auto i = index(j);
            if (table[rows[i].bucket].load(std::memory_order_relaxed) == i)
                emit(i);
        }
    }
};

AdaptiveSampler::AdaptiveSampler(SamplingConfig config, int worker_threads)
    : config_(config), workers_(parallel::workers(worker_threads)), size_(config.initial_size) {
}

/// 释放控制器历史与独占采样工作区。
AdaptiveSampler::~AdaptiveSampler() = default;
/// 转移控制器状态及独占工作区。
AdaptiveSampler::AdaptiveSampler(AdaptiveSampler&&) = default;
/// 接管另一采样器的状态与工作区，替换当前内容。
AdaptiveSampler& AdaptiveSampler::operator=(AdaptiveSampler&&) = default;
/// 由距离中位数和点数误差更新体素尺寸，interval 单位为秒。
void AdaptiveSampler::updateSize(std::vector<double> ranges, double interval) {
    auto middle = ranges.begin() + ranges.size() / 2;
    std::nth_element(ranges.begin(), middle, ranges.end());
    double median = *middle;
    if (ranges.size() % 2 == 0)
        median = .5 * (median + *std::max_element(ranges.begin(), middle));
    medians_.push_back(median);
    if (medians_.size() > config_.history_size)
        medians_.pop_front();
    const double scale = std::accumulate(medians_.begin(), medians_.end(), 0.) / medians_.size();
    const double distance_ratio = std::min(scale / config_.scale_threshold, 1.);
    const double density_ratio = 1 - std::pow(1 - distance_ratio, config_.exponent);
    const double target_points =
        config_.minimum_points + (config_.maximum_points - config_.minimum_points) * density_ratio;
    const double error = target_points - static_cast<double>(ranges.size());

    if (first_) {
        previous_error_ = error;
        first_ = false;
    }
    const double derivative = (error - previous_error_) / interval;
    const double proportional_ratio =
        std::min(std::abs(error) / (config_.proportional_scale * target_points), 1.);
    const double derivative_ratio =
        std::min(std::abs(derivative) * interval / (config_.derivative_scale * target_points), 1.);
    const double proportional_gain = config_.proportional_minimum +
                                     (config_.proportional_maximum - config_.proportional_minimum) *
                                         std::sqrt(distance_ratio * proportional_ratio);
    const double derivative_gain =
        config_.derivative_minimum + (config_.derivative_maximum - config_.derivative_minimum) *
                                         std::sqrt(distance_ratio * derivative_ratio);
    size_ = std::clamp(size_ - proportional_gain * error - derivative_gain * derivative,
                       config_.minimum_size, config_.maximum_size);
    previous_error_ = error;
}

/// 选择两个稳定索引流；零时间间隔不推进控制器，超大输入使用临时工作区。
SampledIndices AdaptiveSampler::sampleIndices(const std::vector<SamplingPoint>& input,
                                              double interval, Time after) {
    if (input.empty()) {
        workspace_.reset();
        return {};
    }
    if (!std::isfinite(interval) || interval < 0)
        throw std::invalid_argument("sampling interval duration must be finite and non-negative");
    // 常规窗口复用容量；超大输入不扩大常驻工作区，小输入会释放过大的旧容量。
    constexpr std::size_t kMaximumReusablePoints = 65536;
    std::unique_ptr<Workspace> transient;
    Workspace* workspace;
    if (input.size() > kMaximumReusablePoints) {
        transient = std::make_unique<Workspace>();
        workspace = transient.get();
    } else {
        if (!workspace_)
            workspace_ = std::make_unique<Workspace>();
        workspace = workspace_.get();
    }
    workspace->prepare(input.size());
    if (interval > 0) {
        // 控制器只读取代表点个数及距离中位数，不依赖哈希表的遍历顺序。
        std::vector<double> ranges;
        ranges.reserve(input.size());
        workspace->select(
            input, size_, input.size(), workers_, [](auto i) { return i; },
            [&](auto i) { ranges.push_back(input[i].point.norm()); });
        updateSize(std::move(ranges), interval);
    }
    auto& fresh = workspace->fresh;
    fresh.clear();
    fresh.reserve(input.size());
    for (std::size_t i = 0; i < input.size(); ++i)
        if (input[i].time > after)
            fresh.push_back(i);
    SampledIndices out;
    out.merge.reserve(fresh.size());
    workspace->select(
        input, size_ / 2, fresh.size(), workers_, [&](auto i) { return fresh[i]; },
        [&](auto i) { out.merge.push_back(i); });
    out.update.reserve(out.merge.size());
    workspace->select(
        input, size_, out.merge.size(), workers_, [&](auto i) { return out.merge[i]; },
        [&](auto i) { out.update.push_back(i); });
    return out;
}

}  // namespace zlio
