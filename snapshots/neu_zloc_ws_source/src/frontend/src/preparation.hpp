/**
 * @file preparation.hpp
 * @brief 根据逐点轨迹准备观测与采样反馈几何。
 */
#pragma once
#include <algorithm>
#include <cassert>
#include <stdexcept>

#include "covariance.hpp"
#include "parallel.hpp"
#include "zlio/input.hpp"
#include "zlio/sampling.hpp"
#include "zlio/trajectory.hpp"
#include "zlio/voxel.hpp"
namespace zlio {
/// 保存采样反馈使用的历史回波坐标。
class GeometryCache {
    struct Entry {
        Vec3 point;
        std::uint64_t id = 0;
        bool valid = false;
    };
    struct Pending {
        Vec3 point;
        std::uint64_t id;
    };
    std::vector<Entry> entries_;
    std::vector<Pending> pending_;
    Time consumed_ = 0;
    static constexpr std::size_t kSlots = 32768, kMaximumPending = 65536;

    /// 保存指定回波的世界坐标。
    void store(std::uint64_t id, const Vec3& point) {
        if (entries_.empty())
            entries_.resize(kSlots);
        entries_[id % kSlots] = {point, id, true};
    }

public:
    /// 开始准备新的观测时间片。
    void begin(Time consumed) {
        consumed_ = consumed;
        pending_.clear();
    }
    /// 查找已消费回波的世界坐标。
    const Vec3* find(std::uint64_t id, Time time) const {
        if (time >= consumed_ || entries_.empty())
            return nullptr;
        const auto& entry = entries_[id % kSlots];
        return entry.valid && entry.id == id ? &entry.point : nullptr;
    }
    /// 仅缓存严格早于已消费时刻的历史回波。
    void rememberHistory(std::uint64_t id, Time time, const Vec3& world) {
        if (time < consumed_)
            store(id, world);
    }
    /// 按时间顺序预留前缀，各分区只填写各自对应的点。
    void reserveFresh(std::size_t count) { pending_.resize(std::min(count, kMaximumPending)); }
    void fresh(std::size_t index, std::uint64_t id, const Vec3& point) {
        if (index < pending_.size())
            pending_[index] = {point, id};
    }
    /// 按已提交位姿校正暂存坐标。
    void commit(const Pose* correction) {
        for (const auto& point : pending_)
            store(point.id, correction ? correction->apply(point.point) : point.point);
        pending_.clear();
    }
};

/// 组织轨迹投影、采样选择与点观测构造。
class Preparation {
public:
    /// 物化后的观测由前端独占；采样器只返回索引，不复制完整观测。
    struct SampledCloud {
        std::vector<Observation> update, merge;
        std::vector<Vec3> output;
    };
    /// 保存一次观测准备所需的时间边界。
    struct Timing {
        Time initialized, consumed;
    };

private:
    /// 保存原始回波在世界系的位置与获取时刻旋转。
    struct WorldPoint {
        Vec3 point;
        Eigen::Quaterniond rotation;
    };
    /// 保存递增时间查询的轨迹游标。
    struct Projection {
        const State& reference;
        Trajectory::Iterator segment, end;
    };
    /// 保存参考雷达系的窗口几何和原始回波视图。
    struct Geometry {
        WindowPointRange points;
        std::size_t first;
        std::size_t first_new;
        Eigen::Quaterniond reference_inverse;
        std::vector<SamplingPoint> sampled;
        std::vector<Eigen::Quaterniond> rotations;
    };

public:
    /// 配置观测外参和测量噪声。
    explicit Preparation(const Config& config)
        : extrinsic_(config.body_from_lidar),
          noise_(config.map.range_sigma, config.map.angle_sigma_degrees),
          workers_(parallel::workers(config.worker_threads)) {}

private:
    /// 获取回波的世界几何，并复用已提交时段的缓存。
    WorldPoint project(const Point& point, Projection& context) const {
        Pose pose;
        if (point.time == context.reference.time)
            pose = context.reference.pose;
        else {
            while (context.segment != context.end && context.segment->end().time < point.time)
                ++context.segment;
            if (context.segment == context.end)
                throw std::out_of_range("inertial trajectory does not cover the return timestamp");
            pose = context.segment->at(point.time);
        }
        return {pose.apply(extrinsic_.apply(point.position)), pose.rotation};
    }

    /// 将窗口回波投影到当前参考雷达坐标系。
    Geometry geometry(WindowPointRange points, const State& reference, const Trajectory& trajectory,
                      const Timing& timing) {
        assert(std::is_sorted(points.begin(), points.end(),
                              [](const WindowPoint& a, const WindowPoint& b) {
                                  return a.point.time < b.point.time;
                              }));
        const auto first = std::lower_bound(
            points.begin(), points.end(), timing.initialized,
            [](const WindowPoint& point, Time time) { return point.point.time < time; });
        Geometry result{
            points,
            static_cast<std::size_t>(first - points.begin()),
            static_cast<std::size_t>(std::upper_bound(first, points.end(), timing.consumed,
                                                      [](Time time, const WindowPoint& point) {
                                                          return time < point.point.time;
                                                      }) -
                                     first),
            reference.pose.rotation.conjugate(),
            {},
            {}};
        const auto count = points.size() - result.first;
        const auto fresh = count - result.first_new;
        result.sampled.swap(samples_);
        result.rotations.swap(rotations_);
        result.sampled.resize(count);
        result.rotations.resize(fresh);
        auto sample = [&](std::size_t i, const Vec3& world, Time stamp) {
            const Vec3 body = reference.pose.inverseApply(world);
            result.sampled[i] = {extrinsic_.inverseApply(body), stamp};
        };
        // 历史回波在环形缓存内可能发生冲突，保留原读写顺序。
        Projection history{reference, trajectory.begin(), trajectory.end()};
        for (std::size_t i = 0; i < result.first_new; ++i) {
            const auto& point = points[result.first + i].point;
            if (const Vec3* known = cache_.find(point.id, point.time)) {
                sample(i, *known, point.time);
            } else {
                const auto world = project(point, history);
                cache_.rememberHistory(point.id, point.time, world.point);
                sample(i, world.point, point.time);
            }
        }
        // 新回波严格晚于已消费时刻。仅暂存早于参考时刻的有序前缀，提交顺序保持不变。
        auto stored = fresh;
        while (stored &&
               points[result.first + result.first_new + stored - 1].point.time >= reference.time)
            --stored;
        cache_.reserveFresh(stored);
        parallel::ranges(fresh, fresh < 256 ? 1 : workers_, [&](std::size_t lo, std::size_t hi) {
            Projection context{reference, trajectory.begin(), trajectory.end()};
            for (auto k = lo; k < hi; ++k) {
                const auto i = result.first_new + k;
                const auto& point = points[result.first + i].point;
                const auto world = project(point, context);
                sample(i, world.point, point.time);
                result.rotations[k] = world.rotation;
                cache_.fresh(k, point.id, world.point);
            }
        });
        return result;
    }

    /// 构造一个参考 IMU 系观测及其测量协方差。
    Observation observation(const Geometry& geometry, std::size_t index) const {
        const auto& point = geometry.points[geometry.first + index].point;
        assert(index >= geometry.first_new);
        const Mat3 rotation = (geometry.reference_inverse *
                               geometry.rotations[index - geometry.first_new] * extrinsic_.rotation)
                                  .toRotationMatrix();
        const Mat3 covariance = noise_(point.position);
        return {extrinsic_.apply(geometry.sampled[index].point),
                rotation * covariance * rotation.transpose(), point.time, point.id};
    }

    /// 合并有序索引，为更新点与入图点构造观测。
    void materialize(const Geometry& geometry, const SampledIndices& indices, SampledCloud& cloud) {
        // 滤波点是入图代表点的子集，按原索引复用同一份测量协方差。
        cloud.merge.resize(indices.merge.size());
        cloud.update.resize(indices.update.size());
        merge_rank_.resize(geometry.sampled.size());
        const auto jobs = indices.merge.size() < 256 ? 1 : workers_;
        const bool overlap = output_resolution_ > 0 && jobs >= 3;
        const auto lanes = overlap ? jobs - 1 : jobs;
        parallel::lanes(jobs, [&](std::size_t lane) {
            if (lane == lanes) {
                exportCloud(geometry, cloud.output);
                return;
            }
            const auto lo = partitionBoundary(indices.merge.size(), lanes, lane);
            const auto hi = partitionBoundary(indices.merge.size(), lanes, lane + 1);
            for (auto k = lo; k < hi; ++k) {
                const auto i = indices.merge[k];
                merge_rank_[i] = k;
                cloud.merge[k] = observation(geometry, i);
            }
        });
        if (!overlap)
            exportCloud(geometry, cloud.output);
        for (std::size_t i = 0; i < indices.update.size(); ++i)
            cloud.update[i] = cloud.merge[merge_rank_[indices.update[i]]];
    }

    /// 按输入次序选择每格第一个回波。哈希冲突时仍比较全部三轴键。
    void exportCloud(const Geometry& geometry, std::vector<Vec3>& output) {
        if (!(output_resolution_ > 0))
            return;
        const auto n = geometry.sampled.size() - geometry.first_new;
        std::size_t cap = 16;
        while (cap - cap / 4 < n) {
            if (cap > slots_.max_size() / 2)
                throw std::length_error("output voxel index overflow");
            cap *= 2;
        }
        slots_.assign(cap, 0);
        keys_.clear();
        keys_.reserve(n);
        output.reserve(n);
        for (auto i = geometry.first_new; i < geometry.sampled.size(); ++i) {
            const Vec3 point = extrinsic_.apply(geometry.sampled[i].point);
            const auto key = voxelKey(point, output_resolution_);
            auto slot = VoxelHash{}(key) & (cap - 1);
            while (slots_[slot] && !(keys_[slots_[slot] - 1] == key))
                slot = (slot + 1) & (cap - 1);
            if (!slots_[slot]) {
                keys_.push_back(key);
                slots_[slot] = keys_.size();
                output.push_back(point);
            }
        }
    }

public:
    /// 选择窗口代表点，并按融合条件物化观测。
    SampledCloud build(WindowPointRange points, const State& reference,
                       const Trajectory& trajectory, const Timing& timing,
                       AdaptiveSampler& sampler) {
        cache_.begin(timing.consumed);
        auto prepared_geometry = geometry(points, reference, trajectory, timing);
        SampledCloud result;
        result.merge.swap(merge_);
        result.update.swap(update_);
        const auto indices = sampler.sampleIndices(
            prepared_geometry.sampled, seconds(reference.time - timing.consumed), timing.consumed);
        materialize(prepared_geometry, indices, result);
        samples_.swap(prepared_geometry.sampled);
        rotations_.swap(prepared_geometry.rotations);
        return result;
    }

    void recycle(SampledCloud& cloud) {
        merge_.swap(cloud.merge);
        update_.swap(cloud.update);
    }
    /// 设置后端点云采样尺度，不影响在线滤波及入图采样。
    void setOutputResolution(double resolution) { output_resolution_ = resolution; }

    /// 提交本次观测后的历史几何缓存。
    void commit(const Pose* correction) { cache_.commit(correction); }

private:
    Pose extrinsic_;
    RayMeasurementCovariance noise_;
    GeometryCache cache_;
    const std::size_t workers_;
    double output_resolution_ = 0;
    std::vector<SamplingPoint> samples_;
    std::vector<Eigen::Quaterniond> rotations_;
    std::vector<VoxelKey> keys_;
    std::vector<std::size_t> slots_, merge_rank_;
    std::vector<Observation> merge_, update_;
};

}  // namespace zlio
