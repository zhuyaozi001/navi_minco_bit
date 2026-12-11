/**
 * @file sampling.cpp
 * @brief 点云几何工具：体素下采样、重叠率、非拥有指针包装。
 */

#include "backend/sampling.hpp"

#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <random>
#include <utility>

#include "backend/cloud.hpp"
#include "backend/geometry.hpp"

namespace backend {

/// 检查点坐标与强度是否均为有限值。
bool pointIsFinite(const PointType& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
           std::isfinite(point.intensity);
}

/// 复制点云；标记为密集时直接复制，否则只保留坐标和强度均有限的点。
Cloud::Ptr finiteCloudCopy(const Cloud& cloud) {
    Cloud::Ptr out(new Cloud);
    if (cloud.is_dense) {
        *out = cloud;
        return out;
    }
    out->reserve(cloud.size());
    for (const PointType& point : cloud) {
        if (pointIsFinite(point)) {
            out->push_back(point);
        }
    }
    out->is_dense = true;
    return out;
}

/// 构造一个不负责释放底层对象的 Cloud::ConstPtr。
/// 用于把栈上或他处拥有的点云传入以 shared_ptr 为接口的 PCL 算法，避免拷贝。
Cloud::ConstPtr nonOwningCloudPtr(const Cloud& cloud) {
    return Cloud::ConstPtr(&cloud, [](const Cloud*) {});
}

/// 对有限输入执行体素采样；非正分辨率或空输入直接返回有限点副本。
Cloud::Ptr voxelize(const Cloud& cloud, const double resolution) {
    Cloud::Ptr out(new Cloud);
    const Cloud::Ptr finite = cloud.is_dense ? Cloud::Ptr() : finiteCloudCopy(cloud);
    const Cloud& input = finite ? *finite : cloud;
    if (input.empty() || resolution <= 0.0) {
        *out = input;
        return out;
    }

    pcl::VoxelGrid<PointType> voxel;
    voxel.setInputCloud(nonOwningCloudPtr(input));
    voxel.setLeafSize(resolution, resolution, resolution);
    voxel.filter(*out);
    return out;
}

namespace {

Eigen::Vector3d pointVector(const PointType& point) {
    return Eigen::Vector3d(point.x, point.y, point.z);
}

SurfaceSample fitSurface(const Cloud& cloud, const std::vector<std::size_t>& indices) {
    SurfaceSample sample;
    sample.support = static_cast<int>(indices.size());
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    double intensity = 0.0;
    for (const std::size_t index : indices) {
        centroid += pointVector(cloud[index]);
        intensity += cloud[index].intensity;
    }
    centroid /= static_cast<double>(indices.size());
    intensity /= static_cast<double>(indices.size());
    sample.point.x = static_cast<float>(centroid.x());
    sample.point.y = static_cast<float>(centroid.y());
    sample.point.z = static_cast<float>(centroid.z());
    sample.point.intensity = static_cast<float>(intensity);
    if (indices.size() < 4)
        return sample;

    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const std::size_t index : indices) {
        const Eigen::Vector3d delta = pointVector(cloud[index]) - centroid;
        covariance.noalias() += delta * delta.transpose();
    }
    covariance /= static_cast<double>(indices.size());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success)
        return sample;
    const Eigen::Vector3d& values = solver.eigenvalues();
    sample.plane_valid = values.z() > 1.0e-12 && values.x() >= -1.0e-12 &&
                         values.x() / values.z() <= 0.2 && values.y() / values.z() >= 0.08;
    sample.normal = solver.eigenvectors().col(0).normalized();
    return sample;
}

bool planarEnough(const Cloud& cloud, const std::vector<std::size_t>& indices) {
    if (indices.size() < 4)
        return true;
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const std::size_t index : indices)
        centroid += pointVector(cloud[index]);
    centroid /= static_cast<double>(indices.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const std::size_t index : indices) {
        const Eigen::Vector3d delta = pointVector(cloud[index]) - centroid;
        covariance.noalias() += delta * delta.transpose();
    }
    covariance /= static_cast<double>(indices.size());
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    return solver.info() == Eigen::Success &&
           std::sqrt(std::max(0.0, solver.eigenvalues().x())) <= 0.02;
}

std::vector<std::vector<std::size_t>> ransacSurface(const Cloud& cloud,
                                                    const std::vector<std::size_t>& indices,
                                                    std::mt19937& random) {
    std::vector<bool> best;
    std::size_t best_count = 0;
    double best_mean = std::numeric_limits<double>::infinity();
    std::uniform_int_distribution<std::size_t> pick(0, indices.size() - 1);
    for (int iteration = 0; iteration < 40; ++iteration) {
        const std::size_t ia = pick(random);
        std::size_t ib = pick(random);
        std::size_t ic = pick(random);
        if (ia == ib || ia == ic || ib == ic)
            continue;
        const Eigen::Vector3d a = pointVector(cloud[indices[ia]]);
        Eigen::Vector3d normal =
            (pointVector(cloud[indices[ib]]) - a).cross(pointVector(cloud[indices[ic]]) - a);
        const double norm = normal.norm();
        if (norm < 1.0e-8)
            continue;
        normal /= norm;
        std::vector<bool> inliers(indices.size(), false);
        std::size_t count = 0;
        double sum = 0.0;
        for (std::size_t i = 0; i < indices.size(); ++i) {
            const double residual = std::abs(normal.dot(pointVector(cloud[indices[i]]) - a));
            if (residual <= 0.025) {
                inliers[i] = true;
                ++count;
                sum += residual;
            }
        }
        const double mean =
            count > 0 ? sum / static_cast<double>(count) : std::numeric_limits<double>::infinity();
        if (count > best_count || (count == best_count && mean < best_mean)) {
            best = std::move(inliers);
            best_count = count;
            best_mean = mean;
        }
    }
    if (best_count < 4 || best_count * 100 < indices.size() * 35 || best_count == indices.size())
        return {indices};

    std::vector<std::size_t> inside;
    std::vector<std::size_t> outside;
    for (std::size_t i = 0; i < indices.size(); ++i)
        (best[i] ? inside : outside).push_back(indices[i]);
    return {std::move(inside), std::move(outside)};
}

std::vector<std::vector<std::size_t>> gapSurface(const Cloud& cloud,
                                                 const std::vector<std::size_t>& indices) {
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    for (const std::size_t index : indices)
        centroid += pointVector(cloud[index]);
    centroid /= static_cast<double>(indices.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const std::size_t index : indices) {
        const Eigen::Vector3d delta = pointVector(cloud[index]) - centroid;
        covariance.noalias() += delta * delta.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success)
        return {indices};
    const Eigen::Vector3d direction = solver.eigenvectors().col(2).normalized();
    std::vector<std::pair<double, std::size_t>> projected;
    projected.reserve(indices.size());
    for (const std::size_t index : indices)
        projected.emplace_back(direction.dot(pointVector(cloud[index])), index);
    std::sort(projected.begin(), projected.end());
    std::size_t split = 0;
    double largest_gap = 0.0;
    for (std::size_t i = 1; i < projected.size(); ++i) {
        const double gap = projected[i].first - projected[i - 1].first;
        if (gap > largest_gap) {
            largest_gap = gap;
            split = i;
        }
    }
    if (largest_gap < 0.08)
        return {indices};
    std::vector<std::size_t> lower;
    std::vector<std::size_t> upper;
    for (std::size_t i = 0; i < projected.size(); ++i)
        (i < split ? lower : upper).push_back(projected[i].second);
    return {std::move(lower), std::move(upper)};
}

std::vector<std::vector<std::size_t>> splitSurface(const Cloud& cloud,
                                                   const std::vector<std::size_t>& indices,
                                                   std::mt19937& random, int depth = 0) {
    if (indices.size() < 8 || depth >= 3 || planarEnough(cloud, indices))
        return {indices};
    auto groups = gapSurface(cloud, indices);
    if (groups.size() == 1)
        groups = ransacSurface(cloud, indices, random);
    if (groups.size() == 1)
        return {indices};
    std::vector<std::vector<std::size_t>> result;
    for (const auto& group : groups) {
        auto split = splitSurface(cloud, group, random, depth + 1);
        result.insert(result.end(), std::make_move_iterator(split.begin()),
                      std::make_move_iterator(split.end()));
    }
    return result;
}

}  // namespace

/// 对体素内点执行确定性的递归 RANSAC 表面分离。
std::vector<SurfaceSample> surfaceSamples(const Cloud& cloud, const double resolution, int seed) {
    std::vector<SurfaceSample> result;
    if (resolution <= 0.0) {
        for (const auto& point : cloud) {
            if (!pointIsFinite(point))
                continue;
            SurfaceSample sample;
            sample.point = point;
            sample.support = 1;
            result.push_back(sample);
        }
        return result;
    }

    using Voxel = std::array<std::int64_t, 3>;
    std::map<Voxel, std::vector<std::size_t>> groups;
    for (std::size_t index = 0; index < cloud.size(); ++index) {
        if (!pointIsFinite(cloud[index]))
            continue;
        const Voxel key{static_cast<std::int64_t>(std::floor(cloud[index].x / resolution)),
                        static_cast<std::int64_t>(std::floor(cloud[index].y / resolution)),
                        static_cast<std::int64_t>(std::floor(cloud[index].z / resolution))};
        groups[key].push_back(index);
    }
    std::mt19937 random(static_cast<std::uint32_t>(seed));
    for (const auto& [key, indices] : groups) {
        for (const auto& surface : splitSurface(cloud, indices, random))
            result.push_back(fitSurface(cloud, surface));
    }
    return result;
}

/// 重叠率：source 按 source_to_target 变换后，落在 target 的 max_distance
/// 邻域内的点占比。空云或非正距离阈值返回 0。
double overlapRatio(const Cloud& source, const Cloud& target,
                    const Eigen::Matrix4d& source_to_target, const double max_distance) {
    if (source.empty() || target.empty() || max_distance <= 0.0) {
        return 0.0;
    }

    Cloud::Ptr aligned = transformCloud(source, source_to_target);
    pcl::KdTreeFLANN<PointType> tree;
    tree.setInputCloud(nonOwningCloudPtr(target));

    const double max_sq = max_distance * max_distance;
    int overlapping = 0;
    std::vector<int> indices(1);
    std::vector<float> distances(1);
    for (const auto& point : aligned->points) {
        if (tree.nearestKSearch(point, 1, indices, distances) > 0 &&
            static_cast<double>(distances[0]) <= max_sq) {
            ++overlapping;
        }
    }
    return static_cast<double>(overlapping) / static_cast<double>(aligned->size());
}

}  // namespace backend
