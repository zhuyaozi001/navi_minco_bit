#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "backend/sampling.hpp"

namespace backend {
namespace {

Cloud twoPlaneCloud() {
    Cloud cloud;
    for (double z : {0.0, 0.24}) {
        for (double x : {0.05, 0.15}) {
            for (double y : {0.05, 0.15}) {
                PointType point;
                point.x = static_cast<float>(x);
                point.y = static_cast<float>(y);
                point.z = static_cast<float>(z);
                point.intensity = 1.0F;
                cloud.push_back(point);
            }
        }
    }
    return cloud;
}

TEST(SurfaceSampling, SeparatesTwoPlanesWithinOneVoxel) {
    const auto samples = surfaceSamples(twoPlaneCloud(), 0.4, 0);
    ASSERT_EQ(samples.size(), 2);
    std::vector<float> heights;
    for (const auto& sample : samples) {
        EXPECT_EQ(sample.support, 4);
        EXPECT_TRUE(sample.plane_valid);
        EXPECT_NEAR(std::abs(sample.normal.z()), 1.0, 1.0e-6);
        heights.push_back(sample.point.z);
    }
    std::sort(heights.begin(), heights.end());
    EXPECT_NEAR(heights.front(), 0.0, 1.0e-6);
    EXPECT_NEAR(heights.back(), 0.24, 1.0e-6);
}

TEST(SurfaceSampling, KeepsOneCentroidForSinglePlane) {
    Cloud cloud;
    for (double x : {0.05, 0.15}) {
        for (double y : {0.05, 0.15}) {
            PointType point;
            point.x = static_cast<float>(x);
            point.y = static_cast<float>(y);
            point.z = 0.0F;
            point.intensity = 2.0F;
            cloud.push_back(point);
        }
    }
    const auto samples = surfaceSamples(cloud, 0.4, 0);
    ASSERT_EQ(samples.size(), 1);
    EXPECT_EQ(samples.front().support, 4);
    EXPECT_TRUE(samples.front().plane_valid);
    EXPECT_NEAR(samples.front().point.z, 0.0, 1.0e-6);
    EXPECT_FLOAT_EQ(samples.front().point.intensity, 2.0F);
}

TEST(SurfaceSampling, DefaultVoxelizerStillMergesTheTwoPlanes) {
    const auto sampled = voxelize(twoPlaneCloud(), 0.4);
    ASSERT_EQ(sampled->size(), 1);
    EXPECT_NEAR(sampled->front().z, 0.12, 1.0e-6);
}

}  // namespace
}  // namespace backend
