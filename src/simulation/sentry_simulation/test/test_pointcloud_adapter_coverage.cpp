#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <set>
#include <vector>

#include "sentry_simulation/pointcloud_adapter_coverage.hpp"

namespace sentry_simulation {
namespace {
constexpr double kDegreesToRadians = M_PI / 180.0;
constexpr double kVerticalMin = -7.3 * kDegreesToRadians;
constexpr double kVerticalMax = 52.3 * kDegreesToRadians;

std::vector<PatternRay> repeated_center_rays(std::size_t count_per_side)
{
  std::vector<PatternRay> pattern;
  pattern.reserve(count_per_side * 2);
  for (std::size_t index = 0; index < count_per_side; ++index) {
    pattern.push_back(PatternRay{0.0, 0.0});
  }
  for (std::size_t index = 0; index < count_per_side; ++index) {
    pattern.push_back(PatternRay{M_PI, 0.0});
  }
  return pattern;
}

TEST(PatternCoverageTest, PreservesLegacyGridMapping)
{
  const PatternRay ray{2.7370732183779167 * kDegreesToRadians, -4.925679670335144 * kDegreesToRadians};
  const auto cell = locate_pattern_cell(ray, 360, 120, kVerticalMin, kVerticalMax);

  EXPECT_FALSE(cell.use_rear);
  EXPECT_EQ(cell.row, 5U);
  EXPECT_EQ(cell.column, 185U);
}

TEST(PatternCoverageTest, CoversEveryFrontAndRearCellOverTheFullPattern)
{
  constexpr std::size_t width = 12;
  constexpr std::size_t height = 8;
  constexpr std::size_t cell_count = width * height;
  const auto pattern = repeated_center_rays(cell_count * 8);
  const auto fill = build_pattern_coverage_fill(pattern, width, height, kVerticalMin, kVerticalMax);

  std::vector<bool> front_covered(cell_count, false);
  std::vector<bool> rear_covered(cell_count, false);
  for (std::size_t ray_index = 0; ray_index < pattern.size(); ++ray_index) {
    const auto primary = locate_pattern_cell(pattern[ray_index], width, height, kVerticalMin, kVerticalMax);
    auto & primary_covered = primary.use_rear ? rear_covered : front_covered;
    primary_covered[primary.row * width + primary.column] = true;
    if (fill[ray_index] != kNoPatternFillCell) {
      auto & fill_covered = primary.use_rear ? rear_covered : front_covered;
      fill_covered[fill[ray_index]] = true;
    }
  }

  EXPECT_EQ(std::count(front_covered.begin(), front_covered.end(), true), cell_count);
  EXPECT_EQ(std::count(rear_covered.begin(), rear_covered.end(), true), cell_count);
}

TEST(PatternCoverageTest, AddsOnlyMissingCellsAndUsesEachFillDonorOnce)
{
  constexpr std::size_t width = 12;
  constexpr std::size_t height = 8;
  constexpr std::size_t cell_count = width * height;
  const auto pattern = repeated_center_rays(cell_count * 8);
  const auto fill = build_pattern_coverage_fill(pattern, width, height, kVerticalMin, kVerticalMax);

  std::set<std::size_t> donors;
  std::size_t fill_count = 0;
  for (std::size_t ray_index = 0; ray_index < pattern.size(); ++ray_index) {
    if (fill[ray_index] == kNoPatternFillCell) {
      continue;
    }
    const auto primary = locate_pattern_cell(pattern[ray_index], width, height, kVerticalMin, kVerticalMax);
    EXPECT_NE(fill[ray_index], primary.row * width + primary.column);
    EXPECT_LT(fill[ray_index], cell_count);
    EXPECT_TRUE(donors.insert(ray_index).second);
    ++fill_count;
  }
  EXPECT_EQ(fill_count, (cell_count - 1) * 8 * 2);
}

}  // namespace
}  // namespace sentry_simulation
