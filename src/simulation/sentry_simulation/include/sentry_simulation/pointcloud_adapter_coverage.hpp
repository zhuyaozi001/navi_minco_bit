#ifndef SENTRY_SIMULATION__POINTCLOUD_ADAPTER_COVERAGE_HPP_
#define SENTRY_SIMULATION__POINTCLOUD_ADAPTER_COVERAGE_HPP_

#include <cstddef>
#include <limits>
#include <vector>

namespace sentry_simulation {

struct PatternRay
{
  double azimuth_rad;
  double elevation_rad;
};

struct PatternGridCell
{
  std::size_t row;
  std::size_t column;
  bool use_rear;
};

constexpr std::size_t kNoPatternFillCell = std::numeric_limits<std::size_t>::max();

PatternGridCell locate_pattern_cell(const PatternRay & ray,
  std::size_t width,
  std::size_t height,
  double vertical_min_rad,
  double vertical_max_rad);

std::vector<std::size_t> build_pattern_coverage_fill(const std::vector<PatternRay> & pattern,
  std::size_t width,
  std::size_t height,
  double vertical_min_rad,
  double vertical_max_rad);

}  // namespace sentry_simulation

#endif  // SENTRY_SIMULATION__POINTCLOUD_ADAPTER_COVERAGE_HPP_
