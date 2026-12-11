#include "sentry_simulation/pointcloud_adapter_coverage.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace sentry_simulation {
namespace {
constexpr double kHalfPi = M_PI / 2.0;
constexpr std::size_t kPatternFillRepeats = 8;
}  // namespace

PatternGridCell locate_pattern_cell(const PatternRay & ray,
  std::size_t width,
  std::size_t height,
  double vertical_min_rad,
  double vertical_max_rad)
{
  if (width < 2 || height < 2 || vertical_max_rad <= vertical_min_rad) {
    throw std::invalid_argument("invalid organized lidar grid or vertical field of view");
  }

  const bool use_rear = ray.azimuth_rad > kHalfPi || ray.azimuth_rad < -kHalfPi;
  double local_azimuth = ray.azimuth_rad;
  if (use_rear) {
    local_azimuth += ray.azimuth_rad > 0.0 ? -M_PI : M_PI;
  }
  const double horizontal_position = std::clamp((local_azimuth + kHalfPi) / M_PI, 0.0, 1.0);
  const double vertical_position =
    std::clamp((ray.elevation_rad - vertical_min_rad) / (vertical_max_rad - vertical_min_rad), 0.0, 1.0);
  const std::size_t column =
    static_cast<std::size_t>(std::lround(horizontal_position * static_cast<double>(width - 1)));
  const std::size_t row =
    static_cast<std::size_t>(std::lround(vertical_position * static_cast<double>(height - 1)));
  return PatternGridCell{row, column, use_rear};
}

std::vector<std::size_t> build_pattern_coverage_fill(const std::vector<PatternRay> & pattern,
  std::size_t width,
  std::size_t height,
  double vertical_min_rad,
  double vertical_max_rad)
{
  if (pattern.empty()) {
    throw std::invalid_argument("cannot complete coverage of an empty lidar pattern");
  }

  std::vector<std::size_t> fill_cells(pattern.size(), kNoPatternFillCell);
  const std::size_t cell_count = width * height;
  std::vector<std::vector<std::size_t>> front_candidates(cell_count);
  std::vector<std::vector<std::size_t>> rear_candidates(cell_count);
  std::vector<PatternGridCell> primary_cells;
  primary_cells.reserve(pattern.size());

  for (const auto & ray : pattern) {
    primary_cells.push_back(locate_pattern_cell(ray, width, height, vertical_min_rad, vertical_max_rad));
  }
  for (std::size_t ray_index = 0; ray_index < pattern.size(); ++ray_index) {
    const auto & cell = primary_cells[ray_index];
    auto & candidates = cell.use_rear ? rear_candidates : front_candidates;
    candidates[cell.row * width + cell.column].push_back(ray_index);
  }

  const auto complete_side = [&](std::vector<std::vector<std::size_t>> & candidates) {
    for (std::size_t target = 0; target < cell_count; ++target) {
      if (!candidates[target].empty()) {
        continue;
      }
      const std::size_t target_row = target / width;
      const std::size_t target_column = target % width;
      std::vector<std::size_t> donors;
      for (std::size_t radius = 1; radius < std::max(width, height) && donors.size() < kPatternFillRepeats;
           ++radius) {
        const std::size_t row_begin = target_row > radius ? target_row - radius : 0;
        const std::size_t column_begin = target_column > radius ? target_column - radius : 0;
        const std::size_t row_end = std::min(height - 1, target_row + radius);
        const std::size_t column_end = std::min(width - 1, target_column + radius);
        for (std::size_t row = row_begin; row <= row_end; ++row) {
          for (std::size_t column = column_begin; column <= column_end; ++column) {
            const std::size_t row_distance = row > target_row ? row - target_row : target_row - row;
            const std::size_t column_distance =
              column > target_column ? column - target_column : target_column - column;
            if (std::max(row_distance, column_distance) != radius) {
              continue;
            }
            for (const std::size_t donor : candidates[row * width + column]) {
              if (fill_cells[donor] == kNoPatternFillCell) {
                donors.push_back(donor);
              }
            }
          }
        }
      }
      std::sort(donors.begin(), donors.end());
      const std::size_t repeat_count = std::min(kPatternFillRepeats, donors.size());
      for (std::size_t repeat = 0; repeat < repeat_count; ++repeat) {
        fill_cells[donors[repeat * donors.size() / repeat_count]] = target;
      }
    }
  };

  complete_side(front_candidates);
  complete_side(rear_candidates);
  return fill_cells;
}

}  // namespace sentry_simulation
