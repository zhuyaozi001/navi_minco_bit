#include <gtest/gtest.h>

#include <rog_map/projection_layer.hpp>

namespace {

constexpr double kResolution = 0.1;

rog_map::ProjectionLayerConfig testConfig()
{
  rog_map::ProjectionLayerConfig config;
  config.unknown_as_occupied = false;
  config.min_observed_voxels = 2;
  config.surface_height_delta_max = 0.15;
  config.wall_height_delta_min = 0.17;
  config.wall_occupancy_ratio_min = 0.70;
  config.tunnel_height_delta_min = 0.24;
  config.tunnel_height_delta_max = 0.60;
  config.tunnel_occupancy_ratio_max = 0.60;
  config.vehicle_clearance_enable = true;
  config.vehicle_height = 0.20;
  config.vehicle_vertical_margin = 0.05;
  config.mask_filter_en = false;
  config.hysteresis_en = false;
  return config;
}

rog_map::ColumnStats tunnelStats()
{
  rog_map::ColumnStats stats;
  stats.observed_count = 20;
  stats.occupied_count = 6;
  stats.occupied_z_index_min = 0;
  stats.occupied_z_index_max = 5;
  stats.occupied_z_min_abs = 0.0;
  stats.occupied_z_max_abs = 0.5;
  stats.ground_valid = true;
  stats.ground_z_abs = 0.0;
  stats.ceiling_valid = true;
  stats.ceiling_z_abs = 0.3;
  stats.body_free_count = 3;
  return stats;
}

std::vector<rog_map::CellData> classifyGrid(
  const rog_map::ProjectionLayerConfig & config, const rog_map::ColumnStats & stats,
  bool discontinuous_center = false)
{
  rog_map::ProjectionLayer layer;
  layer.syncSlidingWindow(3, 3, kResolution, {0, 0}, {-0.15, -0.15}, config);
  layer.updateFull(
    3, 3, kResolution, {-0.15, -0.15}, 1.0, config,
    [&](int x, int y) {
      if (discontinuous_center && x == 1 && y == 1) {
        auto center = stats;
        center.ground_z_abs += 0.3;
        center.ceiling_z_abs += 0.3;
        return center;
      }
      return stats;
    });
  return layer.cells();
}

TEST(VehicleClearance, DisabledPreservesLegacyWallClassification)
{
  auto config = testConfig();
  config.vehicle_clearance_enable = false;
  const auto cells = classifyGrid(config, tunnelStats());
  EXPECT_EQ(cells[4].type, rog_map::CellType::OCCUPIED);
  EXPECT_EQ(cells[4].raw_reason, rog_map::ProjectionClassReason::SOLID_VERTICAL_WALL);
}

TEST(VehicleClearance, OverheadStructureCanPassDespiteHighLegacyOccupancyRatio)
{
  const auto cells = classifyGrid(testConfig(), tunnelStats());
  EXPECT_EQ(cells[4].type, rog_map::CellType::PASSABLE);
  EXPECT_EQ(cells[4].raw_reason, rog_map::ProjectionClassReason::HOLLOW_TUNNEL);
  EXPECT_FLOAT_EQ(cells[4].vertical_clearance, 0.3F);
  EXPECT_EQ(cells[4].mask, 1U);
}

TEST(VehicleClearance, InsufficientClearanceIsOccupied)
{
  auto stats = tunnelStats();
  stats.ceiling_z_abs = 0.2;
  stats.body_occupied_count = 1;
  const auto cells = classifyGrid(testConfig(), stats);
  EXPECT_EQ(cells[4].type, rog_map::CellType::OCCUPIED);
  EXPECT_EQ(cells[4].mask, 0U);
}

TEST(VehicleClearance, BodyObstacleIsOccupiedEvenWithHighCeiling)
{
  auto stats = tunnelStats();
  stats.ceiling_z_abs = 0.6;
  stats.body_occupied_count = 1;
  const auto cells = classifyGrid(testConfig(), stats);
  EXPECT_EQ(cells[4].type, rog_map::CellType::OCCUPIED);
}

TEST(VehicleClearance, InsufficientFreeEvidenceDoesNotPassWhenUnknownIsOccupied)
{
  auto config = testConfig();
  config.unknown_as_occupied = true;
  auto stats = tunnelStats();
  stats.body_free_count = 1;
  stats.body_unknown_count = 3;
  const auto cells = classifyGrid(config, stats);
  EXPECT_EQ(cells[4].type, rog_map::CellType::OCCUPIED);
  EXPECT_EQ(cells[4].raw_reason, rog_map::ProjectionClassReason::AMBIGUOUS_OCCUPIED);
}

TEST(VehicleClearance, UnknownBodySpaceFollowsUnknownFreeConfiguration)
{
  auto stats = tunnelStats();
  stats.body_free_count = 0;
  stats.body_unknown_count = 4;
  const auto cells = classifyGrid(testConfig(), stats);
  EXPECT_EQ(cells[4].type, rog_map::CellType::PASSABLE);
  EXPECT_EQ(cells[4].mask, 1U);
}

TEST(VehicleClearance, NeighborGroundDoesNotOverrideClearColumn)
{
  const auto cells = classifyGrid(testConfig(), tunnelStats(), true);
  EXPECT_EQ(cells[4].type, rog_map::CellType::PASSABLE);
  EXPECT_EQ(cells[4].raw_reason, rog_map::ProjectionClassReason::HOLLOW_TUNNEL);
}

TEST(VehicleClearance, ThinSurfaceWithoutCeilingKeepsLegacyClassification)
{
  auto stats = tunnelStats();
  stats.occupied_count = 1;
  stats.occupied_z_index_max = 0;
  stats.occupied_z_max_abs = 0.0;
  stats.ceiling_valid = false;
  stats.body_free_count = 0;
  const auto cells = classifyGrid(testConfig(), stats);
  EXPECT_EQ(cells[4].type, rog_map::CellType::PASSABLE);
  EXPECT_EQ(cells[4].raw_reason, rog_map::ProjectionClassReason::THIN_SURFACE);
}

}  // namespace
