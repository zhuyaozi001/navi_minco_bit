#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "minco_core/components/map_query_adapters.hpp"
#include "rog_map/query_adapter.hpp"
#include "smac_search/smac_planner_2d_simple.hpp"

namespace {

class FakeGridQuery : public rog_map::MapQueryInterface
{
public:
  FakeGridQuery(unsigned int width, unsigned int height)
  : width_(width), height_(height), values_(width * height, 0u), distances_(width * height, 1.0)
  {
  }

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override
  {
    if (wx < 0.0 || wy < 0.0) {
      return false;
    }
    mx = static_cast<unsigned int>(std::floor(wx / resolution_));
    my = static_cast<unsigned int>(std::floor(wy / resolution_));
    return mx < width_ && my < height_;
  }

  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override
  {
    wx = (static_cast<double>(mx) + 0.5) * resolution_;
    wy = (static_cast<double>(my) + 0.5) * resolution_;
  }

  unsigned int sizeX() const override { return width_; }
  unsigned int sizeY() const override { return height_; }
  double resolution() const override { return resolution_; }
  double originX() const override { return 0.0; }
  double originY() const override { return 0.0; }
  uint8_t value(unsigned int mx, unsigned int my) const override { return values_[index(mx, my)]; }
  const unsigned char * values() const override { return values_.data(); }
  bool isValid(unsigned int mx, unsigned int my) const override { return mx < width_ && my < height_; }
  bool isFree(unsigned int mx, unsigned int my) const override { return value(mx, my) == 0u; }

  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override
  {
    rog_map::QueryResult result;
    unsigned int mx = 0u;
    unsigned int my = 0u;
    if (!worldToMap(pos.x(), pos.y(), mx, my)) {
      result.status = rog_map::QueryStatus::OUT_OF_MAP;
      return result;
    }
    result.ok = true;
    result.status = rog_map::QueryStatus::OK;
    result.distance = distances_[index(mx, my)];
    result.snapshot_sequence = snapshot_sequence_;
    return result;
  }

  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override
  {
    const auto result = query(pos);
    dist = result.distance;
    grad = result.gradient;
    return result.ok;
  }

  void setCell(unsigned int mx, unsigned int my, double distance, uint64_t sequence)
  {
    distances_[index(mx, my)] = distance;
    snapshot_sequence_ = sequence;
  }

private:
  size_t index(unsigned int mx, unsigned int my) const { return static_cast<size_t>(my) * width_ + mx; }

  unsigned int width_;
  unsigned int height_;
  double resolution_{0.1};
  std::vector<unsigned char> values_;
  std::vector<double> distances_;
  uint64_t snapshot_sequence_{1u};
};

bool samePath(const minco_planner::smac::SmacPlanner2DSimple::CoordinateVector & lhs,
  const minco_planner::smac::SmacPlanner2DSimple::CoordinateVector & rhs)
{
  if (lhs.size() != rhs.size()) {
    return false;
  }
  for (size_t i = 0u; i < lhs.size(); ++i) {
    if (lhs[i].x != rhs[i].x || lhs[i].y != rhs[i].y) {
      return false;
    }
  }
  return true;
}

TEST(SmacRouteStability, ConfirmsNewSnapshotsAndKeepsSafeRoute)
{
  rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"smac_2d.dynamic_block_confirmations", 2}});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("smac_route_test", options);
  auto map = std::make_shared<FakeGridQuery>(7u, 5u);
  minco_planner::smac::SmacPlanner2DSimple planner;
  planner.configure(node, nullptr);
  planner.setMap(map);
  planner.setESDFQuery(map);
  planner.setCollisionDistance(0.3);
  planner.setParameters(false, 10000, 0.0f);

  minco_planner::smac::SmacPlanner2DSimple::CoordinateVector direct;
  ASSERT_TRUE(planner.createPath(0u, 2u, 6u, 2u, direct));
  ASSERT_EQ(direct.size(), 7u);

  minco_planner::smac::SmacPlanner2DSimple::CoordinateVector cropped;
  ASSERT_TRUE(planner.createPath(1u, 2u, 6u, 2u, cropped));
  ASSERT_EQ(cropped.size(), 6u);
  EXPECT_TRUE(samePath(cropped, {direct.begin(), direct.end() - 1}));

  map->setCell(3u, 2u, 0.1, 11u);
  minco_planner::smac::SmacPlanner2DSimple::CoordinateVector first_block;
  ASSERT_TRUE(planner.createPath(1u, 2u, 6u, 2u, first_block));
  EXPECT_TRUE(samePath(first_block, cropped));

  map->setCell(3u, 2u, 0.1, 12u);
  minco_planner::smac::SmacPlanner2DSimple::CoordinateVector detour;
  ASSERT_TRUE(planner.createPath(1u, 2u, 6u, 2u, detour));
  EXPECT_FALSE(samePath(detour, cropped));
  EXPECT_FALSE(std::any_of(detour.begin(), detour.end(), [](const auto & point) {
    return static_cast<unsigned int>(point.x) == 3u && static_cast<unsigned int>(point.y) == 2u;
  }));

  map->setCell(3u, 2u, 1.0, 13u);
  minco_planner::smac::SmacPlanner2DSimple::CoordinateVector retained_detour;
  ASSERT_TRUE(planner.createPath(1u, 2u, 6u, 2u, retained_detour));
  EXPECT_TRUE(samePath(retained_detour, detour));
  rclcpp::shutdown();
}

std::shared_ptr<rog_map::MapSnapshot> makeSnapshot(uint64_t sequence, double distance)
{
  auto snapshot = std::make_shared<rog_map::MapSnapshot>();
  snapshot->sequence = sequence;
  snapshot->snapshot_sequence = sequence;
  snapshot->width = 2;
  snapshot->height = 2;
  snapshot->resolution = 1.0;
  snapshot->values.assign(4u, 0u);
  snapshot->distances.assign(4u, distance);
  snapshot->field_stale = false;
  snapshot->stamp = 1.0;
  snapshot->field_stamp = 1.0;
  return snapshot;
}

TEST(MincoSnapshot, PinnedQueryDoesNotFollowLiveMap)
{
  auto live = std::make_shared<rog_map::QueryAdapter>();
  live->update(makeSnapshot(1u, 3.0), nullptr);
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  minco_planner::FrameAwareRogQuery query(
    live, nullptr, "camera_init", "camera_init", clock, rclcpp::get_logger("snapshot_test"));
  ASSERT_TRUE(query.pinSnapshot());

  live->update(makeSnapshot(2u, 1.0), nullptr);
  const auto pinned = query.query(Eigen::Vector3d(0.5, 0.5, 0.0));
  ASSERT_TRUE(pinned.ok);
  EXPECT_DOUBLE_EQ(pinned.distance, 3.0);
  EXPECT_EQ(pinned.snapshot_sequence, 1u);

  const auto latest = live->query(Eigen::Vector3d(0.5, 0.5, 0.0));
  ASSERT_TRUE(latest.ok);
  EXPECT_DOUBLE_EQ(latest.distance, 1.0);
  EXPECT_EQ(latest.snapshot_sequence, 2u);

  ASSERT_TRUE(query.pinSnapshot());
  const auto refreshed = query.query(Eigen::Vector3d(0.5, 0.5, 0.0));
  ASSERT_TRUE(refreshed.ok);
  EXPECT_DOUBLE_EQ(refreshed.distance, 1.0);
  EXPECT_EQ(refreshed.snapshot_sequence, 2u);
}

}  // namespace
