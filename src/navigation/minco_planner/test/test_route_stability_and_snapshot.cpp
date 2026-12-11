#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "minco_core/components/map_query_adapters.hpp"
#include "minco_core/components/trajectory_safety_checker.hpp"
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

  void setCell(
    unsigned int mx, unsigned int my, double distance, uint64_t sequence,
    unsigned char cost = 0u)
  {
    distances_[index(mx, my)] = distance;
    values_[index(mx, my)] = cost;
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

traj_opt::Trajectory makeTwoPieceLinearTrajectory()
{
  traj_opt::Trajectory trajectory;
  for (int piece = 0; piece < 2; ++piece) {
    Eigen::MatrixXd coefficients(3, 6);
    coefficients.setZero();
    coefficients(0, 4) = 1.0;
    coefficients(0, 5) = static_cast<double>(piece);
    trajectory.emplace_back(1.0, coefficients);
  }
  return trajectory;
}

TEST(TrajectorySafety, ReportsCollisionIntervalAndValidatesCrossPiecePrefix)
{
  auto map = std::make_shared<FakeGridQuery>(30u, 1u);
  for (unsigned int x = 15u; x < 30u; ++x) {
    map->setCell(x, 0u, 0.1, 1u);
  }

  minco_planner::TrajectorySafetyChecker checker;
  checker.configure(0.3, 0.05, std::make_shared<rclcpp::Clock>(RCL_ROS_TIME),
    rclcpp::get_logger("trajectory_safety_test"));
  checker.setQuery(map);

  const auto trajectory = makeTwoPieceLinearTrajectory();
  double last_safe_time = 0.0;
  double first_invalid_time = 0.0;
  ASSERT_TRUE(checker.findCollisionInterval(trajectory, last_safe_time, first_invalid_time));
  EXPECT_NEAR(last_safe_time, 1.45, 1e-9);
  EXPECT_NEAR(first_invalid_time, 1.50, 1e-9);
  EXPECT_FALSE(checker.checkTrajectory(trajectory));

  traj_opt::Trajectory prefix;
  ASSERT_TRUE(trajectory.getPartialTrajectoryByTime(0.0, last_safe_time, prefix));
  EXPECT_NEAR(prefix.getTotalDuration(), last_safe_time, 1e-9);
  EXPECT_NEAR(prefix.getPos(prefix.getTotalDuration()).x(), last_safe_time, 1e-9);
  EXPECT_TRUE(checker.checkTrajectory(prefix));
}

TEST(TrajectorySafety, CollisionAtStartHasNoSafePrefix)
{
  auto map = std::make_shared<FakeGridQuery>(30u, 1u);
  map->setCell(0u, 0u, 0.1, 1u);

  minco_planner::TrajectorySafetyChecker checker;
  checker.configure(0.3, 0.05, std::make_shared<rclcpp::Clock>(RCL_ROS_TIME),
    rclcpp::get_logger("trajectory_safety_start_test"));
  checker.setQuery(map);

  double last_safe_time = 0.0;
  double first_invalid_time = 0.0;
  ASSERT_TRUE(checker.findCollisionInterval(
    makeTwoPieceLinearTrajectory(), last_safe_time, first_invalid_time));
  EXPECT_FALSE(std::isfinite(last_safe_time));
  EXPECT_DOUBLE_EQ(first_invalid_time, 0.0);

  const traj_opt::Trajectory empty_trajectory;
  EXPECT_FALSE(checker.checkTrajectory(empty_trajectory));
}

traj_opt::Trajectory makeConstantTrajectory(const Eigen::Vector3d & value, double duration = 1.0)
{
  Eigen::MatrixXd coefficients(3, 6);
  coefficients.setZero();
  coefficients.col(5) = value;
  traj_opt::Trajectory trajectory;
  trajectory.emplace_back(duration, coefficients);
  return trajectory;
}

TEST(TrajectorySafety, ChecksOrientedFootprintAndYawDuration)
{
  auto map = std::make_shared<FakeGridQuery>(30u, 30u);
  for (unsigned int x = 12u; x < 30u; ++x) {
    for (unsigned int y = 0u; y < 30u; ++y) {
      map->setCell(x, y, 0.0, 1u);
    }
  }
  map->setCell(10u, 10u, 0.2, 1u, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

  minco_planner::TrajectorySafetyChecker checker;
  checker.configure(0.3, 0.05, std::make_shared<rclcpp::Clock>(RCL_ROS_TIME),
    rclcpp::get_logger("trajectory_safety_footprint_test"));
  checker.setQuery(map);
  checker.setFootprintRequired(true);
  EXPECT_FALSE(checker.checkPose(Eigen::Vector3d(1.0, 1.0, 0.0), 0.0));
  checker.setFootprint({
    geometry_msgs::msg::Point().set__x(0.18).set__y(-0.18),
    geometry_msgs::msg::Point().set__x(0.18).set__y(0.18),
    geometry_msgs::msg::Point().set__x(-0.18).set__y(0.18),
    geometry_msgs::msg::Point().set__x(-0.18).set__y(-0.18)});

  const Eigen::Vector3d position(1.0, 1.0, 0.0);
  EXPECT_FALSE(checker.checkPoint(position));
  EXPECT_TRUE(checker.checkPose(position, 0.0));
  EXPECT_FALSE(checker.checkPose(position, M_PI_4));

  const auto position_traj = makeConstantTrajectory(position);
  const auto aligned_yaw = makeConstantTrajectory(Eigen::Vector3d::Zero());
  const auto rotated_yaw = makeConstantTrajectory(Eigen::Vector3d(M_PI_4, 0.0, 0.0));
  EXPECT_TRUE(checker.checkTrajectory(position_traj, aligned_yaw));
  EXPECT_FALSE(checker.checkTrajectory(position_traj, rotated_yaw));

  const auto short_yaw = makeConstantTrajectory(Eigen::Vector3d::Zero(), 0.5);
  EXPECT_FALSE(checker.checkTrajectory(position_traj, short_yaw));
}

TEST(TrajectorySafety, HonorsFootprintMargin)
{
  auto map = std::make_shared<FakeGridQuery>(30u, 30u);
  map->setCell(10u, 10u, 0.2, 1u);
  map->setCell(11u, 10u, 0.02, 1u);
  minco_planner::TrajectorySafetyChecker checker;
  checker.configure(0.3, 0.05, std::make_shared<rclcpp::Clock>(RCL_ROS_TIME),
    rclcpp::get_logger("footprint_margin_test"));
  checker.setQuery(map);
  checker.setFootprint({
    geometry_msgs::msg::Point().set__x(0.18).set__y(-0.18),
    geometry_msgs::msg::Point().set__x(0.18).set__y(0.18),
    geometry_msgs::msg::Point().set__x(-0.18).set__y(0.18),
    geometry_msgs::msg::Point().set__x(-0.18).set__y(-0.18)});
  const Eigen::Vector3d position(1.05, 1.05, 0.0);
  EXPECT_TRUE(checker.checkPose(position, 0.0));
  EXPECT_FALSE(checker.checkPose(position, 0.0, 0.025));
  EXPECT_FALSE(checker.checkPose(position, 0.0, -0.01));
}

TEST(TrajectorySafety, RecoveryChecksSweptFootprintAndUpdatedObstacles)
{
  auto map = std::make_shared<FakeGridQuery>(30u, 30u);
  for (unsigned int x = 0; x < 30; ++x) {
    for (unsigned int y = 0; y < 30; ++y) {
      map->setCell(x, y, 0.15, 1u);
    }
  }
  minco_planner::TrajectorySafetyChecker checker;
  checker.configure(0.3, 0.05, std::make_shared<rclcpp::Clock>(RCL_ROS_TIME),
    rclcpp::get_logger("recovery_safety_test"));
  checker.setQuery(map);
  checker.setFootprintRequired(true);
  checker.setFootprint({
    geometry_msgs::msg::Point().set__x(0.04).set__y(-0.04),
    geometry_msgs::msg::Point().set__x(0.04).set__y(0.04),
    geometry_msgs::msg::Point().set__x(-0.04).set__y(0.04),
    geometry_msgs::msg::Point().set__x(-0.04).set__y(-0.04)});
  const Eigen::Vector3d start(1.05, 1.05, 0.0);
  const Eigen::Vector2d velocity(1.0, 0.0);
  EXPECT_TRUE(checker.checkRecoveryMotion(start, 0.0, velocity, 0.5));
  map->setCell(12u, 10u, 0.0, 2u, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_TRUE(checker.checkPose(start, 0.0));
  EXPECT_TRUE(checker.checkPose(Eigen::Vector3d(1.55, 1.05, 0.0), 0.0));
  EXPECT_FALSE(checker.checkRecoveryMotion(start, 0.0, velocity, 0.5));
  Eigen::Vector2d alternative = velocity;
  EXPECT_TRUE(checker.selectRecoveryMotion(start, 0.0, alternative, 0.5));
  EXPECT_GT((alternative - velocity).norm(), 0.01);
  EXPECT_TRUE(checker.checkRecoveryMotion(start, 0.0, alternative, 0.5));
  map->setCell(10u, 10u, 0.0, 3u, nav2_costmap_2d::LETHAL_OBSTACLE);
  alternative = velocity;
  EXPECT_FALSE(checker.selectRecoveryMotion(start, 0.0, alternative, 0.5));
  EXPECT_FALSE(checker.checkRecoveryMotion(start, 0.0, Eigen::Vector2d::Zero(), 0.5));
}

TEST(MincoSnapshot, DistinguishesInflationFromObstaclesAndUnknown)
{
  auto raw = std::make_shared<FakeGridQuery>(30u, 30u);
  auto prior = std::make_shared<FakeGridQuery>(30u, 30u);
  prior->setCell(20u, 20u, 0.0, 1u, nav2_costmap_2d::LETHAL_OBSTACLE);
  prior->setCell(10u, 10u, 1.0, 1u, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  prior->setCell(11u, 10u, 1.0, 1u, nav2_costmap_2d::NO_INFORMATION);
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  minco_planner::FrameAwareRogQuery query(
    raw, nullptr, "map", "map", clock, rclcpp::get_logger("static_inflation_test"), prior);
  const auto inflated = query.query(Eigen::Vector3d(1.05, 1.05, 0.0));
  const auto unknown = query.query(Eigen::Vector3d(1.15, 1.05, 0.0));
  const auto obstacle = query.query(Eigen::Vector3d(2.05, 2.05, 0.0));
  ASSERT_TRUE(inflated.ok);
  EXPECT_GT(inflated.distance, 0.0);
  ASSERT_TRUE(unknown.ok);
  EXPECT_LT(unknown.distance, 0.0);
  ASSERT_TRUE(obstacle.ok);
  EXPECT_LT(obstacle.distance, 0.0);
}

}  // namespace
