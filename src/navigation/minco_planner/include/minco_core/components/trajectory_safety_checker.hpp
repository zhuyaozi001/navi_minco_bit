#ifndef MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
#define MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_

#include "minco_core/header.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"

namespace minco_planner {

class TrajectorySafetyChecker
{
public:
  void configure(
    double safe_dist, double sample_dt, rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger);
  void setQuery(std::shared_ptr<rog_map::MapQueryInterface> dynamic_query);
  void setFootprint(const nav2_costmap_2d::Footprint & footprint);
  void setFootprintRequired(bool required);

  bool checkPoint(const Eigen::Vector3d & pos) const;
  bool checkPose(const Eigen::Vector3d & pos, double yaw, double margin = 0.0) const;
  bool checkRecoveryMotion(const Eigen::Vector3d & pos, double yaw,
    const Eigen::Vector2d & velocity, double duration) const;
  bool selectRecoveryMotion(const Eigen::Vector3d & pos, double yaw,
    Eigen::Vector2d & velocity, double duration) const;
  bool checkTrajectory(const traj_opt::Trajectory & traj) const;
  bool checkTrajectory(
    const traj_opt::Trajectory & traj, const traj_opt::Trajectory & yaw_traj) const;
  bool findCollisionInterval(
    const traj_opt::Trajectory & traj, double & last_safe_time, double & first_invalid_time) const;
  bool findCollisionInterval(
    const traj_opt::Trajectory & traj, const traj_opt::Trajectory & yaw_traj,
    double & last_safe_time, double & first_invalid_time) const;
  double getDistance(const Eigen::Vector3d & pos) const;
  bool projectOutOfObstacle(Eigen::Vector3d & pos, double margin) const;

private:
  bool ensureQueryAvailable() const;
  bool checkClearance(
    const Eigen::Vector3d & pos, double clearance, bool reject_inscribed) const;
  bool getIntervalCount(
    const traj_opt::Trajectory & traj, const traj_opt::Trajectory * yaw_traj,
    int & interval_count) const;

  std::shared_ptr<rog_map::MapQueryInterface> dynamic_query_;
  mutable std::mutex footprint_mutex_;
  nav2_costmap_2d::Footprint footprint_;
  double footprint_radius_{0.0};
  bool footprint_required_{false};
  double safe_dist_{0.0};
  double sample_dt_{0.05};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("TrajectorySafetyChecker")};
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__TRAJECTORY_SAFETY_CHECKER_HPP_
