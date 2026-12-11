#include "minco_core/components/trajectory_safety_checker.hpp"

#include "data_structure/base/trajectory.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace minco_planner {
namespace {

bool pointInFootprint(
  const geometry_msgs::msg::Point & point, const nav2_costmap_2d::Footprint & footprint)
{
  bool inside = false;
  for (size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const bool crosses = ((footprint[i].y > point.y) != (footprint[j].y > point.y)) &&
      (point.x < (footprint[j].x - footprint[i].x) * (point.y - footprint[i].y) /
      (footprint[j].y - footprint[i].y) + footprint[i].x);
    if (crosses) {
      inside = !inside;
    }
  }
  return inside;
}

}  // namespace

void TrajectorySafetyChecker::configure(
  double safe_dist, double sample_dt, rclcpp::Clock::SharedPtr clock, rclcpp::Logger logger)
{
  safe_dist_ = safe_dist;
  sample_dt_ = sample_dt > 1e-6 ? sample_dt : 0.05;
  clock_ = std::move(clock);
  logger_ = logger;
}

void TrajectorySafetyChecker::setQuery(std::shared_ptr<rog_map::MapQueryInterface> dynamic_query)
{
  dynamic_query_ = std::move(dynamic_query);
}

bool TrajectorySafetyChecker::ensureQueryAvailable() const
{
  if (dynamic_query_) {
    return true;
  }
  RCLCPP_ERROR_THROTTLE(logger_,
    *clock_,
    1000,
    "[MincoPlanner] ROGMap dynamic query is unavailable for trajectory safety check.");
  return false;
}

void TrajectorySafetyChecker::setFootprint(const nav2_costmap_2d::Footprint & footprint)
{
  std::lock_guard<std::mutex> lock(footprint_mutex_);
  footprint_.clear();
  footprint_radius_ = 0.0;
  if (footprint.size() < 3) {
    return;
  }
  for (const auto & point : footprint) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      return;
    }
  }
  footprint_ = footprint;
  for (const auto & point : footprint_) {
    footprint_radius_ = std::max(footprint_radius_, std::hypot(point.x, point.y));
  }
}

void TrajectorySafetyChecker::setFootprintRequired(bool required)
{
  std::lock_guard<std::mutex> lock(footprint_mutex_);
  footprint_required_ = required;
}

bool TrajectorySafetyChecker::checkClearance(
  const Eigen::Vector3d & pos, double clearance, bool reject_inscribed) const
{
  if (!ensureQueryAvailable() || !pos.allFinite() || !std::isfinite(clearance)) {
    return false;
  }

  unsigned int mx = 0;
  unsigned int my = 0;
  if (!dynamic_query_->worldToMap(pos.x(), pos.y(), mx, my)) {
    return false;
  }
  const unsigned char cost = dynamic_query_->value(mx, my);
  if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
      (reject_inscribed && cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)) {
    return false;
  }
  const auto query = dynamic_query_->query(pos);
  if (!query.ok) {
    RCLCPP_WARN_THROTTLE(logger_,
      *clock_,
      1000,
      "[MincoPlanner] Trajectory safety query failed: %s",
      rog_map::queryStatusName(query.status));
    return false;
  }
  return std::isfinite(query.distance) && query.distance > clearance;
}

bool TrajectorySafetyChecker::checkPoint(const Eigen::Vector3d & pos) const
{
  return checkClearance(pos, safe_dist_, true);
}

bool TrajectorySafetyChecker::checkPose(const Eigen::Vector3d & pos, double yaw, double margin) const
{
  nav2_costmap_2d::Footprint footprint;
  double footprint_radius = 0.0;
  bool footprint_required = false;
  {
    std::lock_guard<std::mutex> lock(footprint_mutex_);
    footprint = footprint_;
    footprint_radius = footprint_radius_;
    footprint_required = footprint_required_;
  }
  if (!std::isfinite(yaw) || !std::isfinite(margin) || margin < 0.0) {
    return false;
  }
  if (footprint.size() < 3) {
    return footprint_required ? false : checkClearance(pos, std::max(safe_dist_, margin), true);
  }
  if (safe_dist_ >= footprint_radius + margin && checkPoint(pos)) {
    return true;
  }
  if (!ensureQueryAvailable()) {
    return false;
  }

  const double resolution = dynamic_query_->resolution();
  if (!std::isfinite(resolution) || resolution <= 1e-6) {
    return false;
  }
  const double clearance = margin;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  const auto toWorld = [&](const geometry_msgs::msg::Point & point) {
    return Eigen::Vector3d(
      pos.x() + point.x * cos_yaw - point.y * sin_yaw,
      pos.y() + point.x * sin_yaw + point.y * cos_yaw,
      pos.z());
  };

  if (!checkClearance(pos, clearance, false)) {
    return false;
  }

  const double sample_step = 0.5 * resolution;
  for (size_t i = 0; i < footprint.size(); ++i) {
    const auto & start = footprint[i];
    const auto & end = footprint[(i + 1) % footprint.size()];
    const double edge_length = std::hypot(end.x - start.x, end.y - start.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(edge_length / sample_step)));
    for (int step = 0; step < steps; ++step) {
      const double ratio = static_cast<double>(step) / steps;
      geometry_msgs::msg::Point point;
      point.x = start.x + ratio * (end.x - start.x);
      point.y = start.y + ratio * (end.y - start.y);
      if (!checkClearance(toWorld(point), clearance, false)) {
        return false;
      }
    }
  }

  double min_x = footprint[0].x;
  double max_x = footprint[0].x;
  double min_y = footprint[0].y;
  double max_y = footprint[0].y;
  for (const auto & point : footprint) {
    min_x = std::min(min_x, point.x);
    max_x = std::max(max_x, point.x);
    min_y = std::min(min_y, point.y);
    max_y = std::max(max_y, point.y);
  }
  const int x_steps = std::max(1, static_cast<int>(std::ceil((max_x - min_x) / sample_step)));
  const int y_steps = std::max(1, static_cast<int>(std::ceil((max_y - min_y) / sample_step)));
  for (int x_step = 0; x_step <= x_steps; ++x_step) {
    for (int y_step = 0; y_step <= y_steps; ++y_step) {
      geometry_msgs::msg::Point point;
      point.x = min_x + (max_x - min_x) * static_cast<double>(x_step) / x_steps;
      point.y = min_y + (max_y - min_y) * static_cast<double>(y_step) / y_steps;
      if (pointInFootprint(point, footprint) && !checkClearance(toWorld(point), clearance, false)) {
        return false;
      }
    }
  }
  return true;
}

bool TrajectorySafetyChecker::checkRecoveryMotion(const Eigen::Vector3d & pos, double yaw,
  const Eigen::Vector2d & velocity, double duration) const
{
  if (!pos.allFinite() || !velocity.allFinite() || !std::isfinite(yaw) ||
      !std::isfinite(duration) || duration <= 0.0 || velocity.norm() < 1e-6) {
    return false;
  }
  Eigen::MatrixXd position_coefficients = Eigen::MatrixXd::Zero(3, 6);
  position_coefficients.col(5) = pos;
  position_coefficients(0, 4) = velocity.x();
  position_coefficients(1, 4) = velocity.y();
  traj_opt::Trajectory position_traj;
  position_traj.emplace_back(duration, position_coefficients);
  Eigen::MatrixXd yaw_coefficients = Eigen::MatrixXd::Zero(3, 6);
  yaw_coefficients(0, 5) = yaw;
  traj_opt::Trajectory yaw_traj;
  yaw_traj.emplace_back(duration, yaw_coefficients);
  return checkTrajectory(position_traj, yaw_traj);
}

bool TrajectorySafetyChecker::selectRecoveryMotion(const Eigen::Vector3d & pos, double yaw,
  Eigen::Vector2d & velocity, double duration) const
{
  if (!velocity.allFinite() || velocity.norm() < 1e-6 || !checkPose(pos, yaw)) {
    return false;
  }
  const Eigen::Vector2d original = velocity;
  for (int step = 0; step <= 18; ++step) {
    for (int sign : {1, -1}) {
      if ((step == 0 || step == 18) && sign == -1) {
        continue;
      }
      const Eigen::Vector2d candidate = Eigen::Rotation2Dd(sign * step * M_PI / 18.0) * original;
      if (checkRecoveryMotion(pos, yaw, candidate, duration)) {
        velocity = candidate;
        return true;
      }
    }
  }
  return false;
}

bool TrajectorySafetyChecker::getIntervalCount(
  const traj_opt::Trajectory & traj, const traj_opt::Trajectory * yaw_traj,
  int & interval_count) const
{
  if (!ensureQueryAvailable() || traj.empty()) {
    return false;
  }

  const double dur = traj.getTotalDuration();
  if (!std::isfinite(dur) || dur <= 1e-9) {
    return false;
  }

  const double resolution = dynamic_query_->resolution();
  double max_velocity = traj.getMaxVelRate();
  if (!std::isfinite(resolution) || resolution <= 1e-6 ||
      !std::isfinite(max_velocity) || max_velocity < 0.0) {
    return false;
  }

  if (yaw_traj) {
    if (yaw_traj->empty()) {
      return false;
    }
    const double yaw_dur = yaw_traj->getTotalDuration();
    const double yaw_rate = yaw_traj->getMaxVelRate();
    if (!std::isfinite(yaw_dur) || std::abs(yaw_dur - dur) > 1e-6 ||
        !std::isfinite(yaw_rate) || yaw_rate < 0.0) {
      return false;
    }
    std::lock_guard<std::mutex> lock(footprint_mutex_);
    if (footprint_.size() >= 3) {
      max_velocity += footprint_radius_ * yaw_rate;
    }
  }

  const double spatial_dt = max_velocity > 1e-6 ? 0.5 * resolution / max_velocity : sample_dt_;
  const double effective_dt = std::min(sample_dt_, spatial_dt);
  if (!std::isfinite(effective_dt) || effective_dt <= 0.0) {
    return false;
  }

  const double required_intervals = std::ceil(dur / effective_dt);
  if (!std::isfinite(required_intervals) ||
      required_intervals > static_cast<double>(std::numeric_limits<int>::max())) {
    return false;
  }
  interval_count = std::max(1, static_cast<int>(required_intervals));
  return true;
}

bool TrajectorySafetyChecker::findCollisionInterval(
  const traj_opt::Trajectory & traj, double & last_safe_time, double & first_invalid_time) const
{
  last_safe_time = std::numeric_limits<double>::quiet_NaN();
  first_invalid_time = std::numeric_limits<double>::quiet_NaN();

  int interval_count = 0;
  if (!getIntervalCount(traj, nullptr, interval_count)) {
    return false;
  }

  const double dur = traj.getTotalDuration();
  for (int i = 0; i <= interval_count; ++i) {
    const double t = dur * static_cast<double>(i) / static_cast<double>(interval_count);
    if (!checkPoint(traj.getPos(t))) {
      first_invalid_time = t;
      return true;
    }
    last_safe_time = t;
  }
  return false;
}

bool TrajectorySafetyChecker::findCollisionInterval(
  const traj_opt::Trajectory & traj, const traj_opt::Trajectory & yaw_traj,
  double & last_safe_time, double & first_invalid_time) const
{
  last_safe_time = std::numeric_limits<double>::quiet_NaN();
  first_invalid_time = std::numeric_limits<double>::quiet_NaN();

  int interval_count = 0;
  if (!getIntervalCount(traj, &yaw_traj, interval_count)) {
    return false;
  }

  const double dur = traj.getTotalDuration();
  for (int i = 0; i <= interval_count; ++i) {
    const double t = dur * static_cast<double>(i) / static_cast<double>(interval_count);
    if (!checkPose(traj.getPos(t), yaw_traj.getPos(t)(0))) {
      first_invalid_time = t;
      return true;
    }
    last_safe_time = t;
  }
  return false;
}

bool TrajectorySafetyChecker::checkTrajectory(const traj_opt::Trajectory & traj) const
{
  int interval_count = 0;
  if (!getIntervalCount(traj, nullptr, interval_count)) {
    return false;
  }

  double last_safe_time = 0.0;
  double first_invalid_time = 0.0;
  return !findCollisionInterval(traj, last_safe_time, first_invalid_time);
}

bool TrajectorySafetyChecker::checkTrajectory(
  const traj_opt::Trajectory & traj, const traj_opt::Trajectory & yaw_traj) const
{
  int interval_count = 0;
  if (!getIntervalCount(traj, &yaw_traj, interval_count)) {
    return false;
  }

  double last_safe_time = 0.0;
  double first_invalid_time = 0.0;
  return !findCollisionInterval(traj, yaw_traj, last_safe_time, first_invalid_time);
}

double TrajectorySafetyChecker::getDistance(const Eigen::Vector3d & pos) const
{
  if (!dynamic_query_) {
    return 0.0;
  }
  double dist = 0.0;
  Eigen::Vector3d grad = Eigen::Vector3d::Zero();
  const auto query = dynamic_query_->query(pos);
  dist = query.distance;
  grad = query.gradient;
  (void)grad;
  return query.ok ? dist : std::numeric_limits<double>::quiet_NaN();
}

bool TrajectorySafetyChecker::projectOutOfObstacle(Eigen::Vector3d & pos, double margin) const
{
  if (!dynamic_query_) {
    return false;
  }
  double esdf_dist = 0.0;
  Eigen::Vector3d esdf_grad = Eigen::Vector3d::Zero();
  const auto query = dynamic_query_->query(pos);
  if (!query.ok) {
    return false;
  }
  esdf_dist = query.distance;
  esdf_grad = query.gradient;
  if (esdf_dist < 0.0 && esdf_grad.norm() > 1e-6) {
    pos += (margin - esdf_dist) * esdf_grad.normalized();
    return true;
  }
  return false;
}

}  // namespace minco_planner
