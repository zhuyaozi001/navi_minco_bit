#include "minco_core/components/map_query_adapters.hpp"

#include "tf2/time.h"
#include "rog_map/esdf_utils.hpp"
#include "rog_map/query_adapter.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace minco_planner {

namespace {

Eigen::Vector3d transformPoint(const geometry_msgs::msg::TransformStamped & tf, const Eigen::Vector3d & p)
{
  const auto & q_msg = tf.transform.rotation;
  const Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  const Eigen::Vector3d t(
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
  return q * p + t;
}

Eigen::Vector3d rotateVector(const geometry_msgs::msg::TransformStamped & tf, const Eigen::Vector3d & v)
{
  const auto & q_msg = tf.transform.rotation;
  const Eigen::Quaterniond q(q_msg.w, q_msg.x, q_msg.y, q_msg.z);
  return q * v;
}

bool isLethalCost(const unsigned char cost)
{
  return cost == nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

}  // namespace

Nav2CostmapQuery::Nav2CostmapQuery(nav2_costmap_2d::Costmap2D * costmap, bool build_distance_field)
: costmap_(costmap), build_distance_field_(build_distance_field)
{
}

bool Nav2CostmapQuery::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  return costmap_ && costmap_->worldToMap(wx, wy, mx, my);
}

void Nav2CostmapQuery::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  if (!costmap_) {
    wx = 0.0;
    wy = 0.0;
    return;
  }
  costmap_->mapToWorld(mx, my, wx, wy);
}

unsigned int Nav2CostmapQuery::sizeX() const
{
  return costmap_ ? costmap_->getSizeInCellsX() : 0U;
}
unsigned int Nav2CostmapQuery::sizeY() const
{
  return costmap_ ? costmap_->getSizeInCellsY() : 0U;
}
double Nav2CostmapQuery::resolution() const
{
  return costmap_ ? costmap_->getResolution() : 0.0;
}
double Nav2CostmapQuery::originX() const
{
  return costmap_ ? costmap_->getOriginX() : 0.0;
}
double Nav2CostmapQuery::originY() const
{
  return costmap_ ? costmap_->getOriginY() : 0.0;
}

uint8_t Nav2CostmapQuery::value(unsigned int mx, unsigned int my) const
{
  if (!isValid(mx, my)) {
    return nav2_costmap_2d::LETHAL_OBSTACLE;
  }
  return costmap_->getCost(mx, my);
}

const unsigned char * Nav2CostmapQuery::values() const
{
  return costmap_ ? costmap_->getCharMap() : nullptr;
}

bool Nav2CostmapQuery::copyValues(std::vector<unsigned char> & out) const
{
  const auto * data = values();
  const size_t count = static_cast<size_t>(sizeX()) * static_cast<size_t>(sizeY());
  if (!data || count == 0U) {
    out.clear();
    return false;
  }
  out.assign(data, data + count);
  return true;
}

bool Nav2CostmapQuery::isValid(unsigned int mx, unsigned int my) const
{
  return costmap_ && mx < sizeX() && my < sizeY();
}

bool Nav2CostmapQuery::isFree(unsigned int mx, unsigned int my) const
{
  if (!isValid(mx, my)) {
    return false;
  }
  const auto cost = costmap_->getCost(mx, my);
  return cost != nav2_costmap_2d::NO_INFORMATION && cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

bool Nav2CostmapQuery::evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const
{
  const auto result = query(pos);
  dist = result.distance;
  grad = result.gradient;
  return result.ok;
}

rog_map::QueryResult Nav2CostmapQuery::query(const Eigen::Vector3d & pos) const
{
  rog_map::QueryResult result;
  if (!pos.allFinite()) {
    result.status = rog_map::QueryStatus::NONFINITE_INPUT;
    return result;
  }
  if (build_distance_field_) {
    std::call_once(distance_field_once_, [this]() {
      std::vector<unsigned char> costs;
      if (!copyValues(costs)) {
        return;
      }
      std::vector<uint8_t> mask(costs.size(), 1U);
      for (size_t i = 0; i < costs.size(); ++i) {
        if (costs[i] == nav2_costmap_2d::LETHAL_OBSTACLE) {
          mask[i] = 0U;
        }
      }
      std::vector<double> dist_sq;
      rog_map::ESDFUtils::computeEDT2D(
        static_cast<int>(sizeX()), static_cast<int>(sizeY()), mask, dist_sq);
      distance_field_.resize(costs.size());
      for (size_t i = 0; i < costs.size(); ++i) {
        distance_field_[i] = static_cast<float>(std::sqrt(dist_sq[i]) * resolution());
      }
    });
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!worldToMap(pos.x(), pos.y(), mx, my)) {
    result.status = rog_map::QueryStatus::OUT_OF_MAP;
    return result;
  }
  const auto cost = value(mx, my);
  result.ok = true;
  result.status = rog_map::QueryStatus::OK;
  result.distance = isLethalCost(cost) ? -1.0 : resolution();
  if (build_distance_field_) {
    const size_t index = static_cast<size_t>(my) * sizeX() + mx;
    if (index >= distance_field_.size()) {
      result.ok = false;
      result.status = rog_map::QueryStatus::SNAPSHOT_INVALID;
      return result;
    }
    result.distance = distance_field_[index];
  }
  result.gradient = Eigen::Vector3d::Zero();
  return result;
}

FrameAwareRogQuery::FrameAwareRogQuery(std::shared_ptr<rog_map::MapQueryInterface> raw,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::string planning_frame,
  std::string rog_frame,
  rclcpp::Clock::SharedPtr clock,
  rclcpp::Logger logger,
  std::shared_ptr<rog_map::MapQueryInterface> static_map,
  bool static_nonfree_fail_closed)
: raw_(std::move(raw)), static_map_(std::move(static_map)), tf_(std::move(tf)),
  planning_frame_(std::move(planning_frame)), rog_frame_(std::move(rog_frame)),
  clock_(std::move(clock)), logger_(logger), static_nonfree_fail_closed_(static_nonfree_fail_closed)
{
}

bool FrameAwareRogQuery::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  if (!raw_) {
    return false;
  }
  Eigen::Vector3d p(wx, wy, 0.0);
  if (!transformPlanningToRog(p, p)) {
    return false;
  }
  return raw_->worldToMap(p.x(), p.y(), mx, my);
}

void FrameAwareRogQuery::mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  wx = 0.0;
  wy = 0.0;
  if (!raw_) {
    return;
  }
  double rwx = 0.0;
  double rwy = 0.0;
  raw_->mapToWorld(mx, my, rwx, rwy);
  Eigen::Vector3d p(rwx, rwy, 0.0);
  if (!transformRogToPlanning(p, p)) {
    return;
  }
  wx = p.x();
  wy = p.y();
}

unsigned int FrameAwareRogQuery::sizeX() const
{
  return raw_ ? raw_->sizeX() : 0U;
}
unsigned int FrameAwareRogQuery::sizeY() const
{
  return raw_ ? raw_->sizeY() : 0U;
}
double FrameAwareRogQuery::resolution() const
{
  return raw_ ? raw_->resolution() : 0.0;
}
double FrameAwareRogQuery::originX() const
{
  return raw_ ? raw_->originX() : 0.0;
}
double FrameAwareRogQuery::originY() const
{
  return raw_ ? raw_->originY() : 0.0;
}

uint8_t FrameAwareRogQuery::value(unsigned int mx, unsigned int my) const
{
  return raw_ ? raw_->value(mx, my) : nav2_costmap_2d::LETHAL_OBSTACLE;
}

const unsigned char * FrameAwareRogQuery::values() const
{
  return raw_ ? raw_->values() : nullptr;
}

bool FrameAwareRogQuery::copyValues(std::vector<unsigned char> & out) const
{
  return raw_ && raw_->copyValues(out);
}

bool FrameAwareRogQuery::isValid(unsigned int mx, unsigned int my) const
{
  return raw_ && raw_->isValid(mx, my);
}

bool FrameAwareRogQuery::isFree(unsigned int mx, unsigned int my) const
{
  return raw_ && raw_->isFree(mx, my);
}

bool FrameAwareRogQuery::evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const
{
  const auto result = query(pos);
  dist = result.distance;
  grad = result.gradient;
  return result.ok;
}

void FrameAwareRogQuery::buildStaticDistance() const
{
  static_distance_.clear();
  if (!static_map_ || static_map_->sizeX() == 0U || static_map_->sizeY() == 0U ||
      !std::isfinite(static_map_->resolution()) || static_map_->resolution() <= 0.0) {
    return;
  }
  std::vector<unsigned char> costs;
  if (!static_map_->copyValues(costs)) {
    return;
  }
  const int width = static_cast<int>(static_map_->sizeX());
  const int height = static_cast<int>(static_map_->sizeY());
  const double resolution = static_map_->resolution();
  std::vector<uint8_t> mask(costs.size(), 1U);
  std::vector<uint8_t> inverse_mask(costs.size(), 0U);
  size_t obstacle_count = 0U;
  for (size_t i = 0; i < costs.size(); ++i) {
    if (costs[i] == nav2_costmap_2d::LETHAL_OBSTACLE) {
      mask[i] = 0U;
      inverse_mask[i] = 1U;
      ++obstacle_count;
    }
  }
  if (obstacle_count == 0U) {
    return;
  }

  std::vector<double> dist_sq_pos;
  std::vector<double> dist_sq_neg;
  rog_map::ESDFUtils::computeEDT2D(width, height, mask, dist_sq_pos);
  rog_map::ESDFUtils::computeEDT2D(width, height, inverse_mask, dist_sq_neg);
  static_distance_.resize(costs.size());
  const double far_distance = static_cast<double>(width + height) * resolution;
  for (size_t i = 0; i < costs.size(); ++i) {
    const double raw = mask[i] == 1U
      ? (dist_sq_pos[i] >= 1.0e19 ? far_distance : std::sqrt(dist_sq_pos[i]) * resolution)
      : (dist_sq_neg[i] >= 1.0e19 ? -far_distance : -std::sqrt(dist_sq_neg[i]) * resolution);
    static_distance_[i] = static_cast<float>(raw);
  }
  RCLCPP_WARN(logger_, "[MincoPlanner] static signed EDT built: cells=%zu nonfree=%zu",
    costs.size(), obstacle_count);
}

bool FrameAwareRogQuery::staticDistance(
  const Eigen::Vector3d & pos, double & distance, Eigen::Vector3d & outward_gradient) const
{
  if (!static_map_ || static_distance_.empty()) {
    return false;
  }
  unsigned int mx = 0U;
  unsigned int my = 0U;
  if (!static_map_->worldToMap(pos.x(), pos.y(), mx, my)) {
    return false;
  }
  const int width = static_cast<int>(static_map_->sizeX());
  const int height = static_cast<int>(static_map_->sizeY());
  const double resolution = static_map_->resolution();
  auto at = [&](int col, int row) {
    return static_distance_[static_cast<size_t>(row) * static_cast<size_t>(width) +
      static_cast<size_t>(col)];
  };
  const double px = (pos.x() - static_map_->originX()) / resolution - 0.5;
  const double py = (pos.y() - static_map_->originY()) / resolution - 0.5;
  const int ix = static_cast<int>(std::floor(px));
  const int iy = static_cast<int>(std::floor(py));
  if (ix < 0 || iy < 0 || ix + 1 >= width || iy + 1 >= height) {
    distance = at(static_cast<int>(mx), static_cast<int>(my));
    outward_gradient.setZero();
    return std::isfinite(distance);
  }
  const double fx = px - ix;
  const double fy = py - iy;
  const double d00 = at(ix, iy);
  const double d10 = at(ix + 1, iy);
  const double d01 = at(ix, iy + 1);
  const double d11 = at(ix + 1, iy + 1);
  const double lerp_y0 = (1.0 - fx) * d00 + fx * d10;
  const double lerp_y1 = (1.0 - fx) * d01 + fx * d11;
  distance = (1.0 - fy) * lerp_y0 + fy * lerp_y1;
  outward_gradient = Eigen::Vector3d(
    ((1.0 - fy) * (d10 - d00) + fy * (d11 - d01)) / resolution,
    ((1.0 - fx) * (d01 - d00) + fx * (d11 - d10)) / resolution,
    0.0);
  return std::isfinite(distance) && outward_gradient.allFinite();
}

bool FrameAwareRogQuery::pinSnapshot()
{
  use_pinned_tf_ = false;
  pinned_raw_.reset();
  const auto live_query = std::dynamic_pointer_cast<rog_map::QueryAdapter>(raw_);
  if (!live_query) {
    return false;
  }
  const auto snapshot = live_query->snapshot();
  if (!snapshot) {
    return false;
  }
  auto pinned_query = std::make_shared<rog_map::QueryAdapter>();
  pinned_query->update(snapshot, nullptr);

  geometry_msgs::msg::TransformStamped planning_to_rog;
  geometry_msgs::msg::TransformStamped rog_to_planning;
  if (planning_frame_ != rog_frame_) {
    if (!tf_) {
      return false;
    }
    try {
      planning_to_rog = tf_->lookupTransform(rog_frame_, planning_frame_, tf2::TimePointZero);
      rog_to_planning = tf_->lookupTransform(planning_frame_, rog_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(logger_,
        *clock_,
        2000,
        "[MincoPlanner] Failed to pin TF %s <-> %s for MINCO: %s",
        planning_frame_.c_str(),
        rog_frame_.c_str(),
        ex.what());
      return false;
    }
  }

  pinned_raw_ = std::move(pinned_query);
  planning_to_rog_tf_ = planning_to_rog;
  rog_to_planning_tf_ = rog_to_planning;
  use_pinned_tf_ = true;
  return true;
}

rog_map::QueryResult FrameAwareRogQuery::query(const Eigen::Vector3d & pos) const
{
  rog_map::QueryResult result;
  if (!pos.allFinite()) {
    result.status = rog_map::QueryStatus::NONFINITE_INPUT;
    return result;
  }
  if (!raw_) {
    result.status = rog_map::QueryStatus::SNAPSHOT_INVALID;
    return result;
  }
  if (static_map_) {
    std::call_once(static_distance_once_, [this]() { buildStaticDistance(); });
  }
  Eigen::Vector3d rog_pos = pos;
  if (!transformPlanningToRog(pos, rog_pos)) {
    result.status = rog_map::QueryStatus::TF_FAILED;
    return result;
  }
  result = (use_pinned_tf_ ? pinned_raw_ : raw_)->query(rog_pos);
  if (result.status == rog_map::QueryStatus::OUT_OF_MAP && static_map_) {
    double static_distance = 0.0;
    Eigen::Vector3d static_gradient = Eigen::Vector3d::Zero();
    result.ok = true;
    result.status = rog_map::QueryStatus::OK;
    if (staticDistance(pos, static_distance, static_gradient)) {
      result.distance = static_distance;
      result.gradient = static_gradient;
    } else {
      result.distance = -1.0;
      result.gradient = Eigen::Vector3d::Zero();
    }
  }
  if (!result.ok) {
    return result;
  }
  Eigen::Vector3d planning_grad = Eigen::Vector3d::Zero();
  if (rotateRogToPlanning(result.gradient, planning_grad)) {
    result.gradient = planning_grad;
  }
  if (!std::isfinite(result.distance) || !result.gradient.allFinite()) {
    result.ok = false;
    result.status = rog_map::QueryStatus::NONFINITE_OUTPUT;
    return result;
  }
  if (!static_map_) {
    return result;
  }
  if (static_distance_.empty()) {
    result.ok = false;
    result.status = rog_map::QueryStatus::SNAPSHOT_INVALID;
    return result;
  }
  if (static_nonfree_fail_closed_) {
    unsigned int mx = 0U;
    unsigned int my = 0U;
    if (static_map_->worldToMap(pos.x(), pos.y(), mx, my) && !static_map_->isFree(mx, my) &&
        static_map_->value(mx, my) != nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
      // Inscribed cells already include the robot radius. The caller applies
      // its own clearance or footprint; treating these as obstacles doubles it.
      result.distance = -1.0;
      result.gradient = Eigen::Vector3d::Zero();
      return result;
    }
  }
  double static_distance = 0.0;
  Eigen::Vector3d static_gradient = Eigen::Vector3d::Zero();
  if (staticDistance(pos, static_distance, static_gradient) && static_distance < result.distance) {
    result.distance = static_distance;
    result.gradient = static_gradient;
  }
  return result;
}

bool FrameAwareRogQuery::transformPlanningToRog(const Eigen::Vector3d & in, Eigen::Vector3d & out) const
{
  if (planning_frame_ == rog_frame_) {
    out = in;
    return true;
  }
  if (use_pinned_tf_) {
    out = transformPoint(planning_to_rog_tf_, in);
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const auto tf = tf_->lookupTransform(rog_frame_, planning_frame_, tf2::TimePointZero);
    out = transformPoint(tf, in);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_,
      *clock_,
      2000,
      "[MincoPlanner] TF %s -> %s failed for ROGMap dynamic query: %s",
      planning_frame_.c_str(),
      rog_frame_.c_str(),
      ex.what());
    return false;
  }
}

bool FrameAwareRogQuery::transformRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const
{
  if (planning_frame_ == rog_frame_) {
    out = in;
    return true;
  }
  if (use_pinned_tf_) {
    out = transformPoint(rog_to_planning_tf_, in);
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const auto tf = tf_->lookupTransform(planning_frame_, rog_frame_, tf2::TimePointZero);
    out = transformPoint(tf, in);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_,
      *clock_,
      2000,
      "[MincoPlanner] TF %s -> %s failed for ROGMap dynamic query: %s",
      rog_frame_.c_str(),
      planning_frame_.c_str(),
      ex.what());
    return false;
  }
}

bool FrameAwareRogQuery::rotateRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const
{
  if (planning_frame_ == rog_frame_) {
    out = in;
    return true;
  }
  if (use_pinned_tf_) {
    out = rotateVector(rog_to_planning_tf_, in);
    return true;
  }
  if (!tf_) {
    return false;
  }
  try {
    const auto tf = tf_->lookupTransform(planning_frame_, rog_frame_, tf2::TimePointZero);
    out = rotateVector(tf, in);
    return true;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

}  // namespace minco_planner
