#ifndef MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_
#define MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_

#include "minco_core/header.hpp"

namespace minco_planner {

class Nav2CostmapQuery : public rog_map::MapQueryInterface
{
public:
  explicit Nav2CostmapQuery(nav2_costmap_2d::Costmap2D * costmap, bool build_distance_field = false);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override;
  unsigned int sizeY() const override;
  double resolution() const override;
  double originX() const override;
  double originY() const override;
  uint8_t value(unsigned int mx, unsigned int my) const override;
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;

private:
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  bool build_distance_field_{false};
  mutable std::once_flag distance_field_once_;
  mutable std::vector<float> distance_field_;
};

class FrameAwareRogQuery : public rog_map::MapQueryInterface
{
public:
  FrameAwareRogQuery(std::shared_ptr<rog_map::MapQueryInterface> raw,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::string planning_frame,
    std::string rog_frame,
    rclcpp::Clock::SharedPtr clock,
    rclcpp::Logger logger,
    std::shared_ptr<rog_map::MapQueryInterface> static_map = nullptr,
    bool static_nonfree_fail_closed = true);

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const override;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const override;
  unsigned int sizeX() const override;
  unsigned int sizeY() const override;
  double resolution() const override;
  double originX() const override;
  double originY() const override;
  uint8_t value(unsigned int mx, unsigned int my) const override;
  const unsigned char * values() const override;
  bool copyValues(std::vector<unsigned char> & out) const override;
  bool isValid(unsigned int mx, unsigned int my) const override;
  bool isFree(unsigned int mx, unsigned int my) const override;
  rog_map::QueryResult query(const Eigen::Vector3d & pos) const override;
  bool evaluate(const Eigen::Vector3d & pos, double & dist, Eigen::Vector3d & grad) const override;
  bool pinSnapshot();

private:
  bool transformPlanningToRog(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;
  bool transformRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;
  bool rotateRogToPlanning(const Eigen::Vector3d & in, Eigen::Vector3d & out) const;
  void buildStaticDistance() const;
  bool staticDistance(
    const Eigen::Vector3d & pos, double & distance, Eigen::Vector3d & outward_gradient) const;

  std::shared_ptr<rog_map::MapQueryInterface> raw_;
  std::shared_ptr<rog_map::MapQueryInterface> pinned_raw_;
  std::shared_ptr<rog_map::MapQueryInterface> static_map_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string planning_frame_;
  std::string rog_frame_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_;
  bool static_nonfree_fail_closed_{true};
  bool use_pinned_tf_{false};
  geometry_msgs::msg::TransformStamped planning_to_rog_tf_;
  geometry_msgs::msg::TransformStamped rog_to_planning_tf_;
  mutable std::once_flag static_distance_once_;
  mutable std::vector<float> static_distance_;
};

}  // namespace minco_planner

#endif  // MINCO_PLANNER__MAP_QUERY_ADAPTERS_HPP_
