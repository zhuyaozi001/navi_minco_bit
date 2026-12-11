#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include "yastar.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace tdt_yastar_planner {
class YAstarPlanner : public nav2_core::GlobalPlanner {
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string,
                 std::shared_ptr<tf2_ros::Buffer>,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    node_ = parent.lock(); map_ = map;
    if (!node_ || !map_) throw std::runtime_error("missing node or costmap");
  }
  void activate() override {}
  void deactivate() override {}
  void cleanup() override { map_.reset(); node_.reset(); }
  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped & start,
                                  const geometry_msgs::msg::PoseStamped & goal) override {
    nav_msgs::msg::Path out; out.header.frame_id = map_->getGlobalFrameID();
    out.header.stamp = node_->now();
    if (start.header.frame_id != out.header.frame_id || goal.header.frame_id != out.header.frame_id) return out;
    auto * grid = map_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*grid->getMutex());
    const auto w = grid->getSizeInCellsX(), h = grid->getSizeInCellsY();
    unsigned int sx, sy, gx, gy;
    if (!w || !h || !grid->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy) ||
        !grid->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) return out;
    std::vector<unsigned char> cells(w*h);
    for (unsigned int y=0; y<h; ++y) for (unsigned int x=0; x<w; ++x)
      cells[y*w+x] = grid->getCost(x,y) >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ? 0 : 255;
    if (!cells[sy*w+sx] || !cells[gy*w+gx]) return out;
    YAstar engine(w,h,grid->getResolution(),grid->getOriginX(),grid->getOriginY());
    engine.setMap(w,h,cells.data()); engine.setCostField(1.0f, [](float d){return 0.5f/(0.1f+d);});
    engine.initCostMap();
    auto points = engine.search({float(start.pose.position.x),float(start.pose.position.y)},
                                {float(goal.pose.position.x),float(goal.pose.position.y)});
    if (points.empty() || (points.size()==1 && (sx!=gx || sy!=gy))) return out;
    unsigned int px=sx, py=sy;
    for (const auto & point : points) {
      unsigned int x,y;
      if (!grid->worldToMap(point.x()+grid->getResolution()*0.5, point.y()+grid->getResolution()*0.5,x,y) || !cells[y*w+x]) return nav_msgs::msg::Path();
      if (x!=px && y!=py && (!cells[py*w+x] || !cells[y*w+px])) return nav_msgs::msg::Path();
      geometry_msgs::msg::PoseStamped p; p.header=out.header; p.pose.orientation.w=1.0;
      grid->mapToWorld(x,y,p.pose.position.x,p.pose.position.y); out.poses.push_back(p); px=x; py=y;
    }
    if (px!=gx || py!=gy) return nav_msgs::msg::Path();
    if (out.poses.size()==1) out.poses.insert(out.poses.begin(),start);
    else out.poses.front()=start;
    out.poses.back()=goal;
    return out;
  }
 private:
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
};
}
PLUGINLIB_EXPORT_CLASS(tdt_yastar_planner::YAstarPlanner, nav2_core::GlobalPlanner)
