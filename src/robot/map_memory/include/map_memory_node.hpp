#ifndef MAP_MEMORY_NODE_HPP_
#define MAP_MEMORY_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "map_memory_core.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <vector>
#include <mutex>

class MapMemoryNode : public rclcpp::Node {
public:
  MapMemoryNode();

private:
  // Core helper
  robot::MapMemoryCore core_;

  // ROS interfaces
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Latest received local costmap
  nav_msgs::msg::OccupancyGrid latest_costmap_;
  bool have_costmap_ = false;

  // Robot pose tracking
  double current_x_ = 0.0;
  double current_y_ = 0.0;
  bool have_odom_ = false;

  double last_update_x_ = 0.0;
  double last_update_y_ = 0.0;
  bool have_last_update_ = false;

  // Global map
  std::vector<int8_t> global_grid_;
  double global_resolution_ = 0.1;
  unsigned int global_width_ = 1000;
  unsigned int global_height_ = 1000;
  double global_origin_x_ = 0.0;
  double global_origin_y_ = 0.0;
  bool global_initialized_ = false;

  // Parameters
  double update_distance_threshold_ = 5.0; // meters (fuse when robot moved this distance)
  double update_timer_period_ = 1.0; // seconds

  // Synchronization
  std::mutex mutex_;

  // Callbacks
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void timerCallback();

  // Helpers
  void initializeGlobalMapFromCostmap(const nav_msgs::msg::OccupancyGrid &costmap);
  void integrateCostmapIntoGlobal(const nav_msgs::msg::OccupancyGrid &costmap);
  void publishGlobalMap();
};

#endif
#ifndef MAP_MEMORY_NODE_HPP_
#define MAP_MEMORY_NODE_HPP_

#include "rclcpp/rclcpp.hpp"

#include "map_memory_core.hpp"

class MapMemoryNode : public rclcpp::Node {
  public:
    MapMemoryNode();

  private:
    robot::MapMemoryCore map_memory_;
};

#endif 
