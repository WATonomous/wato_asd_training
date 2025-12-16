#include "map_memory_node.hpp"
#include <cmath>
#include <algorithm>

MapMemoryNode::MapMemoryNode()
  : Node("map_memory"), core_(robot::MapMemoryCore(this->get_logger()))
{
  // Subscriptions
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/costmap", 10, std::bind(&MapMemoryNode::costmapCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&MapMemoryNode::odomCallback, this, std::placeholders::_1));

  // Publisher
  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

  // Timer to limit updates
  timer_ = this->create_wall_timer(std::chrono::duration<double>(update_timer_period_),
    std::bind(&MapMemoryNode::timerCallback, this));

  RCLCPP_INFO(this->get_logger(), "MapMemoryNode started");
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  latest_costmap_ = *msg;
  have_costmap_ = true;
  // initialize global map parameters on first costmap
  if (!global_initialized_) {
    initializeGlobalMapFromCostmap(latest_costmap_);
  }
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  current_x_ = msg->pose.pose.position.x;
  current_y_ = msg->pose.pose.position.y;
  have_odom_ = true;
}

void MapMemoryNode::timerCallback() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_costmap_ || !have_odom_) return;

  double dx = current_x_ - last_update_x_;
  double dy = current_y_ - last_update_y_;
  double dist = std::sqrt(dx*dx + dy*dy);

  if (!have_last_update_ || dist >= update_distance_threshold_) {
    // integrate
    integrateCostmapIntoGlobal(latest_costmap_);
    publishGlobalMap();
    last_update_x_ = current_x_;
    last_update_y_ = current_y_;
    have_last_update_ = true;
  }
}

void MapMemoryNode::initializeGlobalMapFromCostmap(const nav_msgs::msg::OccupancyGrid &costmap) {
  // adopt the costmap resolution for global map
  global_resolution_ = costmap.info.resolution > 0.0 ? costmap.info.resolution : global_resolution_;

  // choose a reasonable global size (meters -> cells)
  // default global map spans roughly global_width_ * resolution in x and y
  global_grid_.assign(global_width_ * global_height_, static_cast<int8_t>(-1));

  // center global origin around the incoming costmap origin
  global_origin_x_ = costmap.info.origin.position.x - (static_cast<double>(global_width_) * global_resolution_) / 2.0;
  global_origin_y_ = costmap.info.origin.position.y - (static_cast<double>(global_height_) * global_resolution_) / 2.0;

  global_initialized_ = true;
  RCLCPP_INFO(this->get_logger(), "Global map initialized: res=%.3f width=%u height=%u", global_resolution_, global_width_, global_height_);
  // Publish an initial empty global map so other nodes (planner) can start planning immediately
  publishGlobalMap();
}

void MapMemoryNode::integrateCostmapIntoGlobal(const nav_msgs::msg::OccupancyGrid &costmap) {
  if (!global_initialized_) return;

  unsigned int local_w = costmap.info.width;
  unsigned int local_h = costmap.info.height;
  double local_res = costmap.info.resolution;

  // assume local_res matches global_resolution_; if not, we convert using world coordinates

  for (unsigned int ly = 0; ly < local_h; ++ly) {
    for (unsigned int lx = 0; lx < local_w; ++lx) {
      size_t lidx = static_cast<size_t>(ly) * local_w + lx;
      int8_t val = costmap.data[lidx];
      // If local cell is unknown, skip it and keep the previous global value.
      // If local cell is known (occupied or free), overwrite the global map cell.
      if (val == -1) continue; // unknown -> preserve existing global cell

      // compute world coordinates of this local cell (use cell center)
      double wx = costmap.info.origin.position.x + (static_cast<double>(lx) + 0.5) * local_res;
      double wy = costmap.info.origin.position.y + (static_cast<double>(ly) + 0.5) * local_res;

      // convert to global grid indices
      int gx = static_cast<int>(std::floor((wx - global_origin_x_) / global_resolution_));
      int gy = static_cast<int>(std::floor((wy - global_origin_y_) / global_resolution_));

      if (gx < 0 || gx >= static_cast<int>(global_width_) || gy < 0 || gy >= static_cast<int>(global_height_)) continue;
      size_t gidx = static_cast<size_t>(gy) * global_width_ + static_cast<size_t>(gx);

      // Merge: linear fusion policy (simple overwrite for known cells)
      // Known cell values (0 free, 100 occupied) replace whatever was previously stored.
      global_grid_[gidx] = val;
    }
  }

  RCLCPP_INFO(this->get_logger(), "Integrated costmap into global map at robot pos (%.2f, %.2f)", current_x_, current_y_);
}

void MapMemoryNode::publishGlobalMap() {
  if (!global_initialized_) return;

  nav_msgs::msg::OccupancyGrid msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = "map";

  msg.info.resolution = global_resolution_;
  msg.info.width = global_width_;
  msg.info.height = global_height_;
  msg.info.origin.position.x = global_origin_x_;
  msg.info.origin.position.y = global_origin_y_;
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.w = 1.0;

  msg.data = global_grid_;

  map_pub_->publish(msg);
  RCLCPP_INFO(this->get_logger(), "Published global map");
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
