#include <chrono>
#include <memory>
#include <cmath>
#include <algorithm>
#include <limits>
#include <functional>
 
#include "costmap_node.hpp"
 
CostmapNode::CostmapNode() : Node("costmap"), costmap_(robot::CostmapCore(this->get_logger())) {
  // Initialize the constructs and their parameters
  string_pub_ = this->create_publisher<std_msgs::msg::String>("/test_topic", 10);
  timer_ = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&CostmapNode::publishMessage, this));

  // initialize grid origin to center of the map
  origin_x_ = -static_cast<double>(width_) * resolution_ / 2.0;
  origin_y_ = -static_cast<double>(height_) * resolution_ / 2.0;

  // initialize grid storage
  grid_data_.assign(width_ * height_, 0);

  // Publisher for occupancy grid
  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", 10);

  // Subscription to lidar scans
  lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/lidar",
    10,
    std::bind(&CostmapNode::laserCallback, this, std::placeholders::_1)
  );
}
 
// Define the timer to publish a message every 500ms
void CostmapNode::publishMessage() {
  auto message = std_msgs::msg::String();
  message.data = "Hello, ROS 2!";
  RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", message.data.c_str());
  string_pub_->publish(message);
}

void CostmapNode::laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(grid_mutex_);

  // reset grid to free (0) each scan; alternatively this could be persistent
  std::fill(grid_data_.begin(), grid_data_.end(), 0);

  const double angle_min = msg->angle_min;
  const double angle_inc = msg->angle_increment;

  // compute robot origin in grid coordinates
  int r_gx = 0, r_gy = 0;
  worldToGrid(0.0, 0.0, r_gx, r_gy);

  for (size_t i = 0; i < msg->ranges.size(); ++i) {
    double r = static_cast<double>(msg->ranges[i]);
    if (!std::isfinite(r)) continue;
    if (r < msg->range_min || r > msg->range_max) continue;

    double angle = angle_min + static_cast<double>(i) * angle_inc;
    double wx = r * std::cos(angle);
    double wy = r * std::sin(angle);

    int gx, gy;
    if (worldToGrid(wx, wy, gx, gy)) {
      // Raytrace from robot cell to endpoint cell using Bresenham's algorithm
      int x0 = r_gx;
      int y0 = r_gy;
      int x1 = gx;
      int y1 = gy;

      int dx = std::abs(x1 - x0);
      int dy = std::abs(y1 - y0);
      int sx = (x0 < x1) ? 1 : -1;
      int sy = (y0 < y1) ? 1 : -1;
      int err = dx - dy;

      int x = x0;
      int y = y0;
      // iterate until we reach the endpoint
      while (true) {
        // mark free space along the ray (0)
        size_t idx = static_cast<size_t>(y) * width_ + static_cast<size_t>(x);
        grid_data_[idx] = 0;
        if (x == x1 && y == y1) break;
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x += sx; }
        if (e2 < dx) { err += dx; y += sy; }
      }

      // mark endpoint as occupied
      size_t eidx = static_cast<size_t>(gy) * width_ + static_cast<size_t>(gx);
      grid_data_[eidx] = static_cast<int8_t>(std::max<int>(grid_data_[eidx], 100));
    }
  }

  // Inflate obstacles to produce costs
  inflateObstacles();

  // Publish occupancy grid
  publishCostmap(this->now());
}

bool CostmapNode::worldToGrid(double wx, double wy, int &gx, int &gy) {
  double rel_x = wx - origin_x_;
  double rel_y = wy - origin_y_;
  int ix = static_cast<int>(std::floor(rel_x / resolution_));
  int iy = static_cast<int>(std::floor(rel_y / resolution_));
  if (ix < 0 || ix >= static_cast<int>(width_) || iy < 0 || iy >= static_cast<int>(height_)) {
    return false;
  }
  gx = ix;
  gy = iy;
  return true;
}

void CostmapNode::inflateObstacles() {
  // Make a copy to write inflated values into
  std::vector<int8_t> new_grid = grid_data_;

  int inflation_cells = static_cast<int>(std::ceil(inflation_radius_ / resolution_));

  for (int y = 0; y < static_cast<int>(height_); ++y) {
    for (int x = 0; x < static_cast<int>(width_); ++x) {
      size_t idx = static_cast<size_t>(y) * width_ + static_cast<size_t>(x);
      if (grid_data_[idx] >= 100) {
        // inflate around this occupied cell
        for (int dy = -inflation_cells; dy <= inflation_cells; ++dy) {
          for (int dx = -inflation_cells; dx <= inflation_cells; ++dx) {
            int nx = x + dx;
            int ny = y + dy;
            if (nx < 0 || nx >= static_cast<int>(width_) || ny < 0 || ny >= static_cast<int>(height_)) continue;
            double dist = std::sqrt((dx * resolution_) * (dx * resolution_) + (dy * resolution_) * (dy * resolution_));
            if (dist > inflation_radius_) continue;
            int cost = static_cast<int>(std::round(static_cast<double>(max_cost_) * (1.0 - (dist / inflation_radius_))));
            size_t nidx = static_cast<size_t>(ny) * width_ + static_cast<size_t>(nx);
            if (cost > new_grid[nidx]) new_grid[nidx] = static_cast<int8_t>(std::min(cost, max_cost_));
          }
        }
      }
    }
  }

  grid_data_.swap(new_grid);
}

void CostmapNode::publishCostmap(const rclcpp::Time &stamp) {
  nav_msgs::msg::OccupancyGrid msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = "map";

  msg.info.resolution = resolution_;
  msg.info.width = width_;
  msg.info.height = height_;
  msg.info.origin.position.x = origin_x_;
  msg.info.origin.position.y = origin_y_;
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.x = 0.0;
  msg.info.origin.orientation.y = 0.0;
  msg.info.origin.orientation.z = 0.0;
  msg.info.origin.orientation.w = 1.0;

  // Copy grid_data_ into msg.data
  msg.data.resize(grid_data_.size());
  for (size_t i = 0; i < grid_data_.size(); ++i) {
    // nav_msgs uses int8 for occupancy: -1 unknown, 0 free, [1,100] occupancy
    msg.data[i] = grid_data_[i];
  }

  costmap_pub_->publish(msg);
}
 
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}