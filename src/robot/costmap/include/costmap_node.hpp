#ifndef COSTMAP_NODE_HPP_
#define COSTMAP_NODE_HPP_
 
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
 
#include "costmap_core.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <vector>
#include <mutex>
 
class CostmapNode : public rclcpp::Node {
  public:
    CostmapNode();
    
    // Place callback function here
    void publishMessage();

    // New: laser scan callback will process incoming scans
    void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
 
  private:
    robot::CostmapCore costmap_;
    // Place these constructs here
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr string_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // New: lidar subscription and costmap publisher
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;

    // Costmap parameters
    double resolution_ = 0.1; // meters per cell
    unsigned int width_ = 200; // cells
    unsigned int height_ = 200; // cells
    double origin_x_ = 0.0; // meters (world frame origin of grid)
    double origin_y_ = 0.0; // meters

    // Inflation parameters
    double inflation_radius_ = 1.0; // meters
    int max_cost_ = 100;

    // Grid storage in row-major (y * width + x)
    std::vector<int8_t> grid_data_;
    std::mutex grid_mutex_;

    // Helpers
    bool worldToGrid(double wx, double wy, int &gx, int &gy);
    void inflateObstacles();
    void publishCostmap(const rclcpp::Time &stamp);
};
 
#endif 