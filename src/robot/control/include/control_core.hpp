#ifndef CONTROL_CORE_HPP_
#define CONTROL_CORE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace robot
{

struct TrajPose {
    double x;
    double y;
    double theta;
    double t; // timestamp (relative) for the pose in the band
};

class ControlCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    ControlCore(const rclcpp::Logger& logger);

    void processPath(const nav_msgs::msg::Path::SharedPtr msg);
    void processOdometry(const nav_msgs::msg::Odometry::SharedPtr msg);

    geometry_msgs::msg::Twist generateCommand(const nav_msgs::msg::OccupancyGrid &map);
  
  private:
    rclcpp::Logger logger_;

    nav_msgs::msg::Path::SharedPtr current_path_;
    nav_msgs::msg::Odometry::SharedPtr current_odometry_;

    // Control parameters (example values)
    double max_linear_speed_;
    double max_angular_speed_;
    double horizon_distance_;
    size_t num_poses_;
    size_t desired_linear_speed_;
    double obstacle_inflation_;
    size_t optimize_iters_;
    double odom_time_;

    std::vector<TrajPose> initializeBandFromPath();

    // Helper functions for calculation
    void optimizeBand(std::vector<TrajPose>& band, const nav_msgs::msg::OccupancyGrid &map);
    bool nearestObstacle(double x, double y, double &ox, double &oy, double &dist, const nav_msgs::msg::OccupancyGrid &map);
    std::pair<double,double> nearestPointOnPath(double x, double y);
    geometry_msgs::msg::Twist commandFromBand(const std::vector<TrajPose>& band);
    double extractYaw(const geometry_msgs::msg::Quaternion &quat);
};

} 

#endif 