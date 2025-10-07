#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "nav_msgs/msg/odometry.hpp"
#include <deque>
#include <vector>

namespace robot {

struct CellIndex {
    int x;
    int y;
    CellIndex() : x(0), y(0) {}
    CellIndex(int _x, int _y) : x(_x), y(_y) {}
    bool operator==(const CellIndex &o) const { return x == o.x && y == o.y; }
};

struct CellIndexHash {
    std::size_t operator()(const CellIndex &c) const noexcept {
        return (static_cast<std::size_t>(c.x) << 32) ^ static_cast<std::size_t>(c.y);
    }
};

class PlannerCore {
public:
    PlannerCore(const rclcpp::Logger &logger);

    nav_msgs::msg::Path planPath(
        const nav_msgs::msg::OccupancyGrid &map,
        const geometry_msgs::msg::Pose &start,
        const geometry_msgs::msg::PointStamped &goal);

private:
    const rclcpp::Logger logger_;

    // TEB-like band helpers
    void initBand(const nav_msgs::msg::OccupancyGrid &map,
                  const geometry_msgs::msg::Pose &start,
                  const geometry_msgs::msg::PointStamped &goal,
                  std::vector<geometry_msgs::msg::PoseStamped> &band,
                  int num_initial_poses = 20);

    void optimizeBand(const nav_msgs::msg::OccupancyGrid &map,
                      std::vector<geometry_msgs::msg::PoseStamped> &band);

    // gradients / costs
    void computeSmoothnessGradient(const std::vector<geometry_msgs::msg::PoseStamped> &band,
                                   int i,
                                   double &gx, double &gy);

    void computeObstacleGradient(const nav_msgs::msg::OccupancyGrid &map,
                                 const geometry_msgs::msg::PoseStamped &pose,
                                 double &gx, double &gy,
                                 double obstacle_influence = 0.6, double max_cost_dist = 1.5);

    bool worldToMapIndex(const nav_msgs::msg::OccupancyGrid &map, double wx, double wy, int &mx, int &my);
    bool isOccupiedNearby(const nav_msgs::msg::OccupancyGrid &map, int mx, int my, int radius = 1);

    // parameters (tunable)
    int max_iterations_ = 150;
    double smoothness_weight_ = 0.4;
    double obstacle_weight_ = 2.0;
    double step_size_ = 0.15; // gradient descent step

    std::vector<float> sdf_; // same size as map.data, distance in meters (positive = free distance, 0 or negative = occupied)
    int sdf_width_ = 0;
    int sdf_height_ = 0;
    double sdf_resolution_ = 0.0;
    geometry_msgs::msg::Pose sdf_origin_;

    // compute SDF from occupancy grid (call when map updates)
    void computeSDF(const nav_msgs::msg::OccupancyGrid &map);

    // query SDF: returns distance (meters) and gradient (dx, dy) in world frame
    float querySDF(const nav_msgs::msg::OccupancyGrid &map, double wx, double wy, double &grad_x, double &grad_y, bool &valid);
};
} // namespace robot
