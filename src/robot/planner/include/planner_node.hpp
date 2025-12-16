#ifndef PLANNER_NODE_HPP_
#define PLANNER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <vector>
#include <mutex>
#include <queue>
#include <unordered_map>

// 2D grid index
struct CellIndex {
  int x;
  int y;
  CellIndex(int xx, int yy) : x(xx), y(yy) {}
  CellIndex() : x(0), y(0) {}
  bool operator==(const CellIndex &other) const { return x == other.x && y == other.y; }
};

struct CellIndexHash { std::size_t operator()(const CellIndex &idx) const { return std::hash<int>()(idx.x) ^ (std::hash<int>()(idx.y) << 1); } };

struct AStarNode {
  CellIndex index;
  double f_score;
  AStarNode(CellIndex idx, double f) : index(idx), f_score(f) {}
};

struct CompareF { bool operator()(const AStarNode &a, const AStarNode &b) { return a.f_score > b.f_score; } };

class PlannerNode : public rclcpp::Node {
public:
  PlannerNode();

private:
  enum class State { WAITING_FOR_GOAL, WAITING_FOR_ROBOT_TO_REACH_GOAL };
  State state_ = State::WAITING_FOR_GOAL;

  // ROS interfaces
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Data
  nav_msgs::msg::OccupancyGrid current_map_;
  bool have_map_ = false;
  bool map_updated_ = false;

  geometry_msgs::msg::PointStamped goal_;
  bool goal_received_ = false;

  geometry_msgs::msg::Pose robot_pose_;

  // Parameters
  double goal_tolerance_ = 0.5; // meters
  double replan_interval_ = 1.0; // seconds

  // Helpers
  bool worldToGrid(const nav_msgs::msg::OccupancyGrid &grid, double wx, double wy, int &gx, int &gy);
  bool gridToWorld(const nav_msgs::msg::OccupancyGrid &grid, int gx, int gy, double &wx, double &wy);
  void planPath();
  bool goalReached();

  // Callbacks
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void timerCallback();
};

#endif
#ifndef PLANNER_NODE_HPP_
#define PLANNER_NODE_HPP_

#include "rclcpp/rclcpp.hpp"

#include "planner_core.hpp"

class PlannerNode : public rclcpp::Node {
  public:
    PlannerNode();

  private:
    robot::PlannerCore planner_;
};

#endif 
