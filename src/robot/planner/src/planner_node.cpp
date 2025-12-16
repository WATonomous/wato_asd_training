#include "planner_node.hpp"
#include <cmath>
#include <limits>
#include <algorithm>

PlannerNode::PlannerNode()
  : Node("planner_node")
{
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10, std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));

  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);

  timer_ = this->create_wall_timer(std::chrono::duration<double>(replan_interval_),
    std::bind(&PlannerNode::timerCallback, this));

  RCLCPP_INFO(this->get_logger(), "PlannerNode started");
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  current_map_ = *msg;
  have_map_ = true;
  map_updated_ = true;
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL && goal_received_) {
    planPath();
  }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
  goal_ = *msg;
  goal_received_ = true;
  state_ = State::WAITING_FOR_ROBOT_TO_REACH_GOAL;
  planPath();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  robot_pose_ = msg->pose.pose;
}

void PlannerNode::timerCallback() {
  if (state_ == State::WAITING_FOR_ROBOT_TO_REACH_GOAL) {
    if (goalReached()) {
      RCLCPP_INFO(this->get_logger(), "Goal reached!");
      state_ = State::WAITING_FOR_GOAL;
      goal_received_ = false;
      return;
    }

    // Replan periodically or when map updates
    if (map_updated_ && have_map_) {
      planPath();
      map_updated_ = false;
    } else {
      planPath();
    }
  }
}

bool PlannerNode::goalReached() {
  if (!goal_received_) return false;
  double dx = goal_.point.x - robot_pose_.position.x;
  double dy = goal_.point.y - robot_pose_.position.y;
  return std::sqrt(dx*dx + dy*dy) < goal_tolerance_;
}

bool PlannerNode::worldToGrid(const nav_msgs::msg::OccupancyGrid &grid, double wx, double wy, int &gx, int &gy) {
  double ox = grid.info.origin.position.x;
  double oy = grid.info.origin.position.y;
  double res = grid.info.resolution;
  int ix = static_cast<int>(std::floor((wx - ox) / res));
  int iy = static_cast<int>(std::floor((wy - oy) / res));
  if (ix < 0 || ix >= static_cast<int>(grid.info.width) || iy < 0 || iy >= static_cast<int>(grid.info.height)) return false;
  gx = ix; gy = iy; return true;
}

bool PlannerNode::gridToWorld(const nav_msgs::msg::OccupancyGrid &grid, int gx, int gy, double &wx, double &wy) {
  double ox = grid.info.origin.position.x;
  double oy = grid.info.origin.position.y;
  double res = grid.info.resolution;
  if (gx < 0 || gx >= static_cast<int>(grid.info.width) || gy < 0 || gy >= static_cast<int>(grid.info.height)) return false;
  wx = ox + (static_cast<double>(gx) + 0.5) * res;
  wy = oy + (static_cast<double>(gy) + 0.5) * res;
  return true;
}

void PlannerNode::planPath() {
  if (!have_map_ || !goal_received_) {
    RCLCPP_WARN(this->get_logger(), "Cannot plan path: missing map or goal");
    return;
  }

  int start_gx, start_gy, goal_gx, goal_gy;
  if (!worldToGrid(current_map_, robot_pose_.position.x, robot_pose_.position.y, start_gx, start_gy)) {
    RCLCPP_WARN(this->get_logger(), "Robot pose outside map bounds, cannot plan");
    return;
  }
  if (!worldToGrid(current_map_, goal_.point.x, goal_.point.y, goal_gx, goal_gy)) {
    RCLCPP_WARN(this->get_logger(), "Goal outside map bounds, cannot plan");
    return;
  }

  const int width = static_cast<int>(current_map_.info.width);
  const int height = static_cast<int>(current_map_.info.height);
  const double res = current_map_.info.resolution;

  const auto index = [&](int x, int y) { return y * width + x; };

  const double INF = std::numeric_limits<double>::infinity();
  std::vector<double> g_score(width * height, INF);
  std::vector<int> came_from(width * height, -1);
  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;

  auto heuristic = [&](int x, int y) {
    double dx = (x - goal_gx) * res;
    double dy = (y - goal_gy) * res;
    return std::sqrt(dx*dx + dy*dy);
  };

  int sidx = index(start_gx, start_gy);
  g_score[sidx] = 0.0;
  open_set.emplace(CellIndex(start_gx, start_gy), heuristic(start_gx, start_gy));

  std::vector<int> neighbor_dx = {1, -1, 0, 0};
  std::vector<int> neighbor_dy = {0, 0, 1, -1};

  int goal_idx = index(goal_gx, goal_gy);
  bool found = false;

  auto is_obstacle = [&](int x, int y) {
    int idx = index(x, y);
    int8_t v = current_map_.data[idx];
    // treat values >=50 as obstacles; unknown (-1) is treated as free
    return (v >= 50);
  };

  while (!open_set.empty()) {
    AStarNode node = open_set.top(); open_set.pop();
    int cx = node.index.x;
    int cy = node.index.y;
    int cidx = index(cx, cy);
    if (cidx == goal_idx) { found = true; break; }

    for (size_t k = 0; k < neighbor_dx.size(); ++k) {
      int nx = cx + neighbor_dx[k];
      int ny = cy + neighbor_dy[k];
      if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
      if (is_obstacle(nx, ny)) continue;
      int nidx = index(nx, ny);
      double tentative_g = g_score[cidx] + res; // cost to move one cell
      if (tentative_g < g_score[nidx]) {
        g_score[nidx] = tentative_g;
        came_from[nidx] = cidx;
        double f = tentative_g + heuristic(nx, ny);
        open_set.emplace(CellIndex(nx, ny), f);
      }
    }
  }

  nav_msgs::msg::Path path;
  path.header.stamp = this->now();
  path.header.frame_id = current_map_.header.frame_id.empty() ? std::string("map") : current_map_.header.frame_id;

  if (!found) {
    RCLCPP_WARN(this->get_logger(), "A*: no path found to goal");
    path_pub_->publish(path);
    return;
  }

  // reconstruct path
  std::vector<int> rev;
  int cur = goal_idx;
  while (cur != -1 && cur != sidx) {
    rev.push_back(cur);
    cur = came_from[cur];
  }
  rev.push_back(sidx);

  // convert to PoseStamped
  for (auto it = rev.rbegin(); it != rev.rend(); ++it) {
    int idxv = *it;
    int gx = idxv % width;
    int gy = idxv / width;
    double wx, wy;
    gridToWorld(current_map_, gx, gy, wx, wy);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  path_pub_->publish(path);
  RCLCPP_INFO(this->get_logger(), "Published path with %zu poses", path.poses.size());
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}

