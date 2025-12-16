#include "control_node.hpp"
#include <cmath>

PurePursuitController::PurePursuitController()
  : Node("pure_pursuit_controller")
{
  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    "/path", 10, std::bind(&PurePursuitController::pathCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&PurePursuitController::odomCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  control_timer_ = this->create_wall_timer(period, std::bind(&PurePursuitController::controlLoop, this));

  RCLCPP_INFO(this->get_logger(), "PurePursuitController started (lookahead=%.2f m)", lookahead_distance_);
}

void PurePursuitController::pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  current_path_ = msg;
}

void PurePursuitController::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  robot_odom_ = msg;
}

void PurePursuitController::controlLoop() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!current_path_ || !robot_odom_) return;

  // Check if the path has poses
  if (current_path_->poses.empty()) return;

  // If final goal is within tolerance, stop
  const auto &goal_pose = current_path_->poses.back().pose.position;
  double dxg = goal_pose.x - robot_odom_->pose.pose.position.x;
  double dyg = goal_pose.y - robot_odom_->pose.pose.position.y;
  double goal_dist = std::sqrt(dxg*dxg + dyg*dyg);
  if (goal_dist < goal_tolerance_) {
    geometry_msgs::msg::Twist stop_msg;
    cmd_vel_pub_->publish(stop_msg);
    return;
  }

  auto lookahead = findLookaheadPoint();
  if (!lookahead) return;

  auto cmd = computeVelocity(*lookahead);
  cmd_vel_pub_->publish(cmd);
}

std::optional<geometry_msgs::msg::PoseStamped> PurePursuitController::findLookaheadPoint() {
  if (!current_path_ || current_path_->poses.empty() || !robot_odom_) return std::nullopt;

  double rx = robot_odom_->pose.pose.position.x;
  double ry = robot_odom_->pose.pose.position.y;
  double yaw = extractYaw(robot_odom_->pose.pose.orientation);

  // Search along path for first point at least lookahead_distance away
  for (const auto &pose_stamped : current_path_->poses) {
    double px = pose_stamped.pose.position.x;
    double py = pose_stamped.pose.position.y;
    double dx = px - rx;
    double dy = py - ry;
    double dist = std::sqrt(dx*dx + dy*dy);
    if (dist >= lookahead_distance_) {
      return pose_stamped;
    }
  }

  // If none found, return the last pose as the lookahead (close to goal)
  return current_path_->poses.back();
}

geometry_msgs::msg::Twist PurePursuitController::computeVelocity(const geometry_msgs::msg::PoseStamped &target) {
  geometry_msgs::msg::Twist cmd;
  if (!robot_odom_) return cmd;

  double rx = robot_odom_->pose.pose.position.x;
  double ry = robot_odom_->pose.pose.position.y;
  double yaw = extractYaw(robot_odom_->pose.pose.orientation);

  double tx = target.pose.position.x;
  double ty = target.pose.position.y;

  // Transform target to robot frame (world -> robot)
  double dx = tx - rx;
  double dy = ty - ry;
  double x_r =  std::cos(yaw) * dx + std::sin(yaw) * dy;
  double y_r = -std::sin(yaw) * dx + std::cos(yaw) * dy;

  // If lookahead point is behind the robot, rotate in place toward it
  if (x_r < 0.01) {
    cmd.linear.x = 0.0;
    double angle_to_target = std::atan2(y_r, x_r);
    cmd.angular.z = std::clamp(angle_to_target * 1.0, -max_angular_speed_, max_angular_speed_);
    return cmd;
  }

  // Pure pursuit curvature
  double L = lookahead_distance_;
  double curvature = 2.0 * y_r / (L * L);
  double angular = linear_speed_ * curvature;
  angular = std::clamp(angular, -max_angular_speed_, max_angular_speed_);

  cmd.linear.x = linear_speed_;
  cmd.angular.z = angular;
  return cmd;
}

double PurePursuitController::computeDistance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
  double dx = a.x - b.x;
  double dy = a.y - b.y;
  return std::sqrt(dx*dx + dy*dy);
}

double PurePursuitController::extractYaw(const geometry_msgs::msg::Quaternion &quat) {
  // yaw (z) from quaternion
  double x = quat.x;
  double y = quat.y;
  double z = quat.z;
  double w = quat.w;
  double siny_cosp = 2.0 * (w * z + x * y);
  double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PurePursuitController>());
  rclcpp::shutdown();
  return 0;
}

