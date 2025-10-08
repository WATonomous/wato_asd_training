#include "control_core.hpp"

namespace robot
{

ControlCore::ControlCore(const rclcpp::Logger& logger) 
  : logger_(logger), lookahead_distance_(1.0), linear_speed_(1.0) {}

void ControlCore::processPath(const nav_msgs::msg::Path::SharedPtr msg) {
    current_path_ = msg;
}

void ControlCore::processOdometry(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_odometry_ = msg;
}

geometry_msgs::msg::Twist ControlCore::generateCommand() {
    geometry_msgs::msg::Twist cmd_vel;

    if (!current_path_ || !current_odometry_) {
        return cmd_vel;
    }

    double robot_x = current_odometry_->pose.pose.position.x;
    double robot_y = current_odometry_->pose.pose.position.y;
    double yaw = extractYaw(current_odometry_->pose.pose.orientation);

    size_t nearest_idx;
    double lateral_error = findLateralError(robot_x, robot_y, nearest_idx);
    if (nearest_idx >= current_path_->poses.size() - 1) {
        RCLCPP_INFO(logger_, "ControlCore: reached path end");
        return cmd_vel;
    }

    const auto& p1 = current_path_->poses[nearest_idx].pose.position;
    const auto& p2 = current_path_->poses[nearest_idx + 1].pose.position;
    double path_heading = std::atan2(p2.y - p1.y, p2.x - p1.x);

    double heading_error = normalizeAngle(path_heading - yaw);

    double v = linear_speed_;
    double k = 1.5; // gain
    double delta = heading_error + std::atan2(k * lateral_error, v + 1e-6);

    // limit angular velocity
    double max_omega = 1.5;
    double omega = std::clamp(delta, -max_omega, max_omega);

    cmd_vel.linear.x = linear_speed_;
    cmd_vel.angular.z = omega;

    return cmd_vel;
}

double ControlCore::findLateralError(double robot_x, double robot_y, size_t& nearest_idx) {
    double min_dist = std::numeric_limits<double>::max();
    nearest_idx = 0;

    for (size_t i = 0; i < current_path_->poses.size(); ++i) {
        const auto& p = current_path_->poses[i].pose.position;
        double dist = computeDistance(robot_x, robot_y, p.x, p.y);
        if (dist < min_dist) {
            min_dist = dist;
            nearest_idx = i;
        }
    }

    // Signed error: positive if robot is left of path, negative if right
    if (nearest_idx < current_path_->poses.size() - 1) {
        const auto& p1 = current_path_->poses[nearest_idx].pose.position;
        const auto& p2 = current_path_->poses[nearest_idx + 1].pose.position;
        double dx = p2.x - p1.x;
        double dy = p2.y - p1.y;
        double sign = ((robot_x - p1.x) * dy - (robot_y - p1.y) * dx) > 0 ? 1.0 : -1.0;
        return sign * min_dist;
    }

    return min_dist;
}

double ControlCore::normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

double ControlCore::computeDistance(double x1, double y1, double x2, double y2) {
    return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
}

double ControlCore::extractYaw(const geometry_msgs::msg::Quaternion &quat) {
    double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
    double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

}  