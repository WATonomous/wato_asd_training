#include "control_core.hpp"

namespace robot
{

ControlCore::ControlCore(const rclcpp::Logger& logger)
: logger_(logger),
horizon_distance_(3.0), // meters forward to plan
num_poses_(15), // discrete points in band
max_linear_speed_(0.8),
max_angular_speed_(1.5),
desired_linear_speed_(0.5),
obstacle_inflation_(0.5),
optimize_iters_(30),
odom_time_(0.0)
{
}

void ControlCore::processPath(const nav_msgs::msg::Path::SharedPtr msg) {
    current_path_ = msg;
}

void ControlCore::processOdometry(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_odometry_ = msg;
    odom_time_ = rclcpp::Clock().now().seconds();
}

geometry_msgs::msg::Twist ControlCore::generateCommand(const nav_msgs::msg::OccupancyGrid &map) {
    geometry_msgs::msg::Twist cmd_vel;

    if (!current_path_ || !current_odometry_ || current_path_->poses.empty()) {
        return cmd_vel;
    }

    // 1) Build initial trajectory (timed elastic band) from current robot pose
    std::vector<TrajPose> band = initializeBandFromPath();
    if (band.empty()) return cmd_vel;

    // 2) Optimize the band with several simple cost terms
    optimizeBand(band, map);

    // 3) Convert first segment of the band into a velocity command
    cmd_vel = commandFromBand(band);
    return cmd_vel;
}

void ControlCore::optimizeBand(std::vector<TrajPose>& band, const nav_msgs::msg::OccupancyGrid &map) {
    if (band.size() < 3) return;

    const double w_smooth = 10.0; // weight for smoothness term
    const double w_path = 3.0; // weight for adherence to global path
    const double w_obs = 150.0; // weight for obstacle cost
    const double dt = 0.02;
    const double eps = 1e-6;

    for (int iter = 0; iter < optimize_iters_; ++iter) {
        // compute gradients for each non-fixed pose (keep pose 0 fixed to robot)
        std::vector<double> grad_x(band.size(), 0.0);
        std::vector<double> grad_y(band.size(), 0.0);

        // Smoothness: second derivative minimization
        for (size_t i = 1; i + 1 < band.size(); ++i) {
            double x_prev = band[i-1].x;
            double x = band[i].x;
            double x_next = band[i+1].x;
            double gx = 2.0*(x - x_prev) - 2.0*(x_next - x);

            double y_prev = band[i-1].y;
            double y = band[i].y;
            double y_next = band[i+1].y;
            double gy = 2.0*(y - y_prev) - 2.0*(y_next - y);

            grad_x[i] += w_smooth * gx;
            grad_y[i] += w_smooth * gy;
        }

        // Path adherence: attract each band pose towards nearest point on global path
        for (size_t i = 1; i < band.size(); ++i) {
            auto nearest = nearestPointOnPath(band[i].x, band[i].y);
            double nx = nearest.first;
            double ny = nearest.second;
            grad_x[i] += w_path * (band[i].x - nx);
            grad_y[i] += w_path * (band[i].y - ny);
        }

        // Obstacle repulsion: for each band pose, push away from nearby occupied cells
        for (size_t i = 1; i < band.size(); ++i) {
            double ox, oy, dist;
            if (nearestObstacle(band[i].x, band[i].y, ox, oy, dist, map)) {
                double inflation = obstacle_inflation_;
                if (dist < inflation && dist > 1e-6) {
                    double push = (inflation - dist) / (dist + 1e-6);
                    // unit vector from obstacle to pose
                    double ux = (band[i].x - ox) / dist;
                    double uy = (band[i].y - oy) / dist;
                    grad_x[i] += w_obs * push * ux;
                    grad_y[i] += w_obs * push * uy;
                }
            }
        }

        // Simple gradient descent step with adaptive step size
        double alpha = 1e-3; // step
        for (size_t i = 1; i < band.size(); ++i) {
            band[i].x -= alpha * grad_x[i];
            band[i].y -= alpha * grad_y[i];
            band[i].theta = std::atan2(band[std::min(i+1, band.size()-1)].y - band[i].y,
            band[std::min(i+1, band.size()-1)].x - band[i].x);
        }
    }
}

std::vector<TrajPose> ControlCore::initializeBandFromPath() {
    std::vector<TrajPose> band;
    double rx = current_odometry_->pose.pose.position.x;
    double ry = current_odometry_->pose.pose.position.y;
    double rtheta = extractYaw(current_odometry_->pose.pose.orientation);
    
    double accumulated = 0.0; // sample num_poses up to horizon along A* path

    band.reserve(num_poses_);
    TrajPose p0 { rx, ry, rtheta, 0.0 };
    band.push_back(p0);

    // track deltas
    double last_x = rx;
    double last_y = ry;
    double time_per_segment = horizon_distance_ / (desired_linear_speed_ * (num_poses_ - 1));

    size_t sampled = 1;
    for (size_t i = 0; i < current_path_->poses.size() && sampled < (size_t)num_poses_; ++i) {
        double px = current_path_->poses[i].pose.position.x;
        double py = current_path_->poses[i].pose.position.y;
        double seg = std::hypot(px - last_x, py - last_y);
        if (seg < 1e-3) continue;
        accumulated += seg;
        if (accumulated > horizon_distance_) break;

        double theta = std::atan2(py - last_y, px - last_x);
        TrajPose tp { px, py, theta, time_per_segment * sampled };
        band.push_back(tp);
        last_x = px; last_y = py;
        sampled++;
    }
    // if we sampled fewer than num_poses_, extend by repeating last point
    while (band.size() < (size_t)num_poses_) {
        TrajPose last = band.back();
        last.t += time_per_segment;
        band.push_back(last);
    }

    return band;
}

geometry_msgs::msg::Twist ControlCore::commandFromBand(const std::vector<TrajPose>& band) {
    geometry_msgs::msg::Twist cmd;
    if (band.size() < 2) return cmd;

    double rx = current_odometry_->pose.pose.position.x;
    double ry = current_odometry_->pose.pose.position.y;
    double rtheta = extractYaw(current_odometry_->pose.pose.orientation);

    // Target is the first *move-to* pose (index 1).
    const TrajPose& target = band[1];
    double dx = target.x - rx;
    double dy = target.y - ry;
    double rho = std::hypot(dx, dy);
    double alpha = std::atan2(dy, dx) - rtheta;
    // normalize alpha to [-pi, pi]
    while (alpha > M_PI) alpha -= 2.0*M_PI;
    while (alpha < -M_PI) alpha += 2.0*M_PI;

    double k_rho = 0.9;
    double k_alpha = 2.0;

    double v = k_rho * rho;
    double w = k_alpha * alpha;

    // limit
    if (v > max_linear_speed_) v = max_linear_speed_;
    if (v < -max_linear_speed_) v = -max_linear_speed_;
    if (w > max_angular_speed_) w = max_angular_speed_;
    if (w < -max_angular_speed_) w = -max_angular_speed_;

    // reduce linear speed when heading error large (to avoid slip)
    double heading_penalty = std::max(0.0, 1.0 - std::abs(alpha) / (M_PI/2.0));
    v *= heading_penalty;

    // respect desired forward velocity sign (optional: only forward)
    if (v < 0.0) v = 0.0;

    cmd.linear.x = v;
    cmd.angular.z = w;
    return cmd;
}

std::pair<double,double> ControlCore::nearestPointOnPath(double x, double y) {
    // brute-force nearest point on the provided global path
    double best_d = std::numeric_limits<double>::infinity();
    double bx = x, by = y;
    if (!current_path_) return {bx, by};

    for (size_t i = 0; i + 1 < current_path_->poses.size(); ++i) {
        double x1 = current_path_->poses[i].pose.position.x;
        double y1 = current_path_->poses[i].pose.position.y;
        double x2 = current_path_->poses[i+1].pose.position.x;
        double y2 = current_path_->poses[i+1].pose.position.y;

        // project point on segment
        double dx = x2 - x1;
        double dy = y2 - y1;
        double l2 = dx*dx + dy*dy;
        double t = 0.0;
        if (l2 > 1e-9) t = ((x - x1)*dx + (y - y1)*dy) / l2;
        t = std::max(0.0, std::min(1.0, t));
        double px = x1 + t*dx;
        double py = y1 + t*dy;
        double d = std::hypot(px - x, py - y);
        if (d < best_d) { best_d = d; bx = px; by = py; }
    }

    return {bx, by};
}

bool ControlCore::nearestObstacle(double x, double y, double &ox, double &oy, double &dist, const nav_msgs::msg::OccupancyGrid &map) {
    int width = map.info.width;
    int height = map.info.height;
    double origin_x = map.info.origin.position.x;
    double origin_y = map.info.origin.position.y;
    double res = map.info.resolution;

    // convert x,y to cell
    int cx = static_cast<int>(std::floor((x - origin_x) / res));
    int cy = static_cast<int>(std::floor((y - origin_y) / res));

    const int search_radius = static_cast<int>(std::ceil(obstacle_inflation_ / res)) + 2;
    double best_d = std::numeric_limits<double>::infinity();
    double bx = 0.0, by = 0.0;
    bool found = false;

    for (int dy = -search_radius; dy <= search_radius; ++dy) {
        for (int dx = -search_radius; dx <= search_radius; ++dx) {
            int nx = cx + dx;
            int ny = cy + dy;
            if (nx < 0 || nx >= width || ny < 0 || ny >= height) continue;
            int idx = ny * width + nx;
            if (map.data[idx] >= 50) { // consider occupied if >=50
                double ox_i = origin_x + (nx + 0.5) * res;
                double oy_i = origin_y + (ny + 0.5) * res;
                double d = std::hypot(ox_i - x, oy_i - y);
                if (d < best_d) { best_d = d; bx = ox_i; by = oy_i; found = true; }
            }
        }
    }

    if (found) {
    ox = bx; oy = by; dist = best_d; return true;
    }
    return false;
}

double ControlCore::extractYaw(const geometry_msgs::msg::Quaternion &quat) {
    double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
    double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

}