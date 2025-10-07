#include <cmath>
#include <queue>
#include "planner_core.hpp"
#include <cmath>
#include <algorithm>
#include <limits>

namespace robot {

PlannerCore::PlannerCore(const rclcpp::Logger& logger) : logger_(logger) {}

nav_msgs::msg::Path PlannerCore::planPath(
    const nav_msgs::msg::OccupancyGrid &map,
    const geometry_msgs::msg::Pose &start,
    const geometry_msgs::msg::PointStamped &goal)
{
    nav_msgs::msg::Path path;
    path.header.stamp = rclcpp::Clock().now();
    path.header.frame_id = map.header.frame_id.empty() ? "sim_world" : map.header.frame_id;

    // basic checks
    if (map.data.empty()) {
        RCLCPP_WARN(logger_, "Empty map in planPath()");
        return path;
    }

    // initialize band (sequence of poses)
    std::vector<geometry_msgs::msg::PoseStamped> band;
    initBand(map, start, goal, band, 24); // 24 initial poses by default

    // optimize band
    optimizeBand(map, band);

    // fill nav_msgs::Path
    path.poses = band;
    return path;
}

// initialize straight-line band in world coordinates between start and goal
void PlannerCore::initBand(const nav_msgs::msg::OccupancyGrid &map,
                           const geometry_msgs::msg::Pose &start,
                           const geometry_msgs::msg::PointStamped &goal,
                           std::vector<geometry_msgs::msg::PoseStamped> &band,
                           int num_initial_poses)
{
    band.clear();
    geometry_msgs::msg::PoseStamped start_ps;
    start_ps.header.frame_id = map.header.frame_id;
    start_ps.pose = start;
    geometry_msgs::msg::PoseStamped goal_ps;
    goal_ps.header.frame_id = map.header.frame_id;
    goal_ps.pose.position.x = goal.point.x;
    goal_ps.pose.position.y = goal.point.y;
    goal_ps.pose.orientation.w = 1.0;

    for (int i = 0; i < num_initial_poses; ++i) {
        double t = static_cast<double>(i) / (num_initial_poses - 1);
        geometry_msgs::msg::PoseStamped p;
        p.header.frame_id = map.header.frame_id;
        p.pose.position.x = start.position.x + t * (goal.point.x - start.position.x);
        p.pose.position.y = start.position.y + t * (goal.point.y - start.position.y);
        p.pose.orientation.w = 1.0;
        band.push_back(p);
    }
}

// gradient descent / Gauss-Seidel style optimization on the band
void PlannerCore::optimizeBand(const nav_msgs::msg::OccupancyGrid &map,
                               std::vector<geometry_msgs::msg::PoseStamped> &band)
{
    if (band.size() < 3) return;

    // Fix endpoints: first and last poses are fixed (start & goal)
    size_t n = band.size();

    for (int iter = 0; iter < max_iterations_; ++iter) {
        double max_delta = 0.0;

        // iterate internal poses (1..n-2) and update
        for (size_t i = 1; i + 1 < n; ++i) {
            // compute gradients
            double gx_smooth = 0.0, gy_smooth = 0.0;
            computeSmoothnessGradient(band, static_cast<int>(i), gx_smooth, gy_smooth);

            double gx_obs = 0.0, gy_obs = 0.0;
            computeObstacleGradient(map, band[i], gx_obs, gy_obs);

            // combined gradient
            double gx = smoothness_weight_ * gx_smooth + obstacle_weight_ * gx_obs;
            double gy = smoothness_weight_ * gy_smooth + obstacle_weight_ * gy_obs;

            // update: move opposite to gradient (descent)
            double nx = band[i].pose.position.x - step_size_ * gx;
            double ny = band[i].pose.position.y - step_size_ * gy;

            // Optionally, limit movement magnitude to avoid overshoot
            double dx = nx - band[i].pose.position.x;
            double dy = ny - band[i].pose.position.y;
            double delta = std::sqrt(dx*dx + dy*dy);
            if (delta > 0.5) {
                double scale = 0.5 / delta;
                nx = band[i].pose.position.x + dx * scale;
                ny = band[i].pose.position.y + dy * scale;
                delta = 0.5;
            }

            band[i].pose.position.x = nx;
            band[i].pose.position.y = ny;

            if (delta > max_delta) max_delta = delta;
        }

        // termination criterion: band stabilized
        if (max_delta < 1e-3) break;
    }

    // Optionally: project poses away from occupied cells if too close
    for (size_t i = 1; i + 1 < n; ++i) {
        double gx = 0.0, gy = 0.0;
        computeObstacleGradient(map, band[i], gx, gy, 0.6, 0.7);
        // small corrective step outward
        band[i].pose.position.x -= 0.02 * gx;
        band[i].pose.position.y -= 0.02 * gy;
    }
}

// elastic smoothness gradient: second-derivative like
void PlannerCore::computeSmoothnessGradient(const std::vector<geometry_msgs::msg::PoseStamped> &band,
                                            int i,
                                            double &gx, double &gy)
{
    // simple discrete Laplacian: 2*xi - x_{i-1} - x_{i+1}
    const auto &prev = band.at(i - 1).pose.position;
    const auto &cur = band.at(i).pose.position;
    const auto &next = band.at(i + 1).pose.position;

    gx = 2.0 * cur.x - prev.x - next.x;
    gy = 2.0 * cur.y - prev.y - next.y;
}

// obstacle gradient: push away from the nearest occupied cell in a local neighborhood
void PlannerCore::computeObstacleGradient(const nav_msgs::msg::OccupancyGrid &map,
                                          const geometry_msgs::msg::PoseStamped &pose,
                                          double &gx, double &gy,
                                          double obstacle_influence,
                                          double max_cost_dist)
{
    gx = 0.0; gy = 0.0;
    double grad_x=0.0, grad_y=0.0;
    bool valid=false;
    float dist = querySDF(map, pose.pose.position.x, pose.pose.position.y, grad_x, grad_y, valid);
    if (!valid) return;

    // If we're far from obstacles, no influence
    if (dist > max_cost_dist) return;

    // If inside obstacle (or zero distance), project outward strongly
    const double eps = 1e-9;
    if (dist <= 0.0) {
        // push strongly along gradient direction (if gradient is zero, nudge in +x)
        double nx = (std::abs(grad_x) < eps && std::abs(grad_y) < eps) ? 1.0 : grad_x;
        double ny = (std::abs(grad_x) < eps && std::abs(grad_y) < eps) ? 0.0 : grad_y;
        double nlen = std::sqrt(nx*nx + ny*ny) + eps;
        gx = nx / nlen * (1.0 / (eps + 1e-3)); // large
        gy = ny / nlen * (1.0 / (eps + 1e-3));
        return;
    }

    // repulsive magnitude: smooth function of distance
    double influence = (max_cost_dist - dist) / (max_cost_dist + eps); // 0..1
    if (influence <= 0.0) return;

    // gradient points to increasing distance; we want to move away from obstacle -> ascend SDF, i.e. along grad.
    double gnorm = std::sqrt(grad_x*grad_x + grad_y*grad_y) + eps;
    double dirx = grad_x / gnorm;
    double diry = grad_y / gnorm;

    // choose magnitude ~ (1/dist - 1/max_cost_dist) but scaled smoothly
    double mag = (1.0 / (dist + eps) - 1.0 / (max_cost_dist + eps));
    if (mag < 0.0) mag = 0.0;

    gx = dirx * mag * influence * obstacle_influence;
    gy = diry * mag * influence * obstacle_influence;
}

// map helpers
bool PlannerCore::worldToMapIndex(const nav_msgs::msg::OccupancyGrid &map, double wx, double wy, int &mx, int &my)
{
    if (map.info.resolution <= 0.0) return false;
    mx = static_cast<int>(std::floor((wx - map.info.origin.position.x) / map.info.resolution));
    my = static_cast<int>(std::floor((wy - map.info.origin.position.y) / map.info.resolution));
    if (mx < 0 || my < 0 || mx >= static_cast<int>(map.info.width) || my >= static_cast<int>(map.info.height)) return false;
    return true;
}

bool PlannerCore::isOccupiedNearby(const nav_msgs::msg::OccupancyGrid &map, int mx, int my, int radius)
{
    for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
            int nx = mx + dx;
            int ny = my + dy;
            if (nx < 0 || ny < 0 || nx >= static_cast<int>(map.info.width) || ny >= static_cast<int>(map.info.height)) continue;
            int idx = ny * map.info.width + nx;
            if (map.data[idx] >= 20) return true;
        }
    }
    return false;
}

void PlannerCore::computeSDF(const nav_msgs::msg::OccupancyGrid &map)
{
    if (map.data.empty()) {
        sdf_.clear();
        sdf_width_ = sdf_height_ = 0;
        sdf_resolution_ = 0.0;
        return;
    }

    sdf_width_ = static_cast<int>(map.info.width);
    sdf_height_ = static_cast<int>(map.info.height);
    sdf_resolution_ = map.info.resolution;
    sdf_origin_ = map.info.origin;
    int N = sdf_width_ * sdf_height_;
    sdf_.assign(N, std::numeric_limits<float>::infinity());

    // First: mark occupied as 0, others as large.
    std::deque<std::pair<int,int>> q;
    for (int y = 0; y < sdf_height_; ++y) {
        for (int x = 0; x < sdf_width_; ++x) {
            int idx = y * sdf_width_ + x;
            int occ = static_cast<int>(map.data[idx]);
            if (occ >= 20) {
                sdf_[idx] = 0.0f;
                q.emplace_back(x, y);
            }
        }
    }

    // If there are no occupied cells, fill with large distance
    if (q.empty()) {
        float big = std::sqrt((double)sdf_width_*sdf_width_ + (double)sdf_height_*sdf_height_) * static_cast<float>(sdf_resolution_);
        for (auto &v : sdf_) v = big;
        return;
    }

    // BFS-like multi-source wavefront to get approximate distance in cells, then multiply by resolution.
    // We'll compute cell-wise distances (manhattan) as a base then improve with Euclidean via local check.
    std::vector<int> dist_cells(N, -1);
    while (!q.empty()) {
        auto p = q.front(); q.pop_front();
        int cx = p.first, cy = p.second;
        int cidx = cy * sdf_width_ + cx;
        static const int dirs[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
        for (int di = 0; di < 4; ++di) {
            int nx = cx + dirs[di][0];
            int ny = cy + dirs[di][1];
            if (nx < 0 || ny < 0 || nx >= sdf_width_ || ny >= sdf_height_) continue;
            int nidx = ny * sdf_width_ + nx;
            if (sdf_[nidx] != 0.0f && dist_cells[nidx] == -1) {
                dist_cells[nidx] = 1; // mark visited (we only need a wavefront)
                q.emplace_back(nx, ny);
            }
        }
    }

    // Now perform a more accurate distance transform using a classical 2-pass method on squared distances in grid units.
    // Initialize: occupied=0, free=inf
    const float INF = 1e6f;
    std::vector<float> dt(N, INF);
    for (int y=0;y<sdf_height_;++y) {
        for (int x=0;x<sdf_width_;++x) {
            int idx = y * sdf_width_ + x;
            if (static_cast<int>(map.data[idx]) >= 20) dt[idx] = 0.0f;
        }
    }

    // 2-pass quadratic distance transform (Felzenszwalb & Huttenlocher simplified)
    // We'll compute squared distances in grid units then multiply by resolution.
    // First pass: vertical
    std::vector<float> tmp(N, INF);
    for (int x = 0; x < sdf_width_; ++x) {
        // forward
        for (int y = 0; y < sdf_height_; ++y) {
            int idx = y * sdf_width_ + x;
            if (dt[idx] == 0.0f) tmp[idx] = 0.0f;
            else {
                float prev = (y==0) ? INF : tmp[(y-1)*sdf_width_ + x];
                tmp[idx] = (prev == INF) ? INF : prev + 1.0f;
            }
        }
        // backward
        for (int y = sdf_height_-2; y >= 0; --y) {
            int idx = y * sdf_width_ + x;
            float next = tmp[(y+1)*sdf_width_ + x];
            if (next + 1.0f < tmp[idx]) tmp[idx] = next + 1.0f;
        }
    }

    // second pass: horizontal and store squared distance
    for (int y = 0; y < sdf_height_; ++y) {
        for (int x = 0; x < sdf_width_; ++x) {
            int idx = y * sdf_width_ + x;
            float best = INF;
            for (int k = 0; k < sdf_width_; ++k) {
                float dx = static_cast<float>(k - x);
                float vy = tmp[y * sdf_width_ + k];
                float val = dx*dx + vy*vy;
                if (val < best) best = val;
            }
            // convert squared grid units to meters
            sdf_[idx] = std::sqrt(best) * static_cast<float>(sdf_resolution_);
        }
    }
}

// Query SDF: sample distance in meters and approximate gradient via central differences (in world coords).
float PlannerCore::querySDF(const nav_msgs::msg::OccupancyGrid &map, double wx, double wy, double &grad_x, double &grad_y, bool &valid)
{
    grad_x = grad_y = 0.0;
    valid = false;
    if (sdf_.empty() || sdf_width_ != static_cast<int>(map.info.width) || sdf_height_ != static_cast<int>(map.info.height) || fabs(sdf_resolution_ - map.info.resolution) > 1e-9) {
        // SDF is stale — recompute
        computeSDF(map);
    }
    int mx = static_cast<int>(std::floor((wx - map.info.origin.position.x) / map.info.resolution));
    int my = static_cast<int>(std::floor((wy - map.info.origin.position.y) / map.info.resolution));
    if (mx < 0 || my < 0 || mx >= sdf_width_ || my >= sdf_height_) return 0.0f;

    int idx = my * sdf_width_ + mx;
    float d = sdf_[idx];
    valid = true;

    // central differences in grid units, convert to world
    auto sample = [&](int sx, int sy)->float {
        if (sx < 0) sx = 0;
        if (sy < 0) sy = 0;
        if (sx >= sdf_width_) sx = sdf_width_-1;
        if (sy >= sdf_height_) sy = sdf_height_-1;
        return sdf_[sy * sdf_width_ + sx];
    };

    float dx = (sample(mx+1, my) - sample(mx-1, my)) * 0.5f / static_cast<float>(map.info.resolution);
    float dy = (sample(mx, my+1) - sample(mx, my-1)) * 0.5f / static_cast<float>(map.info.resolution);

    grad_x = dx;
    grad_y = dy;

    return d;
}

} // namespace robot
