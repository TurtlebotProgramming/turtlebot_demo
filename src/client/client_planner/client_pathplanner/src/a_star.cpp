#include "../include/client_pathplanner/a_star.hpp"

#include <functional>
#include <queue>
#include <unordered_map>
#include <cmath>
#include <limits>

using std::placeholders::_1;

/*
 Global costmap 생성: BFS로 각 셀에서 가장 가까운 장애물까지의 거리를 계산.
 동적 장애물 감지 없이 정적 맵만 사용 (local costmap 없음).
 AMCL로 추정된 /estimated_pose 를 현재 위치로 사용.
*/

SimplePathPlanner::SimplePathPlanner()
    : Node("path_planner")
{
    last_replan_time_ = this->now();

    declare_parameter("path_inertia_factor", 0.8);
    declare_parameter("inflation_radius", 0.3);
    declare_parameter("cost_scaling_factor", 2.5);
    declare_parameter("replan_cooldown", 1.0);

    get_parameter("path_inertia_factor", path_inertia_factor_);
    get_parameter("inflation_radius", inflation_radius_);
    get_parameter("cost_scaling_factor", cost_scaling_factor_);
    get_parameter("replan_cooldown", replan_cooldown_);

    rclcpp::QoS map_qos(rclcpp::KeepLast(1));
    map_qos.transient_local().reliable();

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos,
        std::bind(&SimplePathPlanner::map_callback, this, _1));

    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_posepub", 10,
        std::bind(&SimplePathPlanner::goal_callback, this, _1));

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/estimated_pose", 10,
        std::bind(&SimplePathPlanner::pose_callback, this, _1));

    path_pub_ = create_publisher<nav_msgs::msg::Path>("/planned_pathpub", 10);

    RCLCPP_INFO(get_logger(), "Path Planner started (global costmap only, no dynamic obstacles)");
}

void SimplePathPlanner::pose_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    current_pose_ = msg->pose;
    pose_received_ = true;
}

void SimplePathPlanner::map_callback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    map_data_   = *msg;
    resolution_ = msg->info.resolution;
    width_      = msg->info.width;
    height_     = msg->info.height;
    origin_     = msg->info.origin;
    map_received_ = true;

    compute_global_costmap();
    RCLCPP_INFO(get_logger(), "Map received (%dx%d), global costmap computed", width_, height_);
}

void SimplePathPlanner::goal_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr goal_msg)
{
    if (!map_received_ || !pose_received_)
    {
        RCLCPP_WARN(get_logger(), "Map or pose not ready");
        return;
    }

    // 목표 변화가 미미하면 생략
    if (goal_received_)
    {
        double dist = std::hypot(
            goal_msg->pose.position.x - current_goal_.position.x,
            goal_msg->pose.position.y - current_goal_.position.y);
        if (dist < 0.05 && !current_path_.empty())
            return;
    }

    current_goal_ = goal_msg->pose;
    goal_received_ = true;

    RCLCPP_INFO(get_logger(), "New goal: (%.2f, %.2f)",
        current_goal_.position.x, current_goal_.position.y);

    current_path_ = plan_path(current_pose_, current_goal_);

    if (!current_path_.empty())
    {
        current_path_set_.clear();
        for (const auto &p : current_path_)
            current_path_set_.insert(key(p));

        publish_path(current_path_);
        RCLCPP_INFO(get_logger(), "Path planned: %zu waypoints", current_path_.size());
    }
    else
    {
        RCLCPP_ERROR(get_logger(), "No valid path to goal");
    }
}

// ── A* ────────────────────────────────────────────────────────────────────────

std::vector<std::pair<int, int>>
SimplePathPlanner::plan_path(
    const geometry_msgs::msg::Pose &start,
    const geometry_msgs::msg::Pose &goal)
{
    auto start_idx = world_to_grid(start.position.x, start.position.y);
    auto goal_idx  = world_to_grid(goal.position.x,  goal.position.y);

    double start_yaw = atan2(
        2.0 * start.orientation.w * start.orientation.z,
        1.0 - 2.0 * start.orientation.z * start.orientation.z);

    std::priority_queue<NodeCost, std::vector<NodeCost>, std::greater<NodeCost>> open_set;
    open_set.push({0.0, start_idx});

    std::unordered_map<long long, std::pair<int, int>> came_from;
    std::unordered_map<long long, double> g_score;
    g_score[key(start_idx)] = 0.0;

    while (!open_set.empty())
    {
        auto current = open_set.top().pos;
        open_set.pop();

        if (current == goal_idx)
            return reconstruct_path(came_from, current);

        for (auto &neighbor : get_neighbors(current))
        {
            if (is_occupied(neighbor))
                continue;

            int dx = neighbor.first  - current.first;
            int dy = neighbor.second - current.second;

            double base_cost = (dx != 0 && dy != 0) ? 1.414 : 1.0;

            // 시작점 근처 역주행 페널티
            double direction_penalty = 1.0;
            double dist_from_start = std::hypot(
                current.first  - start_idx.first,
                current.second - start_idx.second);
            double penalty_radius = 2.0 / resolution_;

            if (dist_from_start < penalty_radius)
            {
                double move_angle = atan2(dy, dx);
                double angle_diff = move_angle - start_yaw;
                while (angle_diff >  M_PI) angle_diff -= 2 * M_PI;
                while (angle_diff < -M_PI) angle_diff += 2 * M_PI;

                double distance_factor = 1.0 - (dist_from_start / penalty_radius);
                if (std::abs(angle_diff) > M_PI / 2)
                {
                    double angle_penalty = 1.0 + 500.0 *
                        (std::abs(angle_diff) - M_PI / 2) / (M_PI / 2);
                    direction_penalty = 1.0 + (angle_penalty - 1.0) * distance_factor;
                }
            }

            // 글로벌 코스트맵만 사용 (동적 장애물 없음)
            double costmap_penalty = get_global_cost(neighbor);

            // 기존 경로 관성
            double inertia_factor = current_path_set_.count(key(neighbor))
                ? path_inertia_factor_ : 1.0;

            double step_cost = base_cost * (1.0 + costmap_penalty * 10.0)
                             * inertia_factor * direction_penalty;

            double tentative_g = g_score[key(current)] + step_cost;

            if (!g_score.count(key(neighbor)) || tentative_g < g_score[key(neighbor)])
            {
                came_from[key(neighbor)] = current;
                g_score[key(neighbor)]   = tentative_g;
                open_set.push({tentative_g + heuristic(neighbor, goal_idx), neighbor});
            }
        }
    }

    return {};
}

// ── 유틸 ──────────────────────────────────────────────────────────────────────

double SimplePathPlanner::heuristic(
    const std::pair<int, int> &a, const std::pair<int, int> &b)
{
    return std::hypot(a.first - b.first, a.second - b.second);
}

std::vector<std::pair<int, int>>
SimplePathPlanner::get_neighbors(const std::pair<int, int> &p)
{
    std::vector<std::pair<int, int>> neighbors;
    for (int dx = -1; dx <= 1; ++dx)
        for (int dy = -1; dy <= 1; ++dy)
        {
            if (dx == 0 && dy == 0) continue;
            if (dx != 0 && dy != 0)
                if (is_occupied({p.first + dx, p.second}) ||
                    is_occupied({p.first, p.second + dy}))
                    continue;
            neighbors.emplace_back(p.first + dx, p.second + dy);
        }
    return neighbors;
}

bool SimplePathPlanner::is_occupied(const std::pair<int, int> &p)
{
    if (p.first < 0 || p.second < 0 || p.first >= width_ || p.second >= height_)
        return true;
    return map_data_.data[p.second * width_ + p.first] > 50;
}

std::pair<int, int> SimplePathPlanner::world_to_grid(double x, double y)
{
    return {
        static_cast<int>((x - origin_.position.x) / resolution_),
        static_cast<int>((y - origin_.position.y) / resolution_)
    };
}

std::pair<double, double> SimplePathPlanner::grid_to_world(int gx, int gy)
{
    return {gx * resolution_ + origin_.position.x,
            gy * resolution_ + origin_.position.y};
}

std::vector<std::pair<int, int>>
SimplePathPlanner::reconstruct_path(
    std::unordered_map<long long, std::pair<int, int>> &came_from,
    std::pair<int, int> current)
{
    std::vector<std::pair<int, int>> path;
    path.push_back(current);
    while (came_from.count(key(current)))
    {
        current = came_from[key(current)];
        path.push_back(current);
    }
    std::reverse(path.begin(), path.end());
    return path;
}

void SimplePathPlanner::publish_path(
    const std::vector<std::pair<int, int>> &path)
{
    nav_msgs::msg::Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp    = now();

    for (size_t i = 0; i < path.size(); i++)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg.header;
        auto wp = grid_to_world(path[i].first, path[i].second);
        pose.pose.position.x = wp.first;
        pose.pose.position.y = wp.second;
        pose.pose.orientation = (i == path.size() - 1 && goal_received_)
            ? current_goal_.orientation
            : (geometry_msgs::msg::Quaternion{}.set__w(1.0));
        msg.poses.push_back(pose);
    }
    path_pub_->publish(msg);
}

long long SimplePathPlanner::key(const std::pair<int, int> &p) const
{
    return (static_cast<long long>(p.first) << 32) | p.second;
}

// ── Global costmap (BFS) ──────────────────────────────────────────────────────

void SimplePathPlanner::compute_global_costmap()
{
    int total = width_ * height_;
    global_costmap_.assign(total, 0.0);

    std::queue<std::pair<int, int>> queue;
    std::vector<double> dist_map(total, -1.0);

    for (int y = 0; y < height_; y++)
        for (int x = 0; x < width_; x++)
        {
            int idx = y * width_ + x;
            if (map_data_.data[idx] > 50)
            {
                queue.push({x, y});
                dist_map[idx]       = 0.0;
                global_costmap_[idx] = 1.0;
            }
        }

    while (!queue.empty())
    {
        auto [x, y] = queue.front();
        queue.pop();

        double cur_dist = dist_map[y * width_ + x];

        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
            {
                if (dx == 0 && dy == 0) continue;
                int nx = x + dx, ny = y + dy;
                if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) continue;

                int nidx = ny * width_ + nx;
                if (dist_map[nidx] >= 0.0) continue;

                double new_dist = cur_dist + ((dx != 0 && dy != 0) ? 1.414 : 1.0) * resolution_;
                dist_map[nidx] = new_dist;
                queue.push({nx, ny});

                if (new_dist < inflation_radius_)
                    global_costmap_[nidx] =
                        std::exp(-cost_scaling_factor_ * new_dist / inflation_radius_);
            }
    }

    global_costmap_ready_ = true;
}

double SimplePathPlanner::get_global_cost(const std::pair<int, int> &pos)
{
    if (!global_costmap_ready_) return 0.0;
    if (pos.first < 0 || pos.second < 0 || pos.first >= width_ || pos.second >= height_)
        return 1.0;
    return global_costmap_[pos.second * width_ + pos.first];
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimplePathPlanner>());
    rclcpp::shutdown();
    return 0;
}
