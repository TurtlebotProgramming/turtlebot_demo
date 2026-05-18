#include "../include/hyun_lidar/a_star.hpp"

#include <functional>
#include <queue>
#include <unordered_map>
#include <cmath>
#include <limits>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

using std::placeholders::_1;

/*

Costmap 생성은 모든 셀에 대해 가장 가까운 장애물까지의 거리를 계산하는 문제
 목표 지향적인 A*보다 BFS가 계산량과 목적 모두에 적합


 BFS vs Dijkstra vs A*

 BFS : 장애물 에서 동심원처럼 퍼짐 (빠름, 가중치 적용 불가)
 Dijkstra : 누적 비용(g) 이 최소인 노드부터 (목표 없어도 됨, 느림, 전체 탐색 ) 가중치가 있을 때 / /비용이 다 다를 때 / 목표가 없어도 가능
 A* : g(n): 지금까지 비용 + h(n): 목표까지 예상 비용 (heuristic) 합쳐 탐색,목표가 있는 경로 탐색에서 휴리스틱으로 탐색 공간을 줄이는 알고리즘 (목표가 명확할 때,heuristic 설계 필요) 

*/

SimplePathPlanner::SimplePathPlanner()
    : Node("path_planner"),
      sensor_qos_(rclcpp::SensorDataQoS())
{
    // 재계획 타이머를 노드 시작 시간으로 초기화 
    last_replan_time_ = this->now();

    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.transient_local();
    qos.reliable();

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", qos,
        std::bind(&SimplePathPlanner::map_callback, this, _1));

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_posepub", 10,
        std::bind(&SimplePathPlanner::goal_callback, this, _1));

    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
        "/planned_pathpub", 10);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", sensor_qos_,
        std::bind(&SimplePathPlanner::scan_callback, this, _1));

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/estimated_pose", 10,
        std::bind(&SimplePathPlanner::pose_callback, this, _1));

    RCLCPP_INFO(this->get_logger(), "Simple Path Planner node started (cooldown: %.2fs, path inertia: %.2f)",
        replan_cooldown_, path_inertia_factor_);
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
    map_data_ = *msg;
    resolution_ = msg->info.resolution;
    width_ = msg->info.width;
    height_ = msg->info.height;
    origin_ = msg->info.origin;

    map_received_ = true;

    // Global costmap 계산
    compute_global_costmap();
   
}
void SimplePathPlanner::goal_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr goal_msg)
{
    if (!map_received_ || !pose_received_)
    {
        RCLCPP_WARN(this->get_logger(), "Map or pose not ready");
        return;
    }

    // 목표 지점의 변화가 미미하면 재계산 생략
    if (goal_received_)
    {
        double dist = std::hypot(
            goal_msg->pose.position.x - current_goal_.position.x,
            goal_msg->pose.position.y - current_goal_.position.y);
        
        if (dist < 0.05 && !current_path_.empty()) {
            return;
        }
    }

    // 현재 goal 저장
    current_goal_ = goal_msg->pose;
    goal_received_ = true;

    RCLCPP_INFO(this->get_logger(), "New goal received, planning path...");

    // 새로운 경로 계획
    current_path_ = plan_path(current_pose_, current_goal_);
    path_blocked_ = false;

    if (!current_path_.empty())
    {
        // current_path_set_ 업데이트 (관성 적용을 위함)
        current_path_set_.clear();
        for (const auto& p : current_path_) {
            current_path_set_.insert(key(p));
        }

        publish_path(current_path_);
        RCLCPP_INFO(this->get_logger(), "Path planned with %zu waypoints", current_path_.size());
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to find path to goal");
    }
}

bool SimplePathPlanner::is_local_costmap_occupied(
    const std::pair<int, int> &grid)
{
    auto world = grid_to_world(grid.first, grid.second);

    int lx = (world.first - local_costmap_.info.origin.position.x) / resolution_;
    int ly = (world.second - local_costmap_.info.origin.position.y) / resolution_;

    if (lx < 0 || ly < 0 ||
        lx >= (int)local_costmap_.info.width ||
        ly >= (int)local_costmap_.info.height)
        return false;

    int idx = ly * local_costmap_.info.width + lx;
    // 장애물 threshold: 65 이상만 차단
    // 실제 장애물(100)과 가까운 영역(65-100)을 차단하여 안전거리 확보
    // inflate된 중간 영역(0-64)은 통과 가능
    return local_costmap_.data[idx] >= 70; // 70 이상 차단
}

// A star 구현
std::vector<std::pair<int, int>>
SimplePathPlanner::plan_path(
    const geometry_msgs::msg::Pose &start,
    const geometry_msgs::msg::Pose &goal)
{
    auto start_idx = world_to_grid(start.position.x, start.position.y);
    auto goal_idx = world_to_grid(goal.position.x, goal.position.y);

    // 로봇의 현재 방향 계산
    double start_yaw = atan2(
        2.0 * start.orientation.w * start.orientation.z,
        1.0 - 2.0 * start.orientation.z * start.orientation.z);

    std::priority_queue<NodeCost,
                        std::vector<NodeCost>,
                        std::greater<NodeCost>>
        open_set;

    open_set.push({0.0, start_idx});

    std::unordered_map<long long, std::pair<int, int>> came_from;
    std::unordered_map<long long, double> g_score;
    g_score[key(start_idx)] = 0.0;

    while (!open_set.empty())
    {
        auto current = open_set.top().pos;
        open_set.pop();

        if (current == goal_idx)
        {
            return reconstruct_path(came_from, current);
        }

        for (auto &neighbor : get_neighbors(current))
        {
            // 장애물 체크 (완전히 차단된 셀)
            if (is_occupied(neighbor))
                continue;
            if (is_local_costmap_occupied(neighbor))
                continue;

            int dx = neighbor.first - current.first;
            int dy = neighbor.second - current.second;

            // 기본 이동 비용 (직진 : 대각선)
            double base_cost = (dx != 0 && dy != 0) ? 1.414 : 1.0;

            // 시작점 근처에서 방향 페널티 추가 (역주행 방지)
            double direction_penalty = 1.0;

            // 시작점으로부터의 거리 계산 (그리드 단위)
            double dist_from_start = std::hypot(
                current.first - start_idx.first,
                current.second - start_idx.second);

            // 시작점 근처 2미터 이내에서 방향 페널티 적용
            double penalty_radius = 2.0 / resolution_; // 2미터를 그리드 단위로 변환    /////////////////////////// 1m

            if (dist_from_start < penalty_radius)
            {
                // 이동 방향 계산
                double move_angle = atan2(dy, dx);

                // 로봇 방향과의 차이
                double angle_diff = move_angle - start_yaw;
                // 각도를 [-pi, pi] 범위로 정규화
                while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
                while (angle_diff < -M_PI) angle_diff += 2 * M_PI;

                // 거리에 따른 페널티 감쇠 (시작점에서 멀어질수록 페널티 감소)
                double distance_factor = 1.0 - (dist_from_start / penalty_radius);

                // 뒤로 가는 경로에 매우 큰 페널티 적용
                // 90도 이상 차이나면 페널티 시작, 180도에서 최대
                if (std::abs(angle_diff) > M_PI / 2)
                {
                    // 페널티를 500배로 증가 
                    // distance_factor로 거리에 따라 페널티 감소
                    double angle_penalty = 1.0 + 500.0 * (std::abs(angle_diff) - M_PI / 2) / (M_PI / 2);
                    direction_penalty = 1.0 + (angle_penalty - 1.0) * distance_factor;
                }
            }

            // Costmap 기반 추가 비용
            double global_cost = get_global_cost(neighbor);
            double local_cost = get_local_cost(neighbor);

            // 두 costmap 중 더 높은 비용 사용
            double costmap_penalty = std::max(global_cost, local_cost);

            // 기존 경로 관성/ 기존 경로에 포함된 노드는 비용 할인
            double inertia_factor = 1.0;
            if (current_path_set_.count(key(neighbor))) {
                inertia_factor = path_inertia_factor_;  // 동적 관성 적용
            }

            // 최종 step cost = 기본 비용 * (1 + costmap 페널티 * 가중치) * 관성 * 방향 페널티
           
            double step_cost = base_cost * (1.0 + costmap_penalty * 10.0) * inertia_factor * direction_penalty;

            double tentative_g = g_score[key(current)] + step_cost;

            if (!g_score.count(key(neighbor)) ||
                tentative_g < g_score[key(neighbor)])
            {
                came_from[key(neighbor)] = current;
                g_score[key(neighbor)] = tentative_g;

                double f = tentative_g + heuristic(neighbor, goal_idx);
                open_set.push({f, neighbor});
            }
        }
    }

    return {};
}

void SimplePathPlanner::init_local_costmap()
{
    int cells = static_cast<int>(local_size_ / resolution_);

    local_costmap_.info.resolution = resolution_;
    local_costmap_.info.width = cells;
    local_costmap_.info.height = cells;

    local_costmap_.info.origin.position.x =
        current_pose_.position.x - local_size_ / 2.0;
    local_costmap_.info.origin.position.y =
        current_pose_.position.y - local_size_ / 2.0;

    local_costmap_.data.assign(cells * cells, 0);
}

void SimplePathPlanner::scan_callback(
    const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
    if (!pose_received_ || !map_received_)
        return;

    init_local_costmap();

    double robot_yaw = atan2(
        2.0 * current_pose_.orientation.w * current_pose_.orientation.z,
        1.0 - 2.0 * current_pose_.orientation.z * current_pose_.orientation.z);

    int valid_ranges = 0;
    int added_obstacles = 0;
    int out_of_bounds = 0;

    for (size_t i = 0; i < scan->ranges.size(); ++i)
    {
        double r = scan->ranges[i];
        if (r < scan->range_min || r > scan->range_max)
            continue;

        valid_ranges++;

        double angle = robot_yaw +
                       scan->angle_min + i * scan->angle_increment;

        double wx = current_pose_.position.x + r * cos(angle);
        double wy = current_pose_.position.y + r * sin(angle);

        int gx = (wx - local_costmap_.info.origin.position.x) / resolution_;
        int gy = (wy - local_costmap_.info.origin.position.y) / resolution_;

        if (gx < 0 || gy < 0 ||
            gx >= (int)local_costmap_.info.width ||
            gy >= (int)local_costmap_.info.height)
        {
            out_of_bounds++;
            continue;
        }

        local_costmap_.data[gy * local_costmap_.info.width + gx] = 100;
        added_obstacles++;
    }

    // DEBUG: Scan 처리 통계 (2초마다)
    static rclcpp::Time last_scan_log{0, 0, RCL_ROS_TIME};
    double scan_log_elapsed = (this->now() - last_scan_log).seconds();
    if (scan_log_elapsed > 2.0)
    {
        // RCLCPP_INFO(this->get_logger(),
        //     "📡 Scan callback: total_rays=%zu, valid=%d, added=%d, out_of_bounds=%d, range=[%.2f,%.2f]",
        //     scan->ranges.size(), valid_ranges, added_obstacles, out_of_bounds,
        //     scan->range_min, scan->range_max);
        last_scan_log = this->now();
    }

    inflate_obstacles();

    // DEBUG: Local costmap 통계 (로그 스팸 방지를 위해 2초마다 한 번만 출력)
    static rclcpp::Time last_stats_log{0, 0, RCL_ROS_TIME};
    double stats_elapsed = (this->now() - last_stats_log).seconds();
    if (stats_elapsed > 2.0)
    {
        int occupied_cells = 0;
        int high_cost_cells = 0;
        for (const auto& cell : local_costmap_.data)
        {
            if (cell == 100) occupied_cells++;
            if (cell >= 80) high_cost_cells++;
        }
        // RCLCPP_INFO(this->get_logger(),
        //     "Scan: obstacles=%d, high-cost=%d, path_waypoints=%zu, has_goal=%s",
        //     occupied_cells, high_cost_cells, current_path_.size(), goal_received_ ? "YES" : "NO");
        last_stats_log = this->now();
    }

    // 경로 차단 감지 및 즉시 재탐색
    if (!current_path_.empty() && is_path_blocked(current_path_))
    {
        if (!path_blocked_)
        {
            RCLCPP_WARN(this->get_logger(), "Path blocked detected! Replanning...");
            path_blocked_ = true;
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "Path still blocked, attempting replan...");
        }
        // 경로가 막혀있으면 매번 재계획 시도 (재계획 후에도 여전히 막혀있을 수 있음)
        replan_if_needed();
    }
    else
    {
        if (path_blocked_)
        {
            RCLCPP_INFO(this->get_logger(), "Path is now clear!");
        }
        path_blocked_ = false;
    }
}

void SimplePathPlanner::inflate_obstacles()
{
    int cells = local_costmap_.info.width;
    std::vector<int8_t> inflated(cells * cells, 0); // 장애물과 충돌을 피하기 위해 장애물 주변에 안전거리 cost 추가하기 위한 inflated
    std::vector<double> cost_map(cells * cells, 0.0);

    // BFS를 사용하여 각 셀에서 가장 가까운 장애물까지의 거리 계산
    std::queue<std::pair<int, int>> queue;
    std::vector<bool> visited(cells * cells, false);

    // 모든 장애물을 큐에 추가
    for (int y = 0; y < cells; y++)
    {
        for (int x = 0; x < cells; x++)
        {
            int idx = y * cells + x;
            if (local_costmap_.data[idx] == 100)
            {
                queue.push({x, y});
                visited[idx] = true;
                cost_map[idx] = 1.0; // 장애물 = 최대 비용
                inflated[idx] = 100; // 장애물 자체도 inflated에 추가!
            }
        }
    }

    // BFS로 거리 전파
    while (!queue.empty())
    {
        auto [x, y] = queue.front();
        queue.pop();

        int idx = y * cells + x;
        double current_cost = cost_map[idx];

        // 8방향 탐색
        for (int dy = -1; dy <= 1; dy++)
        {
            for (int dx = -1; dx <= 1; dx++)
            {
                if (dx == 0 && dy == 0)
                    continue;

                int nx = x + dx;
                int ny = y + dy;

                if (nx < 0 || ny < 0 || nx >= cells || ny >= cells)
                    continue;

                int nidx = ny * cells + nx;
                if (visited[nidx])
                    continue;

                double dist = std::hypot(dx * resolution_, dy * resolution_);
                double new_cost = current_cost - (dist / inflation_radius_);

                if (new_cost > 0.0)
                {
                    cost_map[nidx] = new_cost;
                    queue.push({nx, ny});
                    visited[nidx] = true;

                    // 비용을 occupancy 값으로 변환
                    inflated[nidx] = static_cast<int8_t>(new_cost * 100);
                }
            }
        }
    }

    local_costmap_.data = inflated;
}

bool SimplePathPlanner::is_path_blocked(
    const std::vector<std::pair<int, int>> &path)
{
    if (path.empty())
        return false;

    // 목적지에 가까우면 경로 차단 체크 스킵 (라이다가 목적지를 장애물로 감지하는 것을 방지)
    if (goal_received_)
    {
        double dist_to_goal = std::hypot(
            current_goal_.position.x - current_pose_.position.x,
            current_goal_.position.y - current_pose_.position.y);

        double goal_threshold = 0.5; // 50cm 이내에서는 경로 차단 체크 안 함

        if (dist_to_goal <= goal_threshold)
        {
            static rclcpp::Time last_skip_log{0, 0, RCL_ROS_TIME};
            double log_elapsed = (this->now() - last_skip_log).seconds();
            if (log_elapsed > 2.0)
            {
                
                // RCLCPP_INFO(this->get_logger(),
                //     "Path block check skipped: Near goal (%.2fm < %.2fm)",
                //     dist_to_goal, goal_threshold);
                last_skip_log = this->now();
            }
            return false;
        }
    }

    // 로봇의 현재 방향 계산
    double robot_yaw = atan2(
        2.0 * current_pose_.orientation.w * current_pose_.orientation.z,
        1.0 - 2.0 * current_pose_.orientation.z * current_pose_.orientation.z);

    double rx = current_pose_.position.x;
    double ry = current_pose_.position.y;

    // 로봇 앞쪽 30cm 이내의 경로 포인트만 체크
    double check_distance = 0.30; // 30cm
    int checked_points = 0;

    for (size_t i = 0; i < path.size(); i++)
    {
        auto world_pos = grid_to_world(path[i].first, path[i].second);

        // 로봇 기준 좌표로 변환
        double dx = world_pos.first - rx;
        double dy = world_pos.second - ry;

        double x_robot = cos(robot_yaw) * dx + sin(robot_yaw) * dy;  // 로봇 앞쪽 방향
        double y_robot = -sin(robot_yaw) * dx + cos(robot_yaw) * dy; // 로봇 좌측 방향

        // 로봇 앞쪽에 있고 (x_robot > 0), 30cm 이내에 있는 경로만 체크
        if (x_robot > 0 && x_robot < check_distance && std::abs(y_robot) < check_distance)
        {
            checked_points++;

            if (is_local_costmap_occupied(path[i]))
            {
                int lx = (world_pos.first - local_costmap_.info.origin.position.x) / resolution_;
                int ly = (world_pos.second - local_costmap_.info.origin.position.y) / resolution_;
                int idx = ly * local_costmap_.info.width + lx;
                int8_t cost = local_costmap_.data[idx];

                RCLCPP_WARN(this->get_logger(),
                    "Path blocked at waypoint %zu (forward: %.2fm, lateral: %.2fm, cost: %d/100)",
                    i, x_robot, y_robot, cost);
                return true;
            }
        }
    }

    // 디버그: 체크한 포인트 수 로깅 (2초마다)
    static rclcpp::Time last_check_log{0, 0, RCL_ROS_TIME};
    double log_elapsed = (this->now() - last_check_log).seconds();
    if (log_elapsed > 2.0)
    {
        // RCLCPP_DEBUG(this->get_logger(),
        //     "Path block check: checked %d points in front 30cm zone", checked_points);
        last_check_log = this->now();
    }

    return false;
}

void SimplePathPlanner::replan_if_needed()
{
    if (!goal_received_ || !pose_received_ || !map_received_)
    {
        RCLCPP_WARN(this->get_logger(), "Cannot replan: missing data");
        return;
    }

    //마지막 재계획 후 cooldown 시간 이내에는 재계획 금지 (경로 널뛰기 방지)
    double elapsed = (this->now() - last_replan_time_).seconds();
    if (elapsed < replan_cooldown_)
    {
        // 쿨다운 중 (너무 자주 출력되지 않도록 1초에 한 번만 출력)
        static rclcpp::Time last_cooldown_log{0, 0, RCL_ROS_TIME};
        double log_elapsed = (this->now() - last_cooldown_log).seconds();
        if (log_elapsed > 1.0)
        {
            RCLCPP_INFO(this->get_logger(),
                "  Replan blocked by cooldown (%.3fs elapsed, need %.3fs)",
                elapsed, replan_cooldown_);
            last_cooldown_log = this->now();
        }
        return;
    }

    // 목적지에 거의 도달했으면 재계획 금지
    double dist_to_goal = std::hypot(
        current_goal_.position.x - current_pose_.position.x,
        current_goal_.position.y - current_pose_.position.y);

    double goal_threshold = 0.5; // 50cm 이내에서는 재계획 금지 (각도 조정 중 경로 변경 방지)

    if (dist_to_goal <= goal_threshold)
    {
        static rclcpp::Time last_near_goal_log{0, 0, RCL_ROS_TIME};
        double log_elapsed = (this->now() - last_near_goal_log).seconds();
        if (log_elapsed > 1.0)
        {
            RCLCPP_INFO(this->get_logger(),
                "  Replan blocked: Near goal (%.2fm < %.2fm), maintaining current path",
                dist_to_goal, goal_threshold);
            last_near_goal_log = this->now();
        }
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Replanning path from current position...");

    // 마지막 재계획 시간 업데이트
    last_replan_time_ = this->now();

    // 장애물 회피 시에는 기존 경로 관성을 제거하여 새로운 길을 찾도록 유도
    current_path_set_.clear();

    // 현재 위치에서 goal까지 새 경로 계획
    auto new_path = plan_path(current_pose_, current_goal_);

    if (!new_path.empty())
    {
        current_path_ = new_path;

        // current_path_set_ 업데이트
        current_path_set_.clear();
        for (const auto& p : current_path_) {
            current_path_set_.insert(key(p));
        }

        publish_path(current_path_);

        // 새 경로도 즉시 체크해서 여전히 막혀있으면 path_blocked_ 유지
        if (!is_path_blocked(current_path_)) {
            path_blocked_ = false;
            RCLCPP_INFO(this->get_logger(),
                "Replanning successful! New path has %zu waypoints",
                new_path.size());
        } else {
            RCLCPP_WARN(this->get_logger(),
                "Replanned path still has obstacles. Will retry on next scan.");
        }
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(),
            "Replanning failed! No valid path found. Keeping old path.");
        // 기존 경로 유지, path_blocked_는 true로 유지되어 다음 스캔에서 재시도
    }
}


double SimplePathPlanner::heuristic(
    const std::pair<int, int> &a,
    const std::pair<int, int> &b)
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
            if (dx == 0 && dy == 0)
                continue;
            int nx = p.first + dx;
            int ny = p.second + dy;
            if (dx != 0 && dy != 0)
            {
                if (is_occupied({p.first + dx, p.second}) ||
                    is_occupied({p.first, p.second + dy}))
                    continue;
            }
            neighbors.emplace_back(nx, ny);
        }
    return neighbors;
}

bool SimplePathPlanner::is_occupied(const std::pair<int, int> &p)
{
    if (p.first < 0 || p.second < 0 ||
        p.first >= width_ || p.second >= height_)
        return true; // 맵 밖은 장애물로 취급하여 경로가 맵 밖으로 나가지 못하도록

    int idx = p.second * width_ + p.first;
    return map_data_.data[idx] > 50;
}

std::pair<int, int>
SimplePathPlanner::world_to_grid(double x, double y)
{
    int gx = static_cast<int>((x - origin_.position.x) / resolution_);
    int gy = static_cast<int>((y - origin_.position.y) / resolution_);
    return {gx, gy};
}

std::pair<double, double>
SimplePathPlanner::grid_to_world(int gx, int gy)
{
    double x = gx * resolution_ + origin_.position.x;
    double y = gy * resolution_ + origin_.position.y;
    return {x, y};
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
    msg.header.stamp = this->now();

    for (size_t i = 0; i < path.size(); i++)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg.header;

        auto wp = grid_to_world(path[i].first, path[i].second);
        pose.pose.position.x = wp.first;
        pose.pose.position.y = wp.second;

        // 경로 마지막 점에는 goal의 orientation 설정
        if (i == path.size() - 1 && goal_received_)
        {
            pose.pose.orientation = current_goal_.orientation;
        }
        else
        {
            // 중간 점들은 기본 orientation 
            pose.pose.orientation.w = 1.0;
        }

        msg.poses.push_back(pose);
    }

    path_pub_->publish(msg);
}

long long SimplePathPlanner::key(const std::pair<int, int> &p) const
{
    return (static_cast<long long>(p.first) << 32) | p.second;
}

// BFS 기반 global costmap
void SimplePathPlanner::compute_global_costmap()
{
    int total_cells = width_ * height_;
    global_costmap_.assign(total_cells, 0.0);

    // BFS를 사용하여 각 셀에서 가장 가까운 장애물까지의 거리 계산
    std::queue<std::pair<int, int>> queue;
    std::vector<double> distance_map(total_cells, -1.0);

    // 모든 장애물을 큐에 추가
    for (int y = 0; y < height_; y++)
    {
        for (int x = 0; x < width_; x++)
        {
            int idx = y * width_ + x;
            if (map_data_.data[idx] > 50)
            {
                queue.push({x, y});
                distance_map[idx] = 0.0;
                global_costmap_[idx] = 1.0; // 장애물 = 최대 비용
            }
        }
    }

    // BFS로 거리 전파
    while (!queue.empty())
    {
        auto [x, y] = queue.front();
        queue.pop();

        int idx = y * width_ + x;
        double current_dist = distance_map[idx];

        // 8방향 탐색
        for (int dy = -1; dy <= 1; dy++)
        {
            for (int dx = -1; dx <= 1; dx++)
            {
                if (dx == 0 && dy == 0)
                    continue;

                int nx = x + dx;
                int ny = y + dy;

                if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_)
                    continue;

                int nidx = ny * width_ + nx;
                if (distance_map[nidx] >= 0.0)
                    continue; // 이미 방문함

                double step_dist = (dx != 0 && dy != 0) ? 1.414 : 1.0;
                double new_dist = current_dist + step_dist * resolution_;

                distance_map[nidx] = new_dist;
                queue.push({nx, ny});

                // 거리 기반 비용 계산 
                if (new_dist < inflation_radius_)
                {
                    double cost = std::exp(-cost_scaling_factor_ * new_dist / inflation_radius_);
                    global_costmap_[nidx] = cost;
                }
            }
        }
    }

    global_costmap_ready_ = true;
}

double SimplePathPlanner::get_global_cost(const std::pair<int, int> &pos)
{
    if (!global_costmap_ready_)
        return 0.0;

    if (pos.first < 0 || pos.second < 0 ||
        pos.first >= width_ || pos.second >= height_)
        return 1.0; // 맵 밖 = 높은 비용

    int idx = pos.second * width_ + pos.first;
    return global_costmap_[idx];
}

double SimplePathPlanner::get_local_cost(const std::pair<int, int> &grid)
{
    auto world = grid_to_world(grid.first, grid.second);

    int lx = (world.first - local_costmap_.info.origin.position.x) / resolution_;
    int ly = (world.second - local_costmap_.info.origin.position.y) / resolution_;

    if (lx < 0 || ly < 0 ||
        lx >= (int)local_costmap_.info.width ||
        ly >= (int)local_costmap_.info.height)
        return 0.0; // 로컬 맵 밖

    int idx = ly * local_costmap_.info.width + lx;
    return local_costmap_.data[idx] / 100.0; 
}

void SimplePathPlanner::finish()
{
    // TODO: Implement finish logic if needed
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimplePathPlanner>());

    rclcpp::shutdown();
    return 0;
}
