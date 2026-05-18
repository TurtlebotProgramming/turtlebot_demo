#include "client_pathplanner/purepursuit_controller.hpp"
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <cmath>
#include <thread>
#include <chrono>

using std::placeholders::_1;

PurePursuitController::PurePursuitController()
    : LifecycleNode("pure_pursuit_controller"),
      sensor_qos_(rclcpp::SensorDataQoS())
{
    RCLCPP_INFO(get_logger(), "Pure Pursuit Controller created");
}

PurePursuitController::~PurePursuitController()
{
    geometry_msgs::msg::Twist stop;
    for (int i = 0; i < 5 && cmd_pub_; i++)
    {
        cmd_pub_->publish(stop);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

// ── Lifecycle ─────────────────────────────────────────────────────────────────

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_configure(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(get_logger(), "Configuring");

    declare_parameter("lookahead_distance", 0.3);
    declare_parameter("max_linear_vel",     0.1);
    declare_parameter("max_angular_vel",    1.5);
    declare_parameter("goal_tolerance",     0.15);
    declare_parameter("dist_scale",         1.0);
    declare_parameter("startup_delay",      3.0);
    declare_parameter("min_pose_count",     10);

    get_parameter("lookahead_distance", lookahead_distance_);
    get_parameter("max_linear_vel",     max_linear_vel_);
    get_parameter("max_angular_vel",    max_angular_vel_);
    get_parameter("goal_tolerance",     goal_tolerance_);
    get_parameter("dist_scale",         dist_scale_);
    get_parameter("startup_delay",      startup_delay_);
    get_parameter("min_pose_count",     min_pose_count_);

    rclcpp::QoS map_qos(rclcpp::KeepLast(1));
    map_qos.transient_local().reliable();

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/planned_pathpub", 10,
        std::bind(&PurePursuitController::path_callback, this, _1));

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/estimated_pose", 10,
        std::bind(&PurePursuitController::pose_callback, this, _1));

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos,
        std::bind(&PurePursuitController::map_callback, this, _1));

    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/controller_enable", 10,
        std::bind(&PurePursuitController::enable_callback, this, _1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", sensor_qos_);

    timer_ = create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&PurePursuitController::control_loop, this));

    planner_client_  = create_client<lifecycle_msgs::srv::ChangeState>("/planner/change_state");
    localizer_client_ = create_client<lifecycle_msgs::srv::ChangeState>("/localizer/change_state");

    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_activate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(get_logger(), "Activating");
    cmd_pub_->on_activate();
    node_start_time_ = now();
    has_path_ = has_pose_ = has_map_ = goal_reached_ = false;
    pose_count_ = 0;
    auto_start_logged_ = false;
    RCLCPP_INFO(get_logger(), "Waiting: map + %d stable poses + %.1fs TF warm-up",
                min_pose_count_, startup_delay_);
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_deactivate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(get_logger(), "Deactivating");
    stop_robot();
    cmd_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_cleanup(const rclcpp_lifecycle::State &)
{
    timer_.reset();
    path_sub_.reset();
    pose_sub_.reset();
    map_sub_.reset();
    enable_sub_.reset();
    cmd_pub_.reset();
    return CallbackReturn::SUCCESS;
}

// ── Callbacks ─────────────────────────────────────────────────────────────────

void PurePursuitController::path_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    if (msg->poses.empty()) return;

    if (!path_origin_set_)
    {
        path_origin_pose_ = msg->poses.front().pose;
        path_origin_yaw_  = tf2::getYaw(path_origin_pose_.orientation);
        path_origin_set_  = true;
        RCLCPP_INFO(get_logger(), "Path origin set (%.3f, %.3f, yaw=%.3f)",
                    path_origin_pose_.position.x,
                    path_origin_pose_.position.y,
                    path_origin_yaw_);
    }

    current_path_ = *msg;
    for (auto &ps : current_path_.poses)
    {
        ps.pose.position.x -= path_origin_pose_.position.x;
        ps.pose.position.y -= path_origin_pose_.position.y;
    }

    has_path_    = true;
    goal_reached_ = false;

    RCLCPP_INFO(get_logger(), "Received path with %zu points", msg->poses.size());
}

void PurePursuitController::pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    if (!path_origin_set_) return;

    current_pose_ = msg->pose;
    current_pose_.position.x -= path_origin_pose_.position.x;
    current_pose_.position.y -= path_origin_pose_.position.y;

    double raw_yaw = tf2::getYaw(msg->pose.orientation);
    current_yaw_ = std::atan2(std::sin(raw_yaw - path_origin_yaw_),
                               std::cos(raw_yaw - path_origin_yaw_));
    has_pose_ = true;

    if (pose_count_ < min_pose_count_)
    {
        if (++pose_count_ == min_pose_count_)
        {
            RCLCPP_INFO(get_logger(), "Localization stabilized (%d poses)", min_pose_count_);
            if (has_map_ && is_enabled_ && !auto_start_logged_)
            {
                RCLCPP_INFO(get_logger(), "All safety conditions met");
                auto_start_logged_ = true;
            }
        }
    }
}

void PurePursuitController::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    if (!has_map_)
    {
        has_map_ = true;
        RCLCPP_INFO(get_logger(), "Map received (%dx%d)", msg->info.width, msg->info.height);
        if (pose_count_ >= min_pose_count_ && is_enabled_ && !auto_start_logged_)
        {
            RCLCPP_INFO(get_logger(), "All safety conditions met");
            auto_start_logged_ = true;
        }
    }
}

void PurePursuitController::enable_callback(const std_msgs::msg::Bool::SharedPtr msg)
{
    bool prev = is_enabled_;
    is_enabled_ = msg->data;
    if (is_enabled_ && !prev)
        RCLCPP_INFO(get_logger(), "Controller ENABLED");
    else if (!is_enabled_ && prev)
    {
        RCLCPP_WARN(get_logger(), "Controller DISABLED - stopping");
        stop_robot();
    }
}


bool PurePursuitController::is_safe_to_start()
{
    double elapsed = (now() - node_start_time_).seconds();
    return elapsed >= startup_delay_
        && has_map_
        && pose_count_ >= min_pose_count_
        && is_enabled_;
}

void PurePursuitController::stop_robot()
{
    if (cmd_pub_ && cmd_pub_->is_activated())
        cmd_pub_->publish(geometry_msgs::msg::Twist{});
}

// ── Pure Pursuit

std::tuple<double, double, double>
PurePursuitController::closest_point_on_segment(
    double px, double py,
    double ax, double ay,
    double bx, double by)
{
    double dx = bx - ax, dy = by - ay;
    double seg_len_sq = dx * dx + dy * dy;
    if (seg_len_sq == 0.0)
        return {ax, ay, 0.0};
    double t = ((px - ax) * dx + (py - ay) * dy) / seg_len_sq;
    t = std::clamp(t, 0.0, 1.0);
    return {ax + t * dx, ay + t * dy, t};
}

std::optional<std::pair<double, double>>
PurePursuitController::find_lookahead_point(
    double rx, double ry,
    const std::vector<std::pair<double, double>> &path,
    double lookahead_dist)
{
    if (path.size() < 2)
        return std::nullopt;

    // Find closest point on path
    int best_seg = 0;
    double best_t = 0.0;
    double best_dist = std::numeric_limits<double>::infinity();

    for (size_t i = 0; i < path.size() - 1; ++i)
    {
        auto [cx, cy, t] = closest_point_on_segment(
            rx, ry,
            path[i].first, path[i].second,
            path[i+1].first, path[i+1].second);
        double d = std::hypot(cx - rx, cy - ry);
        if (d < best_dist)
        {
            best_dist = d;
            best_seg  = static_cast<int>(i);
            best_t    = t;
        }
    }

    // Traverse from closest point outward until lookahead_dist is reached
    double remain = lookahead_dist;

    double ax = path[best_seg].first,  ay = path[best_seg].second;
    double bx = path[best_seg+1].first, by = path[best_seg+1].second;
    double cx = ax + best_t * (bx - ax);
    double cy = ay + best_t * (by - ay);

    double seg_remain = std::hypot(bx - cx, by - cy);
    if (seg_remain >= remain)
    {
        double frac = (seg_remain > 0.0) ? remain / seg_remain : 0.0;
        return std::make_pair(cx + frac * (bx - cx), cy + frac * (by - cy));
    }
    remain -= seg_remain;

    for (int i = best_seg + 1; i < static_cast<int>(path.size()) - 1; ++i)
    {
        double sax = path[i].first,   say = path[i].second;
        double sbx = path[i+1].first, sby = path[i+1].second;
        double seg_len = std::hypot(sbx - sax, sby - say);
        if (seg_len >= remain)
        {
            double frac = (seg_len > 0.0) ? remain / seg_len : 0.0;
            return std::make_pair(sax + frac * (sbx - sax), say + frac * (sby - say));
        }
        remain -= seg_len;
    }

    return std::make_pair(path.back().first, path.back().second);
}

bool PurePursuitController::pure_pursuit()
{
    double rx = current_pose_.position.x;
    double ry = current_pose_.position.y;
    double ryaw = current_yaw_;

    // Build flat path
    std::vector<std::pair<double, double>> path;
    path.reserve(current_path_.poses.size());
    for (const auto &ps : current_path_.poses)
        path.emplace_back(ps.pose.position.x, ps.pose.position.y);

    double goal_x = path.back().first;
    double goal_y = path.back().second;
    double dist_to_goal = std::hypot(goal_x - rx, goal_y - ry);

    if (dist_to_goal < goal_tolerance_)
    {
        stop_robot();
        return true;  // goal reached
    }

    auto lookahead = find_lookahead_point(rx, ry, path, lookahead_distance_);
    if (!lookahead)
    {
        stop_robot();
        return false;
    }

    double lx = lookahead->first;
    double ly = lookahead->second;

    double dx = lx - rx;
    double dy = ly - ry;
    double x_r =  std::cos(ryaw) * dx + std::sin(ryaw) * dy;
    double y_r = -std::sin(ryaw) * dx + std::cos(ryaw) * dy;

    geometry_msgs::msg::Twist cmd;

    if (x_r < 0.0)
    {
        // Target is behind — rotate in place
        double heading_error_deg = std::atan2(y_r, x_r) * 180.0 / M_PI;
        cmd.linear.x  = 0.0;
        cmd.angular.z = std::copysign(max_angular_vel_, heading_error_deg);
        cmd_pub_->publish(cmd);
        return false;
    }

    double heading_error_deg = std::atan2(y_r, x_r) * 180.0 / M_PI;

    double v = max_linear_vel_ * std::min(1.0, dist_to_goal / dist_scale_);
    double w = std::clamp(heading_error_deg / 30.0 * max_angular_vel_,
                          -max_angular_vel_, max_angular_vel_);

    cmd.linear.x  = v;
    cmd.angular.z = w;
    cmd_pub_->publish(cmd);
    return false;
}

// ── Control loop ──────────────────────────────────────────────────────────────

void PurePursuitController::control_loop()
{
    if (!has_path_ || !has_pose_)
        return;

    if (!is_safe_to_start())
    {
        stop_robot();
        return;
    }

    if (goal_reached_)
        return;

    static bool first_move = false;
    if (!first_move)
    {
        RCLCPP_INFO(get_logger(), "Starting path following");
        first_move = true;
    }

    bool reached = pure_pursuit();

    if (reached && !goal_reached_)
    {
        goal_reached_ = true;
        RCLCPP_INFO(get_logger(), "Goal reached! Deactivating planner and localizer.");

        auto req = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
        req->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE;

        if (planner_client_->wait_for_service(std::chrono::milliseconds(100)))
            planner_client_->async_send_request(req);
        if (localizer_client_->wait_for_service(std::chrono::milliseconds(100)))
            localizer_client_->async_send_request(req);
    }
}


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PurePursuitController>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
