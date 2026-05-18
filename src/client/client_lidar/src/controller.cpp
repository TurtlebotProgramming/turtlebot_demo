#include "../include/hyun_lidar/controller.hpp"
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "lifecycle_msgs/srv/change_state.hpp"

#include <cmath>
#include <thread>
#include <chrono>

using std::placeholders::_1;
// ros2 lifecycle set /controller configure && ros2 lifecycle set /controller activate
// // ros2 lifecycle set /localizer configure && ros2 lifecycle set /localizer activate
/*
Pure Pursuit - 목표점을 로봇 기준 좌표계로 변환, 현재 로봇 위치에서 일정 거리 떨어진 목표점 선택, 곡률 기반 조향
*/
PurePursuitController::PurePursuitController()
    : LifecycleNode("pure_pursuit_controller"),
      sensor_qos_(rclcpp::SensorDataQoS())
{
    /* 파라미터 */
    lookahead_distance_ = 0.2;
    max_linear_vel_ = 0.01;
    max_angular_vel_ = 1.5;
    last_found_idx_ = 0;

    RCLCPP_INFO(this->get_logger(), "Pure Pursuit Controller  created");
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_configure(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(this->get_logger(), "Configuring Pure Pursuit Controller");

    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.transient_local();
    qos.reliable();

    // Subscribers
    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/planned_pathpub", 10,
        std::bind(&PurePursuitController::path_callback, this, _1));

    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/estimated_pose", 10,
        std::bind(&PurePursuitController::pose_callback, this, _1));

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", qos,
        std::bind(&PurePursuitController::map_callback, this, _1));

    enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/controller_enable", 10,
        std::bind(&PurePursuitController::enable_callback, this, _1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel", sensor_qos_);

    tunnel_exit_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/tunnel_exit", 10);

    PD_start = this->create_publisher<std_msgs::msg::Bool>(
        "/PD_start", 10);

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&PurePursuitController::control_loop, this));

    // Service clients for lifecycle control
    planner_client_ = this->create_client<lifecycle_msgs::srv::ChangeState>("/planner/change_state");
    localizer_client_ = this->create_client<lifecycle_msgs::srv::ChangeState>("/localizer/change_state");

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_activate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(this->get_logger(), "Activating Pure Pursuit Controller");

    // Publisher 활성화
    cmd_pub_->on_activate();
    tunnel_exit_pub_->on_activate();

    // 노드 시작 시간 기록
    node_start_time_ = this->now();

    // 상태 초기화
    has_path_ = false;
    has_pose_ = false;
    pose_count_ = 0;
    auto_start_logged_ = false;
    goal_reached_mode_ = false; // 목적지 도달 직진 모드 초기화

    RCLCPP_INFO(this->get_logger(), "Pure Pursuit Controller 활성화");
    RCLCPP_INFO(this->get_logger(), "Waiting for: Map + %d stable poses + %.1fs TF warm-up",
                min_pose_count_, startup_delay_);

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_deactivate(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(this->get_logger(), "Deactivating Pure Pursuit Controller");

    // 로봇 정지
    stop_robot();

    // Publisher 비활성화
    cmd_pub_->on_deactivate();
    tunnel_exit_pub_->on_deactivate();

    RCLCPP_INFO(this->get_logger(), "Pure Pursuit Controller INACTIVE");

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
PurePursuitController::on_cleanup(const rclcpp_lifecycle::State &)
{
    RCLCPP_INFO(this->get_logger(), "Cleaning up Pure Pursuit Controller");

    // 리소스 해제
    timer_.reset();
    path_sub_.reset();
    pose_sub_.reset();
    map_sub_.reset();
    enable_sub_.reset();
    cmd_pub_.reset();
    tunnel_exit_pub_.reset();

    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
}

PurePursuitController::~PurePursuitController()
{
    // 노드 종료 시 로봇 정지

    geometry_msgs::msg::Twist stop_cmd;
    stop_cmd.linear.x = 0.0;
    stop_cmd.linear.y = 0.0;
    stop_cmd.linear.z = 0.0;
    stop_cmd.angular.x = 0.0;
    stop_cmd.angular.y = 0.0;
    stop_cmd.angular.z = 0.0;

    for (int i = 0; i < 5; i++)
    {
        cmd_pub_->publish(stop_cmd);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void PurePursuitController::path_callback(
    const nav_msgs::msg::Path::SharedPtr msg)
{
    current_path_ = *msg;
    has_path_ = !msg->poses.empty();
    last_found_idx_ = 0;

    if (!path_origin_set_)
    {
        path_origin_pose_ = msg->poses.front().pose;
        path_origin_yaw_ = tf2::getYaw(path_origin_pose_.orientation);
        path_origin_set_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "Path origin set to (%.3f, %.3f, yaw=%.3f)",
                    path_origin_pose_.position.x,
                    path_origin_pose_.position.y,
                    path_origin_yaw_);
    }

    RCLCPP_INFO(this->get_logger(),
                "Received path with %zu points", msg->poses.size());

    for (auto &pose_stamped : current_path_.poses)
    {
        pose_stamped.pose.position.x -= path_origin_pose_.position.x;
        pose_stamped.pose.position.y -= path_origin_pose_.position.y;
    }

    // 안전 체크 후에만 즉시 제어 시작
    double elapsed = (this->now() - node_start_time_).seconds();

    if (has_path_ && has_pose_ && is_safe_to_start())
    {
        RCLCPP_INFO(this->get_logger(),
                    " Starting path following immediately (elapsed: %.1fs)", elapsed);
        control_loop();
    }
    else if (has_path_ && has_pose_ && !is_safe_to_start())
    {
        RCLCPP_WARN(this->get_logger(),
                    "Path received but waiting for safety conditions (elapsed: %.1fs):", elapsed);
        RCLCPP_WARN(this->get_logger(), "  - TF warm-up: %s (%.1fs / %.1fs)",
                    elapsed >= startup_delay_ ? "YES" : " NO",
                    elapsed, startup_delay_);
        RCLCPP_WARN(this->get_logger(), "  - Map loaded: %s", has_map_ ? " YES" : " NO");
        RCLCPP_WARN(this->get_logger(), "  - Localization stable: %s (%d/%d poses)",
                    pose_count_ >= min_pose_count_ ? " YES" : " NO",
                    pose_count_, min_pose_count_);
        RCLCPP_WARN(this->get_logger(), "  - Controller enabled: %s", is_enabled_ ? " YES" : "NO");
    }
}

void PurePursuitController::pose_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    if (!path_origin_set_)
        return;

    // 새로운 pose를 변환하고 업데이트
    current_pose_ = msg->pose;
    current_pose_.position.x -= path_origin_pose_.position.x;
    current_pose_.position.y -= path_origin_pose_.position.y;

    double raw_yaw = tf2::getYaw(msg->pose.orientation);

    double relative_yaw = raw_yaw - path_origin_yaw_;

    // [-pi, pi] 정규화
    relative_yaw = std::atan2(std::sin(relative_yaw), std::cos(relative_yaw));

    current_yaw_ = relative_yaw;
    has_pose_ = true;

    // localization 안정화 체크용
    if (pose_count_ < min_pose_count_)
    {
        pose_count_++;
        if (pose_count_ == min_pose_count_)
        {
            RCLCPP_INFO(this->get_logger(),
                        " Localization stabilized (%d poses received)",
                        min_pose_count_);

            // 맵도 준비되었는지 확인하고 자동 시작 준비 완료 알림
            if (has_map_ && is_enabled_ && !auto_start_logged_)
            {
                RCLCPP_INFO(this->get_logger(),
                            "All safety conditions met - Ready to move when path is received");
                auto_start_logged_ = true;
            }
        }
    }
}

void PurePursuitController::map_callback(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    if (!has_map_)
    {
        has_map_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "Map received (%dx%d, resolution: %.3f)",
                    msg->info.width, msg->info.height, msg->info.resolution);

        // Localization도 준비되었는지 확인하고 자동 시작 준비 완료 알림
        if (pose_count_ >= min_pose_count_ && is_enabled_ && !auto_start_logged_)
        {
            RCLCPP_INFO(this->get_logger(),
                        "All safety conditions met - Ready to move when path is received");
            auto_start_logged_ = true;
        }
    }
}

void PurePursuitController::enable_callback(
    const std_msgs::msg::Bool::SharedPtr msg)
{
    bool prev_state = is_enabled_;
    is_enabled_ = msg->data;

    if (is_enabled_ && !prev_state)
    {
        RCLCPP_INFO(this->get_logger(), "Controller ENABLED - robot will move");
    }
    else if (!is_enabled_ && prev_state)
    {
        RCLCPP_WARN(this->get_logger(), "Controller DISABLED - stopping robot");
        stop_robot();
    }
}

bool PurePursuitController::is_safe_to_start()
{

    static rclcpp::Time last_safety_log{0, 0, RCL_ROS_TIME};
    double log_elapsed = (this->now() - last_safety_log).seconds();
    bool should_log = log_elapsed > 1.0;

    // TF 초기화 대기
    double elapsed = (this->now() - node_start_time_).seconds();
    if (elapsed < startup_delay_)
    {
        if (should_log)
        {
            RCLCPP_DEBUG(this->get_logger(),
                         "Safety check FAILED: Waiting for TF warm-up (%.1fs / %.1fs)",
                         elapsed, startup_delay_);
            last_safety_log = this->now();
        }
        return false;
    }

    // Map이 로드되었는지 확인
    if (!has_map_)
    {
        if (should_log)
        {
            RCLCPP_DEBUG(this->get_logger(),
                         "Safety check FAILED: Map not received yet");
            last_safety_log = this->now();
        }
        return false;
    }

    // Localization이 안정화되었는지 확인
    if (pose_count_ < min_pose_count_)
    {
        if (should_log)
        {
            RCLCPP_DEBUG(this->get_logger(),
                         "Safety check FAILED: Localization not stable (%d/%d poses)",
                         pose_count_, min_pose_count_);
            last_safety_log = this->now();
        }
        return false;
    }

    // 사용자가 명시적으로 활성화했는지 확인
    if (!is_enabled_)
    {
        if (should_log)
        {
            RCLCPP_DEBUG(this->get_logger(),
                         "Safety check FAILED: Controller is disabled");
            last_safety_log = this->now();
        }
        return false;
    }

    // 모든 조건이 만족되면 한 번만 로그 출력
    static bool safety_passed_logged = false;
    if (!safety_passed_logged)
    {
        RCLCPP_INFO(this->get_logger(),
                    " All safety checks PASSED (elapsed: %.1fs, map: %s, poses: %d/%d, enabled: %s)",
                    elapsed, has_map_ ? "YES" : "NO", pose_count_, min_pose_count_,
                    is_enabled_ ? "YES" : "NO");
        safety_passed_logged = true;
    }

    return true;
}

void PurePursuitController::control_loop()
{
    if (!has_path_ || !has_pose_)
        return;

    // 안전 체크
    if (!is_safe_to_start())
    {
        // 안전 체크 실패 시 로봇 정지
        static rclcpp::Time last_stop_log{0, 0, RCL_ROS_TIME};
        double stop_elapsed = (this->now() - last_stop_log).seconds();
        if (stop_elapsed > 1.0)
        {
            RCLCPP_DEBUG(this->get_logger(),
                         "Control loop blocked: 안전체크 실패");
            last_stop_log = this->now();
        }
        stop_robot(); // 정지 명령
        return;
    }

    // 첫 움직임 명령을 보낼 때 로그
    static bool first_move_logged = false;
    if (!first_move_logged)
    {
        RCLCPP_INFO(this->get_logger(),
                    "시작");
        first_move_logged = true;
    }

    double tx, ty;
    if (!find_lookahead_point(tx, ty))
    {
        // 목적지 도달 후 천천히 직진
        if (!goal_reached_mode_)
        {
            goal_reached_mode_ = true;
            goal_reached_time_ = this->now();
            RCLCPP_INFO(get_logger(), "목표 도달! Deactivating planner and localizer, starting 6s forward.");

            // Planner와 Localizer deactivate
            auto deactivate_request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
            deactivate_request->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE;

            // deactivate 요청
            if (planner_client_->wait_for_service(std::chrono::milliseconds(100)))
            {
                planner_client_->async_send_request(deactivate_request);
                RCLCPP_INFO(get_logger(), "Planner deactivate request sent");
            }
            else
            {
                RCLCPP_WARN(get_logger(), "Planner service not available");
            }

            if (localizer_client_->wait_for_service(std::chrono::milliseconds(100)))
            {
                localizer_client_->async_send_request(deactivate_request);
                RCLCPP_INFO(get_logger(), "Localizer deactivate request sent");
            }
            else
            {
                RCLCPP_WARN(get_logger(), "Localizer service not available");
            }
        }

        // 6초 경과 확인
        double elapsed = (this->now() - goal_reached_time_).seconds();

        geometry_msgs::msg::Twist cmd;
        if (elapsed < 4.0)
        {
            // 8초간 직진
            cmd.linear.x = 0.08;
            cmd.angular.z = 0.0;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "Forward motion: %.1fs / 6.0s", elapsed);
            if (elapsed >= 3.9)
            {
                std_msgs::msg::Bool pd_msg;
                pd_msg.data = true;
                PD_start->publish(pd_msg);
                RCLCPP_WARN(this->get_logger(), "경로 끝 pd 제어 시작 메시지 퍼블리시");
                cmd.linear.x = 0.0;
                cmd.angular.z = 0.0;
                cmd_pub_->publish(cmd);
            }
        }
        // else
        // {

        //     cmd.linear.x = 0.0;
        //     cmd.angular.z = 0.0;
        //     RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        //                          "Forward completed. Stopped.");
        // }
        cmd_pub_->publish(cmd);

        return;
    }

    auto cmd = calculate_control(tx, ty);

    static rclcpp::Time last_cmd_log{0, 0, RCL_ROS_TIME};
    double cmd_elapsed = (this->now() - last_cmd_log).seconds();
    if (cmd_elapsed > 10.0)
    {
        RCLCPP_DEBUG(this->get_logger(),
                     "Control: linear=%.2f, angular=%.2f, target=(%.2f,%.2f)",
                     cmd.linear.x, cmd.angular.z, tx, ty);
        last_cmd_log = this->now();
    }

    cmd_pub_->publish(cmd);
}

bool PurePursuitController::find_lookahead_point(double &tx, double &ty)
{
    if (current_path_.poses.empty())
    {
        return false;
    }

    double rx = current_pose_.position.x;
    double ry = current_pose_.position.y;

    // 가장 가까운 점 찾기 전체 경로에서
    size_t closest_idx = 0;
    double min_dist = std::numeric_limits<double>::max();

    // last_found_idx_ 주변을 넓게 탐색 (경로 점프 방지)
    size_t search_start = (last_found_idx_ > 20) ? last_found_idx_ - 20 : 0;
    size_t search_end = std::min(last_found_idx_ + 50, current_path_.poses.size());

    for (size_t i = search_start; i < search_end; ++i)
    {
        double px = current_path_.poses[i].pose.position.x;
        double py = current_path_.poses[i].pose.position.y;
        double dist = std::hypot(px - rx, py - ry);
        if (dist < min_dist)
        {
            min_dist = dist;
            closest_idx = i;
        }
    }

    // 혹시 놓쳤을 경우를 대비해 전체 탐색
    if (min_dist > 1.0)
    {
        for (size_t i = 0; i < current_path_.poses.size(); ++i)
        {
            double px = current_path_.poses[i].pose.position.x;
            double py = current_path_.poses[i].pose.position.y;
            double dist = std::hypot(px - rx, py - ry);
            if (dist < min_dist)
            {
                min_dist = dist;
                closest_idx = i;
            }
        }
    }

    last_found_idx_ = closest_idx;

    // Lookahead point 찾기
    double adaptive_lookahead = lookahead_distance_;

    // 경로 끝에 가까우면 lookahead 줄이기
    size_t remaining_points = current_path_.poses.size() - closest_idx;
    if (remaining_points < 10)
    {
        adaptive_lookahead = lookahead_distance_ * 0.5; /////////////////// 더 줄일지 말지
    }

    for (size_t i = closest_idx; i < current_path_.poses.size(); ++i)
    {
        double px = current_path_.poses[i].pose.position.x;
        double py = current_path_.poses[i].pose.position.y;
        double dist_from_robot = std::hypot(px - rx, py - ry);

        if (dist_from_robot >= adaptive_lookahead)
        {
            tx = px;
            ty = py;
            return true;
        }
    }

    // Lookahead 거리 내에 점이 없으면 마지막 점 사용
    double end_x = current_path_.poses.back().pose.position.x;
    double end_y = current_path_.poses.back().pose.position.y;
    double end_dist = std::hypot(end_x - rx, end_y - ry);

    // 목표 각도 가져오기
    auto goal_quat = current_path_.poses.back().pose.orientation;
    double goal_yaw = tf2::getYaw(goal_quat);
    double goal_yaw_relative = goal_yaw - path_origin_yaw_;
    goal_yaw_relative = std::atan2(std::sin(goal_yaw_relative), std::cos(goal_yaw_relative));

    // 현재 각도와의 차이
    double yaw_error = goal_yaw_relative - current_yaw_;
    yaw_error = std::atan2(std::sin(yaw_error), std::cos(yaw_error));

    // 거리 임계값
    double position_threshold = 0.25;// 0.55; // 15cm
    double angle_threshold = 0.14;    // 약 4도

    if (end_dist < position_threshold)
    {
        position_reached_ = true;

        if (std::abs(yaw_error) < angle_threshold)
        {
            // RCLCPP_INFO(this->get_logger(),
            //             "Goal reached! pos_err: %.2fcm, angle_err: %.1f°",
            //             end_dist * 100, yaw_error * 57.3);

            // 목적지 도달 - control_loop에서 직진 모드로 전환 
            return false;
        }
        else
        {
            // 위치는 도달, 각도 맞추기 위해 제자리 회전
            // 목적지를 목표로 설정 (calculate_control에서 position_reached_ 플래그로 제자리 회전 처리)
            tx = end_x;
            ty = end_y;
            return true;
        }
    }

    position_reached_ = false;

    // 아직 멀면 마지막 점을 목표로
    tx = end_x;
    ty = end_y;
    return true;
}

geometry_msgs::msg::Twist
PurePursuitController::calculate_control(double tx, double ty)
{
    geometry_msgs::msg::Twist cmd;

    double rx = current_pose_.position.x;
    double ry = current_pose_.position.y;
    double yaw = current_yaw_;

    // 위치 도달 후 각도 맞추기 모드
    if (position_reached_)
    {
        auto goal_quat = current_path_.poses.back().pose.orientation;
        double goal_yaw = tf2::getYaw(goal_quat);
        double goal_yaw_relative = goal_yaw - path_origin_yaw_;
        goal_yaw_relative = std::atan2(std::sin(goal_yaw_relative), std::cos(goal_yaw_relative));

        double yaw_error = goal_yaw_relative - current_yaw_;
        yaw_error = std::atan2(std::sin(yaw_error), std::cos(yaw_error));

        // 제자리 회전
        cmd.linear.x = 0.0;
        cmd.angular.z = std::clamp(2.0 * yaw_error, -0.5, 0.5); // 천천히 회전

        return cmd;
    }

    double dx = tx - rx;
    double dy = ty - ry;

    double x_rel = cos(yaw) * dx + sin(yaw) * dy;
    double y_rel = -sin(yaw) * dx + cos(yaw) * dy;

    // 목표가 뒤에 있으면 회전만
    double alpha = atan2(y_rel, x_rel);

    if (std::abs(alpha) > M_PI / 2)
    {
        cmd.linear.x = 0.0;
        cmd.angular.z = std::clamp(
            2.0 * alpha,
            -max_angular_vel_,
            max_angular_vel_);
        return cmd;
    }

    // 거리
    double dist = std::hypot(x_rel, y_rel);

    // 일정한 속도 유지
    double speed = max_linear_vel_;

    // 각도가 매우 클 때만 감속 (90도 이상)
    if (std::abs(alpha) > M_PI / 2)
        speed *= 0.3;

    speed = std::max(0.1, speed);

    double curvature = 2.0 * y_rel / (dist * dist);

    cmd.linear.x = speed;
    cmd.angular.z = std::clamp(
        curvature * speed,
        -max_angular_vel_,
        max_angular_vel_);

    return cmd;
}

void PurePursuitController::stop_robot()
{
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    cmd_pub_->publish(cmd);
}

double PurePursuitController::normalize_angle(double angle)
{
    while (angle > M_PI)
        angle -= 2.0 * M_PI;
    while (angle < -M_PI)
        angle += 2.0 * M_PI;
    return angle;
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
