#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>

#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>

#include <optional>
#include <tuple>
#include <vector>

class PurePursuitController : public rclcpp_lifecycle::LifecycleNode
{
public:
    PurePursuitController();
    ~PurePursuitController();

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_configure(const rclcpp_lifecycle::State &) override;

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_activate(const rclcpp_lifecycle::State &) override;

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_deactivate(const rclcpp_lifecycle::State &) override;

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_cleanup(const rclcpp_lifecycle::State &) override;

private:
    /* ROS callbacks */
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg);
    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void enable_callback(const std_msgs::msg::Bool::SharedPtr msg);

    /* Control */
    void control_loop();
    bool is_safe_to_start();
    void stop_robot();

    /* Pure Pursuit (Python-equivalent) */
    std::tuple<double, double, double> closest_point_on_segment(
        double px, double py,
        double ax, double ay,
        double bx, double by);

    std::optional<std::pair<double, double>> find_lookahead_point(
        double rx, double ry,
        const std::vector<std::pair<double, double>> &path,
        double lookahead_dist);

    bool pure_pursuit();

    /* Subscribers / Publishers */
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
    rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr planner_client_;
    rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr localizer_client_;

    /* State */
    nav_msgs::msg::Path current_path_;
    geometry_msgs::msg::Pose current_pose_;
    double current_yaw_ = 0.0;

    bool has_path_ = false;
    bool has_pose_ = false;
    bool has_map_ = false;
    bool is_enabled_ = false;
    bool goal_reached_ = false;

    /* Path origin (coordinate normalization) */
    geometry_msgs::msg::Pose path_origin_pose_;
    double path_origin_yaw_ = 0.0;
    bool path_origin_set_ = false;

    /* Safety */
    rclcpp::Time node_start_time_;
    int pose_count_ = 0;
    bool auto_start_logged_ = false;

    /* Parameters */
    double lookahead_distance_ = 0.3;
    double max_linear_vel_ = 0.1;
    double max_angular_vel_ = 1.5;
    double goal_tolerance_ = 0.15;
    double dist_scale_ = 1.0;
    double startup_delay_ = 3.0;
    int min_pose_count_ = 10;

    rclcpp::SensorDataQoS sensor_qos_;
};
