#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>

#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>

#include <vector>

class PurePursuitController : public rclcpp_lifecycle::LifecycleNode
{
public:
    PurePursuitController();
    ~PurePursuitController();

    // Lifecycle 콜백
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_configure(const rclcpp_lifecycle::State &);

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_activate(const rclcpp_lifecycle::State &);

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_deactivate(const rclcpp_lifecycle::State &);

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_cleanup(const rclcpp_lifecycle::State &);

private:
    // ROS 콜백
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg);
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void enable_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    // 제어 루프
    void control_loop();
    bool is_safe_to_start();

    // Pure Pursuit 로직
    bool find_lookahead_point(double &tx, double &ty);
    geometry_msgs::msg::Twist calculate_control(double tx, double ty);
    void stop_robot();

    double normalize_angle(double angle);

private:
    // 파라미터
    double lookahead_distance_;
    double max_linear_vel_;
    double max_angular_vel_;
    double path_origin_yaw_ = 0.0;
    double current_yaw_ = 0.0;
    bool path_origin_set_ = false;

    nav_msgs::msg::Path current_path_;
    geometry_msgs::msg::Pose current_pose_;
    bool has_path_{false};
    bool has_pose_{false};
    bool has_map_{false};
    bool is_enabled_{true}; // 자동 시작
    int pose_count_{0};
    size_t last_found_idx_;
    geometry_msgs::msg::Pose path_origin_pose_;
    bool auto_start_logged_{false};
    bool position_reached_{false};         // 위치 도달 여부 각도 맞추기 전
    bool goal_reached_signal_sent_{false}; // 목적지 도달 신호 발행 여부 (중복 방지)
    bool goal_reached_mode_{false};        // 목적지 도달 후 직진 모드
    rclcpp::Time goal_reached_time_;       // 목적지 도달 시간
    rclcpp::Time node_start_time_;         // 노드 시작 시간
    bool PD_start_flag{false};
    // 안전 파라미터
    int min_pose_count_{10};    // 시작 전 최소 pose 수신 횟수
    double startup_delay_{5.0}; // TF 안정화 대기 시간

    /* ROS 통신 */
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
    rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr tunnel_exit_pub_; // 터널 출구 도달 신호
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr PD_start;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::QoS sensor_qos_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;

    // Lifecycle 제어용 service clients
    rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr planner_client_;
    rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr localizer_client_;
};
