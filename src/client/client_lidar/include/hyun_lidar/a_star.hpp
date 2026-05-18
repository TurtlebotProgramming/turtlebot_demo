#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <utility>

/* A* 우선순위 큐용 구조체 */
struct NodeCost
{
    double cost;
    std::pair<int, int> pos;

    bool operator>(const NodeCost &other) const
    {
        return cost > other.cost;
    }
};

class SimplePathPlanner : public rclcpp::Node
{
public:
    SimplePathPlanner();

private:
    /* ROS 콜백 */
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    /* A* 관련 함수 */
    std::vector<std::pair<int, int>> plan_path(
        const geometry_msgs::msg::Pose &start,
        const geometry_msgs::msg::Pose &goal);

    double heuristic(const std::pair<int, int> &a,
                     const std::pair<int, int> &b);

    std::vector<std::pair<int, int>>
    get_neighbors(const std::pair<int, int> &pos);

    bool is_occupied(const std::pair<int, int> &pos);

    std::pair<int, int> world_to_grid(double x, double y);
    std::pair<double, double> grid_to_world(int gx, int gy);

    std::vector<std::pair<int, int>>
    reconstruct_path(
        std::unordered_map<long long, std::pair<int, int>> &came_from,
        std::pair<int, int> current);

    void publish_path(const std::vector<std::pair<int, int>> &path);
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr);
    void init_local_costmap();
    void inflate_obstacles();
    bool is_local_costmap_occupied(const std::pair<int, int> &);
    bool is_path_blocked(const std::vector<std::pair<int, int>> &);
    void replan_if_needed();
    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void finish();

    long long key(const std::pair<int, int> &p) const;

    // Costmap 관련 함수
    void compute_global_costmap();
    double get_global_cost(const std::pair<int, int> &pos);
    double get_local_cost(const std::pair<int, int> &pos);

    nav_msgs::msg::OccupancyGrid local_costmap_;
    std::vector<double> global_costmap_; // 글로벌 맵의 비용

    geometry_msgs::msg::Pose current_pose_;
    geometry_msgs::msg::Pose current_goal_;
    bool pose_received_ = false;
    bool scan_received_ = false;
    bool goal_received_ = false;

    // local costmap 파라미터
    std::vector<std::pair<int, int>> current_path_;
    std::unordered_set<long long> current_path_set_;

    double local_size_ = 1.75; // 1.9m X 1.9m

    double robot_radius_ = 0.07;    // 7cm
    double obstacle_radius_ = 0.05; // 5cm
    double safety_margin_ = 0.05;   // 3cm 
    bool path_blocked_ = false;

    double path_inertia_factor_ = 0.5; // 경로 관성 강도 -- 50% 할인

    // 재계획 파라미터
    rclcpp::Time last_replan_time_{0, 0, RCL_ROS_TIME}; // 마지막 재계획 시간
    double replan_cooldown_{0.5};                       // 재계획 쿨다운 시간

    // Costmap 파라미터
    double inflation_radius_ = 0.30;   // inflation 반경  안전한 거리 유지
    double cost_scaling_factor_ = 5.0; // 비용 스케일링 팩터
    bool global_costmap_ready_ = false;

    /* ROS 통신 */
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

    /* 맵 정보 */
    nav_msgs::msg::OccupancyGrid map_data_;
    bool map_received_{false};

    double resolution_;
    int width_;
    int height_;
    geometry_msgs::msg::Pose origin_;

    rclcpp::QoS sensor_qos_;
};
