#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <utility>

struct NodeCost
{
    double cost;
    std::pair<int, int> pos;
    bool operator>(const NodeCost &other) const { return cost > other.cost; }
};

class SimplePathPlanner : public rclcpp::Node
{
public:
    SimplePathPlanner();

private:
    /* ROS 콜백 */
    void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void goal_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    /* A* */
    std::vector<std::pair<int, int>> plan_path(
        const geometry_msgs::msg::Pose &start,
        const geometry_msgs::msg::Pose &goal);

    double heuristic(const std::pair<int, int> &a, const std::pair<int, int> &b);
    std::vector<std::pair<int, int>> get_neighbors(const std::pair<int, int> &pos);
    bool is_occupied(const std::pair<int, int> &pos);
    std::pair<int, int> world_to_grid(double x, double y);
    std::pair<double, double> grid_to_world(int gx, int gy);
    std::vector<std::pair<int, int>> reconstruct_path(
        std::unordered_map<long long, std::pair<int, int>> &came_from,
        std::pair<int, int> current);
    void publish_path(const std::vector<std::pair<int, int>> &path);
    long long key(const std::pair<int, int> &p) const;

    /* Global costmap (BFS 기반, 정적) */
    void compute_global_costmap();
    double get_global_cost(const std::pair<int, int> &pos);

    std::vector<double> global_costmap_;
    bool global_costmap_ready_ = false;

    geometry_msgs::msg::Pose current_pose_;
    geometry_msgs::msg::Pose current_goal_;
    bool pose_received_ = false;
    bool goal_received_ = false;

    std::vector<std::pair<int, int>> current_path_;
    std::unordered_set<long long> current_path_set_;

    double path_inertia_factor_;
    double inflation_radius_;
    double cost_scaling_factor_;

    rclcpp::Time last_replan_time_{0, 0, RCL_ROS_TIME};
    double replan_cooldown_;

    /* ROS 통신 */
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    /* 맵 정보 */
    nav_msgs::msg::OccupancyGrid map_data_;
    bool map_received_{false};
    double resolution_;
    int width_;
    int height_;
    geometry_msgs::msg::Pose origin_;
};
