#ifndef HYUN_LIDAR__PARTICLE_FILTER_LOCALIZER_HPP_
#define HYUN_LIDAR__PARTICLE_FILTER_LOCALIZER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp> 
#include <mutex>
#include <vector>
#include <tf2_ros/transform_broadcaster.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

class ParticleFilterLocalizer : public rclcpp_lifecycle::LifecycleNode
{
public:
  ParticleFilterLocalizer();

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
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  bool waitForMap();
  void initializeParticles();
  double calculateParticleWeight(
      const std::vector<double> &particle,
      const sensor_msgs::msg::LaserScan &scan);
  double rayCast(double x, double y, double angle, double max_range);
  void estimatePose();
  void resampleParticles();

  double quatToYaw(const geometry_msgs::msg::Quaternion &q);
  void publishPose();
  void publishParticles();
  void publishTransform();

  int num_particles_;
  int resample_interval_;
  int update_count_;

  std::vector<int8_t> map_data_;
  double map_resolution_;
  geometry_msgs::msg::Point map_origin_;
  int map_width_;
  int map_height_;

  std::vector<std::vector<double>> particles_;
  std::vector<double> weights_;

  geometry_msgs::msg::Pose estimated_pose_;
  nav_msgs::msg::Odometry last_odom_;
  nav_msgs::msg::Odometry odom_offset_;
  bool has_last_odom_;
  bool has_odom_offset_ = false;
  int consecutive_failures_ = 0;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseArray>::SharedPtr particle_pub_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::QoS sensor_qos_;
  std::mutex particles_mutex_;
  std::mutex map_mutex_;
  std::mutex odom_mutex_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  tf2::Transform last_map_to_odom_tf_;
  bool has_last_tf_ = false;
  double tf_smoothing_factor_ = 0.5; 
};

#endif
