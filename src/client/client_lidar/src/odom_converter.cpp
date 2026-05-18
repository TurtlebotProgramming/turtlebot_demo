#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

/*

tf가 계속 꼬여서 이 cpp는 철폐 


*/

class odom_converter : public rclcpp::Node
{
public:
  odom_converter() : Node("odom_converter_node")
  {

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::SensorDataQoS(),
        std::bind(&odom_converter::odomCallback, this, std::placeholders::_1));

    converted_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
        "/converted_odom", rclcpp::QoS(10));

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  { 
    // 실행 처음에만 
    if (!initial_pose_received_)
    {
      initial_odom_ = *msg;  
      initial_pose_received_ = true;
      RCLCPP_INFO(get_logger(), "Initial odometry set as reference");
      return;
    }
    // odom 구조 , 이동 로봇의 표준 tf 규칙 map -> odom -> base_footprint -> base_link -> 기타 sensors

    nav_msgs::msg::Odometry corrected_odom;
    corrected_odom.header.stamp = msg->header.stamp; // 입력으로 들어온 odom과 동일한 시간유지 
    corrected_odom.header.frame_id = "odom";
    corrected_odom.child_frame_id = "base_footprint";

    // 상대 위치 계산
    double dx = msg->pose.pose.position.x - initial_odom_.pose.pose.position.x;
    double dy = msg->pose.pose.position.y - initial_odom_.pose.pose.position.y;

    corrected_odom.pose.pose.position.x = dx;
    corrected_odom.pose.pose.position.y = dy;
    corrected_odom.pose.pose.position.z = 0.0;

    double initial_yaw = quatToYaw(initial_odom_.pose.pose.orientation);
    double current_yaw = quatToYaw(msg->pose.pose.orientation);
    double corrected_yaw = current_yaw - initial_yaw;

    // 정규화
    while (corrected_yaw > M_PI)
      corrected_yaw -= 2 * M_PI;
    while (corrected_yaw < -M_PI)
      corrected_yaw += 2 * M_PI;
      
    tf2::Quaternion q;
    q.setRPY(0, 0, corrected_yaw);
    q.normalize();
    corrected_odom.pose.pose.orientation = tf2::toMsg(q);

    corrected_odom.twist = msg->twist;

    converted_odom_pub_->publish(corrected_odom);

    // 보정된 오도메트리로 TF 발행
    publishTF(std::make_shared<nav_msgs::msg::Odometry>(corrected_odom));
  }

  void publishTF(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped transform;

    transform.header.stamp = msg->header.stamp;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_footprint";

    transform.transform.translation.x = msg->pose.pose.position.x;
    transform.transform.translation.y = msg->pose.pose.position.y;
    transform.transform.translation.z = 0.0;

    transform.transform.rotation = msg->pose.pose.orientation;

    tf_broadcaster_->sendTransform(transform);
  }

  double quatToYaw(const geometry_msgs::msg::Quaternion &q)
  {
    return atan2(2.0 * (q.w * q.z + q.x * q.y),
                 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr converted_odom_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  // 초기 오도메트리 보정을 위한 변수 
  nav_msgs::msg::Odometry initial_odom_;
  bool initial_pose_received_ = false;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<odom_converter>());
  rclcpp::shutdown();
  return 0;
}