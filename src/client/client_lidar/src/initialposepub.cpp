#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include <chrono>

class InitialPosePublisher : public rclcpp::Node
{
public:
  InitialPosePublisher() : Node("initial_pose_publisher")
  {
    // 파라미터 선언
    declare_parameter("initial_x", -2.2863);
    declare_parameter("initial_y", 0.52757);
    declare_parameter("initial_theta", 0.0);
    declare_parameter("std_x", 0.25);
    declare_parameter("std_y", 0.25);
    declare_parameter("std_theta", 0.1);

    // 파라미터 값 읽기
    double x = get_parameter("initial_x").as_double();
    double y = get_parameter("initial_y").as_double();
    double theta = get_parameter("initial_theta").as_double();
    double std_x = get_parameter("std_x").as_double();
    double std_y = get_parameter("std_y").as_double();
    double std_theta = get_parameter("std_theta").as_double();

    // 퍼블리셔 생성
    publisher_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialposeset", 10);

    // 0.5초마다 주기적으로 발행 (MCL이 activate될 때까지)
    timer_ = create_wall_timer(
        std::chrono::milliseconds(500),
        [this, x, y, theta, std_x, std_y, std_theta]() {
          auto msg = geometry_msgs::msg::PoseWithCovarianceStamped();
          msg.header.stamp = now();
          msg.header.frame_id = "map";

          // 위치 설정
          msg.pose.pose.position.x = x;
          msg.pose.pose.position.y = y;
          msg.pose.pose.position.z = 0.0;

          // 방향 설정 (theta 라디안)
          double half_theta = theta / 2.0;
          msg.pose.pose.orientation.x = 0.0;
          msg.pose.pose.orientation.y = 0.0;
          msg.pose.pose.orientation.z = sin(half_theta);
          msg.pose.pose.orientation.w = cos(half_theta);

          // 공분산 설정 AMCL을 위함
          msg.pose.covariance[0] = std_x * std_x;   // x 편차
          msg.pose.covariance[7] = std_y * std_y;   // y 편차
          msg.pose.covariance[35] = std_theta * std_theta;  // theta 편차

          publisher_->publish(msg);
          RCLCPP_INFO(this->get_logger(),
              "Initial pose published: x=%.2f, y=%.2f, theta=%.2f",
              x, y, theta);

          // 한 번만 발행
          timer_->cancel();
        });
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<InitialPosePublisher>());
  rclcpp::shutdown();
  return 0;
}