#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <chrono>
#include <cmath> 

class GoalPositionPublisher : public rclcpp::Node
{
public:
  GoalPositionPublisher() : Node("goal_position_publisher")
  {
    declare_parameter("goal_x",  -0.434911);
    declare_parameter("goal_y", 0.418079);
    declare_parameter("goal_theta", 0.8);

    double x = get_parameter("goal_x").as_double();
    double y = get_parameter("goal_y").as_double();
    double theta = get_parameter("goal_theta").as_double();

    publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        "/goal_posepub", 10);

    timer_ = create_wall_timer(
        std::chrono::seconds(3),
        [this, x, y, theta]() {
          auto msg = geometry_msgs::msg::PoseStamped();
          msg.header.stamp = now();
          msg.header.frame_id = "map";
          
          msg.pose.position.x = x;
          msg.pose.position.y = y;
          msg.pose.position.z = 0.0;

          double half_theta = theta / 2.0;
          msg.pose.orientation.x = 0.0;
          msg.pose.orientation.y = 0.0;
          msg.pose.orientation.z = sin(half_theta);
          msg.pose.orientation.w = cos(half_theta);

          publisher_->publish(msg);
          

          
        });
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoalPositionPublisher>());
  rclcpp::shutdown();
  return 0;
}