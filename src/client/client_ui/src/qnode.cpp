#include "client_ui/qnode.hpp"

QNode::QNode()
{
  int argc = 0;
  char **argv = nullptr;
  rclcpp::init(argc, argv);
  node_ = rclcpp::Node::make_shared("client_ui_node");
  publisher_ = node_->create_publisher<turtlebot_interfaces::msg::Ui2taskplanner>(
    "/ui_msg", 10);
  this->start();
}

QNode::~QNode()
{
  if (rclcpp::ok())
    rclcpp::shutdown();
}

void QNode::publish_deliver(int32_t object_id)
{
  auto msg = turtlebot_interfaces::msg::Ui2taskplanner();
  msg.deliver_object_id = object_id;
  msg.deliver_flag = true;
  msg.putback_flag = false;
  publisher_->publish(msg);
  RCLCPP_INFO(node_->get_logger(), "Deliver published: object_id=%d", object_id);
}

void QNode::publish_putback(int32_t object_id)
{
  auto msg = turtlebot_interfaces::msg::Ui2taskplanner();
  msg.deliver_object_id = object_id;
  msg.deliver_flag = false;
  msg.putback_flag = true;
  publisher_->publish(msg);
  RCLCPP_INFO(node_->get_logger(), "PutBack published: object_id=%d", object_id);
}

void QNode::run()
{
  rclcpp::WallRate loop_rate(20);
  while (rclcpp::ok()) {
    rclcpp::spin_some(node_);
    loop_rate.sleep();
  }
  rclcpp::shutdown();
  Q_EMIT rosShutDown();
}
