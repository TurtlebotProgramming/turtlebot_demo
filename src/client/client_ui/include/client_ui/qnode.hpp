#ifndef CLIENT_UI_QNODE_HPP
#define CLIENT_UI_QNODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <QThread>
#include "turtlebot_interfaces/msg/ui2taskplanner.hpp"

class QNode : public QThread
{
  Q_OBJECT
public:
  QNode();
  ~QNode();

  void publish_deliver(int32_t object_id);
  void publish_putback(int32_t object_id);

  void run() override;

Q_SIGNALS:
  void rosShutDown();

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<turtlebot_interfaces::msg::Ui2taskplanner>::SharedPtr publisher_;
};

#endif
