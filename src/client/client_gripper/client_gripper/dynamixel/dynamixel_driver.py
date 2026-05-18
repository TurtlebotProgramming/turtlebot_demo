"""
Dynamixel base driver — OpenCR에 /gripper_cmd (std_msgs/Int32) 퍼블리시.
0 = release, 1 = grip
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32


GRIP    = 1
RELEASE = 0


class DynamixelDriver(Node):

    def __init__(self):
        super().__init__('dynamixel_driver')
        self._pub = self.create_publisher(Int32, '/gripper_cmd', 10)
        self.get_logger().info('DynamixelDriver ready  →  /gripper_cmd')

    def grip(self):
        self._send(GRIP)
        self.get_logger().info('Grip command sent')

    def release(self):
        self._send(RELEASE)
        self.get_logger().info('Release command sent')

    def _send(self, command: int):
        msg = Int32()
        msg.data = command
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DynamixelDriver()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
