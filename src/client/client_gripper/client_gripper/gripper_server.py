import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup

from std_msgs.msg import Int32
from turtlebot_interfaces.action import Gripper


GRIP    = 1
RELEASE = 0


class GripperServer(Node):

    def __init__(self):
        super().__init__('gripper_server')

        self.declare_parameter('grip_duration',    2.0)
        self.declare_parameter('release_duration', 1.5)

        self._grip_dur    = self.get_parameter('grip_duration').value
        self._release_dur = self.get_parameter('release_duration').value

        self._cmd_pub = self.create_publisher(Int32, '/gripper_cmd', 10)

        self._action_server = ActionServer(
            self,
            Gripper,
            'gripper',
            execute_callback=self._execute,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda cancel: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

        self.get_logger().info('GripperServer ready  (grip=%.1fs, release=%.1fs)',
                               self._grip_dur, self._release_dur)

    # ── Action execute ─────────────────────────────────────────────────────────

    def _execute(self, goal_handle):
        command = goal_handle.request.command  # 0=release, 1=grip
        duration = self._grip_dur if command == GRIP else self._release_dur
        label    = 'GRIP' if command == GRIP else 'RELEASE'

        self.get_logger().info(f'{label} requested')

        # 명령 전송
        msg = Int32()
        msg.data = command
        self._cmd_pub.publish(msg)

        # 완료까지 대기하며 feedback 전송
        steps = 10
        for i in range(steps + 1):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().warn(f'{label} cancelled')
                return Gripper.Result(success=False, message='cancelled')

            feedback = Gripper.Feedback()
            feedback.current_position = float(i) / steps
            goal_handle.publish_feedback(feedback)
            time.sleep(duration / steps)

        goal_handle.succeed()
        result = Gripper.Result()
        result.success = True
        result.message = f'{label} done'
        self.get_logger().info(f'{label} done')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = GripperServer()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
