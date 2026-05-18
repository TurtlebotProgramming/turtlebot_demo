from geometry_msgs.msg import PoseStamped


def publish_goal(goal_pub, x: float, y: float) -> None:
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.orientation.w = 1.0
    goal_pub.publish(msg)
