import math
from ..blackboard.blackboard import Blackboard
from ..outputs.outputs import publish_goal

# 배달 목적지 (맵 좌표, 미터)
DELIVER_POSITION = (0.0, 0.0)

GOAL_TOLERANCE = 0.15


class DeliverState:
    def __init__(self):
        self.delivered = False  # 한 번이라도 목적지 도달했는지

    def init(self, bb: Blackboard, goal_pub, logger) -> None:
        bb.current_goal = DELIVER_POSITION
        publish_goal(goal_pub, *DELIVER_POSITION)
        logger.info(f"[DELIVER] 목표: {DELIVER_POSITION}")

    def tick(self, bb: Blackboard, logger) -> None:
        if bb.current_goal is None:
            return
        gx, gy = bb.current_goal
        if math.hypot(gx - bb.robot_x, gy - bb.robot_y) < GOAL_TOLERANCE:
            bb.current_goal = None
            self.delivered = True
            logger.info("[DELIVER] 목적지 도달")
