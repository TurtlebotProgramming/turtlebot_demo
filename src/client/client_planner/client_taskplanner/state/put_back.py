import math
from ..blackboard.blackboard import Blackboard
from ..outputs.outputs import publish_goal

GOAL_TOLERANCE = 0.15


class PutBackState:
    def init(self, bb: Blackboard, saved_object, goal_pub, logger) -> None:
        if saved_object is None:
            logger.warn("[PUT_BACK] 저장된 물체 좌표 없음")
            return
        bb.current_goal = saved_object
        publish_goal(goal_pub, *saved_object)
        logger.info(f"[PUT_BACK] 목표: ({saved_object[0]:.2f}, {saved_object[1]:.2f})")

    def tick(self, bb: Blackboard, logger) -> None:
        if bb.current_goal is None:
            return
        gx, gy = bb.current_goal
        if math.hypot(gx - bb.robot_x, gy - bb.robot_y) < GOAL_TOLERANCE:
            bb.current_goal = None
            logger.info("[PUT_BACK] 목적지 도달")
