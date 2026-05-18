import math
from ..blackboard.blackboard import Blackboard
from ..util.util import calc_object_distance
from ..outputs.outputs import publish_goal

GOAL_TOLERANCE = 0.15


class FoundState:
    def __init__(self):
        self.saved_object = None  # (x, y) 기억한 물체 좌표

    def init(self, bb: Blackboard, goal_pub, logger) -> None:
        goal = self._object_world_pos(bb)
        if goal:
            bb.current_goal = goal
            publish_goal(goal_pub, *goal)
            logger.info(f"[FOUND] 목표: ({goal[0]:.2f}, {goal[1]:.2f})")
        else:
            logger.warn("[FOUND] 감지 정보 없음")

    def tick(self, bb: Blackboard, goal_pub, logger) -> None:
        if bb.has_detection:
            goal = self._object_world_pos(bb)
            if goal:
                bb.current_goal = goal
                publish_goal(goal_pub, *goal)

        if bb.current_goal and self._goal_reached(bb):
            self.saved_object = bb.current_goal
            logger.info(
                f"[FOUND] 물체 좌표 저장: ({self.saved_object[0]:.2f}, {self.saved_object[1]:.2f})"
            )

    def _goal_reached(self, bb: Blackboard) -> bool:
        gx, gy = bb.current_goal
        return math.hypot(gx - bb.robot_x, gy - bb.robot_y) < GOAL_TOLERANCE


