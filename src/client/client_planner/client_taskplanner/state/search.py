import math
from ..blackboard.blackboard import Blackboard
from ..outputs.outputs import publish_goal

WAYPOINTS = [
    (1.0,  0.0),
    (1.0,  1.0),
    (0.0,  1.0),
    (-1.0, 1.0),
    (-1.0, 0.0),
    (-1.0,-1.0),
    (0.0, -1.0),
    (1.0, -1.0),
]

GOAL_TOLERANCE = 0.15


class SearchState:
    def __init__(self):
        self._wp_idx = 0

    def init(self, bb: Blackboard, goal_pub, logger) -> None:
        self._wp_idx = 0
        self._send_waypoint(bb, goal_pub, logger)

    def tick(self, bb: Blackboard, goal_pub, logger) -> None:
        gx, gy = WAYPOINTS[self._wp_idx]
        if math.hypot(gx - bb.robot_x, gy - bb.robot_y) < GOAL_TOLERANCE:
            self._wp_idx = (self._wp_idx + 1) % len(WAYPOINTS)
            self._send_waypoint(bb, goal_pub, logger)

    def _send_waypoint(self, bb: Blackboard, goal_pub, logger) -> None:
        wp = WAYPOINTS[self._wp_idx]
        bb.current_goal = wp
        publish_goal(goal_pub, *wp)
        logger.info(f"[SEARCH] 웨이포인트 {self._wp_idx}: {wp}")
