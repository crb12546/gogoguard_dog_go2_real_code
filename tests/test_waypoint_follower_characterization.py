#!/usr/bin/env python3
"""Lock down the behavior of the waypoint follower that is actually deployed.

The development laptop does not have ROS 2 Foxy.  These tests provide only the
small import-time message and Node shims needed to exercise the production
class methods; no replacement controller is implemented here.
"""

import math
from pathlib import Path
import sys
import types
import unittest
from unittest import mock


REPOSITORY = Path(__file__).resolve().parents[1]
FOLLOWER_PATH = (
    REPOSITORY
    / "src/go2_fastlio_patrol/go2_fastlio_patrol/waypoint_follower_go2_2.py"
)


class _Vector(object):
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class _Twist(object):
    def __init__(self):
        self.linear = _Vector()
        self.angular = _Vector()


class _Odometry(object):
    pass


class _Logger(object):
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(("info", str(message)))

    def warn(self, message):
        self.messages.append(("warn", str(message)))


class _Node(object):
    def get_logger(self):
        return self.logger


class _Publisher(object):
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(
            (
                float(message.linear.x),
                float(message.linear.y),
                float(message.angular.z),
            )
        )


def _load_follower_module():
    rclpy = types.ModuleType("rclpy")
    rclpy_node = types.ModuleType("rclpy.node")
    rclpy_node.Node = _Node
    nav_msgs = types.ModuleType("nav_msgs")
    nav_msgs_msg = types.ModuleType("nav_msgs.msg")
    nav_msgs_msg.Odometry = _Odometry
    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs_msg = types.ModuleType("geometry_msgs.msg")
    geometry_msgs_msg.Twist = _Twist
    modules = {
        "rclpy": rclpy,
        "rclpy.node": rclpy_node,
        "nav_msgs": nav_msgs,
        "nav_msgs.msg": nav_msgs_msg,
        "geometry_msgs": geometry_msgs,
        "geometry_msgs.msg": geometry_msgs_msg,
    }
    with mock.patch.dict(sys.modules, modules):
        sys.path.insert(
            0,
            str(REPOSITORY / "src/go2_fastlio_patrol"),
        )
        try:
            from go2_fastlio_patrol import waypoint_follower_go2_2 as module
        finally:
            sys.path.pop(0)
    return module


FOLLOWER_MODULE = _load_follower_module()


def _route(points):
    return [
        {"x": float(x), "y": float(y), "yaw": 0.0, "v": 0.5}
        for x, y in points
    ]


def _follower(route=None):
    follower = FOLLOWER_MODULE.WaypointFollower.__new__(
        FOLLOWER_MODULE.WaypointFollower
    )
    follower.route = route or _route([(0, 0), (1, 0), (2, 0)])
    follower.current_x = 0.0
    follower.current_y = 0.0
    follower.current_yaw = 0.0
    follower.direction = 1
    follower.nearest_index = 0
    follower.target_index = 0
    follower.finished = False
    follower.initialized = True
    follower.last_progress_index = 0
    follower.last_progress_time = 100.0
    follower.last_log_time = 100.0
    follower.v_base = 0.5
    follower.max_vx = 0.5
    follower.k_yaw = 0.9
    follower.max_yaw_rate = 0.45
    follower.lookahead_distance = 0.6
    follower.reach_distance = 0.4
    follower.goal_distance = 0.25
    follower.loop_mode = "once"
    follower.search_window = 6
    follower.turn_in_place_angle = 1.0
    follower.slow_down_angle = 0.5
    follower.stuck_time = 3.0
    follower.relocalize_distance = 1.5
    follower.pub = _Publisher()
    follower.logger = _Logger()
    return follower


class WaypointFollowerCharacterizationTest(unittest.TestCase):
    def test_window_match_can_advance_only_one_index_per_cycle(self):
        follower = _follower(
            _route([(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)])
        )
        follower.current_x = 3.1
        follower.nearest_index = 0

        with mock.patch.object(FOLLOWER_MODULE.time, "time", return_value=101.0):
            follower.update_nearest_index()

        self.assertEqual(follower.nearest_index, 1)

    def test_large_local_error_triggers_global_relocalization(self):
        follower = _follower(
            _route([(0, 0), (1, 0), (2, 0), (10, 0), (11, 0)])
        )
        follower.search_window = 1
        follower.current_x = 10.1
        follower.nearest_index = 0

        follower.update_nearest_index()

        self.assertEqual(follower.nearest_index, 3)

    def test_lookahead_uses_route_arc_length_in_both_directions(self):
        follower = _follower(
            _route([(0, 0), (0.2, 0), (0.5, 0), (0.9, 0)])
        )
        follower.lookahead_distance = 0.6
        self.assertEqual(follower.compute_lookahead_index(), 3)

        follower.nearest_index = 3
        follower.direction = -1
        self.assertEqual(follower.compute_lookahead_index(), 1)

    def test_straight_target_emits_full_forward_speed(self):
        follower = _follower()

        with mock.patch.object(FOLLOWER_MODULE.time, "time", return_value=101.0):
            follower.control_loop()

        self.assertEqual(follower.target_index, 1)
        self.assertEqual(follower.pub.messages[-1], (0.5, 0.0, 0.0))

    def test_medium_heading_error_halves_speed_and_clamps_yaw(self):
        follower = _follower()
        follower.current_yaw = -0.75

        with mock.patch.object(FOLLOWER_MODULE.time, "time", return_value=101.0):
            follower.control_loop()

        vx, vy, yaw_rate = follower.pub.messages[-1]
        self.assertEqual((vx, vy), (0.25, 0.0))
        self.assertAlmostEqual(yaw_rate, 0.45)

    def test_large_heading_error_turns_in_place(self):
        follower = _follower()
        follower.current_yaw = -1.2

        with mock.patch.object(FOLLOWER_MODULE.time, "time", return_value=101.0):
            follower.control_loop()

        self.assertEqual(follower.pub.messages[-1], (0.0, 0.0, 0.45))

    def test_once_mode_stops_and_marks_finished_at_goal(self):
        follower = _follower()
        follower.nearest_index = 1
        follower.last_progress_index = 1
        follower.current_x = 2.0

        with mock.patch.object(FOLLOWER_MODULE.time, "time", return_value=101.0):
            follower.control_loop()

        self.assertTrue(follower.finished)
        self.assertEqual(follower.pub.messages[-1], (0.0, 0.0, 0.0))

    def test_pingpong_mode_reverses_without_finishing(self):
        follower = _follower()
        follower.loop_mode = "pingpong"
        follower.nearest_index = 2
        follower.current_x = 2.0

        reached = follower.handle_goal()

        self.assertFalse(reached)
        self.assertFalse(follower.finished)
        self.assertEqual(follower.direction, -1)
        self.assertEqual(follower.nearest_index, 2)

    def test_reach_distance_parameter_does_not_affect_current_math(self):
        first = _follower()
        second = _follower()
        first.reach_distance = 0.01
        second.reach_distance = 99.0

        with mock.patch.object(FOLLOWER_MODULE.time, "time", return_value=101.0):
            first.control_loop()
            second.control_loop()

        self.assertEqual(first.pub.messages, second.pub.messages)


if __name__ == "__main__":
    unittest.main()
