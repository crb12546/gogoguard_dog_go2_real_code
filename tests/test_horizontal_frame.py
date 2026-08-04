#!/usr/bin/env python3
"""Characterize the gravity-level frame used by the deployed wrapper."""

import math
from pathlib import Path
import sys
import unittest


REPOSITORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPOSITORY / "scripts"))

from horizontal_frame import (  # noqa: E402
    HorizontalFrameEstimator,
    align_route_to_pose,
    quaternion_rotate,
    quaternion_yaw,
)


class HorizontalFrameTest(unittest.TestCase):
    def test_route_anchor_places_first_point_exactly_at_live_pose(self):
        route = [
            {"x": 10.0, "y": 20.0, "yaw": 0.2, "v": 0.5},
            {"x": 11.0, "y": 20.0, "yaw": 0.2, "v": 0.5},
        ]

        aligned, rotation = align_route_to_pose(route, 3.0, 4.0, 1.2)

        self.assertAlmostEqual(rotation, 1.0)
        self.assertAlmostEqual(aligned[0]["x"], 3.0)
        self.assertAlmostEqual(aligned[0]["y"], 4.0)
        self.assertAlmostEqual(aligned[0]["yaw"], 1.2)
        self.assertAlmostEqual(aligned[1]["x"], 3.0 + math.cos(1.0))
        self.assertAlmostEqual(aligned[1]["y"], 4.0 + math.sin(1.0))

    def test_stationary_consistent_sources_lock_after_minimum_samples(self):
        estimator = HorizontalFrameEstimator(
            q_sensor_from_body=(0.0, 0.0, 0.0, 1.0),
            minimum_samples=5,
        )

        locks = [
            estimator.add_sample(
                q_map_from_sensor=(0.0, 0.0, 0.0, 1.0),
                lidar_acceleration=(0.0, 0.0, 9.81),
                body_acceleration=(0.0, 0.0, 9.81),
                lidar_gyro=(0.0, 0.0, 0.0),
                body_gyro=(0.0, 0.0, 0.0),
            )
            for _ in range(5)
        ]

        self.assertEqual(locks, [False, False, False, False, True])
        self.assertTrue(estimator.ready)
        self.assertEqual(
            estimator.q_ground_from_map,
            (0.0, 0.0, 0.0, 1.0),
        )

    def test_motion_samples_are_rejected_before_lock(self):
        estimator = HorizontalFrameEstimator(
            q_sensor_from_body=(0.0, 0.0, 0.0, 1.0),
            minimum_samples=5,
            maximum_gyro_rad_s=0.08,
        )

        locked = estimator.add_sample(
            q_map_from_sensor=(0.0, 0.0, 0.0, 1.0),
            lidar_acceleration=(0.0, 0.0, 9.81),
            body_acceleration=(0.0, 0.0, 9.81),
            lidar_gyro=(0.0, 0.0, 0.2),
            body_gyro=(0.0, 0.0, 0.0),
        )

        self.assertFalse(locked)
        self.assertEqual(estimator.sample_count, 0)
        self.assertEqual(estimator.rejected_motion_samples, 1)

    def test_frozen_rotation_levels_position_and_full_orientation(self):
        angle = math.radians(30.0)
        q_map_from_sensor = (math.sin(angle / 2.0), 0.0, 0.0, math.cos(angle / 2.0))
        estimator = HorizontalFrameEstimator(
            q_sensor_from_body=(0.0, 0.0, 0.0, 1.0),
            minimum_samples=5,
        )
        map_up = quaternion_rotate(q_map_from_sensor, (0.0, 0.0, 1.0))
        for _ in range(5):
            estimator.add_sample(
                q_map_from_sensor=q_map_from_sensor,
                lidar_acceleration=(0.0, 0.0, 9.81),
                body_acceleration=(0.0, 0.0, 9.81),
            )

        self.assertTrue(estimator.ready)
        leveled_up = quaternion_rotate(estimator.q_ground_from_map, map_up)
        self.assertAlmostEqual(leveled_up[0], 0.0, places=9)
        self.assertAlmostEqual(leveled_up[1], 0.0, places=9)
        self.assertAlmostEqual(leveled_up[2], 1.0, places=9)
        body_orientation = estimator.transform_body_orientation(
            q_map_from_sensor
        )
        self.assertAlmostEqual(quaternion_yaw(body_orientation), 0.0, places=9)


if __name__ == "__main__":
    unittest.main()
