import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
for dependency in (
    ROOT / "src" / "go2_site_ops",
    ROOT / "services" / "go2_mapping_pipeline",
):
    if str(dependency) not in sys.path:
        sys.path.insert(0, str(dependency))

from go2_mapping_pipeline.route_registration import (  # noqa: E402
    RouteRegistrationError,
    register_reference_route,
    validate_map_reference_route,
)
from go2_site_ops.calibration import MountCalibration  # noqa: E402
from tests.mount_calibration_fixture import validated_mount_dict  # noqa: E402


def mount_calibration():
    return MountCalibration.from_dict(
        validated_mount_dict(
            calibration_id="mount-001",
            contract_id="go2-coordinates-v1",
            translation=(1.0, 0.0, 0.0),
        ),
        require_validated=True,
    )


class ReferenceRouteRegistrationTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.trajectory = self.root / "traj_lidar.txt"
        # GLIM records LiDAR positions. T_base_lidar=+1m means body x is 1m
        # behind the LiDAR and must be recovered before publishing the route.
        self.trajectory.write_text(
            "100.0 1 0 0 0 0 0 1\n"
            "101.0 11 0 0 0 0 0 1\n",
            encoding="utf-8",
        )
        self.trace = {
            "schema": "go2.reference_route_trace.v1",
            "source": "field_trace",
            "frame": "odom",
            "corridorMarginM": 6.0,
            "samples": [
                {"timestamp": 100.0, "pose": [20.0, 4.0, 0.2]},
                {"timestamp": 101.0, "pose": [30.0, 4.0, 0.2]},
            ],
        }

    def test_uses_glim_time_and_mount_transform_not_raw_odom_coordinates(self):
        output = self.root / "reference-route.json"
        artifact = register_reference_route(
            self.trace,
            trajectory_path=self.trajectory,
            mount_calibration=mount_calibration(),
            capture_manifest_sha256="b" * 64,
            output_path=output,
        )
        self.assertEqual(artifact["frame"], "map")
        self.assertEqual(
            [point["x"] for point in artifact["waypoints"]], [0.0, 10.0]
        )
        self.assertNotEqual(artifact["waypoints"][0]["x"], 20.0)
        self.assertEqual(artifact["corridorMarginM"], 6.0)
        validate_map_reference_route(json.loads(output.read_text(encoding="utf-8")))

    def test_rejects_route_timestamp_without_nearby_glim_pose(self):
        self.trace["samples"][0]["timestamp"] = 90.0
        with self.assertRaisesRegex(RouteRegistrationError, "outside GLIM"):
            register_reference_route(
                self.trace,
                trajectory_path=self.trajectory,
                mount_calibration=mount_calibration(),
                capture_manifest_sha256="b" * 64,
                output_path=self.root / "invalid.json",
            )

    def test_artifact_hash_detects_coordinate_tampering(self):
        artifact = register_reference_route(
            self.trace,
            trajectory_path=self.trajectory,
            mount_calibration=mount_calibration(),
            capture_manifest_sha256="b" * 64,
            output_path=self.root / "route.json",
        )
        artifact["waypoints"][0]["x"] += 1.0
        with self.assertRaisesRegex(RouteRegistrationError, "hash"):
            validate_map_reference_route(artifact)


if __name__ == "__main__":
    unittest.main()
