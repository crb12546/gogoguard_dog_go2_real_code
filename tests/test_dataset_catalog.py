import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
if str(PIPELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(PIPELINE_ROOT))

from go2_mapping_pipeline.datasets import (  # noqa: E402
    DatasetCatalogError,
    catalog_datasets,
)


def topic(name, message_type, count=10):
    return {
        "topic_metadata": {"name": name, "type": message_type},
        "message_count": count,
    }


class DatasetCatalogTest(unittest.TestCase):
    def create_bag(self, root, name, topics, relative_file="bag_0.db3"):
        bag = root / name
        bag.mkdir(parents=True)
        (bag / relative_file).write_bytes(b"sqlite-placeholder")
        metadata = {
            "rosbag2_bagfile_information": {
                "storage_identifier": "sqlite3",
                "relative_file_paths": [relative_file],
                "duration": {"nanoseconds": 5_000_000_000},
                "message_count": sum(record["message_count"] for record in topics),
                "topics_with_message_count": topics,
            }
        }
        (bag / "metadata.yaml").write_text(json.dumps(metadata), encoding="utf-8")

    def test_catalog_separates_regression_from_activation_evidence(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            self.create_bag(
                root,
                "old-patrol",
                [
                    topic("/livox/lidar", "livox_ros_driver2/msg/CustomMsg"),
                    topic("/livox/imu", "sensor_msgs/msg/Imu"),
                    topic("/cloud_registered_body", "sensor_msgs/msg/PointCloud2"),
                    topic("/Odometry", "nav_msgs/msg/Odometry"),
                    topic("/cmd_vel", "geometry_msgs/msg/Twist"),
                    topic("/patrol_cmd", "geometry_msgs/msg/Twist"),
                ],
            )
            self.create_bag(
                root,
                "new-surveyed",
                [
                    topic("/mapping/livox/lidar", "sensor_msgs/msg/PointCloud2"),
                    topic("/mapping/livox/imu", "sensor_msgs/msg/Imu"),
                    topic("/mapping/acquisition_pass", "std_msgs/msg/String"),
                    topic("/cloud_registered_body", "sensor_msgs/msg/PointCloud2"),
                    topic("/Odometry", "nav_msgs/msg/Odometry"),
                    topic("/validation/reference_pose", "geometry_msgs/msg/PoseStamped"),
                ],
            )

            catalog = catalog_datasets(root, yaml_loader=json.loads)

            self.assertEqual(catalog["datasetCount"], 2)
            by_id = {item["datasetId"]: item for item in catalog["datasets"]}
            legacy = by_id["old-patrol"]
            self.assertTrue(legacy["capabilities"]["legacyLivoxConvertible"])
            self.assertTrue(legacy["capabilities"]["mappingPipelineRegression"])
            self.assertTrue(legacy["capabilities"]["localizationRegression"])
            self.assertFalse(legacy["capabilities"]["activationAccuracyEvidence"])
            self.assertIn(
                "no_external_reference_cannot_certify_position_or_yaw_accuracy",
                legacy["limitations"],
            )
            surveyed = by_id["new-surveyed"]
            self.assertTrue(surveyed["capabilities"]["directGlimInput"])
            self.assertTrue(surveyed["capabilities"]["mappingPipelineRegression"])
            self.assertTrue(surveyed["capabilities"]["crossPassStabilityInput"])
            self.assertTrue(surveyed["capabilities"]["activationAccuracyEvidence"])

    def test_catalog_rejects_data_file_escape(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "outside.db3").write_bytes(b"unsafe")
            self.create_bag(root, "bad", [], relative_file="../outside.db3")
            with self.assertRaisesRegex(DatasetCatalogError, "unsafe"):
                catalog_datasets(root, yaml_loader=json.loads, strict=True)


if __name__ == "__main__":
    unittest.main()
