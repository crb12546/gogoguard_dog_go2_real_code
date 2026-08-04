import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PROBE = ROOT / "tools" / "probe_sensor_stack.py"


class SensorStackProbeContractTest(unittest.TestCase):
    def test_probe_is_observation_only_and_separates_coordinate_failure(self):
        source = PROBE.read_text(encoding="utf-8")
        ast.parse(source)
        self.assertIn("create_subscription", source)
        self.assertIn("get_publishers_info_by_topic", source)
        self.assertIn("timeout_sec=min(0.001", source)
        self.assertNotIn("create_publisher", source)
        self.assertNotIn("create_client", source)
        self.assertNotIn("call_async", source)
        self.assertIn('cloud_topic == "/navigation/cloud_body"', source)
        self.assertIn('cloud_last.get("frameId") == "base_link"', source)
        self.assertIn('"--source-only"', source)
        self.assertIn('"--mapping-source-only"', source)
        self.assertIn('"raw_sensor_frames_only"', source)
        self.assertIn('"mapping_pointcloud2_sensor_frames_and_fields"', source)
        self.assertIn('"timestamp",', source)
        self.assertIn('"absolute_sensor_event_time_ns"', source)
        self.assertIn('struct.unpack_from("<d", data, offset)', source)
        self.assertIn('"timestampContractAllFramesPassed"', source)
        self.assertIn("first_to_header_delta <= 1.0e6", source)
        self.assertIn("1.0e6 <= span <= 200.0e6", source)
        self.assertIn('"sourceStampAgeMs"', source)
        self.assertIn('stamp_age["drift"]', source)
        self.assertIn('imu_last.get("frameId") == "lidar_imu"', source)
        self.assertIn('"/api/sport/request"', source)
        self.assertIn('"platformCommandEndpoints"', source)
        self.assertIn('"platformEndpointsAffectIsolation": False', source)
        self.assertIn('"messageLivenessPassed": liveness', source)
        self.assertIn('"producerRateVerified": False', source)
        self.assertIn('"targetCoordinateContractPassed": coordinate_contract', source)


if __name__ == "__main__":
    unittest.main()
