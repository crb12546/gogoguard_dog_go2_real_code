import importlib.util
import json
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "go2_experiment_audit",
    ROOT / "scripts" / "go2_experiment_audit.py",
)
AUDIT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(AUDIT)


class ExperimentAuditTest(unittest.TestCase):
    @staticmethod
    def _patrol_command(wall_time, vx=0.5, yaw_rate=0.1):
        return {
            "wall_time": wall_time,
            "data": {
                "linear": {"x": vx, "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": yaw_rate},
            },
        }

    def test_horizontal_trace_is_identified_as_the_control_frame(self):
        records = []
        for index, cross_track in enumerate((0.02, 0.04, 0.06), start=1):
            records.append(
                {
                    "kind": "control",
                    "wall_time": float(index),
                    "odom_callback_sequence": index,
                    "odom_source_stamp": float(index),
                    "odom_to_control_ms": 10.0,
                    "odom_stamp_age_ms": 20.0,
                    "compute_to_trace_ms": 1.0,
                    "horizontal_frame": {
                        "ready": True,
                        "route_anchored": True,
                    },
                    "control": {
                        "motion_enabled": True,
                        "is_stop": False,
                        "source": (
                            "deployed_go2_2_unified_horizontal_frame"
                        ),
                        "cross_track_m": cross_track,
                        "selected_alpha": 0.1,
                        "cmd_vx": 0.5,
                        "cmd_yaw_rate": 0.1,
                    },
                }
            )

        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "follower_control_trace.jsonl"
            trace.write_text(
                "".join(json.dumps(record) + "\n" for record in records)
            )
            result = AUDIT.control_trace_audit(trace, {})

        self.assertTrue(result["available"])
        self.assertTrue(result["horizontal_frame_used"])
        self.assertAlmostEqual(
            result["internal_cross_track_m"]["median"],
            0.04,
        )

    def test_command_pairing_is_limited_to_half_a_control_period(self):
        controls = []
        for index in range(1, 4):
            controls.append(
                {
                    "kind": "control",
                    "wall_time": float(index),
                    "odom_callback_sequence": index,
                    "control": {
                        "motion_enabled": True,
                        "is_stop": False,
                        "cmd_vx": 0.5,
                        "cmd_yaw_rate": 0.1,
                    },
                }
            )
        telemetry = {
            "patrol_cmd": [
                self._patrol_command(1.020),
                self._patrol_command(2.030),
                self._patrol_command(3.010),
            ]
        }

        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / "follower_control_trace.jsonl"
            trace.write_text(
                "".join(json.dumps(record) + "\n" for record in controls)
            )
            result = AUDIT.control_trace_audit(trace, telemetry)

        self.assertEqual(result["trace_to_patrol_cmd_matched_records"], 2)
        self.assertAlmostEqual(
            result["trace_to_patrol_cmd_match_fraction"],
            2.0 / 3.0,
        )
        self.assertEqual(result["trace_to_patrol_cmd_match_max_age_ms"], 25.0)

    def test_horizontal_raw_projection_is_not_reported_as_follower_error(self):
        report = {
            "coordinate_transform": {},
            "route_tracking": {
                "available": True,
                "cross_track_error_m": {"p95": 8.0, "max": 20.0},
            },
            "follower_control_trace": {
                "available": True,
                "horizontal_frame_used": True,
                "internal_cross_track_m": {"p95": 0.06, "max": 0.16},
                "odom_source_stamp_age_ms": {"p95": 100.0},
                "consecutive_control_cycles_per_odom": {"max": 2.0},
                "trace_to_patrol_cmd_absolute_error": {
                    "yaw_rate": {"max": 0.0},
                },
            },
            "evidence_health": {
                "complete_for_onboard_chain": True,
                "missing_required_streams": [],
                "missing_required_artifacts": [],
            },
            "route_recording_link": {"available": False},
            "localization_sessions": {},
            "system_configuration": {},
            "robot_state": {
                "motor_lost_nonzero_records": 0,
                "sport_unexpected_status_code_records": 0,
            },
            "rosbag": {
                "critical_topics_complete": True,
                "record_timing": {"topics": {}},
            },
            "sensor_body_alignment": {
                "available": False,
                "reason": "not captured",
            },
            "timing_logs": {},
        }

        findings = AUDIT.classify(report)
        by_stage = {finding["stage"]: finding for finding in findings}

        self.assertEqual(by_stage["route_tracking"]["severity"], "diagnostic")
        self.assertFalse(
            by_stage["route_tracking"]["comparable_to_follower_route"]
        )
        self.assertEqual(
            by_stage["follower_internal_tracking"]["severity"],
            "ok",
        )


if __name__ == "__main__":
    unittest.main()
