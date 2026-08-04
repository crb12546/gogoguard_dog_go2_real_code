import copy
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PKG_ROOT = ROOT / "src" / "go2_site_ops"
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from go2_site_ops.calibration import MountCalibration  # noqa: E402
from go2_site_ops.coordinate_contract import (  # noqa: E402
    ContractError,
    CoordinateContract,
)
from go2_site_ops.internal_calibration import (  # noqa: E402
    SensorInternalCalibration,
)
from go2_site_ops.se3 import RigidTransform, quaternion_from_rpy  # noqa: E402
from tests.mount_calibration_fixture import validated_mount_dict  # noqa: E402


CONTRACT_PATH = PKG_ROOT / "config" / "coordinate_contract.json"


class CoordinateContractTest(unittest.TestCase):
    def setUp(self):
        self.contract_data = json.loads(CONTRACT_PATH.read_text())

    def write_json(self, data):
        temp = tempfile.NamedTemporaryFile(mode="w", suffix=".json", delete=False)
        with temp:
            json.dump(data, temp)
        self.addCleanup(Path(temp.name).unlink)
        return Path(temp.name)

    def test_target_contract_is_valid_and_unambiguous(self):
        contract = CoordinateContract.load(CONTRACT_PATH)
        self.assertEqual(contract.role_frames["base"], "base_link")
        self.assertEqual(contract.topic_frame_id("raw_lidar"), "lidar_link")
        self.assertEqual(contract.topic_frame_id("body_obstacle_cloud"), "base_link")
        self.assertEqual(
            contract.edge_authority("base", "lidar"),
            "mount_calibration",
        )
        self.assertEqual(len(contract.digest), 64)

    def test_raw_lidar_cannot_be_claimed_as_body_cloud(self):
        broken = copy.deepcopy(self.contract_data)
        for topic in broken["topic_frames"]:
            if topic["semantic"] == "body_obstacle_cloud":
                topic["frame_role"] = "lidar"
        with self.assertRaisesRegex(ContractError, "body_obstacle_cloud"):
            CoordinateContract.load(self.write_json(broken))

    def test_route_cannot_move_out_of_map_frame(self):
        broken = copy.deepcopy(self.contract_data)
        broken["artifact_frames"]["route"] = "odom"
        with self.assertRaisesRegex(ContractError, "artifact_frames"):
            CoordinateContract.load(self.write_json(broken))

    def test_mount_and_sensor_internal_edges_cannot_be_merged(self):
        broken = copy.deepcopy(self.contract_data)
        for edge in broken["tf_edges"]:
            if edge["child_role"] == "lidar":
                edge["authority"] = "sensor_internal_calibration"
        with self.assertRaisesRegex(ContractError, "kind/authority"):
            CoordinateContract.load(self.write_json(broken))

    def test_posthoc_map_leveling_cannot_be_reenabled(self):
        broken = copy.deepcopy(self.contract_data)
        broken["invariants"]["forbid_posthoc_map_leveling"] = False
        with self.assertRaisesRegex(ContractError, "required invariants"):
            CoordinateContract.load(self.write_json(broken))

    def test_fastlio_exposes_a_truthfully_framed_lidar_cloud(self):
        source = (ROOT / "src" / "FAST_LIO" / "src" / "laserMapping.cpp").read_text()
        self.assertIn('header.frame_id = "lidar_link"', source)
        self.assertIn('"/navigation/cloud_lidar"', source)
        direct_publish = source.index("void publish_frame_lidar")
        next_function = source.index("void publish_effect_world", direct_publish)
        implementation = source[direct_publish:next_function]
        self.assertIn("pcl::toROSMsg(*feats_undistort", implementation)
        self.assertNotIn("RGBpointBodyLidarToIMU", implementation)
        production_config = (
            ROOT / "src" / "FAST_LIO" / "config" / "go2_mid360s.yaml"
        ).read_text()
        base_bringup = (ROOT / "scripts" / "base_bringup.sh").read_text()
        self.assertIn("scan_bodyframe_pub_en: false", production_config)
        self.assertIn('wait_topic "/navigation/cloud_lidar" 90', base_bringup)
        self.assertNotIn('wait_topic "/cloud_registered_body" 90', base_bringup)
        self.assertIn('wait -n "${LIVOX_PID}" "${FASTLIO_PID}"', base_bringup)
        self.assertIn("exit 22", base_bringup)

    def test_fastlio_converts_imu_state_to_validated_body_pose(self):
        source = (ROOT / "src" / "FAST_LIO" / "src" / "laserMapping.cpp").read_text()
        self.assertIn("state_point.rot * IMU_T_wrt_BASE", source)
        self.assertIn("state_point.rot.toRotationMatrix() * IMU_R_wrt_BASE", source)
        self.assertIn('child_frame_id = "base_link"', source)
        self.assertIn('header.frame_id = "lidar_imu"', source)
        self.assertNotIn("geometry_msgs::msg::Quaternion geoQuat", source)
        self.assertIn("omega_imu.cross(IMU_T_wrt_BASE)", source)
        self.assertIn("odomAftMapped.twist.twist.linear.x", source)
        self.assertLess(
            source.index("odomAftMapped.twist.covariance.fill(0.0)"),
            source.index("pubOdomAftMapped->publish(odomAftMapped)"),
        )

    def test_mount_calibration_mode_cannot_claim_body_or_navigation_outputs(self):
        source = (ROOT / "src" / "FAST_LIO" / "src" / "laserMapping.cpp").read_text()
        launch = (
            ROOT
            / "src"
            / "go2_mapping_capture"
            / "launch"
            / "mount_calibration_capture.launch.py"
        ).read_text()
        config = (
            ROOT
            / "src"
            / "go2_mapping_capture"
            / "config"
            / "go2_mid360_mount_calibration_fastlio.yaml"
        ).read_text()
        recorder = (
            ROOT
            / "src"
            / "go2_mapping_capture"
            / "go2_mapping_capture"
            / "mount_calibration_recorder.py"
        ).read_text()
        livox_queue = (
            ROOT
            / "src"
            / "livox_ros_driver2"
            / "src"
            / "comm"
            / "ldq.cpp"
        ).read_text()
        livox_lds = (
            ROOT / "src" / "livox_ros_driver2" / "src" / "lds.cpp"
        ).read_text()
        livox_lds_lidar = (
            ROOT / "src" / "livox_ros_driver2" / "src" / "lds_lidar.cpp"
        ).read_text()
        livox_lds_header = (
            ROOT / "src" / "livox_ros_driver2" / "src" / "lds_lidar.h"
        ).read_text()
        livox_pub_handler = (
            ROOT
            / "src"
            / "livox_ros_driver2"
            / "src"
            / "comm"
            / "pub_handler.cpp"
        ).read_text()
        livox_logging = (
            ROOT
            / "src"
            / "Livox-SDK2"
            / "sdk_core"
            / "base"
            / "logging.cpp"
        ).read_text()
        livox_sdk_cmake = (
            ROOT
            / "src"
            / "Livox-SDK2"
            / "sdk_core"
            / "CMakeLists.txt"
        ).read_text()

        calibration_publish = source.index(
            "void publish_calibration_lidar_odometry"
        )
        next_function = source.index("void publish_path", calibration_publish)
        implementation = source[calibration_publish:next_function]
        self.assertIn('message.header.frame_id = "calibration_odom"', implementation)
        self.assertIn('message.child_frame_id = "lidar_link"', implementation)
        self.assertNotIn("base_link", implementation)
        self.assertNotIn("sendTransform", implementation)
        self.assertIn('"/calibration/lidar_odometry"', source)
        self.assertIn('output_frame_mode != "base_navigation"', source)
        self.assertIn('output_frame_mode != "lidar_calibration"', source)
        self.assertIn("lidar_calibration_output_", source)
        self.assertIn("forbids base-frame calibration values", source)

        self.assertIn('"output.frame_mode": "lidar_calibration"', launch)
        self.assertIn('"output.require_base_frame_calibration": False', launch)
        self.assertNotIn('executable="mount_tf_publisher"', launch)
        self.assertNotIn("cmd_vel", launch)
        self.assertNotIn('package="go2_nav2_runtime"', launch)
        self.assertIn("frame_mode: lidar_calibration", config)
        self.assertIn("require_base_frame_calibration: false", config)
        self.assertIn("cube_side_length: 1000.0", config)
        self.assertIn("point_filter_num: 2", config)
        self.assertIn("filter_size_surf: 0.25", config)
        self.assertIn("filter_size_map: 0.25", config)
        self.assertIn(
            "2 * MOV_THRESHOLD * mapping.det_range",
            source,
        )
        self.assertIn("scan_publish_en: false", config)
        self.assertIn("motionCommandCapability\": False", recorder)
        self.assertIn('declare_parameter("recording_enabled", False)', recorder)
        self.assertIn("if not self.recording_enabled", recorder)
        self.assertIn("bodyHeightM", recorder)
        self.assertNotIn("def _set_parameters(", recorder)
        self.assertNotIn("create_publisher", recorder)
        self.assertIn(
            "except (ExternalShutdownException, KeyboardInterrupt)",
            recorder,
        )
        self.assertIn("if rclpy.ok()", recorder)
        self.assertNotIn("void SigHandle", source)
        self.assertNotIn("signal(SIGINT", source)
        self.assertIn("FAST_LIO_MATCH_HEALTH", source)
        self.assertIn("if (fp != nullptr)", source)
        deinit_queue = livox_queue[
            livox_queue.index("bool DeInitQueue"):
            livox_queue.index("void ResetQueue")
        ]
        self.assertIn("queue->storage_packet = nullptr", deinit_queue)
        lds_destructor = livox_lds[
            livox_lds.index("Lds::~Lds"):
            livox_lds.index("void Lds::ResetLidar")
        ]
        self.assertIn("ResetLds(0)", lds_destructor)
        livox_shutdown = livox_lds_lidar[
            livox_lds_lidar.index("int LdsLidar::DeInitLdsLidar"):
            livox_lds_lidar.index("void LdsLidar::PrepareExit")
        ]
        self.assertLess(
            livox_shutdown.index("pub_handler().Uninit()"),
            livox_shutdown.index("LivoxLidarSdkUninit()"),
        )
        self.assertIn("is_initialized_ = false", livox_shutdown)
        self.assertIn(
            "static LdsLidar* const lds_lidar = new LdsLidar",
            livox_lds_header,
        )
        self.assertIn(
            "static PubHandler* const handler = new PubHandler",
            livox_pub_handler,
        )
        uninit_logger = livox_logging[
            livox_logging.index("void UninitLogger"):
        ]
        self.assertNotIn("spdlog::drop_all()", uninit_logger)
        self.assertLess(
            uninit_logger.index('spdlog::drop("console")'),
            uninit_logger.index("logger.reset()"),
        )
        self.assertIn('LINK_FLAGS "-Wl,-Bsymbolic"', livox_sdk_cmake)

    def test_fastlio_defines_gravity_aligned_odom_during_initialization(self):
        source = (
            ROOT / "src" / "FAST_LIO" / "src" / "IMU_Processing.hpp"
        ).read_text()
        self.assertIn("Eigen::Quaterniond::FromTwoVectors", source)
        self.assertIn("mean_acc.normalized(), V3D::UnitZ()", source)
        self.assertIn("init_state.grav = S2(V3D(0.0, 0.0, -G_m_s2))", source)
        self.assertNotIn(
            "init_state.grav = S2(- mean_acc / mean_acc.norm() * G_m_s2)",
            source,
        )

    def test_fastlio_launch_composes_mount_and_factory_calibrations(self):
        launch = (ROOT / "src" / "FAST_LIO" / "launch" / "mapping.launch.py").read_text()
        self.assertIn("mount.transform.compose(internal.transform)", launch)
        self.assertIn('"output.base_to_imu_translation"', launch)
        self.assertIn('"output.base_to_imu_rotation_xyzw"', launch)
        self.assertIn("mount.assert_compatible", launch)

    def test_livox_mid360s_publishes_distinct_physical_frames(self):
        launch = (
            ROOT
            / "src"
            / "livox_ros_driver2"
            / "launch_ROS2"
            / "msg_MID360s_launch.py"
        ).read_text()
        self.assertIn("frame_id      = 'lidar_link'", launch)
        self.assertIn("imu_frame_id  = 'lidar_imu'", launch)
        self.assertIn('{"imu_frame_id": imu_frame_id}', launch)

    def test_mid360_deskew_uses_real_per_point_time_not_scan_yaw(self):
        header = (
            ROOT / "src" / "FAST_LIO" / "src" / "preprocess.h"
        ).read_text()
        source = (
            ROOT / "src" / "FAST_LIO" / "src" / "preprocess.cpp"
        ).read_text()
        start = source.index("void Preprocess::mid360_handler")
        end = source.index("void Preprocess::default_handler", start)
        handler = source[start:end]

        self.assertIn("LivoxPointXyzrtlt", header)
        self.assertIn("(float, intensity, intensity)", header)
        self.assertIn("(double, timestamp, timestamp)", header)
        self.assertIn("point_timestamp_ns - first_timestamp_ns", handler)
        self.assertIn("header_timestamp_ns", handler)
        self.assertIn("kHeaderToleranceNs", handler)
        self.assertIn("time_unit != NS", handler)
        self.assertIn("MID360_TIMESTAMP_REJECT", handler)
        self.assertIn("given_offset_time = true", handler)
        self.assertNotIn("yaw_angle", handler)
        self.assertNotIn("omega_l", handler)

    def test_factory_calibration_is_shared_without_divergence(self):
        site_copy = PKG_ROOT / "config" / "mid360_internal_calibration.json"
        pipeline_copy = (
            ROOT
            / "services"
            / "go2_mapping_pipeline"
            / "config"
            / "mid360_internal_calibration.json"
        )
        self.assertEqual(site_copy.read_bytes(), pipeline_copy.read_bytes())
        calibration = SensorInternalCalibration.load(site_copy)
        self.assertEqual(calibration.transform.parent_frame, "lidar_link")
        self.assertEqual(calibration.transform.child_frame, "lidar_imu")
        self.assertEqual(calibration.transform.translation_xyz_m, (0.011, 0.02329, -0.04412))

    def test_body_cloud_transformer_rejects_wrong_input_frame(self):
        source = (
            ROOT
            / "src"
            / "go2_map_manager"
            / "src"
            / "calibrated_cloud_transformer.cpp"
        ).read_text()
        self.assertIn("message->header.frame_id != source_frame_", source)
        self.assertIn("validated mount TF unavailable; body cloud withheld", source)
        self.assertIn("output.header.frame_id = target_frame_", source)


class RigidTransformTest(unittest.TestCase):
    def assertVectorAlmostEqual(self, actual, expected):
        for left, right in zip(actual, expected):
            self.assertAlmostEqual(left, right, places=9)

    def test_inverse_round_trip(self):
        transform = RigidTransform(
            "base_link",
            "lidar_link",
            (0.25, -0.1, 0.4),
            quaternion_from_rpy(math.radians(3), math.radians(34), math.radians(-2)),
        )
        point = (1.2, -0.7, 0.3)
        self.assertVectorAlmostEqual(
            transform.inverse().apply_point(transform.apply_point(point)),
            point,
        )

    def test_composition_respects_parent_child_frames(self):
        base_lidar = RigidTransform(
            "base_link",
            "lidar_link",
            (0.2, 0.0, 0.3),
            quaternion_from_rpy(0.0, math.pi / 2.0, 0.0),
        )
        lidar_imu = RigidTransform(
            "lidar_link",
            "lidar_imu",
            (-0.011, -0.02329, 0.04412),
            (0.0, 0.0, 0.0, 1.0),
        )
        composed = base_lidar.compose(lidar_imu)
        point = (0.2, 0.3, 0.4)
        self.assertVectorAlmostEqual(
            composed.apply_point(point),
            base_lidar.apply_point(lidar_imu.apply_point(point)),
        )


class MountCalibrationCaptureSafetyTest(unittest.TestCase):
    def test_operator_moved_capture_is_passive_and_restores_saas(self):
        runner = (
            ROOT / "tools" / "run_humble_mount_calibration_static_trial.sh"
        ).read_text()
        wrapper = (
            ROOT / "tools" / "run_humble_mount_calibration_capture.sh"
        ).read_text()
        probe = (ROOT / "tools" / "probe_mount_calibration_mode.py").read_text()
        self.assertIn("PASSIVE_OPERATOR_MOVEMENT_CONFIRMED", runner)
        self.assertIn("--cap-drop ALL", runner)
        self.assertIn("--read-only", runner)
        self.assertIn('systemctl stop "$SAAS_SERVICE"', runner)
        self.assertIn('systemctl start "$SAAS_SERVICE"', runner)
        self.assertNotIn("/cmd_vel:=", runner)
        self.assertNotIn("/api/sport/request:=", runner)
        self.assertIn('choices=("static", "capture")', probe)
        self.assertIn("bodyMotionObserved", probe)
        self.assertIn("bodyStoppedAtEnd", probe)
        self.assertIn("CAPTURE_SETTLE_TIMEOUT_S", probe)
        self.assertIn("END_STATIONARY_REQUIRED_S", probe)
        self.assertIn("stable_lidar_required", probe)
        self.assertIn("lidarStableWindowRequiredCount", probe)
        self.assertIn("go2.mount_calibration_capture_trial.v1", probe)
        self.assertIn("--capture", wrapper)
        self.assertIn("$GO2_CAPTURE_ID-startup-preflight.json", runner)
        self.assertIn("--mode static", runner)
        self.assertIn("--duration-s 10", runner)
        self.assertIn("--require-standing", runner)
        self.assertIn("PASSIVE_CAPTURE_READY_WAITING_FOR_ARM", runner)
        self.assertIn("ARM_PASSIVE_CAPTURE_$GO2_CAPTURE_ID", runner)
        self.assertIn("PASSIVE_CAPTURE_STARTING_IN_5_SECONDS", runner)
        self.assertIn("set_recording_enabled true", runner)
        self.assertIn("set_recording_enabled false", runner)
        self.assertIn("PASSIVE_CAPTURE_GO", runner)
        self.assertLess(
            runner.index("$GO2_CAPTURE_ID-startup-preflight.json"),
            runner.index("PASSIVE_CAPTURE_READY_WAITING_FOR_ARM"),
        )
        self.assertLess(
            runner.index("PASSIVE_CAPTURE_READY_WAITING_FOR_ARM"),
            runner.index("PASSIVE_CAPTURE_GO"),
        )
        between_ready_and_go = runner[
            runner.index("PASSIVE_CAPTURE_READY_WAITING_FOR_ARM") :
            runner.index("PASSIVE_CAPTURE_GO")
        ]
        self.assertIn("$GO2_CAPTURE_ID-arm-preflight.json", between_ready_and_go)
        self.assertIn("/livox_mount_calibration_source", between_ready_and_go)
        self.assertIn('kill -0 "$launch_pid"', between_ready_and_go)
        self.assertIn("set_recording_enabled true", between_ready_and_go)


class MountCalibrationTest(unittest.TestCase):
    def setUp(self):
        self.contract = CoordinateContract.load(CONTRACT_PATH)
        self.base = validated_mount_dict(
            calibration_id="go2-001-mid360-001-20260802",
            contract_id=self.contract.contract_id,
            contract_sha256=self.contract.digest,
            rotation=quaternion_from_rpy(0.0, math.radians(34.0), 0.0),
        )

    def load(self, data, require_validated=False):
        temp = tempfile.NamedTemporaryFile(mode="w", suffix=".json", delete=False)
        with temp:
            json.dump(data, temp)
        self.addCleanup(Path(temp.name).unlink)
        return MountCalibration.load(Path(temp.name), require_validated=require_validated)

    def test_validated_calibration_binds_robot_sensor_and_contract(self):
        calibration = self.load(self.base, require_validated=True)
        calibration.assert_compatible(
            self.contract,
            robot_id="go2-001",
            sensor_id="mid360-001",
        )
        self.assertEqual(calibration.transform.parent_frame, "base_link")
        self.assertEqual(len(calibration.digest), 64)

    def test_draft_calibration_cannot_authorize_motion(self):
        draft = copy.deepcopy(self.base)
        draft["state"] = "draft"
        draft["approvals"] = {}
        self.load(draft)
        with self.assertRaisesRegex(ContractError, "requires validated"):
            self.load(draft, require_validated=True)

    def test_legacy_v1_file_remains_readable_but_cannot_authorize_motion(self):
        legacy = {
            "schema": "go2.mount_calibration.v1",
            "calibration_id": "legacy-test",
            "state": "validated",
            "coordinate_contract_id": self.contract.contract_id,
            "coordinate_contract_sha256": self.contract.digest,
            "robot_id": "go2-001",
            "sensor_id": "mid360-001",
            "measured_at": "2026-08-02T12:00:00+08:00",
            "method": "legacy manual fixture",
            "transform": self.base["transform"],
            "quality": {
                "gravity_residual_deg": 0.2,
                "translation_stddev_m": 0.003,
                "rotation_stddev_deg": 0.15,
                "stationary_sample_count": 500,
            },
            "approvals": self.base["approvals"],
        }
        self.load(legacy)
        with self.assertRaisesRegex(ContractError, "legacy mount calibration"):
            self.load(legacy, require_validated=True)

    def test_v2_rejects_unobservable_parallel_axis_capture(self):
        broken = copy.deepcopy(self.base)
        broken["quality"]["rotation_axis_ratio"] = 0.001
        with self.assertRaisesRegex(ContractError, "rotation_axis_ratio"):
            self.load(broken, require_validated=True)

    def test_v2_requires_independent_validation_before_authorization(self):
        broken = copy.deepcopy(self.base)
        del broken["independent_validation"]
        with self.assertRaisesRegex(ContractError, "independent_validation"):
            self.load(broken, require_validated=True)

    def test_wrong_robot_is_rejected_even_with_valid_content(self):
        calibration = self.load(self.base, require_validated=True)
        with self.assertRaisesRegex(ContractError, "different robot"):
            calibration.assert_compatible(
                self.contract,
                robot_id="go2-999",
                sensor_id="mid360-001",
            )

    def test_map_contract_change_invalidates_old_calibration(self):
        changed_data = copy.deepcopy(json.loads(CONTRACT_PATH.read_text()))
        changed_data["frames"]["map"]["meaning"] += " changed"
        temp = tempfile.NamedTemporaryFile(mode="w", suffix=".json", delete=False)
        with temp:
            json.dump(changed_data, temp)
        self.addCleanup(Path(temp.name).unlink)
        changed_contract = CoordinateContract.load(Path(temp.name))
        calibration = self.load(self.base, require_validated=True)
        with self.assertRaisesRegex(ContractError, "hash does not match"):
            calibration.assert_compatible(
                changed_contract,
                robot_id="go2-001",
                sensor_id="mid360-001",
            )


if __name__ == "__main__":
    unittest.main()
