import json
import hashlib
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for package_root in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(package_root) not in sys.path:
        sys.path.insert(0, str(package_root))

from go2_mapping_pipeline.core import (  # noqa: E402
    BagIdentity,
    GlimConfigBuilder,
    MapQualityGateRejected,
    MappingPipeline,
    PipelineError,
    SensorInternalCalibration,
    validate_glim_dump,
)
from go2_mapping_pipeline.cli import (  # noqa: E402
    build_parser as build_mapping_parser,
    main as mapping_cli_main,
)
from go2_mapping_pipeline.map_quality import MapQualityPolicy  # noqa: E402
from go2_site_ops.map_store import MapVersionStore  # noqa: E402
from go2_site_ops.calibration import MountCalibration  # noqa: E402
from tests.site_overview_fixture import write_grayscale_png  # noqa: E402
from tests.mount_calibration_fixture import validated_mount_dict  # noqa: E402


GLIM_COMMIT = "aafbbff547bef21e48234ed3f810729552c2aa80"
GLIM_ROS2_COMMIT = "4dccdaa4a1b27a3ab324981336a8fdb4ea67f1b4"


def validated_mount():
    return MountCalibration.from_dict(
        validated_mount_dict(
            calibration_id="mapping-test-mount",
            robot_id="go2-test",
            sensor_id="mid360-test",
            translation=(0.2, 0.0, 0.3),
        ),
        require_validated=True,
    )


def write_base_config(root):
    root.mkdir()
    (root / "config.json").write_text(
        """{
          // profile files are patched by Go2
          \"global\": {
            \"config_ros\": \"config_ros.json\",
            \"config_sensors\": \"config_sensors.json\",
            \"config_preprocess\": \"config_preprocess.json\",
            \"config_logging\": \"config_logging.json\",
            \"config_viewer\": \"config_viewer.json\",
            \"config_odometry\": \"config_odometry_gpu.json\",
            \"config_sub_mapping\": \"config_sub_mapping_gpu.json\",
            \"config_global_mapping\": \"config_global_mapping_gpu.json\"
          }
        }""",
        encoding="utf-8",
    )
    (root / "config_ros.json").write_text(
        """{
          \"glim_ros\": {
            \"acc_scale\": 0.0,
            \"points_topic\": \"/old/points\",
            \"imu_topic\": \"/old/imu\",
            \"extension_modules\": [\"libstandard_viewer.so\"]
          }
        }""",
        encoding="utf-8",
    )
    (root / "config_sensors.json").write_text(
        """{
          /* this unsafe example value must be replaced */
          \"sensors\": {\"T_lidar_imu\": [9, 9, 9, 0, 0, 0, 1]}
        }""",
        encoding="utf-8",
    )
    for name in (
        "config_preprocess.json",
        "config_logging.json",
        "config_viewer.json",
        "config_odometry_cpu.json",
        "config_sub_mapping_cpu.json",
        "config_global_mapping_cpu.json",
        "config_odometry_gpu.json",
        "config_sub_mapping_gpu.json",
        "config_global_mapping_gpu.json",
    ):
        (root / name).write_text("{}\n", encoding="utf-8")


def write_bag(root, points_type="sensor_msgs/msg/PointCloud2"):
    root.mkdir()
    (root / "metadata.yaml").write_text(
        """rosbag2_bagfile_information:
  version: 9
  storage_identifier: sqlite3
  relative_file_paths:
    - capture_0.db3
  topics_with_message_count:
    - topic_metadata:
        name: /mapping/livox/lidar
        type: %s
        serialization_format: cdr
      message_count: 20
    - topic_metadata:
        name: /mapping/livox/imu
        type: sensor_msgs/msg/Imu
        serialization_format: cdr
      message_count: 400
    - topic_metadata:
        name: /mapping/acquisition_pass
        type: std_msgs/msg/String
        serialization_format: cdr
      message_count: 20
"""
        % points_type,
        encoding="utf-8",
    )
    (root / "capture_0.db3").write_bytes(b"fixture rosbag storage")


def write_production_capture_manifest(
    path, bag_path, calibration, *, site_id, operator, mount_calibration
):
    bag = BagIdentity.inspect(
        bag_path, pass_topic="/mapping/acquisition_pass"
    )
    evidence = {
        "sessionId": "delivery-fixture",
        "siteId": site_id,
        "operator": operator,
        "startedAt": 1.0,
        "target": {"route": [[0.0, 0.0], [2.0, 0.0]]},
        "coverageSummary": {
            "missingCells": 0,
            "weakCells": 0,
            "reviewCells": 0,
        },
        "coverageStateSha256": "d" * 64,
    }
    payload = {
        "schema": "go2.mapping_capture_manifest.v2",
        "captureClass": "production_field_mapping",
        "productionMapEligible": True,
        "captureAuthority": {
            "kind": "robot_local_persistent",
            "productionEligible": True,
            "robotSealSha256": "7" * 64,
            "robotDeclaredSealSha256": "8" * 64,
            "robotFileSetHash": "9" * 64,
            "diagnosticsSha256": "a" * 64,
        },
        "sealedAt": 4.0,
        "sessionEvidence": evidence,
        "sessionEvidenceSha256": hashlib.sha256(
            json.dumps(
                evidence, ensure_ascii=False, sort_keys=True, separators=(",", ":")
            ).encode("utf-8")
        ).hexdigest(),
        "bag": bag.to_dict(),
        "referenceRoute": {"required": False, "present": False},
        "calibrationBinding": {
            "robotId": mount_calibration.raw["robot_id"],
            "sensorId": mount_calibration.raw["sensor_id"],
            "coordinateContractId": mount_calibration.raw["coordinate_contract_id"],
            "coordinateContractSha256": mount_calibration.raw[
                "coordinate_contract_sha256"
            ],
            "mountCalibrationId": mount_calibration.calibration_id,
            "mountCalibrationSha256": mount_calibration.digest,
            "sensorInternalCalibrationId": calibration.calibration_id,
            "sensorInternalCalibrationSha256": calibration.sha256,
        },
    }
    payload["manifestSha256"] = hashlib.sha256(
        json.dumps(
            payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")
        ).encode("utf-8")
    ).hexdigest()
    path.write_text(json.dumps(payload), encoding="utf-8")
    return payload


def write_dump(root, config_source, jump=False):
    root.mkdir(parents=True)
    shutil.copytree(str(config_source), str(root / "config"))
    (root / "graph.bin").write_bytes(b"graph")
    (root / "values.bin").write_bytes(b"values")
    poses = [
        "1.0 0 0 0 0 0 0 1",
        "2.0 1 0 0 0 0 0 1",
        "3.0 %s 0 0 0 0 0 1" % (30 if jump else 2),
    ]
    trajectory = "\n".join(poses) + "\n"
    (root / "traj_lidar.txt").write_text(trajectory, encoding="utf-8")
    (root / "traj_imu.txt").write_text(trajectory, encoding="utf-8")
    submap = root / "000000"
    submap.mkdir()
    (submap / "data.bin").write_bytes(b"submap")


def write_xyz_ply(path, point_count=3):
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        "comment frame map\n"
        "comment source registered_livox_acquisition_pass\n"
        "element vertex %d\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "end_header\n" % point_count
    ).encode("ascii")
    path.write_bytes(header + b"\x00" * (point_count * 12))


def write_stability_observations(path, comparison_root=None):
    stable = [0, 0, 0]
    temporary = [[8, 4, 0], [9, 4, 0]]
    observable = [stable] + temporary
    path.write_text(
        json.dumps(
            {
                "schema": "go2.stability_observations.v1",
                "resolutionM": 0.25,
                "sessions": [
                    {
                        "acquisitionId": "outbound",
                        "hitVoxels": observable,
                        "observableVoxels": observable,
                    },
                    {
                        "acquisitionId": "return",
                        "hitVoxels": [stable],
                        "observableVoxels": observable,
                    },
                    {
                        "acquisitionId": "cross-view",
                        "hitVoxels": [stable],
                        "observableVoxels": observable,
                    },
                ],
                "comparisonClouds": [
                    {
                        "acquisitionId": acquisition_id,
                        "path": acquisition_id + ".ply",
                        "frame": "map",
                        "pointCount": 3,
                    }
                    for acquisition_id in ("outbound", "return", "cross-view")
                ],
            }
        ),
        encoding="utf-8",
    )
    if comparison_root is not None:
        comparison_root.mkdir()
        for acquisition_id in ("outbound", "return", "cross-view"):
            write_xyz_ply(comparison_root / (acquisition_id + ".ply"))


def dufomap_contract():
    contract = {
        "schema": "go2.dynamic_map_engine_contract.v1",
        "id": "dufomap",
        "name": "DUFOMap",
        "version": "1.1.1",
        "sourceUrl": "https://github.com/KTH-RPL/dufomap",
        "publicationDoi": "10.1109/LRA.2024.3387658",
        "license": "BSD-3-Clause",
        "registrationProvider": "GLIM",
        "inputPointFrame": "map",
        "inputPoseFrame": "map_to_lidar_link",
        "classificationMeaning": {
            "static": "not observed free",
            "dynamic": "occupied and observed free",
            "unknown": "insufficient evidence",
        },
        "parameters": {
            "mapResolutionM": 0.1,
            "reviewResolutionM": 0.25,
            "inflateHitsDistanceM": 0.2,
            "inflateUnknownDepth": 2,
        },
        "runtime": {"pythonPackage": "dufomap==1.1.1"},
    }
    contract["contractSha256"] = hashlib.sha256(
        json.dumps(
            contract,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
        ).encode("utf-8")
    ).hexdigest()
    return contract


class FakeDynamicReviewEngine:
    def run(
        self,
        *,
        raw_observations_path,
        registered_scan_root,
        output_path,
        clean_map_path,
        dynamic_map_path,
    ):
        raw = json.loads(Path(raw_observations_path).read_text(encoding="utf-8"))
        Path(clean_map_path).parent.mkdir(parents=True, exist_ok=True)
        Path(clean_map_path).write_bytes(b"clean-map-fixture")
        Path(dynamic_map_path).write_bytes(b"dynamic-map-fixture")
        payload = {
            "schema": "go2.dynamic_map_observations.v2",
            "resolutionM": 0.25,
            "engine": dufomap_contract(),
            "source": raw["source"],
            "sessions": raw["sessions"],
            "staticVoxels": [[0, 0, 0]],
            "dynamicVoxels": [[8, 4, 0], [9, 4, 0]],
            "unknownVoxels": [],
            "comparisonClouds": raw["comparisonClouds"],
            "artifacts": {
                "cleanMap": {
                    "path": "clean_map.pcd",
                    "frame": "map",
                    "pointCount": 100,
                    "sha256": hashlib.sha256(b"clean-map-fixture").hexdigest(),
                },
                "dynamicMap": {
                    "path": "dynamic_map.pcd",
                    "frame": "map",
                    "pointCount": 10,
                    "sha256": hashlib.sha256(b"dynamic-map-fixture").hexdigest(),
                },
            },
        }
        Path(output_path).write_text(json.dumps(payload), encoding="utf-8")
        return payload


class FakeRunner:
    def __init__(self, fail_glim=False):
        self.fail_glim = fail_glim
        self.commands = []

    def run(self, command, *, cwd, log_path):
        self.commands.append(list(command))
        log_path.parent.mkdir(parents=True, exist_ok=True)
        log_path.write_text("fixture command\n", encoding="utf-8")
        if "glim_rosbag" in command:
            if self.fail_glim:
                return 7
            dump_parameter = next(
                value for value in command if value.startswith("dump_path:=")
            )
            write_dump(
                Path(dump_parameter.split(":=", 1)[1]),
                Path(cwd) / "config",
            )
            return 0
        if "offline_viewer" in command:
            export_path = Path(command[command.index("--export_path") + 1])
            export_path.write_text(
                "ply\nformat ascii 1.0\nelement vertex 4\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n"
                "0 0 0\n2 0 0\n0 2 0\n2 2 0\n",
                encoding="ascii",
            )
            return 0
        if command and command[0] == "PotreeConverter-fixture":
            destination = Path(command[command.index("-o") + 1])
            destination.mkdir()
            (destination / "metadata.json").write_text(
                json.dumps(
                    {
                        "version": "2.0",
                        "boundingBox": {
                            "min": [0, 0, 0],
                            "max": [2, 2, 2],
                        },
                    }
                ),
                encoding="utf-8",
            )
            (destination / "hierarchy.bin").write_bytes(b"hierarchy")
            (destination / "octree.bin").write_bytes(b"octree")
            return 0
        if command and command[0] == "pdal-fixture":
            pipeline = json.loads(Path(command[2]).read_text(encoding="utf-8"))
            writer = pipeline["pipeline"][-1]
            if writer["type"] == "writers.las":
                Path(writer["filename"]).write_bytes(b"fixture-las")
            elif writer["type"] == "writers.gdal":
                Path(writer["filename"]).write_bytes(b"fixture-geotiff")
            else:
                return 98
            return 0
        if command and command[0] == "gdal_translate-fixture":
            pipeline = json.loads(
                (Path(command[-1]).parent / "pipeline.json").read_text(encoding="utf-8")
            )
            writer = pipeline["pipeline"][-1]
            write_grayscale_png(
                Path(command[-1]), int(writer["width"]), int(writer["height"])
            )
            return 0
        if command and command[0] == "stability-fixture":
            output = Path(command[command.index("--output") + 1])
            comparison_root = Path(
                command[command.index("--comparison-cloud-root") + 1]
            )
            registered_root = Path(
                command[command.index("--registered-scan-root") + 1]
            )
            write_stability_observations(output, comparison_root)
            registered_root.mkdir()
            (registered_root / "00000000.pcd").write_bytes(b"pcd-fixture")
            payload = json.loads(output.read_text(encoding="utf-8"))
            payload["source"] = {
                "algorithm": "OctoMap fixture",
                "bagFileSetHash": command[command.index("--bag-hash") + 1],
                "trajectorySha256": command[
                    command.index("--trajectory-hash") + 1
                ],
            }
            payload["registeredScanFrames"] = [
                {
                    "acquisitionId": "outbound",
                    "path": "00000000.pcd",
                    "frame": "map",
                    "timestamp": 1.0,
                    "pointCount": 100,
                }
            ]
            output.write_text(json.dumps(payload), encoding="utf-8")
            return 0
        return 99


class MappingPipelineTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.base_config = self.root / "base-config"
        write_base_config(self.base_config)
        self.calibration = SensorInternalCalibration(
            calibration_id="fixture-mid360-internal-v1",
            t_lidar_imu_tum=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            source="unit-test fixture only; not a deployment calibration",
            validated=True,
        )
        self.builder = GlimConfigBuilder(
            self.base_config,
            glim_commit=GLIM_COMMIT,
            glim_ros2_commit=GLIM_ROS2_COMMIT,
        )

    def tearDown(self):
        # MapVersionStore seals files read-only. Make test output writable so
        # TemporaryDirectory can remove it on every supported platform.
        for path in self.root.rglob("*"):
            try:
                path.chmod(0o755 if path.is_dir() else 0o644)
            except OSError:
                pass
        self.temporary.cleanup()

    def pipeline(self, runner=None, map_quality_policy=None):
        return MappingPipeline(
            self.root / "pipeline",
            self.builder,
            runner=runner or FakeRunner(),
            ros2_executable="ros2-fixture",
            potree_converter_executable="PotreeConverter-fixture",
            pdal_executable="pdal-fixture",
            gdal_translate_executable="gdal_translate-fixture",
            stability_extractor_executable="stability-fixture",
            dynamic_review_engine=FakeDynamicReviewEngine(),
            map_quality_policy=map_quality_policy
            or MapQualityPolicy(
                    minimum_vertex_count=3,
                    minimum_horizontal_span_m=0.1,
                    density_grid_resolution_m=0.25,
                    minimum_occupied_cells=3,
                    minimum_median_points_per_cell=1.0,
                    maximum_ground_tilt_deg=45.0,
                    minimum_ground_cells=3,
                    image_size_px=64,
                ),
        )

    def test_sensor_internal_calibration_has_no_unvalidated_default(self):
        with self.assertRaisesRegex(PipelineError, "explicitly validated"):
            SensorInternalCalibration(
                calibration_id="unsafe",
                t_lidar_imu_tum=(0, 0, 0, 0, 0, 0, 1),
                source="guess",
                validated=False,
            )

    def test_cli_can_validate_pinned_factory_calibration(self):
        self.assertEqual(mapping_cli_main(["validate-calibration"]), 0)

    def test_cli_keeps_standard_topics_but_allows_explicit_legacy_import(self):
        parser = build_mapping_parser()
        common = [
            "prepare-session",
            "--root",
            str(self.root / "jobs"),
            "--glim-config",
            str(self.base_config),
            "--session-id",
            "legacy-smoke",
            "--site-id",
            "legacy-site",
            "--operator",
            "test",
            "--bag",
            str(self.root / "bag"),
        ]
        standard = parser.parse_args(common)
        self.assertEqual(standard.points_topic, "/mapping/livox/lidar")
        self.assertEqual(standard.imu_topic, "/mapping/livox/imu")

        legacy = parser.parse_args(
            common
            + [
                "--points-topic",
                "/cloud_registered_body",
                "--imu-topic",
                "/livox/imu",
            ]
        )
        self.assertEqual(legacy.points_topic, "/cloud_registered_body")
        self.assertEqual(legacy.imu_topic, "/livox/imu")

    def test_cli_can_inspect_an_existing_ply_without_glim(self):
        source = self.root / "existing-map.ply"
        output = self.root / "existing-map-quality"
        source.write_text(
            "ply\nformat ascii 1.0\nelement vertex 4\n"
            "property float x\nproperty float y\nproperty float z\nend_header\n"
            "0 0 0\n4 0 0\n0 4 0\n4 4 0\n",
            encoding="ascii",
        )
        self.assertEqual(
            mapping_cli_main(
                [
                    "inspect-map-quality",
                    "--source-ply",
                    str(source),
                    "--output",
                    str(output),
                    "--map-min-vertices",
                    "3",
                    "--map-min-occupied-cells",
                    "3",
                    "--map-min-median-cell-points",
                    "1",
                    "--map-quality-image-size",
                    "64",
                ]
            ),
            0,
        )
        self.assertTrue((output / "report.html").is_file())

    def test_official_mid360_internal_record_has_documented_axes_and_translation(self):
        calibration = SensorInternalCalibration.from_file(
            ROOT
            / "services"
            / "go2_mapping_pipeline"
            / "config"
            / "mid360_internal_calibration.json"
        )
        self.assertEqual(
            calibration.t_lidar_imu_tum,
            (0.011, 0.02329, -0.04412, 0.0, 0.0, 0.0, 1.0),
        )
        self.assertEqual(calibration.to_dict()["transform"]["parentFrame"], "lidar_link")
        self.assertEqual(calibration.to_dict()["transform"]["childFrame"], "lidar_imu")

    def test_config_builder_patches_mid360_topics_scale_frames_and_cpu_profile(self):
        destination = self.root / "configured"
        manifest = self.builder.build(
            destination,
            self.calibration,
            compute_profile="cpu",
        )
        ros_config = json.loads((destination / "config_ros.json").read_text())
        global_config = json.loads((destination / "config.json").read_text())
        sensor_config = json.loads((destination / "config_sensors.json").read_text())
        self.assertEqual(ros_config["glim_ros"]["acc_scale"], 9.80665)
        self.assertEqual(ros_config["glim_ros"]["points_topic"], "/livox/lidar")
        self.assertEqual(ros_config["glim_ros"]["extension_modules"], [])
        self.assertEqual(global_config["global"]["config_odometry"], "config_odometry_cpu.json")
        self.assertEqual(sensor_config["sensors"]["T_lidar_imu"], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        self.assertEqual(manifest["sensorInternalCalibrationHash"], self.calibration.sha256)

    def test_config_builder_materializes_a_sealed_installation_as_a_sealed_job_copy(self):
        for path in self.base_config.rglob("*"):
            path.chmod(0o555 if path.is_dir() else 0o444)
        self.base_config.chmod(0o555)

        destination = self.root / "configured-from-sealed-install"
        self.builder.build(destination, self.calibration, compute_profile="cpu")

        self.assertEqual(
            json.loads((destination / "config_ros.json").read_text())["glim_ros"][
                "points_topic"
            ],
            "/livox/lidar",
        )
        for path in [destination, *destination.rglob("*")]:
            self.assertEqual(os.stat(path).st_mode & 0o222, 0, str(path))

    def test_custom_livox_bag_is_rejected_before_glim(self):
        bag = self.root / "custom-bag"
        write_bag(bag, "livox_ros_driver2/msg/CustomMsg")
        with self.assertRaisesRegex(PipelineError, "topic contract mismatch"):
            BagIdentity.inspect(bag)

    def test_empty_acquisition_pass_is_rejected_for_formal_capture(self):
        bag = self.root / "empty-pass-bag"
        write_bag(bag)
        metadata = (bag / "metadata.yaml").read_text(encoding="utf-8")
        metadata = metadata.replace(
            "name: /mapping/acquisition_pass\n        type: std_msgs/msg/String\n        serialization_format: cdr\n      message_count: 20",
            "name: /mapping/acquisition_pass\n        type: std_msgs/msg/String\n        serialization_format: cdr\n      message_count: 0",
        )
        (bag / "metadata.yaml").write_text(metadata, encoding="utf-8")
        with self.assertRaisesRegex(PipelineError, "contain no messages"):
            BagIdentity.inspect(bag, pass_topic="/mapping/acquisition_pass")

    def test_glim_dump_rejects_large_trajectory_jump(self):
        configured = self.root / "configured-jump"
        self.builder.build(configured, self.calibration)
        dump = self.root / "jump-dump"
        write_dump(dump, configured, jump=True)
        with self.assertRaisesRegex(PipelineError, "discontinuity"):
            validate_glim_dump(dump)

    def test_single_session_runs_exports_and_publishes_immutable_review_version(self):
        bag = self.root / "bag-1"
        write_bag(bag)
        mount = validated_mount()
        capture_manifest_path = self.root / "capture-manifest.json"
        capture_manifest = write_production_capture_manifest(
            capture_manifest_path,
            bag,
            self.calibration,
            site_id="园区-A",
            operator="现场交付员",
            mount_calibration=mount,
        )
        runner = FakeRunner()
        pipeline = self.pipeline(runner)
        prepared = pipeline.prepare_session(
            session_id="capture-001",
            site_id="园区-A",
            operator="现场交付员",
            bag_path=bag,
            calibration=self.calibration,
            capture_manifest_path=capture_manifest_path,
            capture_manifest_sha256=capture_manifest["manifestSha256"],
        )
        self.assertEqual(prepared["state"], "prepared")
        self.assertIn("dump_path:=", " ".join(prepared["command"]))

        completed = pipeline.run_session("capture-001")
        self.assertEqual(completed["state"], "complete")
        self.assertEqual(completed["quality"]["submapCount"], 1)

        registered = pipeline.register_reference_route(
            "capture-001",
            trace={
                "schema": "go2.reference_route_trace.v1",
                "source": "field_trace",
                "frame": "odom",
                "corridorMarginM": 6.0,
                "samples": [
                    {"timestamp": 1.0, "pose": [5.0, 2.0, 0.0]},
                    {"timestamp": 3.0, "pose": [7.0, 2.0, 0.0]},
                ],
            },
            mount_calibration=mount,
            capture_manifest_sha256=capture_manifest["manifestSha256"],
        )
        self.assertEqual(registered["waypointCount"], 2)

        build = pipeline.create_build(
            build_id="build-001",
            site_id="园区-A",
            session_ids=["capture-001"],
            reference_route_path=Path(registered["path"]),
        )
        self.assertEqual(build["state"], "dump_selected")
        artifacts = pipeline.produce_review_artifacts("build-001")
        self.assertEqual(artifacts["state"], "review_artifacts_ready")
        export_command = next(
            command for command in runner.commands if "offline_viewer" in command
        )
        self.assertEqual(export_command[0], "xvfb-run")
        self.assertIn("--auto-servernum", export_command)
        png_command = next(
            command
            for command in runner.commands
            if command and command[0] == "gdal_translate-fixture"
        )
        self.assertEqual(png_command[png_command.index("-exponent") + 1], "0.35")
        converter_command = next(
            command for command in runner.commands
            if command and command[0] == "PotreeConverter-fixture"
        )
        self.assertEqual(Path(converter_command[1]).suffix.lower(), ".las")
        self.assertTrue(Path(converter_command[1]).is_file())
        self.assertTrue(
            Path(artifacts["artifacts"]["siteOverview"], "metadata.json").is_file()
        )
        extracted = pipeline.extract_stability_observations("build-001")
        self.assertEqual(extracted["state"], "stability_observations_ready")
        observations = Path(extracted["artifacts"]["stabilityObservations"])
        reviewed = pipeline.generate_review_tasks(
            "build-001",
            observations_path=observations,
        )
        self.assertEqual(reviewed["state"], "review_tasks_ready")
        self.assertEqual(reviewed["stability"]["reviewTaskCount"], 1)
        self.assertEqual(reviewed["stability"]["visualComparisonPassCount"], 3)
        tasks = json.loads(Path(reviewed["artifacts"]["reviewTasks"]).read_text())
        visual = tasks["tasks"][0]["evidence"]["visualComparison"]
        self.assertTrue(tasks["tasks"][0]["decisionReadiness"]["ready"])
        self.assertEqual(visual["schema"], "go2.review_visual_comparison.v1")
        self.assertEqual(visual["cameraContract"], "same_task_bounds_v1")
        self.assertEqual(visual["present"]["acquisitionId"], "outbound")
        self.assertIn(visual["clear"]["acquisitionId"], {"cross-view", "return"})
        for side in ("present", "clear"):
            self.assertTrue(
                Path(reviewed["artifacts"]["potree"], visual[side]["metadataPath"]).is_file()
            )

        map_store = MapVersionStore(self.root / "maps")
        manifest = pipeline.publish_review_version(
            build_id="build-001",
            map_store=map_store,
            created_by="制图服务",
            coordinate_contract_hash="a" * 64,
            calibration_bundle_hash=self.calibration.sha256,
            version_id="review-v1",
        )
        self.assertEqual(manifest["purpose"], "review")
        self.assertIn("site_overview", manifest["artifacts"])
        self.assertIn("dynamic_map_analysis", manifest["artifacts"])
        self.assertTrue(
            (
                self.root
                / "maps"
                / "versions"
                / "review-v1"
                / "artifacts"
                / "review"
                / "dynamic_map_analysis"
                / "clean_map.pcd"
            ).is_file()
        )
        self.assertIn("reference_route", manifest["artifacts"])
        self.assertIn("capture_manifests", manifest["artifacts"])
        self.assertEqual(manifest["sourceSessionIds"], ["capture-001"])
        self.assertTrue((self.root / "maps" / "versions" / "review-v1" / "manifest.json").is_file())

    def test_engineering_bag_can_run_glim_but_cannot_enter_map_store(self):
        bag = self.root / "engineering-bag"
        write_bag(bag)
        pipeline = self.pipeline(FakeRunner())
        prepared = pipeline.prepare_session(
            session_id="engineering-001",
            site_id="site-a",
            operator="engineer",
            bag_path=bag,
            calibration=self.calibration,
        )
        self.assertFalse(prepared["captureContract"]["productionMapEligible"])
        pipeline.run_session("engineering-001")
        build = pipeline.create_build(
            build_id="engineering-build",
            site_id="site-a",
            session_ids=["engineering-001"],
        )
        self.assertFalse(build["productionMapEligible"])
        build_path = self.root / "pipeline" / "builds" / "engineering-build" / "build.json"
        payload = json.loads(build_path.read_text())
        payload["state"] = "review_tasks_ready"
        payload["artifacts"] = {}
        build_path.write_text(json.dumps(payload))
        with self.assertRaisesRegex(PipelineError, "cannot enter the map version store"):
            pipeline.publish_review_version(
                build_id="engineering-build",
                map_store=MapVersionStore(self.root / "engineering-maps"),
                created_by="engineer",
                coordinate_contract_hash="a" * 64,
                calibration_bundle_hash=self.calibration.sha256,
            )

    def test_geometry_rejection_keeps_diagnostics_and_blocks_review(self):
        bag = self.root / "quality-rejection-bag"
        write_bag(bag)
        policy = MapQualityPolicy(
            minimum_vertex_count=10,
            minimum_horizontal_span_m=0.1,
            density_grid_resolution_m=0.25,
            minimum_occupied_cells=3,
            minimum_median_points_per_cell=1.0,
            maximum_ground_tilt_deg=45.0,
            minimum_ground_cells=3,
            image_size_px=64,
        )
        pipeline = self.pipeline(FakeRunner(), map_quality_policy=policy)
        pipeline.prepare_session(
            session_id="quality-rejection",
            site_id="site-a",
            operator="engineer",
            bag_path=bag,
            calibration=self.calibration,
        )
        pipeline.run_session("quality-rejection")
        pipeline.create_build(
            build_id="quality-rejection-build",
            site_id="site-a",
            session_ids=["quality-rejection"],
        )
        with self.assertRaisesRegex(
            MapQualityGateRejected, "MAP_VERTEX_COUNT_TOO_LOW"
        ):
            pipeline.produce_review_artifacts("quality-rejection-build")
        rejected = pipeline.build_status("quality-rejection-build")
        self.assertEqual(rejected["state"], "map_quality_failed")
        self.assertFalse(rejected["mapQuality"]["geometryEligible"])
        quality_root = Path(rejected["artifacts"]["mapQuality"])
        self.assertTrue((quality_root / "report.html").is_file())
        self.assertTrue((quality_root / "images" / "trajectory_top.png").is_file())
        events = (
            self.root
            / "pipeline"
            / "builds"
            / "quality-rejection-build"
            / "logs"
            / "events.jsonl"
        ).read_text(encoding="utf-8")
        self.assertIn('"state": "rejected"', events)

    def test_tampered_production_manifest_is_rejected_before_glim(self):
        bag = self.root / "tampered-bag"
        write_bag(bag)
        mount = validated_mount()
        path = self.root / "tampered-manifest.json"
        manifest = write_production_capture_manifest(
            path,
            bag,
            self.calibration,
            site_id="site-a",
            operator="operator",
            mount_calibration=mount,
        )
        manifest["productionMapEligible"] = False
        path.write_text(json.dumps(manifest))
        with self.assertRaisesRegex(PipelineError, "not eligible"):
            self.pipeline(FakeRunner()).prepare_session(
                session_id="tampered-001",
                site_id="site-a",
                operator="operator",
                bag_path=bag,
                calibration=self.calibration,
                capture_manifest_path=path,
                capture_manifest_sha256=manifest["manifestSha256"],
            )

    def test_failed_glim_job_is_persisted_and_not_reused(self):
        bag = self.root / "bag-fail"
        write_bag(bag)
        pipeline = self.pipeline(FakeRunner(fail_glim=True))
        pipeline.prepare_session(
            session_id="capture-fail",
            site_id="site-a",
            operator="operator",
            bag_path=bag,
            calibration=self.calibration,
        )
        with self.assertRaisesRegex(PipelineError, "exited with 7"):
            pipeline.run_session("capture-fail")
        record = json.loads(
            (self.root / "pipeline" / "sessions" / "capture-fail" / "job.json").read_text()
        )
        self.assertEqual(record["state"], "failed")
        with self.assertRaisesRegex(PipelineError, "not prepared"):
            pipeline.run_session("capture-fail")

    def test_multiple_sessions_require_engineering_merge_approval(self):
        runner = FakeRunner()
        pipeline = self.pipeline(runner)
        for index in (1, 2):
            bag = self.root / ("bag-%d" % index)
            write_bag(bag)
            session_id = "capture-%03d" % index
            pipeline.prepare_session(
                session_id=session_id,
                site_id="site-a",
                operator="operator",
                bag_path=bag,
                calibration=self.calibration,
            )
            pipeline.run_session(session_id)
        build = pipeline.create_build(
            build_id="multi-build",
            site_id="site-a",
            session_ids=["capture-001", "capture-002"],
        )
        self.assertEqual(build["state"], "awaiting_merge_review")
        with self.assertRaisesRegex(PipelineError, "no approved"):
            pipeline.produce_review_artifacts("multi-build")

        merged = self.root / "engineer-merged"
        write_dump(
            merged,
            self.root / "pipeline" / "sessions" / "capture-001" / "config",
        )
        accepted = pipeline.accept_merged_dump(
            build_id="multi-build",
            merged_dump=merged,
            approved_by="mapping-engineer",
            note="global and fine registration inspected; no missing graph edges",
        )
        self.assertEqual(accepted["state"], "dump_selected")
        self.assertIn("merged_dump", accepted["selectedDumpPath"])


if __name__ == "__main__":
    unittest.main()
