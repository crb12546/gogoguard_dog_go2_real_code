import hashlib
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
if str(PIPELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(PIPELINE_ROOT))
if str(SITE_OPS_ROOT) not in sys.path:
    sys.path.insert(0, str(SITE_OPS_ROOT))

from go2_mapping_pipeline.mount_calibration_solver import (  # noqa: E402
    CalibrationSolveError,
    _rotation_quaternion,
    _rpy_rotation,
    _transform,
    assess_campaign,
    assess_capture,
    solve_mount_calibration,
    write_solution,
)
from go2_mapping_pipeline.mount_calibration_validation import (  # noqa: E402
    MountCalibrationValidationError,
    evaluate_independent_evidence,
    write_validated_calibration,
)
from go2_site_ops.calibration import MountCalibration  # noqa: E402

try:
    import cv2
    import numpy as np

    HAS_ANALYSIS_DEPS = True
except ImportError:
    cv2 = None
    np = None
    HAS_ANALYSIS_DEPS = False


def body_pose(t):
    rpy = [
        0.25 * math.sin(0.61 * t) + 0.08 * math.sin(1.67 * t),
        0.22 * math.sin(0.43 * t + 0.3),
        0.12 * t + 0.30 * math.sin(0.31 * t),
    ]
    position = [
        0.08 * t + 0.40 * math.sin(0.20 * t),
        0.50 * math.sin(0.35 * t),
        0.15 * math.sin(0.27 * t),
    ]
    return _transform(_rpy_rotation(rpy), position), rpy


def angular_speed(t):
    # Distinct bursts model the guided left/right/pitch/roll movements and make
    # the source-clock offset uniquely observable instead of periodic.
    return float(
        0.06
        + 0.75 * math.exp(-((t - 4.7) / 0.32) ** 2)
        + 0.45 * math.exp(-((t - 11.4) / 0.75) ** 2)
        + 0.90 * math.exp(-((t - 22.8) / 0.24) ** 2)
        + 0.15 * math.exp(-((t - 27.1) / 1.10) ** 2)
    )


@unittest.skipUnless(HAS_ANALYSIS_DEPS, "locked OpenCV/NumPy analysis runtime optional")
class MountCalibrationSolverTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.mount = _transform(
            _rpy_rotation([0.03, math.radians(34.0), -0.02]),
            [0.20, -0.01, 0.32],
        )

    def make_capture(self, index, corrupt_mount=None):
        capture_id = "synthetic-%d" % index
        path = self.root / (capture_id + ".jsonl")
        world_bridge = _transform(
            _rpy_rotation([0.1 * index, -0.04 * index, 0.3 * index]),
            [2.0 * index, -0.7 * index, 0.2],
        )
        mount = corrupt_mount if corrupt_mount is not None else self.mount
        records = [
            {
                "recordType": "metadata",
                "schema": "go2.mount_calibration_capture.v1",
                "captureId": capture_id,
                "robotId": "go2-001",
                "sensorId": "mid360-001",
            }
        ]
        epoch_ns = 1_800_000_000_000_000_000 + index * 100_000_000_000
        monotonic_ns = 2_000_000_000_000 + index * 100_000_000_000
        for sample in range(601):
            t = sample * 0.05
            pose, rpy = body_pose(t)
            speed = angular_speed(t)
            records.append(
                {
                    "recordType": "body_pose",
                    "sourceStampNs": epoch_ns + round(t * 1.0e9),
                    "receiveEpochNs": epoch_ns + round((t + 0.010) * 1.0e9),
                    "receiveMonotonicNs": monotonic_ns + round((t + 0.010) * 1.0e9),
                    "positionM": [float(value) for value in pose[:3, 3]],
                    "rpyRad": rpy,
                    "gyroscopeRadS": [speed, 0.0, 0.0],
                    "velocityMS": [0.0, 0.0, 0.0],
                    "yawSpeedRadS": speed,
                    "bodyHeightM": 0.32,
                    "gaitType": 0,
                    "progress": 0.0,
                    "errorCode": 0,
                    "mode": 0,
                }
            )
        inverse_bridge = np.linalg.inv(world_bridge)
        for sample in range(301):
            t = sample * 0.10
            body, _ = body_pose(t)
            lidar = inverse_bridge @ body @ mount
            speed = angular_speed(t)
            records.append(
                {
                    "recordType": "lidar_pose",
                    "sourceStampNs": epoch_ns + round(t * 1.0e9),
                    "receiveEpochNs": epoch_ns + round((t + 0.070) * 1.0e9),
                    "receiveMonotonicNs": monotonic_ns + round((t + 0.070) * 1.0e9),
                    "positionM": [float(value) for value in lidar[:3, 3]],
                    "quaternionXyzw": _rotation_quaternion(lidar[:3, :3]),
                    "linearVelocityMS": [0.0, 0.0, 0.0],
                    "angularVelocityRadS": [speed, 0.0, 0.0],
                }
            )
        records.append(
            {
                "recordType": "summary",
                "counts": {"body_pose": 601, "lidar_pose": 301, "rejected": 0},
            }
        )
        path.write_text(
            "".join(json.dumps(record, sort_keys=True) + "\n" for record in records),
            encoding="utf-8",
        )
        return path

    def make_translation_survey(
        self,
        *,
        translations=None,
        robot_id="go2-001",
        sensor_id="mid360-001",
    ):
        values = translations or [
            [0.200, -0.010, 0.320],
            [0.202, -0.009, 0.319],
            [0.199, -0.011, 0.321],
        ]
        survey = {
            "schema": "go2.mount_translation_survey.v1",
            "robotId": robot_id,
            "sensorId": sensor_id,
            "method": "three repeated calliper/tape observations against hip-axis datum",
            "datum": {
                "parentFrame": "base_link",
                "childFrame": "lidar_link",
                "axes": "+X forward, +Y left, +Z up",
                "baseOriginDefinition": "midpoint of four Go2 hip-abduction axes",
                "sensorOriginDefinition": "MID-360 point-cloud optical origin",
                "robotModelSource": {
                    "uri": "https://github.com/unitreerobotics/unitree_ros/go2_description.urdf",
                    "sha256": "a" * 64,
                },
            },
            "observations": [
                {
                    "observationId": "survey-%d" % (index + 1),
                    "translationXyzM": value,
                    "instrumentResolutionM": 0.001,
                    "instrument": "steel rule and square",
                    "measuredAt": "2026-08-03T12:0%d:00Z" % index,
                    "measuredBy": "field-operator-%d" % (index + 1),
                    "evidenceSha256": [str(index + 6) * 64],
                }
                for index, value in enumerate(values)
            ],
        }
        path = self.root / "translation-survey.json"
        path.write_text(json.dumps(survey), encoding="utf-8")
        return path

    def test_three_independent_runs_recover_mount_but_do_not_authorize_production(self):
        paths = [self.make_capture(index) for index in range(1, 4)]
        result = solve_mount_calibration(paths, self.make_translation_survey())
        measured_translation = np.asarray(
            result["transform"]["translation_xyz_m"], dtype=float
        )
        measured_rotation = np.asarray(
            result["transform"]["rotation_xyzw"], dtype=float
        )
        expected_rotation = np.asarray(
            _rotation_quaternion(self.mount[:3, :3]), dtype=float
        )
        self.assertLess(
            float(np.linalg.norm(measured_translation - self.mount[:3, 3])),
            1.0e-4,
        )
        self.assertLess(
            min(
                float(np.linalg.norm(measured_rotation - expected_rotation)),
                float(np.linalg.norm(measured_rotation + expected_rotation)),
            ),
            1.0e-4,
        )
        self.assertEqual(result["state"], "measured")
        self.assertFalse(result["validation"]["productionAuthorized"])
        self.assertIn("ground_plane_residual", result["validation"]["requiredEvidence"])

    def test_solution_output_is_create_only(self):
        paths = [self.make_capture(index) for index in range(1, 4)]
        output = self.root / "solution.json"
        survey = self.make_translation_survey()
        write_solution(paths, output, survey)
        self.assertEqual(output.stat().st_mode & 0o777, 0o444)
        self.assertEqual(
            output.with_name(output.name + ".sha256").stat().st_mode & 0o777,
            0o444,
        )
        with self.assertRaisesRegex(CalibrationSolveError, "already exists"):
            write_solution(paths, output, survey)

    def test_three_distinct_capture_ids_are_required(self):
        first = self.make_capture(1)
        with self.assertRaisesRegex(CalibrationSolveError, "duplicate capture_id"):
            solve_mount_calibration(
                [first, first, first], self.make_translation_survey()
            )

    def test_capture_assessment_explains_next_field_action(self):
        report = assess_capture(self.make_capture(1))
        self.assertEqual(report["state"], "accepted")
        self.assertEqual(
            report["nextAction"]["code"],
            "capture_next_independent_session",
        )
        self.assertGreater(report["motion"]["totalTranslationM"], 1.0)
        self.assertGreater(report["motion"]["totalRotationDeg"], 120.0)
        self.assertTrue(report["posture"]["bodyHeightAvailable"])
        self.assertGreaterEqual(len(report["solver"]["consensusMethods"]), 3)

    def test_capture_with_standup_transition_is_rejected_before_solving(self):
        source = self.make_capture(1)
        records = [json.loads(line) for line in source.read_text().splitlines()]
        changed = 0
        for record in records:
            if record.get("recordType") == "body_pose" and changed < 80:
                record["bodyHeightM"] = 0.05
                changed += 1
        transitioned = self.root / "synthetic-standup.jsonl"
        transitioned.write_text(
            "".join(json.dumps(record, sort_keys=True) + "\n" for record in records),
            encoding="utf-8",
        )
        report = assess_capture(transitioned)
        self.assertEqual(report["state"], "needs_recapture")
        self.assertEqual(
            report["failure"]["code"],
            "start_upright_before_arming",
        )

    def test_capture_must_end_with_a_stationary_standing_window(self):
        source = self.make_capture(1)
        records = [json.loads(line) for line in source.read_text().splitlines()]
        body_records = [
            record for record in records if record.get("recordType") == "body_pose"
        ]
        for record in body_records[-40:]:
            record["velocityMS"] = [0.4, 0.0, 0.0]
        moving_end = self.root / "synthetic-moving-end.jsonl"
        moving_end.write_text(
            "".join(json.dumps(record, sort_keys=True) + "\n" for record in records),
            encoding="utf-8",
        )
        report = assess_capture(moving_end)
        self.assertEqual(report["state"], "needs_recapture")
        self.assertEqual(report["failure"]["code"], "hold_still_at_end")

    def test_campaign_requires_three_independent_accepted_sessions(self):
        first = self.make_capture(1)
        collecting = assess_campaign([first])
        self.assertEqual(collecting["state"], "collecting")
        self.assertEqual(collecting["acceptedCaptureCount"], 1)
        self.assertIn("还需要 2 组", collecting["nextAction"]["message"])

        paths = [first, self.make_capture(2), self.make_capture(3)]
        waiting = assess_campaign(paths)
        self.assertEqual(waiting["state"], "awaiting_translation_survey")
        self.assertEqual(
            waiting["nextAction"]["code"], "complete_translation_survey"
        )

        ready = assess_campaign(paths, self.make_translation_survey())
        self.assertEqual(ready["state"], "ready_to_solve")
        self.assertEqual(ready["solutionPreview"]["state"], "measured")

    def test_translation_survey_identity_and_repeatability_are_hard_gates(self):
        paths = [self.make_capture(index) for index in range(1, 4)]
        wrong_robot = self.make_translation_survey(robot_id="go2-other")
        with self.assertRaisesRegex(CalibrationSolveError, "another robot"):
            solve_mount_calibration(paths, wrong_robot)

        noisy = self.make_translation_survey(
            translations=[
                [0.20, -0.01, 0.32],
                [0.25, -0.01, 0.32],
                [0.18, -0.01, 0.32],
            ]
        )
        with self.assertRaisesRegex(CalibrationSolveError, "repeatability"):
            solve_mount_calibration(paths, noisy)

    def test_physical_survey_owns_translation_even_if_trajectory_candidate_differs(self):
        paths = [self.make_capture(index) for index in range(1, 4)]
        surveyed = [[0.18, 0.02, 0.41]] * 3
        result = solve_mount_calibration(
            paths,
            self.make_translation_survey(translations=surveyed),
        )
        self.assertEqual(
            result["transform"]["translation_xyz_m"],
            [0.18, 0.02, 0.41],
        )
        self.assertFalse(
            result["trajectoryTranslationCrossCheck"]["productionGate"]
        )

    def test_short_capture_returns_guidance_instead_of_stack_trace(self):
        source = self.make_capture(1)
        records = [json.loads(line) for line in source.read_text().splitlines()]
        short_records = [records[0]]
        short_records.extend(item for item in records if item.get("recordType") == "body_pose")
        short_records = short_records[:31]
        short_records.extend(
            item
            for item in records
            if item.get("recordType") == "lidar_pose"
        )
        short_records = short_records[:61]
        short_records.append(records[-1])
        short = self.root / "short.jsonl"
        short.write_text(
            "".join(json.dumps(item) + "\n" for item in short_records),
            encoding="utf-8",
        )
        report = assess_capture(short)
        self.assertEqual(report["state"], "needs_recapture")
        self.assertIn(
            report["failure"]["code"],
            {"capture_too_short", "engineering_review"},
        )

    def independent_evidence(self, solution_path):
        sources = ["6" * 64, "7" * 64, "8" * 64]
        ground = []
        fixed = []
        for index, source in enumerate(sources):
            angle = math.radians(0.10 + 0.03 * index)
            ground.append(
                {
                    "sourceCaptureSha256": source,
                    "normalBaseXyz": [math.sin(angle), 0.0, math.cos(angle)],
                    "inlierPointCount": 12000,
                    "inlierFraction": 0.72,
                    "planeRmsM": 0.008,
                }
            )
            yaw = math.radians(0.05 * index)
            rotation = [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]
            for structure_id, center in (
                ("wall-corner-a", [4.0, 1.0, 0.5]),
                ("curb-corner-b", [1.0, -3.0, 0.2]),
            ):
                fixed.append(
                    {
                        "structureId": structure_id,
                        "sourceCaptureSha256": source,
                        "translationXyzM": [
                            center[0] + 0.002 * index,
                            center[1] - 0.001 * index,
                            center[2],
                        ],
                        "rotationXyzw": rotation,
                        "supportPointCount": 3000,
                        "fitRmsM": 0.009,
                    }
                )
        return {
            "schema": "go2.mount_calibration_independent_observations.v1",
            "solutionSha256": hashlib.sha256(solution_path.read_bytes()).hexdigest(),
            "robotId": "go2-001",
            "sensorId": "mid360-001",
            "extractor": {
                "name": "go2_mount_validation_extractor",
                "version": "1",
                "pointCloudSource": "independent registered validation clouds",
                "poseSource": "independent body-state validation trajectory",
            },
            "sourceCaptureSha256": sources,
            "groundObservations": ground,
            "fixedStructureObservations": fixed,
        }

    def test_independent_evidence_promotes_runtime_compatible_v2(self):
        paths = [self.make_capture(index) for index in range(1, 4)]
        solution_path = self.root / "measured.json"
        write_solution(paths, solution_path, self.make_translation_survey())
        evidence_path = self.root / "independent.json"
        evidence_path.write_text(
            json.dumps(self.independent_evidence(solution_path)),
            encoding="utf-8",
        )
        result = evaluate_independent_evidence(solution_path, evidence_path)
        self.assertTrue(result["passed"])
        self.assertLess(result["ground"]["residualP95Deg"], 0.5)
        self.assertLess(result["fixedStructures"]["translationP95M"], 0.03)

        output = self.root / "mount-v2.json"
        write_validated_calibration(
            solution_path=solution_path,
            evidence_path=evidence_path,
            coordinate_contract_path=(
                ROOT / "src" / "go2_site_ops" / "config" / "coordinate_contract.json"
            ),
            calibration_id="go2-001-mid360-001-20260802",
            validated_by="现场交付员",
            output_path=output,
        )
        restored = MountCalibration.load(output, require_validated=True)
        self.assertEqual(restored.state, "validated")
        self.assertEqual(output.stat().st_mode & 0o777, 0o444)
        self.assertEqual(restored.raw["approvals"]["validated_by"], "现场交付员")

    def test_fit_capture_cannot_be_reused_as_independent_validation(self):
        paths = [self.make_capture(index) for index in range(1, 4)]
        solution_path = self.root / "measured.json"
        solution = write_solution(
            paths, solution_path, self.make_translation_survey()
        )
        evidence = self.independent_evidence(solution_path)
        reused = solution["runs"][0]["captureSha256"]
        old = evidence["sourceCaptureSha256"][0]
        evidence["sourceCaptureSha256"][0] = reused
        for key in ("groundObservations", "fixedStructureObservations"):
            for observation in evidence[key]:
                if observation["sourceCaptureSha256"] == old:
                    observation["sourceCaptureSha256"] = reused
        evidence_path = self.root / "reused.json"
        evidence_path.write_text(json.dumps(evidence), encoding="utf-8")
        with self.assertRaisesRegex(
            MountCalibrationValidationError,
            "cannot be reused",
        ):
            evaluate_independent_evidence(solution_path, evidence_path)


class MountCalibrationStaticContractTest(unittest.TestCase):
    def test_dependencies_and_cli_are_locked(self):
        requirements = (
            ROOT / "services" / "go2_mapping_pipeline" / "requirements-analysis.txt"
        ).read_text()
        cli = (
            ROOT
            / "services"
            / "go2_mapping_pipeline"
            / "go2_mapping_pipeline"
            / "cli.py"
        ).read_text()
        self.assertIn("numpy==2.2.6", requirements)
        self.assertIn("opencv-python-headless==4.13.0.92", requirements)
        self.assertIn('"solve-mount-calibration"', cli)
        self.assertIn('action="append"', cli)
        self.assertIn('"inspect-mount-calibration-capture"', cli)
        self.assertIn('"inspect-mount-calibration-campaign"', cli)
        self.assertIn('"promote-mount-calibration"', cli)
        self.assertIn('"extract-mount-calibration-evidence"', cli)
        requirements = (
            ROOT / "services" / "go2_mapping_pipeline" / "requirements-analysis.txt"
        ).read_text()
        self.assertIn("open3d==0.19.0", requirements)


if __name__ == "__main__":
    unittest.main()
