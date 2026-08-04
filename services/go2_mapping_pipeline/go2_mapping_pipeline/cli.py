#!/usr/bin/env python3
"""Engineering CLI for reproducible Go2 GLIM mapping jobs."""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path
from typing import Any, Dict, Optional, Sequence

from .core import (
    GlimConfigBuilder,
    MappingPipeline,
    PipelineError,
    SensorInternalCalibration,
)
from .map_quality import MapQualityError, MapQualityPolicy, build_map_quality_bundle
from .release import ReleaseError, ReleasePipeline
from .datasets import DatasetCatalogError, catalog_datasets, write_dataset_catalog
from .worker import ReleaseWorker
from .deployment import RobotRolloutWorker
from .acquisition import AcquisitionError, MappingAcquisitionWorker
from .mapping_mode import SshRobotMappingModeController
from .legacy_livox import LegacyLivoxConversionError, convert_legacy_livox_bag
from .mount_calibration_solver import (
    CalibrationSolveError,
    assess_campaign,
    assess_capture,
    write_solution,
)
from .mount_calibration_validation import (
    MountCalibrationValidationError,
    evaluate_independent_evidence,
    write_validated_calibration,
)
from .mount_validation_extractor import write_validation_observations
from .mount_calibration_campaign import (
    MountCalibrationCampaignError,
    MountCalibrationCampaignStore,
    MountCalibrationWorker,
)
from .mount_calibration_ssh import (
    MountCalibrationSshError,
    SshMountCalibrationController,
)


GLIM_COMMIT = "aafbbff547bef21e48234ed3f810729552c2aa80"
GLIM_ROS2_COMMIT = "4dccdaa4a1b27a3ab324981336a8fdb4ea67f1b4"
PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PACKAGE_ROOT.parents[1]
DEFAULT_CALIBRATION = PACKAGE_ROOT / "config" / "mid360_internal_calibration.json"
DEFAULT_CUSTOM_POINT_MSG = REPO_ROOT / "src" / "livox_ros_driver2" / "msg" / "CustomPoint.msg"
DEFAULT_CUSTOM_MSG = REPO_ROOT / "src" / "livox_ros_driver2" / "msg" / "CustomMsg.msg"


def _print(value: Dict[str, Any]) -> None:
    print(json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2))


def _add_map_quality_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--map-min-vertices", type=int, default=10_000)
    parser.add_argument("--map-density-grid-m", type=float, default=0.25)
    parser.add_argument("--map-min-occupied-cells", type=int, default=100)
    parser.add_argument("--map-min-median-cell-points", type=float, default=2.0)
    parser.add_argument("--map-max-ground-tilt-deg", type=float, default=10.0)
    parser.add_argument("--map-quality-image-size", type=int, default=800)


def _map_quality_policy(args: argparse.Namespace) -> MapQualityPolicy:
    return MapQualityPolicy(
        minimum_vertex_count=args.map_min_vertices,
        density_grid_resolution_m=args.map_density_grid_m,
        minimum_occupied_cells=args.map_min_occupied_cells,
        minimum_median_points_per_cell=args.map_min_median_cell_points,
        maximum_ground_tilt_deg=args.map_max_ground_tilt_deg,
        image_size_px=args.map_quality_image_size,
    )


def _add_pipeline_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--root", type=Path, required=True, help="mutable mapping job root")
    parser.add_argument(
        "--glim-config",
        type=Path,
        required=True,
        help="base GLIM config directory from the pinned installation",
    )
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument(
        "--points-topic",
        default="/mapping/livox/lidar",
        help=(
            "standard PointCloud2 input topic; override only when importing "
            "a known historical dataset"
        ),
    )
    parser.add_argument(
        "--imu-topic",
        default="/mapping/livox/imu",
        help=(
            "standard Imu input topic; override only when importing a known "
            "historical dataset"
        ),
    )
    parser.add_argument("--ros2", default="ros2")
    parser.add_argument("--xvfb-run", default="xvfb-run")
    parser.add_argument("--potree-converter", default="PotreeConverter")
    parser.add_argument("--pdal", default="pdal")
    parser.add_argument("--gdal-translate", default="gdal_translate")
    parser.add_argument(
        "--stability-extractor",
        default="go2_stability_observation_extractor",
    )
    parser.add_argument("--overview-resolution-m", type=float, default=0.10)
    _add_map_quality_arguments(parser)
    parser.add_argument("--glim-commit", default=GLIM_COMMIT)
    parser.add_argument("--glim-ros2-commit", default=GLIM_ROS2_COMMIT)


def _pipeline(args: argparse.Namespace) -> MappingPipeline:
    builder = GlimConfigBuilder(
        args.glim_config,
        glim_commit=args.glim_commit,
        glim_ros2_commit=args.glim_ros2_commit,
    )
    return MappingPipeline(
        args.root,
        builder,
        ros2_executable=args.ros2,
        xvfb_run_executable=args.xvfb_run,
        potree_converter_executable=args.potree_converter,
        pdal_executable=args.pdal,
        gdal_translate_executable=args.gdal_translate,
        stability_extractor_executable=args.stability_extractor,
        overview_resolution_m=args.overview_resolution_m,
        map_quality_policy=_map_quality_policy(args),
        points_topic=args.points_topic,
        imu_topic=args.imu_topic,
    )


def _release_pipeline(args: argparse.Namespace) -> ReleasePipeline:
    from go2_site_ops.map_store import MapVersionStore

    return ReleasePipeline(args.root, MapVersionStore(args.map_root))


def _read_object(path: Path) -> Dict[str, Any]:
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ReleaseError("invalid JSON input %s: %s" % (path, exc))
    if not isinstance(value, dict):
        raise ReleaseError("JSON input must be an object: %s" % path)
    return value


def _add_release_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--root", type=Path, required=True, help="release job root")
    parser.add_argument("--map-root", type=Path, required=True, help="immutable map store")
    parser.add_argument("--job-id", required=True)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)

    validate = subparsers.add_parser(
        "validate-calibration",
        help="validate and hash a MID360 internal calibration record",
    )
    validate.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)

    solve_mount = subparsers.add_parser(
        "solve-mount-calibration",
        help="solve measured T_base_lidar from at least three passive captures",
    )
    solve_mount.add_argument(
        "--capture",
        type=Path,
        action="append",
        required=True,
        help="closed mount-calibration JSONL; repeat for independent runs",
    )
    solve_mount.add_argument(
        "--translation-survey",
        type=Path,
        required=True,
        help=(
            "sealed repeated physical survey of lidar_link origin against the "
            "Go2 base_link hip-axis datum"
        ),
    )
    solve_mount.add_argument("--output", type=Path, required=True)

    inspect_mount_capture = subparsers.add_parser(
        "inspect-mount-calibration-capture",
        help="turn one passive capture into operator-facing quality guidance",
    )
    inspect_mount_capture.add_argument("--capture", type=Path, required=True)

    inspect_mount_campaign = subparsers.add_parser(
        "inspect-mount-calibration-campaign",
        help="check independent capture count, quality, identity, and repeatability",
    )
    inspect_mount_campaign.add_argument(
        "--capture",
        type=Path,
        action="append",
        required=True,
        help="closed mount-calibration JSONL; repeat for every attempted run",
    )
    inspect_mount_campaign.add_argument(
        "--translation-survey",
        type=Path,
        help="optional survey; without it the campaign stops at rotation-ready",
    )

    validate_mount_evidence = subparsers.add_parser(
        "validate-mount-calibration-evidence",
        help="compute independent ground and fixed-structure metrics",
    )
    validate_mount_evidence.add_argument("--solution", type=Path, required=True)
    validate_mount_evidence.add_argument("--evidence", type=Path, required=True)

    promote_mount = subparsers.add_parser(
        "promote-mount-calibration",
        help="seal a production v2 mount calibration after independent validation",
    )
    promote_mount.add_argument("--solution", type=Path, required=True)
    promote_mount.add_argument("--evidence", type=Path, required=True)
    promote_mount.add_argument(
        "--coordinate-contract",
        type=Path,
        default=(
            REPO_ROOT
            / "src"
            / "go2_site_ops"
            / "config"
            / "coordinate_contract.json"
        ),
    )
    promote_mount.add_argument("--calibration-id", required=True)
    promote_mount.add_argument("--validated-by", required=True)
    promote_mount.add_argument("--output", type=Path, required=True)

    extract_mount_evidence = subparsers.add_parser(
        "extract-mount-calibration-evidence",
        help="fit ground and fixed structures from sealed independent clouds",
    )
    extract_mount_evidence.add_argument("--plan", type=Path, required=True)
    extract_mount_evidence.add_argument("--output", type=Path, required=True)

    catalog = subparsers.add_parser(
        "catalog-datasets",
        help="classify rosbag datasets by the evidence they can actually provide",
    )
    catalog.add_argument("--dataset-root", type=Path, required=True)
    catalog.add_argument("--output", type=Path, required=True)
    catalog.add_argument("--strict", action="store_true")

    convert_legacy = subparsers.add_parser(
        "convert-legacy-livox",
        help="convert a historical Livox CustomMsg bag for GLIM research",
    )
    convert_legacy.add_argument("--source", type=Path, required=True)
    convert_legacy.add_argument("--output", type=Path, required=True)
    convert_legacy.add_argument(
        "--custom-point-msg",
        type=Path,
        default=DEFAULT_CUSTOM_POINT_MSG,
    )
    convert_legacy.add_argument(
        "--custom-msg",
        type=Path,
        default=DEFAULT_CUSTOM_MSG,
    )

    inspect_map = subparsers.add_parser(
        "inspect-map-quality",
        help="build a fixed-view geometry QA bundle from an existing map PLY",
    )
    inspect_map.add_argument("--source-ply", type=Path, required=True)
    inspect_map.add_argument("--trajectory", type=Path)
    inspect_map.add_argument("--output", type=Path, required=True)
    _add_map_quality_arguments(inspect_map)

    prepare = subparsers.add_parser("prepare-session")
    _add_pipeline_arguments(prepare)
    prepare.add_argument("--session-id", required=True)
    prepare.add_argument("--site-id", required=True)
    prepare.add_argument("--operator", required=True)
    prepare.add_argument("--bag", type=Path, required=True)
    prepare.add_argument(
        "--compute-profile",
        choices=("cpu", "gpu"),
        default=os.environ.get("GO2_GLIM_PROFILE", "cpu"),
    )

    run = subparsers.add_parser("run-session")
    _add_pipeline_arguments(run)
    run.add_argument("--session-id", required=True)

    create = subparsers.add_parser("create-build")
    _add_pipeline_arguments(create)
    create.add_argument("--build-id", required=True)
    create.add_argument("--site-id", required=True)
    create.add_argument("--session-id", action="append", required=True)

    accept = subparsers.add_parser("accept-merged-dump")
    _add_pipeline_arguments(accept)
    accept.add_argument("--build-id", required=True)
    accept.add_argument("--merged-dump", type=Path, required=True)
    accept.add_argument("--approved-by", required=True)
    accept.add_argument("--note", required=True)

    produce = subparsers.add_parser("produce-review-artifacts")
    _add_pipeline_arguments(produce)
    produce.add_argument("--build-id", required=True)

    extract_stability = subparsers.add_parser("extract-stability-observations")
    _add_pipeline_arguments(extract_stability)
    extract_stability.add_argument("--build-id", required=True)

    review_tasks = subparsers.add_parser("generate-review-tasks")
    _add_pipeline_arguments(review_tasks)
    review_tasks.add_argument("--build-id", required=True)
    review_tasks.add_argument("--observations", type=Path, required=True)

    publish = subparsers.add_parser("publish-review-version")
    _add_pipeline_arguments(publish)
    publish.add_argument("--build-id", required=True)
    publish.add_argument("--map-root", type=Path, required=True)
    publish.add_argument("--created-by", required=True)
    publish.add_argument("--coordinate-contract-hash", required=True)
    publish.add_argument("--calibration-bundle-hash", required=True)
    publish.add_argument("--version-id")

    prepare_release = subparsers.add_parser("prepare-release")
    _add_release_arguments(prepare_release)
    prepare_release.add_argument("--review-version", required=True)
    prepare_release.add_argument("--review-audit", type=Path, required=True)
    prepare_release.add_argument("--route", type=Path, required=True)
    prepare_release.add_argument("--calibration-bundle", type=Path, required=True)
    prepare_release.add_argument("--created-by", required=True)
    prepare_release.add_argument("--initialization-radius-m", type=float, default=2.0)

    build_localization = subparsers.add_parser("build-localization-map")
    _add_release_arguments(build_localization)

    accept_validation = subparsers.add_parser("accept-validation")
    _add_release_arguments(accept_validation)
    accept_validation.add_argument("--replay-dataset", type=Path, required=True)
    accept_validation.add_argument("--review-complete", type=Path, required=True)
    accept_validation.add_argument("--localization-validated", type=Path, required=True)
    accept_validation.add_argument("--route-validated", type=Path, required=True)
    accept_validation.add_argument("--safety-gate-passed", type=Path, required=True)

    run_validation = subparsers.add_parser("run-validation")
    _add_release_arguments(run_validation)
    run_validation.add_argument("--run-id", required=True)
    run_validation.add_argument("--replay-dataset", type=Path, required=True)
    run_validation.add_argument("--localization-trace", type=Path, required=True)
    run_validation.add_argument("--route-trace", type=Path, required=True)
    run_validation.add_argument("--safety-trace", type=Path, required=True)

    publish_release = subparsers.add_parser("publish-release")
    _add_release_arguments(publish_release)
    publish_release.add_argument("--version-id")

    activate_release = subparsers.add_parser("activate-release")
    _add_release_arguments(activate_release)
    activate_release.add_argument("--approved-by", required=True)
    activate_release.add_argument("--robot-receipt", type=Path, required=True)

    release_status = subparsers.add_parser("release-status")
    _add_release_arguments(release_status)

    submit_validation_run = subparsers.add_parser("submit-validation-run")
    _add_release_arguments(submit_validation_run)
    submit_validation_run.add_argument("--validation-input-root", type=Path, required=True)
    submit_validation_run.add_argument("--run-id", required=True)
    submit_validation_run.add_argument("--replay-dataset", type=Path, required=True)
    submit_validation_run.add_argument("--localization-trace", type=Path, required=True)
    submit_validation_run.add_argument("--route-trace", type=Path, required=True)
    submit_validation_run.add_argument("--safety-trace", type=Path, required=True)
    submit_validation_run.add_argument("--submitted-by", required=True)

    release_worker = subparsers.add_parser("run-release-worker")
    release_worker.add_argument("--root", type=Path, required=True, help="release job root")
    release_worker.add_argument("--map-root", type=Path, required=True, help="immutable map store")
    release_worker.add_argument("--validation-input-root", type=Path, required=True)
    release_worker.add_argument("--once", action="store_true")
    release_worker.add_argument("--poll-interval-s", type=float, default=2.0)

    rollout_worker = subparsers.add_parser("run-rollout-worker")
    rollout_worker.add_argument("--root", type=Path, required=True)
    rollout_worker.add_argument("--map-root", type=Path, required=True)
    rollout_worker.add_argument("--rollout-tool", type=Path, required=True)
    rollout_worker.add_argument("--robot-host", required=True)
    rollout_worker.add_argument("--robot-user", default="unitree")
    rollout_worker.add_argument("--ssh-port", type=int, default=22)
    rollout_worker.add_argument("--robot-map-root", default="/data/go2/maps")
    rollout_worker.add_argument(
        "--robot-workspace", default="/home/unitree/go2_fastlio_ws"
    )
    rollout_worker.add_argument("--once", action="store_true")
    rollout_worker.add_argument("--poll-interval-s", type=float, default=2.0)

    mount_worker = subparsers.add_parser(
        "run-mount-calibration-worker",
        help="consume Site Console requests through the passive robot helper",
    )
    mount_worker.add_argument("--campaign-root", type=Path, required=True)
    mount_worker.add_argument("--robot-id", required=True)
    mount_worker.add_argument("--sensor-id", required=True)
    mount_worker.add_argument("--robot-host", required=True)
    mount_worker.add_argument("--robot-user", default="unitree")
    mount_worker.add_argument("--robot-ssh-port", type=int, default=22)
    mount_worker.add_argument(
        "--robot-command",
        default="/usr/local/sbin/go2-mount-calibration-capture",
    )
    mount_worker.add_argument(
        "--remote-root",
        default="/var/lib/go2/mount-calibration",
    )
    mount_worker.add_argument("--translation-survey", type=Path)
    mount_worker.add_argument("--once", action="store_true")
    mount_worker.add_argument("--poll-interval-s", type=float, default=1.0)

    acquisition_worker = subparsers.add_parser(
        "run-acquisition-worker",
        help="record a delivery session and advance it through GLIM review geometry",
    )
    _add_pipeline_arguments(acquisition_worker)
    acquisition_worker.add_argument("--state-path", type=Path, required=True)
    acquisition_worker.add_argument("--intake-root", type=Path, required=True)
    acquisition_worker.add_argument("--capture-root", type=Path, required=True)
    acquisition_worker.add_argument("--recorder-script", type=Path, required=True)
    acquisition_worker.add_argument("--map-root", type=Path, required=True)
    acquisition_worker.add_argument(
        "--coordinate-contract",
        type=Path,
        required=True,
    )
    acquisition_worker.add_argument(
        "--mount-calibration",
        type=Path,
        default=(
            Path(os.environ["GO2_MOUNT_CALIBRATION"])
            if os.environ.get("GO2_MOUNT_CALIBRATION")
            else None
        ),
        help="required validated T_base_lidar bound into every formal capture",
    )
    acquisition_worker.add_argument(
        "--robot-id", default=os.environ.get("GO2_ROBOT_ID", "")
    )
    acquisition_worker.add_argument(
        "--sensor-id", default=os.environ.get("GO2_LIDAR_SENSOR_ID", "")
    )
    acquisition_worker.add_argument("--robot-host", required=True)
    acquisition_worker.add_argument("--robot-user", default="unitree")
    acquisition_worker.add_argument("--robot-ssh-port", type=int, default=22)
    acquisition_worker.add_argument(
        "--robot-mapping-mode-command",
        default="/home/unitree/go2_fastlio_ws/scripts/control_mapping_mode.sh",
    )
    acquisition_worker.add_argument(
        "--robot-recorder-command",
        default="/home/unitree/go2_fastlio_ws/scripts/control_mapping_recording.sh",
    )
    acquisition_worker.add_argument(
        "--robot-capture-root",
        default="/data/go2/mapping-captures",
    )
    acquisition_worker.add_argument(
        "--mapping-source-ready-timeout-s", type=float, default=90.0
    )
    acquisition_worker.add_argument("--preflight-lease-s", type=float, default=900.0)
    acquisition_worker.add_argument("--once", action="store_true")
    acquisition_worker.add_argument("--poll-interval-s", type=float, default=2.0)
    acquisition_worker.add_argument("--finalize-timeout-s", type=float, default=45.0)
    acquisition_worker.add_argument("--maximum-glim-attempts", type=int, default=2)
    acquisition_worker.add_argument(
        "--compute-profile",
        choices=("cpu", "gpu"),
        default=os.environ.get("GO2_GLIM_PROFILE", "cpu"),
        help="must match the commit-locked GLIM installation profile",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "validate-calibration":
            calibration = SensorInternalCalibration.from_file(args.calibration)
            result = calibration.to_dict()
            result["sha256"] = calibration.sha256
            _print(result)
            return 0

        if args.command == "solve-mount-calibration":
            result = write_solution(
                args.capture,
                args.output,
                args.translation_survey,
            )
            _print(result)
            return 0

        if args.command == "inspect-mount-calibration-capture":
            _print(assess_capture(args.capture))
            return 0

        if args.command == "inspect-mount-calibration-campaign":
            _print(assess_campaign(args.capture, args.translation_survey))
            return 0

        if args.command == "validate-mount-calibration-evidence":
            _print(evaluate_independent_evidence(args.solution, args.evidence))
            return 0

        if args.command == "promote-mount-calibration":
            _print(
                write_validated_calibration(
                    solution_path=args.solution,
                    evidence_path=args.evidence,
                    coordinate_contract_path=args.coordinate_contract,
                    calibration_id=args.calibration_id,
                    validated_by=args.validated_by,
                    output_path=args.output,
                )
            )
            return 0

        if args.command == "extract-mount-calibration-evidence":
            _print(write_validation_observations(args.plan, args.output))
            return 0

        if args.command == "catalog-datasets":
            result = catalog_datasets(args.dataset_root, strict=args.strict)
            write_dataset_catalog(result, args.output)
            _print(result)
            return 0

        if args.command == "convert-legacy-livox":
            result = convert_legacy_livox_bag(
                args.source,
                args.output,
                custom_point_msg=args.custom_point_msg,
                custom_msg=args.custom_msg,
            )
            _print(result)
            return 0

        if args.command == "inspect-map-quality":
            result = build_map_quality_bundle(
                args.source_ply,
                args.output,
                policy=_map_quality_policy(args),
                trajectory_path=args.trajectory,
            )
            _print(result)
            return 0

        if args.command == "submit-validation-run":
            worker = ReleaseWorker(
                _release_pipeline(args),
                validation_input_root=args.validation_input_root,
            )
            result = worker.submit_validation(
                args.job_id,
                run_id=args.run_id,
                replay_dataset=args.replay_dataset,
                localization_trace=args.localization_trace,
                route_trace=args.route_trace,
                safety_trace=args.safety_trace,
                submitted_by=args.submitted_by,
            )
            _print(result)
            return 0

        if args.command == "run-release-worker":
            if args.poll_interval_s < 0.25 or args.poll_interval_s > 60.0:
                raise ReleaseError("poll interval must be between 0.25s and 60s")
            worker = ReleaseWorker(
                _release_pipeline(args),
                validation_input_root=args.validation_input_root,
            )
            if args.once:
                _print(worker.run_once())
                return 0
            try:
                while True:
                    _print(worker.run_once())
                    time.sleep(args.poll_interval_s)
            except KeyboardInterrupt:
                return 0

        if args.command == "run-rollout-worker":
            if args.poll_interval_s < 0.25 or args.poll_interval_s > 60.0:
                raise ReleaseError("poll interval must be between 0.25s and 60s")
            worker = RobotRolloutWorker(
                _release_pipeline(args),
                rollout_tool=args.rollout_tool,
                robot_host=args.robot_host,
                robot_user=args.robot_user,
                ssh_port=args.ssh_port,
                robot_map_root=args.robot_map_root,
                robot_workspace=args.robot_workspace,
            )
            if args.once:
                _print(worker.run_once())
                return 0
            try:
                while True:
                    _print(worker.run_once())
                    time.sleep(args.poll_interval_s)
            except KeyboardInterrupt:
                return 0

        if args.command == "run-mount-calibration-worker":
            if args.poll_interval_s < 0.25 or args.poll_interval_s > 10.0:
                raise MountCalibrationCampaignError(
                    "poll interval must be between 0.25s and 10s"
                )
            store = MountCalibrationCampaignStore(
                args.campaign_root,
                robot_id=args.robot_id,
                sensor_id=args.sensor_id,
            )
            controller = SshMountCalibrationController(
                robot_host=args.robot_host,
                robot_user=args.robot_user,
                ssh_port=args.robot_ssh_port,
                robot_command=args.robot_command,
                remote_root=args.remote_root,
            )
            worker = MountCalibrationWorker(
                store,
                controller,
                translation_survey_path=args.translation_survey,
            )
            if args.once:
                _print(worker.step())
                return 0
            try:
                while True:
                    try:
                        worker.step()
                    except (
                        CalibrationSolveError,
                        MountCalibrationCampaignError,
                        MountCalibrationSshError,
                    ) as exc:
                        # One rejected field attempt is durable campaign state,
                        # not a reason to kill the service and strand a later
                        # operator request.  systemd remains responsible only
                        # for process-level failures.
                        print(
                            json.dumps(
                                {
                                    "schema": "go2.mount_calibration_worker_event.v1",
                                    "state": "request_failed",
                                    "message": str(exc),
                                    "occurredAt": time.time(),
                                },
                                ensure_ascii=False,
                                sort_keys=True,
                            ),
                            flush=True,
                        )
                    time.sleep(args.poll_interval_s)
            except KeyboardInterrupt:
                controller.cancel(run_id=None)
                return 0

        if args.command == "run-acquisition-worker":
            if args.poll_interval_s < 0.25 or args.poll_interval_s > 60.0:
                raise AcquisitionError("poll interval must be between 0.25s and 60s")
            from go2_site_ops.coordinate_contract import CoordinateContract
            from go2_site_ops.calibration import MountCalibration
            from go2_site_ops.map_store import MapVersionStore
            from .remote_recorder import SshRobotRecorderBackend

            try:
                coordinate_contract = CoordinateContract.load(args.coordinate_contract)
            except ValueError as exc:
                raise AcquisitionError(
                    "invalid coordinate contract: %s" % exc
                ) from exc
            if args.mount_calibration is None:
                raise AcquisitionError(
                    "formal acquisition requires --mount-calibration"
                )
            if not str(args.robot_id).strip() or not str(args.sensor_id).strip():
                raise AcquisitionError(
                    "robot-id and sensor-id are required with mount-calibration"
                )
            try:
                mount_calibration = MountCalibration.load(
                    args.mount_calibration, require_validated=True
                )
                mount_calibration.assert_compatible(
                    coordinate_contract,
                    robot_id=str(args.robot_id).strip(),
                    sensor_id=str(args.sensor_id).strip(),
                    require_validated=True,
                )
            except ValueError as exc:
                raise AcquisitionError(
                    "invalid mount calibration: %s" % exc
                ) from exc
            worker = MappingAcquisitionWorker(
                state_path=args.state_path,
                intake_root=args.intake_root,
                capture_root=args.capture_root,
                recorder_script=args.recorder_script,
                pipeline=_pipeline(args),
                calibration=SensorInternalCalibration.from_file(args.calibration),
                mapping_mode_controller=SshRobotMappingModeController(
                    robot_host=args.robot_host,
                    robot_user=args.robot_user,
                    ssh_port=args.robot_ssh_port,
                    robot_command=args.robot_mapping_mode_command,
                    ros2_executable=args.ros2,
                    ready_timeout_s=args.mapping_source_ready_timeout_s,
                ),
                recorder_backend=SshRobotRecorderBackend(
                    robot_host=args.robot_host,
                    robot_user=args.robot_user,
                    ssh_port=args.robot_ssh_port,
                    robot_command=args.robot_recorder_command,
                    remote_capture_root=args.robot_capture_root,
                ),
                map_store=MapVersionStore(args.map_root),
                coordinate_contract_hash=coordinate_contract.digest,
                mount_calibration=mount_calibration,
                finalize_timeout_s=args.finalize_timeout_s,
                maximum_glim_attempts=args.maximum_glim_attempts,
                preflight_lease_s=args.preflight_lease_s,
                glim_compute_profile=args.compute_profile,
            )
            if args.once:
                _print(worker.run_once())
                return 0
            try:
                while True:
                    _print(worker.run_once())
                    time.sleep(args.poll_interval_s)
            except KeyboardInterrupt:
                return 0

        if args.command in {
            "prepare-release",
            "build-localization-map",
            "accept-validation",
            "run-validation",
            "publish-release",
            "activate-release",
            "release-status",
        }:
            release = _release_pipeline(args)
            if args.command == "prepare-release":
                result = release.prepare(
                    job_id=args.job_id,
                    review_version_id=args.review_version,
                    review_audit=_read_object(args.review_audit),
                    route=_read_object(args.route),
                    calibration_bundle=_read_object(args.calibration_bundle),
                    created_by=args.created_by,
                    initialization_radius_m=args.initialization_radius_m,
                )
            elif args.command == "build-localization-map":
                result = release.build_localization_map(args.job_id)
            elif args.command == "accept-validation":
                result = release.accept_validation_bundle(
                    args.job_id,
                    replay_dataset=args.replay_dataset,
                    gate_evidence={
                        "reviewComplete": args.review_complete,
                        "localizationValidated": args.localization_validated,
                        "routeValidated": args.route_validated,
                        "safetyGatePassed": args.safety_gate_passed,
                    },
                )
            elif args.command == "run-validation":
                result = release.run_validation(
                    args.job_id,
                    run_id=args.run_id,
                    replay_dataset=args.replay_dataset,
                    localization_trace=args.localization_trace,
                    route_trace=args.route_trace,
                    safety_trace=args.safety_trace,
                )
            elif args.command == "publish-release":
                result = release.publish(args.job_id, version_id=args.version_id)
            elif args.command == "activate-release":
                result = release.activate(
                    args.job_id,
                    approved_by=args.approved_by,
                    robot_receipt=_read_object(args.robot_receipt),
                )
            else:
                result = release.status(args.job_id)
            _print(result)
            return 0

        pipeline = _pipeline(args)
        if args.command == "prepare-session":
            calibration = SensorInternalCalibration.from_file(args.calibration)
            result = pipeline.prepare_session(
                session_id=args.session_id,
                site_id=args.site_id,
                operator=args.operator,
                bag_path=args.bag,
                calibration=calibration,
                compute_profile=args.compute_profile,
            )
        elif args.command == "run-session":
            result = pipeline.run_session(args.session_id)
        elif args.command == "create-build":
            result = pipeline.create_build(
                build_id=args.build_id,
                site_id=args.site_id,
                session_ids=args.session_id,
            )
        elif args.command == "accept-merged-dump":
            result = pipeline.accept_merged_dump(
                build_id=args.build_id,
                merged_dump=args.merged_dump,
                approved_by=args.approved_by,
                note=args.note,
            )
        elif args.command == "produce-review-artifacts":
            result = pipeline.produce_review_artifacts(args.build_id)
        elif args.command == "extract-stability-observations":
            result = pipeline.extract_stability_observations(args.build_id)
        elif args.command == "generate-review-tasks":
            result = pipeline.generate_review_tasks(
                args.build_id,
                observations_path=args.observations,
            )
        elif args.command == "publish-review-version":
            from go2_site_ops.map_store import MapVersionStore

            result = pipeline.publish_review_version(
                build_id=args.build_id,
                map_store=MapVersionStore(args.map_root),
                created_by=args.created_by,
                coordinate_contract_hash=args.coordinate_contract_hash,
                calibration_bundle_hash=args.calibration_bundle_hash,
                version_id=args.version_id,
            )
        else:
            parser.error("unsupported command")
            return 2
    except (
        PipelineError,
        ReleaseError,
        DatasetCatalogError,
        AcquisitionError,
        LegacyLivoxConversionError,
        CalibrationSolveError,
        MountCalibrationValidationError,
        MountCalibrationCampaignError,
        MountCalibrationSshError,
        MapQualityError,
    ) as exc:
        parser.exit(2, "mapping pipeline rejected the request: %s\n" % exc)
    _print(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
