"""Strict, ROS-free validation-suite plan and rosbag preflight."""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
import tempfile
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, Mapping, Optional

from .scenario_core import FULL_STACK_SAFETY, GATE_FIXTURE_SAFETY
from .trace_core import EXTERNAL_REFERENCE_KINDS, REQUIRED_SAFETY_SCENARIOS


PLAN_SCHEMA = "go2.validation_suite_plan.v3"
TRACE_MANIFEST_SCHEMA = "go2.validation_trace_manifest.v2"
TRACE_FILES = (
    "localization_trace.json",
    "route_trace.json",
    "safety_trace.json",
)
HASH = re.compile(r"^[0-9a-f]{64}$")
IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,127}$")
POSE_TYPE = "geometry_msgs/msg/PoseWithCovarianceStamped"

GENERATED_TOPICS = {
    "/tf",
    "/tf_static",
    "/cmd_vel",
    "/patrol_cmd",
    "/nav2/raw_cmd_vel",
    "/nav2/smoothed_cmd_vel",
    "/localization/status",
    "/localization/pose",
    "/localization/usable",
    "/go2/safety/status",
    "/go2/runtime/status",
    "/go2/runtime/motion_authorized",
    "/go2/runtime/route",
    "/validation/safety_state",
    "/validation/scenario_control",
    "/validation/fixture/cmd_vel",
    "/validation/fixture/safety/status",
    "/validation/fixture/sport/request",
}

class SuitePlanError(ValueError):
    pass


def _default_yaml_loader(text: str) -> Any:
    try:
        return json.loads(text)
    except ValueError:
        pass
    try:
        import yaml
    except ImportError as exc:
        raise SuitePlanError("validation plan requires python3-yaml") from exc
    return yaml.safe_load(text)


def _canonical(value: Any) -> bytes:
    return json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")


def _identifier(value: Any, label: str) -> str:
    result = str(value).strip()
    if not IDENTIFIER.fullmatch(result):
        raise SuitePlanError("invalid %s" % label)
    return result


def _hash(value: Any, label: str) -> str:
    result = str(value).strip().lower()
    if not HASH.fullmatch(result):
        raise SuitePlanError("%s must be a SHA-256 digest" % label)
    return result


def _inside(root: Path, relative: Any, label: str) -> Path:
    value = str(relative).strip()
    if not value or Path(value).is_absolute():
        raise SuitePlanError("%s must be relative to the replay dataset" % label)
    unresolved = root / value
    if unresolved.is_symlink():
        raise SuitePlanError("%s bag directory cannot be a symlink" % label)
    candidate = unresolved.resolve()
    try:
        candidate.relative_to(root)
    except ValueError as exc:
        raise SuitePlanError("%s escapes the replay dataset" % label) from exc
    if not candidate.is_dir():
        raise SuitePlanError("%s bag directory is unavailable" % label)
    for path in candidate.rglob("*"):
        if path.is_symlink():
            raise SuitePlanError("%s contains a symlink" % label)
    return candidate


def _inside_file(root: Path, relative: Any, label: str) -> Path:
    value = str(relative).strip()
    if not value or Path(value).is_absolute():
        raise SuitePlanError("%s must be relative to the replay dataset" % label)
    unresolved = root / value
    if unresolved.is_symlink():
        raise SuitePlanError("%s cannot be a symlink" % label)
    candidate = unresolved.resolve()
    try:
        candidate.relative_to(root)
    except ValueError as exc:
        raise SuitePlanError("%s escapes the replay dataset" % label) from exc
    if not candidate.is_file():
        raise SuitePlanError("%s is unavailable" % label)
    return candidate


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _regular_files(root: Path, label: str) -> Iterable[Path]:
    root = Path(root)
    if root.is_symlink() or not root.is_dir():
        raise SuitePlanError("%s must be a regular directory" % label)
    for path in sorted(root.rglob("*")):
        if path.is_symlink():
            raise SuitePlanError("%s contains a symlink" % label)
        if path.is_file():
            yield path
        elif not path.is_dir():
            raise SuitePlanError("%s contains a special file" % label)


def bag_identity(bag: Path) -> Dict[str, Any]:
    """Return the portable content identity of one rosbag directory."""
    bag = Path(bag).resolve()
    files = [
        {
            "path": path.relative_to(bag).as_posix(),
            "size": path.stat().st_size,
            "sha256": _sha256_file(path),
        }
        for path in _regular_files(bag, "rosbag")
    ]
    if not files:
        raise SuitePlanError("rosbag contains no regular files")
    result = {"files": files}
    result["bagSha256"] = hashlib.sha256(_canonical(result)).hexdigest()
    return result


def bag_sha256(bag: Path) -> str:
    return str(bag_identity(bag)["bagSha256"])


def build_trace_manifest(
    output_dir: Path,
    *,
    plan_hash: str,
    sealed_input_hash: str,
    bindings: Mapping[str, Any],
    created_at: float,
    recorder_pid: int,
) -> Dict[str, Any]:
    output_dir = Path(output_dir).resolve()
    records = []
    for name in TRACE_FILES:
        path = output_dir / name
        if path.is_symlink() or not path.is_file() or path.parent != output_dir:
            raise SuitePlanError("trace output is unavailable: %s" % name)
        records.append(
            {
                "path": name,
                "size": path.stat().st_size,
                "sha256": _sha256_file(path),
            }
        )
    return {
        "schema": TRACE_MANIFEST_SCHEMA,
        "createdAt": float(created_at),
        "recorderPid": int(recorder_pid),
        "planHash": _hash(plan_hash, "planHash"),
        "sealedInputHash": _hash(sealed_input_hash, "sealedInputHash"),
        "files": records,
        "bindings": dict(bindings),
    }


def verify_trace_manifest(
    dataset_root: Path,
    *,
    plan_hash: str,
    sealed_input_hash: str,
    bindings: Mapping[str, Any],
) -> Dict[str, Any]:
    dataset_root = Path(dataset_root).resolve()
    path = dataset_root / "trace_manifest.json"
    if path.is_symlink() or not path.is_file() or path.parent != dataset_root:
        raise SuitePlanError("trace manifest is unavailable")
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise SuitePlanError("invalid trace manifest: %s" % exc) from exc
    if not isinstance(payload, Mapping) or payload.get("schema") != TRACE_MANIFEST_SCHEMA:
        raise SuitePlanError("unsupported trace manifest schema")
    if payload.get("planHash") != _hash(plan_hash, "planHash"):
        raise SuitePlanError("trace manifest used a different validation plan")
    if payload.get("sealedInputHash") != _hash(sealed_input_hash, "sealedInputHash"):
        raise SuitePlanError("trace manifest used different sealed replay inputs")
    if payload.get("bindings") != dict(bindings):
        raise SuitePlanError("trace manifest candidate bindings changed")
    records = payload.get("files")
    if not isinstance(records, list) or len(records) != len(TRACE_FILES):
        raise SuitePlanError("trace manifest must bind every trace file")
    seen = set()
    for record in records:
        if not isinstance(record, Mapping):
            raise SuitePlanError("trace manifest contains a non-object file")
        name = str(record.get("path", ""))
        if name not in TRACE_FILES or name in seen:
            raise SuitePlanError("trace manifest contains an unexpected trace path")
        seen.add(name)
        trace = dataset_root / name
        if trace.is_symlink() or not trace.is_file() or trace.parent != dataset_root:
            raise SuitePlanError("sealed trace is unavailable: %s" % name)
        try:
            size = int(record.get("size"))
        except (TypeError, ValueError) as exc:
            raise SuitePlanError("trace manifest contains an invalid size") from exc
        if size != trace.stat().st_size:
            raise SuitePlanError("sealed trace size changed: %s" % name)
        if _hash(record.get("sha256"), "trace sha256") != _sha256_file(trace):
            raise SuitePlanError("sealed trace content changed: %s" % name)
    if seen != set(TRACE_FILES):
        raise SuitePlanError("trace manifest is incomplete")
    return dict(payload)


def _bag_topics(
    bag: Path,
    load_yaml: Callable[[str], Any],
) -> Dict[str, str]:
    metadata = bag / "metadata.yaml"
    if metadata.is_symlink() or not metadata.is_file():
        raise SuitePlanError("rosbag metadata.yaml is missing: %s" % bag)
    payload = load_yaml(metadata.read_text(encoding="utf-8"))
    if not isinstance(payload, Mapping):
        raise SuitePlanError("rosbag metadata is empty")
    information = payload.get("rosbag2_bagfile_information")
    if not isinstance(information, Mapping):
        raise SuitePlanError("unsupported rosbag metadata")
    files = information.get("relative_file_paths")
    if not isinstance(files, list) or not files:
        raise SuitePlanError("rosbag contains no storage files")
    for relative in files:
        path = (bag / str(relative)).resolve()
        if path.parent != bag or path.is_symlink() or not path.is_file():
            raise SuitePlanError("unsafe or missing rosbag storage file")
    records = information.get("topics_with_message_count")
    if not isinstance(records, list):
        raise SuitePlanError("rosbag topics are unavailable")
    topics: Dict[str, str] = {}
    for record in records:
        if not isinstance(record, Mapping) or int(record.get("message_count", 0)) <= 0:
            continue
        item = record.get("topic_metadata")
        if not isinstance(item, Mapping):
            raise SuitePlanError("invalid rosbag topic record")
        name = str(item.get("name", "")).strip()
        message_type = str(item.get("type", "")).strip()
        if not name.startswith("/") or not message_type or name in topics:
            raise SuitePlanError("invalid or duplicate rosbag topic")
        topics[name] = message_type
    forbidden = GENERATED_TOPICS & set(topics)
    if forbidden:
        raise SuitePlanError(
            "bag contains runtime-generated/self-certifying topics: %s"
            % sorted(forbidden)
        )
    return topics


def _require_topics(topics: Mapping[str, str], required: Mapping[str, str], label: str) -> None:
    missing = [
        "%s:%s" % (name, message_type)
        for name, message_type in required.items()
        if topics.get(name) != message_type
    ]
    if missing:
        raise SuitePlanError("%s bag is missing exact topics %s" % (label, missing))


def load_suite_plan(
    plan_path: Path,
    *,
    yaml_loader: Optional[Callable[[str], Any]] = None,
) -> Dict[str, Any]:
    plan_path = Path(plan_path)
    if plan_path.is_symlink() or not plan_path.is_file():
        raise SuitePlanError("validation plan must be a regular JSON file")
    plan_path = plan_path.resolve()
    root = plan_path.parent.resolve()
    try:
        payload = json.loads(plan_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise SuitePlanError("invalid validation plan: %s" % exc) from exc
    if not isinstance(payload, Mapping) or payload.get("schema") != PLAN_SCHEMA:
        raise SuitePlanError("unsupported validation plan schema")
    reference_kind = str(payload.get("referenceKind", "")).strip()
    if reference_kind not in EXTERNAL_REFERENCE_KINDS:
        raise SuitePlanError("referenceKind must be surveyed or motion_capture")
    bindings = payload.get("bindings")
    if not isinstance(bindings, Mapping):
        raise SuitePlanError("validation plan has no release bindings")
    parsed_bindings = {
        "localizationMapHash": _hash(
            bindings.get("localizationMapHash"), "localizationMapHash"
        ),
        "routeHash": _hash(bindings.get("routeHash"), "routeHash"),
        "runtimeProfileHash": _hash(
            bindings.get("runtimeProfileHash"), "runtimeProfileHash"
        ),
        "expectedMapVersion": _identifier(
            bindings.get("expectedMapVersion"), "expectedMapVersion"
        ),
    }
    expected_start = payload.get("expectedStart")
    if not isinstance(expected_start, list) or len(expected_start) != 3:
        raise SuitePlanError("expectedStart must be [x, y, yaw]")
    try:
        parsed_start = [float(value) for value in expected_start]
    except (TypeError, ValueError) as exc:
        raise SuitePlanError("expectedStart must be numeric") from exc
    if not all(math.isfinite(value) for value in parsed_start):
        raise SuitePlanError("expectedStart must be finite")

    candidate = payload.get("candidateArtifacts")
    if not isinstance(candidate, Mapping):
        raise SuitePlanError("validation plan has no candidate artifacts")
    candidate_files = {
        "localizationMap": _inside_file(
            root, candidate.get("localizationMap"), "candidate localization map"
        ),
        "route": _inside_file(root, candidate.get("route"), "candidate route"),
        "runtimeProfile": _inside_file(
            root, candidate.get("runtimeProfile"), "candidate runtime profile"
        ),
    }
    try:
        route_payload = json.loads(candidate_files["route"].read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise SuitePlanError("candidate route is invalid JSON") from exc
    candidate_hashes = {
        "localizationMapHash": _sha256_file(candidate_files["localizationMap"]),
        "routeHash": hashlib.sha256(_canonical(route_payload)).hexdigest(),
        "runtimeProfileHash": _sha256_file(candidate_files["runtimeProfile"]),
    }
    for name, actual in candidate_hashes.items():
        if parsed_bindings[name] != actual:
            raise SuitePlanError("candidate artifact does not match %s" % name)
    parsed_candidate = {
        name: path.relative_to(root).as_posix()
        for name, path in candidate_files.items()
    }
    load_yaml = yaml_loader or _default_yaml_loader
    used_bags = set()

    def inspect_bag(
        relative: Any,
        expected_sha256: Any,
        label: str,
        required: Mapping[str, str],
    ) -> Dict[str, str]:
        bag = _inside(root, relative, label)
        identity = bag.relative_to(root).as_posix()
        if identity in used_bags:
            raise SuitePlanError("each validation scenario requires its own bag")
        used_bags.add(identity)
        _require_topics(_bag_topics(bag, load_yaml), required, label)
        expected = _hash(expected_sha256, label + ".bagSha256")
        actual = bag_sha256(bag)
        if expected != actual:
            raise SuitePlanError("%s bag content does not match bagSha256" % label)
        return {"bag": identity, "bagSha256": actual}

    localization = payload.get("localization")
    if not isinstance(localization, list) or len(localization) < 7:
        raise SuitePlanError(
            "validation plan requires six placements and one loss_recovery scenario"
        )
    parsed_localization = []
    scenario_ids = set()
    localization_purposes = {"placement": 0, "loss_recovery": 0}
    for index, record in enumerate(localization):
        if not isinstance(record, Mapping):
            raise SuitePlanError("localization placement must be an object")
        scenario_id = _identifier(record.get("scenarioId"), "scenarioId")
        if scenario_id in scenario_ids:
            raise SuitePlanError("duplicate localization scenarioId")
        scenario_ids.add(scenario_id)
        purpose = str(record.get("purpose", "")).strip()
        if purpose not in localization_purposes:
            raise SuitePlanError(
                "localization purpose must be placement or loss_recovery"
            )
        localization_purposes[purpose] += 1
        bag = inspect_bag(
            record.get("bag"),
            record.get("bagSha256"),
            "localization[%d]" % index,
            {
                "/navigation/cloud_body": "sensor_msgs/msg/PointCloud2",
                "/Odometry": "nav_msgs/msg/Odometry",
                "/validation/reference_pose": POSE_TYPE,
            },
        )
        parsed_localization.append(
            {"scenarioId": scenario_id, "purpose": purpose, **bag}
        )
    if localization_purposes["placement"] < 6:
        raise SuitePlanError("validation plan requires at least six placements")
    if localization_purposes["loss_recovery"] < 1:
        raise SuitePlanError("validation plan requires a loss_recovery scenario")

    route_record = payload.get("route")
    if not isinstance(route_record, Mapping):
        raise SuitePlanError("validation plan has no route scenario")
    route_bag = inspect_bag(
        route_record.get("bag"),
        route_record.get("bagSha256"),
        "route",
        {
            "/navigation/cloud_body": "sensor_msgs/msg/PointCloud2",
            "/Odometry": "nav_msgs/msg/Odometry",
            "/validation/reference_pose": POSE_TYPE,
        },
    )

    safety = payload.get("safety")
    if not isinstance(safety, list):
        raise SuitePlanError("validation plan has no safety scenarios")
    parsed_safety = []
    kinds = set()
    for index, record in enumerate(safety):
        if not isinstance(record, Mapping):
            raise SuitePlanError("safety scenario must be an object")
        kind = str(record.get("kind", "")).strip()
        if kind not in REQUIRED_SAFETY_SCENARIOS or kind in kinds:
            raise SuitePlanError("invalid or duplicate safety scenario")
        kinds.add(kind)
        profile = str(record.get("profile", "")).strip()
        expected_profile = "full_stack" if kind in FULL_STACK_SAFETY else "gate_fixture"
        if profile != expected_profile:
            raise SuitePlanError("%s requires profile %s" % (kind, expected_profile))
        required = {
            "/validation/safety_truth": "std_msgs/msg/String",
        }
        if profile == "full_stack":
            required.update(
                {
                    "/navigation/cloud_body": "sensor_msgs/msg/PointCloud2",
                    "/Odometry": "nav_msgs/msg/Odometry",
                    "/validation/reference_pose": POSE_TYPE,
                }
            )
        else:
            required.update(
                {
                    "/validation/input/patrol_cmd": "geometry_msgs/msg/Twist",
                    "/validation/input/cloud_body": "sensor_msgs/msg/PointCloud2",
                    "/validation/input/localization_status": "std_msgs/msg/String",
                    "/validation/input/motion_authorized": "std_msgs/msg/Bool",
                }
            )
        bag = inspect_bag(
            record.get("bag"),
            record.get("bagSha256"),
            "safety[%d]" % index,
            required,
        )
        parsed_safety.append({"kind": kind, "profile": profile, **bag})
    if kinds != REQUIRED_SAFETY_SCENARIOS:
        raise SuitePlanError(
            "safety plan must contain exactly %s" % sorted(REQUIRED_SAFETY_SCENARIOS)
        )

    result = {
        "schema": PLAN_SCHEMA,
        "datasetRoot": str(root),
        "referenceKind": reference_kind,
        "bindings": parsed_bindings,
        "expectedStart": parsed_start,
        "candidateArtifacts": parsed_candidate,
        "localization": parsed_localization,
        "route": route_bag,
        "safety": parsed_safety,
    }
    sealed_inputs = {
        "candidateArtifacts": {
            "localizationMap": candidate_hashes["localizationMapHash"],
            "route": candidate_hashes["routeHash"],
            "runtimeProfile": candidate_hashes["runtimeProfileHash"],
        },
        "bags": sorted(
            [
                {"path": record["bag"], "sha256": record["bagSha256"]}
                for record in parsed_localization
            ]
            + [{"path": route_bag["bag"], "sha256": route_bag["bagSha256"]}]
            + [
                {"path": record["bag"], "sha256": record["bagSha256"]}
                for record in parsed_safety
            ],
            key=lambda item: item["path"],
        ),
    }
    result["sealedInputHash"] = hashlib.sha256(_canonical(sealed_inputs)).hexdigest()
    portable_plan = {key: value for key, value in result.items() if key != "datasetRoot"}
    result["planHash"] = hashlib.sha256(_canonical(portable_plan)).hexdigest()
    return result


def seal_suite_plan(draft_path: Path, output_path: Path) -> Dict[str, Any]:
    """Create a new v2 plan whose candidate artifacts and bags are content-bound."""
    draft_path = Path(draft_path)
    output_path = Path(output_path)
    if draft_path.is_symlink() or not draft_path.is_file():
        raise SuitePlanError("validation plan draft must be a regular JSON file")
    root = draft_path.resolve().parent
    if output_path.is_absolute():
        output = output_path.resolve()
    else:
        output = (Path.cwd() / output_path).resolve()
    if output.parent != root:
        raise SuitePlanError("sealed plan output must stay in the replay dataset root")
    if output.exists() or output.is_symlink():
        raise SuitePlanError("sealed plan output already exists")
    try:
        payload = json.loads(draft_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise SuitePlanError("invalid validation plan draft: %s" % exc) from exc
    if not isinstance(payload, dict) or payload.get("schema") != PLAN_SCHEMA:
        raise SuitePlanError("validation plan draft must use %s" % PLAN_SCHEMA)
    candidate = payload.get("candidateArtifacts")
    bindings = payload.get("bindings")
    if not isinstance(candidate, Mapping) or not isinstance(bindings, dict):
        raise SuitePlanError("validation plan draft has no candidate bindings")
    map_path = _inside_file(root, candidate.get("localizationMap"), "candidate map")
    route_path = _inside_file(root, candidate.get("route"), "candidate route")
    profile_path = _inside_file(root, candidate.get("runtimeProfile"), "runtime profile")
    try:
        route_payload = json.loads(route_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise SuitePlanError("candidate route is invalid JSON") from exc
    bindings["localizationMapHash"] = _sha256_file(map_path)
    bindings["routeHash"] = hashlib.sha256(_canonical(route_payload)).hexdigest()
    bindings["runtimeProfileHash"] = _sha256_file(profile_path)
    records = payload.get("localization")
    route_record = payload.get("route")
    safety = payload.get("safety")
    if (
        not isinstance(records, list)
        or not isinstance(route_record, dict)
        or not isinstance(safety, list)
    ):
        raise SuitePlanError("validation plan draft has incomplete scenario arrays")
    for index, record in enumerate(records + [route_record] + safety):
        if not isinstance(record, dict):
            raise SuitePlanError("validation scenario must be an object")
        bag = _inside(root, record.get("bag"), "scenario[%d]" % index)
        record["bagSha256"] = bag_sha256(bag)
    descriptor, temporary = tempfile.mkstemp(
        prefix=".validation-plan.",
        suffix=".json",
        dir=str(root),
    )
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        parsed = load_suite_plan(temporary_path)
        os.replace(temporary_path, output)
        return parsed
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def main(args=None) -> int:
    import argparse

    parser = argparse.ArgumentParser(description="Preflight a sealed Go2 validation suite")
    parser.add_argument("plan", type=Path)
    parser.add_argument(
        "--seal-output",
        type=Path,
        help="write a new sealed v2 plan in the same dataset directory",
    )
    parsed = parser.parse_args(args)
    try:
        plan = (
            seal_suite_plan(parsed.plan, parsed.seal_output)
            if parsed.seal_output is not None
            else load_suite_plan(parsed.plan)
        )
    except SuitePlanError as exc:
        parser.error(str(exc))
    print(json.dumps(plan, ensure_ascii=False, sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
