"""DUFOMap-backed dynamic-map evidence for operator review.

GLIM owns registration.  DUFOMap consumes the registered scan frames and
classifies geometry as static or dynamic.  The existing OctoMap pass export is
kept only for the conservative ``present / clear / occluded`` explanation; it
does not decide which geometry is static.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
from typing import Any, Dict, Iterable, Mapping, Sequence, Tuple


DUFOMAP_VERSION = "1.1.1"
DUFOMAP_SOURCE_URL = "https://github.com/KTH-RPL/dufomap"
DUFOMAP_PUBLICATION_DOI = "10.1109/LRA.2024.3387658"
DUFOMAP_WHEEL_SHA256 = {
    "cp310-manylinux-x86_64": "231a6dcb013ec22e165ea6be989120147afd6ffc9b7022ebd40909e9825ebe67",
    "cp312-manylinux-x86_64": "9981eb4c5c026e6fb3deb22e86ab109dce561886c32c38994474bd5f786702ca",
}


class DynamicReviewError(RuntimeError):
    pass


def _canonical_json(value: Mapping[str, Any]) -> bytes:
    return json.dumps(
        value,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).encode("utf-8")


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _atomic_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    if temporary.exists():
        raise DynamicReviewError("dynamic review temporary output already exists")
    temporary.write_text(
        json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)


def _voxel_keys(points: Any, resolution_m: float) -> set[Tuple[int, int, int]]:
    return {
        (
            math.floor(float(point[0]) / resolution_m),
            math.floor(float(point[1]) / resolution_m),
            math.floor(float(point[2]) / resolution_m),
        )
        for point in points
    }


def _voxel_array(values: Iterable[Tuple[int, int, int]]) -> list[list[int]]:
    return [list(value) for value in sorted(values)]


def _safe_registered_path(root: Path, relative: Any) -> Path:
    text = str(relative)
    candidate = (root / text).resolve()
    try:
        candidate.relative_to(root)
    except ValueError as exc:
        raise DynamicReviewError("registered scan path escapes its sealed root") from exc
    if candidate.is_symlink() or not candidate.is_file() or candidate.suffix.lower() != ".pcd":
        raise DynamicReviewError("registered scan frame is not a regular PCD file")
    return candidate


class DufomapReviewEngine:
    """Run the official DUFOMap Python binding over registered scan frames."""

    engine_id = "dufomap"
    version = DUFOMAP_VERSION

    def __init__(
        self,
        *,
        map_resolution_m: float = 0.10,
        review_resolution_m: float = 0.25,
        inflate_hits_distance_m: float = 0.20,
        inflate_unknown_depth: int = 2,
        minimum_range_m: float = 0.60,
        maximum_range_m: float = 30.0,
        num_threads: int = 0,
    ):
        if not 0.05 <= map_resolution_m <= 0.50:
            raise DynamicReviewError("DUFOMap resolution is outside the reviewed range")
        if not map_resolution_m <= review_resolution_m <= 1.0:
            raise DynamicReviewError("review resolution must not be finer than DUFOMap")
        if not 0.0 <= inflate_hits_distance_m <= 1.0:
            raise DynamicReviewError("DUFOMap hit inflation is outside the reviewed range")
        if inflate_unknown_depth < 0 or inflate_unknown_depth > 8:
            raise DynamicReviewError("DUFOMap unknown inflation depth is invalid")
        if minimum_range_m < 0.0 or maximum_range_m <= minimum_range_m:
            raise DynamicReviewError("DUFOMap range limits are invalid")
        self.map_resolution_m = float(map_resolution_m)
        self.review_resolution_m = float(review_resolution_m)
        self.inflate_hits_distance_m = float(inflate_hits_distance_m)
        self.inflate_unknown_depth = int(inflate_unknown_depth)
        self.minimum_range_m = float(minimum_range_m)
        self.maximum_range_m = float(maximum_range_m)
        self.num_threads = int(num_threads)

    def run(
        self,
        *,
        raw_observations_path: Path,
        registered_scan_root: Path,
        output_path: Path,
        clean_map_path: Path,
        dynamic_map_path: Path,
    ) -> Dict[str, Any]:
        raw_observations_path = Path(raw_observations_path).resolve()
        registered_scan_root = Path(registered_scan_root).resolve()
        output_path = Path(output_path)
        clean_map_path = Path(clean_map_path)
        dynamic_map_path = Path(dynamic_map_path)
        for output in (output_path, clean_map_path, dynamic_map_path):
            if output.exists() or output.is_symlink():
                raise DynamicReviewError("dynamic review output already exists: %s" % output)
        if raw_observations_path.is_symlink() or not raw_observations_path.is_file():
            raise DynamicReviewError("raw observability evidence is unavailable")
        if registered_scan_root.is_symlink() or not registered_scan_root.is_dir():
            raise DynamicReviewError("registered scan root is unavailable")
        try:
            raw = json.loads(raw_observations_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise DynamicReviewError("raw observability evidence is invalid") from exc
        if not isinstance(raw, dict) or raw.get("schema") != "go2.stability_observations.v1":
            raise DynamicReviewError("DUFOMap requires the native observability input schema")
        sessions = raw.get("sessions")
        comparisons = raw.get("comparisonClouds")
        frames = raw.get("registeredScanFrames")
        if not isinstance(sessions, list) or len(sessions) < 2:
            raise DynamicReviewError("DUFOMap review needs at least two acquisition passes")
        if not isinstance(comparisons, list) or not isinstance(frames, list) or not frames:
            raise DynamicReviewError("DUFOMap review has no registered scan evidence")
        source = raw.get("source")
        if not isinstance(source, Mapping):
            raise DynamicReviewError("native observability evidence has no source contract")
        try:
            source_minimum_range = float(source["minimumRangeM"])
            source_maximum_range = float(source["maximumRangeM"])
        except (KeyError, TypeError, ValueError) as exc:
            raise DynamicReviewError("native scan range contract is incomplete") from exc
        if (
            source_minimum_range != self.minimum_range_m
            or source_maximum_range != self.maximum_range_m
        ):
            raise DynamicReviewError("DUFOMap and native scan range contracts differ")

        try:
            import numpy as np
            import dufomap as dufomap_package
            from dufomap import dufomap
            from dufomap.utils import pcdpy3
        except ImportError as exc:
            raise DynamicReviewError(
                "locked dufomap==%s runtime is not installed" % DUFOMAP_VERSION
            ) from exc
        if str(getattr(dufomap_package, "__version__", "")) != DUFOMAP_VERSION:
            raise DynamicReviewError(
                "DUFOMap version mismatch: expected %s, got %s"
                % (DUFOMAP_VERSION, getattr(dufomap_package, "__version__", "unknown"))
            )

        parsed_frames = []
        registered_scan_identity = []
        acquisition_ids = {
            str(record.get("acquisitionId", ""))
            for record in sessions
            if isinstance(record, Mapping)
        }
        for record in frames:
            if not isinstance(record, Mapping):
                raise DynamicReviewError("registered scan record must be an object")
            acquisition_id = str(record.get("acquisitionId", ""))
            if acquisition_id not in acquisition_ids or record.get("frame") != "map":
                raise DynamicReviewError("registered scan is not bound to an acquisition")
            path = _safe_registered_path(registered_scan_root, record.get("path"))
            parsed_frames.append((record, path))
            registered_scan_identity.append(
                {
                    "acquisitionId": acquisition_id,
                    "path": str(record.get("path")),
                    "pointCount": int(record.get("pointCount", -1)),
                    "sha256": _sha256_file(path),
                }
            )

        engine = dufomap(
            self.map_resolution_m,
            self.inflate_hits_distance_m,
            self.inflate_unknown_depth,
            num_threads=self.num_threads,
            hit_extension=True,
            ray_passthrough_hits=False,
        )
        for record, path in parsed_frames:
            cloud = pcdpy3.PointCloud.from_path(str(path))
            points = np.ascontiguousarray(cloud.np_data[:, :3].astype(np.float32))
            viewpoint = list(cloud.viewpoint)
            if points.ndim != 2 or points.shape[1] != 3 or points.shape[0] < 100:
                raise DynamicReviewError("registered scan contains too few XYZ points")
            if len(viewpoint) != 7 or not np.isfinite(np.asarray(viewpoint)).all():
                raise DynamicReviewError("registered scan has an invalid sensor viewpoint")
            expected_count = int(record.get("pointCount", -1))
            if expected_count != int(points.shape[0]):
                raise DynamicReviewError("registered scan point count changed")
            engine.run(points, viewpoint, cloud_transform=False)

        engine.oncePropagateCluster(if_propagate=True, if_cluster=False)
        static_chunks = []
        dynamic_chunks = []
        static_voxels: set[Tuple[int, int, int]] = set()
        dynamic_voxels: set[Tuple[int, int, int]] = set()
        for record, path in parsed_frames:
            cloud = pcdpy3.PointCloud.from_path(str(path))
            points = np.ascontiguousarray(cloud.np_data[:, :3].astype(np.float32))
            viewpoint = list(cloud.viewpoint)
            labels = np.asarray(
                engine.segment(points, viewpoint, cloud_transform=False), dtype=np.uint8
            )
            if labels.shape != (points.shape[0],) or not np.isin(labels, [0, 1]).all():
                raise DynamicReviewError("DUFOMap returned an invalid segmentation")
            static_points = points[labels == 0]
            moving_points = points[labels == 1]
            if static_points.size:
                static_chunks.append(static_points)
                static_voxels.update(_voxel_keys(static_points, self.review_resolution_m))
            if moving_points.size:
                dynamic_chunks.append(moving_points)
                dynamic_voxels.update(_voxel_keys(moving_points, self.review_resolution_m))

        # A coarse review voxel containing both labels is deliberately unknown.
        # It is neither auto-kept nor presented as a clean dynamic component.
        mixed_voxels = static_voxels & dynamic_voxels
        static_voxels -= mixed_voxels
        dynamic_voxels -= mixed_voxels
        observed_hit_voxels = {
            tuple(int(value) for value in key)
            for session in sessions
            if isinstance(session, Mapping)
            for key in session.get("hitVoxels", [])
            if isinstance(key, Sequence)
            and not isinstance(key, (str, bytes))
            and len(key) == 3
        }
        static_voxels &= observed_hit_voxels
        dynamic_voxels &= observed_hit_voxels
        mixed_voxels &= observed_hit_voxels
        static_points = np.concatenate(static_chunks, axis=0) if static_chunks else np.empty((0, 3), np.float32)
        moving_points = np.concatenate(dynamic_chunks, axis=0) if dynamic_chunks else np.empty((0, 3), np.float32)
        if static_points.shape[0] < 100:
            raise DynamicReviewError("DUFOMap produced too little static geometry")

        clean_map_path.parent.mkdir(parents=True, exist_ok=True)
        dynamic_map_path.parent.mkdir(parents=True, exist_ok=True)
        pcdpy3.save_pcd(str(clean_map_path), static_points)
        pcdpy3.save_pcd(str(dynamic_map_path), moving_points)
        if not clean_map_path.is_file() or not dynamic_map_path.is_file():
            raise DynamicReviewError("DUFOMap did not write both comparison maps")

        parameters = {
            "mapResolutionM": self.map_resolution_m,
            "reviewResolutionM": self.review_resolution_m,
            "inflateHitsDistanceM": self.inflate_hits_distance_m,
            "inflateUnknownDepth": self.inflate_unknown_depth,
            "minimumRangeM": self.minimum_range_m,
            "maximumRangeM": self.maximum_range_m,
            "propagate": True,
            "cluster": False,
            "hitExtension": True,
            "rayPassthroughHits": False,
            "numThreads": self.num_threads,
        }
        engine_contract: Dict[str, Any] = {
            "schema": "go2.dynamic_map_engine_contract.v1",
            "id": self.engine_id,
            "name": "DUFOMap",
            "version": DUFOMAP_VERSION,
            "sourceUrl": DUFOMAP_SOURCE_URL,
            "publicationDoi": DUFOMAP_PUBLICATION_DOI,
            "license": "BSD-3-Clause",
            "registrationProvider": "GLIM",
            "inputPointFrame": "map",
            "inputPoseFrame": "map_to_lidar_link",
            "classificationMeaning": {
                "static": "DUFOMap did not observe the voxel as free space",
                "dynamic": "DUFOMap observed geometry in space also supported as free",
                "unknown": "mixed labels or insufficient visibility; never auto-delete",
            },
            "parameters": parameters,
            "runtime": {
                "pythonPackage": "dufomap==%s" % DUFOMAP_VERSION,
                "approvedWheelSha256": DUFOMAP_WHEEL_SHA256,
            },
        }
        engine_contract["contractSha256"] = hashlib.sha256(
            _canonical_json(engine_contract)
        ).hexdigest()
        payload: Dict[str, Any] = {
            "schema": "go2.dynamic_map_observations.v2",
            "resolutionM": self.review_resolution_m,
            "engine": engine_contract,
            "source": {
                **dict(raw.get("source", {})),
                "rawObservationsSha256": _sha256_file(raw_observations_path),
                "registeredScanFrameCount": len(parsed_frames),
                "registeredScanSetSha256": hashlib.sha256(
                    _canonical_json({"frames": registered_scan_identity})
                ).hexdigest(),
            },
            "sessions": sessions,
            "staticVoxels": _voxel_array(static_voxels),
            "dynamicVoxels": _voxel_array(dynamic_voxels),
            "unknownVoxels": _voxel_array(mixed_voxels),
            "comparisonClouds": comparisons,
            "artifacts": {
                "cleanMap": {
                    "path": str(clean_map_path.name),
                    "frame": "map",
                    "pointCount": int(static_points.shape[0]),
                    "sha256": _sha256_file(clean_map_path),
                },
                "dynamicMap": {
                    "path": str(dynamic_map_path.name),
                    "frame": "map",
                    "pointCount": int(moving_points.shape[0]),
                    "sha256": _sha256_file(dynamic_map_path),
                },
            },
        }
        _atomic_json(output_path, payload)
        return payload
