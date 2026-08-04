"""Reproducible PDAL/GDAL plan for a map-frame field overview raster."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Mapping, Sequence, Tuple


class OverviewError(ValueError):
    pass


OVERVIEW_DISPLAY_EXPONENT = 0.35


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        while True:
            chunk = handle.read(1024 * 1024)
            if not chunk:
                break
            digest.update(chunk)
    return digest.hexdigest()


def _point3(value: Any, label: str) -> Tuple[float, float, float]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)) or len(value) != 3:
        raise OverviewError("%s must contain x/y/z" % label)
    try:
        result = tuple(float(item) for item in value)
    except (TypeError, ValueError):
        raise OverviewError("%s must contain numeric coordinates" % label)
    if not all(math.isfinite(item) for item in result):
        raise OverviewError("%s contains non-finite coordinates" % label)
    return result  # type: ignore[return-value]


def potree_bounds(metadata_path: Path) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    try:
        payload = json.loads(Path(metadata_path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise OverviewError("invalid Potree metadata: %s" % exc)
    if not isinstance(payload, Mapping) or not isinstance(payload.get("boundingBox"), Mapping):
        raise OverviewError("Potree metadata has no boundingBox")
    bounds = payload["boundingBox"]
    minimum = _point3(bounds.get("min"), "boundingBox.min")
    maximum = _point3(bounds.get("max"), "boundingBox.max")
    if any(minimum[index] >= maximum[index] for index in range(3)):
        raise OverviewError("Potree boundingBox has no usable volume")
    # Potree expands the hierarchy bounding box to a cube.  Using that cube
    # for a 2D overview can add a large empty margin even though the point
    # attribute records the tight source-cloud extent.  Prefer the latter
    # when present, while retaining boundingBox compatibility with fixtures
    # and older converter output.
    attributes = payload.get("attributes")
    if isinstance(attributes, Sequence) and not isinstance(attributes, (str, bytes)):
        position = next(
            (
                attribute
                for attribute in attributes
                if isinstance(attribute, Mapping)
                and str(attribute.get("name", "")).lower() == "position"
            ),
            None,
        )
        if position is not None:
            tight_minimum = _point3(position.get("min"), "position.min")
            tight_maximum = _point3(position.get("max"), "position.max")
            if any(tight_minimum[index] >= tight_maximum[index] for index in range(3)):
                raise OverviewError("Potree position bounds have no usable volume")
            tolerance = 1.0e-6
            if any(
                tight_minimum[index] < minimum[index] - tolerance
                or tight_maximum[index] > maximum[index] + tolerance
                for index in range(3)
            ):
                raise OverviewError("Potree position bounds escape boundingBox")
            return tight_minimum, tight_maximum
    return minimum, maximum


def potree_input_pipeline(source_ply: Path, output_las: Path) -> Dict[str, Any]:
    """Create the explicit PLY -> LAS bridge required by PotreeConverter 2.x.

    PotreeConverter 2.1.1 curates LAS/LAZ sources internally.  GLIM exports
    PLY, so passing that file to the converter directly is not a supported
    production path.  A 1 mm scale preserves more precision than the sensor
    can justify without using the LAS writer's misleading maximum-range
    ``auto`` scale.
    """

    return {
        "pipeline": [
            {
                "type": "readers.ply",
                "filename": str(Path(source_ply).resolve()),
            },
            {
                "type": "writers.las",
                "filename": str(Path(output_las).resolve()),
                "minor_version": 2,
                "dataformat_id": 0,
                "scale_x": 0.001,
                "scale_y": 0.001,
                "scale_z": 0.001,
                "offset_x": "auto",
                "offset_y": "auto",
                "offset_z": "auto",
                "system_id": "Go2 mapping pipeline",
                "software_id": "PDAL PLY-to-Potree bridge",
            },
        ]
    }


@dataclass(frozen=True)
class SiteOverviewPlan:
    resolution_m: float
    origin_x: float
    origin_y: float
    width_px: int
    height_px: int
    source_bounds_min: Tuple[float, float, float]
    source_bounds_max: Tuple[float, float, float]

    @classmethod
    def from_potree_metadata(
        cls,
        metadata_path: Path,
        *,
        resolution_m: float = 0.10,
    ) -> "SiteOverviewPlan":
        resolution = float(resolution_m)
        if not math.isfinite(resolution) or resolution < 0.02 or resolution > 0.50:
            raise OverviewError("overview resolution must be within [0.02, 0.50] metres")
        minimum, maximum = potree_bounds(metadata_path)
        origin_x = math.floor(minimum[0] / resolution) * resolution
        origin_y = math.floor(minimum[1] / resolution) * resolution
        width = max(1, int(math.ceil((maximum[0] - origin_x) / resolution)))
        height = max(1, int(math.ceil((maximum[1] - origin_y) / resolution)))
        if width * height > 100_000_000:
            raise OverviewError(
                "overview would exceed 100 million pixels; increase resolution or split the site"
            )
        return cls(resolution, origin_x, origin_y, width, height, minimum, maximum)

    @property
    def map_bounds(self) -> Tuple[float, float, float, float]:
        return (
            self.origin_x,
            self.origin_y,
            self.origin_x + self.width_px * self.resolution_m,
            self.origin_y + self.height_px * self.resolution_m,
        )

    def pdal_pipeline(self, source_ply: Path, output_tif: Path) -> Dict[str, Any]:
        return {
            "pipeline": [
                {
                    "type": "readers.ply",
                    "filename": str(Path(source_ply).resolve()),
                },
                {
                    "type": "writers.gdal",
                    "filename": str(Path(output_tif).resolve()),
                    "dimension": "Z",
                    "output_type": "count",
                    "data_type": "uint16_t",
                    "nodata": 0,
                    "resolution": self.resolution_m,
                    "radius": self.resolution_m * math.sqrt(2.0),
                    "origin_x": self.origin_x,
                    "origin_y": self.origin_y,
                    "width": self.width_px,
                    "height": self.height_px,
                },
            ]
        }

    def metadata(
        self,
        *,
        source_ply: Path,
        pipeline_json: Path,
        density_tif: Path,
        density_png: Path,
    ) -> Dict[str, Any]:
        minimum_x, minimum_y, maximum_x, maximum_y = self.map_bounds
        return {
            "schema": "go2.site_overview.v1",
            "frame": "map",
            "sourceMapCloudSha256": _sha256_file(source_ply),
            "resolutionM": self.resolution_m,
            "widthPx": self.width_px,
            "heightPx": self.height_px,
            "origin": [self.origin_x, self.origin_y],
            "bounds": {
                "min": [minimum_x, minimum_y],
                "max": [maximum_x, maximum_y],
            },
            # Standard GDAL geotransform: top-left x, pixel width, x skew,
            # top-left y, y skew, negative pixel height.
            "imageToMapAffine": [
                self.origin_x,
                self.resolution_m,
                0.0,
                maximum_y,
                0.0,
                -self.resolution_m,
            ],
            "sourceBounds3d": {
                "min": list(self.source_bounds_min),
                "max": list(self.source_bounds_max),
            },
            "rendering": {
                "statistic": "point_count",
                "nodata": 0,
                "displayTransform": {
                    "type": "power",
                    "exponent": OVERVIEW_DISPLAY_EXPONENT,
                    "inputRange": "automatic",
                },
                "note": "Interaction overview only; never used as localization geometry.",
            },
            "files": {
                "pdalPipeline": {
                    "path": "pipeline.json",
                    "sha256": _sha256_file(pipeline_json),
                },
                "densityGeoTiff": {
                    "path": "density.tif",
                    "sha256": _sha256_file(density_tif),
                },
                "densityPng": {
                    "path": "density.png",
                    "sha256": _sha256_file(density_png),
                },
            },
        }
