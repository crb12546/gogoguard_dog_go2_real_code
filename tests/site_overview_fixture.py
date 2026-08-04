"""Small valid site-overview artifacts shared by map-store tests."""

from __future__ import annotations

import hashlib
import json
import struct
import zlib
from pathlib import Path


def _sha256(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_grayscale_png(path: Path, width: int, height: int) -> None:
    def chunk(name: bytes, payload: bytes) -> bytes:
        return (
            struct.pack(">I", len(payload))
            + name
            + payload
            + struct.pack(">I", zlib.crc32(name + payload) & 0xFFFFFFFF)
        )

    rows = b"".join(
        b"\x00" + bytes((index % 251 for index in range(width)))
        for _ in range(height)
    )
    content = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(rows))
        + chunk(b"IEND", b"")
    )
    Path(path).write_bytes(content)


def write_site_overview(
    root: Path,
    source_cloud: Path,
    *,
    width: int = 20,
    height: int = 20,
    resolution: float = 0.1,
) -> Path:
    root = Path(root)
    root.mkdir()
    pipeline = root / "pipeline.json"
    density_tif = root / "density.tif"
    density_png = root / "density.png"
    pipeline.write_text(json.dumps({"pipeline": []}), encoding="utf-8")
    density_tif.write_bytes(b"fixture-geotiff")
    write_grayscale_png(density_png, width, height)
    maximum_y = height * resolution
    metadata = {
        "schema": "go2.site_overview.v1",
        "frame": "map",
        "sourceMapCloudSha256": _sha256(source_cloud),
        "resolutionM": resolution,
        "widthPx": width,
        "heightPx": height,
        "origin": [0.0, 0.0],
        "bounds": {
            "min": [0.0, 0.0],
            "max": [width * resolution, maximum_y],
        },
        "imageToMapAffine": [0.0, resolution, 0.0, maximum_y, 0.0, -resolution],
        "sourceBounds3d": {
            "min": [0.0, 0.0, 0.0],
            "max": [2.0, 2.0, 2.0],
        },
        "rendering": {"statistic": "point_count", "nodata": 0},
        "files": {
            "pdalPipeline": {
                "path": "pipeline.json",
                "sha256": _sha256(pipeline),
            },
            "densityGeoTiff": {
                "path": "density.tif",
                "sha256": _sha256(density_tif),
            },
            "densityPng": {
                "path": "density.png",
                "sha256": _sha256(density_png),
            },
        },
    }
    (root / "metadata.json").write_text(json.dumps(metadata), encoding="utf-8")
    return root
