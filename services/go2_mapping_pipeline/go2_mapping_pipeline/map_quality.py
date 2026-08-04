"""Deterministic geometry quality gates and headless map diagnostics.

The cloud worker must be able to explain a bad GLIM export without a desktop
session.  This module therefore reads the canonical PLY directly and emits a
small, deterministic QA bundle using only the Python standard library.  The
interactive Potree artifact remains the engineer's deep-inspection tool.
"""

from __future__ import annotations

import binascii
import hashlib
import html
import json
import math
import os
import statistics
import struct
import time
import zlib
from array import array
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, Iterator, List, Mapping, Optional, Sequence, Tuple


class MapQualityError(ValueError):
    """Raised when a map cannot even be inspected safely."""


_PLY_TYPES = {
    "char": ("b", 1),
    "int8": ("b", 1),
    "uchar": ("B", 1),
    "uint8": ("B", 1),
    "short": ("h", 2),
    "int16": ("h", 2),
    "ushort": ("H", 2),
    "uint16": ("H", 2),
    "int": ("i", 4),
    "int32": ("i", 4),
    "uint": ("I", 4),
    "uint32": ("I", 4),
    "float": ("f", 4),
    "float32": ("f", 4),
    "double": ("d", 8),
    "float64": ("d", 8),
}


@dataclass(frozen=True)
class MapQualityPolicy:
    """Fail-closed defaults for a production review-map export."""

    minimum_vertex_count: int = 10_000
    minimum_finite_fraction: float = 0.999
    minimum_horizontal_span_m: float = 3.0
    density_grid_resolution_m: float = 0.25
    minimum_occupied_cells: int = 100
    minimum_median_points_per_cell: float = 2.0
    maximum_ground_tilt_deg: float = 10.0
    minimum_ground_cells: int = 30
    image_size_px: int = 800

    def __post_init__(self) -> None:
        if self.minimum_vertex_count < 3:
            raise MapQualityError("minimum_vertex_count must be at least three")
        if not 0.0 < self.minimum_finite_fraction <= 1.0:
            raise MapQualityError("minimum_finite_fraction must be within (0, 1]")
        if self.minimum_horizontal_span_m <= 0.0:
            raise MapQualityError("minimum_horizontal_span_m must be positive")
        if not 0.02 <= self.density_grid_resolution_m <= 2.0:
            raise MapQualityError("density_grid_resolution_m must be within [0.02, 2.0]")
        if self.minimum_occupied_cells < 1:
            raise MapQualityError("minimum_occupied_cells must be positive")
        if self.minimum_median_points_per_cell <= 0.0:
            raise MapQualityError("minimum_median_points_per_cell must be positive")
        if not 0.1 <= self.maximum_ground_tilt_deg <= 45.0:
            raise MapQualityError("maximum_ground_tilt_deg must be within [0.1, 45]")
        if self.minimum_ground_cells < 3:
            raise MapQualityError("minimum_ground_cells must be at least three")
        if not 64 <= self.image_size_px <= 2048:
            raise MapQualityError("image_size_px must be within [64, 2048]")


@dataclass(frozen=True)
class _PlyLayout:
    encoding: str
    vertex_count: int
    property_names: Tuple[str, ...]
    property_types: Tuple[str, ...]
    data_offset: int


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _atomic_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(".%s.%d.tmp" % (path.name, os.getpid()))
    temporary.write_text(
        json.dumps(value, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
        encoding="utf-8",
    )
    os.replace(str(temporary), str(path))


def _read_layout(path: Path) -> _PlyLayout:
    path = Path(path)
    if path.is_symlink() or not path.is_file():
        raise MapQualityError("map PLY is unavailable")
    encoding: Optional[str] = None
    vertex_count: Optional[int] = None
    in_vertices = False
    property_names: List[str] = []
    property_types: List[str] = []
    with path.open("rb") as stream:
        if stream.readline() != b"ply\n":
            raise MapQualityError("map is not a PLY file")
        for _ in range(512):
            raw = stream.readline()
            if not raw:
                raise MapQualityError("PLY header is incomplete")
            if len(raw) > 4096:
                raise MapQualityError("PLY header line is unsafe")
            try:
                line = raw.decode("ascii").strip()
            except UnicodeDecodeError as exc:
                raise MapQualityError("PLY header is not ASCII") from exc
            fields = line.split()
            if not fields:
                continue
            if fields[0] == "format" and len(fields) >= 2:
                encoding = fields[1]
            elif fields[0] == "element" and len(fields) == 3:
                in_vertices = fields[1] == "vertex"
                if in_vertices:
                    try:
                        vertex_count = int(fields[2])
                    except ValueError as exc:
                        raise MapQualityError("PLY vertex count is invalid") from exc
            elif fields[0] == "property" and in_vertices:
                if len(fields) != 3 or fields[1] == "list":
                    raise MapQualityError("PLY vertex list properties are unsupported")
                if fields[1] not in _PLY_TYPES:
                    raise MapQualityError("unsupported PLY property type: %s" % fields[1])
                property_types.append(fields[1])
                property_names.append(fields[2])
            elif fields[0] == "end_header":
                offset = stream.tell()
                break
        else:
            raise MapQualityError("PLY header is too large")
    if encoding not in {"ascii", "binary_little_endian", "binary_big_endian"}:
        raise MapQualityError("unsupported PLY encoding")
    if vertex_count is None or vertex_count < 1:
        raise MapQualityError("PLY has no vertices")
    if len(property_names) < 3 or not {"x", "y", "z"}.issubset(property_names):
        raise MapQualityError("PLY vertex properties do not contain x/y/z")
    return _PlyLayout(
        encoding=encoding,
        vertex_count=vertex_count,
        property_names=tuple(property_names),
        property_types=tuple(property_types),
        data_offset=offset,
    )


def _iter_xyz(path: Path, layout: _PlyLayout) -> Iterator[Tuple[float, float, float]]:
    indexes = tuple(layout.property_names.index(name) for name in ("x", "y", "z"))
    with Path(path).open("rb") as stream:
        stream.seek(layout.data_offset)
        if layout.encoding == "ascii":
            for index in range(layout.vertex_count):
                raw = stream.readline()
                if not raw:
                    raise MapQualityError("PLY ended before vertex %d" % index)
                try:
                    fields = raw.decode("ascii").split()
                    values = tuple(float(fields[item]) for item in indexes)
                except (UnicodeDecodeError, ValueError, IndexError) as exc:
                    raise MapQualityError("invalid ASCII PLY vertex %d" % index) from exc
                yield values
            return
        prefix = "<" if layout.encoding == "binary_little_endian" else ">"
        record = struct.Struct(prefix + "".join(_PLY_TYPES[name][0] for name in layout.property_types))
        remaining = layout.vertex_count
        records_per_chunk = max(1, (1024 * 1024) // record.size)
        while remaining:
            count = min(remaining, records_per_chunk)
            payload = stream.read(count * record.size)
            if len(payload) != count * record.size:
                raise MapQualityError("binary PLY vertex payload is truncated")
            for values in record.iter_unpack(payload):
                yield tuple(float(values[item]) for item in indexes)
            remaining -= count


def _percentile(sorted_values: Sequence[float], fraction: float) -> float:
    if not sorted_values:
        return 0.0
    position = fraction * (len(sorted_values) - 1)
    left = int(math.floor(position))
    right = int(math.ceil(position))
    if left == right:
        return float(sorted_values[left])
    weight = position - left
    return float(sorted_values[left] * (1.0 - weight) + sorted_values[right] * weight)


def _solve_three(matrix: Sequence[Sequence[float]], vector: Sequence[float]) -> Optional[Tuple[float, float, float]]:
    augmented = [list(row) + [float(value)] for row, value in zip(matrix, vector)]
    for column in range(3):
        pivot = max(range(column, 3), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1.0e-10:
            return None
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]
        scale = augmented[column][column]
        augmented[column] = [value / scale for value in augmented[column]]
        for row in range(3):
            if row == column:
                continue
            factor = augmented[row][column]
            augmented[row] = [
                left - factor * right
                for left, right in zip(augmented[row], augmented[column])
            ]
    return tuple(augmented[index][3] for index in range(3))


def _ground_tilt(ground: Mapping[Tuple[int, int], Tuple[float, float, float]], minimum: int) -> Optional[Dict[str, Any]]:
    if len(ground) < minimum:
        return None
    z_values = sorted(value[2] for value in ground.values())
    center = statistics.median(z_values)
    selected = [value for value in ground.values() if center - 0.40 <= value[2] <= center + 0.40]
    if len(selected) < minimum:
        return None
    sx = sum(value[0] for value in selected)
    sy = sum(value[1] for value in selected)
    sz = sum(value[2] for value in selected)
    sxx = sum(value[0] * value[0] for value in selected)
    syy = sum(value[1] * value[1] for value in selected)
    sxy = sum(value[0] * value[1] for value in selected)
    sxz = sum(value[0] * value[2] for value in selected)
    syz = sum(value[1] * value[2] for value in selected)
    count = float(len(selected))
    solved = _solve_three(
        ((sxx, sxy, sx), (sxy, syy, sy), (sx, sy, count)),
        (sxz, syz, sz),
    )
    if solved is None:
        return None
    a, b, c = solved
    residuals = sorted(abs((a * x + b * y + c) - z) for x, y, z in selected)
    return {
        "sampleCount": len(selected),
        "tiltDeg": round(math.degrees(math.atan(math.sqrt(a * a + b * b))), 4),
        "residualP50M": round(_percentile(residuals, 0.50), 4),
        "residualP95M": round(_percentile(residuals, 0.95), 4),
        "plane": [round(a, 8), round(b, 8), round(c, 8)],
    }


def _chunk(kind: bytes, payload: bytes) -> bytes:
    return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", binascii.crc32(kind + payload) & 0xFFFFFFFF)


def _write_rgb_png(path: Path, width: int, height: int, rows: Iterable[bytes]) -> None:
    compressor = zlib.compressobj(level=9)
    payload = bytearray()
    row_count = 0
    for row in rows:
        if len(row) != width * 3:
            raise MapQualityError("diagnostic image row has an invalid width")
        payload.extend(compressor.compress(b"\x00" + row))
        row_count += 1
    if row_count != height:
        raise MapQualityError("diagnostic image has an invalid height")
    payload.extend(compressor.flush())
    png = b"\x89PNG\r\n\x1a\n"
    png += _chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
    png += _chunk(b"IDAT", bytes(payload))
    png += _chunk(b"IEND", b"")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png)


def _trajectory(path: Path) -> Tuple[List[Tuple[float, float, float]], Dict[str, Any]]:
    """Read GLIM's TUM trajectory for a map-frame diagnostic overlay."""

    source = Path(path)
    if source.is_symlink() or not source.is_file():
        raise MapQualityError("GLIM trajectory is unavailable")
    points: List[Tuple[float, float, float]] = []
    timestamps: List[float] = []
    for line_number, raw in enumerate(source.read_text(encoding="utf-8").splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        if len(fields) != 8:
            raise MapQualityError(
                "GLIM trajectory line %d is not a TUM pose" % line_number
            )
        try:
            values = tuple(float(value) for value in fields)
        except ValueError as exc:
            raise MapQualityError(
                "GLIM trajectory line %d contains a non-number" % line_number
            ) from exc
        if not all(math.isfinite(value) for value in values):
            raise MapQualityError(
                "GLIM trajectory line %d contains a non-finite value" % line_number
            )
        if timestamps and values[0] <= timestamps[-1]:
            raise MapQualityError("GLIM trajectory timestamps are not increasing")
        timestamps.append(values[0])
        points.append((values[1], values[2], values[3]))
    if len(points) < 2:
        raise MapQualityError("GLIM trajectory contains fewer than two poses")
    distance = sum(
        math.sqrt(sum((right[index] - left[index]) ** 2 for index in range(3)))
        for left, right in zip(points[:-1], points[1:])
    )
    return points, {
        "path": str(source.resolve()),
        "sha256": _sha256_file(source),
        "poseCount": len(points),
        "durationS": round(timestamps[-1] - timestamps[0], 4),
        "distanceM": round(distance, 4),
        "start": list(points[0]),
        "end": list(points[-1]),
    }


def _paint_disc(pixels: bytearray, size: int, x: int, y: int, color: Tuple[int, int, int], radius: int) -> None:
    for py in range(max(0, y - radius), min(size, y + radius + 1)):
        for px in range(max(0, x - radius), min(size, x + radius + 1)):
            if (px - x) ** 2 + (py - y) ** 2 <= radius * radius:
                offset = (py * size + px) * 3
                pixels[offset : offset + 3] = bytes(color)


def _paint_line(
    pixels: bytearray,
    size: int,
    start: Tuple[int, int],
    end: Tuple[int, int],
    color: Tuple[int, int, int],
) -> None:
    x0, y0 = start
    x1, y1 = end
    dx = abs(x1 - x0)
    sx = 1 if x0 < x1 else -1
    dy = -abs(y1 - y0)
    sy = 1 if y0 < y1 else -1
    error = dx + dy
    while True:
        _paint_disc(pixels, size, x0, y0, color, 1)
        if x0 == x1 and y0 == y1:
            break
        doubled = 2 * error
        if doubled >= dy:
            error += dy
            x0 += sx
        if doubled <= dx:
            error += dx
            y0 += sy


def _render_trajectory_overlay(
    path: Path,
    density: Sequence[int],
    trajectory: Sequence[Tuple[float, float, float]],
    bounds: Tuple[float, float, float, float],
    size: int,
) -> None:
    maximum = max(density) if density else 0
    pixels = bytearray(
        channel
        for value in density
        for channel in tuple(max(0, item // 3) for item in _density_color(value, maximum))
    )
    minimum_u, maximum_u, minimum_v, maximum_v = bounds
    projected = [
        (
            _pixel(point[0], minimum_u, maximum_u, size),
            size - 1 - _pixel(point[1], minimum_v, maximum_v, size),
        )
        for point in trajectory
    ]
    for start, end in zip(projected[:-1], projected[1:]):
        _paint_line(pixels, size, start, end, (255, 210, 45))
    _paint_disc(pixels, size, *projected[0], (50, 230, 110), 4)
    _paint_disc(pixels, size, *projected[-1], (255, 70, 80), 4)
    _write_rgb_png(
        path,
        size,
        size,
        (bytes(pixels[row * size * 3 : (row + 1) * size * 3]) for row in range(size)),
    )


def _density_color(value: int, maximum: int) -> Tuple[int, int, int]:
    if value <= 0:
        return (7, 12, 22)
    normalized = math.log1p(value) / max(math.log1p(maximum), 1.0)
    return (
        int(25 + 225 * min(1.0, normalized * 1.6)),
        int(55 + 190 * math.sqrt(normalized)),
        int(115 + 120 * (1.0 - normalized)),
    )


def _height_color(value: float, minimum: float, maximum: float) -> Tuple[int, int, int]:
    if not math.isfinite(value):
        return (7, 12, 22)
    normalized = 0.5 if maximum <= minimum else min(1.0, max(0.0, (value - minimum) / (maximum - minimum)))
    return (
        int(30 + 225 * normalized),
        int(70 + 170 * (1.0 - abs(2.0 * normalized - 1.0))),
        int(230 - 190 * normalized),
    )


def _projection_bounds(bounds: Mapping[str, Sequence[float]], kind: str) -> Tuple[float, float, float, float]:
    minimum = bounds["min"]
    maximum = bounds["max"]
    corners = [
        (x, y, z)
        for x in (minimum[0], maximum[0])
        for y in (minimum[1], maximum[1])
        for z in (minimum[2], maximum[2])
    ]
    projected = [_project(point, kind) for point in corners]
    u_values = [value[0] for value in projected]
    v_values = [value[1] for value in projected]
    return min(u_values), max(u_values), min(v_values), max(v_values)


def _project(point: Sequence[float], kind: str) -> Tuple[float, float]:
    x, y, z = point
    if kind == "top":
        return x, y
    if kind == "front":
        return x, z
    if kind == "side":
        return y, z
    if kind == "isometric":
        return 0.70710678 * (x - y), 0.40824829 * (x + y) + 0.81649658 * z
    raise MapQualityError("unknown diagnostic projection")


def _pixel(value: float, minimum: float, maximum: float, size: int) -> int:
    if maximum <= minimum:
        return size // 2
    return min(size - 1, max(0, int((value - minimum) * (size - 1) / (maximum - minimum))))


def _render_diagnostics(
    source: Path,
    layout: _PlyLayout,
    bounds: Mapping[str, Sequence[float]],
    output: Path,
    size: int,
    trajectory: Optional[Sequence[Tuple[float, float, float]]] = None,
) -> Dict[str, Dict[str, Any]]:
    kinds = ("top", "front", "side", "isometric")
    projections = {kind: _projection_bounds(bounds, kind) for kind in kinds}
    density = {kind: array("I", [0]) * (size * size) for kind in kinds}
    top_height = array("d", [float("nan")]) * (size * size)
    for point in _iter_xyz(source, layout):
        if not all(math.isfinite(value) for value in point):
            continue
        for kind in kinds:
            u, v = _project(point, kind)
            minimum_u, maximum_u, minimum_v, maximum_v = projections[kind]
            px = _pixel(u, minimum_u, maximum_u, size)
            py = size - 1 - _pixel(v, minimum_v, maximum_v, size)
            index = py * size + px
            density[kind][index] += 1
            if kind == "top" and (not math.isfinite(top_height[index]) or point[2] > top_height[index]):
                top_height[index] = point[2]

    images: Dict[str, Dict[str, Any]] = {}
    z_min, z_max = float(bounds["min"][2]), float(bounds["max"][2])
    height_path = output / "top_height.png"
    _write_rgb_png(
        height_path,
        size,
        size,
        (
            bytes(channel for x in range(size) for channel in _height_color(top_height[y * size + x], z_min, z_max))
            for y in range(size)
        ),
    )
    images["topHeight"] = {"path": height_path.name, "sha256": _sha256_file(height_path)}
    for kind in kinds:
        name = "top_density.png" if kind == "top" else "%s.png" % kind
        image_path = output / name
        maximum = max(density[kind]) if density[kind] else 0
        _write_rgb_png(
            image_path,
            size,
            size,
            (
                bytes(channel for x in range(size) for channel in _density_color(density[kind][y * size + x], maximum))
                for y in range(size)
            ),
        )
        images[kind + "Density"] = {
            "path": image_path.name,
            "sha256": _sha256_file(image_path),
            "maximumPointsPerPixel": int(maximum),
        }
    if trajectory is not None:
        trajectory_path = output / "trajectory_top.png"
        _render_trajectory_overlay(
            trajectory_path,
            density["top"],
            trajectory,
            projections["top"],
            size,
        )
        images["trajectoryTop"] = {
            "path": trajectory_path.name,
            "sha256": _sha256_file(trajectory_path),
            "startColor": "#32e66e",
            "endColor": "#ff4650",
            "pathColor": "#ffd22d",
        }
    return images


def _write_html(path: Path, result: Mapping[str, Any], metrics: Mapping[str, Any]) -> None:
    images = metrics.get("diagnosticImages", {})
    cards = "".join(
        '<figure><img src="images/%s" alt="%s"><figcaption>%s</figcaption></figure>'
        % (html.escape(str(record["path"])), html.escape(name), html.escape(name))
        for name, record in images.items()
    )
    failures = "".join("<li>%s</li>" % html.escape(str(value)) for value in result.get("failureCodes", [])) or "<li>无</li>"
    document = """<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<title>Go2 地图工厂质量报告</title><style>
body{font-family:system-ui,sans-serif;background:#0b1220;color:#e7edf7;margin:0;padding:28px}h1{margin-top:0}
.status{display:inline-block;padding:6px 12px;border-radius:99px;background:#24344d}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(320px,1fr));gap:18px}
figure{margin:0;background:#111d30;padding:12px;border-radius:10px}img{width:100%%;aspect-ratio:1;object-fit:contain;background:#070c14}figcaption{padding-top:8px}pre{white-space:pre-wrap;background:#111d30;padding:14px;border-radius:10px}
</style></head><body><h1>Go2 地图工厂质量报告</h1><p class="status">%s</p><h2>失败门禁</h2><ul>%s</ul><h2>固定视角</h2><div class="grid">%s</div><h2>结构化指标</h2><pre>%s</pre></body></html>""" % (
        html.escape(str(result.get("state"))),
        failures,
        cards,
        html.escape(json.dumps(metrics, ensure_ascii=False, sort_keys=True, indent=2)),
    )
    path.write_text(document, encoding="utf-8")


def build_map_quality_bundle(
    source_ply: Path,
    output_root: Path,
    *,
    policy: Optional[MapQualityPolicy] = None,
    trajectory_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """Analyze one canonical map PLY and write a self-contained QA bundle."""

    policy = policy or MapQualityPolicy()
    source = Path(source_ply).resolve()
    output = Path(output_root)
    if output.exists() or output.is_symlink():
        raise MapQualityError("map quality output already exists")
    output.mkdir(parents=True)
    images_root = output / "images"
    images_root.mkdir()
    layout = _read_layout(source)
    finite_count = 0
    nonfinite_count = 0
    minimum = [float("inf")] * 3
    maximum = [float("-inf")] * 3
    for point in _iter_xyz(source, layout):
        if not all(math.isfinite(value) for value in point):
            nonfinite_count += 1
            continue
        finite_count += 1
        for index in range(3):
            minimum[index] = min(minimum[index], point[index])
            maximum[index] = max(maximum[index], point[index])
    if finite_count < 1:
        raise MapQualityError("map contains no finite points")
    bounds = {"min": minimum, "max": maximum}
    resolution = policy.density_grid_resolution_m
    cells: Dict[Tuple[int, int], int] = {}
    ground: Dict[Tuple[int, int], Tuple[float, float, float]] = {}
    for x, y, z in _iter_xyz(source, layout):
        if not all(math.isfinite(value) for value in (x, y, z)):
            continue
        key = (int(math.floor(x / resolution)), int(math.floor(y / resolution)))
        cells[key] = cells.get(key, 0) + 1
        previous = ground.get(key)
        if previous is None or z < previous[2]:
            ground[key] = (x, y, z)
    counts = sorted(float(value) for value in cells.values())
    ground_fit = _ground_tilt(ground, policy.minimum_ground_cells)
    trajectory_points = None
    trajectory_metrics = None
    if trajectory_path is not None:
        trajectory_points, trajectory_metrics = _trajectory(trajectory_path)
    images = _render_diagnostics(
        source,
        layout,
        bounds,
        images_root,
        policy.image_size_px,
        trajectory=trajectory_points,
    )
    finite_fraction = finite_count / float(layout.vertex_count)
    spans = [maximum[index] - minimum[index] for index in range(3)]
    horizontal_span = max(spans[0], spans[1])
    metrics: Dict[str, Any] = {
        "schema": "go2.map_geometry_metrics.v1",
        "sourcePly": str(source),
        "sourcePlySha256": _sha256_file(source),
        "sourceBytes": source.stat().st_size,
        "plyEncoding": layout.encoding,
        "declaredVertexCount": layout.vertex_count,
        "finiteVertexCount": finite_count,
        "nonFiniteVertexCount": nonfinite_count,
        "finiteFraction": round(finite_fraction, 8),
        "bounds": bounds,
        "spanM": spans,
        "horizontalSpanM": horizontal_span,
        "density": {
            "gridResolutionM": resolution,
            "occupiedCellCount": len(cells),
            "occupiedAreaM2": round(len(cells) * resolution * resolution, 4),
            "pointsPerOccupiedCellP05": round(_percentile(counts, 0.05), 3),
            "pointsPerOccupiedCellP50": round(_percentile(counts, 0.50), 3),
            "pointsPerOccupiedCellP95": round(_percentile(counts, 0.95), 3),
        },
        "groundPlaneEstimate": ground_fit,
        "trajectory": trajectory_metrics,
        "diagnosticImages": images,
    }
    failures: List[str] = []
    warnings: List[str] = []
    if layout.vertex_count < policy.minimum_vertex_count:
        failures.append("MAP_VERTEX_COUNT_TOO_LOW")
    if finite_fraction < policy.minimum_finite_fraction:
        failures.append("MAP_NONFINITE_FRACTION_TOO_HIGH")
    if horizontal_span < policy.minimum_horizontal_span_m:
        failures.append("MAP_HORIZONTAL_SPAN_TOO_SMALL")
    if len(cells) < policy.minimum_occupied_cells:
        failures.append("MAP_OCCUPIED_CELLS_TOO_FEW")
    if _percentile(counts, 0.50) < policy.minimum_median_points_per_cell:
        failures.append("MAP_MEDIAN_CELL_DENSITY_TOO_LOW")
    if ground_fit is None:
        warnings.append("GROUND_PLANE_NOT_OBSERVABLE")
    elif float(ground_fit["tiltDeg"]) > policy.maximum_ground_tilt_deg:
        failures.append("MAP_GROUND_TILT_TOO_HIGH")
    state = "failed" if failures else ("warning" if warnings else "passed")
    result: Dict[str, Any] = {
        "schema": "go2.map_geometry_quality.v1",
        "createdAt": time.time(),
        "state": state,
        "geometryEligible": not failures,
        "productionEligible": False,
        "failureCodes": failures,
        "warningCodes": warnings,
        "policy": asdict(policy),
        "metricsSha256": "",
    }
    _atomic_json(output / "metrics.json", metrics)
    result["metricsSha256"] = _sha256_file(output / "metrics.json")
    _atomic_json(output / "result.json", result)
    _write_html(output / "report.html", result, metrics)
    manifest = {
        "schema": "go2.map_quality_bundle.v1",
        "result": "result.json",
        "metrics": "metrics.json",
        "report": "report.html",
        "files": {
            path.relative_to(output).as_posix(): _sha256_file(path)
            for path in sorted(output.rglob("*"))
            if path.is_file()
        },
    }
    _atomic_json(output / "manifest.json", manifest)
    return {**result, "path": str(output), "manifestSha256": _sha256_file(output / "manifest.json")}
