#!/usr/bin/env python3
"""Benchmark the bounded small_gicp initial-search strategy on PCD keyframes.

Historical keyframes share a reconstruction with the target map, so this tool
measures convergence basins and compute cost, not independent field accuracy.
Its output is explicitly non-release evidence.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import tempfile
import time
from pathlib import Path


def read_ascii_pcd_xyz(path, np):
    with Path(path).open("rb") as handle:
        fields = None
        while True:
            line = handle.readline()
            if not line:
                raise ValueError("PCD header has no DATA declaration: %s" % path)
            text = line.decode("ascii", errors="strict").strip()
            if text.startswith("FIELDS "):
                fields = text.split()[1:]
            if text.startswith("DATA "):
                if text != "DATA ascii":
                    raise ValueError("benchmark accepts ASCII PCD only: %s" % path)
                break
        if fields is None or not all(name in fields for name in ("x", "y", "z")):
            raise ValueError("PCD has no x/y/z fields: %s" % path)
        columns = tuple(fields.index(name) for name in ("x", "y", "z"))
        points = np.loadtxt(handle, dtype=np.float64, usecols=columns, ndmin=2)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 100:
        raise ValueError("PCD is too sparse: %s" % path)
    return points


def quaternion_matrix(qx, qy, qz, qw, np):
    quaternion = np.asarray([qw, qx, qy, qz], dtype=np.float64)
    norm = float(np.linalg.norm(quaternion))
    if not math.isfinite(norm) or norm < 1.0e-9:
        raise ValueError("invalid pose quaternion")
    w, x, y, z = quaternion / norm
    return np.asarray(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def load_pose_records(path, np):
    records = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        values = line.split()
        if len(values) < 11:
            raise ValueError("invalid pose record: %s" % line)
        transform = np.eye(4, dtype=np.float64)
        transform[:3, 3] = [float(value) for value in values[2:5]]
        transform[:3, :3] = quaternion_matrix(
            *[float(value) for value in values[5:9]], np=np
        )
        records[values[10]] = {
            "index": int(values[0]),
            "stamp": float(values[1]),
            "transform": transform,
            "filename": values[10],
        }
    if not records:
        raise ValueError("pose file contains no keyframes")
    return records


def accumulated_source(
    requested,
    records,
    keyframes,
    window_s,
    minimum_frames,
    np,
    cache=None,
):
    """Build the same current-frame short submap used by the robot node.

    Historical keyframes are sparser than the live 10 Hz scans, so this is
    still only a convergence proxy.  Keeping the time-window and odometry
    transform semantics equal to the runtime avoids accidentally validating a
    much weaker single-scan algorithm.
    """
    if requested not in records:
        raise ValueError("frame has no pose record: %s" % requested)
    target = records[requested]
    ordered = sorted(records.values(), key=lambda record: record["stamp"])
    selected = [
        record
        for record in ordered
        if target["stamp"] - window_s - 1.0e-9 <= record["stamp"]
        <= target["stamp"] + 1.0e-9
    ]
    # A bag can contain duplicate/out-of-order pose rows.  The runtime clears
    # its accumulation on non-increasing timestamps, so fail closed here too.
    stamps = [record["stamp"] for record in selected]
    if any(second <= first for first, second in zip(stamps, stamps[1:])):
        raise ValueError("non-increasing pose timestamps in accumulation window")
    if len(selected) < minimum_frames:
        return None, selected

    if cache is None:
        cache = {}
    target_from_map = np.linalg.inv(target["transform"])
    transformed = []
    for record in selected:
        filename = record["filename"]
        if filename not in cache:
            cache[filename] = read_ascii_pcd_xyz(Path(keyframes) / filename, np)
        points = cache[filename]
        target_from_source = target_from_map @ record["transform"]
        homogeneous = np.ones((len(points), 4), dtype=np.float64)
        homogeneous[:, :3] = points
        transformed.append((target_from_source @ homogeneous.T).T[:, :3])
    return np.concatenate(transformed, axis=0), selected


def rotation_distance_deg(first, second, np):
    delta = first[:3, :3].T @ second[:3, :3]
    cosine = max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) * 0.5))
    return math.degrees(math.acos(cosine))


def materially_different(first, second, translation_m, rotation_deg, np):
    return (
        float(np.linalg.norm(first[:3, 3] - second[:3, 3])) >= translation_m
        or rotation_distance_deg(first, second, np) >= rotation_deg
    )


def candidate_guesses(
    reference,
    radius_m,
    xy_step_m,
    yaw_step_deg,
    yaw_radius_deg,
    np,
):
    guesses = []
    offset = -radius_m
    while offset <= radius_m + 1.0e-9:
        second = -radius_m
        while second <= radius_m + 1.0e-9:
            if offset * offset + second * second <= radius_m * radius_m + 1.0e-9:
                yaw = -yaw_radius_deg
                while yaw <= yaw_radius_deg + 1.0e-9:
                    # -180 and +180 are the same orientation.  Preserve the
                    # historical 360-degree candidate count without testing
                    # the duplicate endpoint.
                    if yaw_radius_deg >= 180.0 and yaw >= 180.0 - 1.0e-9:
                        break
                    radians = math.radians(yaw)
                    perturbation = np.eye(4, dtype=np.float64)
                    perturbation[:3, :3] = [
                        [math.cos(radians), -math.sin(radians), 0.0],
                        [math.sin(radians), math.cos(radians), 0.0],
                        [0.0, 0.0, 1.0],
                    ]
                    guess = reference.copy()
                    guess[:3, :3] = perturbation[:3, :3] @ reference[:3, :3]
                    guess[0, 3] = reference[0, 3] + offset
                    guess[1, 3] = reference[1, 3] + second
                    guesses.append(guess)
                    yaw += yaw_step_deg
            second += xy_step_m
        offset += xy_step_m
    return guesses


def result_score(
    result,
    source_points,
    *,
    require_converged=True,
    minimum_inlier_ratio=0.0,
):
    error = float(result.error)
    inliers = int(result.num_inliers)
    ratio = min(1.0, inliers / float(max(1, source_points)))
    if (
        (require_converged and not result.converged)
        or not math.isfinite(error)
        or inliers < 1
        or ratio < minimum_inlier_ratio
    ):
        return float("inf")
    return error / float(inliers) + 0.25 * (1.0 - ratio)


def result_record(result, score, reference, elapsed_s, np):
    transform = np.asarray(result.T_target_source, dtype=np.float64)
    eigenvalues = np.linalg.eigvalsh(np.asarray(result.H, dtype=np.float64))
    positive_minimum = max(0.0, float(eigenvalues.min()))
    condition = (
        float(eigenvalues.max()) / positive_minimum
        if positive_minimum > 0.0
        else None
    )
    return {
        "converged": bool(result.converged),
        "iterations": int(result.iterations),
        "numInliers": int(result.num_inliers),
        "rankingScore": score if math.isfinite(score) else None,
        "translationErrorM": float(np.linalg.norm(transform[:3, 3] - reference[:3, 3])),
        "rotationErrorDeg": rotation_distance_deg(transform, reference, np),
        "hessianMinEigenvalue": positive_minimum,
        "hessianCondition": condition,
        "elapsedS": elapsed_s,
        "transform": transform.tolist(),
    }


def build_voxel_map(points, leaf_m, voxel_m, threads, small_gicp):
    processed, _tree = small_gicp.preprocess_points(
        points,
        downsampling_resolution=leaf_m,
        num_neighbors=20,
        num_threads=threads,
    )
    voxel_map = small_gicp.GaussianVoxelMap(voxel_m)
    voxel_map.insert(processed)
    return voxel_map, len(processed)


def benchmark_keyframe(
    *,
    source_points,
    reference,
    screening_map,
    fine_map,
    args,
    np,
    small_gicp,
):
    coarse_source, _ = small_gicp.preprocess_points(
        source_points, args.coarse_scan_leaf, 20, args.threads
    )
    fine_source, _ = small_gicp.preprocess_points(
        source_points, args.tracking_scan_leaf, 20, args.threads
    )
    guesses = candidate_guesses(
        reference,
        args.radius,
        args.xy_step,
        args.yaw_step_deg,
        args.yaw_radius_deg,
        np,
    )
    search_started = time.perf_counter()
    screened = []
    for guess in guesses:
        result = small_gicp.align(
            screening_map,
            coarse_source,
            guess,
            max_correspondence_distance=args.coarse_correspondence,
            num_threads=args.threads,
            max_iterations=args.screening_iterations,
        )
        # Screening is a bounded proposal stage, not an acceptance gate.  A
        # useful seed can be close to the correct basin without small_gicp
        # declaring convergence in five iterations.  Keep only proposals with
        # real geometric support; full refinement and the final quality gate
        # still require convergence.
        screened.append(
            (
                result_score(
                    result,
                    len(coarse_source),
                    require_converged=False,
                    minimum_inlier_ratio=args.screening_min_inlier_ratio,
                ),
                result,
            )
        )
    screened.sort(key=lambda item: item[0])

    seeds = []
    for score, result in screened:
        if not math.isfinite(score):
            break
        transform = np.asarray(result.T_target_source, dtype=np.float64)
        if all(
            materially_different(
                transform,
                existing,
                args.ambiguity_translation,
                args.ambiguity_rotation_deg,
                np,
            )
            for existing in seeds
        ):
            seeds.append(transform)
        if len(seeds) >= args.max_refine_candidates:
            break
    refined = []
    for seed in seeds:
        result = small_gicp.align(
            screening_map,
            coarse_source,
            seed,
            max_correspondence_distance=args.coarse_correspondence,
            num_threads=args.threads,
            max_iterations=args.refine_iterations,
        )
        refined.append((result_score(result, len(coarse_source)), result))
    refined.sort(key=lambda item: item[0])
    if not refined or not math.isfinite(refined[0][0]):
        return {
            "candidateCount": len(guesses),
            "refinedCandidateCount": len(refined),
            "ambiguous": False,
            "initializationTimeS": time.perf_counter() - search_started,
            "accepted": False,
            "reason": "no_converged_candidate",
        }

    best_score, best = refined[0]
    best_transform = np.asarray(best.T_target_source, dtype=np.float64)
    ambiguous = any(
        materially_different(
            best_transform,
            np.asarray(candidate.T_target_source, dtype=np.float64),
            args.ambiguity_translation,
            args.ambiguity_rotation_deg,
            np,
        )
        and score <= best_score * args.ambiguity_ratio
        for score, candidate in refined[1:]
    )
    fine_started = time.perf_counter()
    final = small_gicp.align(
        fine_map,
        fine_source,
        best_transform,
        max_correspondence_distance=args.tracking_correspondence,
        num_threads=args.threads,
        max_iterations=args.tracking_iterations,
    )
    fine_elapsed = time.perf_counter() - fine_started
    final_score = result_score(final, len(fine_source))
    record = result_record(
        final,
        final_score,
        reference,
        fine_elapsed,
        np,
    )
    record.update(
        {
            "candidateCount": len(guesses),
            "refinedCandidateCount": len(refined),
            "ambiguous": ambiguous,
            "initializationTimeS": time.perf_counter() - search_started,
            "accepted": bool(final.converged) and not ambiguous,
            "reason": "accepted" if final.converged and not ambiguous else (
                "ambiguous" if ambiguous else "fine_registration_failed"
            ),
        }
    )
    return record


def atomic_json(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=".%s." % path.name, dir=str(path.parent))
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def parser():
    value = argparse.ArgumentParser(description=__doc__)
    value.add_argument("--map", type=Path, required=True)
    value.add_argument("--keyframes", type=Path, required=True)
    value.add_argument("--poses", type=Path, required=True)
    value.add_argument("--frame", action="append", required=True)
    value.add_argument("--output", type=Path, required=True)
    value.add_argument("--radius", type=float, default=5.0)
    value.add_argument("--xy-step", type=float, default=2.5)
    value.add_argument("--yaw-step-deg", type=float, default=30.0)
    value.add_argument("--yaw-radius-deg", type=float, default=180.0)
    value.add_argument("--threads", type=int, default=4)
    value.add_argument("--coarse-map-leaf", type=float, default=0.8)
    value.add_argument("--coarse-scan-leaf", type=float, default=0.7)
    value.add_argument("--tracking-map-leaf", type=float, default=0.3)
    value.add_argument("--tracking-scan-leaf", type=float, default=0.25)
    value.add_argument("--screening-voxel", type=float, default=1.2)
    value.add_argument("--tracking-voxel", type=float, default=0.6)
    value.add_argument("--coarse-correspondence", type=float, default=3.0)
    value.add_argument("--tracking-correspondence", type=float, default=1.2)
    value.add_argument("--screening-iterations", type=int, default=5)
    value.add_argument("--screening-min-inlier-ratio", type=float, default=0.05)
    value.add_argument("--refine-iterations", type=int, default=15)
    value.add_argument("--tracking-iterations", type=int, default=30)
    value.add_argument("--max-refine-candidates", type=int, default=8)
    value.add_argument("--accumulation-window-s", type=float, default=2.5)
    value.add_argument("--min-accumulation-frames", type=int, default=3)
    value.add_argument("--ambiguity-ratio", type=float, default=1.12)
    value.add_argument("--ambiguity-translation", type=float, default=1.0)
    value.add_argument("--ambiguity-rotation-deg", type=float, default=20.0)
    return value


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        import numpy as np
        import small_gicp
    except ImportError as exc:
        raise SystemExit(
            "numpy and small_gicp 1.0.0 are required in the benchmark environment: %s"
            % exc
        )
    for name in (
        "radius",
        "xy_step",
        "yaw_step_deg",
        "coarse_map_leaf",
        "coarse_scan_leaf",
        "tracking_map_leaf",
        "tracking_scan_leaf",
    ):
        if float(getattr(args, name)) <= 0.0:
            raise SystemExit("%s must be positive" % name)
    if args.threads < 1 or args.max_refine_candidates < 2:
        raise SystemExit("threads/refine candidate count is invalid")
    if not 0.0 < args.yaw_radius_deg <= 180.0:
        raise SystemExit("yaw radius must be between 0 and 180 degrees")
    if args.accumulation_window_s <= 0.0 or args.min_accumulation_frames < 2:
        raise SystemExit("accumulation window/frame count is invalid")
    if not 0.0 < args.screening_min_inlier_ratio <= 1.0:
        raise SystemExit("screening minimum inlier ratio is invalid")

    target = read_ascii_pcd_xyz(args.map, np)
    poses = load_pose_records(args.poses, np)
    map_started = time.perf_counter()
    screening_map, screening_points = build_voxel_map(
        target,
        args.coarse_map_leaf,
        args.screening_voxel,
        args.threads,
        small_gicp,
    )
    fine_map, fine_points = build_voxel_map(
        target,
        args.tracking_map_leaf,
        args.tracking_voxel,
        args.threads,
        small_gicp,
    )
    map_preparation_s = time.perf_counter() - map_started
    scenarios = []
    source_cache = {}
    for requested in args.frame:
        filename = requested if requested.endswith(".pcd") else "%s.pcd" % requested
        if filename not in poses:
            raise SystemExit("frame has no pose record: %s" % filename)
        source, source_records = accumulated_source(
            filename,
            poses,
            args.keyframes,
            args.accumulation_window_s,
            args.min_accumulation_frames,
            np,
            cache=source_cache,
        )
        if source is None:
            scenarios.append(
                {
                    "frame": filename,
                    "sourceFrameCount": len(source_records),
                    "sourceFrames": [record["filename"] for record in source_records],
                    "rawPointCount": 0,
                    "candidateCount": 0,
                    "refinedCandidateCount": 0,
                    "ambiguous": False,
                    "initializationTimeS": 0.0,
                    "accepted": False,
                    "reason": "insufficient_accumulated_frames",
                }
            )
            continue
        result = benchmark_keyframe(
            source_points=source,
            reference=poses[filename]["transform"],
            screening_map=screening_map,
            fine_map=fine_map,
            args=args,
            np=np,
            small_gicp=small_gicp,
        )
        result["frame"] = filename
        result["rawPointCount"] = len(source)
        result["sourceFrameCount"] = len(source_records)
        result["sourceFrames"] = [record["filename"] for record in source_records]
        scenarios.append(result)
    payload = {
        "schema": "go2.localization_benchmark.v1",
        "createdAt": time.time(),
        "sourceKind": "historical_self_map_accumulated_keyframes",
        "releaseEvidence": False,
        "limitations": [
            "keyframes contributed to the target reconstruction",
            "pose records are internal reconstruction references, not surveyed truth",
            "this host timing does not represent Jetson Orin timing",
            "historical geometry predates the replacement gravity-aligned frame contract",
            "historical keyframes are sparser than the live 10 Hz accumulation window",
        ],
        "inputs": {
            "map": str(args.map.resolve()),
            "keyframes": str(args.keyframes.resolve()),
            "poses": str(args.poses.resolve()),
            "mapRawPointCount": len(target),
            "screeningMapPointCount": screening_points,
            "trackingMapPointCount": fine_points,
        },
        "configuration": {
            key: value
            for key, value in vars(args).items()
            if key not in {"map", "keyframes", "poses", "output", "frame"}
        },
        "mapPreparationTimeS": map_preparation_s,
        "scenarios": scenarios,
    }
    atomic_json(args.output, payload)
    print(json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
