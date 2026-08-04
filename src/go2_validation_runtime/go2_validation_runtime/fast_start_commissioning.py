#!/usr/bin/env python3
"""Seal an offline evaluation of one recorded ``startPatrol`` attempt."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import time
import uuid
from pathlib import Path

from .fast_start_core import evaluate_fast_start


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _load_object(path: Path):
    if path.is_symlink() or not path.is_file():
        raise RuntimeError("evidence input must be a regular non-symlink file: %s" % path)
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise RuntimeError("evidence input must contain one JSON object: %s" % path)
    if isinstance(payload.get("data"), str):
        decoded = json.loads(payload["data"])
        if isinstance(decoded, dict):
            return decoded
    return payload


def _command_parts(payload):
    detail = payload.get("detail")
    if not isinstance(detail, dict):
        result = payload.get("result")
        detail = result.get("detail") if isinstance(result, dict) else None
    if not isinstance(detail, dict):
        raise RuntimeError("command result has no detail object")
    timing = detail.get("timing")
    runtime = detail.get("runtime")
    service_result = runtime.get("serviceResult") if isinstance(runtime, dict) else None
    if not isinstance(timing, dict) or not isinstance(service_result, dict):
        raise RuntimeError("command result has no timing or runtime service result")
    return timing, service_result


def _find_attempt(runtime_status, attempt_id):
    for key in ("activeStartAttempt", "lastStartAttempt", "startTiming"):
        candidate = runtime_status.get(key)
        if isinstance(candidate, dict) and candidate.get("attemptId") == attempt_id:
            return candidate
    raise RuntimeError("runtime status does not contain service attempt %s" % attempt_id)


def build_receipt(command_path: Path, status_path: Path, expected: str):
    command_payload = _load_object(command_path)
    runtime_status = _load_object(status_path)
    command_timing, service_result = _command_parts(command_payload)
    service_payload = service_result.get("payload")
    response_timing = (
        service_payload.get("startTiming")
        if isinstance(service_payload, dict)
        else None
    )
    if not isinstance(response_timing, dict) or not response_timing.get("attemptId"):
        raise RuntimeError("service response has no start attempt timing")
    final_timing = _find_attempt(runtime_status, response_timing["attemptId"])
    evaluation = evaluate_fast_start(
        command_timing=command_timing,
        start_timing=final_timing,
        expected=expected,
        service_result=service_result,
    )
    return {
        "schema": "go2.fast_start_commissioning_receipt.v1",
        "receiptId": "fast-start-%s-%s" % (
            time.strftime("%Y%m%dT%H%M%S", time.gmtime()),
            uuid.uuid4().hex[:12],
        ),
        "createdAtEpoch": time.time(),
        "outcome": "passed" if evaluation["passed"] else "failed",
        "expected": expected,
        "sources": {
            "commandResult": {
                "path": str(command_path.absolute()),
                "sha256": _sha256(command_path),
            },
            "runtimeStatus": {
                "path": str(status_path.absolute()),
                "sha256": _sha256(status_path),
            },
        },
        "evaluation": evaluation,
        "startTiming": final_timing,
    }


def _write_sealed(output_dir: Path, receipt):
    output_dir.mkdir(parents=True, exist_ok=True)
    if output_dir.is_symlink() or not output_dir.is_dir():
        raise RuntimeError("output directory must be a real directory")
    name = receipt["receiptId"] + ".json"
    content = (
        json.dumps(receipt, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False)
        + "\n"
    ).encode("utf-8")
    digest = hashlib.sha256(content).hexdigest()
    outputs = (
        (output_dir / name, content),
        (
            output_dir / (name + ".sha256"),
            (digest + "  " + name + "\n").encode("ascii"),
        ),
    )
    for path, payload in outputs:
        descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            with os.fdopen(descriptor, "wb", closefd=False) as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
        finally:
            os.close(descriptor)
        path.chmod(0o444)
    return outputs[0][0], digest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--command-result", required=True, type=Path)
    parser.add_argument("--runtime-status", required=True, type=Path)
    parser.add_argument("--expected", choices=("accepted", "rejected"), required=True)
    parser.add_argument("--output-dir", required=True, type=Path)
    args = parser.parse_args(argv)
    try:
        receipt = build_receipt(
            args.command_result.absolute(),
            args.runtime_status.absolute(),
            args.expected,
        )
        output, digest = _write_sealed(args.output_dir.absolute(), receipt)
    except Exception as exc:  # noqa: BLE001
        parser.error(str(exc))
    print(json.dumps({"receipt": str(output), "sha256": digest}, sort_keys=True))
    return 0 if receipt["evaluation"]["passed"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
