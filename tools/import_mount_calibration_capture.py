#!/usr/bin/env python3
"""Import a sealed passive capture into the Site Console campaign."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = REPO_ROOT / "services" / "go2_mapping_pipeline"
if str(PIPELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(PIPELINE_ROOT))

from go2_mapping_pipeline.mount_calibration_campaign import (  # noqa: E402
    MountCalibrationCampaignStore,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--campaign-root", type=Path, required=True)
    parser.add_argument("--robot-id", required=True)
    parser.add_argument("--sensor-id", required=True)
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--safety-receipt", type=Path, required=True)
    parser.add_argument("--startup-preflight", type=Path)
    parser.add_argument("--arm-preflight", type=Path)
    parser.add_argument("--operator", required=True)
    args = parser.parse_args()
    store = MountCalibrationCampaignStore(
        args.campaign_root,
        robot_id=args.robot_id,
        sensor_id=args.sensor_id,
    )
    result = store.import_capture(
        capture_path=args.capture,
        safety_receipt_path=args.safety_receipt,
        startup_preflight_path=args.startup_preflight,
        arm_preflight_path=args.arm_preflight,
        operator=args.operator,
    )
    print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
