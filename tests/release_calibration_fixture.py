import json
from pathlib import Path

from tests.mount_calibration_fixture import validated_mount_dict


ROOT = Path(__file__).resolve().parents[1]
CONTRACT_PATH = ROOT / "src" / "go2_site_ops" / "config" / "coordinate_contract.json"
INTERNAL_PATH = (
    ROOT
    / "services"
    / "go2_mapping_pipeline"
    / "config"
    / "mid360_internal_calibration.json"
)


def write_release_calibration_bundle(
    root: Path,
    *,
    robot_id: str = "go2-001",
    sensor_id: str = "mid360-001",
):
    from go2_site_ops.coordinate_contract import CoordinateContract
    from go2_site_ops.release_calibration import ReleaseCalibrationBundle

    contract = CoordinateContract.load(CONTRACT_PATH)
    mount_path = Path(root) / "mount-calibration.json"
    mount_path.write_text(
        json.dumps(
            validated_mount_dict(
                calibration_id="%s-%s-test" % (robot_id, sensor_id),
                contract_id=contract.contract_id,
                contract_sha256=contract.digest,
                robot_id=robot_id,
                sensor_id=sensor_id,
                rotation=(0.0, 0.2923717047, 0.0, 0.9563047560),
            )
        ),
        encoding="utf-8",
    )
    bundle = ReleaseCalibrationBundle.load(
        coordinate_contract_path=CONTRACT_PATH,
        mount_calibration_path=mount_path,
        sensor_internal_calibration_path=INTERNAL_PATH,
        robot_id=robot_id,
        sensor_id=sensor_id,
    )
    bundle_path = Path(root) / "release-calibration-bundle.json"
    bundle_path.write_text(json.dumps(bundle.to_dict()), encoding="utf-8")
    return bundle, bundle_path
