import copy
import json
import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
if str(SITE_OPS_ROOT) not in sys.path:
    sys.path.insert(0, str(SITE_OPS_ROOT))

from go2_site_ops.calibration import MountCalibration  # noqa: E402
from go2_site_ops.coordinate_contract import (  # noqa: E402
    ContractError,
    CoordinateContract,
)


CALIBRATION_PATH = SITE_OPS_ROOT / "config" / "go2-u2-mid360.json"
CONTRACT_PATH = SITE_OPS_ROOT / "config" / "coordinate_contract.json"


class FixedMountCalibrationTest(unittest.TestCase):
    def test_repository_fixed_mount_is_production_loadable(self):
        calibration = MountCalibration.load(CALIBRATION_PATH, require_validated=True)
        contract = CoordinateContract.load(CONTRACT_PATH)
        calibration.assert_compatible(
            contract,
            robot_id="LLYJ0001",
            sensor_id="ARMCP1U0038561",
            require_validated=True,
        )
        self.assertEqual(calibration.transform.translation_xyz_m, (0.235, 0.0, 0.125))
        self.assertAlmostEqual(calibration.raw["quality"]["pitch_estimate_deg"], 32.242667)

    def test_fixed_mount_rejects_roll_or_yaw(self):
        payload = json.loads(CALIBRATION_PATH.read_text(encoding="utf-8"))
        payload["transform"]["rotation_xyzw"][0] = 0.01
        with self.assertRaisesRegex(ContractError, "pitch only"):
            MountCalibration.from_dict(payload, require_validated=True)

    def test_fixed_mount_rejects_changed_coordinate_identity(self):
        payload = copy.deepcopy(
            json.loads(CALIBRATION_PATH.read_text(encoding="utf-8"))
        )
        payload["coordinate_contract_sha256"] = "0" * 64
        calibration = MountCalibration.from_dict(payload, require_validated=True)
        with self.assertRaisesRegex(ContractError, "contract hash"):
            calibration.assert_compatible(
                CoordinateContract.load(CONTRACT_PATH),
                robot_id="LLYJ0001",
                sensor_id="ARMCP1U0038561",
            )


if __name__ == "__main__":
    unittest.main()
