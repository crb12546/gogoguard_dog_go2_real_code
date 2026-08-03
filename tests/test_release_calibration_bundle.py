import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
if str(SITE_OPS_ROOT) not in sys.path:
    sys.path.insert(0, str(SITE_OPS_ROOT))

from go2_site_ops.coordinate_contract import ContractError  # noqa: E402
from go2_site_ops.release_calibration import ReleaseCalibrationBundle  # noqa: E402
from tests.release_calibration_fixture import (  # noqa: E402
    write_release_calibration_bundle,
)


class ReleaseCalibrationBundleTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.bundle, self.path = write_release_calibration_bundle(self.root)

    def tearDown(self):
        self.temporary.cleanup()

    def test_bundle_is_self_contained_and_content_addressed(self):
        restored = ReleaseCalibrationBundle.from_dict(
            json.loads(self.path.read_text(encoding="utf-8"))
        )
        self.assertEqual(restored.digest, self.bundle.digest)
        self.assertEqual(restored.robot_id, "go2-001")
        self.assertEqual(restored.mount_calibration.state, "validated")

    def test_mount_for_another_robot_cannot_be_relabelled(self):
        payload = self.bundle.to_dict()
        payload["robotId"] = "go2-999"
        payload.pop("bundleSha256")
        with self.assertRaisesRegex(ContractError, "different robot"):
            ReleaseCalibrationBundle.from_dict(payload)

    def test_any_nested_calibration_change_invalidates_bundle_hash(self):
        payload = copy.deepcopy(self.bundle.to_dict())
        payload["mountCalibration"]["transform"]["translation_xyz_m"][0] += 0.01
        with self.assertRaisesRegex(ContractError, "hash does not match"):
            ReleaseCalibrationBundle.from_dict(payload)


if __name__ == "__main__":
    unittest.main()
