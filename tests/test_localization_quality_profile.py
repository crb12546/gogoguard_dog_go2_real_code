import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS = ROOT / "src" / "go2_site_ops"
if str(SITE_OPS) not in sys.path:
    sys.path.insert(0, str(SITE_OPS))

from go2_site_ops.localization_quality import (  # noqa: E402
    resolve_localization_quality_profile,
)


class LocalizationQualityProfileTest(unittest.TestCase):
    def test_production_profile_is_complete_and_within_orin_budget(self):
        profile = resolve_localization_quality_profile("go2-vgicp-orin-v1")
        parameters = profile.ros_parameters()
        self.assertEqual(parameters["registration.type"], "VGICP")
        self.assertEqual(parameters["registration_threads"], 4)
        self.assertEqual(parameters["local_map.radius_m"], 45.0)
        self.assertEqual(parameters["local_map.refresh_distance_m"], 5.0)
        self.assertGreaterEqual(
            parameters["local_map.radius_m"],
            parameters["max_scan_range"] + 6.0 + 3.0,
        )
        self.assertEqual(parameters["quality.profile_id"], profile.profile_id)
        self.assertEqual(parameters["quality.max_input_age_s"], 0.35)

    def test_unknown_profile_fails_closed(self):
        with self.assertRaisesRegex(ValueError, "unsupported"):
            resolve_localization_quality_profile("go2-unreviewed-v99")


if __name__ == "__main__":
    unittest.main()
