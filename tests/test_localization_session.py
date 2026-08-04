import importlib.util
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "manual_route_anchor",
    ROOT / "scripts" / "manual_route_anchor.py",
)
ANCHOR = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ANCHOR)


class LocalizationSessionTest(unittest.TestCase):
    def setUp(self):
        self.session = {
            "boot_id": "boot-a",
            "pid": 123,
            "start_ticks": 456,
            "executable": "/workspace/fastlio_mapping",
        }

    def test_all_four_identity_fields_match(self):
        self.assertTrue(ANCHOR.sessions_equal(self.session, dict(self.session)))

    def test_different_executable_is_a_different_session(self):
        actual = dict(self.session)
        actual["executable"] = "/other/fastlio_mapping"

        self.assertFalse(ANCHOR.sessions_equal(self.session, actual))


if __name__ == "__main__":
    unittest.main()
