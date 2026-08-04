import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class CameraBackendContractTests(unittest.TestCase):
    def test_z1pro_is_the_commissioned_default(self):
        camera_env = (ROOT / "config" / "camera.env").read_text(encoding="utf-8")
        capture = (ROOT / "scripts" / "go2_camera_capture.sh").read_text(
            encoding="utf-8"
        )
        preset = (ROOT / "scripts" / "go2_camera_preset.sh").read_text(
            encoding="utf-8"
        )
        upload = (ROOT / "scripts" / "go2_camera_upload_segment.sh").read_text(
            encoding="utf-8"
        )

        self.assertIn("GO2_CAMERA_SOURCE=z1pro", camera_env)
        self.assertIn("CAMERA_SOURCE=${GO2_CAMERA_SOURCE:-z1pro}", capture)
        self.assertIn("CAMERA_SOURCE=${GO2_CAMERA_SOURCE:-z1pro}", preset)
        self.assertIn("source_name=${GO2_CAMERA_SOURCE:-z1pro}", upload)

    def test_shared_output_and_clock_overrides_reach_z1pro_helper(self):
        capture = (ROOT / "scripts" / "go2_camera_capture.sh").read_text(
            encoding="utf-8"
        )

        self.assertIn('export Z1PRO_OUT_DIR="$OUT_DIR"', capture)
        self.assertIn(
            'export Z1PRO_WAIT_VALID_TIME="${GO2_CAMERA_WAIT_VALID_TIME:-',
            capture,
        )

    def test_z1pro_segment_clock_starts_after_pipeline_is_playing(self):
        z1pro = (ROOT / "scripts" / "z1pro_capture.sh").read_text(
            encoding="utf-8"
        )

        ready_gate = z1pro.index('new-state=(GstState)GST_STATE_PLAYING')
        segment_sleep = z1pro.index('sleep "$SEGMENT_SECONDS"')
        self.assertLess(ready_gate, segment_sleep)
        self.assertIn("Z1PRO_PIPELINE_START_TIMEOUT", z1pro)


if __name__ == "__main__":
    unittest.main()
