import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
if str(PIPELINE_ROOT) not in sys.path:
    sys.path.insert(0, str(PIPELINE_ROOT))

from go2_mapping_pipeline.mount_calibration_ssh import (  # noqa: E402
    SshMountCalibrationController,
)


class SshMountCalibrationControllerTest(unittest.TestCase):
    def test_prepare_reads_a_burst_of_lines_without_waiting_for_more_fd_data(self):
        run_id = "mount-run-buffered-lines"
        marker = "PASSIVE_CAPTURE_READY_WAITING_FOR_ARM capture=%s" % run_id
        script = (
            "import time; "
            "print('preflight receipt'); "
            "print(%r, flush=True); "
            "time.sleep(5)"
        ) % marker
        controller = SshMountCalibrationController(
            robot_host="127.0.0.1",
            startup_timeout_s=0.75,
        )
        controller._ssh_base = lambda: [sys.executable, "-u", "-c", script]
        with tempfile.TemporaryDirectory() as directory:
            try:
                receipt = controller.prepare(
                    run_id=run_id,
                    run_root=Path(directory) / run_id,
                )
                self.assertTrue(receipt["passed"])
            finally:
                controller.cancel(run_id=run_id)


if __name__ == "__main__":
    unittest.main()
