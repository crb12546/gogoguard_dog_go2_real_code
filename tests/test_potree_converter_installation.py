import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import verify_potree_converter as verifier  # noqa: E402


class PotreeConverterInstallationTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.lock = ROOT / "dependencies/potree_converter.lock.json"

    def _installation(self):
        installation = self.root / "potree-converter"
        binary = installation / verifier.BINARY_RELATIVE
        binary.parent.mkdir(parents=True)
        binary.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
        binary.chmod(0o755)
        installed_lock = installation / verifier.LOCK_RELATIVE
        installed_lock.parent.mkdir(parents=True)
        installed_lock.write_bytes(self.lock.read_bytes())
        (installation / verifier.LICENSE_RELATIVE).write_text(
            "BSD-2-Clause\n", encoding="utf-8"
        )
        runtime_library = installation / "bin/liblaszip.so"
        runtime_library.write_bytes(b"fixture-laszip")
        return installation, binary

    def test_installer_is_locked_fail_closed_and_startup_verified(self):
        installer = (ROOT / "tools/install_potree_converter.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("verify_potree_converter.py", installer)
        self.assertIn("refusing to overwrite", installer)
        self.assertIn('"$(uname -m)" != "x86_64"', installer)
        self.assertIn("--runtime-probe", installer)
        self.assertIn("CMAKE_BUILD_RPATH_USE_ORIGIN=ON", installer)
        self.assertIn("--branch 2.1.1", installer)
        self.assertIn("GO2_POTREE_SOURCE_CACHE", installer)
        self.assertIn('diff --quiet "$COMMIT"', installer)
        self.assertIn("status --porcelain --untracked-files=all", installer)
        self.assertIn("CMakeLists.txt LICENSE README.md Converter", installer)
        self.assertIn('mkdir -p "$WORK_DIR/source/resources/page_template"', installer)
        self.assertIn("bin/liblaszip.so", self.lock.read_text(encoding="utf-8"))
        startup = (
            ROOT / "deploy/mapping_host/run_acquisition_worker.sh"
        ).read_text(encoding="utf-8")
        verify_index = startup.index("verify_potree_converter.py")
        worker_index = startup.index("run-acquisition-worker")
        self.assertLess(verify_index, worker_index)

    def test_sealed_installation_rejects_binary_mutation(self):
        installation, binary = self._installation()
        verifier.seal_installation(
            lock_path=self.lock,
            installation_root=installation,
        )
        with mock.patch.object(
            verifier,
            "_runtime_probe",
            return_value={"dynamic": True, "unresolvedLibraries": []},
        ):
            result = verifier.verify_installation(
                lock_path=self.lock,
                installation_root=installation,
                runtime_probe=True,
            )
        self.assertTrue(result["verified"])

        binary.write_text("#!/bin/sh\nexit 1\n", encoding="utf-8")
        with self.assertRaisesRegex(
            verifier.PotreeConverterError, "changed after sealing"
        ):
            verifier.verify_installation(
                lock_path=self.lock,
                installation_root=installation,
            )

    def test_sealed_installation_rejects_runtime_library_mutation(self):
        installation, _ = self._installation()
        verifier.seal_installation(
            lock_path=self.lock,
            installation_root=installation,
        )
        (installation / "bin/liblaszip.so").write_bytes(b"changed")
        with self.assertRaisesRegex(
            verifier.PotreeConverterError, "changed after sealing"
        ):
            verifier.verify_installation(
                lock_path=self.lock,
                installation_root=installation,
            )


if __name__ == "__main__":
    unittest.main()
