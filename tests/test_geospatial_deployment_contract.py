import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import verify_geospatial_environment as verifier  # noqa: E402


class GeospatialDeploymentContractTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.lock = ROOT / "dependencies/geospatial_toolchain.lock.json"
        self.explicit = ROOT / "dependencies/geospatial-linux-64.explicit.txt"

    def _environment(self):
        environment = self.root / "geospatial"
        (environment / "bin").mkdir(parents=True)
        for name in ("pdal", "gdal_translate"):
            binary = environment / "bin" / name
            binary.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            binary.chmod(0o755)
        metadata = environment / "conda-meta"
        metadata.mkdir()
        lock = verifier.load_lock(self.lock, self.explicit)
        for index, (filename, expected) in enumerate(lock["packages"].items()):
            name = "fixture-%03d" % index
            version = "1"
            if filename.startswith("python-3.10.20-"):
                name, version = "python", "3.10.20"
            elif filename.startswith("pdal-2.10.2-"):
                name, version = "pdal", "2.10.2"
            elif filename.startswith("gdal-3.13.2-"):
                name, version = "gdal", "3.13.2"
            record = {
                "fn": filename,
                "name": name,
                "version": version,
                "url": expected["url"],
                "sha256": expected["sha256"],
                "subdir": expected["subdir"],
            }
            (metadata / ("%03d.json" % index)).write_text(
                json.dumps(record, sort_keys=True) + "\n",
                encoding="utf-8",
            )
        return environment

    def test_explicit_lock_has_every_package_url_and_sha256(self):
        lock = verifier.load_lock(self.lock, self.explicit)
        self.assertEqual(lock["explicitLock"]["packageCount"], 199)
        self.assertEqual(len(lock["packages"]), 199)
        self.assertEqual(lock["runtime"]["pdal"], "2.10.2")
        self.assertEqual(lock["runtime"]["gdal"], "3.13.2")
        self.assertEqual(lock["micromamba"]["version"], "2.8.1")

    def test_installer_and_worker_are_fail_closed(self):
        installer = (ROOT / "tools/install_geospatial_environment.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("geospatial-linux-64.explicit.txt", installer)
        self.assertIn("archive hash mismatch", installer)
        self.assertIn("refusing to overwrite", installer)
        self.assertIn("--no-rc create", installer)
        self.assertIn("--runtime-probe", installer)
        self.assertIn('EXPECTED_UBUNTU_VERSION', installer)
        self.assertIn('realpath "$lock_file"', installer)
        worker = (
            ROOT / "deploy/mapping_host/run_acquisition_worker.sh"
        ).read_text(encoding="utf-8")
        verify_index = worker.index("verify_geospatial_environment.py")
        start_index = worker.index("run-acquisition-worker")
        self.assertLess(verify_index, start_index)
        self.assertIn("must resolve to the sealed geospatial environment", worker)

    def test_noble_cloud_lock_reuses_the_exact_verified_linux_package_set(self):
        noble = ROOT / "dependencies/geospatial_noble.lock.json"
        lock = verifier.load_lock(noble, self.explicit)
        self.assertEqual(lock["operatingSystem"], "Ubuntu 24.04")
        self.assertEqual(lock["glibc"], "2.39")
        self.assertEqual(lock["explicitLock"]["packageCount"], 199)
        self.assertEqual(lock["runtime"]["pdal"], "2.10.2")

    def test_sealed_environment_rejects_package_record_mutation(self):
        environment = self._environment()
        verifier.seal_environment(
            lock_path=self.lock,
            explicit_path=self.explicit,
            environment_root=environment,
        )
        probe = {
            "pdal": "2.10.2",
            "gdal": "3.13.2",
            "requiredPdalDrivers": [
                "readers.ply",
                "writers.gdal",
                "writers.las",
            ],
            "requiredGdalFormats": ["GTiff", "PNG"],
        }
        with mock.patch.object(verifier, "_runtime_probe", return_value=probe):
            result = verifier.verify_environment(
                lock_path=self.lock,
                explicit_path=self.explicit,
                environment_root=environment,
                runtime_probe=True,
            )
        self.assertTrue(result["verified"])

        record = sorted((environment / "conda-meta").glob("*.json"))[0]
        value = json.loads(record.read_text(encoding="utf-8"))
        value["unexpected"] = True
        record.write_text(json.dumps(value, sort_keys=True) + "\n", encoding="utf-8")
        with self.assertRaisesRegex(
            verifier.GeospatialError, "changed after sealing"
        ):
            verifier.verify_environment(
                lock_path=self.lock,
                explicit_path=self.explicit,
                environment_root=environment,
            )


if __name__ == "__main__":
    unittest.main()
