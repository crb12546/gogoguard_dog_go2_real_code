import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CONSOLE_ROOT = ROOT / "apps" / "go2_site_console"
if str(CONSOLE_ROOT) not in sys.path:
    sys.path.insert(0, str(CONSOLE_ROOT))

from backend.server import (  # noqa: E402
    POTREE_RUNTIME_LOCK_PATH,
    SiteConsoleApplication,
    _runtime_identity_hash,
    validate_potree_runtime,
)


def write_runtime(root: Path) -> None:
    files = {
        "build/potree/potree.js": b"potree-runtime",
        "build/potree/potree.css": b"potree-style",
        "libs/three.js/build/three.module.js": b"three-runtime",
        "LICENSE": b"BSD-2-Clause",
        "go2-vendor-lock.json": POTREE_RUNTIME_LOCK_PATH.read_bytes(),
    }
    for name, content in files.items():
        path = root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    records = [
        {
            "path": name,
            "size": len(content),
            "sha256": hashlib.sha256(content).hexdigest(),
        }
        for name, content in sorted(files.items())
    ]
    lock = json.loads(POTREE_RUNTIME_LOCK_PATH.read_text(encoding="utf-8"))
    source = {"tag": lock["tag"], "commit": lock["commit"]}
    manifest = {
        "schema": "go2.potree_runtime_manifest.v1",
        "source": source,
        "files": records,
        "contentSha256": _runtime_identity_hash(source, records),
    }
    (root / "go2-runtime-manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, sort_keys=True, indent=2) + "\n",
        encoding="utf-8",
    )


class PotreeRuntimeContractTest(unittest.TestCase):
    def test_installer_uses_a_hash_locked_archive_and_accepts_offline_input(self):
        lock = json.loads(POTREE_RUNTIME_LOCK_PATH.read_text(encoding="utf-8"))
        archive = lock["archive"]
        self.assertEqual(len(archive["sha256"]), 64)
        self.assertTrue(archive["url"].startswith("https://codeload.github.com/"))
        installer = (
            CONSOLE_ROOT / "tools" / "install_potree_runtime.sh"
        ).read_text(encoding="utf-8")
        self.assertIn("archive_input=\"${2:-}\"", installer)
        self.assertIn("actual_archive_sha256", installer)
        self.assertIn("value.relative_to(root).as_posix()", installer)
        self.assertNotIn("git clone", installer)

    def test_exact_sealed_runtime_enables_production_viewer(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            write_runtime(root)
            self.assertEqual(validate_potree_runtime(root), root.resolve())
            application = SiteConsoleApplication(potree_runtime_root=root)
            self.assertTrue(application.status()["console"]["potreeRuntimeReady"])

    def test_tampered_asset_cannot_be_presented_as_ready(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            write_runtime(root)
            (root / "build" / "potree" / "potree.js").write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "size differs|hash differs"):
                validate_potree_runtime(root)

    def test_approved_vendor_lock_cannot_be_replaced_and_resealed(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            write_runtime(root)
            lock_path = root / "go2-vendor-lock.json"
            lock = json.loads(lock_path.read_text(encoding="utf-8"))
            lock["commit"] = "0" * 40
            lock_path.write_text(json.dumps(lock), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "vendor lock differs"):
                validate_potree_runtime(root)

    def test_unsealed_extra_runtime_file_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            write_runtime(root)
            (root / "unexpected.js").write_text("unexpected", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "contents differ"):
                validate_potree_runtime(root)


if __name__ == "__main__":
    unittest.main()
