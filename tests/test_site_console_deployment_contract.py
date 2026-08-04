import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "tools"
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import verify_site_console_frontend as verifier  # noqa: E402


class SiteConsoleDeploymentContractTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.addCleanup(self.temporary.cleanup)
        self.lock_path = ROOT / "dependencies/site_console_frontend.lock.json"
        self.lock = json.loads(self.lock_path.read_text(encoding="utf-8"))

    def _trees(self):
        source_root = self.root / "frontend"
        static_root = self.root / "static"
        (source_root / "src").mkdir(parents=True)
        (source_root / "public").mkdir()
        static_root.mkdir()
        for name in verifier.SOURCE_FILES:
            contents = "{}\n"
            if name == "package.json":
                contents = json.dumps(
                    {"packageManager": "pnpm@11.9.0"}, sort_keys=True
                )
            (source_root / name).write_text(contents, encoding="utf-8")
        (source_root / "src/main.tsx").write_text(
            "export const ready = true;\n", encoding="utf-8"
        )
        (source_root / "public/potree-comparison.html").write_text(
            "<!doctype html>\n", encoding="utf-8"
        )
        (static_root / "index.html").write_text(
            "<!doctype html>\n", encoding="utf-8"
        )
        (static_root / "potree-comparison.html").write_text(
            "<!doctype html>\n", encoding="utf-8"
        )
        return source_root, static_root

    def test_frontend_toolchain_is_exact_and_cross_arch_locked(self):
        self.assertEqual(
            self.lock["schema"],
            "go2.site_console_frontend_toolchain_lock.v1",
        )
        self.assertEqual(self.lock["node"]["version"], "22.23.2")
        self.assertEqual(self.lock["pnpm"]["version"], "11.9.0")
        self.assertEqual(set(self.lock["node"]["archives"]), {"x86_64", "aarch64"})
        for archive in self.lock["node"]["archives"].values():
            self.assertEqual(len(archive["sha256"]), 64)
            self.assertIn("/v22.23.2/", archive["url"])

    def test_frontend_build_is_frozen_and_does_not_use_repository_artifacts(self):
        source = (ROOT / "tools/install_site_console_frontend.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("install_site_console_node.sh", source)
        self.assertIn("--frozen-lockfile", source)
        self.assertIn("--ignore-scripts", source)
        self.assertIn("--exclude node_modules", source)
        self.assertIn("--exclude dist", source)
        self.assertIn("verify_site_console_frontend.py", source)
        self.assertIn("refusing to overwrite frontend", source)
        node_source = (ROOT / "tools/install_site_console_node.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn('"$(uname -s)" != "Linux"', node_source)
        self.assertIn('VERSION_ID:-}" != "22.04"', node_source)
        self.assertIn("refusing to overwrite unverified", node_source)

    def test_potree_build_uses_the_same_locked_node_toolchain(self):
        source = (
            ROOT / "apps/go2_site_console/tools/install_potree_runtime.sh"
        ).read_text(encoding="utf-8")
        self.assertIn("install_site_console_node.sh", source)
        self.assertIn('"$node_root/bin/npm" ci --ignore-scripts', source)
        self.assertIn('"$node_root/bin/npm" run build', source)
        self.assertNotIn("command -v npm", source)

    def test_production_service_verifies_frontend_before_start(self):
        source = (ROOT / "deploy/mapping_host/run_site_console.sh").read_text(
            encoding="utf-8"
        )
        verify_index = source.index("verify_site_console_frontend.py")
        command_index = source.index("command=(")
        self.assertLess(verify_index, command_index)
        self.assertIn("GO2_SITE_CONSOLE_STATIC_ROOT", source)
        self.assertIn('--static-root "$static_root"', source)
        self.assertIn("--mapping-jobs-root /data/go2/mapping-jobs", source)

    def test_sealed_frontend_rejects_source_and_output_mutation(self):
        source_root, static_root = self._trees()
        verifier.seal_frontend(
            lock_path=self.lock_path,
            source_root=source_root,
            static_root=static_root,
        )
        result = verifier.verify_frontend(
            lock_path=self.lock_path,
            source_root=source_root,
            static_root=static_root,
        )
        self.assertTrue(result["verified"])

        (source_root / "src/main.tsx").write_text(
            "export const ready = false;\n", encoding="utf-8"
        )
        with self.assertRaisesRegex(
            verifier.FrontendVerificationError, "source changed"
        ):
            verifier.verify_frontend(
                lock_path=self.lock_path,
                source_root=source_root,
                static_root=static_root,
            )

        (source_root / "src/main.tsx").write_text(
            "export const ready = true;\n", encoding="utf-8"
        )
        (static_root / "index.html").write_text(
            "<!doctype html><title>changed</title>\n", encoding="utf-8"
        )
        with self.assertRaisesRegex(
            verifier.FrontendVerificationError, "output changed"
        ):
            verifier.verify_frontend(
                lock_path=self.lock_path,
                source_root=source_root,
                static_root=static_root,
            )

    def test_unlisted_output_is_rejected(self):
        source_root, static_root = self._trees()
        verifier.seal_frontend(
            lock_path=self.lock_path,
            source_root=source_root,
            static_root=static_root,
        )
        (static_root / "unsealed.js").write_text("x\n", encoding="utf-8")
        with self.assertRaisesRegex(
            verifier.FrontendVerificationError, "output changed"
        ):
            verifier.verify_frontend(
                lock_path=self.lock_path,
                source_root=source_root,
                static_root=static_root,
            )


if __name__ == "__main__":
    unittest.main()
