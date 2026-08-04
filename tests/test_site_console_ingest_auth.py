import json
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
CONSOLE_ROOT = ROOT / "apps" / "go2_site_console"
for path in (SITE_OPS_ROOT, CONSOLE_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from backend.server import (  # noqa: E402
    SiteConsoleApplication,
    SiteConsoleHandler,
    load_ingest_token,
)


TOKEN = "a" * 64


class SiteConsoleIngestAuthTest(unittest.TestCase):
    def setUp(self):
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), SiteConsoleHandler)
        self.server.application = SiteConsoleApplication()
        self.server.static_root = None
        self.server.ingest_token = TOKEN
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base_url = "http://127.0.0.1:%d" % self.server.server_port

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2.0)

    def _post_health(self, authorization=None):
        data = json.dumps(
            {
                "health": {
                    "lidar": "ready",
                    "imu": "ready",
                    "timeSync": "ready",
                    "storage": "ready",
                    "network": "ready",
                }
            }
        ).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if authorization is not None:
            headers["Authorization"] = authorization
        request = urllib.request.Request(
            self.base_url + "/api/v1/health",
            data=data,
            headers=headers,
            method="POST",
        )
        return urllib.request.urlopen(request, timeout=2.0)

    def test_ingest_rejects_missing_and_wrong_bearer_before_mutation(self):
        for authorization in (None, "Bearer " + "b" * 64, "Basic abc"):
            with self.assertRaises(urllib.error.HTTPError) as rejected:
                self._post_health(authorization)
            self.assertEqual(rejected.exception.code, 401)
            self.assertIn("Bearer", rejected.exception.headers["WWW-Authenticate"])
        self.assertIsNone(self.server.application.status()["healthUpdatedAt"])

    def test_ingest_accepts_exact_bearer_while_operator_status_stays_readable(self):
        with self._post_health("Bearer " + TOKEN) as response:
            self.assertEqual(response.status, 200)
            payload = json.loads(response.read().decode("utf-8"))
        self.assertTrue(payload["accepted"])

        with urllib.request.urlopen(self.base_url + "/api/v1/status", timeout=2.0) as response:
            self.assertEqual(response.status, 200)

    def test_token_loader_rejects_weak_permissions_and_symlinks(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            token_path = root / "token"
            token_path.write_text(TOKEN + "\n", encoding="utf-8")
            token_path.chmod(0o600)
            self.assertEqual(load_ingest_token(token_path), TOKEN)

            token_path.chmod(0o644)
            with self.assertRaisesRegex(ValueError, "group or others"):
                load_ingest_token(token_path)

            token_path.chmod(0o600)
            link = root / "token-link"
            link.symlink_to(token_path)
            with self.assertRaisesRegex(ValueError, "non-symlink"):
                load_ingest_token(link)

    def test_production_launcher_refuses_wildcard_and_passes_token_file(self):
        launcher = (
            ROOT / "deploy" / "mapping_host" / "run_site_console.sh"
        ).read_text(encoding="utf-8")
        self.assertIn('GO2_SITE_CONSOLE_BIND" = "0.0.0.0"', launcher)
        self.assertIn('--host "$GO2_SITE_CONSOLE_BIND"', launcher)
        self.assertIn('--ingest-token-file "$GO2_SITE_CONSOLE_TOKEN_FILE"', launcher)
        self.assertNotIn("--host 0.0.0.0", launcher)


if __name__ == "__main__":
    unittest.main()
