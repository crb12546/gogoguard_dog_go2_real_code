"""Versioned HTTP server for the independent Go2 interaction service."""

from __future__ import annotations

import argparse
import hmac
import json
import os
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

from .application import InteractionApplication
from .camera import CameraController, DryRunCommandRunner, SubprocessCommandRunner
from .contracts import InteractionError
from .voice import DryRunVoiceDriver, UnitreeVoiceCliDriver


MAX_JSON_BYTES = 64 * 1024
MAX_PCM_BYTES = 96000


def load_token(path: Path) -> str:
    requested = Path(path)
    if requested.is_symlink() or not requested.is_file() or requested.stat().st_mode & 0o077:
        raise ValueError("token file must be a private regular file")
    value = requested.read_text(encoding="utf-8").strip()
    if len(value) < 32 or len(value) > 512:
        raise ValueError("token must contain 32-512 characters")
    return value


def make_handler(application: InteractionApplication, token: str | None):
    class Handler(BaseHTTPRequestHandler):
        server_version = "Go2Interaction/1"

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _authorized(self) -> bool:
            if token is None:
                return True
            header = self.headers.get("Authorization", "")
            return header.startswith("Bearer ") and hmac.compare_digest(header[7:], token)

        def _json(self, status: int, payload: Any) -> None:
            body = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _reject_unauthorized(self) -> bool:
            if self._authorized():
                return False
            self._json(HTTPStatus.UNAUTHORIZED, {"ok": False, "error": "UNAUTHORIZED"})
            return True

        def _read_json(self) -> Any:
            content_type = self.headers.get("Content-Type", "").split(";", 1)[0].strip()
            if content_type != "application/json":
                raise InteractionError("INVALID_CONTENT_TYPE", "请使用 JSON 请求", status=415)
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError as exc:
                raise InteractionError("INVALID_BODY", "请求长度无效") from exc
            if length <= 0 or length > MAX_JSON_BYTES:
                raise InteractionError("INVALID_BODY", "请求内容过大或为空", status=413)
            try:
                return json.loads(self.rfile.read(length))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                raise InteractionError("INVALID_BODY", "JSON 内容格式不正确") from exc

        def do_GET(self) -> None:  # noqa: N802
            if self._reject_unauthorized():
                return
            path = urlparse(self.path).path
            if path == "/api/v1/health":
                self._json(HTTPStatus.OK, {"ok": True, "service": "go2-interaction-gateway"})
            elif path == "/api/v1/status":
                self._json(HTTPStatus.OK, application.status())
            else:
                self._json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "NOT_FOUND"})

        def do_POST(self) -> None:  # noqa: N802
            if self._reject_unauthorized():
                return
            parsed = urlparse(self.path)
            try:
                if parsed.path == "/api/v1/camera/command":
                    result = application.camera_command(self._read_json())
                elif parsed.path == "/api/v1/voice/say":
                    result = application.voice_say(self._read_json())
                elif parsed.path == "/api/v1/voice/stop":
                    result = application.voice_stop()
                elif parsed.path == "/api/v1/voice/volume":
                    result = application.voice_set_volume(self._read_json())
                elif parsed.path == "/api/v1/voice/pcm":
                    content_type = self.headers.get("Content-Type", "").split(";", 1)[0]
                    if content_type != "application/octet-stream":
                        raise InteractionError(
                            "INVALID_CONTENT_TYPE", "实时音频必须使用 application/octet-stream", status=415
                        )
                    length = int(self.headers.get("Content-Length", "0"))
                    if length <= 0 or length > MAX_PCM_BYTES:
                        raise InteractionError("INVALID_AUDIO", "音频块过大或为空", status=413)
                    stream_id = parse_qs(parsed.query).get("streamId", [None])[0]
                    result = application.voice_play_pcm(self.rfile.read(length), stream_id)
                else:
                    self._json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "NOT_FOUND"})
                    return
            except InteractionError as exc:
                self._json(
                    exc.status,
                    {"ok": False, "error": exc.code, "operatorMessage": exc.operator_message},
                )
                return
            except (OSError, ValueError):
                self._json(
                    HTTPStatus.BAD_REQUEST,
                    {"ok": False, "error": "INVALID_BODY", "operatorMessage": "请求内容格式不正确"},
                )
                return
            self._json(HTTPStatus.OK, result)

    return Handler


def build_application(args: argparse.Namespace) -> InteractionApplication:
    repo_root = Path(args.repo_root).resolve()
    runner = SubprocessCommandRunner() if args.hardware else DryRunCommandRunner()
    camera = CameraController(
        runner,
        gcu_script=repo_root / "scripts" / "z1pro_gcu_control.py",
        preset_script=repo_root / "scripts" / "go2_camera_preset.sh",
        capture_script=repo_root / "scripts" / "go2_camera_capture.sh",
    )
    voice = (
        UnitreeVoiceCliDriver(
            executable=repo_root / "install" / "lib" / "go2_cmd_vel_bridge" / "go2_voice_control",
            network_interface=args.network_interface,
        )
        if args.hardware
        else DryRunVoiceDriver()
    )
    return InteractionApplication(camera, voice)


def main() -> int:
    default_root = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description="Go2 camera, gimbal and voice gateway")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8780)
    parser.add_argument("--repo-root", default=str(default_root))
    parser.add_argument("--network-interface", default=os.environ.get("GO2_DDS_INTERFACE", "eth0"))
    parser.add_argument("--hardware", action="store_true", help="enable physical camera and speaker calls")
    parser.add_argument("--token-file", type=Path)
    args = parser.parse_args()

    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")
    if args.hardware and args.host not in {"127.0.0.1", "::1", "localhost"} and not args.token_file:
        parser.error("non-loopback hardware mode requires --token-file")
    token = load_token(args.token_file) if args.token_file else None
    server = ThreadingHTTPServer((args.host, args.port), make_handler(build_application(args), token))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0
