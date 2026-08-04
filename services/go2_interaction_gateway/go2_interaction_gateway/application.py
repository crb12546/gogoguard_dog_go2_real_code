"""Application layer for camera/gimbal and robot voice control."""

from __future__ import annotations

import threading
import time
import uuid
from collections import deque
from typing import Any, Mapping

from .camera import CameraController
from .contracts import CommandResult, InteractionError, require_mapping, require_safe_id
from .voice import VoiceDriver


class InteractionApplication:
    SCHEMA = "go2.interaction_snapshot.v1"

    def __init__(self, camera: CameraController, voice: VoiceDriver) -> None:
        self.camera = camera
        self.voice = voice
        self.started_at = time.time()
        self._audit: deque[dict[str, Any]] = deque(maxlen=200)
        self._lock = threading.RLock()
        self._voice_state = "idle"
        self._voice_message = "语音服务就绪" if voice.hardware else "语音服务为模拟模式"
        self._last_voice_action_at: float | None = None

    def status(self) -> dict[str, Any]:
        with self._lock:
            try:
                volume = self.voice.get_volume()
                voice_available = True
            except InteractionError:
                volume = None
                voice_available = False
            return {
                "schema": self.SCHEMA,
                "apiVersion": "v1",
                "startedAt": self.started_at,
                "updatedAt": time.time(),
                "mode": "hardware" if self.camera.hardware and self.voice.hardware else "simulation",
                "camera": self.camera.status(),
                "voice": {
                    "backend": "unitree_voice_rpc" if self.voice.hardware else "simulation",
                    "hardware": self.voice.hardware,
                    "available": voice_available,
                    "state": self._voice_state,
                    "message": self._voice_message,
                    "volume": volume,
                    "lastActionAt": self._last_voice_action_at,
                    "capabilities": ["say", "stop", "get_volume", "set_volume", "play_pcm_16k_mono_s16le"],
                    "pcmContract": {
                        "sampleRate": 16000,
                        "channels": 1,
                        "sampleFormat": "s16le",
                        "maxChunkBytes": 96000,
                    },
                },
                "audit": list(self._audit)[-30:],
            }

    def camera_command(self, body: Any) -> dict[str, Any]:
        payload = require_mapping(body)
        action = payload.get("action")
        parameters = payload.get("params", {})
        params = require_mapping(parameters)
        try:
            result = self.camera.execute(action, params)  # type: ignore[arg-type]
        except InteractionError as exc:
            self._record("camera", str(action), False, exc.code, exc.operator_message)
            raise
        self._record("camera", result.action, True, "OK", result.detail)
        return self._response(result)

    def voice_say(self, body: Any) -> dict[str, Any]:
        payload = require_mapping(body)
        text = payload.get("text")
        speaker_id = payload.get("speakerId", 0)
        if not isinstance(text, str) or not text.strip():
            raise InteractionError("INVALID_PARAMETER", "请输入要播报的文字")
        text = text.strip()
        if len(text) > 500:
            raise InteractionError("INVALID_PARAMETER", "单次播报不能超过 500 个字")
        if isinstance(speaker_id, bool) or not isinstance(speaker_id, int) or not 0 <= speaker_id <= 16:
            raise InteractionError("INVALID_PARAMETER", "speakerId 必须在 0 到 16 之间")
        return self._voice_call("say", lambda: self.voice.say(text, speaker_id))

    def voice_stop(self) -> dict[str, Any]:
        return self._voice_call("stop", self.voice.stop)

    def voice_set_volume(self, body: Any) -> dict[str, Any]:
        payload = require_mapping(body)
        volume = payload.get("volume")
        if isinstance(volume, bool) or not isinstance(volume, int) or not 0 <= volume <= 100:
            raise InteractionError("INVALID_PARAMETER", "音量必须在 0 到 100 之间")
        return self._voice_call("set_volume", lambda: self.voice.set_volume(volume))

    def voice_play_pcm(self, pcm: bytes, stream_id: Any) -> dict[str, Any]:
        safe_stream_id = require_safe_id(stream_id, "streamId")
        if not pcm:
            raise InteractionError("INVALID_AUDIO", "音频数据不能为空")
        if len(pcm) > 96000:
            raise InteractionError("INVALID_AUDIO", "单个音频块不能超过 96000 字节", status=413)
        if len(pcm) % 2:
            raise InteractionError("INVALID_AUDIO", "16 位 PCM 音频字节数必须为偶数")
        return self._voice_call(
            "play_pcm", lambda: self.voice.play_pcm(pcm, safe_stream_id)
        )

    def _voice_call(self, action: str, operation: Any) -> dict[str, Any]:
        try:
            result = operation()
        except InteractionError as exc:
            with self._lock:
                self._voice_state = "fault"
                self._voice_message = exc.operator_message
            self._record("voice", action, False, exc.code, exc.operator_message)
            raise
        with self._lock:
            self._voice_state = "idle" if action == "stop" else "playing"
            self._voice_message = result.detail
            self._last_voice_action_at = time.time()
        self._record("voice", action, True, "OK", result.detail)
        return self._response(result)

    def _record(self, target: str, action: str, ok: bool, code: str, message: str) -> None:
        with self._lock:
            self._audit.append(
                {
                    "eventId": str(uuid.uuid4()),
                    "at": time.time(),
                    "target": target,
                    "action": action,
                    "ok": ok,
                    "code": code,
                    "message": message,
                }
            )

    @staticmethod
    def _response(result: CommandResult) -> dict[str, Any]:
        return {
            "ok": result.ok,
            "action": result.action,
            "message": result.detail,
            "data": dict(result.data),
        }
