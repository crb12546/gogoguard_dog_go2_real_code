"""Go2 voice adapter using the Unitree ``voice`` RPC service."""

from __future__ import annotations

import threading
import time
import re
import subprocess
from pathlib import Path
from typing import Any, Protocol

from .contracts import CommandResult, InteractionError


class VoiceDriver(Protocol):
    hardware: bool

    def say(self, text: str, speaker_id: int) -> CommandResult: ...
    def stop(self) -> CommandResult: ...
    def get_volume(self) -> int: ...
    def set_volume(self, volume: int) -> CommandResult: ...
    def play_pcm(self, pcm: bytes, stream_id: str) -> CommandResult: ...


class DryRunVoiceDriver:
    hardware = False

    def __init__(self) -> None:
        self.volume = 60
        self.calls: list[tuple[str, Any]] = []

    def say(self, text: str, speaker_id: int) -> CommandResult:
        self.calls.append(("say", {"text": text, "speakerId": speaker_id}))
        return CommandResult(True, "say", "模拟播报已接收", {"speakerId": speaker_id})

    def stop(self) -> CommandResult:
        self.calls.append(("stop", {}))
        return CommandResult(True, "stop", "模拟播放已停止", {})

    def get_volume(self) -> int:
        self.calls.append(("get_volume", {}))
        return self.volume

    def set_volume(self, volume: int) -> CommandResult:
        self.volume = volume
        self.calls.append(("set_volume", {"volume": volume}))
        return CommandResult(True, "set_volume", "音量已更新", {"volume": volume})

    def play_pcm(self, pcm: bytes, stream_id: str) -> CommandResult:
        self.calls.append(("play_pcm", {"bytes": len(pcm), "streamId": stream_id}))
        return CommandResult(
            True, "play_pcm", "模拟音频块已接收", {"bytes": len(pcm), "streamId": stream_id}
        )


class UnitreeVoiceDriver:
    """Late-bind the official SDK voice client so non-robot hosts stay usable.

    Go2 exposes ``/api/voice/request`` and ``/api/voice/response`` in the
    commissioned graph. The SDK publishes the same service contract through
    its AudioClient. This adapter remains a candidate until speaker playback is
    verified on the physical Go2.
    """

    hardware = True

    def __init__(self, *, network_interface: str, app_name: str = "gogoguard") -> None:
        self.network_interface = network_interface
        self.app_name = app_name
        self._client: Any | None = None
        self._lock = threading.Lock()

    def _get_client(self) -> Any:
        if self._client is not None:
            return self._client
        try:
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
            from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

            ChannelFactoryInitialize(0, self.network_interface)
            client = AudioClient()
            client.SetTimeout(3.0)
            client.Init()
        except Exception as exc:
            raise InteractionError(
                "VOICE_UNAVAILABLE", "机器狗语音服务暂时无法使用", status=503
            ) from exc
        self._client = client
        return client

    @staticmethod
    def _check_code(code: Any, action: str) -> None:
        if code != 0:
            raise InteractionError(
                "VOICE_COMMAND_FAILED", f"机器狗未完成{action}，请稍后重试", status=502
            )

    def say(self, text: str, speaker_id: int) -> CommandResult:
        with self._lock:
            code = self._get_client().TtsMaker(text, speaker_id)
            self._check_code(code, "语音播报")
        return CommandResult(True, "say", "机器狗已开始播报", {"speakerId": speaker_id})

    def stop(self) -> CommandResult:
        with self._lock:
            code = self._get_client().PlayStop(self.app_name)
            self._check_code(code, "停止播放")
        return CommandResult(True, "stop", "机器狗已停止播放", {})

    def get_volume(self) -> int:
        with self._lock:
            code, data = self._get_client().GetVolume()
            self._check_code(code, "音量读取")
        if not isinstance(data, dict) or not isinstance(data.get("volume"), int):
            raise InteractionError("VOICE_INVALID_RESPONSE", "机器狗返回的音量无效", status=502)
        return max(0, min(100, int(data["volume"])))

    def set_volume(self, volume: int) -> CommandResult:
        with self._lock:
            code = self._get_client().SetVolume(volume)
            self._check_code(code, "音量设置")
        return CommandResult(True, "set_volume", "音量已更新", {"volume": volume})

    def play_pcm(self, pcm: bytes, stream_id: str) -> CommandResult:
        with self._lock:
            response = self._get_client().PlayStream(self.app_name, stream_id, pcm)
            code = response[0] if isinstance(response, tuple) else response
            self._check_code(code, "实时语音播放")
        return CommandResult(
            True,
            "play_pcm",
            "实时语音已送入播放器",
            {"bytes": len(pcm), "streamId": stream_id, "acceptedAt": time.time()},
        )


class UnitreeVoiceCliDriver:
    """Use the locked C++ SDK helper already built with the robot runtime."""

    hardware = True
    _VOLUME = re.compile(r"(?:^|\n)VOLUME=(\d{1,3})(?:\n|$)")

    def __init__(self, *, executable: Path, network_interface: str) -> None:
        self.executable = Path(executable)
        self.network_interface = network_interface
        self._lock = threading.Lock()
        self._volume: int | None = None

    def _run(self, arguments: list[str], *, pcm: bytes | None = None) -> str:
        try:
            completed = subprocess.run(
                [str(self.executable), self.network_interface, *arguments],
                input=pcm,
                check=False,
                capture_output=True,
                timeout=5.0,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise InteractionError(
                "VOICE_UNAVAILABLE", "机器狗语音服务暂时无法使用", status=503
            ) from exc
        output = b"\n".join(
            part.strip() for part in (completed.stdout, completed.stderr) if part.strip()
        ).decode("utf-8", errors="replace")
        if completed.returncode != 0:
            raise InteractionError(
                "VOICE_COMMAND_FAILED", "机器狗未完成语音操作，请稍后重试", status=502
            )
        return output

    def say(self, text: str, speaker_id: int) -> CommandResult:
        with self._lock:
            self._run(["say", str(speaker_id), text])
        return CommandResult(True, "say", "机器狗已开始播报", {"speakerId": speaker_id})

    def stop(self) -> CommandResult:
        with self._lock:
            self._run(["stop"])
        return CommandResult(True, "stop", "机器狗已停止播放", {})

    def get_volume(self) -> int:
        with self._lock:
            if self._volume is not None:
                return self._volume
            output = self._run(["get-volume"])
        match = self._VOLUME.search(output)
        if match is None or not 0 <= int(match.group(1)) <= 100:
            raise InteractionError("VOICE_INVALID_RESPONSE", "机器狗返回的音量无效", status=502)
        self._volume = int(match.group(1))
        return self._volume

    def set_volume(self, volume: int) -> CommandResult:
        with self._lock:
            self._run(["set-volume", str(volume)])
            self._volume = volume
        return CommandResult(True, "set_volume", "音量已更新", {"volume": volume})

    def play_pcm(self, pcm: bytes, stream_id: str) -> CommandResult:
        with self._lock:
            self._run(["play-pcm", stream_id], pcm=pcm)
        return CommandResult(
            True,
            "play_pcm",
            "实时语音已送入播放器",
            {"bytes": len(pcm), "streamId": stream_id, "acceptedAt": time.time()},
        )
