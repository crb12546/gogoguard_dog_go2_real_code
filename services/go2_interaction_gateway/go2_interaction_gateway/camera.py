"""Z1Pro camera and gimbal adapter with an allow-listed command surface."""

from __future__ import annotations

import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Mapping, Protocol, Sequence

from .contracts import CommandResult, InteractionError, require_number


class CommandRunner(Protocol):
    hardware: bool

    def run(self, argv: Sequence[str], *, timeout: float) -> str: ...


class SubprocessCommandRunner:
    """Execute one pre-built argv without a shell."""

    hardware = True

    def run(self, argv: Sequence[str], *, timeout: float) -> str:
        try:
            completed = subprocess.run(
                list(argv),
                check=False,
                capture_output=True,
                text=True,
                timeout=timeout,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise InteractionError(
                "CAMERA_UNAVAILABLE", "相机控制暂时无法使用", status=503
            ) from exc
        output = "\n".join(
            part.strip() for part in (completed.stdout, completed.stderr) if part.strip()
        )
        if completed.returncode != 0:
            raise InteractionError(
                "CAMERA_COMMAND_FAILED",
                "相机未完成这次操作，请检查连接后重试",
                status=502,
            )
        return output


class DryRunCommandRunner:
    """Record commands without touching a camera."""

    hardware = False

    def __init__(self) -> None:
        self.calls: list[tuple[list[str], float]] = []

    def run(self, argv: Sequence[str], *, timeout: float) -> str:
        self.calls.append((list(argv), timeout))
        return "DRY_RUN_OK"


class CameraController:
    """Expose every verified Z1Pro GCU operation behind validated actions."""

    PRESETS = frozenset({"front", "down", "up", "left", "right", "home", "rear"})
    SIMPLE_COMMANDS = {
        "probe": "probe",
        "home": "home",
        "photo": "photo",
        "record_toggle": "record-toggle",
        "zoom_in": "zoom-in",
        "zoom_out": "zoom-out",
        "zoom_stop": "zoom-stop",
        "track_exit": "track-exit",
    }

    def __init__(
        self,
        runner: CommandRunner,
        *,
        gcu_script: Path,
        preset_script: Path,
        capture_script: Path,
    ) -> None:
        self.runner = runner
        self.gcu_script = Path(gcu_script)
        self.preset_script = Path(preset_script)
        self.capture_script = Path(capture_script)
        self._lock = threading.Lock()
        self.last_action: str | None = None
        self.last_action_at: float | None = None
        self.last_detail = "尚未操作"

    @property
    def hardware(self) -> bool:
        return bool(self.runner.hardware)

    def capabilities(self) -> dict[str, Any]:
        return {
            "backend": "z1pro_gcu",
            "hardware": self.hardware,
            "actions": sorted(
                set(self.SIMPLE_COMMANDS)
                | {
                    "angle",
                    "euler",
                    "rate",
                    "zoom_set",
                    "preset",
                    "snapshot",
                    "track_start",
                    "point_move",
                    "osd_coordinate",
                    "image_auto_flip",
                    "timezone",
                    "osd",
                    "target_detection",
                }
            ),
            "presets": sorted(self.PRESETS),
            "unsupportedActions": {
                "focus": "Z1Pro 使用定焦镜头",
                "night_vision": "Z1Pro 不支持该通用 GCU 命令",
                "picture_in_picture": "Z1Pro 不支持该通用 GCU 命令",
                "digital_zoom_switch": "Z1Pro 只支持指定倍率，不支持该开关命令",
            },
            "limits": {
                "rollDeg": [-45.0, 45.0],
                "pitchDeg": [-110.0, 120.0],
                "yawDeg": [-140.0, 140.0],
                "rateDps": [-150.0, 150.0],
                "rateDurationS": [0.05, 2.0],
                "zoom": [1.0, 6.0],
                "imageCoordinate": [0.0, 1.0],
            },
        }

    def status(self) -> dict[str, Any]:
        return {
            **self.capabilities(),
            "state": "ready" if self.hardware else "simulated",
            "lastAction": self.last_action,
            "lastActionAt": self.last_action_at,
            "message": self.last_detail,
        }

    def execute(self, action: str, payload: Mapping[str, Any]) -> CommandResult:
        if not isinstance(action, str):
            raise InteractionError("INVALID_ACTION", "未指定相机操作")
        normalized = action.strip().lower().replace("-", "_")
        with self._lock:
            result = self._execute_locked(normalized, payload)
            self.last_action = normalized
            self.last_action_at = time.time()
            self.last_detail = result.detail
            return result

    def _execute_locked(self, action: str, payload: Mapping[str, Any]) -> CommandResult:
        if action in self.SIMPLE_COMMANDS:
            command = self.SIMPLE_COMMANDS[action]
            output = self._run_gcu([command])
            return CommandResult(True, action, self._success_message(action), {"output": output})

        if action in {"angle", "euler"}:
            roll = require_number(payload, "roll", minimum=-45.0, maximum=45.0, default=0.0)
            pitch = require_number(payload, "pitch", minimum=-110.0, maximum=120.0, default=0.0)
            yaw = require_number(payload, "yaw", minimum=-140.0, maximum=140.0, default=0.0)
            output = self._run_gcu(
                [action, "--roll", str(roll), "--pitch", str(pitch), "--yaw", str(yaw)]
            )
            return CommandResult(
                True,
                action,
                "云台角度已更新",
                {"roll": roll, "pitch": pitch, "yaw": yaw, "output": output},
            )

        if action == "rate":
            roll = require_number(payload, "roll", minimum=-150.0, maximum=150.0, default=0.0)
            pitch = require_number(payload, "pitch", minimum=-150.0, maximum=150.0, default=0.0)
            yaw = require_number(payload, "yaw", minimum=-150.0, maximum=150.0, default=0.0)
            duration = require_number(
                payload, "duration", minimum=0.05, maximum=2.0, default=0.25
            )
            repeat = max(1, min(40, int(round(duration / 0.05))))
            try:
                output = self._run_gcu(
                    [
                        "rate",
                        "--roll",
                        str(roll),
                        "--pitch",
                        str(pitch),
                        "--yaw",
                        str(yaw),
                        "--repeat",
                        str(repeat),
                        "--interval",
                        "0.05",
                    ],
                    timeout=duration + 2.5,
                )
            finally:
                # A bounded jog always ends with an explicit zero-rate command.
                self._run_gcu(["rate", "--roll", "0", "--pitch", "0", "--yaw", "0"])
            return CommandResult(
                True,
                action,
                "云台已完成点动并停止",
                {
                    "roll": roll,
                    "pitch": pitch,
                    "yaw": yaw,
                    "duration": duration,
                    "output": output,
                },
            )

        if action == "zoom_set":
            zoom = require_number(payload, "zoom", minimum=1.0, maximum=6.0)
            output = self._run_gcu(["zoom-set", "--zoom", str(zoom)])
            return CommandResult(
                True, action, "相机倍率已更新", {"zoom": zoom, "output": output}
            )

        if action == "preset":
            preset = payload.get("preset")
            if not isinstance(preset, str) or preset not in self.PRESETS:
                raise InteractionError("INVALID_PARAMETER", "请选择有效的云台预置位")
            output = self.runner.run([str(self.preset_script), preset], timeout=5.0)
            return CommandResult(
                True, action, "云台已转到预置位", {"preset": preset, "output": output}
            )

        if action == "snapshot":
            output = self.runner.run([str(self.capture_script), "snapshot"], timeout=15.0)
            return CommandResult(True, action, "照片已抓取", {"output": output})

        if action == "track_start":
            x0 = require_number(payload, "x0", minimum=0.0, maximum=1.0)
            y0 = require_number(payload, "y0", minimum=0.0, maximum=1.0)
            x1 = require_number(payload, "x1", minimum=0.0, maximum=1.0)
            y1 = require_number(payload, "y1", minimum=0.0, maximum=1.0)
            if x1 - x0 < 0.01 or y1 - y0 < 0.01:
                raise InteractionError("INVALID_PARAMETER", "跟踪框太小或坐标顺序不正确")
            output = self._run_gcu(
                [
                    "track-start",
                    "--x0",
                    str(x0),
                    "--y0",
                    str(y0),
                    "--x1",
                    str(x1),
                    "--y1",
                    str(y1),
                ]
            )
            return CommandResult(
                True,
                action,
                "相机已开始跟踪选中目标",
                {"box": [x0, y0, x1, y1], "output": output},
            )

        if action == "point_move":
            x = require_number(payload, "x", minimum=0.0, maximum=1.0)
            y = require_number(payload, "y", minimum=0.0, maximum=1.0)
            output = self._run_gcu(["point-move", "--x", str(x), "--y", str(y)])
            return CommandResult(
                True, action, "云台已转向画面选中位置", {"x": x, "y": y, "output": output}
            )

        if action in {"image_auto_flip", "osd", "target_detection"}:
            enabled = payload.get("enabled")
            if not isinstance(enabled, bool):
                raise InteractionError("INVALID_PARAMETER", "enabled 必须是布尔值")
            command = action.replace("_", "-")
            output = self._run_gcu([command, "--enabled" if enabled else "--no-enabled"])
            return CommandResult(
                True,
                action,
                "相机设置已更新",
                {"enabled": enabled, "output": output},
            )

        if action == "osd_coordinate":
            source = payload.get("source")
            if source not in {"vehicle", "target"}:
                raise InteractionError("INVALID_PARAMETER", "OSD 坐标来源必须是 vehicle 或 target")
            output = self._run_gcu(
                ["osd-coordinate", "--enabled" if source == "target" else "--no-enabled"]
            )
            return CommandResult(
                True, action, "OSD 坐标来源已更新", {"source": source, "output": output}
            )

        if action == "timezone":
            timezone = require_number(payload, "timezone", minimum=-12.0, maximum=14.0)
            if not timezone.is_integer():
                raise InteractionError("INVALID_PARAMETER", "时区必须使用整数小时")
            output = self._run_gcu(["timezone", "--timezone", str(int(timezone))])
            return CommandResult(
                True, action, "相机时区已更新", {"timezone": int(timezone), "output": output}
            )

        raise InteractionError("INVALID_ACTION", "不支持这个相机操作")

    def _run_gcu(self, arguments: Sequence[str], *, timeout: float = 5.0) -> str:
        return self.runner.run([str(self.gcu_script), *arguments], timeout=timeout)

    @staticmethod
    def _success_message(action: str) -> str:
        return {
            "probe": "相机连接正常",
            "home": "云台已回中",
            "photo": "相机已执行拍照",
            "record_toggle": "相机已执行录像切换",
            "zoom_in": "相机开始放大",
            "zoom_out": "相机开始缩小",
            "zoom_stop": "相机已停止变倍",
            "track_exit": "相机已退出跟踪",
        }[action]
