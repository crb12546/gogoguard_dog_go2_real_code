"""Pinned-SSH controller for the passive robot-side calibration helper."""

from __future__ import annotations

import os
import queue
import re
import shlex
import signal
import subprocess
import threading
import time
from pathlib import Path, PurePosixPath
from typing import Any, Callable, Dict, Mapping, Optional


REMOTE_IDENTITY = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:-]{0,254}$")
RUN_ID = re.compile(r"^[a-z0-9][a-z0-9_.-]{0,127}$")


class MountCalibrationSshError(RuntimeError):
    pass


def _remote_identity(value: str, label: str) -> str:
    normalized = str(value).strip()
    if not REMOTE_IDENTITY.fullmatch(normalized):
        raise MountCalibrationSshError("invalid %s" % label)
    return normalized


def _remote_path(value: str, label: str) -> str:
    path = PurePosixPath(str(value))
    if (
        not path.is_absolute()
        or ".." in path.parts
        or any(character.isspace() for character in str(path))
    ):
        raise MountCalibrationSshError("%s must be one absolute path" % label)
    return str(path)


class SshMountCalibrationController:
    """Operate one fixed root-owned helper; never expose a general SSH shell."""

    def __init__(
        self,
        *,
        robot_host: str,
        robot_user: str = "unitree",
        ssh_port: int = 22,
        robot_command: str = "/usr/local/sbin/go2-mount-calibration-capture",
        remote_root: str = "/var/lib/go2/mount-calibration",
        nominal_duration_s: float = 45.0,
        startup_timeout_s: float = 120.0,
        completion_timeout_s: float = 90.0,
    ):
        self.robot_host = _remote_identity(robot_host, "robot_host")
        self.robot_user = _remote_identity(robot_user, "robot_user")
        self.ssh_port = int(ssh_port)
        if not 1 <= self.ssh_port <= 65535:
            raise MountCalibrationSshError("invalid ssh_port")
        self.robot_command = _remote_path(robot_command, "robot_command")
        self.remote_root = _remote_path(remote_root, "remote_root")
        self.nominal_duration_s = float(nominal_duration_s)
        self.startup_timeout_s = float(startup_timeout_s)
        self.completion_timeout_s = float(completion_timeout_s)
        if not 30.0 <= self.nominal_duration_s <= 120.0:
            raise MountCalibrationSshError("nominal duration must be 30-120 seconds")
        self._process: Optional[subprocess.Popen[str]] = None
        self._run_id: Optional[str] = None
        self._log = None
        self._lines: queue.Queue[Optional[str]] = queue.Queue()
        self._reader_thread: Optional[threading.Thread] = None

    def _ssh_base(self) -> list[str]:
        return [
            "ssh",
            "-T",
            "-o",
            "BatchMode=yes",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            "PasswordAuthentication=no",
            "-o",
            "ConnectTimeout=10",
            "-o",
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=3",
            "-o",
            "LogLevel=ERROR",
            "-p",
            str(self.ssh_port),
            "%s@%s" % (self.robot_user, self.robot_host),
        ]

    def _readline(
        self,
        deadline: float,
        tick: Optional[Callable[[], None]] = None,
    ) -> str:
        process = self._process
        if process is None or process.stdout is None:
            raise MountCalibrationSshError("calibration helper is not running")
        while time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            try:
                line = self._lines.get(timeout=min(0.25, remaining))
            except queue.Empty:
                if tick is not None:
                    tick()
                continue
            if line is None:
                raise MountCalibrationSshError(
                    "robot calibration helper exited before completing"
                )
            if self._log is not None:
                self._log.write(line)
                self._log.flush()
                os.fsync(self._log.fileno())
            return line.rstrip("\n")
        raise MountCalibrationSshError("robot calibration helper timed out")

    def prepare(self, *, run_id: str, run_root: Path) -> Dict[str, Any]:
        if self._process is not None and self._process.poll() is None:
            raise MountCalibrationSshError("another calibration helper is already running")
        if not RUN_ID.fullmatch(str(run_id)):
            raise MountCalibrationSshError("invalid run_id")
        run_root = Path(run_root).resolve()
        run_root.mkdir(parents=True, exist_ok=False)
        log_path = run_root / "robot-helper.log"
        self._log = log_path.open("x", encoding="utf-8")
        remote = shlex.join(
            ["sudo", "-n", self.robot_command, str(run_id)]
        )
        command = [*self._ssh_base(), remote]
        self._process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._lines = queue.Queue()

        def pump_output() -> None:
            process = self._process
            try:
                if process is not None and process.stdout is not None:
                    for output_line in process.stdout:
                        self._lines.put(output_line)
            finally:
                self._lines.put(None)

        self._reader_thread = threading.Thread(
            target=pump_output,
            name="go2-mount-calibration-ssh-reader",
            daemon=True,
        )
        self._reader_thread.start()
        self._run_id = str(run_id)
        deadline = time.monotonic() + self.startup_timeout_s
        marker = "PASSIVE_CAPTURE_READY_WAITING_FOR_ARM capture=%s" % run_id
        try:
            while True:
                line = self._readline(deadline)
                if line.startswith(marker):
                    return {
                        "passed": True,
                        "runId": run_id,
                        "standingChecked": True,
                        "motionCommandCapability": False,
                        "message": "站立、雷达、机身状态和被动发布边界已通过",
                    }
        except Exception as exc:
            detail = ""
            if self._log is not None:
                self._log.flush()
                try:
                    detail = log_path.read_text(encoding="utf-8")
                except OSError:
                    detail = ""
            self.cancel(run_id=run_id)
            if (
                '"standingRequired": true' in detail
                and (
                    '"bodyStandingStable": false' in detail
                    or '"bodyStationary": false' in detail
                )
            ):
                raise MountCalibrationSshError(
                    "机器狗在十秒检查期间发生了起身或移动；请先站稳，再重新检查"
                ) from exc
            if '"lidarStaticRotationStable": false' in detail:
                raise MountCalibrationSshError(
                    "站立检查期间雷达仍在转动；请让机器狗和网线都保持不动后重试"
                ) from exc
            raise

    def capture(
        self,
        *,
        run_id: str,
        run_root: Path,
        progress: Callable[[str, Optional[Mapping[str, Any]]], None],
    ) -> Dict[str, Any]:
        if self._process is None or self._process.poll() is not None:
            raise MountCalibrationSshError("prepared calibration helper was lost")
        if self._run_id != run_id or self._process.stdin is None:
            raise MountCalibrationSshError("prepared calibration run identity changed")
        arm_sent = time.monotonic()
        progress("countdown", {"countdownRemainingS": 5.0})
        self._process.stdin.write("ARM_PASSIVE_CAPTURE_%s\n" % run_id)
        self._process.stdin.flush()
        started = None
        last_progress_at = 0.0

        def update_progress() -> None:
            nonlocal last_progress_at
            now = time.monotonic()
            if now - last_progress_at < 0.8:
                return
            last_progress_at = now
            if started is None:
                progress(
                    "countdown",
                    {"countdownRemainingS": max(0.0, 5.0 - (now - arm_sent))},
                )
                return
            elapsed = now - started
            progress(
                "settling" if elapsed >= self.nominal_duration_s else "recording",
                {
                    "elapsedS": elapsed,
                    "nominalDurationS": self.nominal_duration_s,
                },
            )

        deadline = time.monotonic() + self.completion_timeout_s
        try:
            while True:
                line = self._readline(deadline, update_progress)
                if line.startswith("PASSIVE_CAPTURE_GO"):
                    started = time.monotonic()
                    progress(
                        "recording",
                        {
                            "elapsedS": 0.0,
                            "nominalDurationS": self.nominal_duration_s,
                        },
                    )
                elif line.startswith("MOUNT_CALIBRATION_CAPTURE_COMPLETE"):
                    break
        except MountCalibrationSshError as exc:
            log_path = Path(run_root).resolve() / "robot-helper.log"
            detail = ""
            if self._log is not None:
                self._log.flush()
            try:
                detail = log_path.read_text(encoding="utf-8")
            except OSError:
                detail = ""
            self.cancel(run_id=run_id)
            if '"bodyMotionObserved": false' in detail:
                raise MountCalibrationSshError(
                    "录制期间没有检测到机器狗行走；请等页面显示开始录制后再遥控行走"
                ) from exc
            if '"bodyStoppedAtEnd": false' in detail:
                raise MountCalibrationSshError(
                    "录制结束时机器狗还没有停稳；走完后请停在原地等待自动结束"
                ) from exc
            if (
                '"standingRequired": true' in detail
                and (
                    '"bodyStandingStable": false' in detail
                    or '"bodyStationary": false' in detail
                )
            ):
                raise MountCalibrationSshError(
                    "倒计时前机器狗发生了起身或移动；请先站稳，再重新检查"
                ) from exc
            raise
        code = self._process.wait(timeout=5.0)
        if code != 0:
            raise MountCalibrationSshError("robot calibration helper failed")
        self._close_process()
        run_root = Path(run_root).resolve()
        names = {
            "capturePath": "%s.jsonl" % run_id,
            "safetyReceiptPath": "%s-safety.json" % run_id,
            "startupPreflightPath": "%s-startup-preflight.json" % run_id,
            "armPreflightPath": "%s-arm-preflight.json" % run_id,
        }
        result: Dict[str, Any] = {}
        for key, name in names.items():
            target = run_root / name
            remote_path = "%s/%s" % (self.remote_root.rstrip("/"), name)
            command = [
                "scp",
                "-q",
                "-o",
                "BatchMode=yes",
                "-o",
                "StrictHostKeyChecking=yes",
                "-o",
                "PasswordAuthentication=no",
                "-P",
                str(self.ssh_port),
                "%s@%s:%s" % (self.robot_user, self.robot_host, remote_path),
                str(target),
            ]
            completed = subprocess.run(command, check=False, timeout=30.0)
            if completed.returncode != 0 or not target.is_file():
                raise MountCalibrationSshError("failed to copy sealed %s" % name)
            target.chmod(0o444)
            result[key] = str(target)
        return result

    def cancel(self, *, run_id: Optional[str]) -> None:
        process = self._process
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=15.0)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait(timeout=5.0)
        self._close_process()

    def _close_process(self) -> None:
        if self._process is not None:
            if self._process.stdin is not None:
                self._process.stdin.close()
            if self._process.stdout is not None:
                self._process.stdout.close()
        self._process = None
        self._run_id = None
        self._reader_thread = None
        self._lines = queue.Queue()
        if self._log is not None:
            self._log.close()
        self._log = None
