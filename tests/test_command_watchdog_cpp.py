#!/usr/bin/env python3
"""Compile and run the dependency-free SDK command watchdog test."""

from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


REPOSITORY = Path(__file__).resolve().parents[1]


class CommandWatchdogCppTest(unittest.TestCase):
    def test_state_machine(self):
        compiler = shutil.which("c++") or shutil.which("g++")
        if compiler is None:
            self.skipTest("C++ compiler is unavailable")
        with tempfile.TemporaryDirectory() as temporary:
            executable = Path(temporary) / "command_watchdog_test"
            subprocess.run(
                [
                    compiler,
                    "-std=c++14",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(
                        REPOSITORY
                        / "src/go2_cmd_vel_bridge/include"
                    ),
                    str(REPOSITORY / "tests/command_watchdog_test.cpp"),
                    "-o",
                    str(executable),
                ],
                check=True,
            )
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
