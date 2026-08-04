import pathlib
import shutil
import subprocess
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class LocalizationCoreCppTests(unittest.TestCase):
    def test_header_only_core(self):
        compiler = shutil.which("c++") or shutil.which("clang++") or shutil.which("g++")
        if compiler is None:
            self.skipTest("no C++ compiler available")
        with tempfile.TemporaryDirectory() as temporary:
            executable = pathlib.Path(temporary) / "localization_core_test"
            subprocess.run(
                [
                    compiler,
                    "-std=c++17",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-I",
                    str(ROOT / "src" / "go2_map_manager" / "include"),
                    str(ROOT / "tests" / "cpp" / "localization_core_test.cpp"),
                    "-o",
                    str(executable),
                ],
                check=True,
            )
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
