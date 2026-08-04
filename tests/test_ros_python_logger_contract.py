import ast
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class RosPythonLoggerContractTest(unittest.TestCase):
    def test_rclpy_loggers_do_not_use_cpp_style_positional_formatting(self):
        violations = []
        for path in (ROOT / "src").rglob("*.py"):
            try:
                tree = ast.parse(path.read_text(encoding="utf-8"))
            except (OSError, SyntaxError):
                continue
            for node in ast.walk(tree):
                if (
                    isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Attribute)
                    and node.func.attr
                    in {"debug", "info", "warn", "warning", "error", "fatal"}
                    and len(node.args) > 1
                ):
                    violations.append(
                        "%s:%d:%s"
                        % (
                            path.relative_to(ROOT),
                            node.lineno,
                            node.func.attr,
                        )
                    )
        self.assertEqual(violations, [])


if __name__ == "__main__":
    unittest.main()
