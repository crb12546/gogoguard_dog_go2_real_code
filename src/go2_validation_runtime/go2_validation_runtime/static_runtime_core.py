"""Compatibility import; the shared evaluator lives in go2_site_ops."""

from go2_site_ops.static_runtime_core import (  # noqa: F401
    RECEIPT_SCHEMA,
    REQUIRED_SERVICES,
    REQUIRED_TOPICS,
    evaluate_static_runtime,
)
