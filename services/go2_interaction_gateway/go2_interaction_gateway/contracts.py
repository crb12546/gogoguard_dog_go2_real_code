"""Stable contracts shared by the interaction API and hardware adapters."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Any, Mapping


SAFE_ID = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._:-]{0,127}$")


class InteractionError(ValueError):
    """An error that is safe to return through the operator API."""

    def __init__(self, code: str, message: str, *, status: int = 400):
        super().__init__(message)
        self.code = code
        self.operator_message = message
        self.status = status


@dataclass(frozen=True)
class CommandResult:
    ok: bool
    action: str
    detail: str
    data: Mapping[str, Any]


def require_mapping(value: Any) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise InteractionError("INVALID_BODY", "请求内容格式不正确")
    return value


def require_number(
    payload: Mapping[str, Any],
    name: str,
    *,
    minimum: float,
    maximum: float,
    default: float | None = None,
) -> float:
    value = payload.get(name, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise InteractionError("INVALID_PARAMETER", f"{name} 必须是数字")
    number = float(value)
    if not math.isfinite(number) or not minimum <= number <= maximum:
        raise InteractionError(
            "INVALID_PARAMETER",
            f"{name} 必须在 {minimum:g} 到 {maximum:g} 之间",
        )
    return number


def require_safe_id(value: Any, name: str) -> str:
    if not isinstance(value, str) or not SAFE_ID.fullmatch(value):
        raise InteractionError("INVALID_PARAMETER", f"{name} 格式不正确")
    return value
