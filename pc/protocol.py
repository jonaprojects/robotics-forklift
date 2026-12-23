"""Shared JSON-lines TCP protocol definitions for PC <-> EV3 communication."""

from __future__ import annotations

import json
import uuid
from typing import Any

PROTOCOL_VERSION = 1
DEFAULT_PC_HOST = "192.168.0.2"
DEFAULT_TCP_PORT = 50008
DEFAULT_WEB_PORT = 5000

VALID_ACTIONS = ("forward", "backward", "turn_left", "turn_right")

COLOR_NAMES = {
    0: "none",
    1: "black",
    2: "blue",
    3: "green",
    4: "yellow",
    5: "red",
    6: "white",
    7: "brown",
}


def new_id() -> str:
    """Return a short unique message ID for request/response correlation."""
    return uuid.uuid4().hex[:8]


def encode_message(msg: dict[str, Any]) -> bytes:
    """Serialize a message dict as a single compact UTF-8 JSON line."""
    return (json.dumps(msg, separators=(",", ":")) + "\n").encode("utf-8")


def decode_message(line: bytes | str) -> dict[str, Any]:
    """Parse a single JSON line into a dict, raising ValueError if invalid."""
    text = line.decode("utf-8") if isinstance(line, bytes) else line
    data = json.loads(text)
    if not isinstance(data, dict) or "type" not in data:
        raise ValueError("Protocol message must be a JSON object with a 'type' field")
    return data


def clamp_speed(speed: float) -> float:
    return max(-100.0, min(100.0, float(speed)))


def make_ping(msg_id: str | None = None) -> dict[str, Any]:
    return {"type": "ping", "id": msg_id or new_id()}


def make_get_info(detailed: bool = False, msg_id: str | None = None) -> dict[str, Any]:
    return {"type": "get_info", "id": msg_id or new_id(), "detailed": bool(detailed)}


def make_drive(
    left: float,
    right: float,
    timeout: float = 0.4,
    msg_id: str | None = None,
) -> dict[str, Any]:
    return {
        "type": "drive",
        "id": msg_id or new_id(),
        "left": clamp_speed(left),
        "right": clamp_speed(right),
        "timeout": max(0.1, min(5.0, float(timeout))),
    }


def make_action(
    action: str,
    speed: float = 25.0,
    duration: float | None = None,
    rotations: float | None = None,
    turn_degrees: float | None = None,
    stop_on_color: str | None = None,
    msg_id: str | None = None,
) -> dict[str, Any]:
    if action not in VALID_ACTIONS:
        raise ValueError(f"Unsupported action '{action}'. Must be one of {VALID_ACTIONS}")
    msg: dict[str, Any] = {
        "type": "action",
        "id": msg_id or new_id(),
        "action": action,
        "speed": abs(clamp_speed(speed)),
    }
    if duration is not None:
        msg["duration"] = max(0.05, min(30.0, float(duration)))
    if rotations is not None:
        msg["rotations"] = max(0.05, min(50.0, float(rotations)))
    if turn_degrees is not None:
        msg["turn_degrees"] = max(1.0, min(720.0, float(turn_degrees)))
    if stop_on_color is not None:
        msg["stop_on_color"] = str(stop_on_color).strip().lower()
    return msg


def make_stop(msg_id: str | None = None) -> dict[str, Any]:
    return {"type": "stop", "id": msg_id or new_id()}


def make_reset_encoders(msg_id: str | None = None) -> dict[str, Any]:
    return {"type": "reset_encoders", "id": msg_id or new_id()}


def make_set_telemetry(
    enabled: bool = True,
    interval: float = 0.25,
    msg_id: str | None = None,
) -> dict[str, Any]:
    return {
        "type": "set_telemetry",
        "id": msg_id or new_id(),
        "enabled": bool(enabled),
        "interval": max(0.1, min(5.0, float(interval))),
    }


def make_beep(
    freq: int = 600,
    duration_ms: int = 120,
    msg_id: str | None = None,
) -> dict[str, Any]:
    return {
        "type": "beep",
        "id": msg_id or new_id(),
        "freq": max(100, min(4000, int(freq))),
        "duration_ms": max(30, min(1000, int(duration_ms))),
    }


def make_quit(msg_id: str | None = None) -> dict[str, Any]:
    return {"type": "quit", "id": msg_id or new_id()}
