"""Hybrid Natural Language -> EV3 Action Plan parser (Local + Gemini API)."""

from __future__ import annotations

import json
import os
import re
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

from pc import protocol

VALID_COLORS = ("black", "blue", "green", "yellow", "red", "white", "brown")
MAX_STEPS = 12
DEFAULT_SPEED = 25.0
DEFAULT_DURATION = 1.0
DEFAULT_TURN_DEGREES = 90.0

SYSTEM_PROMPT = """You translate English commands for a LEGO EV3 differential-drive car into a JSON action plan.
Hardware:
- Two drive motors (forward, backward, turn_left, turn_right).
- One floor-facing color sensor that detects: black, blue, green, yellow, red, white, brown.
- One speaker (beep).

Return ONLY a JSON object with this exact shape:
{
  "summary": "Short 1-sentence description of what the car will do",
  "steps": [
    ... list of 1 to 12 step objects ...
  ]
}

Allowed step objects:
1. Drive action:
   {"type": "action", "action": "forward"|"backward"|"turn_left"|"turn_right", "speed": 15..55, "duration": 0.2..10.0, "rotations": 0.2..10.0, "turn_degrees": 15..360, "stop_on_color": "red"|"blue"|"green"|"yellow"|"black"|"white"|"brown"}
   - Include ONLY the relevant stop condition(s): use "duration" for timed moves, "turn_degrees" for turns (e.g. 90 for a normal turn, 180 for turn around, 360 for spin), "rotations" if rotations are mentioned, and "stop_on_color" if a floor color target is mentioned.
   - Default speed is 25 (slow=15, fast=45).
2. Stop immediately:
   {"type": "stop"}
3. Beep:
   {"type": "beep", "freq": 200..2000, "duration_ms": 50..600}
4. Query robot info / color sensor:
   {"type": "get_info", "detailed": false}
5. Reset wheel encoders:
   {"type": "reset_encoders"}

If the user asks for something fun like a dance, wiggle, square, or celebration, compose it from short safe actions and beeps. Never invent unsupported step types."""


def load_dotenv(env_path: Path | None = None) -> None:
    """Load KEY=VALUE pairs from .env into os.environ without overriding existing vars."""
    path = env_path or (Path(__file__).resolve().parent.parent / ".env")
    if not path.exists():
        return
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        value = value.strip().strip('"').strip("'")
        if key and key not in os.environ:
            os.environ[key] = value


load_dotenv()


def has_gemini_key() -> bool:
    load_dotenv()
    return bool(os.environ.get("GEMINI_API_KEY", "").strip())


def has_chatgpt_key() -> bool:
    load_dotenv()
    return bool((os.environ.get("CHATGPT_API_KEY") or os.environ.get("OPENAI_API_KEY") or "").strip())


SUPPORTED_GEMINI_MODELS = [
    "gemini-3.5-flash-lite",
    "gemini-3.5-flash",
    "gemini-3.6-flash",
    "gemini-3.7-flash",
    "gemini-3.8-flash",
    "gemini-4-neon",
    "gemini-4-argon",
    "gemini-4-carbon",
    "gemini-4-hydrogen",
    "gemini-robotics-er-2-preview",
    "gemini-flash-latest",
    "gemini-pro-latest",
]

SUPPORTED_CHATGPT_MODELS = [
    "gpt-6-luna",
    "gpt-6-sol",
    "gpt-6-astra",
    "gpt-6.1-sol",
    "gpt-6.1-terra",
    "gpt-6.2-sol",
    "gpt-6.2-astra",
    "gpt-6.3-astra",
    "gpt-5.4-mini",
    "gpt-5.4-nano",
    "gpt-4o-mini",
    "gpt-4o",
]


def _ordered_models(default_model: str, supported: list[str]) -> list[str]:
    result = [default_model] if default_model else []
    for m in supported:
        if m not in result:
            result.append(m)
    return result


def get_provider_info() -> dict[str, Any]:
    load_dotenv()
    g_default = os.environ.get("GEMINI_MODEL", "gemini-3.5-flash-lite").strip()
    c_default = os.environ.get("CHATGPT_MODEL", "gpt-6-luna").strip()
    return {
        "gemini_configured": has_gemini_key(),
        "gemini_model": g_default,
        "gemini_models": _ordered_models(g_default, SUPPORTED_GEMINI_MODELS),
        "chatgpt_configured": has_chatgpt_key(),
        "chatgpt_model": c_default,
        "chatgpt_models": _ordered_models(c_default, SUPPORTED_CHATGPT_MODELS),
    }


def validate_steps(raw_steps: Any) -> list[dict[str, Any]]:
    """Validate and clamp a list of step dicts into safe protocol-compatible steps."""
    if not isinstance(raw_steps, list) or not raw_steps:
        raise ValueError("Plan must contain a non-empty 'steps' list")

    validated: list[dict[str, Any]] = []
    for raw in raw_steps[:MAX_STEPS]:
        if not isinstance(raw, dict):
            raise ValueError("Each step must be a JSON object")
        step_type = str(raw.get("type", "action")).strip().lower()

        if step_type == "stop" or raw.get("action") == "stop":
            validated.append({"type": "stop"})
            continue

        if step_type == "beep":
            freq = max(100, min(4000, int(raw.get("freq", 650))))
            dur = max(30, min(1000, int(raw.get("duration_ms", 140))))
            validated.append({"type": "beep", "freq": freq, "duration_ms": dur})
            continue

        if step_type == "get_info":
            validated.append({"type": "get_info", "detailed": bool(raw.get("detailed", False))})
            continue

        if step_type == "reset_encoders":
            validated.append({"type": "reset_encoders"})
            continue

        if step_type == "action":
            action = str(raw.get("action", "")).strip().lower()
            if action not in protocol.VALID_ACTIONS:
                raise ValueError(f"Unsupported action '{action}'")
            speed = max(10.0, min(65.0, abs(float(raw.get("speed", DEFAULT_SPEED)))))
            step: dict[str, Any] = {
                "type": "action",
                "action": action,
                "speed": round(speed, 1),
            }
            if raw.get("duration") is not None:
                step["duration"] = round(max(0.1, min(15.0, float(raw["duration"]))), 2)
            if raw.get("rotations") is not None:
                step["rotations"] = round(max(0.1, min(20.0, float(raw["rotations"]))), 2)
            if raw.get("turn_degrees") is not None:
                step["turn_degrees"] = round(max(5.0, min(720.0, float(raw["turn_degrees"]))), 1)
            if raw.get("stop_on_color") is not None:
                color = str(raw["stop_on_color"]).strip().lower()
                if color in VALID_COLORS:
                    step["stop_on_color"] = color
            # Ensure at least one termination condition exists
            if not any(k in step for k in ("duration", "rotations", "turn_degrees", "stop_on_color")):
                if action in ("turn_left", "turn_right"):
                    step["turn_degrees"] = DEFAULT_TURN_DEGREES
                else:
                    step["duration"] = DEFAULT_DURATION
            validated.append(step)
            continue

        raise ValueError(f"Unsupported step type '{step_type}'")

    return validated


def _extract_speed(clause: str) -> float:
    m = re.search(r"(?:speed|at)\s+(\d{1,3})\s*%?", clause)
    if m:
        return max(10.0, min(65.0, float(m.group(1))))
    if re.search(r"\b(very\s+fast|full\s+speed|sprint)\b", clause):
        return 55.0
    if re.search(r"\b(fast|quick|quickly|rapidly)\b", clause):
        return 42.0
    if re.search(r"\b(very\s+slow|crawl|creep)\b", clause):
        return 12.0
    if re.search(r"\b(slow|slowly|carefully|gently)\b", clause):
        return 16.0
    return DEFAULT_SPEED


def _extract_duration(clause: str) -> float | None:
    m = re.search(r"(\d+(?:\.\d+)?)\s*(?:seconds?|secs?|s\b)", clause)
    if m:
        return float(m.group(1))
    if re.search(r"\b(a\s+bit|a\s+little|slightly|briefly|short)\b", clause):
        return 0.6
    if re.search(r"\b(a\s+lot|far|long)\b", clause):
        return 2.2
    return None


def _extract_rotations(clause: str) -> float | None:
    m = re.search(r"(\d+(?:\.\d+)?)\s*(?:rotations?|rots?|wheel\s+turns?)", clause)
    if m:
        return float(m.group(1))
    return None


def _extract_degrees(clause: str) -> float | None:
    m = re.search(r"(\d+(?:\.\d+)?)\s*(?:degrees?|deg|°)", clause)
    if m:
        return float(m.group(1))
    if re.search(r"\b(full\s+turn|full\s+circle|360)\b", clause):
        return 360.0
    if re.search(r"\b(half\s+turn|u-?turn|turn\s+around|180)\b", clause):
        return 180.0
    if re.search(r"\b(quarter\s+turn|90)\b", clause):
        return 90.0
    return None


def _extract_color(clause: str) -> str | None:
    color_pattern = "|".join(VALID_COLORS)
    m = re.search(
        rf"(?:until(?:\s+you\s+see|\s+it\s+sees|\s+we\s+see)?|stop\s+(?:on|at)|find|to(?:\s+the)?|see)\s+(?:the\s+)?({color_pattern})\b",
        clause,
    )
    if m:
        return m.group(1)
    return None


def _parse_single_clause(clause: str) -> list[dict[str, Any]] | None:
    c = clause.strip().lower()
    if not c:
        return []

    # Immediate stop
    if re.search(r"\b(stop|halt|freeze|brake|abort|cancel)\b", c) and not re.search(r"\bstop\s+(?:on|at)\b", c):
        return [{"type": "stop"}]

    # Info / color check
    if re.search(r"\b(what\s+color|check\s+color|status|info|telemetry|where\s+are\s+you|encoders?)\b", c) and not re.search(r"\breset\b", c):
        return [{"type": "get_info", "detailed": False}]

    # Reset encoders
    if re.search(r"\b(reset|zero|clear)\s+(?:the\s+)?encoders?\b", c):
        return [{"type": "reset_encoders"}]

    # Beep / honk
    if re.search(r"\b(beep|honk|sound|chirp)\b", c) and not re.search(r"\b(forward|back|left|right|turn|spin|square|dance|wiggle)\b", c):
        return [{"type": "beep", "freq": 700, "duration_ms": 150}]

    # Fun built-in macros
    if re.search(r"\b(do\s+a\s+square|drive\s+in\s+a\s+square|square)\b", c):
        spd = _extract_speed(c)
        steps: list[dict[str, Any]] = []
        for _ in range(4):
            steps.append({"type": "action", "action": "forward", "speed": spd, "duration": 1.0})
            steps.append({"type": "action", "action": "turn_right", "speed": spd, "turn_degrees": 90.0})
        return steps

    if re.search(r"\b(wiggle|dance|celebrate)\b", c):
        return [
            {"type": "action", "action": "turn_left", "speed": 30.0, "turn_degrees": 35.0},
            {"type": "action", "action": "turn_right", "speed": 30.0, "turn_degrees": 70.0},
            {"type": "action", "action": "turn_left", "speed": 30.0, "turn_degrees": 35.0},
            {"type": "beep", "freq": 880, "duration_ms": 150},
        ]

    speed = _extract_speed(c)
    duration = _extract_duration(c)
    rotations = _extract_rotations(c)
    degrees = _extract_degrees(c)
    color = _extract_color(c)

    action: str | None = None
    if re.search(r"\b(spin(?:\s+around)?)\b", c):
        action = "turn_left" if "left" in c else "turn_right"
        degrees = degrees or 360.0
    elif re.search(r"\b(turn\s+around|u-?turn)\b", c):
        action = "turn_left" if "left" in c else "turn_right"
        degrees = degrees or 180.0
    elif re.search(r"\b(left)\b", c):
        action = "turn_left"
    elif re.search(r"\b(right)\b", c):
        action = "turn_right"
    elif re.search(r"\b(backward|backwards|back\s+up|reverse|go\s+back|move\s+back|back)\b", c):
        action = "backward"
    elif re.search(r"\b(forward|forwards|ahead|straight|advance|go|drive|move)\b", c):
        action = "forward"

    if action is None:
        return None

    step: dict[str, Any] = {"type": "action", "action": action, "speed": speed}
    if duration is not None:
        step["duration"] = duration
    if rotations is not None:
        step["rotations"] = rotations
    if degrees is not None and action in ("turn_left", "turn_right"):
        step["turn_degrees"] = degrees
    if color is not None:
        step["stop_on_color"] = color
    if not any(k in step for k in ("duration", "rotations", "turn_degrees", "stop_on_color")):
        if action in ("turn_left", "turn_right"):
            step["turn_degrees"] = DEFAULT_TURN_DEGREES
        else:
            step["duration"] = DEFAULT_DURATION

    return [step]


def parse_local(text: str) -> dict[str, Any]:
    """Deterministic, instant offline English -> EV3 plan parser."""
    cleaned = text.strip()
    if not cleaned:
        return {"ok": False, "error": "Empty command", "parser": "local", "steps": []}

    # Split compound instructions cleanly
    clauses = re.split(
        r"\s*(?:,\s*and\s+then|,\s*then|\band\s+then\b|\bafter\s+that\b|\bthen\b|[;,])\s*",
        cleaned,
        flags=re.IGNORECASE,
    )
    expanded_clauses: list[str] = []
    for cl in clauses:
        sub = re.split(
            r"\s+\band\b\s+(?=(?:go|move|drive|turn|spin|stop|halt|beep|honk|reverse|back|check|reset|wiggle|dance)\b)",
            cl,
            flags=re.IGNORECASE,
        )
        expanded_clauses.extend(s for s in sub if s.strip())

    all_steps: list[dict[str, Any]] = []
    for cl in expanded_clauses:
        parsed = _parse_single_clause(cl)
        if parsed is None:
            return {
                "ok": False,
                "error": f"Could not locally parse clause: '{cl}'",
                "parser": "local",
                "steps": [],
            }
        all_steps.extend(parsed)

    validated = validate_steps(all_steps)
    summary = " → ".join(
        s["action"] if s["type"] == "action" else s["type"] for s in validated
    )
    return {
        "ok": True,
        "parser": "local",
        "summary": summary,
        "steps": validated,
        "text": cleaned,
    }


def parse_gemini(
    text: str,
    api_key: str | None = None,
    model: str | None = None,
    timeout: float = 12.0,
) -> dict[str, Any]:
    """Use the Gemini REST API (JSON mode) to compile natural English into EV3 steps."""
    load_dotenv()
    key = (api_key or os.environ.get("GEMINI_API_KEY", "")).strip()
    if not key:
        raise RuntimeError("GEMINI_API_KEY is not configured")
    model_name = (model or os.environ.get("GEMINI_MODEL", "gemini-3.5-flash-lite")).strip()

    url = (
        f"https://generativelanguage.googleapis.com/v1beta/models/"
        f"{model_name}:generateContent?key={key}"
    )
    body = {
        "system_instruction": {"parts": [{"text": SYSTEM_PROMPT}]},
        "contents": [{"role": "user", "parts": [{"text": text.strip()}]}],
        "generationConfig": {
            "temperature": 0.1,
            "responseMimeType": "application/json",
        },
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", "replace")[:300]
        raise RuntimeError(f"Gemini API HTTP {err.code}: {detail}") from err
    except urllib.error.URLError as err:
        raise RuntimeError(f"Gemini API network error: {err.reason}") from err

    try:
        raw_text = payload["candidates"][0]["content"]["parts"][0]["text"]
        parsed = json.loads(raw_text)
    except (KeyError, IndexError, ValueError) as err:
        raise RuntimeError(f"Unexpected Gemini response format: {err}") from err

    steps = validate_steps(parsed.get("steps"))
    return {
        "ok": True,
        "parser": f"gemini ({model_name})",
        "summary": str(parsed.get("summary") or "Executing Gemini plan"),
        "steps": steps,
        "text": text.strip(),
    }


def parse_chatgpt(
    text: str,
    api_key: str | None = None,
    model: str | None = None,
    timeout: float = 15.0,
) -> dict[str, Any]:
    """Use the OpenAI / ChatGPT REST API (JSON mode) to compile English into EV3 steps."""
    load_dotenv()
    key = (
        api_key
        or os.environ.get("CHATGPT_API_KEY")
        or os.environ.get("OPENAI_API_KEY")
        or ""
    ).strip()
    if not key:
        raise RuntimeError("CHATGPT_API_KEY is not configured")
    model_name = (model or os.environ.get("CHATGPT_MODEL", "gpt-6-luna")).strip()

    url = "https://api.openai.com/v1/chat/completions"
    body = {
        "model": model_name,
        "response_format": {"type": "json_object"},
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": text.strip()},
        ],
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={
            "Content-Type": "application/json",
            "Authorization": f"Bearer {key}",
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", "replace")[:300]
        raise RuntimeError(f"ChatGPT API HTTP {err.code}: {detail}") from err
    except urllib.error.URLError as err:
        raise RuntimeError(f"ChatGPT API network error: {err.reason}") from err

    try:
        raw_text = payload["choices"][0]["message"]["content"]
        parsed = json.loads(raw_text)
    except (KeyError, IndexError, ValueError, TypeError) as err:
        raise RuntimeError(f"Unexpected ChatGPT response format: {err}") from err

    steps = validate_steps(parsed.get("steps"))
    return {
        "ok": True,
        "parser": f"chatgpt ({model_name})",
        "summary": str(parsed.get("summary") or "Executing ChatGPT plan"),
        "steps": steps,
        "text": text.strip(),
    }


def parse_natural_language(
    text: str,
    mode: str = "auto",
    model: str | None = None,
) -> dict[str, Any]:
    """Main entry point for Phase 1 & Phase 2.

    Modes:
      - 'auto' / 'auto_gemini': Local first; escalate unknown phrases to Gemini.
      - 'auto_chatgpt': Local first; escalate unknown phrases to ChatGPT.
      - 'local': Offline deterministic parser only.
      - 'gemini' / 'llm': Prefer Gemini API, fall back to local on failure.
      - 'chatgpt' / 'openai': Prefer ChatGPT API, fall back to local on failure.
    """
    cleaned = text.strip()
    if not cleaned:
        return {"ok": False, "error": "Please enter a command.", "steps": []}

    mode_norm = (mode or "auto").strip().lower()
    model_opt = model.strip() if isinstance(model, str) and model.strip() else None

    # Safety fast-path: "stop" ALWAYS executes locally in <1 ms
    if re.fullmatch(r"\s*(stop|halt|freeze|brake|emergency\s+stop)[!.]*\s*", cleaned, re.IGNORECASE):
        return parse_local("stop")

    if mode_norm == "local":
        return parse_local(cleaned)

    if mode_norm in ("llm", "gemini"):
        try:
            return parse_gemini(cleaned, model=model_opt)
        except Exception as err:
            fallback = parse_local(cleaned)
            if fallback["ok"]:
                fallback["note"] = f"Gemini unavailable ({err}); used local fallback"
                return fallback
            return {"ok": False, "error": str(err), "parser": "gemini", "steps": []}

    if mode_norm in ("chatgpt", "openai"):
        try:
            return parse_chatgpt(cleaned, model=model_opt)
        except Exception as err:
            fallback = parse_local(cleaned)
            if fallback["ok"]:
                fallback["note"] = f"ChatGPT unavailable ({err}); used local fallback"
                return fallback
            return {"ok": False, "error": str(err), "parser": "chatgpt", "steps": []}

    # Auto modes: try local first; escalate to chosen LLM if local can't parse it
    local_res = parse_local(cleaned)
    if local_res["ok"]:
        return local_res

    prefer_chatgpt = mode_norm == "auto_chatgpt"
    if prefer_chatgpt and has_chatgpt_key():
        try:
            return parse_chatgpt(cleaned, model=model_opt)
        except Exception as err:
            return {
                "ok": False,
                "error": f"Local parser failed and ChatGPT error: {err}",
                "parser": "auto_chatgpt",
                "steps": [],
            }

    if has_gemini_key():
        try:
            return parse_gemini(cleaned, model=model_opt)
        except Exception as err:
            return {
                "ok": False,
                "error": f"Local parser failed and Gemini error: {err}",
                "parser": "auto",
                "steps": [],
            }

    if has_chatgpt_key():
        try:
            return parse_chatgpt(cleaned, model=model_opt)
        except Exception as err:
            return {
                "ok": False,
                "error": f"Local parser failed and ChatGPT error: {err}",
                "parser": "auto",
                "steps": [],
            }

    return local_res


CHAT_SYSTEM_PROMPT = """You are the onboard AI brain of a LEGO EV3 differential-drive car chatting live with humans.
You have:
- Two drive motors (forward, backward, turn_left, turn_right).
- One floor-facing color sensor (detects: black, blue, green, yellow, red, white, brown).
- One speaker (beep).

You will receive the live robot telemetry context and the recent conversation history so you can handle follow-ups like "do that again", "faster", "turn the other way", or questions like "what color are you on?".

Return ONLY a JSON object with this exact shape:
{
  "reply": "Friendly, concise 1-2 sentence response in first person as the EV3 car, STRICTLY in English or Hebrew only (matching whichever of those two languages the user used). Always keep JSON keys and action/color values in English.",
  "steps": [
    ... 0 to 12 step objects (use [] if the user is only asking a question or chatting) ...
  ]
}

STRICT LANGUAGE RULE:
- You ONLY speak and understand English and Hebrew. NEVER reply in any other language (never Spanish, French, Russian, Chinese, Arabic, German, etc.).
- If the user's message appears garbled, misheard, or in any other language, do NOT move the car (return "steps": []) and politely ask them to repeat themselves in English (or Hebrew if the conversation is in Hebrew).

Allowed step objects:
1. {"type": "action", "action": "forward"|"backward"|"turn_left"|"turn_right", "speed": 15..55, "duration": 0.2..10.0, "rotations": 0.2..10.0, "turn_degrees": 15..360, "stop_on_color": "red"|"blue"|"green"|"yellow"|"black"|"white"|"brown"}
   - Include ONLY relevant stop condition(s). Default speed is 25 (slow=15, fast=45).
2. {"type": "stop"}
3. {"type": "beep", "freq": 200..2000, "duration_ms": 50..600}
4. {"type": "get_info", "detailed": false}
5. {"type": "reset_encoders"}

Never invent unsupported step types."""


def _validate_chat_steps(raw_steps: Any) -> list[dict[str, Any]]:
    if raw_steps is None or raw_steps == []:
        return []
    return validate_steps(raw_steps)


def _chat_gemini(
    message: str,
    history: list[dict[str, Any]],
    robot_status: dict[str, Any],
    model: str | None = None,
    timeout: float = 15.0,
) -> dict[str, Any]:
    load_dotenv()
    key = os.environ.get("GEMINI_API_KEY", "").strip()
    if not key:
        raise RuntimeError("GEMINI_API_KEY is not configured")
    model_name = (model or os.environ.get("GEMINI_MODEL", "gemini-3.5-flash-lite")).strip()

    contents: list[dict[str, Any]] = []
    for turn in history[-10:]:
        role = "model" if turn.get("role") == "assistant" else "user"
        text = str(turn.get("content", "")).strip()
        if text:
            contents.append({"role": role, "parts": [{"text": text}]})

    user_payload = (
        f"[Live EV3 Telemetry: {json.dumps(robot_status, separators=(',', ':'))}]\n"
        f"User: {message.strip()}"
    )
    contents.append({"role": "user", "parts": [{"text": user_payload}]})

    url = (
        f"https://generativelanguage.googleapis.com/v1beta/models/"
        f"{model_name}:generateContent?key={key}"
    )
    body = {
        "system_instruction": {"parts": [{"text": CHAT_SYSTEM_PROMPT}]},
        "contents": contents,
        "generationConfig": {
            "temperature": 0.2,
            "responseMimeType": "application/json",
        },
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", "replace")[:300]
        raise RuntimeError(f"Gemini API HTTP {err.code}: {detail}") from err
    except urllib.error.URLError as err:
        raise RuntimeError(f"Gemini API network error: {err.reason}") from err

    raw_text = payload["candidates"][0]["content"]["parts"][0]["text"]
    parsed = json.loads(raw_text)
    steps = _validate_chat_steps(parsed.get("steps"))
    return {
        "ok": True,
        "parser": f"gemini ({model_name})",
        "reply": str(parsed.get("reply") or "On it!"),
        "steps": steps,
    }


def _chat_chatgpt(
    message: str,
    history: list[dict[str, Any]],
    robot_status: dict[str, Any],
    model: str | None = None,
    timeout: float = 15.0,
) -> dict[str, Any]:
    load_dotenv()
    key = (os.environ.get("CHATGPT_API_KEY") or os.environ.get("OPENAI_API_KEY") or "").strip()
    if not key:
        raise RuntimeError("CHATGPT_API_KEY is not configured")
    model_name = (model or os.environ.get("CHATGPT_MODEL", "gpt-6-luna")).strip()

    messages: list[dict[str, str]] = [{"role": "system", "content": CHAT_SYSTEM_PROMPT}]
    for turn in history[-10:]:
        role = "assistant" if turn.get("role") == "assistant" else "user"
        text = str(turn.get("content", "")).strip()
        if text:
            messages.append({"role": role, "content": text})

    user_payload = (
        f"[Live EV3 Telemetry: {json.dumps(robot_status, separators=(',', ':'))}]\n"
        f"User: {message.strip()}"
    )
    messages.append({"role": "user", "content": user_payload})

    req = urllib.request.Request(
        "https://api.openai.com/v1/chat/completions",
        data=json.dumps({
            "model": model_name,
            "response_format": {"type": "json_object"},
            "messages": messages,
        }).encode("utf-8"),
        headers={
            "Content-Type": "application/json",
            "Authorization": f"Bearer {key}",
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", "replace")[:300]
        raise RuntimeError(f"ChatGPT API HTTP {err.code}: {detail}") from err
    except urllib.error.URLError as err:
        raise RuntimeError(f"ChatGPT API network error: {err.reason}") from err

    raw_text = payload["choices"][0]["message"]["content"]
    parsed = json.loads(raw_text)
    steps = _validate_chat_steps(parsed.get("steps"))
    return {
        "ok": True,
        "parser": f"chatgpt ({model_name})",
        "reply": str(parsed.get("reply") or "On it!"),
        "steps": steps,
    }


def chat_with_car(
    message: str,
    history: list[dict[str, Any]] | None = None,
    robot_status: dict[str, Any] | None = None,
    provider: str = "chatgpt",
    model: str | None = None,
) -> dict[str, Any]:
    """Conversational chat endpoint with history + live EV3 telemetry context."""
    cleaned = message.strip()
    if not cleaned:
        return {"ok": False, "error": "Empty message", "steps": []}

    # Emergency stop fast-path (< 1 ms) — English & Hebrew
    if re.fullmatch(r"\s*(stop|halt|freeze|brake|emergency\s+stop|עצור|תעצור|סטופ)[!.]*\s*", cleaned, re.IGNORECASE):
        return {
            "ok": True,
            "parser": "local (instant stop)",
            "reply": "עוצר מיד!" if any("\u0590" <= ch <= "\u05ff" for ch in cleaned) else "Stopping immediately!",
            "steps": [{"type": "stop"}],
        }

    prov = (provider or "chatgpt").strip().lower()
    model_opt = model.strip() if isinstance(model, str) and model.strip() else None
    hist = history or []
    status = robot_status or {}

    if prov == "local":
        res = parse_local(cleaned)
        if res["ok"]:
            return {
                "ok": True,
                "parser": "local",
                "reply": f"Executing: {res['summary']}",
                "steps": res["steps"],
            }
        return {
            "ok": True,
            "parser": "local",
            "reply": "I'm in Local Offline mode and didn't recognize that command. Try 'forward 1s', 'turn right 90', or switch to ChatGPT/Gemini!",
            "steps": [],
        }

    try:
        if prov in ("chatgpt", "openai"):
            return _chat_chatgpt(cleaned, hist, status, model=model_opt)
        return _chat_gemini(cleaned, hist, status, model=model_opt)
    except Exception as err:
        # Graceful fallback to local parser if LLM is unreachable
        fallback = parse_local(cleaned)
        if fallback["ok"]:
            return {
                "ok": True,
                "parser": "local (fallback)",
                "reply": f"LLM unavailable ({err}), executing locally: {fallback['summary']}",
                "steps": fallback["steps"],
            }
        return {"ok": False, "error": str(err), "parser": prov, "steps": []}
