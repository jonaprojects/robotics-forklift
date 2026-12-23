"""Speech-to-Text transcription via OpenAI Audio Transcriptions API (stdlib only)."""

from __future__ import annotations

import json
import os
import re
import time
import urllib.error
import urllib.request
import uuid
from typing import Any

from pc.nlp import load_dotenv

DEFAULT_TRANSCRIBE_MODEL = "gpt-4o-transcribe"
SUPPORTED_TRANSCRIBE_MODELS = ("gpt-4o-transcribe", "gpt-4o-mini-transcribe", "whisper-1")
DEFAULT_TTS_MODEL = "gpt-4o-mini-tts"
DEFAULT_TTS_VOICE = "coral"
VALID_TTS_VOICES = ("coral", "alloy", "ash", "ballad", "echo", "fable", "nova", "onyx", "sage", "shimmer", "verse")
MAX_AUDIO_BYTES = 20 * 1024 * 1024  # 20 MB safety cap
ROBOTICS_PROMPT = (
    "LEGO EV3 robot car voice commands: forward, backward, reverse, turn left, "
    "turn right, turn around, spin, stop, halt, beep, slowly, fast, 90 degrees, "
    "180 degrees, red, blue, green, yellow, black, white, brown, what color."
)

_ALLOWED_CHAR_RE = re.compile(
    r"^[A-Za-z0-9\u0590-\u05ff\s.,!?'\";:\-\(\)%°/\u2018\u2019\u201c\u201d\u2013\u2014\u05f3\u05f4]+$"
)
_KNOWN_NOISE_PHRASES = {
    "thank you for watching",
    "thanks for watching",
    "subscribe",
    "you",
    "bye",
    "mbc",
    "merci",
    "gracias",
    "danke",
    "תודה שצפיתם",
    "תודה רבה שצפיתם",
}


def filter_transcript(text: str, language: str | None = "en") -> tuple[str, str | None]:
    """Allow ONLY English (ASCII Latin) and Hebrew; reject all other scripts/languages."""
    cleaned = text.strip()
    if not cleaned:
        return "", None

    # Ban any character outside English ASCII, Hebrew, digits, and standard punctuation
    if not _ALLOWED_CHAR_RE.match(cleaned):
        return "", "filtered_non_en_he_characters"

    # Must contain at least one English or Hebrew letter (or digit)
    if not re.search(r"[A-Za-z\u0590-\u05ff0-9]", cleaned):
        return "", "filtered_punctuation_only"

    norm = re.sub(r"[^\w\u0590-\u05ff\s]", "", cleaned).strip().lower()
    if norm in _KNOWN_NOISE_PHRASES:
        return "", "filtered_noise_hallucination"

    return cleaned, None


MIME_TO_EXT = {
    "audio/webm": "webm",
    "audio/ogg": "ogg",
    "audio/mp4": "mp4",
    "audio/mpeg": "mp3",
    "audio/wav": "wav",
    "audio/x-wav": "wav",
}


def _build_multipart(
    fields: dict[str, str],
    file_field: str,
    filename: str,
    content_type: str,
    file_bytes: bytes,
) -> tuple[bytes, str]:
    boundary = f"----EV3FormBoundary{uuid.uuid4().hex}"
    parts: list[bytes] = []
    for name, value in fields.items():
        parts.append(
            f"--{boundary}\r\n"
            f'Content-Disposition: form-data; name="{name}"\r\n\r\n'
            f"{value}\r\n".encode("utf-8")
        )
    parts.append(
        f"--{boundary}\r\n"
        f'Content-Disposition: form-data; name="{file_field}"; filename="{filename}"\r\n'
        f"Content-Type: {content_type}\r\n\r\n".encode("utf-8")
    )
    parts.append(file_bytes)
    parts.append(f"\r\n--{boundary}--\r\n".encode("utf-8"))
    return b"".join(parts), f"multipart/form-data; boundary={boundary}"


def transcribe_audio(
    audio_bytes: bytes,
    content_type: str = "audio/webm",
    filename: str | None = None,
    model: str | None = None,
    language: str | None = "en",
    timeout: float = 20.0,
) -> dict[str, Any]:
    """Send recorded audio bytes to OpenAI Audio Transcriptions and return the text."""
    if not audio_bytes:
        raise ValueError("Empty audio recording")
    if len(audio_bytes) > MAX_AUDIO_BYTES:
        raise ValueError("Audio recording exceeds 20 MB limit")

    load_dotenv()
    api_key = (os.environ.get("CHATGPT_API_KEY") or os.environ.get("OPENAI_API_KEY") or "").strip()
    if not api_key:
        raise RuntimeError("CHATGPT_API_KEY is not configured in .env")

    model_name = (model or os.environ.get("CHATGPT_TRANSCRIBE_MODEL", DEFAULT_TRANSCRIBE_MODEL)).strip()
    base_mime = (content_type or "audio/webm").split(";")[0].strip().lower()
    ext = MIME_TO_EXT.get(base_mime, "webm")
    fname = filename or f"voice.{ext}"

    fields: dict[str, str] = {
        "model": model_name,
        "response_format": "json",
    }
    lang_norm = (language or "").strip().lower()
    if lang_norm and lang_norm != "auto":
        fields["language"] = lang_norm

    body, header_ct = _build_multipart(
        fields=fields,
        file_field="file",
        filename=fname,
        content_type=base_mime or "audio/webm",
        file_bytes=audio_bytes,
    )

    req = urllib.request.Request(
        "https://api.openai.com/v1/audio/transcriptions",
        data=body,
        headers={
            "Authorization": f"Bearer {api_key}",
            "Content-Type": header_ct,
        },
        method="POST",
    )

    t0 = time.perf_counter()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", "replace")[:300]
        raise RuntimeError(f"Transcription API HTTP {err.code}: {detail}") from err
    except urllib.error.URLError as err:
        raise RuntimeError(f"Transcription API network error: {err.reason}") from err

    latency_ms = round((time.perf_counter() - t0) * 1000.0, 1)
    raw_text = str(payload.get("text", "")).strip()
    filtered_text, filter_reason = filter_transcript(raw_text, language=language)
    out: dict[str, Any] = {
        "ok": True,
        "text": filtered_text,
        "model": model_name,
        "latency_ms": latency_ms,
    }
    if filter_reason:
        out["filtered"] = True
        out["filter_reason"] = filter_reason
        out["raw_text"] = raw_text
    return out


def synthesize_speech(
    text: str,
    voice: str = DEFAULT_TTS_VOICE,
    model: str | None = None,
    timeout: float = 20.0,
) -> tuple[bytes, str]:
    """Generate natural spoken audio (MP3) via OpenAI Audio Speech API."""
    cleaned = text.strip()
    if not cleaned:
        raise ValueError("Empty text for TTS")

    load_dotenv()
    api_key = (os.environ.get("CHATGPT_API_KEY") or os.environ.get("OPENAI_API_KEY") or "").strip()
    if not api_key:
        raise RuntimeError("CHATGPT_API_KEY is not configured in .env")

    model_name = (model or os.environ.get("CHATGPT_TTS_MODEL", DEFAULT_TTS_MODEL)).strip()
    voice_name = (voice or DEFAULT_TTS_VOICE).strip().lower()
    if voice_name not in VALID_TTS_VOICES:
        voice_name = DEFAULT_TTS_VOICE

    payload = {
        "model": model_name,
        "voice": voice_name,
        "input": cleaned[:1000],
        "response_format": "mp3",
    }
    if model_name.startswith("gpt-4o"):
        payload["instructions"] = "Speak naturally, concisely, and warmly as a friendly smart EV3 robot car."

    req = urllib.request.Request(
        "https://api.openai.com/v1/audio/speech",
        data=json.dumps(payload).encode("utf-8"),
        headers={
            "Authorization": f"Bearer {api_key}",
            "Content-Type": "application/json",
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.read(), "audio/mpeg"
    except urllib.error.HTTPError as err:
        detail = err.read().decode("utf-8", "replace")[:300]
        raise RuntimeError(f"TTS API HTTP {err.code}: {detail}") from err
    except urllib.error.URLError as err:
        raise RuntimeError(f"TTS API network error: {err.reason}") from err
