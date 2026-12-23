"""Phase 0 Flask web console and REST API for the EV3 JSON-TCP bridge."""

from __future__ import annotations

import argparse
from pathlib import Path
from threading import Lock, Thread
from typing import Any

from flask import Flask, Response, jsonify, render_template, request

from pc import nlp, protocol, speech
from pc.bridge import EV3Bridge, EV3NotConnectedError, EV3TimeoutError


class PlanRunner:
    """Executes compiled NL action plans in a background thread so STOP stays instant."""

    def __init__(self, bridge: EV3Bridge) -> None:
        self.bridge = bridge
        self._lock = Lock()
        self._state: dict[str, Any] = {
            "running": False,
            "text": None,
            "parser": None,
            "summary": None,
            "steps": [],
            "current_step": -1,
            "results": [],
            "error": None,
        }

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    def start_plan(self, plan: dict[str, Any]) -> None:
        # Cancel any prior running plan cleanly
        if self.bridge.connected:
            try:
                self.bridge.stop()
            except Exception:
                pass

        with self._lock:
            self._state = {
                "running": True,
                "text": plan.get("text"),
                "parser": plan.get("parser"),
                "summary": plan.get("summary"),
                "steps": plan.get("steps", []),
                "current_step": 0,
                "results": [],
                "error": None,
            }

        def worker() -> None:
            def on_step(idx: int, _step: dict[str, Any], res: dict[str, Any] | None) -> None:
                with self._lock:
                    self._state["current_step"] = idx
                    if res is not None:
                        self._state["results"] = list(self._state["results"]) + [res]

            try:
                self.bridge.run_sequence(plan["steps"], on_step=on_step)
            except Exception as err:
                with self._lock:
                    self._state["error"] = str(err)
            finally:
                with self._lock:
                    self._state["running"] = False

        Thread(target=worker, name="nl-plan-runner", daemon=True).start()


def create_app(bridge: EV3Bridge) -> Flask:
    root_dir = Path(__file__).resolve().parent.parent
    app = Flask(__name__, template_folder=str(root_dir / "templates"))
    app.config["TEMPLATES_AUTO_RELOAD"] = True
    app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 0
    runner = PlanRunner(bridge)
    chat_lock = Lock()
    chat_history: list[dict[str, Any]] = []

    def handle_error(err: Exception):
        if isinstance(err, EV3NotConnectedError):
            return jsonify({"ok": False, "error": str(err)}), 503
        if isinstance(err, EV3TimeoutError):
            return jsonify({"ok": False, "error": str(err)}), 504
        if isinstance(err, ValueError):
            return jsonify({"ok": False, "error": str(err)}), 400
        return jsonify({"ok": False, "error": str(err)}), 500

    @app.get("/")
    def index():
        return render_template("index.html")

    @app.get("/chat")
    def chat_page():
        return render_template("chat.html")

    @app.get("/phone")
    def phone_page():
        return render_template("phone.html")

    @app.get("/gestures")
    def gestures_page():
        return render_template("gestures.html")

    @app.post("/api/chat")
    def api_chat():
        data: dict[str, Any] = request.get_json(silent=True) or {}
        message = str(data.get("message", "")).strip()
        provider = str(data.get("provider", "chatgpt")).strip().lower()
        model = data.get("model")
        execute = bool(data.get("execute", True))
        if not message:
            return jsonify({"ok": False, "error": "Please enter a message."}), 400

        with chat_lock:
            history_copy = list(chat_history)

        snap = bridge.status_snapshot()
        robot_ctx = {
            "connected": snap["connected"],
            "state": snap["telemetry"].get("state"),
            "color": snap["telemetry"].get("color"),
            "encoders": snap["telemetry"].get("encoders"),
        }

        res = nlp.chat_with_car(
            message=message,
            history=history_copy,
            robot_status=robot_ctx,
            provider=provider,
            model=model,
        )
        if not res.get("ok"):
            return jsonify(res), 400

        steps = res.get("steps") or []
        if execute and steps:
            if not bridge.connected:
                res["executed"] = False
                res["warning"] = "EV3 is not connected, so actions were not executed."
            else:
                runner.start_plan({
                    "text": message,
                    "parser": res.get("parser"),
                    "summary": res.get("reply"),
                    "steps": steps,
                })
                res["executed"] = True
        else:
            res["executed"] = False

        # Save turn to conversation history (include compiled steps so follow-ups like "do that again" work!)
        assistant_mem = res.get("reply", "")
        if steps:
            assistant_mem += f" [Executed steps: {steps}]"
        with chat_lock:
            chat_history.append({"role": "user", "content": message})
            chat_history.append({"role": "assistant", "content": assistant_mem})
            if len(chat_history) > 20:
                del chat_history[:-20]

        return jsonify(res)

    @app.post("/api/chat/reset")
    def api_chat_reset():
        with chat_lock:
            chat_history.clear()
        return jsonify({"ok": True})

    @app.post("/api/transcribe")
    def api_transcribe():
        audio_file = request.files.get("audio")
        if audio_file is None:
            return jsonify({"ok": False, "error": "Missing 'audio' file upload"}), 400
        audio_bytes = audio_file.read()
        content_type = audio_file.mimetype or "audio/webm"
        filename = audio_file.filename or "voice.webm"
        model = request.form.get("model") or None
        language = request.form.get("language") or "en"
        try:
            result = speech.transcribe_audio(
                audio_bytes=audio_bytes,
                content_type=content_type,
                filename=filename,
                model=model,
                language=language,
            )
            return jsonify(result)
        except Exception as err:
            return handle_error(err)

    @app.post("/api/tts")
    def api_tts():
        data: dict[str, Any] = request.get_json(silent=True) or {}
        text = str(data.get("text", "")).strip()
        voice = str(data.get("voice", speech.DEFAULT_TTS_VOICE)).strip()
        model = data.get("model") or None
        if not text:
            return jsonify({"ok": False, "error": "Missing 'text' for TTS"}), 400
        try:
            audio_bytes, mime = speech.synthesize_speech(text=text, voice=voice, model=model)
            return Response(audio_bytes, mimetype=mime)
        except Exception as err:
            return handle_error(err)

    @app.get("/api/status")
    def api_status():
        return jsonify({
            "status": bridge.status_snapshot(),
            "messages": bridge.recent_messages(30),
            "nl": {
                **nlp.get_provider_info(),
                "runner": runner.snapshot(),
            },
        })

    @app.post("/api/nl")
    def api_nl():
        data: dict[str, Any] = request.get_json(silent=True) or {}
        text = str(data.get("text", "")).strip()
        mode = str(data.get("mode", "auto")).strip().lower()
        model = data.get("model")
        execute = bool(data.get("execute", True))
        if not text:
            return jsonify({"ok": False, "error": "Please enter a command."}), 400

        plan = nlp.parse_natural_language(text, mode=mode, model=model)
        if not plan.get("ok"):
            return jsonify(plan), 400

        if execute:
            if not bridge.connected:
                plan["executed"] = False
                plan["warning"] = "Parsed successfully, but EV3 is not connected."
                return jsonify(plan), 200
            runner.start_plan(plan)
            plan["executed"] = True
        else:
            plan["executed"] = False
        return jsonify(plan)

    @app.post("/api/ping")
    def api_ping():
        try:
            return jsonify(bridge.ping())
        except Exception as err:
            return handle_error(err)

    @app.get("/api/info")
    def api_info():
        detailed = request.args.get("detailed", "false").lower() in ("1", "true", "yes")
        try:
            return jsonify(bridge.get_info(detailed=detailed))
        except Exception as err:
            return handle_error(err)

    @app.post("/api/drive")
    def api_drive():
        data: dict[str, Any] = request.get_json(silent=True) or {}
        try:
            left = float(data.get("left", 0))
            right = float(data.get("right", 0))
            timeout = float(data.get("timeout", 0.4))
            bridge.drive(left=left, right=right, timeout=timeout, wait_ack=False)
            return jsonify({"ok": True})
        except Exception as err:
            return handle_error(err)

    @app.post("/api/action")
    def api_action():
        data: dict[str, Any] = request.get_json(silent=True) or {}
        try:
            res = bridge.run_action(
                action=str(data.get("action", "")),
                speed=float(data.get("speed", 25)),
                duration=data.get("duration"),
                rotations=data.get("rotations"),
                turn_degrees=data.get("turn_degrees"),
                stop_on_color=data.get("stop_on_color"),
                wait_done=bool(data.get("wait_done", False)),
            )
            return jsonify(res)
        except Exception as err:
            return handle_error(err)

    @app.post("/api/stop")
    def api_stop():
        try:
            return jsonify(bridge.stop())
        except Exception as err:
            return handle_error(err)

    @app.post("/api/reset_encoders")
    def api_reset_encoders():
        try:
            return jsonify(bridge.reset_encoders())
        except Exception as err:
            return handle_error(err)

    @app.post("/api/beep")
    def api_beep():
        data: dict[str, Any] = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.beep(int(data.get("freq", 600)), int(data.get("duration_ms", 120))))
        except Exception as err:
            return handle_error(err)

    @app.post("/api/raw")
    def api_raw():
        """Send an arbitrary JSON protocol message for debugging/experimentation."""
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or "type" not in data:
            return jsonify({"ok": False, "error": "JSON object with 'type' required"}), 400
        try:
            return jsonify(bridge.send_request(data))
        except Exception as err:
            return handle_error(err)

    return app


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="EV3 PC JSON-TCP Bridge & Phase 0 Console")
    parser.add_argument("--ev3-host", default=protocol.DEFAULT_PC_HOST, help="PC Bluetooth PAN IP to bind TCP server")
    parser.add_argument("--ev3-port", type=int, default=protocol.DEFAULT_TCP_PORT, help="TCP port for EV3 agent")
    parser.add_argument("--web-port", type=int, default=protocol.DEFAULT_WEB_PORT, help="Local HTTP port for web UI")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    bridge = EV3Bridge(host=args.ev3_host, port=args.ev3_port)
    bridge.start()
    print(f"[Bridge] Listening for EV3 on {args.ev3_host}:{args.ev3_port}", flush=True)
    print(f"[Web UI] Open http://127.0.0.1:{args.web_port} in your browser", flush=True)
    app = create_app(bridge)
    try:
        app.run(host="127.0.0.1", port=args.web_port, use_reloader=False, threaded=True)
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
