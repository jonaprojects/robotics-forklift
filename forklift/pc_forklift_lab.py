"""Standalone PC JSON-TCP Bridge & Flask UI for the G1 EV3 Forklift Motor Lab."""

from __future__ import annotations

import argparse
import json
import socket
import time
import uuid
from collections import deque
from pathlib import Path
from threading import Event, Lock, Thread
from typing import Any

from flask import Flask, jsonify, render_template, request

DEFAULT_PC_HOST = "0.0.0.0"
DEFAULT_TCP_PORT = 50009
DEFAULT_WEB_PORT = 5001
VALID_PORTS = ("A", "B", "C", "D")


class ForkliftNotConnectedError(RuntimeError):
    pass


class ForkliftTimeoutError(TimeoutError):
    pass


def _new_id() -> str:
    return uuid.uuid4().hex[:8]


class ForkliftBridge:
    """Standalone TCP JSON-lines server listening for ev3_forklift_lab.py."""

    def __init__(
        self,
        host: str = DEFAULT_PC_HOST,
        port: int = DEFAULT_TCP_PORT,
        history_size: int = 80,
    ) -> None:
        self.host = host
        self.port = port
        self._lock = Lock()
        self._send_lock = Lock()
        self._shutdown = Event()
        self._server_sock: socket.socket | None = None
        self._client_sock: socket.socket | None = None
        self._thread: Thread | None = None

        self._connected = False
        self._peer_addr: tuple[str, int] | None = None
        self._hello: dict[str, Any] | None = None
        self._state = "disconnected"
        self._sensors: dict[str, Any] = {}
        self._motors: dict[str, dict[str, Any]] = {
            p: {"port": f"out{p}", "connected": False, "pos": 0, "speed": 0, "stalled": False}
            for p in VALID_PORTS
        }
        self._motor_map: dict[str, str] = {"A": "outA", "B": "outB", "C": "outC", "D": "outD"}
        self._sensors: dict[str, Any] = {
            "color": {"port": "in1", "connected": False, "color_id": 0, "color_name": "Offline"},
            "gyro": {"port": "in2", "connected": False, "angle": 0, "raw_angle": 0, "rate": 0},
            "nxtcam": {"port": "in3", "connected": False, "count": 0, "blobs": [], "error": None},
        }
        self._drive_config: dict[str, Any] = {
            "left_ratio": 1.0,
            "right_ratio": 1.0,
            "encoder_sync": True,
            "soft_start": True,
            "sync_kp": 0.30,
        }
        self._updated_at: float | None = None
        self._history: deque[dict[str, Any]] = deque(maxlen=history_size)
        self._pending: dict[str, tuple[Event, dict[str, Any]]] = {}
        self._pending_done: dict[str, tuple[Event, dict[str, Any]]] = {}
        self._sequence_cancel = Event()

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._shutdown.clear()
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((self.host, self.port))
        except OSError as err:
            if self.host not in ("0.0.0.0", "127.0.0.1"):
                print(f"[Forklift Bridge] Could not bind {self.host} ({err}); falling back to 0.0.0.0", flush=True)
                self.host = "0.0.0.0"
                sock.bind((self.host, self.port))
            else:
                sock.close()
                raise
        sock.listen(1)
        sock.settimeout(0.25)
        self._server_sock = sock
        self.port = sock.getsockname()[1]
        self._thread = Thread(target=self._serve_loop, name="forklift-bridge", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._shutdown.set()
        with self._lock:
            client = self._client_sock
            server = self._server_sock
            self._client_sock = None
            self._server_sock = None
        for s in (client, server):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def status_snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "connected": self._connected,
                "listen": f"{self.host}:{self.port}",
                "peer": f"{self._peer_addr[0]}:{self._peer_addr[1]}" if self._peer_addr else None,
                "state": self._state,
                "hello": self._hello,
                "motors": {k: dict(v) for k, v in self._motors.items()},
                "sensors": dict(self._sensors),
                "drive_config": dict(self._drive_config),
                "updated_at": self._updated_at,
            }

    def recent_messages(self, limit: int = 35) -> list[dict[str, Any]]:
        with self._lock:
            items = list(self._history)
        return items[-limit:]

    def _record(self, direction: str, msg: dict[str, Any]) -> None:
        if msg.get("type") == "telemetry":
            return
        with self._lock:
            self._history.append({"dir": direction, "at": round(time.time(), 3), "msg": msg})

    def _serve_loop(self) -> None:
        while not self._shutdown.is_set():
            server = self._server_sock
            if server is None:
                break
            try:
                client, addr = server.accept()
            except socket.timeout:
                continue
            except OSError:
                break

            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            client.settimeout(0.25)
            with self._lock:
                self._client_sock = client
                self._connected = True
                self._peer_addr = addr
                self._state = "connected"

            try:
                self._read_client(client)
            finally:
                try:
                    client.close()
                except OSError:
                    pass
                self._on_disconnect()

    def _on_disconnect(self) -> None:
        with self._lock:
            self._client_sock = None
            self._connected = False
            self._peer_addr = None
            self._state = "disconnected"
            self._sensors.clear()
            for evt, box in list(self._pending.values()):
                box["error"] = "EV3 forklift disconnected"
                evt.set()
            for evt, box in list(self._pending_done.values()):
                box["error"] = "EV3 forklift disconnected"
                evt.set()
            self._pending.clear()
            self._pending_done.clear()

    def _read_client(self, client: socket.socket) -> None:
        buf = b""
        while not self._shutdown.is_set():
            try:
                chunk = client.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            buf += chunk
            while b"\n" in buf:
                raw_line, buf = buf.split(b"\n", 1)
                raw_line = raw_line.strip()
                if not raw_line:
                    continue
                try:
                    msg = json.loads(raw_line.decode("utf-8"))
                    if not isinstance(msg, dict) or "type" not in msg:
                        raise ValueError("Missing 'type'")
                except ValueError as err:
                    self._record("err", {"error": str(err)})
                    continue
                self._dispatch_incoming(msg)

    def _dispatch_incoming(self, msg: dict[str, Any]) -> None:
        msg_type = msg.get("type")
        msg_id = msg.get("id")
        self._record("in", msg)

        with self._lock:
            if "motors" in msg and isinstance(msg["motors"], dict):
                self._motors = msg["motors"]
                self._updated_at = round(time.time(), 3)
            if "motor_map" in msg and isinstance(msg["motor_map"], dict):
                self._motor_map = dict(msg["motor_map"])
            if "sensors" in msg and isinstance(msg["sensors"], dict):
                self._sensors = msg["sensors"]
                self._updated_at = round(time.time(), 3)
            if "drive_config" in msg and isinstance(msg["drive_config"], dict):
                self._drive_config = dict(msg["drive_config"])
            if isinstance(msg.get("sensors"), dict):
                self._sensors = msg["sensors"]
            elif msg_type == "hello":
                self._sensors = {}
            if msg_type == "hello":
                self._hello = msg
                self._state = "idle"
            elif msg_type == "telemetry":
                self._state = msg.get("state", "idle")
            elif msg_type in ("done", "jog_done"):
                waiter = self._pending_done.pop(msg_id, None) if msg_id else None
                if waiter is not None:
                    evt, box = waiter
                    box["msg"] = msg
                    evt.set()
            elif msg_type in ("ack", "info", "pong", "error"):
                if "state" in msg:
                    self._state = msg["state"]
                waiter = self._pending.pop(msg_id, None) if msg_id else None
                if waiter is not None:
                    evt, box = waiter
                    box["msg"] = msg
                    evt.set()

    def _send_raw(self, msg: dict[str, Any]) -> None:
        with self._lock:
            client = self._client_sock
        if client is None:
            raise ForkliftNotConnectedError("EV3 forklift is not connected")
        data = (json.dumps(msg, separators=(",", ":")) + "\n").encode("utf-8")
        with self._send_lock:
            try:
                client.sendall(data)
            except OSError as err:
                raise ForkliftNotConnectedError(f"Send failed: {err}") from err
        self._record("out", msg)

    def send_request(self, msg: dict[str, Any], timeout: float = 2.5) -> dict[str, Any]:
        msg_id = msg.setdefault("id", _new_id())
        evt = Event()
        box: dict[str, Any] = {}
        with self._lock:
            self._pending[msg_id] = (evt, box)
        try:
            self._send_raw(msg)
            if not evt.wait(timeout):
                raise ForkliftTimeoutError(f"Timed out waiting for '{msg.get('type')}' ({msg_id})")
            if "error" in box:
                raise ForkliftNotConnectedError(box["error"])
            return box["msg"]
        finally:
            with self._lock:
                self._pending.pop(msg_id, None)

    def send_fire_and_forget(self, msg: dict[str, Any]) -> None:
        msg.setdefault("id", _new_id())
        self._send_raw(msg)

    # --- High-level helpers ---

    def ping(self) -> dict[str, Any]:
        t0 = time.perf_counter()
        res = self.send_request({"type": "ping"})
        res["rtt_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)
        return res

    def get_info(self) -> dict[str, Any]:
        return self.send_request({"type": "get_info"})

    def set_drive_config(
        self,
        left_ratio: float | None = None,
        right_ratio: float | None = None,
        encoder_sync: bool | None = None,
        soft_start: bool | None = None,
        sync_kp: float | None = None,
    ) -> dict[str, Any]:
        msg: dict[str, Any] = {"type": "set_drive_config"}
        if left_ratio is not None:
            msg["left_ratio"] = float(left_ratio)
        if right_ratio is not None:
            msg["right_ratio"] = float(right_ratio)
        if encoder_sync is not None:
            msg["encoder_sync"] = bool(encoder_sync)
        if soft_start is not None:
            msg["soft_start"] = bool(soft_start)
        if sync_kp is not None:
            msg["sync_kp"] = float(sync_kp)
        return self.send_request(msg)

    def motor_jog(
        self,
        port: str,
        degrees: float,
        speed: float = 15.0,
        stop_action: str | None = None,
        stall_protect: bool = True,
        wait_done: bool = False,
        done_timeout: float = 12.0,
    ) -> dict[str, Any]:
        msg_id = _new_id()
        msg: dict[str, Any] = {
            "type": "motor_jog",
            "id": msg_id,
            "port": port.strip().upper(),
            "degrees": float(degrees),
            "speed": abs(float(speed)),
            "stall_protect": bool(stall_protect),
        }
        if stop_action:
            msg["stop_action"] = stop_action
        return self._send_with_optional_done(msg, wait_done=wait_done, done_timeout=done_timeout)

    def drive_action(
        self,
        action: str,
        speed: float = 25.0,
        duration: float | None = None,
        rotations: float | None = None,
        turn_degrees: float | None = None,
        wait_done: bool = False,
        done_timeout: float = 20.0,
    ) -> dict[str, Any]:
        msg: dict[str, Any] = {
            "type": "drive_action",
            "id": _new_id(),
            "action": str(action).strip().lower(),
            "speed": abs(float(speed)),
        }
        if duration is not None:
            msg["duration"] = float(duration)
        if rotations is not None:
            msg["rotations"] = float(rotations)
        if turn_degrees is not None:
            msg["turn_degrees"] = float(turn_degrees)
        return self._send_with_optional_done(msg, wait_done=wait_done, done_timeout=done_timeout)

    def _send_with_optional_done(
        self,
        msg: dict[str, Any],
        wait_done: bool,
        done_timeout: float,
    ) -> dict[str, Any]:
        msg_id = msg["id"]
        done_evt = Event()
        done_box: dict[str, Any] = {}
        if wait_done:
            with self._lock:
                self._pending_done[msg_id] = (done_evt, done_box)
        try:
            ack = self.send_request(msg)
            if not wait_done or ack.get("type") == "error":
                return ack
            if not done_evt.wait(done_timeout):
                raise ForkliftTimeoutError(f"Step '{msg.get('type')}' ({msg_id}) timed out after {done_timeout}s")
            if "error" in done_box:
                raise ForkliftNotConnectedError(done_box["error"])
            return done_box["msg"]
        finally:
            if wait_done:
                with self._lock:
                    self._pending_done.pop(msg_id, None)

    def run_sequence(
        self,
        steps: list[dict[str, Any]],
        on_step=None,
    ) -> list[dict[str, Any]]:
        """Execute a list of forklift steps sequentially; aborts immediately on stop()."""
        self._sequence_cancel.clear()
        results: list[dict[str, Any]] = []
        for idx, step in enumerate(steps):
            if self._sequence_cancel.is_set():
                break
            if on_step is not None:
                on_step(idx, step, None)

            stype = str(step.get("type", "")).strip().lower()
            if stype == "pause":
                dur = max(0.05, min(10.0, float(step.get("duration", 0.5))))
                cancelled = self._sequence_cancel.wait(dur)
                res = {"type": "pause", "ok": not cancelled, "duration": dur, "reason": "stopped" if cancelled else "completed"}
            elif stype == "drive_action":
                res = self.drive_action(
                    action=str(step.get("action", "forward")),
                    speed=float(step.get("speed", 25)),
                    duration=step.get("duration"),
                    rotations=step.get("rotations"),
                    turn_degrees=step.get("turn_degrees"),
                    wait_done=True,
                )
            elif stype == "motor_jog":
                res = self.motor_jog(
                    port=str(step.get("port", "A")),
                    degrees=float(step.get("degrees", 15)),
                    speed=float(step.get("speed", 15)),
                    stop_action=step.get("stop_action"),
                    stall_protect=bool(step.get("stall_protect", True)),
                    wait_done=True,
                )
            elif stype == "motor_release":
                res = self.motor_release(str(step.get("port", "all")))
            elif stype == "beep":
                res = self.beep(int(step.get("freq", 700)), int(step.get("duration_ms", 130)))
            elif stype == "stop":
                res = self.stop(port=step.get("port"), stop_action=step.get("stop_action"))
            else:
                res = {"type": "error", "error": f"Unknown sequence step type: {stype}"}

            results.append(res)
            if on_step is not None:
                on_step(idx, step, res)
            if res.get("reason") in ("stopped", "preempted", "quit") or res.get("type") == "error":
                break
        return results

    def motor_run(
        self,
        port: str,
        speed: float,
        timeout: float = 0.35,
        stop_action: str | None = None,
        stall_protect: bool = True,
    ) -> None:
        msg: dict[str, Any] = {
            "type": "motor_run",
            "port": port.strip().upper(),
            "speed": float(speed),
            "timeout": float(timeout),
            "stall_protect": bool(stall_protect),
        }
        if stop_action:
            msg["stop_action"] = stop_action
        self.send_fire_and_forget(msg)

    def motor_release(self, port: str = "all") -> dict[str, Any]:
        return self.send_request({"type": "motor_release", "port": port})

    def reset_encoders(self, port: str = "all") -> dict[str, Any]:
        return self.send_request({"type": "reset_encoders", "port": port})

    def set_motor_map(
        self,
        swap_drive: bool = False,
        swap_mech: bool = False,
        explicit_map: dict[str, str] | None = None,
    ) -> dict[str, Any]:
        msg: dict[str, Any] = {
            "type": "set_motor_map",
            "swap_drive": bool(swap_drive),
            "swap_mech": bool(swap_mech),
        }
        if explicit_map is not None:
            msg["map"] = dict(explicit_map)
        return self.send_request(msg)

    def reset_gyro(self, hard: bool = False) -> dict[str, Any]:
        return self.send_request({"type": "reset_gyro", "hard": bool(hard)})

    def nxtcam_cmd(self, command: str) -> dict[str, Any]:
        return self.send_request({"type": "nxtcam_cmd", "command": str(command).strip().lower()})

    def drive(self, left: float, right: float, timeout: float = 0.35) -> None:
        self.send_fire_and_forget({"type": "drive", "left": float(left), "right": float(right), "timeout": float(timeout)})

    def stop(self, port: str | None = None, stop_action: str | None = None) -> dict[str, Any]:
        if port is None or str(port).strip().lower() == "all":
            self._sequence_cancel.set()
        msg: dict[str, Any] = {"type": "stop"}
        if port:
            msg["port"] = port
        if stop_action:
            msg["stop_action"] = stop_action
        return self.send_request(msg)

    def beep(self, freq: int = 650, duration_ms: int = 110) -> dict[str, Any]:
        return self.send_request({"type": "beep", "freq": int(freq), "duration_ms": int(duration_ms)})

    def quit_ev3(self) -> dict[str, Any]:
        return self.send_request({"type": "quit"})


class SequenceRunner:
    """Runs forklift movement sequences in a background thread so E-STOP stays instant."""

    def __init__(self, bridge: ForkliftBridge) -> None:
        self.bridge = bridge
        self._lock = Lock()
        self._state: dict[str, Any] = {
            "running": False,
            "name": None,
            "steps": [],
            "current_step": -1,
            "results": [],
            "error": None,
        }

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)

    def start(self, name: str, steps: list[dict[str, Any]]) -> None:
        with self._lock:
            self._state = {
                "running": True,
                "name": name,
                "steps": list(steps),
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
                self.bridge.run_sequence(steps, on_step=on_step)
            except Exception as err:
                with self._lock:
                    self._state["error"] = str(err)
            finally:
                with self._lock:
                    self._state["running"] = False

        Thread(target=worker, name="forklift-seq-runner", daemon=True).start()


def create_app(bridge: ForkliftBridge) -> Flask:
    templates_dir = Path(__file__).resolve().parent / "templates"
    app = Flask(__name__, template_folder=str(templates_dir))
    app.config["TEMPLATES_AUTO_RELOAD"] = True
    app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 0
    seq_runner = SequenceRunner(bridge)

    def handle_err(err: Exception):
        if isinstance(err, ForkliftNotConnectedError):
            return jsonify({"ok": False, "error": str(err)}), 503
        if isinstance(err, ForkliftTimeoutError):
            return jsonify({"ok": False, "error": str(err)}), 504
        if isinstance(err, ValueError):
            return jsonify({"ok": False, "error": str(err)}), 400
        return jsonify({"ok": False, "error": str(err)}), 500

    @app.get("/")
    def index():
        return render_template("forklift.html")

    @app.get("/drive")
    def drive_page():
        return render_template("drive.html")

    @app.get("/sequences")
    def sequences_page():
        return render_template("sequences.html")

    @app.get("/api/status")
    def api_status():
        return jsonify({
            "status": bridge.status_snapshot(),
            "messages": bridge.recent_messages(35),
            "sequence": seq_runner.snapshot(),
        })

    @app.post("/api/drive_action")
    def api_drive_action():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.drive_action(
                action=str(data.get("action", "forward")),
                speed=float(data.get("speed", 25)),
                duration=data.get("duration"),
                rotations=data.get("rotations"),
                turn_degrees=data.get("turn_degrees"),
                wait_done=bool(data.get("wait_done", False)),
            ))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/drive_config")
    def api_drive_config():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.set_drive_config(
                left_ratio=data.get("left_ratio"),
                right_ratio=data.get("right_ratio"),
                encoder_sync=data.get("encoder_sync"),
                soft_start=data.get("soft_start"),
                sync_kp=data.get("sync_kp"),
            ))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/sequence/run")
    def api_sequence_run():
        data = request.get_json(silent=True) or {}
        steps = data.get("steps")
        name = str(data.get("name", "Custom Sequence")).strip() or "Custom Sequence"
        if not isinstance(steps, list) or not steps:
            return jsonify({"ok": False, "error": "Non-empty 'steps' list required"}), 400
        if not bridge.connected:
            return jsonify({"ok": False, "error": "EV3 forklift is not connected"}), 503
        seq_runner.start(name=name, steps=steps)
        return jsonify({"ok": True, "name": name, "step_count": len(steps)})

    @app.post("/api/ping")
    def api_ping():
        try:
            return jsonify(bridge.ping())
        except Exception as err:
            return handle_err(err)

    @app.get("/api/info")
    def api_info():
        try:
            return jsonify(bridge.get_info())
        except Exception as err:
            return handle_err(err)

    @app.post("/api/beep")
    def api_beep():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.beep(int(data.get("freq", 650)), int(data.get("duration_ms", 110))))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/motor/jog")
    def api_motor_jog():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.motor_jog(
                port=str(data.get("port", "")),
                degrees=float(data.get("degrees", 15)),
                speed=float(data.get("speed", 15)),
                stop_action=data.get("stop_action"),
                stall_protect=bool(data.get("stall_protect", True)),
            ))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/motor/run")
    def api_motor_run():
        data = request.get_json(silent=True) or {}
        try:
            bridge.motor_run(
                port=str(data.get("port", "")),
                speed=float(data.get("speed", 0)),
                timeout=float(data.get("timeout", 0.35)),
                stop_action=data.get("stop_action"),
                stall_protect=bool(data.get("stall_protect", True)),
            )
            return jsonify({"ok": True})
        except Exception as err:
            return handle_err(err)

    @app.post("/api/motor/release")
    def api_motor_release():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.motor_release(str(data.get("port", "all"))))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/motor/reset")
    def api_motor_reset():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.reset_encoders(str(data.get("port", "all"))))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/motor/map")
    def api_motor_map():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.set_motor_map(
                swap_drive=bool(data.get("swap_drive", False)),
                swap_mech=bool(data.get("swap_mech", False)),
                explicit_map=data.get("map"),
            ))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/gyro/reset")
    def api_gyro_reset():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.reset_gyro(hard=bool(data.get("hard", False))))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/nxtcam/cmd")
    def api_nxtcam_cmd():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.nxtcam_cmd(str(data.get("command", ""))))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/drive")
    def api_drive():
        data = request.get_json(silent=True) or {}
        try:
            bridge.drive(
                left=float(data.get("left", 0)),
                right=float(data.get("right", 0)),
                timeout=float(data.get("timeout", 0.35)),
            )
            return jsonify({"ok": True})
        except Exception as err:
            return handle_err(err)

    @app.post("/api/stop")
    def api_stop():
        data = request.get_json(silent=True) or {}
        try:
            return jsonify(bridge.stop(port=data.get("port"), stop_action=data.get("stop_action")))
        except Exception as err:
            return handle_err(err)

    @app.post("/api/raw")
    def api_raw():
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or "type" not in data:
            return jsonify({"ok": False, "error": "JSON object with 'type' required"}), 400
        try:
            return jsonify(bridge.send_request(data))
        except Exception as err:
            return handle_err(err)

    return app


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Standalone G1 Forklift Motor Lab Server")
    parser.add_argument("--ev3-host", default=DEFAULT_PC_HOST)
    parser.add_argument("--ev3-port", type=int, default=DEFAULT_TCP_PORT)
    parser.add_argument("--web-port", type=int, default=DEFAULT_WEB_PORT)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    bridge = ForkliftBridge(host=args.ev3_host, port=args.ev3_port)
    bridge.start()
    print(f"[Forklift Bridge] Listening for EV3 on {args.ev3_host}:{args.ev3_port}", flush=True)
    print(f"[Forklift Lab UI] Open http://127.0.0.1:{args.web_port} in your browser", flush=True)
    app = create_app(bridge)
    try:
        app.run(host="127.0.0.1", port=args.web_port, use_reloader=False, threaded=True)
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
