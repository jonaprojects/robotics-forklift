"""Threaded TCP server bridge between PC controllers and the EV3 JSON agent."""

from __future__ import annotations

import socket
import time
from collections import deque
from threading import Event, Lock, Thread
from typing import Any, Callable

from pc import protocol


class EV3NotConnectedError(RuntimeError):
    """Raised when a command is issued while no EV3 is connected."""


class EV3TimeoutError(TimeoutError):
    """Raised when the EV3 does not respond within the expected timeout."""


class EV3Bridge:
    """Listens on a TCP socket for the EV3 agent and provides sync/async RPC."""

    def __init__(
        self,
        host: str = protocol.DEFAULT_PC_HOST,
        port: int = protocol.DEFAULT_TCP_PORT,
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
        self._telemetry: dict[str, Any] = {
            "state": "disconnected",
            "encoders": {"left": 0, "right": 0},
            "color": {"connected": False, "id": 0, "name": "none"},
            "updated_at": None,
        }
        self._history: deque[dict[str, Any]] = deque(maxlen=history_size)

        # Pending request/response waiters keyed by message id
        self._pending_replies: dict[str, tuple[Event, dict[str, Any]]] = {}
        self._pending_done: dict[str, tuple[Event, dict[str, Any]]] = {}
        self._sequence_cancel = Event()
        self._event_listeners: list[Callable[[dict[str, Any]], None]] = []

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._connected

    def add_listener(self, callback: Callable[[dict[str, Any]], None]) -> None:
        with self._lock:
            self._event_listeners.append(callback)

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._shutdown.clear()
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.listen(1)
        sock.settimeout(0.25)
        self._server_sock = sock
        # Update port if bound to ephemeral port 0 (useful in tests)
        self.port = sock.getsockname()[1]
        self._thread = Thread(target=self._serve_loop, name="ev3-bridge", daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._shutdown.set()
        self._sequence_cancel.set()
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
                "hello": self._hello,
                "telemetry": dict(self._telemetry),
            }

    def recent_messages(self, limit: int = 40) -> list[dict[str, Any]]:
        with self._lock:
            items = list(self._history)
        return items[-limit:]

    def _record(self, direction: str, msg: dict[str, Any]) -> None:
        # Skip noisy telemetry from message inspector history? Keep non-telemetry or tag it
        if msg.get("type") == "telemetry":
            return
        with self._lock:
            self._history.append({
                "dir": direction,
                "at": round(time.time(), 3),
                "msg": msg,
            })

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
                self._telemetry["state"] = "connected"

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
            self._telemetry["state"] = "disconnected"
            # Wake any pending waiters so they fail fast
            for evt, box in list(self._pending_replies.values()):
                box["error"] = "EV3 disconnected"
                evt.set()
            for evt, box in list(self._pending_done.values()):
                box["error"] = "EV3 disconnected"
                evt.set()
            self._pending_replies.clear()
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
                    msg = protocol.decode_message(raw_line)
                except ValueError as err:
                    self._record("err", {"error": str(err), "raw": raw_line.decode("utf-8", "replace")})
                    continue
                self._dispatch_incoming(msg)

    def _dispatch_incoming(self, msg: dict[str, Any]) -> None:
        msg_type = msg.get("type")
        msg_id = msg.get("id")
        self._record("in", msg)

        if msg_type == "hello":
            with self._lock:
                self._hello = msg
                self._telemetry["state"] = "idle"
        elif msg_type == "telemetry":
            with self._lock:
                self._telemetry = {
                    "state": msg.get("state", "idle"),
                    "encoders": msg.get("encoders", self._telemetry.get("encoders")),
                    "color": msg.get("color", self._telemetry.get("color")),
                    "updated_at": round(time.time(), 3),
                }
        elif msg_type == "done":
            with self._lock:
                if "encoders" in msg:
                    self._telemetry["encoders"] = msg["encoders"]
                self._telemetry["state"] = "idle"
                waiter = self._pending_done.pop(msg_id, None) if msg_id else None
            if waiter is not None:
                evt, box = waiter
                box["msg"] = msg
                evt.set()
        elif msg_type in ("ack", "info", "pong", "error"):
            with self._lock:
                if msg_type == "info":
                    motors = msg.get("motors", {})
                    if "left" in motors and "right" in motors:
                        self._telemetry["encoders"] = {
                            "left": motors["left"].get("pos", 0),
                            "right": motors["right"].get("pos", 0),
                        }
                    if "color_sensor" in msg:
                        self._telemetry["color"] = msg["color_sensor"]
                    self._telemetry["state"] = msg.get("state", self._telemetry["state"])
                    self._telemetry["updated_at"] = round(time.time(), 3)
                waiter = self._pending_replies.pop(msg_id, None) if msg_id else None
            if waiter is not None:
                evt, box = waiter
                box["msg"] = msg
                evt.set()

        # Notify optional listeners
        with self._lock:
            listeners = list(self._event_listeners)
        for cb in listeners:
            try:
                cb(msg)
            except Exception:
                pass

    def _send_raw(self, msg: dict[str, Any]) -> None:
        with self._lock:
            client = self._client_sock
        if client is None:
            raise EV3NotConnectedError("No EV3 connected to PC bridge")
        data = protocol.encode_message(msg)
        with self._send_lock:
            try:
                client.sendall(data)
            except OSError as err:
                raise EV3NotConnectedError(f"Failed sending to EV3: {err}") from err
        self._record("out", msg)

    def send_request(self, msg: dict[str, Any], timeout: float = 2.5) -> dict[str, Any]:
        """Send a message and wait for its matching ack/info/pong/error reply."""
        msg_id = msg.setdefault("id", protocol.new_id())
        evt = Event()
        box: dict[str, Any] = {}
        with self._lock:
            self._pending_replies[msg_id] = (evt, box)
        try:
            self._send_raw(msg)
            if not evt.wait(timeout):
                raise EV3TimeoutError(f"Timed out waiting for reply to '{msg.get('type')}' ({msg_id})")
            if "error" in box:
                raise EV3NotConnectedError(box["error"])
            return box["msg"]
        finally:
            with self._lock:
                self._pending_replies.pop(msg_id, None)

    def send_fire_and_forget(self, msg: dict[str, Any]) -> None:
        """Send a message without waiting for a reply (ideal for high-rate drive)."""
        msg.setdefault("id", protocol.new_id())
        self._send_raw(msg)

    # --- High-level robot API (used by Phases 0-5) ---

    def ping(self, timeout: float = 2.0) -> dict[str, Any]:
        t0 = time.perf_counter()
        reply = self.send_request(protocol.make_ping(), timeout=timeout)
        reply["rtt_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)
        return reply

    def get_info(self, detailed: bool = False, timeout: float = 2.5) -> dict[str, Any]:
        return self.send_request(protocol.make_get_info(detailed=detailed), timeout=timeout)

    def drive(self, left: float, right: float, timeout: float = 0.4, wait_ack: bool = False) -> dict[str, Any] | None:
        msg = protocol.make_drive(left=left, right=right, timeout=timeout)
        if wait_ack:
            return self.send_request(msg, timeout=1.5)
        self.send_fire_and_forget(msg)
        return None

    def stop(self, timeout: float = 2.0) -> dict[str, Any]:
        self._sequence_cancel.set()
        return self.send_request(protocol.make_stop(), timeout=timeout)

    def reset_encoders(self, timeout: float = 2.0) -> dict[str, Any]:
        return self.send_request(protocol.make_reset_encoders(), timeout=timeout)

    def set_telemetry(self, enabled: bool = True, interval: float = 0.25) -> dict[str, Any]:
        return self.send_request(protocol.make_set_telemetry(enabled=enabled, interval=interval))

    def beep(self, freq: int = 600, duration_ms: int = 120) -> dict[str, Any]:
        return self.send_request(protocol.make_beep(freq=freq, duration_ms=duration_ms))

    def quit_ev3(self) -> dict[str, Any]:
        return self.send_request(protocol.make_quit())

    def run_action(
        self,
        action: str,
        speed: float = 25.0,
        duration: float | None = None,
        rotations: float | None = None,
        turn_degrees: float | None = None,
        stop_on_color: str | None = None,
        wait_done: bool = False,
        done_timeout: float = 20.0,
    ) -> dict[str, Any]:
        msg = protocol.make_action(
            action=action,
            speed=speed,
            duration=duration,
            rotations=rotations,
            turn_degrees=turn_degrees,
            stop_on_color=stop_on_color,
        )
        msg_id = msg["id"]
        done_evt = Event()
        done_box: dict[str, Any] = {}
        if wait_done:
            with self._lock:
                self._pending_done[msg_id] = (done_evt, done_box)
        try:
            ack = self.send_request(msg, timeout=2.5)
            if not wait_done or ack.get("type") == "error":
                return ack
            if not done_evt.wait(done_timeout):
                raise EV3TimeoutError(f"Action '{action}' ({msg_id}) did not finish within {done_timeout}s")
            if "error" in done_box:
                raise EV3NotConnectedError(done_box["error"])
            return done_box["msg"]
        finally:
            if wait_done:
                with self._lock:
                    self._pending_done.pop(msg_id, None)

    def run_sequence(
        self,
        steps: list[dict[str, Any]],
        on_step: Callable[[int, dict[str, Any], dict[str, Any] | None], None] | None = None,
    ) -> list[dict[str, Any]]:
        """Execute a list of protocol step dicts sequentially; aborts immediately on stop()."""
        self._sequence_cancel.clear()
        results: list[dict[str, Any]] = []
        for idx, step in enumerate(steps):
            if self._sequence_cancel.is_set():
                break
            step_type = step.get("type", "action")
            if on_step is not None:
                on_step(idx, step, None)

            if step_type == "stop" or step.get("action") == "stop":
                res = self.stop()
                results.append(res)
                if on_step is not None:
                    on_step(idx, step, res)
                break
            elif step_type == "beep":
                res = self.beep(int(step.get("freq", 650)), int(step.get("duration_ms", 140)))
            elif step_type == "get_info":
                res = self.get_info(detailed=bool(step.get("detailed", False)))
            elif step_type == "reset_encoders":
                res = self.reset_encoders()
            else:
                res = self.run_action(
                    action=step["action"],
                    speed=step.get("speed", 25.0),
                    duration=step.get("duration"),
                    rotations=step.get("rotations"),
                    turn_degrees=step.get("turn_degrees"),
                    stop_on_color=step.get("stop_on_color"),
                    wait_done=True,
                )

            results.append(res)
            if on_step is not None:
                on_step(idx, step, res)
            if res.get("reason") in ("stopped", "preempted", "quit"):
                break
        return results
