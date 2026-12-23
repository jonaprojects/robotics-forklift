#!/usr/bin/env python3
"""EV3 JSON-lines TCP agent for differential drive (B/C) and color sensor (in3).

Python 3.5 compatible (ev3dev-stretch). Connects out to the PC server over
Bluetooth PAN and runs a non-blocking 50 Hz control + telemetry loop.
"""

import argparse
import json
import select
import socket
import sys
import time

from ev3dev2.motor import MoveTank, OUTPUT_B, OUTPUT_C
from ev3dev2.sensor import INPUT_3
from ev3dev2.sensor.lego import ColorSensor

try:
    from ev3dev2.sound import Sound
except ImportError:
    Sound = None


PROTOCOL_VERSION = 1
DEFAULT_PC_HOST = "192.168.0.2"
DEFAULT_PORT = 50008
LOOP_TICK = 0.02  # 50 Hz control loop
DEFAULT_SPEED = 25
DEFAULT_DRIVE_TIMEOUT = 0.4
DEFAULT_ACTION_DURATION = 1.0
MAX_COLOR_SEARCH_DURATION = 12.0
DEFAULT_TELEMETRY_INTERVAL = 0.25
TICKS_PER_TURN_DEGREE = 2.30  # Calibrated on floor; tunable live via set_config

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


def clamp_speed(value):
    num = float(value)
    if num > 100.0:
        return 100.0
    if num < -100.0:
        return -100.0
    return num


def send_json(sock, payload):
    data = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
    sock.sendall(data)


class RobotHardware(object):
    """Wraps EV3 motors (outB, outC), color sensor (in3), and optional speaker."""

    def __init__(self):
        self.drive = MoveTank(OUTPUT_B, OUTPUT_C)
        self.drive.off(brake=True)
        self.count_per_rot = float(getattr(self.drive.left_motor, "count_per_rot", 360))

        try:
            self.color_sensor = ColorSensor(INPUT_3)
            self.color_sensor.mode = ColorSensor.MODE_COL_COLOR
        except Exception as err:
            print("Color sensor on in3 unavailable: {}".format(err), flush=True)
            self.color_sensor = None

        try:
            self.sound = Sound() if Sound is not None else None
        except Exception:
            self.sound = None

    def stop(self):
        self.drive.off(brake=True)

    def set_speeds(self, left, right):
        self.drive.on(clamp_speed(left), clamp_speed(right))

    def encoders(self):
        return {
            "left": int(self.drive.left_motor.position),
            "right": int(self.drive.right_motor.position),
        }

    def reset_encoders(self):
        self.drive.left_motor.position = 0
        self.drive.right_motor.position = 0

    def read_color(self, detailed=False):
        if self.color_sensor is None:
            return {"connected": False, "id": 0, "name": "none"}
        try:
            color_id = int(self.color_sensor.color)
            result = {
                "connected": True,
                "id": color_id,
                "name": COLOR_NAMES.get(color_id, "unknown"),
            }
            if detailed:
                result["reflected"] = int(self.color_sensor.reflected_light_intensity)
                # Restore COL-COLOR mode after reading reflected intensity
                self.color_sensor.mode = ColorSensor.MODE_COL_COLOR
            return result
        except Exception as err:
            return {"connected": False, "id": 0, "name": "none", "error": str(err)}

    def get_info(self, detailed=False):
        return {
            "motors": {
                "left": {
                    "port": "outB",
                    "pos": int(self.drive.left_motor.position),
                    "speed": int(self.drive.left_motor.speed),
                },
                "right": {
                    "port": "outC",
                    "pos": int(self.drive.right_motor.position),
                    "speed": int(self.drive.right_motor.speed),
                },
            },
            "color_sensor": self.read_color(detailed=detailed),
            "count_per_rot": int(self.count_per_rot),
        }

    def beep(self, freq=600, duration_ms=120):
        if self.sound is not None:
            try:
                self.sound.play_tone(int(freq), float(duration_ms) / 1000.0)
            except Exception:
                pass


class EV3Agent(object):
    """Non-blocking JSON-lines session handler for the EV3."""

    def __init__(self, sock, hw):
        self.sock = sock
        self.hw = hw
        self.state = "idle"
        self.ticks_per_turn_degree = TICKS_PER_TURN_DEGREE
        self.drive_deadline = None
        self.active_action = None
        self.telemetry_enabled = True
        self.telemetry_interval = DEFAULT_TELEMETRY_INTERVAL
        self.next_telemetry = time.monotonic() + self.telemetry_interval
        self.running = True
        self._recv_buf = b""

    def send(self, payload):
        payload["ts"] = round(time.monotonic(), 3)
        send_json(self.sock, payload)

    def send_hello(self):
        self.send({
            "type": "hello",
            "protocol": PROTOCOL_VERSION,
            "device": "ev3",
            "ports": {"left": "outB", "right": "outC", "color": "in3"},
            "color_sensor_connected": self.hw.color_sensor is not None,
        })

    def _finish_action(self, reason, color_name=None):
        if self.active_action is None:
            return
        act = self.active_action
        self.active_action = None
        self.hw.stop()
        self.state = "idle"
        msg = {
            "type": "done",
            "id": act["id"],
            "action": act["action"],
            "reason": reason,
            "encoders": self.hw.encoders(),
        }
        if color_name is not None:
            msg["color"] = color_name
        self.send(msg)

    def _stop_all(self, reason="stopped"):
        if self.active_action is not None:
            self._finish_action(reason)
        else:
            self.hw.stop()
            self.drive_deadline = None
            self.state = "idle"

    def handle_message(self, msg):
        msg_type = msg.get("type")
        msg_id = msg.get("id")

        if msg_type == "ping":
            self.send({"type": "pong", "id": msg_id})
            return

        if msg_type == "get_info":
            detailed = bool(msg.get("detailed", False))
            info = self.hw.get_info(detailed=detailed)
            info["type"] = "info"
            info["id"] = msg_id
            info["ok"] = True
            info["state"] = self.state
            info["active_cmd_id"] = self.active_action["id"] if self.active_action else None
            info["ticks_per_turn_degree"] = self.ticks_per_turn_degree
            self.send(info)
            return

        if msg_type == "set_config":
            if "ticks_per_turn_degree" in msg:
                val = float(msg["ticks_per_turn_degree"])
                self.ticks_per_turn_degree = max(0.5, min(10.0, val))
            self.send({
                "type": "ack",
                "id": msg_id,
                "ok": True,
                "ticks_per_turn_degree": self.ticks_per_turn_degree,
            })
            return

        if msg_type == "stop":
            self._stop_all(reason="stopped")
            self.send({"type": "ack", "id": msg_id, "ok": True, "state": self.state})
            return

        if msg_type == "reset_encoders":
            self.hw.reset_encoders()
            self.send({
                "type": "ack",
                "id": msg_id,
                "ok": True,
                "encoders": self.hw.encoders(),
            })
            return

        if msg_type == "set_telemetry":
            self.telemetry_enabled = bool(msg.get("enabled", True))
            interval = float(msg.get("interval", DEFAULT_TELEMETRY_INTERVAL))
            self.telemetry_interval = max(0.1, min(5.0, interval))
            self.next_telemetry = time.monotonic() + self.telemetry_interval
            self.send({
                "type": "ack",
                "id": msg_id,
                "ok": True,
                "enabled": self.telemetry_enabled,
                "interval": self.telemetry_interval,
            })
            return

        if msg_type == "beep":
            self.hw.beep(msg.get("freq", 600), msg.get("duration_ms", 120))
            self.send({"type": "ack", "id": msg_id, "ok": True})
            return

        if msg_type == "drive":
            if self.active_action is not None:
                self._finish_action("preempted")
            left = clamp_speed(msg.get("left", 0))
            right = clamp_speed(msg.get("right", 0))
            timeout = max(0.1, min(5.0, float(msg.get("timeout", DEFAULT_DRIVE_TIMEOUT))))
            if left == 0.0 and right == 0.0:
                self.hw.stop()
                self.drive_deadline = None
                self.state = "idle"
            else:
                self.hw.set_speeds(left, right)
                self.drive_deadline = time.monotonic() + timeout
                self.state = "driving"
            self.send({"type": "ack", "id": msg_id, "ok": True, "state": self.state})
            return

        if msg_type == "action":
            self._start_action(msg)
            return

        if msg_type == "quit":
            self._stop_all(reason="quit")
            self.send({"type": "ack", "id": msg_id, "ok": True, "state": "quitting"})
            self.running = False
            return

        self.send({
            "type": "error",
            "id": msg_id,
            "error": "Unknown message type: {}".format(msg_type),
        })

    def _start_action(self, msg):
        msg_id = msg.get("id")
        action = msg.get("action")
        speed = abs(clamp_speed(msg.get("speed", DEFAULT_SPEED)))

        if action == "forward":
            left_s, right_s = speed, speed
        elif action == "backward":
            left_s, right_s = -speed, -speed
        elif action == "turn_right":
            left_s, right_s = speed, -speed
        elif action == "turn_left":
            left_s, right_s = -speed, speed
        else:
            self.send({
                "type": "error",
                "id": msg_id,
                "error": "Invalid action: {}".format(action),
            })
            return

        if self.active_action is not None:
            self._finish_action("preempted")
        self.drive_deadline = None

        duration = msg.get("duration")
        rotations = msg.get("rotations")
        turn_degrees = msg.get("turn_degrees")
        stop_on_color = msg.get("stop_on_color")
        if stop_on_color is not None:
            stop_on_color = str(stop_on_color).strip().lower()

        now = time.monotonic()
        target_ticks = None
        if rotations is not None:
            target_ticks = abs(float(rotations)) * self.hw.count_per_rot
        elif turn_degrees is not None:
            target_ticks = abs(float(turn_degrees)) * self.ticks_per_turn_degree

        if duration is not None:
            end_time = now + max(0.05, min(30.0, float(duration)))
        elif target_ticks is not None:
            # Safety cap in case wheels stall
            end_time = now + 20.0
        elif stop_on_color is not None:
            end_time = now + MAX_COLOR_SEARCH_DURATION
        else:
            end_time = now + DEFAULT_ACTION_DURATION

        start_enc = self.hw.encoders()
        self.active_action = {
            "id": msg_id,
            "action": action,
            "start_left": start_enc["left"],
            "start_right": start_enc["right"],
            "target_ticks": target_ticks,
            "end_time": end_time,
            "has_explicit_duration": duration is not None,
            "stop_on_color": stop_on_color,
        }
        self.hw.set_speeds(left_s, right_s)
        self.state = "executing"
        self.send({"type": "ack", "id": msg_id, "ok": True, "state": self.state})

    def tick(self):
        now = time.monotonic()

        # Continuous drive watchdog
        if self.state == "driving" and self.drive_deadline is not None:
            if now >= self.drive_deadline:
                self.hw.stop()
                self.drive_deadline = None
                self.state = "idle"

        # Active discrete action monitoring
        if self.active_action is not None:
            act = self.active_action
            if act["stop_on_color"] is not None:
                color_info = self.hw.read_color(detailed=False)
                if color_info.get("name") == act["stop_on_color"]:
                    self._finish_action("color_match", color_name=color_info.get("name"))
                    return

            if act["target_ticks"] is not None:
                enc = self.hw.encoders()
                moved = (
                    abs(enc["left"] - act["start_left"])
                    + abs(enc["right"] - act["start_right"])
                ) / 2.0
                if moved >= act["target_ticks"]:
                    self._finish_action("completed")
                    return

            if now >= act["end_time"]:
                reason = "completed" if (act["has_explicit_duration"] or (act["target_ticks"] is None and act["stop_on_color"] is None)) else "timeout"
                self._finish_action(reason)
                return

        # Periodic telemetry
        if self.telemetry_enabled and now >= self.next_telemetry:
            self.next_telemetry = now + self.telemetry_interval
            self.send({
                "type": "telemetry",
                "state": self.state,
                "encoders": self.hw.encoders(),
                "color": self.hw.read_color(detailed=False),
            })

    def run(self):
        self.sock.setblocking(False)
        self.send_hello()
        while self.running:
            readable, _, _ = select.select([self.sock], [], [], LOOP_TICK)
            if readable:
                try:
                    chunk = self.sock.recv(4096)
                except BlockingIOError:
                    chunk = b""
                if not chunk:
                    # PC closed connection
                    break
                self._recv_buf += chunk
                while b"\n" in self._recv_buf:
                    raw_line, self._recv_buf = self._recv_buf.split(b"\n", 1)
                    raw_line = raw_line.strip()
                    if not raw_line:
                        continue
                    try:
                        msg = json.loads(raw_line.decode("utf-8"))
                        if not isinstance(msg, dict):
                            raise ValueError("Expected JSON object")
                    except ValueError as err:
                        self.send({"type": "error", "id": None, "error": "Bad JSON: {}".format(err)})
                        continue
                    self.handle_message(msg)
            self.tick()


def parse_args():
    parser = argparse.ArgumentParser(description="EV3 JSON-lines TCP agent")
    parser.add_argument("--host", default=DEFAULT_PC_HOST, help="PC server IP")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="PC server TCP port")
    return parser.parse_args()


def main():
    args = parse_args()
    print("Initializing EV3 hardware...", flush=True)
    hw = RobotHardware()
    print("Connecting to {}:{}...".format(args.host, args.port), flush=True)
    try:
        sock = socket.create_connection((args.host, args.port), timeout=10)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            agent = EV3Agent(sock, hw)
            print("Connected! Waiting for JSON commands.", flush=True)
            agent.run()
        finally:
            sock.close()
    finally:
        hw.stop()
        print("EV3 agent stopped cleanly.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyboardInterrupt) as error:
        print("EV3 agent exited: {}".format(error), flush=True)
        sys.exit(1)
