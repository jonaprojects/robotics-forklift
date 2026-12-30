#!/usr/bin/env python3
"""Standalone G1 EV3 Forklift Motor Lab Agent (Python 3.5 compatible).

Controls and inspects all 4 G1 forklift motors individually over Bluetooth PAN
JSON-lines TCP:
  - A: MediumMotor (Lift carriage — crank & link, non-self-locking)
  - B: LargeMotor  (Left drive wheel)
  - C: LargeMotor  (Right drive wheel)
  - D: MediumMotor (Gripper jaws — dual 24T gears)

Features per-motor exact relative angle jogs, hold-to-run with watchdog,
automatic stall cutoff, selectable hold/brake/coast stop modes, and 4 Hz
encoder/speed/stall telemetry.
"""

import argparse
import json
import select
import socket
import sys
import time

from ev3dev2.motor import (
    LargeMotor,
    MediumMotor,
    OUTPUT_A,
    OUTPUT_B,
    OUTPUT_C,
    OUTPUT_D,
)

try:
    from ev3dev2.sound import Sound
except ImportError:
    Sound = None


PROTOCOL_VERSION = 1
DEFAULT_PC_HOST = "192.168.0.2"
DEFAULT_PORT = 50009
LOOP_TICK = 0.02  # 50 Hz control loop
DEFAULT_TELEMETRY_INTERVAL = 0.25
STALL_GRACE_SEC = 0.18  # Ignore initial startup inertia before checking stall
SOFT_START_SEC = 0.20   # Gentle acceleration ramp to prevent front-wheel slip
DEFAULT_SYNC_KP = 0.30  # Closed-loop B/C encoder sync proportional gain
TICKS_PER_TURN_DEGREE = 2.30

VALID_PORTS = ("A", "B", "C", "D")
VALID_STOP_ACTIONS = ("hold", "brake", "coast")
VALID_DRIVE_ACTIONS = ("forward", "backward", "turn_left", "turn_right")

PORT_SPECS = (
    ("A", OUTPUT_A, MediumMotor, "lift", "hold"),
    ("B", OUTPUT_B, LargeMotor, "left_drive", "brake"),
    ("C", OUTPUT_C, LargeMotor, "right_drive", "brake"),
    ("D", OUTPUT_D, MediumMotor, "gripper", "hold"),
)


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


class ForkliftHardware(object):
    """Wraps all 4 G1 forklift motors gracefully (continues if any port is unplugged)."""

    def __init__(self):
        self.motors = {}
        self.roles = {}
        self.default_stops = {}

        for key, out_port, motor_cls, role, default_stop in PORT_SPECS:
            self.roles[key] = role
            self.default_stops[key] = default_stop
            try:
                m = motor_cls(out_port)
                m.stop_action = default_stop
                m.stop(stop_action="brake")
                self.motors[key] = m
            except Exception as err:
                print("Motor {} ({}) unavailable: {}".format(key, role, err), flush=True)
                self.motors[key] = None

        try:
            self.sound = Sound() if Sound is not None else None
        except Exception:
            self.sound = None

    def get_motor(self, port):
        key = str(port).strip().upper()
        if key not in VALID_PORTS:
            raise ValueError("Invalid motor port: {}".format(port))
        m = self.motors.get(key)
        if m is None:
            raise RuntimeError("Motor {} is not connected".format(key))
        return key, m

    def stop_motor(self, port, stop_action=None):
        key, m = self.get_motor(port)
        action = stop_action if stop_action in VALID_STOP_ACTIONS else self.default_stops[key]
        m.stop(stop_action=action)

    def stop_all(self, stop_action="brake"):
        action = stop_action if stop_action in VALID_STOP_ACTIONS else "brake"
        for key in VALID_PORTS:
            m = self.motors.get(key)
            if m is not None:
                try:
                    m.stop(stop_action=action)
                except Exception:
                    pass

    def release_motor(self, port):
        if str(port).strip().lower() == "all":
            self.stop_all(stop_action="coast")
            return
        _, m = self.get_motor(port)
        m.stop(stop_action="coast")

    def reset_encoder(self, port):
        if str(port).strip().lower() == "all":
            for key in VALID_PORTS:
                m = self.motors.get(key)
                if m is not None:
                    m.position = 0
            return
        _, m = self.get_motor(port)
        m.position = 0

    def start_continuous(self, port, speed):
        _, m = self.get_motor(port)
        m.on(clamp_speed(speed))

    def is_stalled(self, port):
        _, m = self.get_motor(port)
        try:
            return bool(getattr(m, "is_stalled", False))
        except Exception:
            return False

    def motor_snapshot(self, port):
        m = self.motors.get(port)
        if m is None:
            return {
                "port": "out" + port,
                "role": self.roles[port],
                "connected": False,
                "pos": 0,
                "speed": 0,
                "stalled": False,
            }
        try:
            stalled = bool(getattr(m, "is_stalled", False))
        except Exception:
            stalled = False
        return {
            "port": "out" + port,
            "role": self.roles[port],
            "connected": True,
            "pos": int(m.position),
            "speed": int(m.speed),
            "stalled": stalled,
            "count_per_rot": int(getattr(m, "count_per_rot", 360)),
        }

    def all_snapshots(self):
        return {key: self.motor_snapshot(key) for key in VALID_PORTS}

    def beep(self, freq=650, duration_ms=110):
        if self.sound is not None:
            try:
                self.sound.play_tone(int(freq), float(duration_ms) / 1000.0)
            except Exception:
                pass


class ForkliftAgent(object):
    """Non-blocking JSON-lines session handler for 4-motor forklift inspection."""

    def __init__(self, sock, hw):
        self.sock = sock
        self.hw = hw
        # Active per-motor tasks keyed by port ("A"|"B"|"C"|"D")
        self.active_runs = {}
        self.active_jogs = {}
        self.active_drive = None
        self.ticks_per_turn_degree = TICKS_PER_TURN_DEGREE
        self.left_ratio = 1.0
        self.right_ratio = 1.0
        self.encoder_sync = True
        self.soft_start = True
        self.sync_kp = DEFAULT_SYNC_KP
        self.telemetry_enabled = True
        self.telemetry_interval = DEFAULT_TELEMETRY_INTERVAL
        self.next_telemetry = time.monotonic() + self.telemetry_interval
        self.running = True
        self._recv_buf = b""

    def send(self, payload):
        payload["ts"] = round(time.monotonic(), 3)
        send_json(self.sock, payload)

    def _drive_config_dict(self):
        return {
            "left_ratio": round(self.left_ratio, 3),
            "right_ratio": round(self.right_ratio, 3),
            "encoder_sync": self.encoder_sync,
            "soft_start": self.soft_start,
            "sync_kp": round(self.sync_kp, 3),
        }

    def send_hello(self):
        self.send({
            "type": "hello",
            "protocol": PROTOCOL_VERSION,
            "device": "ev3_forklift_lab",
            "motors": self.hw.all_snapshots(),
            "drive_config": self._drive_config_dict(),
        })

    def _finish_jog(self, port, reason):
        job = self.active_jogs.pop(port, None)
        if job is None:
            return
        self.hw.stop_motor(port, stop_action=job["stop_action"])
        snap = self.hw.motor_snapshot(port)
        self.send({
            "type": "jog_done",
            "id": job["id"],
            "port": port,
            "reason": reason,
            "start_pos": job["start_pos"],
            "end_pos": snap["pos"],
            "moved_deg": snap["pos"] - job["start_pos"],
            "stop_action": job["stop_action"],
        })

    def _cancel_port(self, port, stop_action=None, reason="stopped"):
        if port in self.active_jogs:
            self._finish_jog(port, reason)
            return
        run_job = self.active_runs.pop(port, None)
        if run_job is not None:
            self.hw.stop_motor(port, stop_action=stop_action or run_job["stop_action"])
        else:
            if self.hw.motors.get(port) is not None:
                self.hw.stop_motor(port, stop_action=stop_action)

    def _finish_drive(self, reason):
        job = self.active_drive
        if job is None:
            return
        self.active_drive = None
        for p in ("B", "C"):
            if self.hw.motors.get(p) is not None:
                self.hw.stop_motor(p, stop_action="brake")
        self.send({
            "type": "done",
            "id": job["id"],
            "action": job["action"],
            "reason": reason,
            "motors": self.hw.all_snapshots(),
        })

    def _stop_all(self, stop_action="brake"):
        if self.active_drive is not None:
            self._finish_drive("stopped")
        for port in list(self.active_jogs.keys()):
            self._finish_jog(port, "stopped")
        self.active_runs.clear()
        self.hw.stop_all(stop_action=stop_action)

    def _state_label(self):
        if self.active_drive is not None or self.active_jogs or self.active_runs:
            return "running"
        return "idle"

    def handle_message(self, msg):
        msg_type = msg.get("type")
        msg_id = msg.get("id")

        if msg_type == "ping":
            self.send({"type": "pong", "id": msg_id})
            return

        if msg_type == "get_info":
            self.send({
                "type": "info",
                "id": msg_id,
                "ok": True,
                "state": self._state_label(),
                "motors": self.hw.all_snapshots(),
                "drive_config": self._drive_config_dict(),
            })
            return

        if msg_type == "set_drive_config":
            if "left_ratio" in msg:
                self.left_ratio = max(0.5, min(1.5, float(msg["left_ratio"])))
            if "right_ratio" in msg:
                self.right_ratio = max(0.5, min(1.5, float(msg["right_ratio"])))
            if "encoder_sync" in msg:
                self.encoder_sync = bool(msg["encoder_sync"])
            if "soft_start" in msg:
                self.soft_start = bool(msg["soft_start"])
            if "sync_kp" in msg:
                self.sync_kp = max(0.0, min(1.5, float(msg["sync_kp"])))
            self.send({
                "type": "ack",
                "id": msg_id,
                "ok": True,
                "drive_config": self._drive_config_dict(),
            })
            return

        if msg_type == "stop":
            port = msg.get("port")
            stop_action = msg.get("stop_action")
            if port and str(port).strip().lower() == "drive":
                if self.active_drive is not None:
                    self._finish_drive("stopped")
                for p in ("B", "C"):
                    self.active_runs.pop(p, None)
                    if self.hw.motors.get(p) is not None:
                        self.hw.stop_motor(p, stop_action=stop_action or "brake")
            elif port and str(port).strip().lower() != "all":
                key = str(port).strip().upper()
                if key not in VALID_PORTS:
                    self.send({"type": "error", "id": msg_id, "error": "Invalid port: {}".format(port)})
                    return
                if key in ("B", "C") and self.active_drive is not None:
                    self._finish_drive("stopped")
                self._cancel_port(key, stop_action=stop_action, reason="stopped")
            else:
                self._stop_all(stop_action=stop_action or "brake")
            self.send({
                "type": "ack",
                "id": msg_id,
                "ok": True,
                "state": self._state_label(),
                "motors": self.hw.all_snapshots(),
            })
            return

        if msg_type == "motor_release":
            port = msg.get("port", "all")
            try:
                if str(port).strip().lower() == "all":
                    for p in list(self.active_jogs.keys()):
                        self._finish_jog(p, "released")
                    self.active_runs.clear()
                    self.hw.release_motor("all")
                else:
                    key, _ = self.hw.get_motor(port)
                    self.active_jogs.pop(key, None)
                    self.active_runs.pop(key, None)
                    self.hw.release_motor(key)
                self.send({
                    "type": "ack",
                    "id": msg_id,
                    "ok": True,
                    "motors": self.hw.all_snapshots(),
                })
            except Exception as err:
                self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        if msg_type == "reset_encoders":
            port = msg.get("port", "all")
            try:
                self.hw.reset_encoder(port)
                for key in ("B", "C"):
                    if str(port).upper() in (key, "ALL") and key in self.active_runs:
                        self.active_runs[key].pop("forward_origin", None)
                self.send({
                    "type": "ack",
                    "id": msg_id,
                    "ok": True,
                    "motors": self.hw.all_snapshots(),
                })
            except Exception as err:
                self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        if msg_type == "motor_jog":
            self._start_jog(msg)
            return

        if msg_type == "motor_run":
            self._start_run(msg)
            return

        if msg_type == "drive":
            if self.active_drive is not None:
                self._finish_drive("preempted")
            left = clamp_speed(msg.get("left", 0))
            right = clamp_speed(msg.get("right", 0))
            timeout = max(0.1, min(3.0, float(msg.get("timeout", 0.35))))
            now = time.monotonic()
            sync_forward = left > 0.0 and left == right and self.encoder_sync and self.sync_kp > 0.0
            if left != 0.0 and left == right:
                left = clamp_speed(left * self.left_ratio)
                right = clamp_speed(right * self.right_ratio)
            forward_origin = None
            if sync_forward and all(self.hw.motors.get(port) is not None for port in ("B", "C")):
                pos_b = int(self.hw.motors["B"].position)
                pos_c = int(self.hw.motors["C"].position)
                run_b = self.active_runs.get("B", {})
                run_c = self.active_runs.get("C", {})
                ratios = (self.left_ratio, self.right_ratio)
                origin = run_b.get("forward_origin")
                if (origin is not None and origin is run_c.get("forward_origin")
                        and origin[2] == ratios and now < min(run_b["deadline"], run_c["deadline"])):
                    forward_origin = origin
                    correction = self._encoder_correction(pos_b - origin[0], pos_c - origin[1], 1.0)
                    # A correction must not stop or reverse either wheel on a forward hold.
                    limit = min(left, right) / 2.0
                    correction = max(-limit, min(limit, correction))
                    left = clamp_speed(left - correction)
                    right = clamp_speed(right + correction)
                else:
                    forward_origin = (pos_b, pos_c, ratios)
            for p, spd in (("B", left), ("C", right)):
                if self.hw.motors.get(p) is None:
                    continue
                if p in self.active_jogs:
                    self._finish_jog(p, "preempted")
                if spd == 0.0:
                    self.active_runs.pop(p, None)
                    self.hw.stop_motor(p, stop_action="brake")
                else:
                    self.hw.start_continuous(p, spd)
                    self.active_runs[p] = {
                        "started_at": now,
                        "deadline": now + timeout,
                        "stop_action": "brake",
                        "stall_protect": False,
                        "forward_origin": forward_origin,
                    }
            self.send({"type": "ack", "id": msg_id, "ok": True, "state": self._state_label()})
            return

        if msg_type == "drive_action":
            self._start_drive_action(msg)
            return

        if msg_type == "beep":
            self.hw.beep(msg.get("freq", 650), msg.get("duration_ms", 110))
            self.send({"type": "ack", "id": msg_id, "ok": True})
            return

        if msg_type == "quit":
            self._stop_all(stop_action="coast")
            self.send({"type": "ack", "id": msg_id, "ok": True, "state": "quitting"})
            self.running = False
            return

        self.send({"type": "error", "id": msg_id, "error": "Unknown message type: {}".format(msg_type)})

    def _start_drive_action(self, msg):
        msg_id = msg.get("id")
        action = str(msg.get("action", "")).strip().lower()
        if action not in VALID_DRIVE_ACTIONS:
            self.send({"type": "error", "id": msg_id, "error": "Invalid drive action: {}".format(action)})
            return
        if self.hw.motors.get("B") is None or self.hw.motors.get("C") is None:
            self.send({"type": "error", "id": msg_id, "error": "Drive motors B and C must both be connected"})
            return

        speed = max(5.0, min(65.0, abs(float(msg.get("speed", 25.0)))))
        if action == "forward":
            left_s, right_s = speed, speed
        elif action == "backward":
            left_s, right_s = -speed, -speed
        elif action == "turn_right":
            left_s, right_s = speed, -speed
        else:
            left_s, right_s = -speed, speed

        if self.active_drive is not None:
            self._finish_drive("preempted")
        for p in ("B", "C"):
            if p in self.active_jogs:
                self._finish_jog(p, "preempted")
            self.active_runs.pop(p, None)

        duration = msg.get("duration")
        rotations = msg.get("rotations")
        turn_degrees = msg.get("turn_degrees")

        target_ticks = None
        if rotations is not None:
            cpr = float(getattr(self.hw.motors["B"], "count_per_rot", 360))
            target_ticks = abs(float(rotations)) * cpr
        elif turn_degrees is not None:
            target_ticks = abs(float(turn_degrees)) * self.ticks_per_turn_degree

        now = time.monotonic()
        if duration is not None:
            end_time = now + max(0.05, min(20.0, float(duration)))
        elif target_ticks is not None:
            end_time = now + 15.0
        else:
            end_time = now + 1.0

        start_b = int(self.hw.motors["B"].position)
        start_c = int(self.hw.motors["C"].position)
        is_straight = action in ("forward", "backward")
        base_left = clamp_speed(left_s * self.left_ratio) if is_straight else left_s
        base_right = clamp_speed(right_s * self.right_ratio) if is_straight else right_s
        self.active_drive = {
            "id": msg_id,
            "action": action,
            "is_straight": is_straight,
            "direction": 1.0 if action == "forward" else (-1.0 if action == "backward" else 0.0),
            "base_left": base_left,
            "base_right": base_right,
            "start_b": start_b,
            "start_c": start_c,
            "started_at": now,
            "target_ticks": target_ticks,
            "end_time": end_time,
            "has_explicit_duration": duration is not None,
        }
        init_scale = 0.45 if self.soft_start else 1.0
        self.hw.start_continuous("B", base_left * init_scale)
        self.hw.start_continuous("C", base_right * init_scale)
        self.send({"type": "ack", "id": msg_id, "ok": True, "action": action, "state": self._state_label()})

    def _start_jog(self, msg):
        msg_id = msg.get("id")
        try:
            port, m = self.hw.get_motor(msg.get("port"))
        except Exception as err:
            self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        degrees = float(msg.get("degrees", 15.0))
        if abs(degrees) < 1.0:
            self.send({"type": "error", "id": msg_id, "error": "degrees must be non-zero"})
            return
        degrees = max(-720.0, min(720.0, degrees))
        speed_mag = max(5.0, min(60.0, abs(float(msg.get("speed", 15.0)))))
        signed_speed = speed_mag if degrees > 0 else -speed_mag
        stop_action = msg.get("stop_action")
        if stop_action not in VALID_STOP_ACTIONS:
            stop_action = self.hw.default_stops[port]
        stall_protect = bool(msg.get("stall_protect", True))

        if port in self.active_jogs:
            self._finish_jog(port, "preempted")
        self.active_runs.pop(port, None)

        now = time.monotonic()
        start_pos = int(m.position)
        self.active_jogs[port] = {
            "id": msg_id,
            "start_pos": start_pos,
            "target_delta": abs(degrees),
            "stop_action": stop_action,
            "stall_protect": stall_protect,
            "started_at": now,
            "deadline": now + 8.0,  # Hard safety cap
        }
        self.hw.start_continuous(port, signed_speed)
        self.send({
            "type": "ack",
            "id": msg_id,
            "ok": True,
            "port": port,
            "start_pos": start_pos,
            "state": self._state_label(),
        })

    def _start_run(self, msg):
        msg_id = msg.get("id")
        try:
            port, _ = self.hw.get_motor(msg.get("port"))
        except Exception as err:
            self.send({"type": "error", "id": msg_id, "error": str(err)})
            return

        speed = max(-60.0, min(60.0, float(msg.get("speed", 0.0))))
        timeout = max(0.1, min(2.0, float(msg.get("timeout", 0.35))))
        stop_action = msg.get("stop_action")
        if stop_action not in VALID_STOP_ACTIONS:
            stop_action = self.hw.default_stops[port]
        stall_protect = bool(msg.get("stall_protect", True))

        if port in self.active_jogs:
            self._finish_jog(port, "preempted")

        now = time.monotonic()
        if speed == 0.0:
            self.active_runs.pop(port, None)
            self.hw.stop_motor(port, stop_action=stop_action)
        else:
            existing = self.active_runs.get(port)
            started_at = existing["started_at"] if existing is not None else now
            self.hw.start_continuous(port, speed)
            self.active_runs[port] = {
                "started_at": started_at,
                "deadline": now + timeout,
                "stop_action": stop_action,
                "stall_protect": stall_protect,
            }
        self.send({"type": "ack", "id": msg_id, "ok": True, "port": port, "state": self._state_label()})

    def _encoder_correction(self, delta_b, delta_c, direction):
        ratio = self.left_ratio / max(self.right_ratio, 0.1)
        error = (delta_b - delta_c * ratio) * direction
        return max(-10.0, min(10.0, self.sync_kp * error))

    def tick(self):
        now = time.monotonic()

        # Monitor active hold-to-run motors
        for port in list(self.active_runs.keys()):
            job = self.active_runs[port]
            if job["stall_protect"] and (now - job["started_at"] >= STALL_GRACE_SEC):
                if self.hw.is_stalled(port):
                    self.active_runs.pop(port, None)
                    self.hw.stop_motor(port, stop_action=job["stop_action"])
                    self.send({
                        "type": "event",
                        "event": "stall_stop",
                        "port": port,
                        "pos": self.hw.motor_snapshot(port)["pos"],
                    })
                    continue
            if now >= job["deadline"]:
                self.active_runs.pop(port, None)
                self.hw.stop_motor(port, stop_action=job["stop_action"])

        # Monitor active discrete drive action (B+C) with soft-start & closed-loop encoder sync
        if self.active_drive is not None:
            drv = self.active_drive
            pos_b = int(self.hw.motors["B"].position)
            pos_c = int(self.hw.motors["C"].position)
            delta_b = pos_b - drv["start_b"]
            delta_c = pos_c - drv["start_c"]

            if drv["target_ticks"] is not None:
                moved = (abs(delta_b) + abs(delta_c)) / 2.0
                if moved >= drv["target_ticks"]:
                    self._finish_drive("completed")
            if self.active_drive is not None and now >= drv["end_time"]:
                reason = "completed" if (drv["has_explicit_duration"] or drv["target_ticks"] is None) else "timeout"
                self._finish_drive(reason)
            if self.active_drive is not None:
                elapsed = now - drv["started_at"]
                ramp = 1.0
                if self.soft_start and elapsed < SOFT_START_SEC:
                    ramp = 0.45 + 0.55 * (elapsed / SOFT_START_SEC)
                cmd_l = drv["base_left"] * ramp
                cmd_r = drv["base_right"] * ramp
                if drv["is_straight"] and self.encoder_sync and self.sync_kp > 0.0:
                    # Target: delta_b / left_ratio == delta_c / right_ratio
                    corr = self._encoder_correction(delta_b, delta_c, drv["direction"])
                    cmd_l = clamp_speed(cmd_l - corr * drv["direction"])
                    cmd_r = clamp_speed(cmd_r + corr * drv["direction"])
                self.hw.start_continuous("B", cmd_l)
                self.hw.start_continuous("C", cmd_r)

        # Monitor active relative angle jogs
        for port in list(self.active_jogs.keys()):
            job = self.active_jogs[port]
            snap = self.hw.motor_snapshot(port)
            moved = abs(snap["pos"] - job["start_pos"])
            if moved >= job["target_delta"]:
                self._finish_jog(port, "completed")
                continue
            if job["stall_protect"] and (now - job["started_at"] >= STALL_GRACE_SEC):
                if snap["stalled"]:
                    self._finish_jog(port, "stalled")
                    continue
            if now >= job["deadline"]:
                self._finish_jog(port, "timeout")
                continue

        # Periodic 4-motor telemetry
        if self.telemetry_enabled and now >= self.next_telemetry:
            self.next_telemetry = now + self.telemetry_interval
            self.send({
                "type": "telemetry",
                "state": self._state_label(),
                "motors": self.hw.all_snapshots(),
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
    parser = argparse.ArgumentParser(description="Standalone G1 EV3 Forklift Motor Lab Agent")
    parser.add_argument("--host", default=DEFAULT_PC_HOST, help="PC server IP")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="PC server TCP port")
    return parser.parse_args()


def main():
    args = parse_args()
    print("Initializing G1 Forklift motors (A, B, C, D)...", flush=True)
    hw = ForkliftHardware()
    print("Connecting to {}:{}...".format(args.host, args.port), flush=True)
    try:
        sock = socket.create_connection((args.host, args.port), timeout=10)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            agent = ForkliftAgent(sock, hw)
            print("Connected! Waiting for JSON motor lab commands.", flush=True)
            agent.run()
        finally:
            sock.close()
    finally:
        hw.stop_all(stop_action="coast")
        print("Forklift agent stopped cleanly.", flush=True)


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyboardInterrupt) as error:
        print("Forklift agent exited: {}".format(error), flush=True)
        sys.exit(1)
