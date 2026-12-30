"""Automated loopback & Python 3.5 tests for the standalone G1 Forklift Motor Lab."""

from __future__ import annotations

import ast
import importlib.util
import socket
import sys
import threading
import time
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from forklift.pc_forklift_lab import ForkliftBridge, create_app  # noqa: E402


def load_forklift_agent():
    ev3dev2 = types.ModuleType("ev3dev2")
    motor = types.ModuleType("ev3dev2.motor")
    motor.LargeMotor = object
    motor.MediumMotor = object
    motor.OUTPUT_A = "outA"
    motor.OUTPUT_B = "outB"
    motor.OUTPUT_C = "outC"
    motor.OUTPUT_D = "outD"
    sound = types.ModuleType("ev3dev2.sound")
    sound.Sound = object

    sys.modules["ev3dev2"] = ev3dev2
    sys.modules["ev3dev2.motor"] = motor
    sys.modules["ev3dev2.sound"] = sound

    spec = importlib.util.spec_from_file_location(
        "ev3_forklift_lab", ROOT / "forklift" / "ev3_forklift_lab.py"
    )
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


class FakeMotor:
    def __init__(self, port: str) -> None:
        self.port = port
        self.position = 0
        self.speed = 0.0
        self.stop_action = "brake"
        self.stalled = False
        self.last_stop = None
        self._last_t = time.monotonic()

    def advance(self) -> None:
        now = time.monotonic()
        dt = now - self._last_t
        self._last_t = now
        if not self.stalled:
            self.position += int(self.speed * 10.0 * dt)


class FakeForkliftHardware:
    def __init__(self) -> None:
        self.motors = {p: FakeMotor(p) for p in ("A", "B", "C", "D")}
        self.roles = {"A": "lift", "B": "left_drive", "C": "right_drive", "D": "gripper"}
        self.default_stops = {"A": "hold", "B": "brake", "C": "brake", "D": "hold"}
        self.role_to_phys = {"A": "outB", "B": "outA", "C": "outD", "D": "outC"}
        self.color_id = 5
        self.color_name = "Red"
        self.gyro_raw_angle = 45
        self.gyro_offset = 0
        self.gyro_rate = 0
        self.nxtcam_tracking = True
        self.nxtcam_mode = "object"
        self.nxtcam_blobs = [
            {"color": 1, "x1": 70, "y1": 80, "x2": 100, "y2": 110, "cx": 85.0, "cy": 95.0, "w": 30, "h": 30, "area": 900}
        ]

    def get_motor(self, port: str):
        key = str(port).strip().upper()
        if key not in self.motors:
            raise ValueError(f"Invalid port {port}")
        return key, self.motors[key]

    def stop_motor(self, port: str, stop_action=None) -> None:
        key, m = self.get_motor(port)
        m.advance()
        m.speed = 0.0
        m.last_stop = stop_action or self.default_stops[key]

    def stop_all(self, stop_action="brake") -> None:
        for p in self.motors:
            self.stop_motor(p, stop_action=stop_action)

    def release_motor(self, port: str) -> None:
        if str(port).lower() == "all":
            self.stop_all("coast")
        else:
            self.stop_motor(port, "coast")

    def reset_encoder(self, port: str) -> None:
        if str(port).lower() == "all":
            for m in self.motors.values():
                m.advance()
                m.position = 0
        else:
            _, m = self.get_motor(port)
            m.advance()
            m.position = 0

    def start_continuous(self, port: str, speed: float) -> None:
        _, m = self.get_motor(port)
        m.advance()
        m.speed = float(speed)

    def is_stalled(self, port: str) -> bool:
        _, m = self.get_motor(port)
        return m.stalled

    def motor_snapshot(self, port: str) -> dict:
        m = self.motors[port]
        m.advance()
        return {
            "port": self.role_to_phys[port],
            "role": self.roles[port],
            "connected": True,
            "pos": int(m.position),
            "speed": int(m.speed),
            "stalled": m.stalled,
            "count_per_rot": 360,
        }

    def motor_map_snapshot(self) -> dict:
        return dict(self.role_to_phys)

    def set_motor_map(self, swap_drive=False, swap_mech=False, explicit_map=None) -> dict:
        if isinstance(explicit_map, dict):
            self.role_to_phys.update(explicit_map)
        if swap_drive:
            self.role_to_phys["B"], self.role_to_phys["C"] = self.role_to_phys["C"], self.role_to_phys["B"]
            self.motors["B"], self.motors["C"] = self.motors["C"], self.motors["B"]
        if swap_mech:
            self.role_to_phys["A"], self.role_to_phys["D"] = self.role_to_phys["D"], self.role_to_phys["A"]
            self.motors["A"], self.motors["D"] = self.motors["D"], self.motors["A"]
        return dict(self.role_to_phys)

    def all_snapshots(self) -> dict:
        return {p: self.motor_snapshot(p) for p in ("A", "B", "C", "D")}

    def reset_gyro(self, hard: bool = False) -> dict:
        if hard:
            self.gyro_raw_angle = 0
            self.gyro_offset = 0
        else:
            self.gyro_offset = self.gyro_raw_angle
        return self.all_sensor_snapshots()["gyro"]

    def nxtcam_command(self, command: str) -> dict:
        cmd = str(command).strip().lower()
        if cmd == "enable":
            self.nxtcam_tracking = True
        elif cmd == "disable":
            self.nxtcam_tracking = False
        elif cmd == "object_mode":
            self.nxtcam_mode = "object"
        elif cmd == "line_mode":
            self.nxtcam_mode = "line"
        elif cmd == "reconnect":
            self.nxtcam_tracking = True
        else:
            raise ValueError(f"Unknown NXTCam command: {command}")
        return {"command": cmd, "ok": True}

    def all_sensor_snapshots(self) -> dict:
        return {
            "color": {
                "port": "in1",
                "connected": True,
                "color_id": self.color_id,
                "color_name": self.color_name,
            },
            "gyro": {
                "port": "in2",
                "connected": True,
                "angle": self.gyro_raw_angle - self.gyro_offset,
                "raw_angle": self.gyro_raw_angle,
                "rate": self.gyro_rate,
            },
            "nxtcam": {
                "port": "in3",
                "connected": True,
                "i2c_bus": 5,
                "i2c_addr": "0x01",
                "vendor": "mndsnsrs",
                "device_id": "NXTCam5",
                "firmware": "V5.0",
                "tracking": self.nxtcam_tracking,
                "mode": self.nxtcam_mode,
                "count": len(self.nxtcam_blobs) if self.nxtcam_tracking else 0,
                "blobs": list(self.nxtcam_blobs) if self.nxtcam_tracking else [],
                "error": None,
            },
        }

    def beep(self, freq=650, duration_ms=110) -> None:
        pass


class ForkliftLabTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.agent_mod = load_forklift_agent()

    def setUp(self) -> None:
        self.bridge = ForkliftBridge(host="127.0.0.1", port=0)
        self.bridge.start()
        self.hw = FakeForkliftHardware()
        self.sock = socket.create_connection(("127.0.0.1", self.bridge.port), timeout=3)
        self.agent = self.agent_mod.ForkliftAgent(self.sock, self.hw)
        self.thread = threading.Thread(target=self.agent.run, daemon=True)
        self.thread.start()

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if self.bridge.connected and self.bridge.status_snapshot()["hello"] is not None:
                break
            time.sleep(0.02)
        self.assertTrue(self.bridge.connected)

    def tearDown(self) -> None:
        try:
            if self.bridge.connected:
                self.bridge.quit_ev3()
        except Exception:
            pass
        self.thread.join(timeout=2.0)
        self.sock.close()
        self.bridge.close()

    def test_python35_compatible(self) -> None:
        src = (ROOT / "forklift" / "ev3_forklift_lab.py").read_text(encoding="utf-8")
        tree = ast.parse(src)
        for node in ast.walk(tree):
            self.assertNotIsInstance(node, ast.JoinedStr, "No f-strings allowed on EV3 Python 3.5")
            self.assertNotIsInstance(node, ast.AnnAssign, "No variable annotations allowed on EV3 Python 3.5")
            if hasattr(ast, "NamedExpr"):
                self.assertNotIsInstance(node, ast.NamedExpr, "No walrus operator allowed on EV3 Python 3.5")

    def test_jog_release_reset_and_stall_cutoff(self) -> None:
        info = self.bridge.get_info()
        self.assertEqual(set(info["motors"].keys()), {"A", "B", "C", "D"})

        # Jog lift motor A by +20 deg with hold stop_action
        ack = self.bridge.motor_jog("A", degrees=20, speed=25, stop_action="hold")
        self.assertTrue(ack["ok"])
        time.sleep(0.25)
        self.assertEqual(self.hw.motors["A"].speed, 0.0)
        self.assertEqual(self.hw.motors["A"].last_stop, "hold")
        self.assertGreaterEqual(self.hw.motors["A"].position, 20)

        # Release motor A to coast & reset encoder
        self.bridge.motor_release("A")
        self.assertEqual(self.hw.motors["A"].last_stop, "coast")
        self.bridge.reset_encoders("A")
        self.assertEqual(self.hw.motors["A"].position, 0)

        # Stall cutoff on gripper D
        self.hw.motors["D"].stalled = True
        self.bridge.motor_jog("D", degrees=60, speed=20, stop_action="hold", stall_protect=True)
        time.sleep(0.32)
        self.assertEqual(self.hw.motors["D"].speed, 0.0)
        self.assertEqual(self.hw.motors["D"].last_stop, "hold")

    def test_flask_ui_renders(self) -> None:
        app = create_app(self.bridge)
        for path in ("/", "/drive", "/sequences"):
            r = app.test_client().get(path)
            self.assertEqual(r.status_code, 200)

    def test_sensor_telemetry_is_available_until_disconnect(self) -> None:
        bridge = ForkliftBridge()
        client = create_app(bridge).test_client()
        sensors = {
            "color": {"connected": True, "color_name": "Blue", "port": "in3"},
            "gyro": {"connected": True, "angle": 0, "rate": -2, "port": "in4"},
            "nxtcam": {"connected": True, "count": 0, "blobs": [], "port": "in2"},
        }
        bridge._dispatch_incoming({"type": "hello", "sensors": sensors})
        bridge._dispatch_incoming({"type": "telemetry", "state": "idle"})
        self.assertEqual(client.get("/api/status").json["status"]["sensors"], sensors)
        camera = {**sensors["nxtcam"], "count": 1, "blobs": [{"color": 1, "x1": 2, "y1": 3, "x2": 4, "y2": 5}]}
        bridge._dispatch_incoming({"type": "telemetry", "sensors": {**sensors, "nxtcam": camera}})
        self.assertEqual(client.get("/api/status").json["status"]["sensors"]["nxtcam"], camera)
        bridge._on_disconnect()
        self.assertEqual(client.get("/api/status").json["status"]["sensors"], {})

    def test_catch_lift_and_drive_sequence(self) -> None:
        results = self.bridge.run_sequence([
            {"type": "drive_action", "action": "forward", "speed": 25, "duration": 0.12},
            {"type": "motor_jog", "port": "D", "degrees": 25, "speed": 25, "stop_action": "hold"},
            {"type": "pause", "duration": 0.06},
            {"type": "motor_jog", "port": "A", "degrees": 25, "speed": 25, "stop_action": "hold"},
            {"type": "drive_action", "action": "backward", "speed": 25, "duration": 0.12},
            {"type": "beep", "freq": 750, "duration_ms": 80},
        ])
        self.assertEqual(len(results), 6)
        self.assertEqual(results[0]["reason"], "completed")
        self.assertEqual(results[1]["reason"], "completed")
        self.assertEqual(results[3]["reason"], "completed")
        self.assertEqual(results[4]["reason"], "completed")
        # Crucial forklift check: A (lift) and D (gripper) stay on 'hold' after driving!
        self.assertEqual(self.hw.motors["A"].last_stop, "hold")
        self.assertEqual(self.hw.motors["D"].last_stop, "hold")
        self.assertEqual(self.hw.motors["B"].speed, 0.0)
        self.assertEqual(self.hw.motors["C"].speed, 0.0)

    def test_drive_config_ratio_and_sync(self) -> None:
        ack = self.bridge.set_drive_config(left_ratio=0.90, right_ratio=1.0, encoder_sync=True, soft_start=False)
        self.assertTrue(ack["ok"])
        self.assertAlmostEqual(ack["drive_config"]["left_ratio"], 0.90)
        self.assertAlmostEqual(ack["drive_config"]["right_ratio"], 1.0)
        self.assertTrue(ack["drive_config"]["encoder_sync"])
        self.assertFalse(ack["drive_config"]["soft_start"])
        # Continuous drive straight scales left wheel B by 0.90
        self.bridge.drive(30, 30, timeout=0.3)
        time.sleep(0.05)
        self.assertAlmostEqual(self.hw.motors["B"].speed, 27.0)
        self.assertAlmostEqual(self.hw.motors["C"].speed, 30.0)

    def test_forward_hold_sync_preserves_origin_and_watchdog(self) -> None:
        hardware = FakeForkliftHardware()
        agent = self.agent_mod.ForkliftAgent(None, hardware)
        agent.send = lambda message: None
        left, right = hardware.motors["B"], hardware.motors["C"]
        left.advance = right.advance = lambda: None
        left.position, right.position = 200, 500
        forward = {"type": "drive", "left": 20, "right": 20}

        agent.handle_message(forward)
        self.assertEqual((left.speed, right.speed), (20, 20))
        left.position += 55
        right.position += 45
        for _ in range(2):
            agent.handle_message(forward)
            self.assertEqual((left.speed, right.speed), (17, 23))

        agent.handle_message({"type": "reset_encoders", "port": "B"})
        agent.handle_message(forward)
        self.assertEqual((left.speed, right.speed), (20, 20))

        for job in agent.active_runs.values():
            job["deadline"] = 0
        agent.tick()
        self.assertEqual((left.speed, right.speed), (0, 0))
        agent.handle_message(forward)
        self.assertEqual((left.speed, right.speed), (20, 20))

        agent.handle_message({"type": "drive", "left": -20, "right": 20})
        self.assertEqual((left.speed, right.speed), (-20, 20))
        agent.handle_message(forward)
        self.assertEqual((left.speed, right.speed), (20, 20))


class PickupTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Historical recordings and synthetic offsets use the original mount.
        from unittest.mock import patch
        cls.mount = patch("forklift.ev3_pickup_trial.GRIPPER_X",120)
        cls.mount.start()
        cls.gyro_mount = patch("forklift.ev3_pickup_trial.PickupMixin.gyro_sign",0)
        cls.gyro_mount.start()

    @classmethod
    def tearDownClass(cls):
        cls.mount.stop()
        cls.gyro_mount.stop()

    def setUp(self):
        from forklift.ev3_pickup_trial import PickupMixin
        base = load_forklift_agent()

        class Trial(PickupMixin, base.ForkliftAgent):
            pass

        self.hw = FakeForkliftHardware()
        hw = self.hw
        hw.color = 1
        hw.gyro_snapshot = lambda: dict(connected=True, port="in4", raw_angle=0, rate=0)
        hw.color_snapshot = lambda: dict(port="in3", connected=True, color_id=hw.color)
        self.cam = dict(connected=True, tracking=True, port="in2", mode="object",
                        count=1, blobs=[dict(color=32, x1=114, x2=154, cx=134, cy=139, w=40, h=40)])
        hw.nxtcam_snapshot = lambda: self.cam
        hw.all_sensor_snapshots = lambda: {"nxtcam": self.cam, "color": hw.color_snapshot()}
        snap = hw.motor_snapshot
        hw.motor_snapshot = lambda p: dict(snap(p), port="out" + dict(zip("ABCD", "BADC"))[p])
        self.calls = []
        for p in "BC":
            hw.motors[p].run_timed = lambda port=p, **kw: self.calls.append((port, kw))
        hw.motors["D"].run_to_rel_pos = lambda **kw: self.calls.append(("D", kw))
        self.agent = Trial(None, hw)
        self.sent = []
        self.agent.send = self.sent.append

    def start(self, floor=False, continuous=False):
        a = self.agent
        a.handle_message(dict(type="pickup_arm", angle=30, clear_floor=floor, sensor_stop=continuous))
        self.assertFalse(self.calls)
        self.token = a.job["token"]
        a.handle_message(dict(type="pickup_hold", token=self.token))
        a.tick()
        self.assertFalse(self.calls)
        a.job["next_check"] = a.job["next_frame"] = 0
        a.tick()

    def test_tcp_disconnect_brakes_during_pickup(self):
        bridge = ForkliftBridge(host="127.0.0.1", port=0)
        bridge.start()
        sock = socket.create_connection(("127.0.0.1",bridge.port), timeout=3)
        a = self.agent
        self.place(120)
        del a.send
        a.sock = sock
        thread = threading.Thread(target=a.run, daemon=True)
        thread.start()
        try:
            for _ in range(100):
                if bridge.connected and bridge.status_snapshot()["hello"]:
                    break
                time.sleep(0.02)
            ack = bridge.send_request(dict(type="pickup_arm",angle=30,clear_floor=True,sensor_stop=True))
            for seq in range(1,9):
                reply = bridge.send_request(dict(type="pickup_hold",token=ack["token"],seq=seq))
                self.assertTrue(reply["ok"])
                time.sleep(0.08)
            self.assertTrue(self.calls)
            self.assertIsNotNone(a.job)
            bridge._client_sock.shutdown(socket.SHUT_WR)
            thread.join(1)
            self.assertFalse(thread.is_alive())
            self.assertIsNone(a.job)
            self.assertIn("Agent disconnected",a.note)
            for p in "BC":
                self.assertEqual(self.hw.motors[p].last_stop,"brake")
            self.assertFalse(any(p == "D" for p,_ in self.calls))
        finally:
            a.running = False
            thread.join(1)
            bridge.close()
            sock.close()

    def test_trial_loopback(self):
        bridge = ForkliftBridge(host="127.0.0.1", port=0)
        bridge.start()
        sock = socket.create_connection(("127.0.0.1", bridge.port), timeout=3)
        a = self.agent
        del a.send
        a.sock = sock
        thread = threading.Thread(target=a.run, daemon=True)
        thread.start()
        try:
            for _ in range(100):
                if bridge.connected and bridge.status_snapshot()["hello"]:
                    break
                time.sleep(0.02)
            ack = bridge.send_request(dict(type="pickup_arm", angle=30))
            self.assertTrue(ack["ok"])
            self.assertFalse(self.calls)
            bridge.send_request(dict(type="pickup_hold", token=ack["token"]))
            time.sleep(0.22)
            self.assertTrue(self.calls)
            bridge.stop(port="all")
            self.assertIsNone(a.job)
            self.assertEqual(bridge.send_request(dict(type="pickup_hold", token=ack["token"]))["type"], "error")
        finally:
            a.running = False
            thread.join(1)
            bridge.close()
            sock.close()

    def test_pick(self):
        self.start()
        self.assertEqual([p for p, kw in self.calls], ["B", "C"])
        self.assertGreater(self.calls[0][1]["speed_sp"], self.calls[1][1]["speed_sp"])
        self.assertLessEqual(self.calls[0][1]["time_sp"], 250)
        self.cam["count"] = 0
        self.sample()
        self.assertEqual(self.agent.job["phase"], "final")
        drive_calls = len(self.calls)
        self.hw.color = 5
        for n in range(3):
            self.agent.job["next_check"] = 0
            self.agent.tick()
            if n < 2:
                self.assertEqual(len(self.calls), drive_calls)
        self.assertEqual(self.calls[-1][0], "D")
        self.assertEqual(self.calls[-1][1]["position_sp"], -30)
        self.hw.motors["D"].position = -30
        self.agent.job["next_check"] = 0
        self.agent.tick()
        self.assertIsNone(self.agent.job)
        self.assertEqual(self.hw.motors["D"].last_stop, "hold")

    def test_loss_and_timeout(self):
        self.start()
        self.cam["count"] = 0
        self.sample()
        self.assertEqual(self.agent.job["phase"], "final")
        self.assertEqual([c["speed_sp"] for _, c in self.calls[-2:]], [52, 52])
        self.agent.job["lease"] = 0
        self.agent.tick()
        self.assertIsNone(self.agent.job)
        self.assertEqual(len(self.calls), 4)
        self.assertEqual(self.hw.motors["B"].last_stop, "brake")

    def test_wrong_color_and_stale_hold(self):
        self.cam["blobs"][0]["color"] = 16
        self.start()
        self.assertFalse(self.calls)
        self.hw.color = 5
        self.agent.job["next_check"] = 0
        self.agent.tick()
        self.assertIsNone(self.agent.job)
        self.agent.handle_message(dict(type="pickup_arm", angle=30))
        self.assertIsNone(self.agent.job)
        self.assertFalse(self.calls)

    def sample(self):
        self.agent.job.update(next_check=0, next_frame=0)
        self.agent.tick()

    def aligned(self):
        self.gyro = dict(connected=True, port="in4", raw_angle=13, rate=0)
        self.hw.gyro_snapshot = lambda: self.gyro
        self.cam["blobs"][0].update(x1=100, x2=140, cx=120, cy=139)
        self.start()
        self.sample()
        self.cam["count"] = 0
        self.sample()
        self.assertEqual(self.agent.job["phase"], "final")

    def test_final_approach_red(self):
        self.aligned()
        self.hw.motors["B"].position = 4
        self.sample()
        left, right = self.calls[-2:]
        self.assertLess(left[1]["speed_sp"], right[1]["speed_sp"])
        self.assertLessEqual(right[1]["time_sp"], 230)
        self.agent.job["last_seen"] -= 0.8
        self.hw.color = 5
        self.sample()
        self.assertEqual(self.hw.motors["C"].last_stop, "brake")
        self.sample()
        self.assertNotEqual(self.calls[-1][0], "D")
        self.sample()
        self.assertEqual(self.calls[-1][0], "D")
        self.assertEqual(self.calls[-1][1]["position_sp"], -30)

    def test_slow_camera_does_not_block_straight_or_red(self):
        from concurrent.futures import ThreadPoolExecutor
        self.aligned()
        entered, release = threading.Event(), threading.Event()
        def slow_camera():
            entered.set()
            release.wait(1)
            return self.cam
        self.hw.nxtcam_snapshot = slow_camera
        with ThreadPoolExecutor(max_workers=1) as pool:
            self.agent.camera_pool = pool
            try:
                self.sample()
                self.assertTrue(entered.wait(0.2))
                self.assertFalse(self.agent.job["camera_read"].done())
                self.agent.job["frame_at"] -= 0.3
                n = len(self.calls)
                for _ in range(3):
                    self.agent._sensor_snapshots()
                    self.sample()
                self.assertEqual(len(self.calls), n+6)
                self.assertFalse(self.agent.job["camera_read"].done())
                self.hw.color = 5
                self.sample()
                self.assertEqual(self.agent.job["phase"], "confirm")
                self.assertEqual(self.hw.motors["B"].last_stop, "brake")
            finally:
                release.set()
                self.agent.finish_pickup("test")

    def test_async_camera_error_brakes(self):
        from concurrent.futures import ThreadPoolExecutor
        self.aligned()
        self.hw.nxtcam_snapshot = lambda: dict(connected=False)
        with ThreadPoolExecutor(max_workers=1) as pool:
            self.agent.camera_pool = pool
            self.sample()
            self.agent.job["camera_read"].result(1)
            self.sample()
            self.assertIsNone(self.agent.job)
            self.assertIn("IN2 unavailable", self.agent.note)
            self.assertEqual(self.hw.motors["C"].last_stop, "brake")

    def test_final_aborts(self):
        for reason in ("lost_hold", "drift", "gyro", "limit", "timeout", "slip", "stop", "in2", "other"):
            with self.subTest(reason=reason):
                self.setUp()
                self.aligned()
                self.sample()
                n = len(self.calls)
                if reason == "lost_hold":
                    self.agent.job["lease"] = 0
                elif reason == "drift":
                    self.gyro["raw_angle"] += 4
                elif reason == "gyro":
                    self.gyro["connected"] = False
                elif reason == "limit":
                    for p in "BC":
                        self.hw.motors[p].position = 180
                elif reason == "timeout":
                    self.agent.job["final_end"] = 0
                elif reason == "slip":
                    self.hw.motors["B"].position = 10
                elif reason == "in2":
                    self.cam["error"] = "Disconnected"
                elif reason == "other":
                    self.hw.color = 4
                    self.sample()
                    self.assertEqual(len(self.calls), n)
                    self.assertEqual(self.hw.motors["B"].last_stop, "brake")
                if reason == "stop":
                    self.agent.handle_message(dict(type="stop", port="drive"))
                else:
                    self.sample()
                self.assertIsNone(self.agent.job)
                self.assertEqual(len(self.calls), n)
                for p in "BC":
                    self.assertEqual(self.hw.motors[p].last_stop, "brake")

    def test_center_then_clipped_strip_then_red(self):
        self.gyro = dict(connected=True, port="in4", raw_angle=-3, rate=0)
        self.hw.gyro_snapshot = lambda: self.gyro
        b = self.cam["blobs"][0]
        b.update(cx=114, cy=112, x1=94, x2=134)
        self.start()
        self.sample()
        b.update(cx=124, cy=154.5, w=42, h=9, x1=103, x2=145)
        self.sample()
        self.assertEqual(self.agent.job["phase"], "final")
        self.cam["count"] = 0
        for p in "BC":
            self.hw.motors[p].position = 100
        self.sample()
        self.assertEqual([cmd["speed_sp"] for _, cmd in self.calls[-2:]], [52, 52])
        self.hw.color = 5
        self.sample()
        self.assertEqual(self.agent.job["phase"], "confirm")
        self.sample()
        self.assertNotEqual(self.calls[-1][0], "D")
        self.sample()
        self.assertEqual(self.calls[-1][0], "D")

    def test_final_total_limit_and_bad_camera(self):
        for reason in ("total", "malformed", "color_fault"):
            with self.subTest(reason=reason):
                self.setUp()
                self.aligned()
                if reason == "total":
                    for p in "BC":
                        self.agent.job["origins"] = [130, 130]
                        self.hw.motors[p].position = 270
                elif reason == "malformed":
                    self.cam["count"] = 3
                else:
                    self.hw.color_snapshot = lambda: {"connected": False}
                n = len(self.calls)
                self.sample()
                self.assertIsNone(self.agent.job)
                self.assertEqual(len(self.calls), n)

    def test_bottom_strip_after_two_frames(self):
        self.hw.gyro_snapshot = lambda: dict(connected=True, port="in4", raw_angle=-7, rate=0)
        self.cam["blobs"][0].update(cx=118, x1=98, x2=138)
        self.start()
        self.cam.update(count=3, blobs=[
            dict(color=32, cx=117.5, cy=152.5, w=45, h=13, x1=95, x2=140),
            dict(color=32, cx=15.5, cy=140, w=31, h=24, x1=0, x2=31),
            dict(color=32, cx=31.5, cy=118, w=19, h=14, x1=22, x2=41)])
        self.sample()
        self.assertEqual(self.agent.job["phase"], "final")
        self.sample()
        self.assertEqual([c["speed_sp"] for _, c in self.calls[-2:]], [52, 52])

    def test_strip_alone_or_stale_cannot_drive(self):
        for stale in (False, True):
            self.setUp()
            if stale:
                self.start()
                self.agent.job["last_seen"] -= 0.5
            self.cam["blobs"][0].update(cx=117.5, cy=152.5, w=45, h=13, x1=95, x2=140)
            n = len(self.calls)
            if not stale:
                self.start()
            self.sample()
            self.assertEqual(len(self.calls), n)
            self.assertEqual(self.agent.job["phase"], "seek")

    def test_separate_phase_deadlines(self):
        self.hw.gyro_snapshot = lambda: dict(connected=True, port="in4", raw_angle=0, rate=0)
        self.start()
        self.sample()
        j = self.agent.job
        self.cam["count"] = 0
        j["end"] = time.monotonic()+0.05
        self.sample()
        self.assertEqual(j["phase"], "final")
        self.assertAlmostEqual(j["end"]-time.monotonic(), 4, delta=0.1)
        self.sample()
        self.assertEqual(self.calls[-1][1]["time_sp"], 230)
        j["end"] = j["final_end"] = time.monotonic()+0.05
        self.hw.color = 5
        self.sample()
        self.assertAlmostEqual(j["end"]-time.monotonic(), 2, delta=0.1)
        self.sample()
        self.sample()
        self.assertEqual(self.calls[-1][0], "D")

    def test_final_short_lease_brakes_until_renewed(self):
        self.aligned()
        j = self.agent.job
        n = len(self.calls)
        j["lease"] = time.monotonic()+0.015
        self.sample()
        self.assertEqual(len(self.calls), n)
        self.assertEqual(self.hw.motors["B"].last_stop, "brake")
        self.agent.handle_message(dict(type="pickup_hold", token=self.token))
        self.sample()
        self.assertEqual(len(self.calls), n+2)
        j["lease"] = 0
        self.sample()
        self.assertIn("Heartbeat expired | final", self.agent.note)
        self.assertIsNone(self.agent.job)

    def test_final_one_wheel_near_cap(self):
        self.aligned()
        self.agent.job["origins"] = [0, 92]
        self.hw.motors["B"].position = 177
        self.hw.motors["C"].position = 269
        n = len(self.calls)
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertIn("Total distance limit", self.agent.note)
        self.assertEqual(len(self.calls), n)

    def place(self, x):
        self.cam["blobs"][0].update(cx=x, cy=92.5, w=36, h=37, x1=x-18, x2=x+18)

    def test_pivot_then_forward(self):
        for side in (-1, 1):
            self.setUp()
            self.place(120+side*67)
            self.start()
            for dx in (47, 29):
                self.place(120+side*dx)
                self.sample()
            for left, right in zip(self.calls[::2], self.calls[1::2]):
                self.assertEqual(left[1]["speed_sp"], -right[1]["speed_sp"])
                self.assertGreater(side*left[1]["speed_sp"], 0)
                self.assertLessEqual(left[1]["time_sp"], 220)
            self.assertEqual(len(self.calls), 6)
            self.place(120+side*10)
            self.sample()
            self.assertEqual(len(self.calls), 6)
            self.assertEqual(self.hw.motors["C"].last_stop, "brake")
            self.sample()
            self.assertTrue(self.agent.job["moved"])
            self.assertTrue(all(cmd["speed_sp"] > 0 for _, cmd in self.calls[-2:]))
            self.cam["blobs"][0]["cy"] = 138
            self.sample()
            self.cam["count"] = 0
            self.sample()
            self.assertEqual(self.agent.job["phase"], "final")

    def test_partial_turn_feedback(self):
        self.place(53)
        self.start()
        self.assertEqual(self.calls[-1][1]["time_sp"], 220)
        self.hw.motors["B"].position = -13
        self.hw.motors["C"].position = 7
        self.place(63.5)
        self.sample()
        j = self.agent.job
        j["pivot_start"] -= 1
        j["progress_at"] -= 0.9
        self.sample()
        self.assertEqual([c["speed_sp"] for _, c in self.calls[-2:]], [-36, 48])
        j["progress_at"] -= 0.4
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertIn("No visual progress", self.agent.note)
        self.assertIn("X 53 to 63.5, B/C 13/7", self.agent.note)

    def test_turn_angle_and_distance_limits(self):
        for reason in ("angle", "distance"):
            self.setUp()
            self.place(53)
            self.start()
            if reason == "angle":
                self.hw.gyro_snapshot = lambda: dict(connected=True, port="in4", raw_angle=30, rate=0)
            else:
                self.hw.motors["B"].position = -90
                self.hw.motors["C"].position = 90
            self.sample()
            self.assertIsNone(self.agent.job)
            self.assertIn("Turn " + reason + " limit", self.agent.note)
            self.assertEqual(len(self.calls), 2)

    def test_fine_turn_at_99(self):
        self.place(99)
        self.start()
        self.assertEqual([c["speed_sp"] for _, c in self.calls], [-42, 42])
        self.assertEqual(self.calls[0][1]["time_sp"], 190)
        self.place(106)
        self.sample()
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(self.hw.motors["C"].last_stop, "brake")
        self.sample()
        self.assertTrue(self.agent.job["moved"])

    def test_rate_during_turn_vs_straight(self):
        self.place(67)
        self.start()
        self.hw.gyro_snapshot = lambda: dict(connected=True, port="in4", raw_angle=-4, rate=-25)
        self.place(70.5)
        self.sample()
        self.assertEqual(self.agent.job["phase"], "align")
        self.assertLess(self.calls[-1][1]["speed_sp"], 48)
        with self.assertRaises(ValueError):
            self.agent.heading()
        self.hw.gyro_snapshot = lambda: dict(connected=True, port="in4", raw_angle=-4, rate=-34)
        self.sample()
        self.assertIsNone(self.agent.job)

    def test_multiple_before_lock_then_unique(self):
        self.place(67)
        self.cam["count"] = 2
        self.cam["blobs"].append(dict(color=32,cx=150,cy=129,w=40,h=40,x1=130,x2=170))
        self.start()
        self.assertFalse(self.calls)
        self.cam["count"] = 1
        self.sample()
        self.sample()
        self.assertEqual(self.agent.job["phase"], "align")
        self.cam["count"] = 2
        self.sample()
        self.assertEqual(self.agent.job["last_x"], 67)
        self.assertEqual(len(self.calls), 4)

    def test_brief_loss_before_bottom(self):
        self.place(120)
        self.start()
        self.cam["count"] = 0
        self.sample()
        self.assertEqual(self.agent.job["phase"], "seek")
        self.cam["count"] = 1
        self.sample()
        self.assertEqual(self.agent.job["phase"], "seek")
        self.cam["count"] = 0
        self.sample()
        self.sample()
        self.assertEqual(self.agent.job["phase"], "seek")
        self.assertEqual(self.hw.motors["B"].last_stop, "brake")
        self.agent.job["last_seen"] -= 0.7
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertFalse(any(p == "D" for p, _ in self.calls))

    def test_pivot_guards(self):
        for reason in ("red", "away", "stuck", "lost", "gyro", "stop", "limit", "lease"):
            self.setUp()
            self.place(53)
            self.start()
            j = self.agent.job
            if reason == "red":
                self.hw.color = 5
            elif reason == "away":
                self.place(41)
            elif reason == "stuck":
                j["progress_at"] -= 1
            elif reason == "lost":
                self.cam["count"] = 0
                j["last_seen"] -= 1
            elif reason == "gyro":
                self.hw.gyro_snapshot = lambda: dict(connected=False)
            elif reason == "limit":
                j["pivot_start"] -= 3
            elif reason == "lease":
                j["lease"] = 0
            if reason == "stop":
                self.agent.handle_message(dict(type="stop", port="drive"))
            else:
                self.sample()
            self.assertIsNone(self.agent.job, reason)
            self.assertEqual(len(self.calls), 2)
            self.assertEqual(self.hw.motors["B"].last_stop, "brake")

    def test_turn_counts_reverse_travel(self):
        self.place(53)
        self.start()
        self.hw.motors["B"].position = -4
        self.hw.motors["C"].position = 4
        self.sample()
        self.hw.motors["B"].position = 0
        self.hw.motors["C"].position = 0
        self.sample()
        self.assertEqual(self.agent.job["distance"], {"B": 8, "C": 8})

    def test_aligned_loss_no_brake_ignore_background_then_close(self):
        self.place(120)
        self.start()
        brakes = []
        brake = self.agent.brake_wheels
        self.agent.brake_wheels = lambda: (brakes.append(True), brake())
        self.cam["blobs"][0]["cy"] = 138
        self.sample()
        self.cam["count"] = 0
        self.sample()
        self.assertEqual(self.agent.job["phase"], "final")
        self.place(180)
        self.cam["count"] = 1
        self.sample()
        self.assertFalse(brakes)
        self.assertEqual([c["speed_sp"] for _, c in self.calls[-2:]], [52, 52])
        self.hw.color = 5
        self.sample()
        self.assertTrue(brakes)
        self.sample()
        self.assertNotEqual(self.calls[-1][0], "D")
        self.sample()
        self.assertEqual(self.calls[-1][0], "D")

    def test_off_center_loss_brakes(self):
        self.place(139)
        self.start()
        self.cam["count"] = 0
        self.sample()
        self.assertEqual(self.agent.job["phase"], "align")
        self.assertEqual(self.hw.motors["B"].last_stop, "brake")

    def test_visible_drift_realign(self):
        self.place(120)
        self.start()
        self.hw.motors["B"].position = 110
        self.hw.motors["C"].position = 95
        for x in (140, 153, 153):
            self.place(x)
            self.sample()
        self.assertEqual(self.agent.job["phase"], "align")
        self.assertFalse(self.agent.job["moved"])
        self.assertLess(self.calls[-1][1]["speed_sp"], 0)

    def test_background_with_and_without_cube(self):
        patch = dict(color=32, cx=149, cy=80, x1=114, x2=184, w=70, h=38)
        self.cam.update(count=1, blobs=[patch])
        self.assertIsNone(self.agent._sensor_snapshots()["pickup"]["target_x"])
        self.cam["blobs"].append(dict(color=32, cx=69, cy=140, w=42, h=38, x1=48, x2=90))
        self.cam["count"] = 2
        self.assertEqual(self.agent._sensor_snapshots()["pickup"]["target_x"], 69)
        self.start()
        self.assertEqual(self.agent.job["phase"], "align")

    def test_renewal_and_diagnostics(self):
        self.aligned()
        j = self.agent.job
        self.assertGreater(j["pulse_end"]-j["next_frame"], 0.1)
        j["pulse_end"] = 0
        self.sample()
        self.assertEqual(j["gaps"], 1)
        j["lease"] = time.monotonic()+0.08
        self.sample()
        self.assertLessEqual(self.calls[-1][1]["time_sp"], 80)
        j["lease"] = 0
        self.sample()
        self.assertEqual(self.agent.previous_runs[0]["gaps"], 1)
        self.assertIn("Heartbeat expired", self.agent.previous_runs[0]["reason"])

    def test_measured_edge_jitter_handoff(self):
        for x in (135.5, 104.5):
            self.setUp()
            self.place(120)
            self.start()
            self.place(x)
            self.cam["blobs"][0]["cy"] = 140
            self.hw.motors["B"].position = 153
            self.hw.motors["C"].position = 166
            self.sample()
            self.cam["count"] = 0
            self.sample()
            self.assertEqual(self.agent.job["phase"], "final")
            self.assertEqual([c["speed_sp"] for _, c in self.calls[-2:]], [52, 52])
            self.hw.color = 5
            for _ in range(3):
                self.sample()
            self.assertEqual(self.calls[-1][0], "D")

    def test_jump_recovery_without_rearming(self):
        self.place(142.5)
        self.start()
        j = self.agent.job
        self.place(131.5)
        self.sample()
        self.place(75)
        self.sample()
        self.assertEqual(j["last_x"], 131.5)
        self.place(127)
        self.sample()
        self.assertIs(self.agent.job, j)
        self.assertTrue(j["moved"])

    def test_loss_after_jump_or_drift_cannot_drive_blind(self):
        for x in (72, 142):
            self.setUp()
            self.place(120)
            self.start()
            self.place(x)
            self.sample()
            self.cam["count"] = 0
            self.sample()
            self.assertNotEqual(self.agent.job["phase"], "final")
            self.assertEqual(self.hw.motors["B"].last_stop, "brake")

    def test_balanced_turn_waits_for_camera(self):
        self.place(143)
        self.start()
        self.hw.motors["B"].position = 11
        self.hw.motors["C"].position = -12
        self.place(142.5)
        self.agent.job["progress_at"] -= 0.81
        self.sample()
        self.assertEqual(self.agent.job["phase"], "align")
        self.agent.job["progress_at"] -= 0.45
        self.sample()
        self.assertIsNone(self.agent.job)

    def test_async_track_does_not_reuse_frame(self):
        from concurrent.futures import ThreadPoolExecutor
        self.place(120)
        start = threading.Event()
        release = threading.Event()
        count = []
        def read():
            count.append(1)
            if len(count) > 1:
                start.set()
                release.wait(1)
            return self.cam
        self.hw.nxtcam_snapshot = read
        with ThreadPoolExecutor(max_workers=1) as pool:
            self.agent.camera_pool = pool
            try:
                self.start()
                self.assertTrue(start.wait(0.2))
                self.sample()
                self.assertFalse(self.calls)
                release.set()
                self.agent.job["camera_read"].result(1)
                self.sample()
                self.assertEqual(len(self.calls), 2)
            finally:
                release.set()
                self.agent.finish_pickup("test")

    def test_floor_replay_six_seconds_then_strip(self):
        # Actual end-of-run distances and subsequent bottom strip. Model the
        # transition with a fake monotonic clock and synthetic intermediate frames.
        from unittest.mock import patch
        for floor, red in ((False, False), (True, False), (True, True)):
            self.setUp()
            with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
                clock.return_value = 100.0
                self.place(120)
                self.cam["blobs"][0]["cy"] = 137
                self.start(floor)
                for step in range(1, 61):
                    clock.return_value = 100.0 + step/10
                    self.hw.motors["B"].position = int(231*step/60)
                    self.hw.motors["C"].position = int(232*step/60)
                    self.agent.handle_message(dict(type="pickup_hold", token=self.token))
                    if self.agent.job:
                        self.sample()
                if not floor:
                    self.assertIsNone(self.agent.job)
                    self.assertIn("Approach time limit", self.agent.note)
                    continue
                self.cam["blobs"][0].update(cx=134.5, cy=149, x1=108, x2=161, w=53, h=20)
                clock.return_value = 106.1
                self.sample()
                j = self.agent.job
                self.assertEqual(j["phase"], "final")
                self.assertEqual(j["caps"], {"B": 581, "C": 582})
                self.assertEqual(j["gaps"], 0)
                self.cam["count"] = 0
                for step in range(1, 71):
                    clock.return_value = 106.1 + step/10
                    for port, base in zip("BC", (231, 232)):
                        self.hw.motors[port].position = base+5*step
                    self.agent.handle_message(dict(type="pickup_hold", token=self.token))
                    if red and step == 65:
                        self.hw.color = 5
                    self.sample()
                    if red and step == 65:
                        self.assertEqual(self.agent.job["phase"], "confirm")
                        self.assertEqual(self.hw.motors["B"].last_stop, "brake")
                        self.sample()
                        self.sample()
                        self.assertEqual(self.calls[-1][0], "D")
                        break
                if not red:
                    self.assertIsNone(self.agent.job)
                    self.assertIn("Straight travel limit", self.agent.note)
                    self.assertFalse(any(p == "D" for p, _ in self.calls))

    def test_floor_approach_caps_before_handoff(self):
        for by_time in (True, False):
            self.setUp()
            self.start(True)
            if by_time:
                self.agent.job["end"] -= 10
            else:
                self.hw.motors["C"].position = 270
            self.sample()
            self.assertIsNone(self.agent.job)
            self.assertIn("Approach", self.agent.note)
            self.assertEqual(self.hw.motors["C"].last_stop, "brake")

    def display(self):
        return self.agent._sensor_snapshots()["pickup"]

    def test_pickup_state_order_and_latched_stop(self):
        self.place(120)
        self.cam["blobs"][0]["cy"] = 137
        self.start()
        states = [self.display()["state"]]
        self.cam["count"] = 0
        self.sample()
        states.append(self.display()["state"])
        for port in "BC":
            self.hw.motors[port].position = 70
        self.sample()
        self.assertEqual(self.display()["travel_deg"], [70, 70])
        self.assertEqual(self.display()["target_color"], 32)
        self.assertEqual(self.display()["error_px"], 0)
        self.hw.color = 5
        n = len(self.calls)
        self.sample()
        states.append(self.display()["state"])
        for port in "BC":
            self.assertEqual(self.hw.motors[port].last_stop, "brake")
        self.hw.motors["C"].speed = 5
        self.sample()
        self.assertEqual(self.display()["state"], "COLOR_DETECTED")
        self.hw.motors["C"].speed = 0
        self.sample()
        states.append(self.display()["state"])
        self.hw.motors["C"].position += 1
        self.sample()
        self.assertEqual(len(self.calls), n)
        self.sample()
        states.append(self.display()["state"])
        self.sample()
        self.hw.motors["D"].position = -30
        self.sample()
        states.append(self.display()["state"])
        self.assertEqual(states, ["TRACK_AND_ALIGN", "FINAL_STRAIGHT_APPROACH",
                                  "COLOR_DETECTED", "FULL_STOP", "CLOSE_GRIPPER", "COMPLETED"])
        self.assertEqual(self.display()["steps"], states)
        self.assertEqual(self.calls[n:], [("D", dict(position_sp=-30, speed_sp=110, stop_action="hold"))])
        self.assertFalse(any(port == "A" for port, _ in self.calls))

    def test_early_red_brakes_without_grip(self):
        self.start()
        self.hw.color = 5
        n = len(self.calls)
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertEqual(len(self.calls), n)
        self.assertEqual(self.hw.motors["B"].last_stop, "brake")

    def test_bad_confirmation_never_restarts(self):
        for reason in ("black", "wrong", "timeout", "lease", "lost_sensor", "stop", "drift", "jaw_stall"):
            with self.subTest(reason=reason):
                self.setUp()
                self.aligned()
                self.hw.color = 5
                n = len(self.calls)
                self.sample()
                self.sample()
                if reason == "black":
                    self.hw.color = 1
                elif reason == "wrong":
                    self.hw.color = 4
                elif reason == "timeout":
                    self.agent.job["confirm_end"] = 0
                elif reason == "lease":
                    self.agent.job["lease"] = 0
                elif reason == "lost_sensor":
                    self.hw.color_snapshot = lambda: dict(connected=False)
                elif reason == "drift":
                    self.gyro["raw_angle"] += 5
                elif reason == "jaw_stall":
                    self.hw.motors["D"].stalled = True
                if reason == "stop":
                    self.agent.handle_message(dict(type="stop", port="all"))
                else:
                    self.sample()
                self.assertEqual(self.display()["state"], "STOPPED")
                self.assertEqual(len(self.calls), n)

    def test_transient_and_invalid_color(self):
        self.aligned()
        for bad in (0, 4):
            self.hw.color = bad
            n = len(self.calls)
            self.sample()
            self.assertEqual(len(self.calls), n)
            self.hw.color = 1
            self.sample()
            self.assertEqual(self.agent.job["phase"], "final")
        self.hw.color = 0
        self.sample()
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertFalse(any(p == "D" for p, _ in self.calls))

    def test_invalid_sensor_metadata(self):
        for data in (dict(port="in1", color_id=5), dict(port="in3", color_id=None),
                     dict(port="in3", color_id=10), dict(port="in3", color_id=5, error="read")):
            self.setUp()
            self.aligned()
            self.hw.color_snapshot = lambda: dict(data, connected=True)
            self.sample()
            self.assertIsNone(self.agent.job)
            self.assertFalse(any(p == "D" for p, _ in self.calls))

    def test_small_or_far_cube_never_hands_off(self):
        for y, size in ((95, 40), (122.5, 40), (139, 22)):
            self.setUp()
            self.place(120)
            self.cam["blobs"][0].update(cy=y, w=size, h=size, x1=120-size/2, x2=120+size/2)
            self.start()
            n = len(self.calls)
            self.cam["count"] = 0
            self.sample()
            self.sample()
            self.assertEqual(len(self.calls), n)
            self.assertEqual(self.hw.motors["C"].last_stop, "brake")
            self.assertNotEqual(self.display()["state"], "FINAL_STRAIGHT_APPROACH")

    def test_config_and_jaw_stall(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.CONFIRM_SAMPLES", 4), patch("forklift.ev3_pickup_trial.FINAL_SPEED", 40):
            self.aligned()
            self.assertEqual([c["speed_sp"] for _, c in self.calls[-2:]], [40, 40])
            self.hw.color = 5
            for _ in range(3):
                self.sample()
            self.assertFalse(any(p == "D" for p, _ in self.calls))
            self.sample()
            self.hw.motors["D"].stalled = True
            self.sample()
            self.assertEqual(self.display()["state"], "STOPPED")
            self.assertEqual(self.hw.motors["D"].last_stop, "brake")
            self.assertEqual(sum(p == "D" for p, _ in self.calls), 1)

    def test_stall_while_driving(self):
        self.aligned()
        self.hw.motors["B"].stalled = True
        self.sample()
        self.assertEqual(self.display()["state"], "STOPPED")
        self.assertEqual(self.hw.motors["C"].last_stop, "brake")

    def test_color_loss_during_pending_frame_cannot_close(self):
        from concurrent.futures import Future
        self.aligned()
        self.hw.color = 5
        self.sample()
        pending = Future()
        self.agent.job["camera_read"] = pending
        # Complete the camera read after the stop, before cleanup drains it.
        stop = self.agent.brake_wheels
        def brake():
            stop()
            pending.set_result((self.cam, 0.1))
        self.agent.brake_wheels = brake
        self.hw.color = 1
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertFalse(any(p == "D" for p, _ in self.calls))

    def test_shrinking_lower_edge_single_click(self):
        b = self.cam["blobs"][0]
        b.update(cx=120.5, x1=100, x2=141, cy=139, w=41, h=40)
        self.start(floor=True)
        j = self.agent.job
        b.update(cy=149, h=20)
        self.sample()
        self.cam["count"] = 0
        self.sample()
        self.assertIs(self.agent.job, j)
        self.assertEqual(j["phase"], "final")
        self.assertEqual([c["speed_sp"] for _, c in self.calls[-2:]], [52,52])
        self.hw.color = 5
        for _ in range(3):
            self.sample()
        self.assertEqual([p for p,c in self.calls if p == "D"], ["D"])

    def test_stale_fragment_history(self):
        self.start(floor=True)
        j = self.agent.job
        t, x, y = j["close_frame"]
        j["close_frame"] = (t-0.5, x, y)
        self.cam["blobs"][0].update(cy=149, h=20)
        self.sample()
        self.cam["count"] = 0
        self.sample()
        self.assertNotEqual(j["phase"], "final")
        self.assertEqual(self.hw.motors["C"].last_stop, "brake")

    def test_fragment_without_near_history(self):
        self.cam["blobs"][0].update(cy=149, h=20)
        self.start(floor=True)
        self.cam["count"] = 0
        self.sample()
        self.assertNotEqual(self.agent.job["phase"], "final")
        self.assertEqual(self.hw.motors["B"].last_stop, "brake")

    def test_align_blink_keeps_one_run_braked(self):
        self.place(84.5)
        self.start(floor=True)
        j = self.agent.job
        self.cam["count"] = 0
        j["last_seen"] -= 0.7
        self.sample()
        self.assertIs(self.agent.job, j)
        self.assertEqual(self.hw.motors["C"].last_stop, "brake")
        self.cam["count"] = 1
        for x in (102, 116, 120):
            self.place(x)
            self.sample()
        self.assertTrue(j["moved"])
        self.assertIs(self.agent.job, j)

    def test_floor_jump_wait_braked_and_recover(self):
        self.place(96.5)
        self.start(floor=True)
        j = self.agent.job
        deadline = j["end"]
        j["last_seen"] -= 0.7
        n = len(self.calls)
        self.place(165)
        self.sample()
        self.assertEqual(len(self.calls), n)
        self.assertEqual(self.hw.motors["B"].last_stop, "brake")
        self.assertIs(self.agent.job, j)
        self.place(116)
        self.sample()
        self.sample()
        self.assertTrue(j["moved"])
        self.assertEqual(j["end"], deadline)

    def test_floor_color_after_twenty_seconds(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value = 100.0
            self.start(floor=True)
            self.cam["count"] = 0
            self.sample()
            for step in range(1, 211):
                clock.return_value = 100.0 + step/10
                for p in "BC":
                    self.hw.motors[p].position = int(step*1.5)
                self.agent.handle_message(dict(type="pickup_hold", token=self.token))
                self.sample()
                self.assertEqual(self.agent.job["phase"], "final")
            self.hw.color = 5
            self.sample()
            for p in "BC":
                self.assertEqual(self.hw.motors[p].last_stop, "brake")
            self.sample()
            self.sample()
            self.assertEqual([p for p,c in self.calls if p=="D"], ["D"])

    def test_floor_stuck_encoders_no_grip(self):
        self.start(floor=True)
        self.cam["count"] = 0
        self.sample()
        j = self.agent.job
        self.assertEqual(j["final_end"], float("inf"))
        self.assertEqual(j["final_limit"], 350)
        j["progress_time"] -= 1.1
        self.hw.color = 5
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertFalse(any(p == "D" for p, _ in self.calls))

    def test_one_click_beyond_both_legacy_limits(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value = 100.0
            self.place(96)
            self.start(True, True)
            j = self.agent.job
            self.assertEqual(j["phase"], "align")
            self.place(118)
            self.sample()
            clock.return_value+=0.2
            self.agent.handle_message(dict(type="pickup_hold",token=self.token))
            self.sample()
            self.assertFalse(j["moved"])
            clock.return_value+=0.2
            self.sample()
            self.assertTrue(j["moved"])
            for step in range(1, 241):
                clock.return_value = 100.4 + step/10
                for p in "BC":
                    self.hw.motors[p].position = step*5
                self.agent.handle_message(dict(type="pickup_hold", token=self.token))
                if step == 120:
                    self.cam["blobs"][0].update(cy=139,h=40,w=40)
                if step == 121:
                    self.cam["count"] = 0
                self.sample()
                self.assertIs(self.agent.job, j)
                self.assertEqual(j["phase"], "seek" if step <= 120 else "final")
            self.assertGreater(min(j["travel"]),350)
            self.assertIsNone(self.display()["final_limit"])
            self.hw.color = 5
            self.sample()
            for p in "BC":
                self.assertEqual(self.hw.motors[p].last_stop,"brake")
            self.sample()
            self.sample()
            self.assertEqual([p for p,c in self.calls if p in "AD"], ["D"])
            self.hw.motors["D"].position = j["origin"]-30
            self.sample()
            self.assertEqual(self.display()["state"], "COMPLETED")

    def test_continuous_wheel_stuck(self):
        self.place(120)
        self.start(True, True)
        j = self.agent.job
        j["forward_check"]["C"] = (0, time.monotonic()-1.2)
        self.hw.motors["B"].position = 8
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertIn("No forward encoder progress C",self.agent.note)

    def test_continuous_requires_floor(self):
        self.agent.handle_message(dict(type="pickup_arm", angle=30, sensor_stop=True))
        self.assertIsNone(self.agent.job)
        self.assertFalse(self.calls)

    def test_continuous_stops(self):
        for fault in ("stop", "disconnect", "lease", "wrong"):
            self.setUp()
            self.cam["blobs"][0].update(cx=120,x1=100,x2=140)
            self.start(True, True)
            self.cam["count"] = 0
            self.sample()
            self.assertEqual(self.agent.job["phase"],"final")
            if fault == "stop":
                self.agent.handle_message(dict(type="stop"))
            elif fault == "disconnect":
                self.hw.color_snapshot = lambda: dict(connected=False)
            elif fault == "lease":
                self.agent.job["lease"] = 0
            else:
                self.hw.color = 4
                self.sample()
            if self.agent.job:
                self.sample()
            self.assertIsNone(self.agent.job)
            self.assertEqual(self.hw.motors["B"].last_stop,"brake")
            self.assertFalse(any(p == "D" for p,c in self.calls))

    def test_pick_center_precision(self):
        self.place(128.5)
        self.start(True,True)
        self.assertEqual(self.agent.job["phase"],"align")
        self.assertLess(self.calls[-1][1]["speed_sp"],0)
        self.place(122)
        self.sample()
        self.sample()
        self.assertFalse(self.agent.job["moved"])
        self.agent.job["center_wait"]-=0.4
        self.sample()
        self.assertTrue(self.agent.job["locked"])

    def test_horizon_follow_only(self):
        self.place(145.5)
        b = self.cam["blobs"][0]
        b.update(cy=81)
        self.start(True,True)
        b.update(cy=78,cx=141)
        self.sample()
        self.assertEqual(self.agent.job["last_x"],141)
        from forklift.ev3_pickup_trial import orange
        self.assertIsNone(orange(self.cam))

    def test_pivot_sign_both_mountings(self):
        for sign in (-1,1):
            self.setUp()
            gyro = dict(connected=True,port="in4",rate=0,raw_angle=0)
            self.hw.gyro_snapshot = lambda: gyro
            self.place(142)
            self.start(True,True)
            gyro["raw_angle"]=4*sign
            self.hw.motors["B"].position=9
            self.hw.motors["C"].position=-9
            self.place(121)
            self.cam["blobs"][0].update(cy=139,w=40,h=40)
            self.sample()
            self.sample()
            self.agent.job["center_wait"]-=0.4
            self.sample()
            self.assertEqual(self.agent.gyro_sign, sign)
            self.cam["count"]=0
            self.sample()
            self.assertEqual(self.agent.job["phase"],"final")
            gyro["raw_angle"]=6*sign
            self.sample()
            self.assertEqual([c["speed_sp"] for p,c in self.calls[-2:]], [44,60])
            gyro["raw_angle"]=8*sign
            self.sample()
            self.assertIsNone(self.agent.job)
            self.assertIn("Heading drift",self.agent.note)

    def test_two_stable_idle_samples(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value=1
            self.assertFalse(self.display()["stable"])
            clock.return_value=1.25
            self.assertTrue(self.display()["stable"])
            self.cam["count"]=0
            self.assertFalse(self.display()["stable"])

    def test_mirrored_crossing_one_click(self):
        for side in (-1,1):
            self.setUp()
            self.place(120+side*14.5)
            self.start(True,True)
            j = self.agent.job
            self.assertLessEqual(self.calls[-1][1]["time_sp"],165)
            self.hw.motors["B"].position = side*16
            self.hw.motors["C"].position = -side*20
            self.place(120-side*19.5)
            n = len(self.calls)
            self.sample()
            self.assertEqual(len(self.calls),n)
            self.assertEqual(self.hw.motors["B"].last_stop,"brake")
            self.hw.motors["C"].speed=8
            self.sample()
            self.assertEqual(len(self.calls),n)
            self.hw.motors["C"].speed=0
            self.sample()
            self.assertEqual(j["reversals"],1)
            self.assertLess(side*self.calls[-2][1]["speed_sp"],0)
            self.assertGreater(side*self.calls[-1][1]["speed_sp"],0)
            self.place(120-side*9)
            before=len(self.calls)
            self.sample()
            self.assertEqual(len(self.calls),before)
            self.assertIn("settling",j)
            self.assertEqual(self.hw.motors["C"].last_stop,"brake")
            self.place(120+side*7)
            self.sample()
            self.sample()
            self.assertEqual(j["reversals"],2)
            self.assertGreater(side*self.calls[-2][1]["speed_sp"],0)
            self.place(120+side*2)
            self.sample()
            self.assertFalse(j["moved"])
            j["center_wait"]-=0.4
            self.sample()
            self.assertIs(self.agent.job,j)
            self.assertTrue(j["moved"])
            self.assertTrue(all(c["speed_sp"]>0 for p,c in self.calls[-2:]))
            self.cam["blobs"][0].update(cy=139,h=40,w=40)
            self.sample()
            self.cam["count"]=0
            self.sample()
            self.assertEqual(j["phase"],"final")
            self.hw.color=5
            for _ in range(3):
                self.sample()
            self.assertEqual([p for p,c in self.calls if p=="D"],["D"])

    def test_jump_without_pivot_evidence(self):
        self.place(105.5)
        self.start(True, True)
        n=len(self.calls)
        self.place(139.5)
        self.sample()
        self.sample()
        self.assertEqual(len(self.calls),n)
        self.assertEqual(self.agent.job["last_x"],105.5)

    def test_crossing_does_not_reset_turn_guards(self):
        for fault in ("angle","time","distance","stop","loss"):
            self.setUp()
            self.place(110)
            self.start(True,True)
            j=self.agent.job
            self.place(131)
            self.sample()
            n=len(self.calls)
            if fault=="time":
                j["pivot_start"]-=3
            if fault=="angle":
                j["pivot_heading"]+=30
            if fault=="distance":
                for p in "BC":
                    j["distance"][p]=90
            if fault=="loss":
                self.cam["count"]=0
                j["last_seen"]-=1.1
            if fault=="stop":
                self.agent.handle_message(dict(type="stop"))
            else:
                self.sample()
            self.assertIsNone(self.agent.job)
            self.assertEqual(len(self.calls),n)
            self.assertEqual(self.hw.motors["B"].last_stop,"brake")

    def test_slow_first_camera_allows_heartbeats(self):
        from concurrent.futures import ThreadPoolExecutor
        from unittest.mock import patch
        entered, release = threading.Event(), threading.Event()
        def read():
            entered.set()
            release.wait(2)
            return self.cam
        self.hw.nxtcam_snapshot = read
        self.cam["blobs"][0].update(cx=120,x1=100,x2=140)
        self.display()
        a=self.agent
        with ThreadPoolExecutor(max_workers=1) as pool, patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value=100
            a.camera_pool=pool
            try:
                self.start(True,True)
                self.assertTrue(entered.wait(0.3))
                self.assertFalse(self.calls)
                self.assertIsNone(self.display()["target_x"])
                for seq in range(1,4):
                    clock.return_value=100+seq*0.08
                    a.handle_message(dict(type="pickup_hold",token=self.token,seq=seq))
                    self.sample()
                self.assertFalse(self.calls)
                release.set()
                for _ in range(2):
                    a.job["camera_read"].result(1)
                    self.sample()
                self.assertEqual(len(self.calls),2)
                self.assertEqual(a.job["holds"],4)
            finally:
                release.set()
                a.finish_pickup("end")

    def test_ack_while_main_loop_blocked_longer_than_watchdog(self):
        import json,queue
        self.place(120)
        self.start(True,True)
        a=self.agent
        inbox=queue.Queue(32)
        down=threading.Event()
        read,write=socket.socketpair()
        with read,write:
            a.sock=read
            reader=threading.Thread(target=a.receive_packets,args=(inbox,down),daemon=True)
            reader.start()
            calls=len(self.calls)
            for seq in range(1,7):
                write.sendall(json.dumps(dict(type="pickup_hold",token=self.token,seq=seq,id=seq)).encode()+b"\n")
                time.sleep(.1)
                self.assertEqual(self.sent[-1]["id"],seq)
            self.assertTrue(inbox.empty())
            self.assertGreater(a.job["lease"],time.monotonic())
            self.assertEqual(len(self.calls),calls)
            write.sendall(b'{"type":"stop"}\n')
            inbox.get(timeout=1)
            self.assertTrue(a.job["cancel_pending"])
            a.wheel_pair(a.job,[60,60],200)
            self.assertIsNone(a.job)
            self.assertEqual(len(self.calls),calls)
            write.shutdown(socket.SHUT_WR)
            reader.join(1)

    def test_hold_received_during_busy_tick(self):
        import json, queue
        self.place(120)
        self.start(True,True)
        a=self.agent
        inbox=queue.Queue(32)
        down=threading.Event()
        read,write=socket.socketpair()
        with read,write:
            a.sock=read
            reader=threading.Thread(target=a.receive_packets,args=(inbox,down),daemon=True)
            reader.start()
            write.sendall(json.dumps(dict(type="pickup_hold",token=self.token)).encode()+b"\n")
            received,line=inbox.get(timeout=1)
            a.job["lease"]=received+0.1
            time.sleep(0.18)
            a.handle_message(json.loads(line.decode()),received)
            self.assertAlmostEqual(a.job["lease"],received+0.45)
            self.assertGreaterEqual(a.job["dispatch_ms"],170)
            write.shutdown(socket.SHUT_WR)
            self.assertTrue(down.wait(1))
            reader.join(1)
            a.link_down=down
            a.wheel_pair(a.job,[60,60],200)
            self.assertIsNone(a.job)
            self.assertIn("disconnected",a.note)

    def test_late_packet_never_restarts_wheels(self):
        for age,deadline in ((0.51,-0.3),(0.05,-0.1)):
            self.setUp()
            self.place(120)
            self.start(True,True)
            a=self.agent
            now=time.monotonic()
            a.job["lease"]=now+deadline
            a.handle_message(dict(type="pickup_hold",token=self.token,seq=10),now-age)
            self.assertIsNone(a.job)
            self.assertIn("Heartbeat expired",a.note)

    def test_heartbeat_duplicate_and_real_silence(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value=100
            self.place(120)
            self.start(True,True)
            a=self.agent
            def hold(seq):
                a.handle_message(dict(type="pickup_hold",token=self.token,seq=seq))
            clock.return_value=100.3
            hold(2)
            deadline=a.job["lease"]
            clock.return_value=100.6
            hold(1)
            hold(2)
            self.assertEqual(a.job["lease"],deadline)
            clock.return_value=100.751
            self.sample()
            self.assertIsNone(a.job)
            self.assertIn("Heartbeat expired",a.note)
            for p in "BC":
                self.assertEqual(self.hw.motors[p].last_stop,"brake")
            n=len(self.calls)
            hold(3)
            self.assertIsNone(a.job)
            self.assertEqual(len(self.calls),n)

    def test_visual_progress_144_to_142(self):
        for side in (-1,1):
            self.setUp()
            self.place(120+side*24.5)
            self.start(True,True)
            j=self.agent.job
            j["pivot_start"]-=1.32
            j["progress_at"]-=1.32
            self.hw.motors["B"].position=side*8
            self.hw.motors["C"].position=-side*11
            self.place(120+side*22.5)
            self.sample()
            self.assertIs(self.agent.job,j)
            self.assertEqual(j["best"],22.5)
            for offset in (13,4,2):
                self.place(120+side*offset)
                self.sample()
            j["center_wait"]-=0.4
            self.sample()
            self.assertTrue(j["moved"])
            self.assertTrue(all(c["speed_sp"]>0 for p,c in self.calls[-2:]))

    def test_visual_jitter_and_stuck_target_brake(self):
        for b,c,x in ((0,0,142.5),(8,11,142.5),(8,-11,144.5),(8,-11,146.5)):
            self.setUp()
            self.place(144.5)
            self.start(True,True)
            self.agent.job["progress_at"]-=1.32
            self.hw.motors["B"].position=b
            self.hw.motors["C"].position=c
            self.place(x)
            self.sample()
            self.assertIsNone(self.agent.job)
            self.assertIn("No visual progress",self.agent.note)
            self.assertEqual(self.hw.motors["C"].last_stop,"brake")

    def test_slow_camera_measured_pivot_replay(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value=100
            self.place(171.5)
            self.start(True,True)
            j=self.agent.job
            self.assertGreater(self.calls[-1][1]["time_sp"],250)
            # Same endpoint as the physical run, interpolated intermediate frames.
            for step in range(1,11):
                clock.return_value=100+step*0.26
                self.agent.handle_message(dict(type="pickup_hold",token=self.token))
                self.hw.motors["B"].position=round(18*step/10)
                self.hw.motors["C"].position=-round(24*step/10)
                self.place(171.5-1.9*step)
                self.sample()
                self.assertIs(self.agent.job,j)
            self.assertEqual(j["last_x"],152.5)
            self.assertEqual(j["gaps"],0)
            for x in (138,124,122,121):
                clock.return_value+=0.23
                self.agent.handle_message(dict(type="pickup_hold",token=self.token))
                self.place(x)
                self.sample()
            self.assertTrue(j["moved"])
            self.assertIs(self.agent.job,j)

    def test_fault_c_during_coarse_turn(self):
        self.place(152.5)
        self.start(True,True)
        self.hw.motors["C"].stalled=True
        self.sample()
        self.assertIn("Drive stall C",self.agent.note)
        for p in "BC":
            self.assertEqual(self.hw.motors[p].last_stop,"brake")
        self.assertIsNone(self.agent.job)

    def test_parked_camera_reacquires_without_second_start(self):
        from concurrent.futures import Future
        from unittest.mock import Mock, patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value=100
            self.place(110.5)
            self.agent.camera_pool=Mock()
            self.agent.camera_pool.submit.side_effect=lambda fn: Future()
            self.start(True,True)
            j=self.agent.job
            for t,stamp in ((.55,.1),(.74,.70),(.91,.86)):
                clock.return_value=100+t
                j["lease"]=100+t+.4
                j["camera_read"].set_result((self.cam,.09,100+stamp))
                self.sample()
                self.assertIs(self.agent.job,j)
                if t<.9:
                    self.assertFalse(self.calls)
            self.assertEqual(len(self.calls),2)
            clock.return_value=101.4
            j["lease"]=101.7
            j["camera_read"].set_result((self.cam,.06,100.98))
            self.sample()
            self.assertIn("IN2 stale",self.agent.note)
            self.assertIsNone(self.agent.job)

    def test_small_signed_step_at_110_with_delayed_image(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value=100
            self.place(110.5)
            self.start(True,True)
            self.assertTrue(150 <= self.calls[-1][1]["time_sp"] <= 165)
            self.hw.motors["B"].position=-2
            self.hw.motors["C"].position=1
            for t in (.31,.63,.97,1.27):
                clock.return_value=100+t
                self.agent.handle_message(dict(type="pickup_hold",token=self.token))
                self.sample()
                if t<1.25:
                    self.assertIsNotNone(self.agent.job)
            self.assertIn("No visual progress",self.agent.note)
            self.assertIsNone(self.agent.job)

    def test_real_frame_delay_limits_unseen_turn(self):
        from unittest.mock import patch
        with patch("forklift.ev3_pickup_trial.time.monotonic") as clock:
            clock.return_value=100
            self.place(62.5)
            self.start(True,True)
            j=self.agent.job
            for t,deg,x in ((.26,12,62.5),(.52,18,62.5),(.78,18,63),(.98,18,90)):
                clock.return_value=100+t
                self.agent.handle_message(dict(type="pickup_hold",token=self.token))
                self.hw.motors["B"].position=-deg
                self.hw.motors["C"].position=deg
                self.place(x)
                self.sample()
                if deg==12:
                    self.assertEqual(len(self.calls),2)  # no overlapping renewal
                    self.assertLessEqual(j["step_until"]-clock.return_value,0.125)
                if .52<=t<.98:
                    self.assertEqual(self.hw.motors["B"].last_stop,"brake")
            self.assertIs(self.agent.job,j)
            self.assertEqual(j["last_x"],90)
            self.assertLess(self.calls[-2][1]["speed_sp"],0)

    def test_never_saw_cube(self):
        self.cam["count"] = 0
        self.start()
        self.agent.job["last_seen"] -= 2
        self.sample()
        self.assertIsNone(self.agent.job)
        self.assertFalse(self.calls)


class JawCalibrationTest(unittest.TestCase):
    setUp = PickupTest.setUp
    sample = PickupTest.sample
    start = PickupTest.start
    display = PickupTest.display
    place = PickupTest.place

    def frame(self, at, x, y, b, c, speeds=(0,0)):
        # Holds continued arriving independently of the delayed sensor tick.
        while self.clock.return_value+0.10 < 100+at:
            self.clock.return_value+=0.10
            self.agent.handle_message(dict(type="pickup_hold",token=self.token))
        self.clock.return_value=100+at
        self.agent.handle_message(dict(type="pickup_hold",token=self.token))
        self.place(x)
        self.cam["blobs"][0].update(cy=y,h=min(40,2*(159-y)),w=39)
        for p,pos,speed in zip("BC",(b,c),speeds):
            m=self.hw.motors[p]
            m.position,m.speed=pos,speed
        self.sample()

    def replay_start(self,x,y,at):
        from unittest.mock import patch
        timer=patch("forklift.ev3_pickup_trial.time.monotonic")
        self.clock=timer.start()
        self.addCleanup(timer.stop)
        self.clock.return_value=100+at
        for motor in self.hw.motors.values():
            motor.advance=lambda:None
        self.place(x)
        self.cam["blobs"][0].update(cy=y,h=min(40,2*(159-y)),w=39)
        self.start(True,True)

    def test_real_recenter_133_delayed_wheels(self):
        # B/C relative to 6030/7351. Trace logs previous X/Y at tick entry.
        self.replay_start(117.5,127,1.149)
        j=self.agent.job
        for row in [(1.437,117.5,127,9,6),(1.697,117.5,127,24,24),
                    (1.960,120.5,129.5,39,40),(2.220,126.5,136.5,55,56),
                    (2.491,130.5,139.5,72,72),(2.753,133.5,142.5,77,78),
                    (3.044,133.5,145.5,80,73,(19,-43)),
                    (3.349,133.5,145.5,79,73,(-2,0)),
                    (3.784,133.5,146,79,73),(4.027,133.5,146,79,73)]:
            self.frame(*row)
            self.assertIs(self.agent.job,j,self.agent.note)
        self.assertEqual(sum(p=="C" and cmd["speed_sp"]<0 for p,cmd in self.calls),2)
        # Simulate a response to the second adjustment. Same click reaches IN3.
        for at,x in [(4.31,123),(4.55,120),(4.79,120)]:
            self.frame(at,x,146,84,68)
        self.assertTrue(j["locked"])
        self.cam["count"]=0
        self.frame(5.05,120,146,92,76)
        self.assertEqual(j["phase"],"final")
        self.hw.color=5
        for at in (5.21,5.32,5.44):
            self.frame(at,120,146,98,82)
        self.assertEqual([p for p,cmd in self.calls if p in "AD"],["D"])

    def test_real_in2_delay_after_short_completed_turn(self):
        from concurrent.futures import Future
        from unittest.mock import Mock
        self.replay_start(133.5,145.5,.569)
        j=self.agent.job
        self.agent.camera_pool=Mock()
        self.agent.camera_pool.submit.side_effect=lambda fn:Future()
        j.update(camera_read=Future(),read_started=100.569)
        n=len(self.calls)
        for at,stamp in [(1.062,.64),(1.31,1.26),(1.56,1.50)]:
            j["camera_read"].set_result((self.cam,.06,100+stamp))
            self.frame(at,133.5,145.5,1,-3)
            self.assertIs(self.agent.job,j,self.agent.note)
            if at<1.5:
                self.assertEqual(len(self.calls),n)
                self.assertEqual(self.hw.motors["B"].last_stop,"brake")
        self.assertEqual(len(self.calls),n+2)
        self.assertLess(self.calls[-1][1]["speed_sp"],0)

    def test_no_recovery_on_motion_disconnect_or_target_change(self):
        from concurrent.futures import Future
        from unittest.mock import Mock
        for fault in ("moving","disconnected","changed","stop","stalled","expired"):
            with self.subTest(fault=fault):
                self.setUp()
                self.replay_start(133.5,145.5,.569)
                j=self.agent.job
                self.agent.camera_pool=Mock()
                self.agent.camera_pool.submit.side_effect=lambda fn:Future()
                j.update(camera_read=Future(),read_started=100.569)
                n=len(self.calls)
                cam=dict(self.cam,connected=fault!="disconnected")
                j["camera_read"].set_result((cam,.06,100.64))
                speeds=(1,-4) if fault=="moving" else (0,0)
                self.frame(1.062,133.5,145.5,1,-3,speeds)
                if fault not in ("moving","disconnected"):
                    self.assertIs(self.agent.job,j)
                    j["camera_read"].set_result((self.cam,.06,101.23))
                    # Model the next read completing before finish drains it.
                    self.agent.camera_pool.submit.side_effect=lambda fn:j["camera_read"]
                    if fault=="stop":
                        self.agent.handle_message(dict(type="stop"))
                    elif fault=="expired":
                        j["lease"]=100.99
                        self.sample()
                    else:
                        self.hw.motors["C"].stalled=fault=="stalled"
                        self.frame(1.31,113.5 if fault=="changed" else 133.5,145.5,1,-3)
                self.assertIsNone(self.agent.job)
                self.assertEqual(len(self.calls),n)
                self.assertTrue(all(self.hw.motors[p].last_stop=="brake" for p in "BC"))
                self.doCleanups()

    def test_near_stuck_image_cannot_repeat_forever(self):
        self.replay_start(133.5,145.5,.569)
        for at,b,c in [(.87,1,-3),(1.06,1,-3),(1.30,1,-3),(1.6,6,-7),(1.96,6,-7)]:
            self.frame(at,133.5,145.5,b,c)
        self.assertIsNone(self.agent.job)
        self.assertEqual([p for p,cmd in self.calls],list("BCBC"))
        self.assertIn("No visual progress",self.agent.note)

    def test_sparse_frames_cannot_defeat_turn_watchdog(self):
        self.replay_start(133.5,145.5,.569)
        for at in (1.04,1.50,1.97,2.41,2.90,3.32):
            self.frame(at,133.5,145.5,1,-3)
        self.assertIsNone(self.agent.job)
        self.assertEqual(len(self.calls),2)
        self.assertIn("Turn time limit",self.agent.note)

    def test_fine_turn_rebound_at_6110_7421_both_directions(self):
        for side in (-1,1):
            self.setUp()
            self.replay_start(119.5+side*14,145.5,.987)
            self.assertEqual([c["speed_sp"] for _,c in self.calls],[48*side,-48*side])
            self.assertTrue(200 <= self.calls[-1][1]["time_sp"] <= 230)
            # Left 6110 -> 6111 -> 6110. Right 7421 -> 7420 -> 7419.
            self.frame(1.273,119.5+side*15,145.5,side,-side,(5*side,-3*side))
            self.frame(1.513,119.5+side*15,145.5,0,-2*side,(-2*side,3*side))
            self.assertEqual(len(self.calls),2)
            self.frame(1.765,119.5+side*13,145,0,-2*side)
            self.assertEqual(len(self.calls),4)
            self.assertLessEqual(self.calls[-1][1]["time_sp"],230)
            self.assertGreater(side*self.calls[-2][1]["speed_sp"],0)
            self.assertLess(side*self.calls[-1][1]["speed_sp"],0)
            self.doCleanups()

    def test_no_second_nudge_if_one_wheel_never_turned_or_reversed(self):
        for first,last in [(0,0),(-1,0),(2,0),(1,-1)]:
            self.setUp()
            self.replay_start(133.5,145.5,.987)
            self.frame(1.273,134.5,145.5,first,-1)
            self.frame(1.513,134.5,145.5,last,-2)
            self.frame(1.765,132.5,145,last,-2)
            self.assertEqual(len(self.calls),2)
            self.assertIsNone(self.agent.job)
            self.doCleanups()

    def test_live_telemetry_shares_only_current_control_tick(self):
        from unittest.mock import Mock
        self.place(119.5)
        self.start(True,True)
        self.hw.motor_snapshot=Mock(wraps=self.hw.motor_snapshot)
        self.hw.color_snapshot=Mock(wraps=self.hw.color_snapshot)
        self.hw.nxtcam_snapshot=Mock(wraps=self.hw.nxtcam_snapshot)
        for pos in (3,8):
            self.hw.motors["C"].position=pos
            self.agent.next_telemetry=0
            self.sample()
            self.assertEqual(self.sent[-1]["motors"]["C"]["pos"],pos)
            self.assertEqual(self.sent[-1]["sensors"]["color"]["color_id"],1)
        self.assertEqual(self.hw.motor_snapshot.call_count,8)
        self.assertEqual(self.hw.color_snapshot.call_count,2)
        self.assertEqual(self.hw.nxtcam_snapshot.call_count,2)

    def test_measured_center_to_grip(self):
        self.place(119.5)
        b=self.cam["blobs"][0]
        b.update(x1=101,x2=138,w=37,h=28,cy=115)
        self.start(True,True)
        self.assertEqual(self.display()["error_px"],0)
        self.assertEqual([cmd["speed_sp"] for p,cmd in self.calls],[60,60])
        b.update(cy=120,h=38)
        self.sample()
        b.update(cy=139,h=40)
        self.sample()
        self.cam["count"]=0
        self.sample()
        self.assertEqual(self.display()["state"],"FINAL_STRAIGHT_APPROACH")
        self.hw.color=5
        for _ in range(5):
            self.sample()
        self.assertEqual([p for p,cmd in self.calls if p in "AD"],["D"])
        self.hw.motors["D"].position=-30
        self.sample()
        self.assertEqual(self.display()["state"],"COMPLETED")

    def test_sensor_line_no_initial_pivot_compensates_drift(self):
        for x,drift in ((118.5,2),(120.5,-2)):
            self.setUp()
            gyro=dict(connected=True,port="in4",rate=0,raw_angle=11)
            self.hw.gyro_snapshot=lambda:gyro
            self.place(x)
            self.cam["blobs"][0].update(cy=139,h=40)
            self.start(True,True)
            self.assertTrue(all(cmd["speed_sp"]>0 for _,cmd in self.calls))
            self.cam["count"]=0
            self.sample()
            gyro["raw_angle"]+=drift
            self.sample()
            left,right=[cmd["speed_sp"] for _,cmd in self.calls[-2:]]
            self.assertGreater((right-left)*drift,0)
            self.assertGreater(min(left,right),0)
            self.assertLessEqual(self.agent.job["pulse_end"],self.agent.job["lease"])
            gyro["raw_angle"]+=drift
            self.sample()
            self.assertIn("Heading drift",self.agent.note)
            self.assertFalse(any(p=="D" for p,_ in self.calls))

    def test_new_center_both_directions(self):
        for side in (-1,1):
            self.setUp()
            self.place(119.5+side*10)
            self.start(True,True)
            self.assertGreater(side*self.calls[0][1]["speed_sp"],0)
            self.assertLess(side*self.calls[1][1]["speed_sp"],0)

if __name__ == "__main__":
    unittest.main()
