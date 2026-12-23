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
            "port": "out" + port,
            "role": self.roles[port],
            "connected": True,
            "pos": int(m.position),
            "speed": int(m.speed),
            "stalled": m.stalled,
            "count_per_rot": 360,
        }

    def all_snapshots(self) -> dict:
        return {p: self.motor_snapshot(p) for p in ("A", "B", "C", "D")}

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
        for path in ("/", "/sequences"):
            r = app.test_client().get(path)
            self.assertEqual(r.status_code, 200)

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


if __name__ == "__main__":
    unittest.main()
