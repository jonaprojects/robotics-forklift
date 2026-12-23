"""Automated loopback tests for EV3Agent <-> EV3Bridge JSON-lines TCP protocol."""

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

from pc.bridge import EV3Bridge  # noqa: E402


def load_ev3_agent_module():
    """Import ev3/ev3_agent.py on the PC by stubbing ev3dev2 modules."""
    ev3dev2 = types.ModuleType("ev3dev2")
    motor = types.ModuleType("ev3dev2.motor")
    motor.MoveTank = object
    motor.OUTPUT_B = "outB"
    motor.OUTPUT_C = "outC"
    sensor = types.ModuleType("ev3dev2.sensor")
    sensor.INPUT_3 = "in3"
    lego = types.ModuleType("ev3dev2.sensor.lego")

    class _DummyColorSensor:
        MODE_COL_COLOR = "COL-COLOR"

    lego.ColorSensor = _DummyColorSensor
    sound = types.ModuleType("ev3dev2.sound")
    sound.Sound = object

    sys.modules["ev3dev2"] = ev3dev2
    sys.modules["ev3dev2.motor"] = motor
    sys.modules["ev3dev2.sensor"] = sensor
    sys.modules["ev3dev2.sensor.lego"] = lego
    sys.modules["ev3dev2.sound"] = sound

    spec = importlib.util.spec_from_file_location("ev3_agent", ROOT / "ev3" / "ev3_agent.py")
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


class FakeHardware:
    """Simulated EV3 motors + port 3 color sensor for fast loopback testing."""

    def __init__(self) -> None:
        self.count_per_rot = 360.0
        self.color_sensor = True
        self.left_speed = 0.0
        self.right_speed = 0.0
        self.left_pos = 0
        self.right_pos = 0
        self.color_id = 6
        self.color_name = "white"
        self.reflected = 65
        self.beeps: list[tuple[int, int]] = []
        self._last_t = time.monotonic()

    def _advance(self) -> None:
        now = time.monotonic()
        dt = now - self._last_t
        self._last_t = now
        self.left_pos += int(self.left_speed * 5.0 * dt)
        self.right_pos += int(self.right_speed * 5.0 * dt)

    def stop(self) -> None:
        self._advance()
        self.left_speed = 0.0
        self.right_speed = 0.0

    def set_speeds(self, left: float, right: float) -> None:
        self._advance()
        self.left_speed = float(left)
        self.right_speed = float(right)

    def encoders(self) -> dict[str, int]:
        self._advance()
        return {"left": self.left_pos, "right": self.right_pos}

    def reset_encoders(self) -> None:
        self._advance()
        self.left_pos = 0
        self.right_pos = 0

    def read_color(self, detailed: bool = False) -> dict:
        out = {"connected": True, "id": self.color_id, "name": self.color_name}
        if detailed:
            out["reflected"] = self.reflected
        return out

    def get_info(self, detailed: bool = False) -> dict:
        self._advance()
        return {
            "motors": {
                "left": {"port": "outB", "pos": self.left_pos, "speed": int(self.left_speed)},
                "right": {"port": "outC", "pos": self.right_pos, "speed": int(self.right_speed)},
            },
            "color_sensor": self.read_color(detailed=detailed),
            "count_per_rot": int(self.count_per_rot),
        }

    def beep(self, freq: int = 600, duration_ms: int = 120) -> None:
        self.beeps.append((int(freq), int(duration_ms)))


class ProtocolBridgeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.agent_mod = load_ev3_agent_module()

    def setUp(self) -> None:
        self.bridge = EV3Bridge(host="127.0.0.1", port=0)
        self.bridge.start()
        self.hw = FakeHardware()

        self.client_sock = socket.create_connection(("127.0.0.1", self.bridge.port), timeout=3)
        self.agent = self.agent_mod.EV3Agent(self.client_sock, self.hw)
        self.agent_thread = threading.Thread(target=self.agent.run, daemon=True)
        self.agent_thread.start()

        # Wait for hello handshake
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            snap = self.bridge.status_snapshot()
            if snap["connected"] and snap["hello"] is not None:
                break
            time.sleep(0.02)
        self.assertTrue(self.bridge.connected)

    def tearDown(self) -> None:
        try:
            if self.bridge.connected:
                self.bridge.quit_ev3()
        except Exception:
            pass
        self.agent_thread.join(timeout=2.0)
        self.client_sock.close()
        self.bridge.close()

    def test_ev3_agent_python35_compatible(self) -> None:
        """Ensure ev3_agent.py contains no f-strings (Python 3.6+) or walrus ops."""
        source = (ROOT / "ev3" / "ev3_agent.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        for node in ast.walk(tree):
            self.assertNotIsInstance(node, ast.JoinedStr, "f-strings are not supported on EV3 Python 3.5")
            if hasattr(ast, "NamedExpr"):
                self.assertNotIsInstance(node, ast.NamedExpr, "walrus operator not supported on Python 3.5")

    def test_ping_info_beep_reset(self) -> None:
        pong = self.bridge.ping()
        self.assertEqual(pong["type"], "pong")
        self.assertGreaterEqual(pong["rtt_ms"], 0.0)

        info = self.bridge.get_info(detailed=True)
        self.assertTrue(info["ok"])
        self.assertEqual(info["motors"]["left"]["port"], "outB")
        self.assertEqual(info["color_sensor"]["name"], "white")
        self.assertEqual(info["color_sensor"]["reflected"], 65)

        self.bridge.beep(880, 100)
        self.assertEqual(self.hw.beeps, [(880, 100)])

        self.hw.left_pos = 120
        self.hw.right_pos = -45
        ack = self.bridge.reset_encoders()
        self.assertTrue(ack["ok"])
        self.assertEqual(ack["encoders"], {"left": 0, "right": 0})

    def test_drive_and_watchdog_stop(self) -> None:
        ack = self.bridge.drive(30, 30, timeout=0.15, wait_ack=True)
        self.assertIsNotNone(ack)
        self.assertEqual(ack["state"], "driving")
        self.assertEqual(self.hw.left_speed, 30.0)
        time.sleep(0.25)
        self.assertEqual(self.hw.left_speed, 0.0)
        self.assertEqual(self.hw.right_speed, 0.0)

    def test_action_duration_and_sequence(self) -> None:
        results = self.bridge.run_sequence([
            {"action": "forward", "speed": 30, "duration": 0.12},
            {"action": "turn_right", "speed": 25, "duration": 0.12},
        ])
        self.assertEqual(len(results), 2)
        self.assertEqual(results[0]["reason"], "completed")
        self.assertEqual(results[1]["reason"], "completed")
        self.assertEqual(self.hw.left_speed, 0.0)

    def test_action_stop_on_color(self) -> None:
        def trigger_red() -> None:
            time.sleep(0.1)
            self.hw.color_id = 5
            self.hw.color_name = "red"

        threading.Thread(target=trigger_red, daemon=True).start()
        res = self.bridge.run_action("forward", speed=25, stop_on_color="red", wait_done=True)
        self.assertEqual(res["type"], "done")
        self.assertEqual(res["reason"], "color_match")
        self.assertEqual(res["color"], "red")
        self.assertEqual(self.hw.left_speed, 0.0)

    def test_action_interrupted_by_stop(self) -> None:
        ack = self.bridge.run_action("forward", speed=30, duration=3.0, wait_done=False)
        self.assertEqual(ack["state"], "executing")
        time.sleep(0.06)
        stop_ack = self.bridge.stop()
        self.assertEqual(stop_ack["state"], "idle")
        self.assertEqual(self.hw.left_speed, 0.0)


if __name__ == "__main__":
    unittest.main()
