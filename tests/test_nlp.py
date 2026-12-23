"""Unit tests for the Phase 1 hybrid Natural Language -> EV3 parser."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from pc import nlp, speech  # noqa: E402


class LocalNlpTest(unittest.TestCase):
    def test_simple_forward_with_speed_and_duration(self) -> None:
        res = nlp.parse_local("go forward slowly for 2.5 seconds")
        self.assertTrue(res["ok"])
        self.assertEqual(len(res["steps"]), 1)
        step = res["steps"][0]
        self.assertEqual(step["action"], "forward")
        self.assertEqual(step["speed"], 16.0)
        self.assertEqual(step["duration"], 2.5)

    def test_compound_sequence_with_color_and_beep(self) -> None:
        res = nlp.parse_local("drive forward until you see red, then turn left 90 degrees and beep")
        self.assertTrue(res["ok"])
        self.assertEqual(len(res["steps"]), 3)
        self.assertEqual(res["steps"][0]["action"], "forward")
        self.assertEqual(res["steps"][0]["stop_on_color"], "red")
        self.assertEqual(res["steps"][1]["action"], "turn_left")
        self.assertEqual(res["steps"][1]["turn_degrees"], 90.0)
        self.assertEqual(res["steps"][2]["type"], "beep")

    def test_emergency_stop_fast_path(self) -> None:
        res = nlp.parse_natural_language("STOP!", mode="gemini")
        self.assertTrue(res["ok"])
        self.assertEqual(res["parser"], "local")
        self.assertEqual(res["steps"], [{"type": "stop"}])

    def test_turn_around_and_query(self) -> None:
        res = nlp.parse_local("back up a little and turn around")
        self.assertTrue(res["ok"])
        self.assertEqual(res["steps"][0]["action"], "backward")
        self.assertEqual(res["steps"][0]["duration"], 0.6)
        self.assertEqual(res["steps"][1]["turn_degrees"], 180.0)

        q = nlp.parse_local("what color do you see?")
        self.assertTrue(q["ok"])
        self.assertEqual(q["steps"][0]["type"], "get_info")

    def test_unknown_phrase_fails_local_for_llm_escalation(self) -> None:
        res = nlp.parse_local("pretend you are a shy cat backing away from a cucumber")
        self.assertFalse(res["ok"])

    def test_safety_validation_clamps_values(self) -> None:
        steps = nlp.validate_steps([
            {"type": "action", "action": "forward", "speed": 999, "duration": 100},
        ])
        self.assertEqual(steps[0]["speed"], 65.0)
        self.assertEqual(steps[0]["duration"], 15.0)

    def test_strict_english_and_hebrew_transcript_filter(self) -> None:
        self.assertEqual(speech.filter_transcript("谢谢观看", "he")[0], "")
        self.assertEqual(speech.filter_transcript("даже", "he")[0], "")
        self.assertEqual(speech.filter_transcript("Hola, ¿cómo estás?", "en")[0], "")
        self.assertEqual(speech.filter_transcript("merci", "en")[0], "")
        self.assertEqual(speech.filter_transcript("Don’t move, turn left 90°!", "en")[0], "Don’t move, turn left 90°!")
        self.assertEqual(
            speech.filter_transcript("סע קדימה, אח״כ תפנה שמאלה!", "he")[0],
            "סע קדימה, אח״כ תפנה שמאלה!",
        )


if __name__ == "__main__":
    unittest.main()
