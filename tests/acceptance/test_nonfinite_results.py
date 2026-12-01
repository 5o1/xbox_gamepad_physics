"""Regression coverage for non-finite frozen acceptance evidence."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from tests.acceptance import load_suite, score_case
from tests.acceptance.isaac import stick_click


class NonfiniteResultsTest(unittest.TestCase):
    def test_late_nan_fails_after_finite_hold_and_return(self):
        suite = load_suite()
        case = suite.case("A")
        rows = [
            {"step": step, "signals": {"south": 1.0},
             "probe": {"phase": "hold", "events": {}}, "gamepad_internal_pairs": 0}
            for step in range(round(0.5 / suite.fixture["dt_s"]))
        ]
        rows.append({"step": len(rows), "signals": {"south": 0.0},
                     "probe": {"phase": "observe", "events": {}}, "gamepad_internal_pairs": 0})
        self.assertTrue(score_case(suite, case, rows)["physics_passed"])

        step = len(rows)
        rows.append({**rows[-1], "step": step, "probe": {"phase": "done", "events": {},
                                                       "pose": [0.0, float("nan")]}})
        result = score_case(suite, case, rows)
        self.assertFalse(result["physics_passed"])
        self.assertEqual(result["status"], "numerical_divergence")
        self.assertEqual(result["first_nonfinite"], {"step": step, "field": "probe.pose[1]"})

    def test_nan_score_writes_final_strict_json(self):
        def reject_constant(value):
            self.fail(f"Invalid JSON constant: {value}")

        with TemporaryDirectory() as folder:
            path = Path(folder) / "result.json"
            stick_click.save(path, {"status": "starting", "passed": None})
            stick_click.save(path, {"status": "failed_physics", "passed": False,
                                   "score": {"target_min": float("nan"), "target_max": 1.0}})
            saved = json.loads(path.read_text(), parse_constant=reject_constant)
        self.assertEqual(saved["status"], "failed_physics")
        self.assertFalse(saved["passed"])
        self.assertEqual(saved["score"], {"target_min": None, "target_max": 1.0})
        self.assertEqual(saved["nonfinite_fields"], ["score.target_min"])
