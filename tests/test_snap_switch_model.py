"""Snap-switch parameter record (owner 2026-11-29): evidence format and model shape."""
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from xbox_gamepad_physics.backends.common.model import Parameter

REFERENCES = json.loads((ROOT / "references/full_controls.json").read_text())
MODEL = REFERENCES["snap_switch_model"]
SHAPE = ("u_p_peak", "u_v_valley", "u_r_release", "u_a_unload_rejoin", "f_valley", "f_release", "f_preload")


class SnapSwitchModelRecordTest(unittest.TestCase):
    def test_every_parameter_has_evidence_and_a_modeling_label(self):
        for family, record in MODEL["families"].items():
            for key in SHAPE:
                parameter = Parameter.from_dict(record[key])
                self.assertIsNotNone(parameter.value, (family, key))
                self.assertTrue(parameter.evidence[0].derivation.startswith("Modeling choice (owner 2026-11-29)"),
                                (family, key))
        for joint, record in MODEL["peak_force"].items():
            parameter = Parameter.from_dict(record)
            self.assertGreater(parameter.value, 0, joint)
            self.assertIn(parameter.unit, ("N", "N*m"), joint)

    def test_peak_forces_cover_every_family_joint_and_x360ce_is_a_proxy(self):
        joints = [j for record in MODEL["families"].values() for j in record["joints"]]
        self.assertEqual(len(joints), len(set(joints)))
        self.assertEqual(set(joints), set(MODEL["peak_force"]))
        self.assertNotIn("left_stick_click", joints)
        for joint, record in MODEL["peak_force"].items():
            evidence = record["evidence"][0]
            if evidence["source"].startswith("https://www.x360ce.com/"):
                self.assertEqual(evidence["category"], "proxy", joint)
                self.assertIn("1914", evidence["applicability"], joint)
                self.assertIn("pre-actuation", evidence["applicability"], joint)

    def test_shape_keeps_r_on_out_of_every_stable_rest(self):
        for family, record in MODEL["families"].items():
            v = {key: record[key]["value"] for key in SHAPE}
            r_on = (v["u_p_peak"] + v["u_v_valley"]) / 2
            self.assertTrue(0 < v["u_a_unload_rejoin"] < v["u_p_peak"] < r_on < v["u_r_release"]
                            < v["u_v_valley"] < 1, family)
            self.assertTrue(0 < v["f_preload"] < 1 and 0 < v["f_release"] < v["f_valley"] < 1, family)
            released_at_rejoin = v["f_preload"] + (1 - v["f_preload"]) * v["u_a_unload_rejoin"] / v["u_p_peak"]
            self.assertGreater(released_at_rejoin, v["f_release"], family)
            slope = (v["f_valley"] - v["f_release"]) / (v["u_v_valley"] - v["u_r_release"])
            self.assertGreater(v["f_valley"] + slope * (1 - v["u_v_valley"]), 1, family)


if __name__ == "__main__":
    unittest.main()
