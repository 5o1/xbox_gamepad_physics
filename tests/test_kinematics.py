import math
import sys
import unittest
from pathlib import Path

from tests.infrastructure.checkout import ROOT, require_checkout

require_checkout("scripts/build_kinematics.py", "assets/xbox_one_s/resource_versions.json")
sys.path.insert(0, str(ROOT / "scripts"))
import build_kinematics as builder
from xbox_gamepad_physics.asset_versions import resolve_asset


class KinematicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.evidence, cls.profile = builder.build()

    def test_profile_is_explicitly_not_physics(self):
        self.assertEqual(self.profile["status"], "kinematic_preview_not_physical_asset")
        self.assertFalse(self.profile["hardware_calibrated"])
        self.assertTrue(
            self.profile["acceptance"]["target_appearance_identity_accepted"]
        )
        self.assertFalse(self.profile["acceptance"]["physical_acceptance"])
        self.assertFalse(self.profile["acceptance"]["metric_geometry_verified"])

    def test_uniform_width_scale_keeps_other_dimension_residuals(self):
        fit = self.evidence["scale_fit"]
        self.assertAlmostEqual(fit["estimated_extents_m"][0], 0.153, places=12)
        self.assertNotEqual(fit["residuals_m"][1], 0)
        self.assertNotEqual(fit["residuals_m"][2], 0)
        self.assertEqual(fit["selection"], "width_exact_uniform_scale")

    def test_all_standard_channels_are_driven_once(self):
        driven = []
        for joint in self.profile["joints"]:
            driver = joint["driver"]
            if driver["kind"] == "linear_channel":
                driven.append(driver["channel"])
            elif driver["kind"] == "difference_channels":
                driven.extend([driver["negative_channel"], driver["positive_channel"]])
        self.assertEqual(sorted(driven), list(range(21)))
        pair = next(joint for joint in self.profile["joints"] if joint["id"] == "pair_press")
        self.assertEqual(pair["driver"]["kind"], "physical_event")

    def test_prismatic_press_axes_from_geometry(self):
        """Press signs come from geometry: only Pair flips its animation sign; every other axis is unchanged."""
        import json
        motion = json.loads((ROOT / "references/xbox_one_s_artist_animation_summary.json").read_text())
        bones = {item["bone"]: item for item in motion["actions"][0]["bones"]}
        parameters = self.evidence["parameters"]
        prismatic = {joint["id"]: joint for joint in self.profile["joints"] if joint["type"] == "prismatic"}
        self.assertEqual(len(prismatic), 12)
        for joint_id, joint in prismatic.items():
            if joint_id.endswith("_stick_click"):
                self.assertEqual(joint["axis_source"], [0.0, 0.0, -1.0])
                tests = parameters["stick_click_axis"]["derivation"]["inputs"]["press_test"]
                self.assertTrue(all(record["sign"] == 1 for record in tests.values()))
                continue
            control = joint_id[:-len("_press")]
            animation = builder.unit(bones[builder.CONTROL_TO_BONE[control]]["peak_translation"]["vector_native"])
            expected = [-x for x in animation] if joint_id == "pair_press" else animation
            self.assertEqual(joint["axis_source"], expected, joint_id)  # exact: unchanged except Pair
            record = parameters[joint["axis_parameter_ref"]]["derivation"]["inputs"]
            self.assertEqual(record["press_test"]["sign"], -1 if joint_id == "pair_press" else 1)
            self.assertEqual(record["animation_sign_agrees"], joint_id != "pair_press")
        pair_evidence = parameters["pair_motion_axis"]["evidence"]
        self.assertIn("ifixit_1708_buttons", pair_evidence)
        self.assertIn("fcc_1708_int_photos_config_f", pair_evidence)

    def test_every_joint_parameter_is_bound_and_unknown_dynamics_are_null(self):
        parameters = self.evidence["parameters"]
        for joint in self.profile["joints"]:
            for reference in ("parameter_ref", "axis_parameter_ref", "pivot_parameter_ref"):
                self.assertIn(joint[reference], parameters)
                record = parameters[joint[reference]]
                self.assertTrue(record["evidence"])
                self.assertEqual(record["harness"]["path"], "scripts/build_kinematics.py")
        self.assertTrue(all(value["value"] is None for value in self.evidence["unknown_physical_parameters"].values()))

    def test_artist_pivots_are_nonzero_and_reconstruct_sampled_transforms(self):
        rotating = [joint for joint in self.profile["joints"] if joint["type"] == "revolute"]
        self.assertTrue(all(math.sqrt(sum(value * value for value in joint["pivot_source_m"])) > 0.005 for joint in rotating))
        validation = self.evidence["artist_pivot_validation"]
        self.assertTrue(validation["passed"])
        self.assertTrue(all(value <= validation["numerical_gate_native"] for value in validation["maximum_residuals_native"].values()))

    def test_visual_nodes_are_complete_and_unique(self):
        nodes = self.profile["nodes"]
        self.assertEqual(len(nodes), 16)
        self.assertEqual(len({node["source_node"] for node in nodes}), 16)
        self.assertEqual({node["control"] for node in nodes}, set(builder.PART_TO_CONTROL.values()))

    def test_stick_limit_is_reference_not_target_claim(self):
        record = self.evidence["parameters"]["stick_tilt_limit"]
        self.assertAlmostEqual(record["value"], math.radians(23))
        self.assertEqual(record["status"], "reference")
        self.assertIn("unconfirmed", record["applicability"])

    def test_stick_joint_space_circle_is_quantified_as_a_conservative_approximation(self):
        approximation = self.evidence["constraint_approximations"]["stick_joint_space_envelope"]
        limit = math.radians(23)
        diagonal = math.acos(math.cos(limit / math.sqrt(2)) ** 2)
        self.assertEqual(
            approximation["status"],
            "conservative_joint_space_approximation_not_physical_gate",
        )
        self.assertAlmostEqual(approximation["inclination_range_on_joint_space_boundary_rad"][0], diagonal)
        self.assertAlmostEqual(approximation["inclination_range_on_joint_space_boundary_rad"][1], limit)
        self.assertAlmostEqual(approximation["maximum_inclination_shortfall_rad"], limit - diagonal)
        self.assertGreater(approximation["maximum_inclination_shortfall_rad"], 0)
        sampled = []
        for index in range(7200):
            azimuth = 2 * math.pi * index / 7200
            horizontal = limit * math.cos(azimuth)
            vertical = limit * math.sin(azimuth)
            sampled.append(math.acos(math.cos(horizontal) * math.cos(vertical)))
        self.assertGreaterEqual(min(sampled), diagonal - 1e-12)
        self.assertLessEqual(max(sampled), limit + 1e-12)
        self.assertAlmostEqual(min(sampled), diagonal, places=12)
        self.assertAlmostEqual(max(sampled), limit, places=12)
        for constraint in self.profile["constraints"][:2]:
            self.assertEqual(constraint["coordinate_space"], "joint_coordinates")
            self.assertEqual(constraint["approximation_ref"], "stick_joint_space_envelope")

    def test_local_reference_bindings_exist(self):
        bindings = self.evidence["source_bindings"]
        for field in (
            "static_inventory",
            "artist_motion_summary",
            "dimension_evidence",
            "stick_reference",
            "evidence_catalog",
        ):
            path = (resolve_asset(builder.ROOT / "assets/xbox_one_s", "static_visual") /
                    "inventory.json") if field == "static_inventory" else builder.ROOT / bindings[field]
            self.assertTrue(path.is_file(), field)

    def test_every_parameter_evidence_id_resolves_in_catalog(self):
        available = set(self.evidence["evidence_index"]["available_ids"])
        for name, record in self.evidence["parameters"].items():
            self.assertTrue(record["evidence"], name)
            self.assertLessEqual(set(record["evidence"]), available, name)

    def test_generated_outputs_live_under_build(self):
        self.assertTrue(builder.EVIDENCE_OUTPUT.is_relative_to(builder.ROOT / "build"))
        self.assertTrue(builder.PROFILE_OUTPUT.is_relative_to(builder.ROOT / "build"))


if __name__ == "__main__":
    unittest.main()
