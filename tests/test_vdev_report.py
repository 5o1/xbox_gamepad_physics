"""Pure report contract tests; no platform backend or device access."""

from dataclasses import FrozenInstanceError
import unittest

from xbox_gamepad_physics.errors import StateValidationError
from xbox_gamepad_physics.state import BUTTON_NAMES, CHANNEL_NAMES, GamepadState
from xbox_gamepad_physics.vdev.report import (
    ABS_CODES, ABS_RANGES, BUTTON_CODES, DEVICE_IDENTITY, EV_ABS, EV_KEY,
    NEUTRAL_REPORT, Xbox360Report, pack_state, quantize_stick, quantize_trigger,
    same_output,
)


class ReportTests(unittest.TestCase):
    def test_identity_and_immutable_ranges(self):
        identity = DEVICE_IDENTITY
        self.assertEqual(identity.name, "Xbox 360 Compatible Virtual Gamepad (xbox_gamepad_physics)")
        self.assertEqual((identity.bustype, identity.vendor, identity.product, identity.version),
                         (0x03, 0x045E, 0x028E, 0x0110))
        self.assertEqual(ABS_CODES, (0, 1, 2, 3, 4, 5, 0x10, 0x11))
        for code, limits in zip(ABS_CODES, ((-32768, 32767), (-32768, 32767),
                                          (0, 255), (-32768, 32767),
                                          (-32768, 32767), (0, 255), (-1, 1), (-1, 1))):
            axis = ABS_RANGES[code]
            self.assertEqual((axis.minimum, axis.maximum), limits)
            self.assertEqual((axis.fuzz, axis.flat, axis.resolution), (0, 0, 0))
        with self.assertRaises(TypeError):
            ABS_RANGES[0] = ABS_RANGES[1]
        with self.assertRaises(FrozenInstanceError):
            identity.name = "changed"

    def test_every_button_one_hot_and_exact_codes(self):
        expected = (
            ("south", 0x130), ("east", 0x131), ("west", 0x133), ("north", 0x134),
            ("left_shoulder", 0x136), ("right_shoulder", 0x137), ("back", 0x13A),
            ("start", 0x13B), ("guide", 0x13C), ("left_stick", 0x13D),
            ("right_stick", 0x13E),
        )
        self.assertEqual(BUTTON_CODES, expected)
        for index, (name, code) in enumerate(expected):
            with self.subTest(name=name):
                report = pack_state(GamepadState.xbox_one_s({name: 1.0}))
                self.assertEqual(report.keys, tuple(int(i == index) for i in range(11)))
                self.assertEqual(report.abs, (0,) * 8)
                self.assertEqual([event for event in report.events() if event[2]],
                                 [(EV_KEY, code, 1)])

    def test_stick_quantization_and_determinism(self):
        cases = ((-1, -32768), (-0.5, -16384), (-1e-9, 0), (0, 0),
                 (1e-9, 0), (0.5, 16384), (1, 32767))
        for x, expected in cases:
            with self.subTest(x=x):
                self.assertEqual([quantize_stick(x) for _ in range(100)], [expected] * 100)

    def test_exact_half_ties_both_stick_slopes(self):
        # Prove the scaled binary float is precisely the intended half-integer.
        for slope, k_values in ((32767, (0, 1, 2, 16383)), (32768, (-1, -2, -3, -4))):
            for k in k_values:
                with self.subTest(slope=slope, k=k):
                    target = k + 0.5
                    x = target / slope
                    scaled = slope * x
                    self.assertEqual(scaled.as_integer_ratio(), (2 * k + 1, 2))
                    expected = k if k % 2 == 0 else k + 1
                    self.assertEqual(quantize_stick(x), expected)

    def test_trigger_quantization_and_exact_ties(self):
        for t, expected in ((0, 0), (0.5, 128), (1, 255)):
            self.assertEqual([quantize_trigger(t) for _ in range(100)], [expected] * 100)
        for k in (0, 1, 2, 127):
            t = (k + 0.5) / 255
            self.assertEqual((255 * t).as_integer_ratio(), (2 * k + 1, 2))
            self.assertEqual(quantize_trigger(t), k if k % 2 == 0 else k + 1)

    def test_axes_are_isolated_and_y_passes_through(self):
        for name, code in (("left_x", 0), ("left_y", 1), ("right_x", 3),
                           ("right_y", 4), ("left_trigger", 2), ("right_trigger", 5)):
            for value in ((-0.5, 0.5) if "trigger" not in name else (0.5, 1.0)):
                with self.subTest(name=name, value=value):
                    report = pack_state(GamepadState.xbox_one_s({name: value}))
                    expected = (quantize_trigger(value) if "trigger" in name
                                else quantize_stick(value))
                    self.assertEqual([event for event in report.events() if event[2]],
                                     [(EV_ABS, code, expected)])
                    self.assertEqual(report.keys, (0,) * 11)

    def test_all_directions_diagonals_and_conflicts(self):
        # Exhaust all 16 contact combinations, including four-way conflict.
        for up in (0, 1):
            for down in (0, 1):
                for left in (0, 1):
                    for right in (0, 1):
                        values = dict(zip(("dpad_up", "dpad_down", "dpad_left", "dpad_right"),
                                          (up, down, left, right)))
                        with self.subTest(**values):
                            report = pack_state(GamepadState.xbox_one_s(values))
                            self.assertEqual(report.abs, (0,) * 6 + (right - left, down - up))
                            self.assertEqual(report.keys, (0,) * 11)
                            self.assertEqual(report.dpad_conflicts, tuple(
                                axis for axis, conflict in (("x", left and right), ("y", up and down))
                                if conflict))

    def test_fractional_buttons_are_rejected_without_binarization(self):
        # Contract v2 rejects them at construction; pack_state keeps its own
        # check for states built around that validation.
        for name in BUTTON_NAMES[:15]:
            for value in (0.5, 0.999, 1e-12):
                with self.subTest(name=name, value=value):
                    with self.assertRaisesRegex(StateValidationError, "must be 0 or 1"):
                        GamepadState.xbox_one_s({name: value})
                    state = GamepadState.xbox_one_s({name: 1})
                    object.__setattr__(state, "values", tuple(
                        value if channel == name else v
                        for channel, v in zip(CHANNEL_NAMES, state.values)))
                    with self.assertRaises(StateValidationError) as caught:
                        pack_state(state)
                    message = str(caught.exception)
                    for part in (name, repr(value), "v2", "(0/1)", "never binarizes"):
                        self.assertIn(part, message)

    def test_non_xbox_channels_refused_unless_zero(self):
        for name in BUTTON_NAMES[15:]:
            for value in (1.0,):
                state = GamepadState.from_mapping({name: value}, device_id=0,
                                                 available_channels=CHANNEL_NAMES)
                with self.subTest(name=name, value=value):
                    with self.assertRaisesRegex(StateValidationError, name):
                        pack_state(state)
        state = GamepadState.neutral(available_channels=CHANNEL_NAMES)
        self.assertEqual(pack_state(state), NEUTRAL_REPORT)

    def test_unavailable_neutral_and_task_mask_ignored(self):
        self.assertEqual(pack_state(GamepadState.neutral()), NEUTRAL_REPORT)
        state = GamepadState.xbox_one_s({"south": 1, "left_y": 0.5},
                                       available_channels=("south", "left_y"), task_channels=())
        self.assertEqual(pack_state(state), pack_state(GamepadState.xbox_one_s(
            {"south": 1, "left_y": 0.5})))
        self.assertEqual(state.layout_id, "sdl3-gamepad-core-v2")

    def test_event_order_digital_and_metadata_comparison(self):
        report = pack_state(GamepadState.xbox_one_s({"west": 1, "dpad_up": 1, "left_x": 1}))
        events = report.events()
        self.assertEqual(len(events), 19)
        self.assertEqual(tuple((kind, code) for kind, code, _ in events),
                         tuple((EV_KEY, code) for _, code in BUTTON_CODES)
                         + tuple((EV_ABS, code) for code in ABS_CODES))
        self.assertEqual(report.digital(), report.keys + (0, -1))
        conflicting = Xbox360Report(report.keys, report.abs, ("x",))
        self.assertNotEqual(report, conflicting)
        self.assertTrue(same_output(report, conflicting))
        self.assertFalse(same_output(report, NEUTRAL_REPORT))


if __name__ == "__main__":
    unittest.main()
