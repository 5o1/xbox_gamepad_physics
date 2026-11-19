"""Clock-injected scheduling tests, including a lossy negative control."""

import math
import random
import sys
import unittest
from unittest.mock import patch

from xbox_gamepad_physics.errors import StateValidationError
from xbox_gamepad_physics.state import GamepadState
from xbox_gamepad_physics.vdev import (
    EdgeQueueOverflow, NEUTRAL_REPORT, ReportScheduler, VirtualGamepadOutput,
    Xbox360Report, pack_state,
)

INTERVAL = 4_000_000


def report(**values):
    return pack_state(GamepadState.xbox_one_s(values))


def digital_transitions(reports):
    """Independent oracle: record each control's ordered changes from neutral.

    Different controls may share a coalesced frame. Each control's transitions,
    including both directions of a three-valued hat, must remain intact.
    """
    histories = [[] for _ in NEUTRAL_REPORT.digital()]
    previous = NEUTRAL_REPORT.digital()
    for frame in reports:
        current = frame.digital()
        for index, (old, new) in enumerate(zip(previous, current, strict=True)):
            if old != new:
                histories[index].append(new)
        previous = current
    return histories


class LatestWinsScheduler:
    """Deliberately incorrect negative control: replace every pending frame."""

    def __init__(self):
        self.latest = None

    def push(self, frame):
        self.latest = frame

    def pop_due(self, now_ns):
        result, self.latest = self.latest, None
        return result


class FakeClock:
    def __init__(self):
        self.now = 0
        self.sleeps = []

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.now += round(seconds * 1e9)


class FakeSink:
    def __init__(self, clock):
        self.clock = clock
        self.actions = []

    def emit(self, frame):
        self.actions.append(("emit", self.clock(), frame))

    def close(self):
        self.actions.append(("close", self.clock(), None))

    @property
    def frames(self):
        return [frame for action, _, frame in self.actions if action == "emit"]

    @property
    def times(self):
        return [now for action, now, _ in self.actions if action == "emit"]


class SchedulerTests(unittest.TestCase):
    def test_cap_due_time_and_neutral_start(self):
        scheduler = ReportScheduler()
        self.assertIsNone(scheduler.next_due_ns())
        scheduler.push(NEUTRAL_REPORT)
        self.assertEqual(scheduler.pending, 0)
        scheduler.push(report(south=1))
        self.assertEqual(scheduler.next_due_ns(), 0)
        self.assertEqual(scheduler.pop_due(10), report(south=1))
        scheduler.push(NEUTRAL_REPORT)
        self.assertEqual(scheduler.next_due_ns(), INTERVAL + 10)
        self.assertIsNone(scheduler.pop_due(INTERVAL + 9))
        self.assertEqual(scheduler.pop_due(INTERVAL + 10), NEUTRAL_REPORT)
        self.assertIsNone(scheduler.next_due_ns())

    def test_press_release_and_press_release_press_inside_interval(self):
        for sequence in ((report(south=1), NEUTRAL_REPORT),
                         (report(south=1), NEUTRAL_REPORT, report(south=1))):
            scheduler = ReportScheduler()
            # Establish an emit so all tested transitions arrive inside its interval.
            baseline = report(left_x=0.5)
            scheduler.push(baseline)
            self.assertEqual(scheduler.pop_due(0), baseline)
            for frame in sequence:
                scheduler.push(frame)
                self.assertIsNone(scheduler.pop_due(1))
            self.assertEqual(scheduler.pending, len(sequence))
            emitted = [scheduler.pop_due(INTERVAL * (i + 1)) for i in range(len(sequence))]
            self.assertEqual(emitted, list(sequence))
            self.assertEqual(digital_transitions(emitted), digital_transitions(sequence))

    def test_three_valued_hat_edges_survive(self):
        sequence = [report(dpad_left=1), NEUTRAL_REPORT, report(dpad_right=1),
                    report(dpad_left=1), report(dpad_right=1), NEUTRAL_REPORT]
        scheduler = ReportScheduler()
        for frame in sequence:
            scheduler.push(frame)
        emitted = [scheduler.pop_due(i * INTERVAL) for i in range(len(sequence))]
        self.assertEqual(emitted, sequence)
        self.assertEqual(digital_transitions(emitted), digital_transitions(sequence))

    def test_analog_coalesces_to_latest_and_net_zero_disappears(self):
        scheduler = ReportScheduler()
        for value in (0.1, 0.2, 0.3, 0.4):
            scheduler.push(report(left_x=value))
        self.assertEqual(scheduler.pending, 1)
        self.assertEqual(scheduler.coalesced, 3)
        self.assertEqual(scheduler.pop_due(0), report(left_x=0.4))
        scheduler.push(report(left_x=0.7))
        scheduler.push(report(left_x=0.4))
        self.assertEqual(scheduler.pending, 0)
        self.assertEqual(scheduler.coalesced, 4)

    def test_conflict_metadata_is_excluded_from_output_equality(self):
        scheduler = ReportScheduler()
        conflicting = report(dpad_left=1, dpad_right=1)
        scheduler.push(conflicting)
        self.assertEqual(scheduler.pending, 0)
        scheduler.push(report(left_x=1))
        scheduler.push(Xbox360Report(NEUTRAL_REPORT.keys, NEUTRAL_REPORT.abs, ("x",)))
        self.assertEqual(scheduler.pending, 0)

    def test_overflow_is_atomic_and_does_not_drop_edges(self):
        scheduler = ReportScheduler(max_pending=2)
        scheduler.push(report(south=1))
        scheduler.push(NEUTRAL_REPORT)
        with self.assertRaises(EdgeQueueOverflow):
            scheduler.push(report(south=1))
        self.assertEqual(scheduler.pending, 2)
        self.assertEqual(scheduler.pop_due(0), report(south=1))
        self.assertEqual(scheduler.pop_due(INTERVAL), NEUTRAL_REPORT)
        # Full queues can still replace analog values without consuming an edge slot.
        scheduler = ReportScheduler(max_pending=1)
        scheduler.push(report(left_x=0.3))
        scheduler.push(report(left_x=0.8))
        self.assertEqual(scheduler.pop_due(0), report(left_x=0.8))

    def test_seeded_long_sequence_matches_independent_transition_oracle(self):
        rng = random.Random(1708)
        scheduler = ReportScheduler(max_pending=10000)
        pushed, emitted, times = [], [], []
        now_ns = 0
        digital_names = ("south", "east", "west", "north", "left_shoulder", "right_shoulder",
                         "back", "start", "guide", "left_stick", "right_stick",
                         "dpad_up", "dpad_down", "dpad_left", "dpad_right")
        for _ in range(5000):
            values = {name: float(rng.randrange(2)) for name in digital_names}
            values.update(left_x=rng.uniform(-1, 1), right_y=rng.uniform(-1, 1),
                          right_trigger=rng.random())
            frame = report(**values)
            pushed.append(frame)
            scheduler.push(frame)
            now_ns += rng.randrange(0, INTERVAL + 1)
            due = scheduler.pop_due(now_ns)
            if due is not None:
                emitted.append(due)
                times.append(now_ns)
        while scheduler.pending:
            now_ns += INTERVAL
            emitted.append(scheduler.pop_due(now_ns))
            times.append(now_ns)
        self.assertEqual(digital_transitions(emitted), digital_transitions(pushed))
        self.assertTrue(all(b - a >= INTERVAL for a, b in zip(times, times[1:])))
        self.assertEqual(emitted[-1].abs, pushed[-1].abs)

    def test_latest_wins_negative_control_demonstrably_loses_edges(self):
        sequence = [report(south=1), NEUTRAL_REPORT, report(south=1)]
        naive = LatestWinsScheduler()
        scheduler = ReportScheduler()
        for frame in sequence:
            naive.push(frame)
            scheduler.push(frame)
        naive_frames = [naive.pop_due(INTERVAL)]
        correct_frames = [scheduler.pop_due(i * INTERVAL) for i in range(3)]
        expected = digital_transitions(sequence)
        self.assertEqual(expected[0], [1, 0, 1])
        self.assertNotEqual(digital_transitions(naive_frames), expected)
        # The same edge assertion fails for the deliberately naive scheduler.
        with self.assertRaises(AssertionError):
            self.assertEqual(digital_transitions(naive_frames), expected)
        self.assertEqual(digital_transitions(correct_frames), expected)

    def test_invalid_scheduler_configuration(self):
        for value in (0, -1, 1.5, True):
            for name in ("min_interval_ns", "max_pending"):
                with self.subTest(name=name, value=value):
                    with self.assertRaises(ValueError):
                        ReportScheduler(**{name: value})


class OutputTests(unittest.TestCase):
    def make_output(self, **options):
        clock = FakeClock()
        sink = FakeSink(clock)
        return VirtualGamepadOutput(sink, clock_ns=clock, sleep=clock.sleep, **options), sink, clock

    def test_submit_pump_flush_close_order_and_stats(self):
        output, sink, clock = self.make_output()
        output.submit(GamepadState.xbox_one_s({"south": 1}))
        output.submit(GamepadState.xbox_one_s())
        output.submit(GamepadState.xbox_one_s({"south": 1, "left_x": 0.2}))
        output.submit(GamepadState.xbox_one_s({"south": 1, "left_x": 0.8}))
        self.assertEqual(output.pump(), 0)
        self.assertEqual(sink.frames, [report(south=1)])
        output.flush()
        self.assertEqual(sink.frames, [report(south=1), NEUTRAL_REPORT,
                                       report(south=1, left_x=0.8)])
        self.assertEqual(sink.times, [0, INTERVAL, INTERVAL * 2])
        output.close()
        self.assertEqual(sink.frames[-1], NEUTRAL_REPORT)
        self.assertEqual(sink.actions[-1], ("close", INTERVAL * 3, None))
        self.assertEqual(clock.sleeps, [0.004] * 3)
        self.assertEqual(dict(output.stats), {"submitted": 4, "emitted": 4, "coalesced": 1,
                                             "dpad_conflicts": 0, "max_pending_seen": 2})
        actions = sink.actions.copy()
        output.close()
        self.assertEqual(sink.actions, actions)
        with self.assertRaises(TypeError):
            output.stats["emitted"] = 0

    def test_close_always_emits_neutral_even_if_already_neutral(self):
        output, sink, _ = self.make_output()
        output.close()
        self.assertEqual(sink.frames, [NEUTRAL_REPORT])
        output, sink, _ = self.make_output()
        output.submit(GamepadState.xbox_one_s({"south": 1}))
        output.submit(GamepadState.xbox_one_s())
        output.flush()
        output.close()
        self.assertEqual(sink.frames, [report(south=1), NEUTRAL_REPORT, NEUTRAL_REPORT])
        self.assertEqual(sink.times, [0, INTERVAL, INTERVAL * 2])

    def test_invalid_submission_does_not_mutate_output(self):
        output, sink, _ = self.make_output()
        with self.assertRaises(StateValidationError):
            output.submit(GamepadState.xbox_one_s({"south": 0.5}))
        self.assertEqual(dict(output.stats), dict.fromkeys(output.stats, 0))
        self.assertEqual(sink.frames, [])
        output.close()

    def test_stats_count_conflict_axes_on_accepted_submissions(self):
        output, sink, _ = self.make_output()
        output.submit(GamepadState.xbox_one_s({
            "dpad_up": 1, "dpad_down": 1, "dpad_left": 1, "dpad_right": 1,
        }))
        self.assertEqual(output.stats["submitted"], 1)
        self.assertEqual(output.stats["dpad_conflicts"], 2)
        self.assertEqual(output.stats["coalesced"], 0)
        self.assertEqual(sink.frames, [])
        output.close()

    def test_rate_conversion_rejects_invalid_rates_and_caps_250(self):
        for rate in (0, -1, math.inf, -math.inf, math.nan, 250.001):
            with self.subTest(rate=rate):
                with self.assertRaises(ValueError):
                    self.make_output(max_rate_hz=rate)
        output, sink, _ = self.make_output(max_rate_hz=60)
        output.submit(GamepadState.xbox_one_s({"south": 1}))
        output.submit(GamepadState.xbox_one_s())
        output.flush()
        output.close()
        self.assertEqual(sink.times, [0, round(1e9 / 60), 2 * round(1e9 / 60)])

    def test_flush_timeout_preserves_pending_for_later_drain(self):
        output, sink, clock = self.make_output()
        output.submit(GamepadState.xbox_one_s({"south": 1}))
        output.submit(GamepadState.xbox_one_s())
        with self.assertRaises(TimeoutError):
            output.flush(timeout_s=0.001)
        self.assertEqual(clock.now, 1_000_000)
        self.assertEqual(sink.frames, [report(south=1)])
        self.assertEqual(sink.actions[-1][0], "emit")
        output.flush()
        self.assertEqual(sink.times, [0, INTERVAL])
        for timeout in (-1, math.inf, math.nan):
            with self.assertRaises(ValueError):
                output.flush(timeout)
        output.close()

    def test_overflow_does_not_count_rejected_submission(self):
        output, sink, _ = self.make_output(max_pending=1)
        output.submit(GamepadState.xbox_one_s({"left_x": 0.5}))
        output.submit(GamepadState.xbox_one_s({"south": 1}))
        with self.assertRaises(EdgeQueueOverflow):
            output.submit(GamepadState.xbox_one_s())
        self.assertEqual(output.stats["submitted"], 2)
        output.close()
        self.assertEqual(sink.frames, [report(left_x=0.5), report(south=1), NEUTRAL_REPORT])

    def test_context_manager_closes_even_on_body_exception_and_rejects_reuse(self):
        output, sink, _ = self.make_output()
        with self.assertRaisesRegex(ValueError, "body failed"):
            with output as entered:
                self.assertIs(entered, output)
                output.submit(GamepadState.xbox_one_s({"south": 1}))
                raise ValueError("body failed")
        self.assertEqual(sink.frames[-1], NEUTRAL_REPORT)
        self.assertEqual(sink.actions[-1][0], "close")
        for call in (lambda: output.submit(GamepadState.xbox_one_s()), output.pump,
                     output.flush, output.__enter__):
            with self.assertRaisesRegex(RuntimeError, "closed"):
                call()

    def test_package_exports_without_importing_platform_backend(self):
        import xbox_gamepad_physics.vdev as vdev
        from xbox_gamepad_physics.vdev import output, report as report_module
        self.assertEqual(set(vdev.__all__), set(output.__all__) | set(report_module.__all__))
        self.assertTrue(all(hasattr(vdev, name) for name in vdev.__all__))
        self.assertNotIn("xbox_gamepad_physics.vdev.linux_uinput", sys.modules)
        # Guard imports in the actual downstream dry-run as well.
        import importlib.util
        from pathlib import Path
        spec = importlib.util.spec_from_file_location(
            "virtual_gamepad_demo", Path(__file__).resolve().parents[1] / "examples/virtual_gamepad_demo.py")
        demo = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {"evdev": None, "xbox_gamepad_physics.vdev.linux_uinput": None}):
            spec.loader.exec_module(demo)
            with patch.object(sys, "argv", ["virtual_gamepad_demo.py", "--dry-run"]), \
                    patch.object(demo.time, "sleep"), patch("builtins.print"):
                demo.main()


if __name__ == "__main__":
    unittest.main()
