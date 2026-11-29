"""Fake-only uinput regression tests; never open an input device."""

from collections import namedtuple
import ctypes
import importlib
import json
import os
import sys
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

from xbox_gamepad_physics.vdev.report import (
    ABS_CODES, ABS_RANGES, BUTTON_CODES, DEVICE_IDENTITY, EV_ABS, EV_KEY,
    NEUTRAL_REPORT, Xbox360Report,
)


class Upload(ctypes.Structure):
    _fields_ = [("request_id", ctypes.c_uint32), ("retval", ctypes.c_int32)]


class Erase(ctypes.Structure):
    _fields_ = [("request_id", ctypes.c_uint32), ("retval", ctypes.c_int32),
                ("effect_id", ctypes.c_uint32)]


def fake_evdev():
    module = ModuleType("evdev")
    module.ecodes = SimpleNamespace(EV_FF=0x15, FF_RUMBLE=0x50, FF_GAIN=0x60,
                                   EV_UINPUT=0x101, UI_FF_UPLOAD=1, UI_FF_ERASE=2)
    module.AbsInfo = namedtuple("AbsInfo", "value min max fuzz flat resolution")
    module.UInputError = type("UInputError", (Exception,), {})
    module.ff = SimpleNamespace(UInputUpload=Upload, UInputErase=Erase)
    module._uinput = SimpleNamespace(get_sysname=lambda fd: "input-owned")
    module.instances = []
    module.failure = None

    class FakeUInput:
        def __init__(self, capabilities, **kwargs):
            self.capabilities_arg = capabilities
            self.kwargs = kwargs
            self.writes = []
            self.calls = []
            self.events = []
            self.acks = []
            self.destroyed = 0
            self.fd, self._write_fd = os.pipe()
            self.device = self._find_device(self.fd)
            self.effect = SimpleNamespace(
                type=0x50, id=7,
                u=SimpleNamespace(ff_rumble_effect=SimpleNamespace(
                    strong_magnitude=12345, weak_magnitude=23456)),
                ff_replay=SimpleNamespace(length=300, delay=20),
            )
            self.dll = SimpleNamespace(_uinput_begin_upload=self.upload,
                                       _uinput_begin_erase=self.erase)
            module.instances.append(self)
            if module.failure:
                raise module.failure

        def _find_device_linux(self, sysname):
            assert sysname == "input-owned"
            return SimpleNamespace(path="/dev/input/event-fake")

        def _find_device(self, fd):
            raise AssertionError("The unrestricted discovery path must not run")

        def write(self, *event):
            self.writes.append(event)
            self.calls.append(("write", event))

        def syn(self):
            self.writes.append((0, 0, 0))
            self.calls.append(("syn",))

        def upload(self, fd, pointer):
            request = pointer._obj
            self.calls.append(("begin_upload", request.request_id))
            request.effect = self.effect
            return 0

        def erase(self, fd, pointer):
            request = pointer._obj
            self.calls.append(("begin_erase", request.request_id))
            request.effect_id = 7
            return 0

        def end_upload(self, request):
            self.acks.append(("upload", request.request_id, request.retval))

        def end_erase(self, request):
            self.acks.append(("erase", request.request_id, request.retval))

        def feed(self, kind, code, value):
            self.events.append(SimpleNamespace(type=kind, code=code, value=value))
            os.write(self._write_fd, b"x")

        def read(self):
            os.read(self.fd, 4096)
            events, self.events = self.events, []
            return iter(events)

        def close(self):
            if self.fd >= 0:
                os.close(self.fd)
                os.close(self._write_fd)
                self.fd = -1
                self.destroyed += 1
                self.calls.append(("destroy",))

    module.UInput = FakeUInput
    return module


def wait_for(predicate):
    deadline = time.monotonic() + 1
    while not predicate():
        if time.monotonic() >= deadline:
            raise AssertionError("Timed out waiting for fake feedback")
        time.sleep(0.001)


class UinputTests(unittest.TestCase):
    def setUp(self):
        self.evdev = fake_evdev()
        self.modules = patch.dict(sys.modules, {"evdev": self.evdev})
        self.modules.start()
        self.addCleanup(self.modules.stop)
        module = importlib.import_module("xbox_gamepad_physics.vdev.linux_uinput")
        global UinputUnavailableError, UinputXbox360Sink
        UinputUnavailableError = module.UinputUnavailableError
        UinputXbox360Sink = module.UinputXbox360Sink

    def sink(self, **kwargs):
        sink = UinputXbox360Sink(**kwargs)
        self.addCleanup(sink.close)
        return sink

    def test_exact_capabilities_absinfo_and_identity(self):
        sink = self.sink()
        ui = self.evdev.instances[-1]
        caps = ui.capabilities_arg
        self.assertEqual(set(caps), {EV_KEY, EV_ABS, 0x15})
        self.assertEqual(caps[EV_KEY], [code for _, code in BUTTON_CODES])
        self.assertEqual(len(caps[EV_KEY]), 11)
        self.assertEqual(len(caps[EV_ABS]), 8)
        self.assertEqual(caps[0x15], [0x50])
        self.assertEqual([code for code, _ in caps[EV_ABS]], list(ABS_CODES))
        for code, info in caps[EV_ABS]:
            limits = ABS_RANGES[code]
            self.assertEqual(tuple(info), (0, limits.minimum, limits.maximum, 0, 0, 0))
        self.assertEqual(ui.kwargs, dict(
            name=DEVICE_IDENTITY.name, bustype=3, vendor=0x045e, product=0x028e,
            version=0x0110, max_effects=16, devnode="/dev/uinput"))
        self.assertEqual(sink.device_path, "/dev/input/event-fake")
        self.assertTrue(sink._thread.daemon)

    def test_emit_preserves_every_integer_order_and_one_syn(self):
        sink = self.sink()
        report = Xbox360Report(tuple(range(11)), tuple(range(-4, 4)))
        sink.emit(report)
        self.assertEqual(self.evdev.instances[-1].writes, list(report.events()) + [(0, 0, 0)])

    def test_close_neutral_destroy_idempotent_and_context(self):
        with self.sink() as sink:
            sink.emit(Xbox360Report((1,) * 11, (1,) * 8))
        ui = self.evdev.instances[-1]
        self.assertEqual(ui.writes[-20:], list(NEUTRAL_REPORT.events()) + [(0, 0, 0)])
        self.assertEqual(ui.calls[-1], ("destroy",))
        self.assertFalse(sink._thread.is_alive())
        before = list(ui.calls)
        sink.close()
        self.assertEqual(ui.calls, before)
        self.assertEqual(ui.destroyed, 1)
        with self.assertRaisesRegex(RuntimeError, "closed"):
            sink.emit(NEUTRAL_REPORT)

    def test_thread_acknowledges_requests_and_logs_feedback(self):
        sink = self.sink()
        ui = self.evdev.instances[-1]
        with self.assertLogs("xbox_gamepad_physics.vdev", level="INFO") as logs:
            for event in ((0x101, 1, 37), (0x15, 7, 2), (0x15, 7, 0),
                          (0x15, 0x60, 123), (0x101, 2, 41)):
                ui.feed(*event)
                wait_for(lambda: len(sink.feedback_log) >= len(ui.acks)
                         and bool(sink.feedback_log))
            wait_for(lambda: len(sink.feedback_log) == 5)
        self.assertEqual(ui.acks, [("upload", 37, 0), ("erase", 41, 0)])
        self.assertIn(("begin_upload", 37), ui.calls)
        self.assertIn(("begin_erase", 41), ui.calls)
        records = sink.feedback_log
        self.assertEqual([r["kind"] for r in records], ["upload", "play", "stop", "gain", "erase"])
        self.assertTrue(all(type(r) is dict and isinstance(r["monotonic_ns"], int) for r in records))
        for record in records[:3]:
            self.assertEqual(record["effect_id"], 7)
            self.assertEqual(record["strong_magnitude"], 12345)
            self.assertEqual(record["weak_magnitude"], 23456)
            self.assertEqual((record["length_ms"], record["delay_ms"]), (300, 20))
        self.assertEqual(records[1]["play_count"], 2)
        self.assertEqual(records[2]["play_count"], 0)
        self.assertEqual(records[3]["gain"], 123)
        self.assertEqual(len(logs.output), 5)

    def test_failed_request_reports_errno_and_service_continues(self):
        import errno as errno_codes
        module = importlib.import_module("xbox_gamepad_physics.vdev.linux_uinput")
        sink = self.sink()
        ui = self.evdev.instances[-1]
        good = ui.dll._uinput_begin_upload
        calls = []
        def begin(fd, pointer):
            calls.append(pointer._obj.request_id)
            return -1 if len(calls) == 1 else good(fd, pointer)
        ui.dll = SimpleNamespace(_uinput_begin_upload=begin, _uinput_begin_erase=ui.erase)
        with patch.object(module.ctypes, "get_errno", return_value=errno_codes.EINVAL), \
                self.assertLogs("xbox_gamepad_physics.vdev", level="WARNING"):
            ui.feed(0x101, 1, 3)
            wait_for(lambda: any(r["kind"] == "error" for r in sink.feedback_log))
        error = next(r for r in sink.feedback_log if r["kind"] == "error")
        self.assertEqual((error["event_type"], error["event_code"], error["event_value"]), (0x101, 1, 3))
        self.assertIn("Errno 22", error["error"])
        self.assertNotIn("Errno 1]", error["error"])
        self.assertTrue(sink._thread.is_alive())
        ui.feed(0x101, 1, 4)
        wait_for(lambda: any(r["kind"] == "upload" for r in sink.feedback_log))
        self.assertEqual(ui.acks, [("upload", 4, 0)])
        self.assertEqual(calls, [3, 4])

    def test_bounded_log_snapshot_and_callback_isolation(self):
        entered, release = threading.Event(), threading.Event()
        self.addCleanup(release.set)
        def callback(record):
            entered.set()
            release.wait(1)
            record["kind"] = "mutated"
        sink = self.sink(feedback_log_size=2, feedback_callback=callback)
        ui = self.evdev.instances[-1]
        ui.feed(0x15, 0x60, 1)
        self.assertTrue(entered.wait(1))
        ui.feed(0x101, 1, 93)
        ui.feed(0x101, 2, 94)
        wait_for(lambda: len(ui.acks) == 2)
        wait_for(lambda: sink.feedback_log[-1]["kind"] == "erase")
        self.assertEqual([r["kind"] for r in sink.feedback_log], ["upload", "erase"])
        snapshot = sink.feedback_log
        snapshot[0]["kind"] = "changed"
        self.assertEqual(sink.feedback_log[0]["kind"], "upload")
        sink.close()
        self.assertEqual(ui.destroyed, 1)
        release.set()
        sink._callback_thread.join(1)
        self.assertFalse(sink._callback_thread.is_alive())

    def test_unsupported_upload_still_acknowledged(self):
        sink = self.sink()
        ui = self.evdev.instances[-1]
        ui.effect.type = 0x51
        ui.feed(0x101, 1, 73)
        wait_for(lambda: bool(ui.acks))
        self.assertEqual(ui.acks, [("upload", 73, -22)])
        self.assertEqual(sink.feedback_log, ())

    def test_missing_dependency_requirement(self):
        with patch.dict(sys.modules, {"evdev": None}):
            with self.assertRaises(UinputUnavailableError) as caught:
                UinputXbox360Sink()
        self.assert_requirement(str(caught.exception))

    def assert_requirement(self, text):
        for phrase in ("python-evdev", "read+write access to /dev/uinput for this user",
                       "read access to the created /dev/input/eventN node",
                       "never changes system permissions"):
            self.assertIn(phrase, text)

    def test_inaccessible_node_and_constructor_cleanup(self):
        for error in (PermissionError("fake permission denied"), self.evdev.UInputError("fake missing node")):
            self.evdev.failure = error
            with self.assertRaises(UinputUnavailableError) as caught:
                UinputXbox360Sink(devnode="/fake/uinput")
            self.assert_requirement(str(caught.exception))
            self.assertEqual(self.evdev.instances[-1].destroyed, 1)

    def test_no_evdev_import_at_module_import(self):
        with patch.dict(sys.modules, {"evdev": None}):
            module = importlib.import_module("xbox_gamepad_physics.vdev.linux_uinput")
            importlib.reload(module)
        # Restore the class identity used by the exception assertions above.
        global UinputUnavailableError
        UinputUnavailableError = module.UinputUnavailableError

    def test_close_destroys_even_if_neutral_write_fails(self):
        sink = self.sink()
        ui = self.evdev.instances[-1]
        with patch.object(ui, "write", side_effect=OSError("fake write failure")):
            with self.assertRaisesRegex(OSError, "fake write failure"):
                sink.close()
        self.assertEqual(ui.destroyed, 1)
        self.assertFalse(sink._thread.is_alive())


class ControllerEndToEndTests(unittest.TestCase):
    """Controller state -> report -> fake device events; no value is rejected."""

    def setUp(self):
        self.evdev = fake_evdev()
        self.modules = patch.dict(sys.modules, {"evdev": self.evdev})
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.sink_type = importlib.import_module("xbox_gamepad_physics.vdev.linux_uinput").UinputXbox360Sink

    def controller(self):
        from xbox_gamepad_physics.controller import (AxisSignalMapping, GamepadSignalController,
            RadialSignalGroup, RadialSourceGroup, ScalarSignalMapping, SplitSignalMapping)
        scalars = [ScalarSignalMapping(name, name, 0.0, 1.0) for name, _ in BUTTON_CODES]
        scalars += [ScalarSignalMapping(name, name, 0.0, 1.0) for name in ("left_trigger", "right_trigger")]
        return GamepadSignalController.xbox_one_s(
            tuple(AxisSignalMapping(name, name, -1.0, 1.0) for name in ("left_x", "left_y", "right_x", "right_y")),
            (RadialSignalGroup(("left_x", "left_y"), 1.0, 0.02), RadialSignalGroup(("right_x", "right_y"), 1.0, 0.02)),
            scalars,
            (SplitSignalMapping("dpad_left", "dpad_right", "dpad_x", -1.0, 1.0),
             SplitSignalMapping("dpad_up", "dpad_down", "dpad_y", -1.0, 1.0)),
            (RadialSourceGroup(("dpad_x", "dpad_y"), 1.0, 1e-4),))

    def test_controller_states_reach_device_events(self):
        from xbox_gamepad_physics.vdev import VirtualGamepadOutput
        controller = self.controller()
        thresholds = controller.contact_thresholds
        clock = [0]
        sink = self.sink_type()
        output = VirtualGamepadOutput(sink, clock_ns=lambda: clock[0],
                                      sleep=lambda s: clock.__setitem__(0, clock[0] + round(s * 1e9) + 1))
        mechanism = {"left_x": 0.5, "left_y": -0.25, "right_x": 0.0, "right_y": 0.0,
                     "left_trigger": 0.4, "right_trigger": 1.0}
        cases = []
        for index, (name, _) in enumerate(BUTTON_CODES):
            travel = thresholds[name] + 0.1 if index % 2 == 0 else thresholds[name] - 0.1
            cases.append((name, travel))
            mechanism[name] = travel
        mechanism["dpad_x"], mechanism["dpad_y"] = -1.0, 0.8
        state = controller.encode(mechanism)
        self.assertTrue(all(state.channel(name) in (0.0, 1.0) for name, _ in BUTTON_CODES))
        output.submit(state)
        output.flush()
        output.close()
        ui = self.evdev.instances[-1]
        frame = ui.writes[:20]
        self.assertEqual(frame[-1], (0, 0, 0))
        keys = {code: value for kind, code, value in frame if kind == EV_KEY}
        for (name, code), (_, travel) in zip(BUTTON_CODES, cases):
            self.assertEqual(keys[code], int(travel >= thresholds[name]), name)
        axes = {code: value for kind, code, value in frame if kind == EV_ABS}
        self.assertEqual(axes[ABS_CODES[0]], round(32767 * 0.5))
        self.assertEqual(axes[ABS_CODES[1]], round(32768 * -0.25))
        self.assertEqual(axes[ABS_CODES[2]], round(255 * 0.4))
        self.assertEqual(axes[ABS_CODES[5]], 255)
        # dpad_x=-1, dpad_y=0.8 projects to radius 1: left 0.78 and down 0.62, both closed
        # (D-pad r_on 0.575).
        self.assertEqual((axes[ABS_CODES[6]], axes[ABS_CODES[7]]), (-1, 1))
        self.assertEqual(ui.writes[-20:], list(NEUTRAL_REPORT.events()) + [(0, 0, 0)])
        self.assertEqual(output.stats["emitted"], 2)


class AcceptanceLogicTests(unittest.TestCase):
    def setUp(self):
        modules = patch.dict(sys.modules, {})
        modules.start()
        self.addCleanup(modules.stop)

    def test_prerequisite_skip_never_creates_device(self):
        from tests.acceptance.linux_uinput import check
        with patch.dict(sys.modules, {"evdev": None}), patch.object(check.os, "access", return_value=False), \
                patch.object(check, "UinputXbox360Sink", create=True) as create, patch("builtins.print"):
            document = check.run_checks()
        create.assert_not_called()
        self.assertEqual(document["summary"], dict(PASS=0, FAIL=0, SKIP=1))
        self.assertIn("python-evdev", document["rows"][0]["actual"])
        self.assertIn("not readable and writable", document["rows"][0]["actual"])

    def test_evdev_acceptance_roundtrip_with_fake_kernel(self):
        from tests.acceptance.linux_uinput import check
        module = fake_evdev()
        module.ecodes.EV_SYN = 0
        module.ecodes.bytype = {}
        module.ff.Rumble = lambda strong, weak: SimpleNamespace(strong_magnitude=strong, weak_magnitude=weak)
        module.ff.Replay = lambda length, delay: SimpleNamespace(length=length, delay=delay)
        module.ff.Trigger = lambda button, interval: SimpleNamespace(button=button, interval=interval)
        module.ff.EffectType = SimpleNamespace
        module.ff.Effect = lambda kind, effect_id, direction, trigger, replay, union: SimpleNamespace(
            type=kind, id=7, direction=direction, ff_trigger=trigger, ff_replay=replay, u=union)
        keys = {code: 0 for _, code in BUTTON_CODES}
        axes = {code: 0 for code in ABS_CODES}
        events = []
        def syn(ui):
            ui.writes.append((0, 0, 0))
            now_us = time.monotonic_ns() // 1000
            for kind, code, value in ui.writes[-20:-1]:
                values = keys if kind == EV_KEY else axes
                if values[code] != value:
                    values[code] = value
                    events.append(SimpleNamespace(type=kind, code=code, value=value,
                                                  sec=now_us // 1000000, usec=now_us % 1000000))
        module.UInput.syn = syn
        class Consumer:
            fd = -1
            name = DEVICE_IDENTITY.name
            info = DEVICE_IDENTITY
            ff_effects_count = 16
            def __init__(self, path):
                self_path = module.instances[-1].device.path
                if path != self_path:
                    raise AssertionError("Attempt to access another device")
            def capabilities(self, absinfo=False):
                return {0: [0], EV_KEY: list(keys), EV_ABS: list(axes), 0x15: [0x50]}
            def active_keys(self):
                return [code for code, value in keys.items() if value]
            def absinfo(self, code):
                limits = ABS_RANGES[code]
                return module.AbsInfo(axes[code], limits.minimum, limits.maximum, 0, 0, 0)
            def upload_effect(self, effect):
                ui = module.instances[-1]
                ui.effect = effect
                ui.feed(0x101, 1, 37)
                wait_for(lambda: len(ui.acks) == 1)
                return 7
            def write(self, kind, code, value):
                module.instances[-1].feed(kind, code, value)
            def erase_effect(self, effect_id):
                ui = module.instances[-1]
                ui.feed(0x15, effect_id, 0)  # ff-core stops an effect before erasing it
                ui.feed(0x101, 2, 41)
                wait_for(lambda: len(ui.acks) == 2)
            def close(self):
                pass
        def drain(device, timeout=0):
            captured = list(events)
            events.clear()
            return captured
        module.InputDevice = Consumer
        class InProcessFFConsumer:
            """Stands in for check.FFConsumer's child process (fake kernel only)."""
            writable = True
            def __init__(self, node):
                self.device = Consumer(node)
            def upload_rumble(self, strong, weak, length_ms, delay_ms):
                ff = module.ff
                return self.device.upload_effect(ff.Effect(0x50, -1, 0, ff.Trigger(0, 0), ff.Replay(length_ms, delay_ms),
                                                           ff.EffectType(ff_rumble_effect=ff.Rumble(strong, weak))))
            def play(self, effect_id, count):
                self.device.write(0x15, effect_id, count)
            def erase(self, effect_id):
                self.device.erase_effect(effect_id)
            def close(self):
                pass
        with patch.dict(sys.modules, {"evdev": module}), \
                patch.object(check, "open_ff_consumer", InProcessFFConsumer), \
                patch.object(check, "prerequisite_reason", return_value=None), \
                patch.object(check, "matching_names", return_value=[]), \
                patch.object(check, "drain", side_effect=drain), \
                patch.object(check.fcntl, "fcntl", return_value=os.O_RDWR), \
                patch.object(check.os.path, "exists", side_effect=lambda path: module.instances[-1].fd >= 0), \
                patch.object(check, "sdl_checks", side_effect=lambda result, driver, node: result.skip("SDL", "fake-only kernel test")), \
                patch("builtins.print"):
            document = check.run_checks()
        self.assertEqual([r for r in document["rows"] if r["status"] == "FAIL"], [])
        self.assertGreater(document["summary"]["PASS"], 80)
        self.assertEqual(document["summary"]["SKIP"], 1)
        self.assertEqual(module.instances[-1].destroyed, 1)

    def test_ff_child_answers_each_request_and_reports_errors(self):
        from io import StringIO
        from tests.acceptance.linux_uinput import check
        module = fake_evdev()
        module.ecodes.FF_RUMBLE, module.ecodes.EV_FF = 0x50, 0x15
        module.ff.Rumble = lambda strong, weak: (strong, weak)
        module.ff.Replay = lambda length, delay: (length, delay)
        module.ff.Trigger = lambda button, interval: (button, interval)
        module.ff.EffectType = lambda **kwargs: kwargs
        module.ff.Effect = lambda *args: args
        calls = []
        class Device:
            fd = -1
            def __init__(self, path):
                calls.append(("open", path))
            def upload_effect(self, effect):
                calls.append(("upload", effect))
                return 7
            def write(self, kind, code, value):
                calls.append(("write", kind, code, value))
            def erase_effect(self, effect_id):
                raise OSError(19, "No such device")
            def close(self):
                calls.append(("close",))
        module.InputDevice = Device
        requests = [dict(op="upload", strong=1, weak=2, length_ms=3, delay_ms=4),
                    dict(op="play", effect_id=7, count=1), dict(op="erase", effect_id=7),
                    dict(op="nope"), dict(op="quit"), dict(op="play", effect_id=7, count=0)]
        replies = []
        with patch.dict(sys.modules, {"evdev": module}), \
                patch.object(check.fcntl, "fcntl", return_value=os.O_RDWR), \
                patch.object(check, "child_send", side_effect=replies.append), \
                patch.object(check.sys, "stdin", StringIO("".join(json.dumps(r) + "\n" for r in requests))):
            self.assertEqual(check.ff_child("/dev/input/event-fake"), 0)
        self.assertEqual(replies[0], dict(kind="ready", writable=True))
        self.assertEqual(replies[1], dict(kind="upload", effect_id=7))
        self.assertEqual(replies[2], dict(kind="play"))
        self.assertEqual(replies[3]["kind"], "erase")
        self.assertIn("No such device", replies[3]["error"])
        self.assertIn("unknown op", replies[4]["error"])
        self.assertEqual(len(replies), 5, "requests after quit must not run")
        self.assertEqual(calls[0], ("open", "/dev/input/event-fake"))
        self.assertEqual(calls[1], ("upload", (0x50, -1, 0, (0, 0), (3, 4), {"ff_rumble_effect": (1, 2)})))
        self.assertEqual(calls[2], ("write", 0x15, 7, 1))
        self.assertEqual(calls[-1], ("close",))

    def test_ff_consumer_is_a_separate_process_and_raises_child_errors(self):
        from tests.acceptance.linux_uinput import check
        script = ("import json,os,sys\n"
                  "print(json.dumps(dict(kind='ready', writable=True, pid=os.getpid())), flush=True)\n"
                  "for line in sys.stdin:\n"
                  "    r = json.loads(line)\n"
                  "    if r['op'] == 'quit': break\n"
                  "    print(json.dumps(dict(kind=r['op'], error='OSError: [Errno 22] Invalid argument')), flush=True)\n")
        consumer = check.FFConsumer("/dev/input/event-fake", command=[sys.executable, "-c", script])
        try:
            self.assertTrue(consumer.writable)
            self.assertNotEqual(consumer.process.pid, os.getpid())
            with self.assertRaisesRegex(RuntimeError, "upload: OSError: \\[Errno 22\\]"):
                consumer.upload_rumble(1, 2, 3, 4)
        finally:
            consumer.close()
        self.assertIsNotNone(consumer.process.returncode)

    def test_rumble_failure_is_recorded_and_does_not_abort_later_checks(self):
        from tests.acceptance.linux_uinput import check
        class FailingConsumer:
            writable = True
            closed = False
            def __init__(self, node):
                FailingConsumer.node = node
            def upload_rumble(self, **kwargs):
                raise RuntimeError("force-feedback consumer upload: OSError: [Errno 110] Connection timed out")
            def close(self):
                FailingConsumer.closed = True
        results = check.Results()
        sink = SimpleNamespace(feedback_log=())
        with patch.object(check, "open_ff_consumer", FailingConsumer), patch("builtins.print"):
            check.rumble_checks(results, sink, "/dev/input/event-fake")
        document = results.document()
        self.assertEqual(document["summary"]["FAIL"], 1)
        self.assertEqual(document["rows"][0]["check"], "rumble lifecycle")
        self.assertIn("Errno 110", document["rows"][0]["actual"])
        self.assertTrue(FailingConsumer.closed)
        self.assertEqual(FailingConsumer.node, "/dev/input/event-fake")

    def test_sdl_refuses_parent_namespace_before_node_access(self):
        from tests.acceptance.linux_uinput import check
        with patch.object(check.os, "readlink", return_value="mnt:[parent]"), \
                patch.object(check.os, "stat", side_effect=AssertionError("must not stat a node")), \
                patch.object(check, "child_send") as send:
            check.sdl_child("/dev/input/event-fake", "mnt:[parent]")
        self.assertEqual(send.call_args.args[0]["kind"], "skip")
        self.assertIn("did not enter a private mount namespace", send.call_args.args[0]["reason"])

    def test_sdl_mounts_only_in_child_and_cleans_partial_setup(self):
        import stat
        from tests.acceptance.linux_uinput import check
        for fail_mount in (None, 2):
            commands = []
            def run(command, **kwargs):
                commands.append(command)
                mount_number = sum(c[0] == "mount" for c in commands)
                failed = command[0] == "mount" and mount_number == fail_mount
                return SimpleNamespace(returncode=int(failed), stderr="fake mount failure" if failed else "")
            with self.subTest(fail_mount=fail_mount), \
                    patch.object(check.os, "readlink", return_value="mnt:[child]"), \
                    patch.object(check.os, "stat", return_value=SimpleNamespace(st_mode=stat.S_IFCHR, st_rdev=123)), \
                    patch.object(check.os, "listdir", return_value=["event-fake"]), \
                    patch.object(check.Path, "touch"), patch.object(check.subprocess, "run", side_effect=run), \
                    patch.object(check, "sdl_read_loop", return_value=0) as read, \
                    patch.object(check, "child_send") as send, \
                    patch.dict(os.environ, {}, clear=False):
                check.sdl_child("/dev/input/event-fake", "mnt:[parent]")
                if fail_mount:
                    read.assert_not_called()
                    self.assertIn("fake mount failure", send.call_args.args[0]["reason"])
                    self.assertEqual(commands[-1][0], "umount")
                else:
                    read.assert_called_once_with()
                    self.assertEqual(os.environ["SDL_JOYSTICK_DISABLE_UDEV"], "1")
                    self.assertEqual(os.environ["SDL_JOYSTICK_HIDAPI"], "0")
                    self.assertEqual(os.environ["SDL_VIDEODRIVER"], "dummy")
                    self.assertEqual(os.environ["SDL_LINUX_JOYSTICK_CLASSIC"], "0")
                    self.assertEqual(commands[0][1:3], ["--bind", "/dev/input/event-fake"])
                    self.assertEqual(commands[1][-1], "/dev/input")
                    self.assertEqual([c[0] for c in commands], ["mount"] * 3 + ["umount"] * 3)

    def test_sdl_wrong_enumeration_or_identity_reads_nothing(self):
        from tests.acceptance.linux_uinput import check
        node = "/dev/input/event-fake"
        good = (DEVICE_IDENTITY.vendor, DEVICE_IDENTITY.product, node)
        cases = ((2, good, "expected exactly one"),
                 (1, (DEVICE_IDENTITY.vendor, 0x02ea, node), "identity mismatch"),
                 (1, (DEVICE_IDENTITY.vendor, DEVICE_IDENTITY.product, "/dev/input/event9"), "identity mismatch"),
                 # SDL renames 045e:028e itself; identity still passes, so the next gate is reached.
                 (1, good, "SDL_IsGameController"))
        for count, (vendor, product, path), reason in cases:
            module = ModuleType("sdl2")
            module.SDL_INIT_JOYSTICK, module.SDL_INIT_GAMECONTROLLER = 1, 2
            module.SDL_Init = lambda flags: 0
            module.SDL_NumJoysticks = lambda: count
            module.SDL_JoystickNameForIndex = lambda index: b"Xbox 360 Controller"
            module.SDL_JoystickGetDeviceVendor = lambda index, v=vendor: v
            module.SDL_JoystickGetDeviceProduct = lambda index, p=product: p
            module.SDL_JoystickPathForIndex = lambda index, d=path: d.encode()
            module.SDL_JoystickGetDeviceGUID = lambda index: None
            module.SDL_JoystickGetGUIDString = lambda guid, buffer, size: None
            module.SDL_IsGameController = lambda index: False
            module.SDL_Quit = unittest.mock.Mock()
            module.SDL_GameControllerGetButton = unittest.mock.Mock(side_effect=AssertionError("must not read"))
            with self.subTest(count=count, identity=(vendor, product, path)), \
                    patch.dict(sys.modules, {"sdl2": module}), \
                    patch.dict(os.environ, {"SDL_JOYSTICK_DEVICE": node}), \
                    patch.object(check, "child_send") as send:
                check.sdl_read_loop()
            message = send.call_args.args[0]
            self.assertEqual(message["kind"], "fail")
            self.assertIn(reason, message["reason"])
            module.SDL_GameControllerGetButton.assert_not_called()
            module.SDL_Quit.assert_called_once()

    def test_sdl_unshare_failure_skips_without_unisolated_fallback(self):
        from tests.acceptance.linux_uinput import check
        results = check.Results()
        driver = unittest.mock.Mock()
        with patch("shutil.which", return_value="/fake/tool"), \
                patch.object(check.os, "readlink", return_value="mnt:[parent]"), \
                patch.object(check.subprocess, "Popen", side_effect=PermissionError("fake unshare denied")) as start, \
                patch("builtins.print"):
            check.sdl_checks(results, driver, "/dev/input/event-fake")
        self.assertEqual(start.call_count, 2)
        for call in start.call_args_list:
            self.assertIn("--mount", call.args[0])
            self.assertIn("private", call.args[0])
        self.assertEqual(results.rows[0]["status"], "SKIP")
        self.assertIn("fake unshare denied", results.rows[0]["actual"])
        driver.drive.assert_not_called()


if __name__ == "__main__":
    unittest.main()
