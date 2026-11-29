"""Native Linux round-trip checks, restricted to the device created here.

Run from a source checkout with PYTHONPATH=src. No permissions are changed.
A skipped prerequisite creates no device. This is not a physical-controller,
Steam, Wine, Proton, simulator, or mechanical acceptance test.
"""

from __future__ import annotations

import argparse
from collections import Counter
import ctypes
import fcntl
import glob
import grp
import json
import os
from pathlib import Path
import select
import stat
import subprocess
import sys
import time

from xbox_gamepad_physics.state import GamepadState
from xbox_gamepad_physics.vdev.output import VirtualGamepadOutput
from xbox_gamepad_physics.vdev.report import (
    ABS_CODES, ABS_HAT0X, ABS_HAT0Y, ABS_RANGES, ABS_RX, ABS_RY, ABS_RZ,
    ABS_X, ABS_Y, ABS_Z, BTN_X, BTN_Y, BUTTON_CODES, DEVICE_IDENTITY,
    EV_ABS, EV_KEY, quantize_stick, quantize_trigger,
)


TIMEOUT_S = 2.0
AXES = (("left_x", ABS_X), ("left_y", ABS_Y), ("right_x", ABS_RX),
        ("right_y", ABS_RY), ("left_trigger", ABS_Z), ("right_trigger", ABS_RZ))


def access_details(path):
    """Inspect metadata only; do not open the node."""
    result = dict(path=str(path), read=os.access(path, os.R_OK),
                  write=os.access(path, os.W_OK),
                  read_write=os.access(path, os.R_OK | os.W_OK))
    try:
        info = os.stat(path)
        result.update(mode=stat.filemode(info.st_mode), mode_octal=oct(stat.S_IMODE(info.st_mode)),
                      uid=info.st_uid, gid=info.st_gid)
    except OSError as exc:
        result["error"] = str(exc)
    return result


def access_context():
    groups = sorted(set(os.getgroups() + [os.getegid()]))
    names = []
    for group in groups:
        try:
            name = grp.getgrgid(group).gr_name
        except KeyError:
            name = None
        names.append(dict(gid=group, name=name))
    return dict(effective_uid=os.geteuid(), effective_gid=os.getegid(), groups=names,
                uinput=access_details("/dev/uinput"))


def prerequisite_reason():
    reasons = []
    try:
        import evdev  # noqa: F401 -- optional prerequisite, no device access
    except ImportError as exc:
        reasons.append(f"python-evdev is unavailable: {exc}")
    info = access_details("/dev/uinput")
    if not info["read_write"]:
        reasons.append("/dev/uinput is not readable and writable for this user"
                       + (f" ({info['error']})" if "error" in info else ""))
    return "; ".join(reasons) or None


class Results:
    def __init__(self):
        self.rows = []
        self.metadata = access_context()

    def row(self, check, channel, code, expected, actual, *, status=None):
        status = status or ("PASS" if expected == actual else "FAIL")
        record = dict(check=check, channel=channel, code=code, expected=expected,
                      actual=actual, status=status)
        self.rows.append(record)
        print(" | ".join(str(record[key]) for key in
                         ("check", "channel", "code", "expected", "actual", "status")), flush=True)

    def skip(self, check, reason):
        self.row(check, "-", "-", "available prerequisite", reason, status="SKIP")

    def document(self):
        counts = Counter(row["status"] for row in self.rows)
        return dict(metadata=self.metadata, rows=self.rows,
                    summary={key: counts[key] for key in ("PASS", "FAIL", "SKIP")})


def wait_until(predicate, timeout=TIMEOUT_S):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.001)
    return True


def code_name(evdev, kind, code):
    # evdev aliases 0x133 to BTN_NORTH; use the required historical Xbox names.
    if kind == EV_KEY and code in (BTN_X, BTN_Y):
        return f"{'BTN_X' if code == BTN_X else 'BTN_Y'} (0x{code:03x})"
    names = evdev.ecodes.bytype.get(kind, {}).get(code, str(code))
    return str(names)


def drain(device, timeout=0.0):
    events = []
    while select.select([device.fd], [], [], timeout)[0]:
        timeout = 0.0
        try:
            events.extend(device.read())
        except BlockingIOError:
            break
    return events


def abs_values(device):
    return {code: device.absinfo(code).value for code in ABS_CODES}


def matching_names(name):
    matches = []
    for path in glob.glob("/sys/class/input/input*/name"):
        try:
            if Path(path).read_text().strip() == name:
                matches.append(path)
        except FileNotFoundError:
            continue
    return matches


class Driver:
    def __init__(self, output, device):
        self.output = output
        self.device = device

    def drive(self, values):
        self.output.submit(GamepadState.xbox_one_s(values))
        self.output.flush()
        # Reading current state via ioctl is synchronous after uinput writes.
        return abs_values(self.device)


def identity_checks(results, evdev, device):
    identity = DEVICE_IDENTITY
    for field in ("name", "bustype", "vendor", "product", "version"):
        actual = device.name if field == "name" else getattr(device.info, field)
        results.row("identity", field, "EVIOCGNAME/EVIOCGID", getattr(identity, field), actual)
    caps = device.capabilities(absinfo=False)
    results.row("capabilities", "event types", "EVIOCGBIT",
                [evdev.ecodes.EV_SYN, EV_KEY, EV_ABS, evdev.ecodes.EV_FF], sorted(caps))
    for kind, expected in ((EV_KEY, [code for _, code in BUTTON_CODES]),
                           (EV_ABS, list(ABS_CODES)),
                           (evdev.ecodes.EV_FF, [evdev.ecodes.FF_RUMBLE])):
        results.row("capabilities", str(kind), "EVIOCGBIT", sorted(expected), sorted(caps.get(kind, [])))
    results.row("capabilities", "effect slots", "EVIOCGEFFECTS", 16, device.ff_effects_count)
    for code in ABS_CODES:
        info = device.absinfo(code)
        limits = ABS_RANGES[code]
        expected = [0, limits.minimum, limits.maximum, limits.fuzz, limits.flat, limits.resolution]
        results.row("ABS configuration", "initial value/min/max/fuzz/flat/resolution",
                    code_name(evdev, EV_ABS, code), expected, list(info))


def input_checks(results, evdev, driver):
    device = driver.device
    driver.drive({})
    for name, code in BUTTON_CODES:
        driver.drive({name: 1})
        results.row("one-hot press", name, code_name(evdev, EV_KEY, code), [code], sorted(device.active_keys()))
        if name in ("west", "north"):
            results.row("explicit X/Y", name, code_name(evdev, EV_KEY, code), [code], sorted(device.active_keys()))
        driver.drive({})
        results.row("one-hot release", name, code_name(evdev, EV_KEY, code), [], sorted(device.active_keys()))

    baseline = dict(left_x=0.25, left_y=-0.25, right_x=-0.75, right_y=0.75,
                    left_trigger=0.25, right_trigger=0.75)
    for name, code in AXES:
        for value in ((0, 0.5, 1) if "trigger" in name else (-1, -0.5, 0, 0.5, 1)):
            before = driver.drive(baseline)
            values = dict(baseline, **{name: value})
            expected = dict(before)
            expected[code] = quantize_trigger(value) if "trigger" in name else quantize_stick(value)
            actual = driver.drive(values)
            results.row("axis value and isolation", f"{name}={value}", code_name(evdev, EV_ABS, code),
                        expected, actual)
    expected = {code: 0 for code in ABS_CODES}
    expected.update({ABS_Z: 128, ABS_RZ: 255})
    results.row("independent simultaneous triggers", "LT=0.5 RT=1", "ABS_Z/ABS_RZ",
                expected, driver.drive(dict(left_trigger=0.5, right_trigger=1)))

    directions = (
        (("up",), (0, -1)), (("down",), (0, 1)),
        (("left",), (-1, 0)), (("right",), (1, 0)),
        (("up", "left"), (-1, -1)), (("up", "right"), (1, -1)),
        (("down", "left"), (-1, 1)), (("down", "right"), (1, 1)),
        (("left", "right"), (0, 0)),
    )
    for names, hat in directions:
        actual = driver.drive({f"dpad_{name}": 1 for name in names})
        results.row("D-pad", "+".join(names), "ABS_HAT0X/ABS_HAT0Y", list(hat),
                    [actual[ABS_HAT0X], actual[ABS_HAT0Y]])
    driver.drive({})
    drain(device)
    code = BUTTON_CODES[0][1]
    started = time.monotonic_ns()
    driver.output.submit(GamepadState.xbox_one_s({"south": 1}))
    driver.output.submit(GamepadState.xbox_one_s({}))
    submit_gap_ms = (time.monotonic_ns() - started) / 1e6
    driver.output.flush()
    events = drain(device, 0.05)
    edges = [e for e in events if e.type == EV_KEY and e.code == code]
    results.row("edge preservation", "south", code_name(evdev, EV_KEY, code), [1, 0], [e.value for e in edges])
    results.row("back-to-back submissions", "submit duration ms", "monotonic_ns", "< 1 ms", submit_gap_ms,
                status="PASS" if submit_gap_ms < 1 else "FAIL")
    gap_ms = ((edges[1].sec - edges[0].sec) * 1000
              + (edges[1].usec - edges[0].usec) / 1000) if len(edges) == 2 else None
    results.row("edge timing", "kernel timestamp gap ms", "input_event.time", ">= 3.8 ms", gap_ms,
                status="PASS" if gap_ms is not None and gap_ms >= 3.8 else "FAIL")
    results.metadata["edge_timing"] = dict(submit_duration_ms=submit_gap_ms, kernel_gap_ms=gap_ms)


FF_REQUEST_TIMEOUT_S = 35.0  # beyond the kernel's 30 s uinput request timeout
RUMBLE = dict(strong=12345, weak=23456, length_ms=250, delay_ms=10)


class FFConsumer:
    """A force-feedback client in its own process, as a game would be.

    python-evdev's upload_effect/erase_effect hold the GIL during the EVIOCSFF/
    EVIOCRMFF ioctl. Issued from the sink's own process they would starve the
    sink's acknowledgment thread until the kernel's 30 s request timeout.
    """

    def __init__(self, node, command=None):
        self.process = subprocess.Popen(
            command or [sys.executable, "-m", "tests.acceptance.linux_uinput.check", "--ff-child", node],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        try:
            ready = pipe_message(self.process, 10.0, "force-feedback consumer")
            if ready.get("kind") != "ready":
                raise RuntimeError(f"force-feedback consumer did not start: {ready}")
        except BaseException:
            self.close()
            raise
        self.writable = bool(ready.get("writable"))

    def request(self, op, timeout=TIMEOUT_S, **fields):
        self.process.stdin.write(json.dumps(dict(op=op, **fields)) + "\n")
        self.process.stdin.flush()
        reply = pipe_message(self.process, timeout, "force-feedback consumer")
        if reply.get("kind") != op or reply.get("error"):
            raise RuntimeError(f"force-feedback consumer {op}: {reply.get('error', reply)}")
        return reply

    def upload_rumble(self, strong, weak, length_ms, delay_ms):
        return self.request("upload", FF_REQUEST_TIMEOUT_S, strong=strong, weak=weak,
                            length_ms=length_ms, delay_ms=delay_ms)["effect_id"]

    def play(self, effect_id, count):
        self.request("play", effect_id=effect_id, count=count)

    def erase(self, effect_id):
        self.request("erase", FF_REQUEST_TIMEOUT_S, effect_id=effect_id)

    def close(self):
        stop_child(self.process)


def open_ff_consumer(node):
    return FFConsumer(node)


def ff_child(node):
    """Consumer side of the rumble check; touches only the node it is given."""
    import evdev

    device = evdev.InputDevice(node)
    try:
        writable = (fcntl.fcntl(device.fd, fcntl.F_GETFL) & os.O_ACCMODE) == os.O_RDWR
        child_send(dict(kind="ready", writable=writable))
        ff, codes = evdev.ff, evdev.ecodes
        for line in sys.stdin:
            request = json.loads(line)
            op = request.get("op")
            if op == "quit":
                return 0
            try:
                if op == "upload":
                    effect = ff.Effect(codes.FF_RUMBLE, -1, 0, ff.Trigger(0, 0),
                                       ff.Replay(request["length_ms"], request["delay_ms"]),
                                       ff.EffectType(ff_rumble_effect=ff.Rumble(request["strong"], request["weak"])))
                    child_send(dict(kind=op, effect_id=device.upload_effect(effect)))
                elif op == "play":
                    device.write(codes.EV_FF, request["effect_id"], request["count"])
                    child_send(dict(kind=op))
                elif op == "erase":
                    device.erase_effect(request["effect_id"])
                    child_send(dict(kind=op))
                else:
                    child_send(dict(kind=op, error=f"unknown op {op!r}"))
            except OSError as exc:
                child_send(dict(kind=op, error=f"{type(exc).__name__}: {exc}"))
    finally:
        device.close()
    return 0


def rumble_checks(results, sink, node):
    start = len(sink.feedback_log)
    effect_id = None
    try:
        consumer = open_ff_consumer(node)
    except (OSError, RuntimeError, TimeoutError) as exc:
        results.row("rumble lifecycle", "consumer process", "FF_RUMBLE", "consumer ready",
                    f"{type(exc).__name__}: {exc}", status="FAIL")
        return
    try:
        if not consumer.writable:
            results.skip("rumble", "The created event node opened read-only in the consumer; FF requires write access")
            return
        effect_id = consumer.upload_rumble(**RUMBLE)
        wait_until(lambda: any(r["kind"] == "upload" for r in sink.feedback_log[start:]))
        consumer.play(effect_id, 1)
        wait_until(lambda: any(r["kind"] == "play" for r in sink.feedback_log[start:]))
        consumer.play(effect_id, 0)
        wait_until(lambda: any(r["kind"] == "stop" for r in sink.feedback_log[start:]))
        consumer.erase(effect_id)
        wait_until(lambda: any(r["kind"] == "erase" for r in sink.feedback_log[start:]))
    except (OSError, RuntimeError, TimeoutError) as exc:
        results.row("rumble lifecycle", "consumer requests", "FF_RUMBLE", ["upload", "play", "stop", "erase"],
                    f"{type(exc).__name__}: {exc}; sink log: "
                    f"{[r['kind'] for r in sink.feedback_log[start:]]}", status="FAIL")
        return
    finally:
        consumer.close()
    records = list(sink.feedback_log[start:])
    # Erase stops the effect first (ff-core erase_effect: playback(id, 0), then
    # erase), so an explicit stop followed by erase logs two stops.
    results.row("rumble lifecycle", "receive and log only", "FF_RUMBLE",
                ["upload", "play", "stop", "stop", "erase"], [r["kind"] for r in records])
    for kind in ("upload", "play", "stop", "erase"):
        record = next((r for r in records if r["kind"] == kind), {})
        expected = dict(effect_id=effect_id)
        if kind != "erase":
            expected.update(strong_magnitude=RUMBLE["strong"], weak_magnitude=RUMBLE["weak"],
                            length_ms=RUMBLE["length_ms"], delay_ms=RUMBLE["delay_ms"])
        if kind in ("play", "stop"):
            expected["play_count"] = int(kind == "play")
        results.row("rumble fields", kind, "FF_RUMBLE", expected,
                    {key: record.get(key) for key in expected})


def child_send(message):
    print(json.dumps(message), flush=True)


def sdl_child(node, parent_namespace):
    """Called only through unshare; never initialize SDL outside isolation."""
    import tempfile

    try:
        if os.readlink("/proc/self/ns/mnt") == parent_namespace:
            raise RuntimeError("The child did not enter a private mount namespace")
        source_info = os.stat(node)
        if not stat.S_ISCHR(source_info.st_mode):
            raise RuntimeError("The owned event node is not a character device")
        with tempfile.TemporaryDirectory(prefix="xgp-sdl-") as temporary:
            staged = Path(temporary) / "owned-event"
            staged.touch()
            mounts = []
            def mount(*args):
                completed = subprocess.run(["mount", *args], capture_output=True, text=True)
                if completed.returncode:
                    raise RuntimeError(completed.stderr.strip() or f"mount exited {completed.returncode}")
                mounts.append(args[-1])
            try:
                # Preserve the owned node before covering its original directory.
                mount("--bind", node, str(staged))
                mount("-t", "tmpfs", "-o", "size=64k,mode=755", "tmpfs", "/dev/input")
                target = Path("/dev/input") / Path(node).name
                target.touch()
                mount("--bind", str(staged), str(target))
                if os.listdir("/dev/input") != [target.name]:
                    raise RuntimeError("The private /dev/input does not contain exactly our node")
                if os.stat(target).st_rdev != source_info.st_rdev:
                    raise RuntimeError("The private node's major/minor differs from our device")
                os.environ.update(SDL_JOYSTICK_DISABLE_UDEV="1", SDL_JOYSTICK_HIDAPI="0",
                                  SDL_VIDEODRIVER="dummy", SDL_LINUX_JOYSTICK_CLASSIC="0",
                                  SDL_JOYSTICK_DEVICE=str(target), SDL_JOYSTICK_STEAM="0",
                                  SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS="1")
                try:
                    return sdl_read_loop()
                except Exception as exc:
                    child_send(dict(kind="fail", reason=f"Isolated SDL readback failed: {exc}"))
                    return 0
            finally:
                for path in reversed(mounts):
                    subprocess.run(["umount", path], capture_output=True)
    except Exception as exc:
        child_send(dict(kind="skip", reason=f"SDL isolation failed: {exc}"))
        return 0


def sdl_read_loop():
    """Read our isolated SDL controller; never issue rumble or input writes."""
    try:
        import sdl2
    except (ImportError, OSError, RuntimeError) as exc:
        child_send(dict(kind="skip", reason=f"pysdl2 or a loadable SDL2 library is unavailable: {exc}"))
        return 0
    if sdl2.SDL_Init(sdl2.SDL_INIT_JOYSTICK | sdl2.SDL_INIT_GAMECONTROLLER) != 0:
        child_send(dict(kind="skip", reason=f"SDL_Init failed: {sdl2.SDL_GetError()!r}"))
        return 0
    controller = None
    try:
        count = sdl2.SDL_NumJoysticks()
        if count != 1:
            child_send(dict(kind="fail", reason=f"Isolated SDL enumerated {count} joysticks; expected exactly one"))
            return 0
        # SDL names known VID/PIDs itself (045e:028e -> "Xbox 360 Controller"),
        # so identity is the device path and VID/PID inside the private
        # /dev/input that holds only our node; the SDL name is recorded only.
        path_for_index = getattr(sdl2, "SDL_JoystickPathForIndex", None)
        actual = dict(vendor=sdl2.SDL_JoystickGetDeviceVendor(0),
                      product=sdl2.SDL_JoystickGetDeviceProduct(0),
                      path=(path_for_index(0) or b"").decode() if path_for_index else None)
        expected = dict(vendor=DEVICE_IDENTITY.vendor, product=DEVICE_IDENTITY.product,
                        path=os.environ["SDL_JOYSTICK_DEVICE"] if path_for_index else None)
        sdl_name = (sdl2.SDL_JoystickNameForIndex(0) or b"").decode()
        if actual != expected:
            child_send(dict(kind="fail", reason=f"Isolated SDL identity mismatch: {actual!r} (SDL name {sdl_name!r})"))
            return 0
        guid = ctypes.create_string_buffer(33)
        sdl2.SDL_JoystickGetGUIDString(sdl2.SDL_JoystickGetDeviceGUID(0), guid, len(guid))
        is_controller = bool(sdl2.SDL_IsGameController(0))
        if not is_controller:
            child_send(dict(kind="fail", reason=f"SDL_IsGameController is false; GUID={guid.value.decode()}"))
            return 0
        controller = sdl2.SDL_GameControllerOpen(0)
        if not controller:
            child_send(dict(kind="fail", reason=f"SDL_GameControllerOpen failed: {sdl2.SDL_GetError()!r}"))
            return 0
        # PySDL2's public wrapper returns bytes. Its single mapping allocation
        # lives only until this short-lived subprocess exits.
        mapping_bytes = sdl2.SDL_GameControllerMapping(controller)
        mapping = mapping_bytes.decode() if mapping_bytes else None
        version = sdl2.SDL_version()
        sdl2.SDL_GetVersion(ctypes.byref(version))
        child_send(dict(kind="ready", identity=actual, sdl_name=sdl_name, guid=guid.value.decode(),
                        is_game_controller=is_controller, mapping=mapping,
                        version=[version.major, version.minor, version.patch],
                        private_nodes=os.listdir("/dev/input"),
                        namespace=os.readlink("/proc/self/ns/mnt")))
        for line in sys.stdin:
            request = json.loads(line)
            if request["op"] == "quit":
                break
            # Let SDL process the kernel report before taking a snapshot.
            time.sleep(0.02)
            sdl2.SDL_PumpEvents()
            sdl2.SDL_GameControllerUpdate()
            child_send(dict(kind="values", buttons=[int(sdl2.SDL_GameControllerGetButton(controller, i))
                                                    for i in range(15)],
                            axes=[int(sdl2.SDL_GameControllerGetAxis(controller, i)) for i in range(6)]))
        return 0
    finally:
        if controller:
            sdl2.SDL_GameControllerClose(controller)
        sdl2.SDL_Quit()


def pipe_message(process, timeout=5.0, what="isolated SDL child"):
    if not select.select([process.stdout], [], [], timeout)[0]:
        raise TimeoutError(f"Timed out waiting for the {what}")
    line = process.stdout.readline()
    if not line:
        raise RuntimeError(process.stderr.read().strip() or f"{what} exited {process.poll()}")
    return json.loads(line)


def sdl_checks(results, driver, node):
    import shutil

    if not shutil.which("unshare") or not shutil.which("mount") or not shutil.which("umount"):
        results.skip("SDL", "Private mount namespace tools unshare, mount, and umount are required")
        return
    parent_namespace = os.readlink("/proc/self/ns/mnt")
    process = None
    errors = []
    # Try the caller's privileges, then an ephemeral user namespace if allowed.
    for user_flags in ([], ["--user", "--map-root-user"]):
        command = ["unshare", *user_flags, "--mount", "--propagation", "private",
                   sys.executable, "-m", "tests.acceptance.linux_uinput.check",
                   "--sdl-child", node, "--parent-namespace", parent_namespace]
        message = None
        try:
            process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE, text=True, bufsize=1)
            message = pipe_message(process)
            if message["kind"] == "ready":
                break
            if message["kind"] == "fail":
                results.row("SDL isolation/identity", "enumeration", "SDL_NumJoysticks", "one matching joystick",
                            message["reason"], status="FAIL")
                return
            errors.append(message["reason"])
        except (OSError, RuntimeError, TimeoutError) as exc:
            errors.append(str(exc))
        finally:
            if process is not None and (message is None or message.get("kind") != "ready"):
                stop_child(process)
                process = None
    if process is None:
        results.skip("SDL", "; ".join(errors))
        return
    try:
        results.metadata["sdl"] = {key: value for key, value in message.items() if key != "kind"}
        results.row("SDL identity", "vendor/product/path", "SDL_JoystickGetDevice*/PathForIndex",
                    dict(vendor=DEVICE_IDENTITY.vendor, product=DEVICE_IDENTITY.product,
                         path=node if message["identity"].get("path") is not None else None),
                    message["identity"])
        results.row("SDL mapping", "game controller", "SDL_IsGameController", True, message["is_game_controller"])
        results.row("SDL mapping", "GUID", "SDL_JoystickGetGUIDString", "nonempty GUID", message["guid"],
                    status="PASS" if message["guid"] else "FAIL")
        results.row("SDL mapping", "mapping string", "SDL_GameControllerMapping", "nonempty mapping", message["mapping"],
                    status="PASS" if message["mapping"] else "FAIL")
        # SDL2 button enum order; this proves X/Y at the consumer API boundary.
        buttons = ("south", "east", "west", "north", "back", "guide", "start",
                   "left_stick", "right_stick", "left_shoulder", "right_shoulder",
                   "dpad_up", "dpad_down", "dpad_left", "dpad_right")
        cases = [(name, {name: 1}) for name, _ in BUTTON_CODES]
        cases += [(f"{name}={value}", {name: value}) for name, _ in AXES
                  for value in ((0, 0.5, 1) if "trigger" in name else (-1, -0.5, 0, 0.5, 1))]
        cases += [("simultaneous triggers", dict(left_trigger=0.5, right_trigger=1))]
        cases += [("D-pad " + "+".join(names), {f"dpad_{name}": 1 for name in names})
                  for names in (("up",), ("down",), ("left",), ("right",),
                                ("up", "left"), ("up", "right"), ("down", "left"),
                                ("down", "right"), ("left", "right"))]
        cases.append(("neutral", {}))
        for label, values in cases:
            driver.drive(values)
            process.stdin.write(json.dumps(dict(op="read")) + "\n")
            process.stdin.flush()
            actual = pipe_message(process)
            if actual.get("kind") != "values":
                raise RuntimeError(f"Unexpected SDL response: {actual}")
            expected_buttons = [int(values.get(name, 0)) for name in buttons]
            # Opposite D-pad contacts cancel into a neutral hat before SDL.
            for a, b in ((11, 12), (13, 14)):
                if expected_buttons[a] and expected_buttons[b]:
                    expected_buttons[a] = expected_buttons[b] = 0
            expected_axes = [quantize_stick(values.get(name, 0)) for name, _ in AXES[:4]]
            expected_axes += [round(quantize_trigger(values.get(name, 0)) / 255 * 32767)
                              for name, _ in AXES[4:]]
            results.row("SDL buttons", label, "SDL_GameControllerGetButton", expected_buttons, actual["buttons"])
            passed = len(actual["axes"]) == 6 and all(abs(a - e) <= 2 for a, e in zip(actual["axes"], expected_axes))
            results.row("SDL axes", label, "SDL_GameControllerGetAxis (tolerance 2 integer units)",
                        expected_axes, actual["axes"], status="PASS" if passed else "FAIL")
    except Exception as exc:
        results.row("SDL readback", "child", "-", "completed readback", str(exc), status="FAIL")
    finally:
        stop_child(process)
        driver.drive({})
        drain(driver.device)


def stop_child(process):
    if process.poll() is None:
        try:
            process.stdin.write(json.dumps(dict(op="quit")) + "\n")
            process.stdin.flush()
            process.wait(timeout=2)
        except (BrokenPipeError, OSError, subprocess.TimeoutExpired):
            process.kill()
            process.wait()
    for stream in (process.stdin, process.stdout, process.stderr):
        stream.close()


def run_checks():
    results = Results()
    print("check | channel | evdev code name | expected | actual | PASS/FAIL", flush=True)
    reason = prerequisite_reason()
    if reason:
        results.skip("uinput prerequisite", reason)
        return results.document()
    import evdev
    from xbox_gamepad_physics.vdev.linux_uinput import UinputXbox360Sink

    sink = output = device = None
    node = None
    if matching_names(DEVICE_IDENTITY.name):
        results.row("precondition", "device name", "sysfs name", [], matching_names(DEVICE_IDENTITY.name))
        return results.document()
    try:
        sink = UinputXbox360Sink()
        node = sink.device_path
        results.metadata["event_node"] = access_details(node)
        output = VirtualGamepadOutput(sink)
        # The path comes exclusively from our uinput fd, never enumeration.
        device = evdev.InputDevice(node)
        results.metadata["event_clock"] = "evdev default CLOCK_REALTIME; gap uses kernel input_event timestamps"
        identity_checks(results, evdev, device)
        driver = Driver(output, device)
        input_checks(results, evdev, driver)
        rumble_checks(results, sink, node)
        sdl_checks(results, driver, node)
    except Exception as exc:
        results.row("execution", "owned device", "-", "completed checks", f"{type(exc).__name__}: {exc}", status="FAIL")
    finally:
        if device is not None:
            device.close()
        try:
            if output is not None:
                output.close()
        except Exception as exc:
            results.row("close", "output", "-", "clean close", str(exc), status="FAIL")
        finally:
            if sink is not None:
                sink.close()
        if node is not None:
            wait_until(lambda: not os.path.exists(node) and not matching_names(DEVICE_IDENTITY.name))
            results.row("teardown", "owned event node", "path exists", False, os.path.exists(node))
            results.row("teardown", "device name", "/sys/class/input/input*/name", [], matching_names(DEVICE_IDENTITY.name))
    return results.document()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", type=Path, help="Write all rows, metadata, and counts as JSON")
    parser.add_argument("--sdl-child", help=argparse.SUPPRESS)
    parser.add_argument("--ff-child", help=argparse.SUPPRESS)
    parser.add_argument("--parent-namespace", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.sdl_child:
        return sdl_child(args.sdl_child, args.parent_namespace)
    if args.ff_child:
        return ff_child(args.ff_child)
    document = run_checks()
    if args.json:
        args.json.write_text(json.dumps(document, indent=2) + "\n")
    print("Summary: " + ", ".join(f"{value} {key}" for key, value in document["summary"].items()), flush=True)
    return int(document["summary"]["FAIL"] > 0)


if __name__ == "__main__":
    raise SystemExit(main())
