"""Optional Linux uinput output; force feedback is received and logged only."""

from __future__ import annotations

from collections import deque
import ctypes
import errno
import logging
import os
import queue
import select
import threading
import time
from typing import Callable, Mapping

from .report import (
    ABS_CODES, ABS_RANGES, BUTTON_CODES, DEVICE_IDENTITY, DeviceIdentity,
    EV_ABS, EV_KEY, NEUTRAL_REPORT, Xbox360Report,
)

_LOG = logging.getLogger("xbox_gamepad_physics.vdev")
_REQUIREMENT = (
    "Requires python-evdev and read+write access to /dev/uinput for this user "
    "(and, for consumers, read access to the created /dev/input/eventN node). "
    "This package never changes system permissions."
)


class UinputUnavailableError(RuntimeError):
    """The optional dependency or required input-node access is unavailable."""


def _owned_uinput_class(evdev):
    """Restrict discovery to our sysname and correct the FF request-ID helpers.

    python-evdev 1.9.3 and 2.0.0 set effect_id instead of request_id in
    begin_upload/begin_erase. Use their native bridge with the actual UAPI
    field, retaining their public end_upload/end_erase acknowledgments.
    """
    class OwnedUInput(evdev.UInput):
        def __init__(self, *args, **kwargs):
            self.fd = -1
            self.device = None
            try:
                super().__init__(*args, **kwargs)
            except BaseException:
                self.close()
                raise

        def _find_device(self, fd):
            return self._find_device_linux(evdev._uinput.get_sysname(fd))

        def _begin(self, request_id, structure, native_name):
            request = structure()
            request.request_id = request_id
            result = getattr(self._errno_dll(), native_name)(self.fd, ctypes.byref(request))
            if result:
                # The native bridge returns ioctl's -1; the cause is in errno.
                code = ctypes.get_errno() or errno.EIO
                raise OSError(code, f"{native_name} failed ({os.strerror(code)})")
            return request

        def _errno_dll(self):
            # python-evdev loads its bridge without use_errno; reload it with it.
            dll = getattr(self, "_ff_dll", None)
            if dll is None:
                name = getattr(self.dll, "_name", None)
                dll = ctypes.CDLL(name, use_errno=True) if name else self.dll
                self._ff_dll = dll
            return dll

        def begin_upload(self, request_id):
            return self._begin(request_id, evdev.ff.UInputUpload, "_uinput_begin_upload")

        def begin_erase(self, request_id):
            return self._begin(request_id, evdev.ff.UInputErase, "_uinput_begin_erase")

    return OwnedUInput


class UinputXbox360Sink:
    """Write packed integers and acknowledge feedback independently of sending.

    Callbacks run on a separate daemon so a slow callback cannot block a
    consumer's FF ioctl. Callback delivery uses a bounded, oldest-drop queue;
    feedback_log remains the authoritative bounded history.
    """

    def __init__(
        self, *, identity: DeviceIdentity = DEVICE_IDENTITY, ff_effects_max: int = 16,
        feedback_callback: Callable[[Mapping[str, object]], None] | None = None,
        feedback_log_size: int = 1024, devnode: str = "/dev/uinput",
    ) -> None:
        if type(ff_effects_max) is not int or ff_effects_max <= 0:
            raise ValueError("ff_effects_max must be a positive integer")
        if type(feedback_log_size) is not int or feedback_log_size <= 0:
            raise ValueError("feedback_log_size must be a positive integer")
        try:
            import evdev
        except ImportError as exc:
            raise UinputUnavailableError(_REQUIREMENT) from exc

        self._evdev = evdev
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._history_lock = threading.Lock()
        self._history: deque[dict[str, object]] = deque(maxlen=feedback_log_size)
        self._callback = feedback_callback
        self._callbacks: queue.Queue = queue.Queue(maxsize=feedback_log_size)
        self._closed = False
        self._effects: dict[int, dict[str, object]] = {}
        capabilities = {
            EV_KEY: [code for _, code in BUTTON_CODES],
            EV_ABS: [
                (code, evdev.AbsInfo(
                    value=0, min=ABS_RANGES[code].minimum, max=ABS_RANGES[code].maximum,
                    fuzz=ABS_RANGES[code].fuzz, flat=ABS_RANGES[code].flat,
                    resolution=ABS_RANGES[code].resolution,
                )) for code in ABS_CODES
            ],
            evdev.ecodes.EV_FF: [evdev.ecodes.FF_RUMBLE],
        }
        ui = None
        try:
            ui = _owned_uinput_class(evdev)(
                capabilities, name=identity.name, bustype=identity.bustype,
                vendor=identity.vendor, product=identity.product, version=identity.version,
                max_effects=ff_effects_max, devnode=devnode,
            )
            if ui.device is None:
                raise OSError("python-evdev did not resolve the created event node")
            self._device_path = str(ui.device.path)
        except (OSError, evdev.UInputError) as exc:
            if ui is not None:
                ui.close()
            raise UinputUnavailableError(f"{exc}. {_REQUIREMENT}") from exc
        self._ui = ui
        self._thread = threading.Thread(
            target=self._feedback_loop, name="xgp-uinput-feedback", daemon=True,
        )
        self._callback_thread = None
        if feedback_callback is not None:
            self._callback_thread = threading.Thread(
                target=self._callback_loop, name="xgp-feedback-callback", daemon=True,
            )
        try:
            self._thread.start()
            if self._callback_thread is not None:
                self._callback_thread.start()
        except BaseException:
            self._stop.set()
            if self._thread.is_alive():
                self._thread.join()
            self._ui.close()
            raise

    @property
    def device_path(self) -> str:
        return self._device_path

    @property
    def feedback_log(self) -> tuple[Mapping[str, object], ...]:
        with self._history_lock:
            return tuple(dict(record) for record in self._history)

    def emit(self, report: Xbox360Report) -> None:
        with self._lock:
            if self._closed:
                raise RuntimeError("uinput sink is closed")
            self._write_report(report)

    def _write_report(self, report: Xbox360Report) -> None:
        for event in report.events():
            self._ui.write(*event)
        self._ui.syn()

    def _record(self, kind: str, **fields: object) -> None:
        record = dict(kind=kind, monotonic_ns=time.monotonic_ns(), **fields)
        with self._history_lock:
            self._history.append(record)
        _LOG.info("uinput feedback %s", record)
        if self._callback is not None:
            try:
                self._callbacks.put_nowait(dict(record))
            except queue.Full:
                try:
                    self._callbacks.get_nowait()
                except queue.Empty:
                    pass
                self._callbacks.put_nowait(dict(record))

    def _callback_loop(self) -> None:
        while not self._stop.is_set():
            try:
                record = self._callbacks.get(timeout=0.05)
            except queue.Empty:
                continue
            try:
                self._callback(record)
            except Exception:
                _LOG.exception("uinput feedback callback failed")

    def _service_feedback(self, event) -> None:
        codes = self._evdev.ecodes
        if event.type == codes.EV_UINPUT and event.code == codes.UI_FF_UPLOAD:
            upload = self._ui.begin_upload(event.value)
            fields = None
            upload.retval = -errno.EINVAL
            try:
                effect = upload.effect
                if effect.type == codes.FF_RUMBLE:
                    rumble = effect.u.ff_rumble_effect
                    fields = dict(
                        effect_id=effect.id, strong_magnitude=rumble.strong_magnitude,
                        weak_magnitude=rumble.weak_magnitude,
                        length_ms=effect.ff_replay.length, delay_ms=effect.ff_replay.delay,
                    )
                    self._effects[effect.id] = fields
                    upload.retval = 0
            finally:
                self._ui.end_upload(upload)
            if fields is not None:
                self._record("upload", **fields)
        elif event.type == codes.EV_UINPUT and event.code == codes.UI_FF_ERASE:
            erase = self._ui.begin_erase(event.value)
            effect_id = erase.effect_id
            erase.retval = 0
            try:
                self._effects.pop(effect_id, None)
            finally:
                self._ui.end_erase(erase)
            self._record("erase", effect_id=effect_id)
        elif event.type == codes.EV_FF:
            if event.code == codes.FF_GAIN:
                self._record("gain", gain=event.value)
            else:
                fields = dict(self._effects.get(event.code, {}))
                fields.update(effect_id=event.code, play_count=event.value)
                self._record("stop" if event.value == 0 else "play", **fields)

    def _feedback_loop(self) -> None:
        while not self._stop.is_set():
            try:
                ready, _, _ = select.select([self._ui.fd], [], [], 0.05)
                events = list(self._ui.read()) if ready else ()
            except BlockingIOError:
                continue
            except (OSError, self._evdev.UInputError):
                if not self._stop.is_set():
                    _LOG.exception("uinput feedback service failed")
                return
            for event in events:
                try:
                    self._service_feedback(event)
                except (OSError, self._evdev.UInputError) as exc:
                    # One request can fail (e.g. the requester already timed
                    # out); keep serving later requests.
                    self._record("error", event_type=event.type, event_code=event.code,
                                 event_value=event.value, error=f"{type(exc).__name__}: {exc}")
                    _LOG.warning("uinput feedback request failed: %s", exc)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            try:
                self._write_report(NEUTRAL_REPORT)
            finally:
                self._stop.set()
                self._thread.join()
                self._ui.close()
        # A user callback may block indefinitely; it never owns the device.
        if self._callback_thread is not None:
            if self._callback_thread is not threading.current_thread():
                self._callback_thread.join(timeout=0.1)

    def __enter__(self) -> UinputXbox360Sink:
        if self._closed:
            raise RuntimeError("uinput sink is closed")
        return self

    def __exit__(self, exc_type: object, exc_value: object, traceback: object) -> None:
        self.close()
