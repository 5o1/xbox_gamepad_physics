"""Pack canonical states into an Xbox 360 compatible evdev report.

The canonical contract follows SDL: left_y/right_y are positive down, as are
our evdev Y axes, so Y passes through without a sign change. Whether the
controller's mechanical sign matches that contract remains unverified
(research H-C1) and is outside this module's scope.

GamepadState validates ranges and unavailable zeros. This boundary requires
v2 digital semantics by value, without gating on the still-v1 layout_id.
It adds no deadzones, thresholds, smoothing, or filtering.
"""

from __future__ import annotations

from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping

from ..errors import StateValidationError
from ..state import BUTTON_NAMES, GamepadState

EV_KEY = 0x01
EV_ABS = 0x03
BTN_SOUTH = 0x130
BTN_EAST = 0x131
BTN_X = 0x133
BTN_Y = 0x134
BTN_TL = 0x136
BTN_TR = 0x137
BTN_SELECT = 0x13A
BTN_START = 0x13B
BTN_MODE = 0x13C
BTN_THUMBL = 0x13D
BTN_THUMBR = 0x13E
ABS_X = 0x00
ABS_Y = 0x01
ABS_Z = 0x02
ABS_RX = 0x03
ABS_RY = 0x04
ABS_RZ = 0x05
ABS_HAT0X = 0x10
ABS_HAT0Y = 0x11


@dataclass(frozen=True, slots=True)
class DeviceIdentity:
    name: str
    bustype: int
    vendor: int
    product: int
    version: int


DEVICE_IDENTITY = DeviceIdentity(
    name="Xbox 360 Compatible Virtual Gamepad (xbox_gamepad_physics)",
    bustype=0x03,
    vendor=0x045E,
    product=0x028E,
    version=0x0110,
)


@dataclass(frozen=True, slots=True)
class AbsRange:
    minimum: int
    maximum: int
    fuzz: int = 0
    flat: int = 0
    resolution: int = 0


BUTTON_CODES: tuple[tuple[str, int], ...] = (
    ("south", BTN_SOUTH),
    ("east", BTN_EAST),
    ("west", BTN_X),
    ("north", BTN_Y),
    ("left_shoulder", BTN_TL),
    ("right_shoulder", BTN_TR),
    ("back", BTN_SELECT),
    ("start", BTN_START),
    ("guide", BTN_MODE),
    ("left_stick", BTN_THUMBL),
    ("right_stick", BTN_THUMBR),
)
ABS_CODES: tuple[int, ...] = (
    ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ, ABS_HAT0X, ABS_HAT0Y,
)
ABS_RANGES: Mapping[int, AbsRange] = MappingProxyType({
    ABS_X: AbsRange(-32768, 32767),
    ABS_Y: AbsRange(-32768, 32767),
    ABS_Z: AbsRange(0, 255),
    ABS_RX: AbsRange(-32768, 32767),
    ABS_RY: AbsRange(-32768, 32767),
    ABS_RZ: AbsRange(0, 255),
    ABS_HAT0X: AbsRange(-1, 1),
    ABS_HAT0Y: AbsRange(-1, 1),
})


def quantize_stick(x: float) -> int:
    """Quantize a range-checked stick with asymmetric slopes, ties to even."""
    return round((32767 if x >= 0 else 32768) * x)


def quantize_trigger(t: float) -> int:
    """Quantize a range-checked trigger to eight bits, ties to even."""
    return round(255 * t)


@dataclass(frozen=True, slots=True)
class Xbox360Report:
    keys: tuple[int, ...]
    abs: tuple[int, ...]
    dpad_conflicts: tuple[str, ...] = ()

    def events(self) -> tuple[tuple[int, int, int], ...]:
        """Return all keys, then all axes; the sink supplies synchronization."""
        return tuple(
            (EV_KEY, code, value)
            for (_, code), value in zip(BUTTON_CODES, self.keys, strict=True)
        ) + tuple(
            (EV_ABS, code, value)
            for code, value in zip(ABS_CODES, self.abs, strict=True)
        )

    def digital(self) -> tuple[int, ...]:
        """Return keys and the two hat axes whose transitions must survive."""
        return self.keys + self.abs[-2:]


NEUTRAL_REPORT = Xbox360Report((0,) * len(BUTTON_CODES), (0,) * len(ABS_CODES))


def same_output(a: Xbox360Report, b: Xbox360Report) -> bool:
    """Compare device output, excluding diagnostic conflict metadata."""
    return a.keys == b.keys and a.abs == b.abs


def pack_state(state: GamepadState) -> Xbox360Report:
    """Validate digital semantics and pack physical values, ignoring task_mask."""
    for name in BUTTON_NAMES[:15]:
        value = state.channel(name)
        if state.is_available(name) and value not in (0.0, 1.0):
            raise StateValidationError(
                f"channel {name!r}={value!r}: the device layer requires v2 "
                "(0/1) digital semantics and never binarizes"
            )
    for name in BUTTON_NAMES[15:]:
        value = state.channel(name)
        if state.is_available(name) and value != 0.0:
            raise StateValidationError(
                f"channel {name!r}={value!r} has no Xbox 360 report slot"
            )

    up, down, left, right = (
        int(state.channel(name))
        for name in ("dpad_up", "dpad_down", "dpad_left", "dpad_right")
    )
    conflicts = tuple(
        axis for axis, conflict in (("x", left == right == 1), ("y", up == down == 1))
        if conflict
    )
    return Xbox360Report(
        keys=tuple(int(state.channel(name)) for name, _ in BUTTON_CODES),
        abs=(
            quantize_stick(state.channel("left_x")),
            quantize_stick(state.channel("left_y")),
            quantize_trigger(state.channel("left_trigger")),
            quantize_stick(state.channel("right_x")),
            quantize_stick(state.channel("right_y")),
            quantize_trigger(state.channel("right_trigger")),
            right - left,
            down - up,
        ),
        dpad_conflicts=conflicts,
    )


__all__ = [
    "EV_KEY", "EV_ABS", "BTN_SOUTH", "BTN_EAST", "BTN_X", "BTN_Y", "BTN_TL",
    "BTN_TR", "BTN_SELECT", "BTN_START", "BTN_MODE", "BTN_THUMBL", "BTN_THUMBR",
    "ABS_X", "ABS_Y", "ABS_Z", "ABS_RX", "ABS_RY", "ABS_RZ", "ABS_HAT0X",
    "ABS_HAT0Y", "DeviceIdentity", "DEVICE_IDENTITY", "AbsRange", "BUTTON_CODES",
    "ABS_CODES", "ABS_RANGES", "Xbox360Report", "NEUTRAL_REPORT",
    "quantize_stick", "quantize_trigger", "same_output", "pack_state",
]
