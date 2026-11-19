"""Run a short synthetic v2 signal script, optionally without a device backend."""

from __future__ import annotations

import argparse
import math
import time

from xbox_gamepad_physics.state import GamepadState
from xbox_gamepad_physics.vdev import BUTTON_CODES, VirtualGamepadOutput, Xbox360Report


class PrintingSink:
    """Display reports without creating or accessing any input device."""

    def emit(self, report: Xbox360Report) -> None:
        print(f"keys={report.keys} abs={report.abs} dpad_conflicts={report.dpad_conflicts}")

    def close(self) -> None:
        print("Sink closed.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="print reports without a platform backend")
    args = parser.parse_args()
    if args.dry_run:
        sink = PrintingSink()
    else:
        from xbox_gamepad_physics.vdev.linux_uinput import UinputXbox360Sink
        sink = UinputXbox360Sink()

    with VirtualGamepadOutput(sink) as output:
        # Axes remain continuous; all synthetic digital contacts are exactly 0/1.
        for step in range(41):
            phase = 2 * math.pi * step / 40
            output.submit(GamepadState.xbox_one_s({
                "left_x": math.cos(phase), "left_y": math.sin(phase),
                "left_trigger": step / 40, "right_trigger": 1 - step / 40,
            }))
            time.sleep(0.02)
        for name, _ in BUTTON_CODES:
            output.submit(GamepadState.xbox_one_s({name: 1.0}))
            time.sleep(0.04)
            output.submit(GamepadState.xbox_one_s())
            time.sleep(0.04)
        for contacts in (("dpad_up",), ("dpad_up", "dpad_right"), ("dpad_right",),
                         ("dpad_down", "dpad_right"), ("dpad_down",),
                         ("dpad_down", "dpad_left"), ("dpad_left",),
                         ("dpad_up", "dpad_left")):
            output.submit(GamepadState.xbox_one_s(dict.fromkeys(contacts, 1.0)))
            time.sleep(0.04)
            output.submit(GamepadState.xbox_one_s())
            time.sleep(0.04)
    print(f"Output stats: {dict(output.stats)}")


if __name__ == "__main__":
    main()
