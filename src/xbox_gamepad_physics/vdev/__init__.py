"""Platform-independent virtual gamepad reports and output scheduling."""

from .report import (
    ABS_CODES, ABS_HAT0X, ABS_HAT0Y, ABS_RANGES, ABS_RX, ABS_RY, ABS_RZ,
    ABS_X, ABS_Y, ABS_Z, AbsRange, BTN_EAST, BTN_MODE, BTN_SELECT, BTN_SOUTH,
    BTN_START, BTN_THUMBL, BTN_THUMBR, BTN_TL, BTN_TR, BTN_X, BTN_Y,
    BUTTON_CODES, DEVICE_IDENTITY, DeviceIdentity, EV_ABS, EV_KEY,
    NEUTRAL_REPORT, Xbox360Report, pack_state, quantize_stick, quantize_trigger,
    same_output,
)
from .output import EdgeQueueOverflow, ReportScheduler, ReportSink, VirtualGamepadOutput
from .report import __all__ as _report_all
from .output import __all__ as _output_all

__all__ = [*_report_all, *_output_all]
