"""Python host library for the G6 arena controller over USB serial.

```python
from arena_interface import Device

with Device.open() as dev:
    print(dev.firmware_version)
```
"""

from .arena import PRESETS, Arena
from .device import (
    IO,
    Device,
    Diagnostics,
    PanelCheck,
    PanelFirmware,
    PatternEntry,
    PatternLibrary,
)
from .discovery import PortInfo, find_ports
from .errors import (
    CommandError,
    DeviceDisconnected,
    DeviceError,
    DeviceNotFound,
    DeviceTimeout,
    PerformanceWarning,
    ProtocolError,
    UnsupportedCommand,
)
from .messages import (
    ActiveRows,
    AnalogInputs,
    ControllerInfo,
    CrashReport,
    DioPort,
    FirmwareImageInfo,
    FirmwareRecord,
    FirmwareVersion,
    FramePosition,
    Health,
    HealthLoad,
    MetronomeStatus,
    OperatingModeStatus,
    PatternInfo,
    PowerInputStatus,
    PowerSource,
    SdInfo,
)
from .pattern import Pattern
from .playback import LatePolicy, Pacer, Playback, PlaybackReport, Tick
from .protocol import (
    AoLutMode,
    AoMode,
    ArenaState,
    Capability,
    DioRole,
    ErrorCode,
    Feature,
    FirmwareFlag,
    GrayLevel,
    OperatingMode,
    PanelDisplayMode,
    PdState,
    RowsSource,
    TrialMode,
)
from .streaming import EventStream, Sample, Sampler, Telemetry, TelemetryEvent
from .telemetry import (
    CommandRecord,
    FrameRecord,
    StateKind,
    StateRecord,
    TelemetryBlock,
    UnknownRecord,
)

__all__ = [
    "PerformanceWarning",
    "Tick",
    "PlaybackReport",
    "Playback",
    "Pacer",
    "LatePolicy",
    "IO",
    "PRESETS",
    "ActiveRows",
    "AnalogInputs",
    "AoLutMode",
    "AoMode",
    "Arena",
    "ArenaState",
    "Capability",
    "CommandError",
    "CommandRecord",
    "ControllerInfo",
    "CrashReport",
    "Device",
    "DeviceDisconnected",
    "DeviceError",
    "DeviceNotFound",
    "DeviceTimeout",
    "Diagnostics",
    "DioPort",
    "DioRole",
    "EventStream",
    "ErrorCode",
    "Feature",
    "FirmwareFlag",
    "FirmwareImageInfo",
    "FirmwareRecord",
    "FirmwareVersion",
    "FramePosition",
    "FrameRecord",
    "GrayLevel",
    "Health",
    "HealthLoad",
    "MetronomeStatus",
    "PanelCheck",
    "OperatingMode",
    "OperatingModeStatus",
    "PanelDisplayMode",
    "PanelFirmware",
    "PatternEntry",
    "PatternInfo",
    "Pattern",
    "PatternLibrary",
    "PdState",
    "PortInfo",
    "PowerInputStatus",
    "PowerSource",
    "RowsSource",
    "Sample",
    "Sampler",
    "ProtocolError",
    "SdInfo",
    "StateKind",
    "StateRecord",
    "TelemetryBlock",
    "Telemetry",
    "TelemetryEvent",
    "TrialMode",
    "UnknownRecord",
    "UnsupportedCommand",
    "find_ports",
]

__version__ = "0.1.0"
