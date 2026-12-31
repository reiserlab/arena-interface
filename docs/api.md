# API reference

Everything below, except the [transport](#transport), the
[strict link](#strict-link) and the
[check of what a request requires](#what-a-request-requires), is importable
from the package itself, e.g.
`from arena_interface import Device, Pattern, TrialMode`.
The modules are listed here only to group the reference by topic.

## Connecting and controlling

::: arena_interface.device
    options:
      members:
        - Device
        - PatternLibrary
        - PatternEntry
        - IO
        - Diagnostics
        - Panels
        - PanelFirmware
        - PanelCheck

::: arena_interface.discovery
    options:
      members:
        - find_ports
        - PortInfo
        - TEENSY_VID
        - TEENSY_PID

## Patterns and arenas

::: arena_interface.pattern
    options:
      members:
        - Pattern
        - Origin

::: arena_interface.arena
    options:
      members:
        - Arena
        - PRESETS

## Host-paced playback

::: arena_interface.playback
    options:
      members:
        - PlaybackReport
        - Playback
        - Pacer
        - Tick
        - LatePolicy

## Streaming

::: arena_interface.streaming
    options:
      members:
        - Telemetry
        - EventStream
        - TelemetryEvent
        - Sampler
        - Sample

::: arena_interface.telemetry
    options:
      members:
        - CommandRecord
        - FrameRecord
        - StateRecord
        - AnalogLogSample
        - UnknownRecord
        - StateKind
        - TelemetryBlock

## Values returned by the device

Several records keep the payload they were decoded from in `raw` (bytes),
for a tool that shows a byte the record has no field for. Each record says
whether `raw` takes part in a comparison. `dataclasses.asdict` gives it, so
write `record.raw.hex()` where the result goes to JSON.

::: arena_interface.messages
    options:
      show_root_heading: false
      members:
        - ControllerInfo
        - FirmwareVersion
        - ActiveRows
        - FramePosition
        - PatternInfo
        - OperatingModeStatus
        - OperatingModeSettings
        - OPERATING_MODES
        - AnalogInputs
        - AnalogRaw
        - AnalogOutStatus
        - AnalogInConfig
        - AnalogSamples
        - AnalogSample
        - AnalogCal
        - AnalogCalChannel
        - AnalogCalSample
        - DioPort
        - Dio34Status
        - Dio34Pwm
        - Health
        - HealthLoad
        - WatchdogStatus
        - WatchdogTimer
        - MetronomeStatus
        - PowerInputStatus
        - PowerSource
        - PanelInventory
        - PanelEntry
        - PanelIdentitySummary
        - PanelIdentity
        - PanelScanSettings
        - PanelTriggerSettings
        - PanelLabel
        - PanelReplyStats
        - PanelReplyCounts
        - PanelTailTable
        - PanelTail
        - PanelTailRecord
        - PanelDiag
        - PanelWrite
        - FirmwareRecord
        - HealthOp
        - IsrId
        - CrashReport
        - crash_fault_name
        - SdInfo
        - FirmwareImageInfo

## What a request requires

For a program that sends requests through its own link (a `Device` checks
by itself): whether a controller has what a request needs, from the replies
the program read. These three are in `arena_interface.messages`, with the
functions that build requests, and not in the package itself.

::: arena_interface.messages
    options:
      show_root_heading: false
      members:
        - lacking
        - meets
        - OPCODE_REQUIRES

## Enumerations and flags

::: arena_interface.protocol
    options:
      show_root_heading: false
      members:
        - TrialMode
        - OperatingMode
        - PanelDisplayMode
        - PanelWriteResult
        - GrayLevel
        - ArenaState
        - DioRole
        - Dio34Mode
        - DioEdge
        - AoMode
        - AnalogCalPoint
        - AnalogCalMethod
        - AoLutMode
        - Capability
        - Feature
        - FirmwareFlag
        - RowsSource
        - PanelScan
        - PanelScanMode
        - PanelStatus
        - PanelInventoryFlag
        - PanelTailFlag
        - PdState
        - ErrorCode

## Transport

The layer under `Device`: one request and its reply at a time, as bytes.
Import these from their modules, e.g.
`from arena_interface.transport import Transport`.

::: arena_interface.transport
    options:
      members:
        - Transport
        - SerialPortLike
        - TraceHook
        - RESYNC_QUIET
        - RESYNC_LIMIT

::: arena_interface.framing
    options:
      members:
        - encode_request
        - check_request
        - Response
        - DiagnosticLine
        - FrameReader
        - MAX_TEXT_LINE

## The command frame

The envelope of the controller link's wire format, version 1. The transport
does not use it yet, and the names are not in the package itself: import
them from the module, `from arena_interface.frame import encode_frame`.

::: arena_interface.frame
    options:
      members:
        - encode_frame
        - Frame
        - Response
        - FrameReader
        - crc16
        - next_request_number
        - FRAME_MARKER
        - MAX_COMMAND_LENGTH
        - MAX_PLAIN_LENGTH
        - MAX_REPLY_LENGTH
        - UNASKED
        - UNASKED_TEXT

## Strict link

For a program that tests a controller: see
[Testing the controller itself](user-guide.md#testing-the-controller-itself).
Import it from its module, `from arena_interface.strict import StrictLink`.

::: arena_interface.strict
    options:
      members:
        - StrictLink
        - RESYNC_QUIET
        - RESYNC_LIMIT
        - MARKER_TIMEOUT
        - PARTIAL_COMMAND_WAIT
        - STREAM_MAX

## Exceptions

::: arena_interface.errors

## Simulated controller

::: arena_interface.testing
