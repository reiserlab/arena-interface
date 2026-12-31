"""Request builders and response decoders for every controller command.

Each command has a builder that validates its arguments and returns a
``Request``: the bytes to send, the opcode
the reply will echo, a suitable timeout, the kind of exchange, and the
capability, firmware flag or feature the device must advertise. Replies are turned
into dataclasses by the ``decode_*`` functions.

Arguments are validated against the ranges the firmware accepts, because
several invalid commands make the firmware show an error glyph and stop the
display rather than just returning an error.
"""

from __future__ import annotations

import datetime
import struct
from collections.abc import Mapping, Sequence
from dataclasses import KW_ONLY, dataclass, field, replace
from enum import Enum, IntEnum
from types import MappingProxyType
from typing import TypeVar

from .errors import CommandError, ProtocolError
from .framing import (
    MAX_BINARY_LENGTH,
    STREAM_FRAME_OPCODE,
    Response,
    check_request,
    encode_request,
)
from .protocol import (
    ANALOG_DEADBAND_MAX_MV,
    ANALOG_LOG_RATES_HZ,
    ANALOG_SAMPLES_MAX,
    DURATION_TICK_S,
    I2C_READ_MAX,
    I2C_WRITE_MAX,
    MAX_AO_LUT_ENTRIES,
    MAX_AO_MV,
    MAX_PATTERN_NAME,
    MAX_TELEMETRY_BYTES,
    PANEL_WINDOW_MAX_NS,
    PANEL_WINDOWS_TOTAL_MAX_NS,
    PATTERN_BLOCK_MAX,
    PWM_DUTY_MAX,
    PWM_PERIOD_MAX_US,
    PWM_PERIOD_MIN_US,
    RANGE_MAX,
    AnalogCalMethod,
    AnalogCalPoint,
    AoLutMode,
    AoMode,
    ArenaState,
    Capability,
    Dio34Mode,
    DioEdge,
    DioRole,
    Feature,
    FirmwareFlag,
    GrayLevel,
    Opcode,
    OperatingMode,
    PanelDisplayMode,
    PanelInventoryFlag,
    PanelScan,
    PanelScanMode,
    PanelStatus,
    PanelTailFlag,
    PanelWriteResult,
    PdState,
    RowsSource,
    TrialMode,
)

_E = TypeVar("_E", bound=IntEnum)

#: Default reply timeout (s) for ordinary commands.
DEFAULT_TIMEOUT = 1.0
#: Timeout (s) for commands that touch many SD files or wait for a transfer.
SD_TIMEOUT = 30.0
#: Timeout (s) for formatting the SD card.
PURGE_TIMEOUT = 180.0
#: Timeout (s) for programming or verifying one panel over SPI ISP.
PANEL_ISP_TIMEOUT = 60.0
#: Timeout (s) for a panel scan: the controller asks every panel before it replies.
PANEL_SCAN_TIMEOUT = 10.0
#: Reply timeout of the reads a host polls while the controller works through
#: the panels (after a start, or a sweep): one step of that work can hold a
#: reply for about 3.4 s.
PANEL_READ_TIMEOUT = 6.0
#: Timeout (s) for a command that writes a setting to panels: the
#: controller sends it, keeps away while the panels write their flash
#: (0.4 s, and 1.5 s more when a panel does not answer) and reads every
#: panel back before it replies.
PANEL_WRITE_TIMEOUT = 10.0
#: Panels in one page of the panel inventory.
INVENTORY_PAGE_PANELS = 32
#: Value of ``ack_seq`` meaning "acknowledge nothing".
TELEMETRY_NO_ACK = 0xFFFFFFFF


class Exchange(Enum):
    """How a request is carried out on the wire."""

    COMMAND = "command"
    """Send a frame, receive one response."""
    BULK_READ = "bulk_read"
    """Send a frame, receive a size header then raw bytes."""
    BULK_WRITE = "bulk_write"
    """Send a header and raw bytes, then receive one response."""


@dataclass(frozen=True)
class FirmwareRecord:
    """A requirement: the GET_FIRMWARE_VERSION record has this version or later.

    A few commands came with a later version of that record and not with a
    feature bit (GET_ACTIVE_ROWS with version 2).
    """

    version: int

    @property
    def name(self) -> str:
        """The requirement in words, like the ``name`` of a flag."""
        return f"version {self.version}"


Requirement = Capability | FirmwareFlag | Feature | FirmwareRecord


@dataclass(frozen=True)
class Request:
    """A command ready to send: its opcode and its arguments.

    The envelope that carries it on the wire is not part of a request:
    ``frame`` asks [`framing`][arena_interface.framing] for it. Everything
    but the opcode is given by name (``Request(opcode, body=...)``): the
    second value used to be the whole frame.

    Attributes:
        opcode: The command, which the reply echoes.
        body: The command's arguments (for a stream frame: the payload; for
            a bulk write: the fields of the header).
        timeout: Seconds to wait for the reply.
        exchange: How the request is carried out.
        data: Raw payload sent after the header of a bulk write.
        requires: Capability, firmware flag, feature or version of the
            firmware version record the device must report.

    Raises:
        ValueError: If the arguments are not ones the command's framing
            carries as one whole request (see
            [`check_request`][arena_interface.framing.check_request]).
    """

    opcode: Opcode
    _: KW_ONLY
    body: bytes = b""
    timeout: float = DEFAULT_TIMEOUT
    exchange: Exchange = Exchange.COMMAND
    data: bytes = field(default=b"", repr=False)
    requires: Requirement | None = None

    def __post_init__(self) -> None:
        """Keep the bytes as given now; refuse what no frame can carry."""
        object.__setattr__(self, "body", bytes(self.body))
        object.__setattr__(self, "data", bytes(self.data))
        check_request(self.opcode, self.body)

    @property
    def frame(self) -> bytes:
        """The bytes to write (for a bulk write: the header only)."""
        return encode_request(self.opcode, self.body)


#: What the PWM commands need. Both bits: firmware older than the brightness
#: range had the two opcodes the other way round (0x92 was the read) under the
#: same PWM bit, and did not turn the outputs off at Stop.
_PWM = Feature.DIO34_PWM | Feature.RANGE

OPCODE_REQUIRES: Mapping[int, Requirement] = MappingProxyType(
    {
        Opcode.STREAM_FRAME: Feature.RANGE,
        Opcode.DISPLAY_PSRAM_INDEX: Feature.PSRAM_RANGE | Feature.RANGE,
        Opcode.SET_OPERATING_MODE: Feature.MODES,
        Opcode.GET_OPERATING_MODE: Feature.MODES,
        Opcode.GET_PATTERN_BLOCK: Feature.PATTERN_BLOCK_READ,
        Opcode.SET_PATTERN_FILE: Feature.RANGE,
        Opcode.SET_AO_MODE: Capability.IO_EXT,
        Opcode.GET_ANALOG_IN: Capability.IO_EXT,
        Opcode.GET_ANALOG_IN_RAW: Capability.AI_CAL,
        Opcode.GET_ANALOG_SAMPLES: Feature.MODES,
        Opcode.SET_ANALOG_IN_CONFIG: Feature.AI_SAMPLER,
        Opcode.GET_ANALOG_IN_CONFIG: Feature.AI_SAMPLER,
        Opcode.GET_ANALOG_CAL: Capability.AI_CAL,
        Opcode.SET_ANALOG_CAL: Capability.AI_CAL,
        Opcode.SET_DIO_ROLE: Capability.IO_EXT,
        Opcode.GET_DIO_ROLE: Capability.IO_EXT,
        Opcode.SET_DIO34: FirmwareFlag.DIO34,
        Opcode.GET_DIO34: FirmwareFlag.DIO34,
        Opcode.SET_DIO34_PWM: _PWM,
        Opcode.GET_DIO34_PWM: _PWM,
        Opcode.GET_I2C_SCAN: Feature.QWIIC,
        Opcode.I2C_TRANSFER: Feature.QWIIC,
        Opcode.GET_FIRMWARE_VERSION: Capability.HEALTH,
        Opcode.GET_HEALTH: Capability.HEALTH,
        Opcode.GET_ACTIVE_ROWS: FirmwareRecord(2),
        Opcode.SET_ACTIVE_ROWS: FirmwareRecord(2),
        Opcode.GET_METRONOME: Feature.MODES,
        Opcode.SET_METRONOME: Feature.MODES,
        Opcode.GET_POWER_INPUT: Feature.POWER_INPUT,
        Opcode.SET_POWER_INPUT: Feature.POWER_INPUT,
        Opcode.GET_CRASHREPORT: FirmwareFlag.CRASH_REPORT,
        Opcode.SET_TELEMETRY: FirmwareFlag.TELEMETRY,
        Opcode.GET_TELEMETRY_BLOCK: FirmwareFlag.TELEMETRY,
        Opcode.GET_SD_INFO: FirmwareFlag.SD_FAST_PATH,
        Opcode.SET_SD_DIAG: FirmwareFlag.SD_DIAG,
        Opcode.PANEL_INVENTORY_SCAN: Feature.PANEL_INVENTORY,
        Opcode.GET_PANEL_INVENTORY: Feature.PANEL_INVENTORY,
        Opcode.GET_PANEL_IDENTITY: Feature.PANEL_IDENTITY,
        Opcode.GET_PANEL_REPLY_STATS: Feature.PANEL_REPLY_CHECK,
        Opcode.SET_PANEL_REPLY_CHECK: Feature.PANEL_REPLY_CHECK,
        Opcode.GET_PANEL_DIAG: Feature.PANEL_DIAG,
        Opcode.GET_PANEL_BANK_WINDOWS: Feature.PANEL_WINDOWS,
        Opcode.SET_PANEL_BANK_WINDOWS: Feature.PANEL_WINDOWS,
        Opcode.SET_PANEL_TRIG_WINDOWS: Feature.PANEL_IDENTITY,
        Opcode.SET_PANEL_INFO: Feature.PANEL_IDENTITY,
        Opcode.GET_PANEL_TAIL: Feature.PANEL_TAIL,
        # No function here builds these three; their feature bits are known.
        0xD7: Feature.PANEL_RAW,
        0xDA: Feature.LED_SCAN,
        0xDB: Feature.LED_SCAN,
    }
)
"""What a controller must report before a command is sent to it, by opcode.

The least that any form of the command requires, as the functions of this
module build it; an ``Opcode`` that is not here
requires nothing. A form with more arguments can require more (``all_on()``
and a trial without a range nothing, with a range the range feature; a panel
scan with an identity sweep the identity feature too), and a requirement
names one kind of thing, so a request built here carries in ``requires``
what its form needs and that can be of another kind than its opcode's (a
calibration commit with a short span: the feature for the span, while the
opcode needs the calibration capability). Use
[`lacking`][arena_interface.messages.lacking], which looks at both, and not
this table or ``requires`` alone.

The keys are opcodes as numbers: three commands that this library has no
function for (0xD7, 0xDA, 0xDB) are here by number.
"""


def _check_whole(request: Request) -> None:
    """Check that a request is carried out the way its command is.

    The arguments are ones a frame carries (a request cannot be made
    otherwise). What is left: ``exchange`` must be the one the command
    has, and the header of an upload must name the size of its data.

    Raises:
        ValueError: If it is not.
    """
    opcode, exchange = request.opcode, request.exchange
    if opcode in (Opcode.SET_PATTERN_FILE, Opcode.SET_FIRMWARE_FILE):
        if not (
            exchange is Exchange.BULK_WRITE
            # The controller reads the low four bytes of the size.
            and 0 < len(request.data) < 2**32
            and int.from_bytes(request.body[-8:], "little") == len(request.data)
        ):
            raise ValueError(
                f"the header of upload 0x{opcode:02x} is not followed by the "
                "data whose size it names"
            )
        return
    download = opcode in (Opcode.GET_PATTERN_FILE, Opcode.GET_SD_ARCHIVE)
    if exchange is not (Exchange.BULK_READ if download else Exchange.COMMAND):
        raise ValueError(f"command 0x{opcode:02x} is not carried as a {exchange.value}")


_OPCODES = frozenset(int(opcode) for opcode in Opcode)


def meets(
    requirement: Requirement | None,
    info: ControllerInfo,
    firmware: FirmwareVersion | None = None,
) -> bool:
    """True if a controller has what a requirement names.

    The rule ``Device.supports`` uses, for a program that keeps the replies
    itself.

    Args:
        requirement: A capability, a feature, a firmware flag, a version of
            the firmware version record, or None (nothing is required).
        info: The decoded GET_CONTROLLER_INFO reply.
        firmware: The decoded GET_FIRMWARE_VERSION reply, or None when the
            controller cannot report one (no health capability): a firmware
            flag and a record version are then not met.
    """
    if requirement is None:
        return True
    if isinstance(requirement, FirmwareRecord):
        return firmware is not None and firmware.version >= requirement.version
    if isinstance(requirement, Capability):
        return requirement in info.capabilities
    if isinstance(requirement, Feature):
        return requirement in info.features
    return firmware is not None and requirement in firmware.flags


def lacking(
    request: Request | bytes,
    info: ControllerInfo,
    firmware: FirmwareVersion | None = None,
) -> Requirement | None:
    """What a controller lacks for a request, or None when it has all of it.

    A controller that gets a command its build lacks shows the error glyph
    and ends a display, so check before sending. Both the request's own
    ``requires`` and [`OPCODE_REQUIRES`][arena_interface.messages.OPCODE_REQUIRES]
    for its opcode are looked at.

    What None does and does not say:

    * A request made by hand, or given as bytes, is checked by its opcode
      alone: that the build has the command, not that it knows this form of
      it. ``bytes([2, 0xFF, 6])`` (all-on with a range) passes on a build
      without the range feature, where ``all_on(6)`` does not. Build the
      request with the functions of this module to have its form checked.
    * It is about the replies given. A controller that reconnected can be
      another build: read its records again.
    * Some writes need more than a feature bit. A calibration write
      (SET_ANALOG_CAL, 0xA6) is safe only when the calibration record
      (GET_ANALOG_CAL, 0xA7: ``get_analog_cal``, ``decode_analog_cal``) has
      the layout this library knows: older builds read the same actions
      differently and can store at once. ``Device`` reads the record first;
      a program with its own link must too.
    * None for bytes, or for a request made by hand, is no leave to send
      whatever the bytes hold: only the opcode was looked at.
    * The size of a stream frame is not held against the controller's
      receive buffer (``Device`` and a strict link do that).

    Args:
        request: A request, or the bytes of one whole request with one
            reply, as ``raw_request_opcode`` takes them (a command or a
            stream frame). A download, an upload and a rename with the
            opcode first are given as a ``Request``.
        info: The decoded GET_CONTROLLER_INFO reply.
        firmware: The decoded GET_FIRMWARE_VERSION reply, if there is one.

    Returns:
        The first requirement that is not met (the opcode's, then the
        request's own), or None.

    Raises:
        ValueError: If the bytes are not one whole request, if the request
            is not carried out the way its command is (an upload without
            its data, a download carried as a command), or if the opcode is
            one this library does not know (it cannot say what the command
            requires: do not send it unchecked).

    Example:
        >>> info = decode_controller_info(bytes([1, 0xE3]))  # no feature list
        >>> lacking(get_refresh_rate(), info) is None
        True
        >>> lacking(bytes([0x01, 0x1E]), info).name
        'MODES'
    """
    if isinstance(request, Request):
        opcode: int = request.opcode
        own = request.requires
        _check_whole(request)
    else:
        opcode, own = raw_request_opcode(bytes(request)), None
    by_opcode = OPCODE_REQUIRES.get(opcode)
    if by_opcode is None and opcode not in _OPCODES:
        raise ValueError(
            f"0x{opcode:02x} is not a command this library knows: it cannot "
            "say what a controller needs for it"
        )
    for requirement in (by_opcode, own):
        if not meets(requirement, info, firmware):
            return requirement
    return None


# -- validation helpers ------------------------------------------------------


def raw_request_opcode(frame: bytes) -> int:
    """The opcode that the reply to a whole request frame echoes.

    For code that sends a request as bytes (``Device.send_raw``, a strict
    link): the bytes must be one whole request with one reply, a command
    ``[length, opcode, parameters...]`` whose length byte is right, or a
    stream frame of the size it names. The parameters are not looked at.

    Raises:
        ValueError: If the bytes are not one whole request with one reply.
    """
    opcode = _whole_frame_opcode(frame)
    if opcode in (Opcode.GET_PATTERN_FILE, Opcode.GET_SD_ARCHIVE):
        raise ValueError(
            f"0x{opcode:02x} is answered with raw bytes after the reply (a "
            "file download)"
        )
    return opcode


def _whole_frame_opcode(frame: bytes) -> int:
    """The opcode of bytes that are one command or one stream frame."""
    if len(frame) < 2:
        raise ValueError("a request has at least two bytes: [length, opcode]")
    first = frame[0]
    if first == STREAM_FRAME_OPCODE:
        size = int.from_bytes(frame[1:3], "little")
        if len(frame) < 3 or len(frame) != 3 + size:
            raise ValueError(
                f"stream frame says {size} payload bytes, has {len(frame) - 3}"
            )
        return STREAM_FRAME_OPCODE
    if not 1 <= first <= MAX_BINARY_LENGTH:
        raise ValueError(
            f"first byte 0x{first:02x} is not a length (1..0x{MAX_BINARY_LENGTH:02x}) "
            "or 0x32 (stream frame); the framing of an upload or a rename "
            "is not carried"
        )
    if len(frame) != first + 1:
        raise ValueError(
            f"length byte says {first} bytes follow, {len(frame) - 1} do; the "
            "controller would take the next command as the missing part"
        )
    opcode = frame[1]
    if opcode in _OWN_FRAMING:
        raise ValueError(
            f"0x{opcode:02x} has its own framing and is no command with a "
            'length byte: the controller would answer "unknown command"'
        )
    return opcode


#: Opcodes that the controller does not know behind a length byte: a stream
#: frame begins with its opcode, and so do the headers of the two uploads.
_OWN_FRAMING = frozenset(
    {STREAM_FRAME_OPCODE, int(Opcode.SET_PATTERN_FILE), int(Opcode.SET_FIRMWARE_FILE)}
)


def _int(value: int, name: str, lo: int, hi: int) -> int:
    if not isinstance(value, int) or isinstance(value, bool):
        raise TypeError(f"{name} must be an int, got {type(value).__name__}")
    if not lo <= value <= hi:
        raise ValueError(f"{name} must be {lo}..{hi}, got {value}")
    return value


def _u8(value: int, name: str, lo: int = 0, hi: int = 0xFF) -> bytes:
    return bytes([_int(value, name, lo, hi)])


def _u16(value: int, name: str, lo: int = 0, hi: int = 0xFFFF) -> bytes:
    return _int(value, name, lo, hi).to_bytes(2, "little")


def _i16(value: int, name: str) -> bytes:
    return _int(value, name, -0x8000, 0x7FFF).to_bytes(2, "little", signed=True)


def _u64(value: int) -> bytes:
    return value.to_bytes(8, "little")


def _cmd(
    opcode: Opcode,
    params: bytes = b"",
    *,
    timeout: float = DEFAULT_TIMEOUT,
    requires: Requirement | None = None,
) -> Request:
    return Request(opcode, body=params, timeout=timeout, requires=requires)


def _enum(cls: type[IntEnum], value: int, name: str) -> IntEnum:
    choices = ", ".join(f"{m.name}={m.value}" for m in cls)
    if isinstance(value, Enum) and not isinstance(value, cls):
        # A member of another enumeration has a number too, but not this meaning.
        raise ValueError(f"{name} must be one of {choices}; got {value!r}")
    if isinstance(value, bool) or not isinstance(value, int):
        # True is 1 and 2.0 is 2 for an enumeration: a mistake, not a choice.
        raise TypeError(
            f"{name} must be a {cls.__name__} or an int, got {type(value).__name__}"
        )
    try:
        return cls(value)
    except ValueError:
        raise ValueError(f"{name} must be one of {choices}; got {value!r}") from None


# -- display control ---------------------------------------------------------


def all_off() -> Request:
    """Blank the arena and stop any display (ALL_OFF)."""
    return _cmd(Opcode.ALL_OFF)


def _range(value: int, name: str = "brightness_range") -> int:
    return _int(value, name, 0, RANGE_MAX)


def all_on(brightness_range: int | None = None) -> Request:
    """Light every pixel (ALL_ON).

    Args:
        brightness_range: Brightness range 0-6 (0 = full brightness, each step
            halves it). The controller keeps it as its all-on range. None
            leaves that range as it is (2, one quarter, after the controller
            starts).
    """
    if brightness_range is None:
        return _cmd(Opcode.ALL_ON)
    return _cmd(
        Opcode.ALL_ON, bytes([_range(brightness_range)]), requires=Feature.RANGE
    )


def stop_display() -> Request:
    """Stop: blank the arena and turn the outputs off (STOP_DISPLAY).

    Firmware with the brightness range (``Feature.RANGE``) also sets Analog
    Out to 0 V, drops its lookup table and drives the programmable digital
    outputs low; older firmware blanks the arena only.
    """
    return _cmd(Opcode.STOP_DISPLAY)


def system_reset() -> Request:
    """Reboot the controller (SYSTEM_RESET); the USB link drops afterwards."""
    return _cmd(Opcode.SYSTEM_RESET)


def trial_params(
    mode: TrialMode | int,
    pattern_id: int,
    *,
    frame_rate: int = 0,
    initial_frame: int = 0,
    gain: int = 0,
    duration: float = 0.0,
    brightness_range: int | None = None,
) -> Request:
    """Start a trial from an SD-card pattern (TRIAL_PARAMS).

    Args:
        mode: Open loop, show frame or closed loop.
        pattern_id: 1-based pattern index on the SD card.
        frame_rate: Frames per second in open loop; negative plays backwards.
        initial_frame: 0-based frame shown first.
        gain: Closed-loop gain, in tenths of frames per second per volt.
        duration: Seconds until the controller stops the trial by itself
            (0 = run until stopped). Resolution 10 ms, maximum 655.35 s.
        brightness_range: Brightness range 0-6 (0 = full brightness, each
            step halves it) for every frame of this trial, or None to use the
            ranges stored in the pattern. On the wire, parameter 11 is the
            range plus one (0 = the stored ranges).

    Returns:
        The request.
    """
    mode = TrialMode(_enum(TrialMode, mode, "mode"))
    if duration < 0:
        raise ValueError(f"duration must be >= 0, got {duration}")
    ticks = round(duration / DURATION_TICK_S)
    params = (
        bytes([mode])
        + _u16(pattern_id, "pattern_id", 1)
        + _i16(frame_rate, "frame_rate")
        + _u16(initial_frame, "initial_frame")
        + _i16(gain, "gain")
        + _u16(ticks, "duration (in 10 ms ticks)")
    )
    if brightness_range is None:
        return _cmd(Opcode.TRIAL_PARAMS, params)
    params += bytes([_range(brightness_range) + 1])
    return _cmd(Opcode.TRIAL_PARAMS, params, requires=Feature.RANGE)


def set_pattern_id(pattern_id: int) -> Request:
    """Open a pattern in show-frame mode at frame 0 (SET_PATTERN_ID)."""
    return _cmd(Opcode.SET_PATTERN_ID, _u16(pattern_id, "pattern_id", 1))


def set_frame_position(index: int) -> Request:
    """Show a 0-based frame of the open pattern (SET_FRAME_POSITION)."""
    return _cmd(Opcode.SET_FRAME_POSITION, _u16(index, "index"))


def get_frame_position() -> Request:
    """Read the current frame index and frame count (GET_FRAME_POSITION)."""
    return _cmd(Opcode.GET_FRAME_POSITION)


def stream_frame(payload: bytes) -> Request:
    """Display a host-supplied frame payload (STREAM_FRAME).

    The payload size must match the arena; the caller checks it. The last
    byte of every panel block is a brightness range, which only firmware with
    the RANGE feature reads as one.
    """
    return Request(Opcode.STREAM_FRAME, body=payload, requires=Feature.RANGE)


def display_psram_index(index: int, brightness_range: int) -> Request:
    """Show a frame stored in the panels' own memory (DISPLAY_PSRAM_INDEX).

    Args:
        index: Frame number in the panels' memory.
        brightness_range: Brightness range 0-6 (0 = full brightness, each step
            halves it).
    """
    params = _u16(index, "index") + bytes([_range(brightness_range)])
    return _cmd(
        Opcode.DISPLAY_PSRAM_INDEX,
        params,
        requires=Feature.PSRAM_RANGE | Feature.RANGE,
    )


def set_refresh_rate(hz: int) -> Request:
    """Set how often the current frame is re-sent to the panels (SET_REFRESH_RATE)."""
    return _cmd(Opcode.SET_REFRESH_RATE, _u16(hz, "hz", 1))


def get_refresh_rate() -> Request:
    """Read the refresh rate in Hz (GET_REFRESH_RATE)."""
    return _cmd(Opcode.GET_REFRESH_RATE)


def set_operating_mode(mode: OperatingMode | int) -> Request:
    """Choose Standard or 2P imaging (SET_OPERATING_MODE).

    The controller takes it only while the display is stopped. The reply is
    the record of [`get_operating_mode`][arena_interface.messages.get_operating_mode].
    """
    mode = _enum(OperatingMode, mode, "mode")
    return _cmd(Opcode.SET_OPERATING_MODE, bytes([mode]), requires=Feature.MODES)


def get_operating_mode() -> Request:
    """Read the operating mode and what it sets (GET_OPERATING_MODE)."""
    return _cmd(Opcode.GET_OPERATING_MODE, requires=Feature.MODES)


def get_frames_sent() -> Request:
    """Read how many frames were pushed to the panels (GET_FRAMES_SENT)."""
    return _cmd(Opcode.GET_FRAMES_SENT)


def reset_frames_sent() -> Request:
    """Zero the frames-sent counter (RESET_FRAMES_SENT)."""
    return _cmd(Opcode.RESET_FRAMES_SENT)


# -- SD card / pattern library -----------------------------------------------


def get_file_count() -> Request:
    """Read the number of patterns on the SD card (GET_FILE_COUNT)."""
    return _cmd(Opcode.GET_FILE_COUNT)


def get_pattern_filename(pattern_id: int) -> Request:
    """Read the file name of a 1-based pattern (GET_PATTERN_FILENAME)."""
    return _cmd(Opcode.GET_PATTERN_FILENAME, _u16(pattern_id, "pattern_id", 1))


def get_pattern_info(pattern_id: int) -> Request:
    """Read a pattern's header metadata (GET_PATTERN_INFO)."""
    return _cmd(
        Opcode.GET_PATTERN_INFO, _u16(pattern_id, "pattern_id", 1), timeout=SD_TIMEOUT
    )


def get_pattern_block(
    index: int, offset: int, length: int = PATTERN_BLOCK_MAX
) -> Request:
    """Read a piece of a file on the SD card (GET_PATTERN_BLOCK).

    One small reply per request, for a whole file read as a series of them.
    The display must be off.

    Args:
        index: Pattern id (the first pattern is 1), or ``MANIFEST_BIN_INDEX``
            or ``MANIFEST_TXT_INDEX`` for the card's manifest files.
        offset: Position in the file of the first byte wanted. The file's
            size gives a reply with the header alone.
        length: Most bytes wanted, up to ``PATTERN_BLOCK_MAX``.
    """
    params = (
        _u16(index, "index", 1)
        + _int(offset, "offset", 0, 0xFFFFFFFF).to_bytes(4, "little")
        + _u8(length, "length", 0, PATTERN_BLOCK_MAX)
    )
    return _cmd(
        Opcode.GET_PATTERN_BLOCK,
        params,
        timeout=SD_TIMEOUT,
        requires=Feature.PATTERN_BLOCK_READ,
    )


def set_pattern_filename(pattern_id: int, name: str) -> Request:
    """Rename a pattern (SET_PATTERN_FILENAME).

    ``pattern_id`` 0 renames (promotes) ``pattern.temp``. Uses opcode-first
    framing so names up to 63 characters fit.
    """
    raw = _pattern_name(name)
    body = _u16(pattern_id, "pattern_id") + bytes([len(raw)]) + raw
    return Request(Opcode.SET_PATTERN_FILENAME, body=body, timeout=SD_TIMEOUT)


def _pattern_name(name: str) -> bytes:
    if not isinstance(name, str):
        raise TypeError(f"name must be a str, got {type(name).__name__}")
    try:
        raw = name.encode("ascii")
    except UnicodeEncodeError:
        raise ValueError(f"pattern names must be ASCII, got {name!r}") from None
    if not 1 <= len(raw) <= MAX_PATTERN_NAME:
        raise ValueError(f"pattern names must be 1..{MAX_PATTERN_NAME} characters")
    if "/" in name or "\\" in name or "\0" in name:
        raise ValueError(f"pattern names cannot contain path separators: {name!r}")
    return raw


def get_pattern_file(pattern_id: int) -> Request:
    """Download a pattern file (GET_PATTERN_FILE); display must be off."""
    return Request(
        Opcode.GET_PATTERN_FILE,
        body=_u16(pattern_id, "pattern_id", 1),
        timeout=SD_TIMEOUT,
        exchange=Exchange.BULK_READ,
    )


def set_pattern_file(pattern_id: int, data: bytes) -> Request:
    """Upload a pattern file (SET_PATTERN_FILE); display must be off.

    Args:
        pattern_id: Pattern to overwrite (1-based), or 0 for ``pattern.temp``.
        data: Complete ``.pat`` file contents. The file stores brightness
            ranges, which firmware without the RANGE feature would play as
            duties, so the upload needs that feature.
    """
    data = bytes(data)
    if not 0 < len(data) < 2**32:
        raise ValueError("pattern data must be 1 byte .. 4 GiB")
    return Request(
        Opcode.SET_PATTERN_FILE,
        body=_u16(pattern_id, "pattern_id") + _u64(len(data)),
        timeout=SD_TIMEOUT,
        exchange=Exchange.BULK_WRITE,
        data=data,
        requires=Feature.RANGE,
    )


def delete_pattern_file(pattern_id: int) -> Request:
    """Delete a pattern; 0 deletes ``pattern.temp`` (DELETE_PATTERN_FILE)."""
    return _cmd(
        Opcode.DELETE_PATTERN_FILE, _u16(pattern_id, "pattern_id"), timeout=SD_TIMEOUT
    )


def purge_memory() -> Request:
    """Format the whole SD card (PURGE_MEMORY); display must be off."""
    return _cmd(Opcode.PURGE_MEMORY, timeout=PURGE_TIMEOUT)


def get_sd_archive() -> Request:
    """Download the SD card contents as a ZIP (GET_SD_ARCHIVE); display must be off."""
    return Request(
        Opcode.GET_SD_ARCHIVE,
        timeout=SD_TIMEOUT,
        exchange=Exchange.BULK_READ,
    )


# -- analog / digital I/O ----------------------------------------------------


def set_ao_voltage(mv: int) -> Request:
    """Set the analog output to 0-5000 mV (SET_AO_VOLTAGE)."""
    return _cmd(Opcode.SET_AO_VOLTAGE, _u16(mv, "mv", 0, MAX_AO_MV))


def get_ao_voltage() -> Request:
    """Read the analog output back from the DAC (GET_AO_VOLTAGE)."""
    return _cmd(Opcode.GET_AO_VOLTAGE)


def set_ao_lut(
    values_mv: list[int] | tuple[int, ...],
    mode: AoLutMode | int = AoLutMode.FRAME_LOCKED,
    step_hz: int = 0,
) -> Request:
    """Load and start an analog-output lookup table (SET_AO_LUT).

    Args:
        values_mv: 1-21 levels in millivolts (0-5000).
        mode: Frame-locked (one entry per frame index) or time-based.
        step_hz: Steps per second for time-based mode (1-1000).
    """
    lut_mode = _enum(AoLutMode, mode, "mode")
    values = list(values_mv)
    if not 1 <= len(values) <= MAX_AO_LUT_ENTRIES:
        raise ValueError(
            f"a lookup table holds 1..{MAX_AO_LUT_ENTRIES} entries, got {len(values)}"
        )
    if lut_mode == AoLutMode.TIME_BASED:
        step = _u16(step_hz, "step_hz", 1, 1000)
    else:
        step = _u16(step_hz, "step_hz")
    params = bytes([lut_mode]) + step + _u16(len(values), "count")
    params += b"".join(
        _u16(v, f"values_mv[{i}]", 0, MAX_AO_MV) for i, v in enumerate(values)
    )
    return _cmd(Opcode.SET_AO_LUT, params)


def set_ao_mode(mode: AoMode | int) -> Request:
    """Choose what drives the analog output (SET_AO_MODE)."""
    return _cmd(
        Opcode.SET_AO_MODE,
        bytes([_enum(AoMode, mode, "mode")]),
        requires=Capability.IO_EXT,
    )


def get_analog_in() -> Request:
    """Read both analog inputs (GET_ANALOG_IN)."""
    return _cmd(Opcode.GET_ANALOG_IN, requires=Capability.IO_EXT)


def get_analog_in_raw() -> Request:
    """Read the converter counts of both analog inputs (GET_ANALOG_IN_RAW)."""
    return _cmd(Opcode.GET_ANALOG_IN_RAW, requires=Capability.AI_CAL)


def get_analog_samples(
    first: int | None = None, count: int = ANALOG_SAMPLES_MAX
) -> Request:
    """Read stored 1 ms samples of the analog inputs (GET_ANALOG_SAMPLES).

    Args:
        first: Number of the first sample wanted; None for the latest
            ``count`` samples.
        count: Most samples in the reply, 1-26.
    """
    start = 0xFFFFFFFF if first is None else _int(first, "first", 0, 0xFFFFFFFE)
    params = start.to_bytes(4, "little") + _u8(count, "count", 1, ANALOG_SAMPLES_MAX)
    return _cmd(Opcode.GET_ANALOG_SAMPLES, params, requires=Feature.MODES)


def set_analog_in_config(ain1: bool, ain2: bool, log_hz: int = 0) -> Request:
    """Choose the analog inputs that are sampled and logged (SET_ANALOG_IN_CONFIG).

    Not stored: in force until the controller restarts. The reply is the
    configuration, as GET_ANALOG_IN_CONFIG gives it. Refused during a
    closed-loop trial. A command with an active input starts a new run:
    the controller drops the log samples it has not written yet and starts
    its counters at 0, also when the command changes nothing.

    Args:
        ain1: Analog In 1 is active.
        ain2: Analog In 2 is active.
        log_hz: How often the mean of each active input goes to the
            telemetry log: 0 (not logged), 10, 50, 100, 250 or 500 a second.
            Logging needs an active input.
    """
    for name, active in (("ain1", ain1), ("ain2", ain2)):
        if active not in (False, True):  # "False" is a mistake, not a choice
            raise TypeError(f"{name} must be True or False, got {active!r}")
    mask = (0x01 if ain1 else 0) | (0x02 if ain2 else 0)
    if type(log_hz) is not int or log_hz not in ANALOG_LOG_RATES_HZ:
        rates = ", ".join(str(hz) for hz in ANALOG_LOG_RATES_HZ)
        raise ValueError(f"log_hz must be one of {rates}, got {log_hz!r}")
    if log_hz and not mask:
        raise ValueError("logging needs an active input")
    return _cmd(
        Opcode.SET_ANALOG_IN_CONFIG,
        bytes([mask]) + log_hz.to_bytes(2, "little"),
        requires=Feature.AI_SAMPLER,
    )


def get_analog_in_config() -> Request:
    """Read which analog inputs are sampled and logged (GET_ANALOG_IN_CONFIG)."""
    return _cmd(Opcode.GET_ANALOG_IN_CONFIG, requires=Feature.AI_SAMPLER)


def get_analog_cal() -> Request:
    """Read the stored calibration of the analog inputs (GET_ANALOG_CAL)."""
    return _cmd(Opcode.GET_ANALOG_CAL, requires=Capability.AI_CAL)


def _cal(
    channel: int,
    action: int,
    args: bytes = b"",
    *,
    timeout: float = DEFAULT_TIMEOUT,
    requires: Requirement = Capability.AI_CAL,
) -> Request:
    params = _u8(channel, "channel", 1, 2) + bytes([action]) + args
    return _cmd(Opcode.SET_ANALOG_CAL, params, timeout=timeout, requires=requires)


def sample_analog_cal(
    channel: int, point: AnalogCalPoint | int, applied_mv: int
) -> Request:
    """Take one point of an analog input's calibration (SET_ANALOG_CAL).

    The controller reads the input for 200 ms and holds the mean together
    with the voltage given here. Nothing is stored before the commit. A new
    sample of a point replaces the held one. A sample that fails while the
    controller reads the input (the input at an end of the converter's
    range) leaves no point held; a request refused before that (a display
    runs) leaves the held point. The reply gives what the converter read.

    Args:
        channel: Analog In 1 or 2.
        point: Point A or B.
        applied_mv: The voltage on the input now, in millivolts (-10000 to
            10000): what a meter reads, or what Analog Out is set to.
    """
    which = _enum(AnalogCalPoint, point, "point")
    millivolts = _int(applied_mv, "applied_mv", -10000, 10000)
    return _cal(channel, which, millivolts.to_bytes(2, "little", signed=True))


def set_analog_deadband(channel: int, deadband_mv: int) -> Request:
    """Set an input's deadband around 0 V (SET_ANALOG_CAL).

    Closed-loop control reads an input inside the band as 0. It uses the
    deadband of Analog In 1, also when it follows the difference of the two
    inputs; the deadband of Analog In 2 is stored and not used.

    Stored at once, with or without calibration points. The reply is the
    calibration record, as GET_ANALOG_CAL gives it. Refused while a display
    runs.

    Args:
        channel: Analog In 1 or 2.
        deadband_mv: Half width of the band in millivolts, 0-2000.
    """
    band = _u16(deadband_mv, "deadband_mv", 0, ANALOG_DEADBAND_MAX_MV)
    return _cal(channel, 2, band, timeout=SD_TIMEOUT)


def commit_analog_cal(
    channel: int,
    *,
    unix_time: int = 0,
    method: AnalogCalMethod | int = AnalogCalMethod.DRIVEN,
) -> Request:
    """Check the two held points of an input and store them (SET_ANALOG_CAL).

    The controller refuses a pair that is too close together, or whose gain
    or zero is far from the circuit's nominal values; the stored calibration
    then stays in force. The reply is the calibration record, as
    GET_ANALOG_CAL gives it. Refused while a display runs.

    A commit replaces the stored points of the input, whatever made them;
    the controller keeps no history.

    Args:
        channel: Analog In 1 or 2.
        unix_time: When the calibration was taken (seconds since 1970);
            0 for no time.
        method: How the points were taken. It sets the limits of the check
            and is stored with the points. A method other than DRIVEN needs
            firmware with ``Feature.AI_CAL_SHORT_SPAN``.
    """
    how = _enum(AnalogCalMethod, method, "method")
    args = _int(unix_time, "unix_time", 0, 0xFFFFFFFF).to_bytes(4, "little")
    if how is AnalogCalMethod.DRIVEN:  # the default of a commit without the byte
        return _cal(channel, 3, args, timeout=SD_TIMEOUT)
    return _cal(
        channel,
        3,
        args + bytes([how]),
        timeout=SD_TIMEOUT,
        requires=Feature.AI_CAL_SHORT_SPAN,
    )


def discard_analog_cal(channel: int) -> Request:
    """Forget the held points of an input (SET_ANALOG_CAL).

    The stored calibration stays. The reply is the calibration record.
    Refused while a display runs.
    """
    return _cal(channel, 4)


def clear_analog_cal(channel: int) -> Request:
    """Erase the stored calibration points of an input (SET_ANALOG_CAL).

    The input then reads with the circuit's nominal values. The deadband
    stays; held points are forgotten. The reply is the calibration record.
    Refused while a display runs.
    """
    return _cal(channel, 0xFF, timeout=SD_TIMEOUT)


def set_digital_out(channel: int, high: bool) -> Request:
    """Drive a Digital IO BNC high or low (SET_DIGITAL_OUT).

    Channels 3 and 4 exist on boards with Digital IO 3 and 4 and must be
    outputs (SET_DIO34 mode 1).
    """
    number = _int(channel, "channel", 1, 4)
    if high not in (False, True):  # "False" or 5 is a mistake, not a level
        raise TypeError(f"high must be True or False, got {high!r}")
    return _cmd(
        Opcode.SET_DIGITAL_OUT,
        bytes([number, bool(high)]),
        requires=FirmwareFlag.DIO34 if number > 2 else None,
    )


def get_digital_out() -> Request:
    """Read the level of both Digital IO pins (GET_DIGITAL_OUT)."""
    return _cmd(Opcode.GET_DIGITAL_OUT)


def set_dio_role(port: int, role: DioRole | int) -> Request:
    """Configure a Digital IO port's role (SET_DIO_ROLE)."""
    params = _u8(port, "port", 1, 2) + bytes([_enum(DioRole, role, "role")])
    return _cmd(Opcode.SET_DIO_ROLE, params, requires=Capability.IO_EXT)


def get_dio_role() -> Request:
    """Read both Digital IO roles and levels (GET_DIO_ROLE)."""
    return _cmd(Opcode.GET_DIO_ROLE, requires=Capability.IO_EXT)


def set_dio34(
    mode: Dio34Mode | int,
    edges3: DioEdge | int = DioEdge.OFF,
    edges4: DioEdge | int = DioEdge.OFF,
) -> Request:
    """Set the direction of Digital IO 3 and 4 (SET_DIO34).

    Args:
        mode: Both ports are inputs or both are outputs.
        edges3: Edges of port 3 that are recorded in the telemetry (inputs
            only).
        edges4: The same for port 4.
    """
    direction = _enum(Dio34Mode, mode, "mode")
    edges = _enum(DioEdge, edges3, "edges3") | _enum(DioEdge, edges4, "edges4") << 2
    if direction == Dio34Mode.OUTPUTS and edges:
        raise ValueError("edges are recorded on inputs only")
    return _cmd(
        Opcode.SET_DIO34, bytes([direction, edges]), requires=FirmwareFlag.DIO34
    )


def get_dio34() -> Request:
    """Read the direction and levels of Digital IO 3 and 4 (GET_DIO34)."""
    return _cmd(Opcode.GET_DIO34, requires=FirmwareFlag.DIO34)


def _pwm_duty(channel: int, duty: int) -> bytes:
    return _u8(channel, "channel", 3, 4) + _u16(duty, "duty", 0, PWM_DUTY_MAX)


def _pwm_period(period_us: int) -> bytes:
    period = _int(period_us, "period_us", PWM_PERIOD_MIN_US, PWM_PERIOD_MAX_US)
    return period.to_bytes(4, "little")


def set_dio34_pwm(
    channel: int | None = None, duty: int | None = None, period_us: int | None = None
) -> Request:
    """Set the PWM of Digital IO 3 and 4 (SET_DIO34_PWM).

    The duty of one port, the period of both, or both in one step.

    Args:
        channel: Port 3 or 4, with ``duty``.
        duty: Time high in thousandths of the period, 0-1000.
        period_us: Period of both ports in microseconds, 100-1000000.
    """
    if (channel is None) != (duty is None):
        raise ValueError("give channel and duty together")
    if channel is None and period_us is None:
        raise ValueError("give a channel and duty, a period, or both")
    params = b""
    if channel is not None and duty is not None:
        params += _pwm_duty(channel, duty)
    if period_us is not None:
        params += _pwm_period(period_us)
    return _cmd(Opcode.SET_DIO34_PWM, params, requires=_PWM)


def set_dio34_pwm_timeout(seconds: int) -> Request:
    """Set the host timeout of the PWM in seconds, 0 = none (SET_DIO34_PWM)."""
    return _cmd(Opcode.SET_DIO34_PWM, _u8(seconds, "seconds"), requires=_PWM)


def get_dio34_pwm() -> Request:
    """Read the PWM state of Digital IO 3 and 4 (GET_DIO34_PWM)."""
    return _cmd(Opcode.GET_DIO34_PWM, requires=_PWM)


#: The I2C scan answers when it ends: at most 0.5 s, plus the link.
I2C_SCAN_TIMEOUT = 2.0
#: Seconds to wait for the reply to an I2C transfer. The transfer itself ends
#: within 50 ms, but the reply waits for the controller's main loop, which a
#: read of the panels can hold for seconds. A reply that came after the
#: timeout would be taken for the reply to the next transfer.
I2C_TRANSFER_TIMEOUT = PANEL_READ_TIMEOUT


def get_i2c_scan() -> Request:
    """Look for devices on the board's I2C jack (GET_I2C_SCAN)."""
    return _cmd(Opcode.GET_I2C_SCAN, timeout=I2C_SCAN_TIMEOUT, requires=Feature.QWIIC)


def i2c_transfer(address: int, write: bytes = b"", read: int = 0) -> Request:
    """Write to a device on the board's I2C jack, then read from it (I2C_TRANSFER).

    The bytes are written first; the read follows under a repeated start,
    with no stop between, as a read of a register needs. Nothing to write
    is a plain read, nothing to read a plain write, neither asks only
    whether the address answers.

    Args:
        address: 7-bit address of the device, 0-127.
        write: Bytes to write, at most ``I2C_WRITE_MAX``.
        read: Number of bytes to read after that, at most ``I2C_READ_MAX``.
    """
    # bytes(15) is 15 zero bytes: a register number given as an int would
    # write those to the device.
    if not isinstance(write, (bytes, bytearray, memoryview)):
        raise TypeError(
            f"write must be bytes (bytes([0x0F]) for register 0x0F), got {write!r}"
        )
    size = memoryview(write).nbytes
    if size > I2C_WRITE_MAX:
        raise ValueError(f"at most {I2C_WRITE_MAX} bytes are written, got {size}")
    data = bytes(write)
    params = (
        _u8(address, "address", 0, 0x7F)
        + bytes([len(data)])
        + data
        + _u8(read, "read", 0, I2C_READ_MAX)
    )
    return _cmd(
        Opcode.I2C_TRANSFER,
        params,
        timeout=I2C_TRANSFER_TIMEOUT,
        requires=Feature.QWIIC,
    )


# -- identity, health and diagnostics ---------------------------------------


def get_controller_info() -> Request:
    """Read protocol version, capabilities and MAC (GET_CONTROLLER_INFO)."""
    return _cmd(Opcode.GET_CONTROLLER_INFO)


def get_firmware_version() -> Request:
    """Read the firmware build identity (GET_FIRMWARE_VERSION)."""
    return _cmd(Opcode.GET_FIRMWARE_VERSION, requires=Capability.HEALTH)


def get_health() -> Request:
    """Read controller health counters (GET_HEALTH)."""
    return _cmd(Opcode.GET_HEALTH, requires=Capability.HEALTH)


def get_active_rows() -> Request:
    """Read how many panel rows the controller drives (GET_ACTIVE_ROWS)."""
    return _cmd(Opcode.GET_ACTIVE_ROWS, requires=FirmwareRecord(2))


def set_active_rows(rows: int) -> Request:
    """Store how many panel rows the controller drives (SET_ACTIVE_ROWS).

    The setting is stored in the controller and stays over a restart. The
    display must be stopped. The reply is as for GET_ACTIVE_ROWS.

    Args:
        rows: Panel rows to drive, 1 up to the rows of the build. 0 erases
            the stored setting: every row of the build.
    """
    return _cmd(
        Opcode.SET_ACTIVE_ROWS, _u8(rows, "rows", 0), requires=FirmwareRecord(2)
    )


def get_metronome() -> Request:
    """Read the counters of the send clock (GET_METRONOME)."""
    return _cmd(Opcode.GET_METRONOME, requires=Feature.MODES)


def set_metronome(*, clear: bool = True) -> Request:
    """Clear the counters of the send clock (SET_METRONOME).

    Args:
        clear: Clear the counters. False changes nothing and reads them.
    """
    return _cmd(Opcode.SET_METRONOME, bytes([bool(clear)]), requires=Feature.MODES)


def get_power_input() -> Request:
    """Read the state of the USB-C power input (GET_POWER_INPUT)."""
    return _cmd(Opcode.GET_POWER_INPUT, requires=Feature.POWER_INPUT)


#: Byte that confirms the two SET_POWER_INPUT actions that can cut the power.
POWER_INPUT_CONFIRM = 0xA5


def start_power_delivery(max_ma: int = 5000) -> Request:
    """Start Power Delivery on the USB-C power input (SET_POWER_INPUT, action 1).

    The controller asks the source for its 5 V supply with up to ``max_ma``.
    Refused while a Power Delivery session runs. The reply is the status,
    as GET_POWER_INPUT gives it.

    Args:
        max_ma: Most current to ask for, 100 to 5000 mA.
    """
    return _cmd(
        Opcode.SET_POWER_INPUT,
        b"\x01" + _u16(max_ma, "max_ma", 100, 5000),
        requires=Feature.POWER_INPUT,
    )


def stop_power_delivery(*, force: bool = False) -> Request:
    """Stop Power Delivery on the USB-C power input (SET_POWER_INPUT, action 0).

    Back to the state after power-up: the source's default power. Once the
    source has sent its offers, the controller refuses unless forced: a
    source in a session that gets no answers may cut the power.

    Args:
        force: Stop also during a session.
    """
    if not isinstance(force, bool):  # 1 is not a confirmation
        raise TypeError(f"force must be True or False, got {force!r}")
    confirm = bytes([POWER_INPUT_CONFIRM]) if force else b""
    return _cmd(Opcode.SET_POWER_INPUT, b"\x00" + confirm, requires=Feature.POWER_INPUT)


def request_power_source(position: int, ma: int) -> Request:
    """Ask the USB-C source for one of its offers (SET_POWER_INPUT, action 2).

    Args:
        position: Position of the offer, 1 for the first of
            ``PowerInputStatus.sources``. The controller takes only a fixed
            supply of about 5 V.
        ma: Current to ask for, 100 to 5000 mA (at most what the offer has).
    """
    return _cmd(
        Opcode.SET_POWER_INPUT,
        b"\x02" + _u8(position, "position", 1, 7) + _u16(ma, "ma", 100, 5000),
        requires=Feature.POWER_INPUT,
    )


def power_hard_reset() -> Request:
    """Send a Power Delivery hard reset (SET_POWER_INPUT, action 3).

    The source switches its power off and on: an arena that runs on the
    USB-C power input restarts.
    """
    return _cmd(
        Opcode.SET_POWER_INPUT,
        bytes([0x03, POWER_INPUT_CONFIRM]),
        requires=Feature.POWER_INPUT,
    )


def get_crash_report() -> Request:
    """Read the last recorded CPU fault (GET_CRASHREPORT)."""
    return _cmd(Opcode.GET_CRASHREPORT, requires=FirmwareFlag.CRASH_REPORT)


def set_telemetry(
    events: bool = True, *, synthetic: bool = False, synthetic_rate: int | None = None
) -> Request:
    """Configure the telemetry ring (SET_TELEMETRY).

    The watchdog control bits are never set.

    Args:
        events: Record commands, frame changes and state changes.
        synthetic: Run the synthetic test producer.
        synthetic_rate: Records per second for the synthetic producer, or
            None to keep the current rate.
    """
    flags = (0x01 if events else 0) | (0x80 if synthetic else 0)
    params = bytes([flags])
    if synthetic_rate is not None:
        params += _u16(synthetic_rate, "synthetic_rate")
    return _cmd(Opcode.SET_TELEMETRY, params, requires=FirmwareFlag.TELEMETRY)


def get_telemetry_block(
    ack_seq: int | None = None, max_bytes: int = MAX_TELEMETRY_BYTES
) -> Request:
    """Acknowledge stored records and fetch the next block (GET_TELEMETRY_BLOCK).

    Args:
        ack_seq: Highest record sequence number already stored by the host,
            or None to acknowledge nothing.
        max_bytes: Cap on record bytes returned (the firmware caps at 178).
    """
    ack = (
        TELEMETRY_NO_ACK if ack_seq is None else _int(ack_seq, "ack_seq", 0, 2**32 - 1)
    )
    params = ack.to_bytes(4, "little") + _u16(max_bytes, "max_bytes") + b"\x00"
    return _cmd(Opcode.GET_TELEMETRY_BLOCK, params, requires=FirmwareFlag.TELEMETRY)


def get_sd_info() -> Request:
    """Read SD card identity and geometry (GET_SD_INFO)."""
    return _cmd(Opcode.GET_SD_INFO, requires=FirmwareFlag.SD_FAST_PATH)


def set_sd_diag(
    *, legacy_seek: bool = False, no_same_index_skip: bool = False
) -> Request:
    """Set the SD bench switches (SET_SD_DIAG)."""
    flags = (0x01 if legacy_seek else 0) | (0x02 if no_same_index_skip else 0)
    return _cmd(Opcode.SET_SD_DIAG, bytes([flags]), requires=FirmwareFlag.SD_DIAG)


def set_diag_output(on: bool) -> Request:
    """Turn debug text output on or off (SET_DIAG_OUTPUT); debug builds only."""
    return _cmd(Opcode.SET_DIAG_OUTPUT, bytes([bool(on)]))


def get_diag_output() -> Request:
    """Read whether debug text output is on (GET_DIAG_OUTPUT)."""
    return _cmd(Opcode.GET_DIAG_OUTPUT)


def set_spi_clock(mhz: int) -> Request:
    """Set the panel SPI clock, 1-30 MHz (SET_SPI_CLOCK)."""
    return _cmd(Opcode.SET_SPI_CLOCK, _u16(mhz, "mhz", 1, 30))


def get_spi_clock() -> Request:
    """Read the panel SPI clock in MHz (GET_SPI_CLOCK)."""
    return _cmd(Opcode.GET_SPI_CLOCK)


def get_ethernet_ip_address() -> Request:
    """Read the Ethernet IP address (GET_ETHERNET_IP_ADDRESS)."""
    return _cmd(Opcode.GET_ETHERNET_IP_ADDRESS)


# -- panel firmware ----------------------------------------------------------


def set_firmware_file(data: bytes) -> Request:
    """Upload a panel firmware image to the SD card (SET_FIRMWARE_FILE)."""
    data = bytes(data)
    if not 0 < len(data) < 2**32:
        raise ValueError("firmware image must be 1 byte .. 4 GiB")
    return Request(
        Opcode.SET_FIRMWARE_FILE,
        body=_u64(len(data)),
        timeout=SD_TIMEOUT,
        exchange=Exchange.BULK_WRITE,
        data=data,
    )


def get_firmware_info() -> Request:
    """Read the footer of the stored panel firmware image (GET_FIRMWARE_INFO)."""
    return _cmd(Opcode.GET_FIRMWARE_INFO, timeout=SD_TIMEOUT)


def program_panel(panel_number: int) -> Request:
    """Flash one panel (1-based) from the stored image (PROGRAM_PANEL)."""
    return _cmd(
        Opcode.PROGRAM_PANEL,
        _u8(panel_number, "panel_number", 1),
        timeout=PANEL_ISP_TIMEOUT,
    )


def verify_panel(panel_number: int) -> Request:
    """Compare one panel's firmware with the stored image (VERIFY_PANEL)."""
    return _cmd(
        Opcode.VERIFY_PANEL,
        _u8(panel_number, "panel_number", 1),
        timeout=PANEL_ISP_TIMEOUT,
    )


# -- the panels as a fleet ---------------------------------------------------


def panel_inventory_scan(action: PanelScan | int = PanelScan.PRESENCE) -> Request:
    """Look for the panels again (PANEL_INVENTORY_SCAN).

    The display must be stopped. The reply is the first page of the panel
    inventory.

    Args:
        action: What follows the presence scan: nothing, a firmware
            fingerprint of every panel, or a read of every panel's identity
            and settings. The last two run in the background. The identity
            read is for panels whose firmware has those queries: a panel
            with older firmware shows its error display (PE04) when asked,
            and the controller's feature list cannot tell.
    """
    action = PanelScan(_enum(PanelScan, action, "action"))
    requires = Feature.PANEL_INVENTORY
    if action is PanelScan.IDENTITY:
        requires |= Feature.PANEL_IDENTITY
    return _cmd(
        Opcode.PANEL_INVENTORY_SCAN,
        bytes([action]),
        timeout=PANEL_SCAN_TIMEOUT,
        requires=requires,
    )


def get_panel_inventory(first: int = 0) -> Request:
    """Read one page of the panel inventory (GET_PANEL_INVENTORY).

    Args:
        first: Index (0-based) of the first panel of the page; a page holds
            up to 32 panels.
    """
    params = _u8(first, "first") if first else b""
    return _cmd(
        Opcode.GET_PANEL_INVENTORY,
        params,
        timeout=PANEL_READ_TIMEOUT,
        requires=Feature.PANEL_INVENTORY,
    )


def get_panel_identity(panel_number: int | None = None) -> Request:
    """Read the identity sweep's summary or one panel's record (GET_PANEL_IDENTITY).

    Args:
        panel_number: Panel number (the first panel is 1), or None for the
            summary of the last sweep.
    """
    params = b"" if panel_number is None else _u8(panel_number, "panel_number", 1)
    return _cmd(
        Opcode.GET_PANEL_IDENTITY,
        params,
        timeout=PANEL_READ_TIMEOUT,
        requires=Feature.PANEL_IDENTITY,
    )


def get_panel_reply_stats(panel: int | None = None) -> Request:
    """Read the counters of the panel reply check (GET_PANEL_REPLY_STATS).

    Args:
        panel: None for the summary of all panels; a panel number (the first
            panel is 1) for the counters of that panel.
    """
    params = b"" if panel is None else _u8(panel, "panel", 1)
    return _cmd(
        Opcode.GET_PANEL_REPLY_STATS, params, requires=Feature.PANEL_REPLY_CHECK
    )


def set_panel_reply_check(
    check: bool = True,
    *,
    clear: bool = False,
    temperature_period: int | None = None,
) -> Request:
    """Turn the panel reply check on or off (SET_PANEL_REPLY_CHECK).

    The reply is that of GET_PANEL_REPLY_STATS.

    Args:
        check: Check what every panel answers. Every request sets this, also
            one sent only to clear the counters or to set the period.
        clear: Clear the counters. They cannot be read afterwards.
        temperature_period: How often the controller logs each panel's
            temperature, in units of 100 ms (10 = once a second, 0 = when it
            changes). None leaves it as it is.
    """
    params = bytes([(1 if check else 0) | (2 if clear else 0)])
    requires = Feature.PANEL_REPLY_CHECK
    if temperature_period is not None:
        params += _u8(temperature_period, "temperature_period")
        requires |= Feature.PANEL_TAIL
    return _cmd(Opcode.SET_PANEL_REPLY_CHECK, params, requires=requires)


def get_panel_diag(panel: int) -> Request:
    """Ask one panel for its diagnostics record (GET_PANEL_DIAG).

    The controller asks the panel itself, so the display must be stopped.
    Only for a panel whose firmware has the query: a panel with older
    firmware shows its error display (PE04) when asked, and the controller's
    feature list cannot tell.

    Args:
        panel: Panel number (the first panel is 1), within the active rows.
    """
    return _cmd(
        Opcode.GET_PANEL_DIAG,
        _u8(panel, "panel", 1),
        timeout=PANEL_READ_TIMEOUT,
        requires=Feature.PANEL_DIAG,
    )


def get_panel_bank_windows(panel: int, page: int = 0) -> Request:
    """Ask one panel for a page of its settings (GET_PANEL_BANK_WINDOWS).

    Page 0 is the scan mode and the standard window table, page 1 the
    Triggered window table and the trigger edge, page 2 the chip id, the
    label and the configuration checksum.

    The controller asks the panel itself, so the display must be stopped.
    Only for a panel whose firmware has the query: a panel with older
    firmware shows its error display (PE04) when asked, and the controller's
    feature list cannot tell.

    Args:
        panel: Panel number (the first panel is 1), within the active rows.
        page: 0, 1 or 2. Pages 1 and 2 need controller firmware with
            ``Feature.PANEL_IDENTITY`` as well.
    """
    number = _u8(panel, "panel", 1)
    which = _int(page, "page", 0, 2)
    if which == 0:  # the request without a page byte: every build with the command
        return _cmd(
            Opcode.GET_PANEL_BANK_WINDOWS,
            number,
            timeout=PANEL_READ_TIMEOUT,
            requires=Feature.PANEL_WINDOWS,
        )
    return _cmd(
        Opcode.GET_PANEL_BANK_WINDOWS,
        number + bytes([which]),
        timeout=PANEL_READ_TIMEOUT,
        requires=Feature.PANEL_WINDOWS | Feature.PANEL_IDENTITY,
    )


def _panel_range(first: int, last: int) -> bytes:
    start = _int(first, "first", 1, 0xFF)
    if _int(last, "last", 1, 0xFF) < start:
        raise ValueError(f"last must not be before first, got {first}..{last}")
    return bytes([start, last])


def _window_table(windows: Sequence[int]) -> bytes:
    if isinstance(windows, (str, bytes, bytearray)) or not isinstance(
        windows, Sequence
    ):
        # A set has no order, and a dict would give its keys.
        raise TypeError(
            "windows must be a list or tuple of four on-times in ns, got "
            f"{type(windows).__name__}"
        )
    values = tuple(windows)  # read once: what is checked is what is sent
    if len(values) != 4:
        raise ValueError("windows must be four on-times in ns")
    table = b"".join(_u16(ns, "a window", 0, PANEL_WINDOW_MAX_NS) for ns in values)
    if sum(values) > PANEL_WINDOWS_TOTAL_MAX_NS:
        raise ValueError(
            f"the four windows must total at most {PANEL_WINDOWS_TOTAL_MAX_NS} ns, "
            f"got {sum(values)}"
        )
    return table


def _store_action(store: bool) -> bytes:
    if not isinstance(store, bool):  # "False" is a mistake, not a choice
        raise TypeError(f"store must be True or False, got {store!r}")
    return b"\x01" if store else b"\x00"


def set_panel_bank_windows(
    first: int,
    last: int,
    mode: PanelScanMode | int,
    windows: Sequence[int],
    *,
    store: bool = False,
) -> Request:
    """Set the scan mode and standard window table of panels (SET_PANEL_BANK_WINDOWS).

    The controller sends the table to panels ``first`` to ``last``, reads
    each of them back and replies with one result a panel. A reply with
    status 0 says that the exchange ran, not that every panel took the
    table: read the results. The display must be stopped. Only for panels
    whose firmware has the command (see ``get_panel_bank_windows``).

    Args:
        first: First panel of the range (the first panel is 1).
        last: Last panel of the range.
        mode: The scan mode (``PanelScanMode``): 1 = bank windows, each
            LED bank lit in its own window; 0 = one LED type, all columns
            lit in every window.
        windows: The four windows in ns: one at most 45000, the four
            together at most 48000.
        store: Also store the table in the panel, so that it survives a
            restart of the panel. Without, it is in force until then.
    """
    params = (
        _panel_range(first, last)
        + _store_action(store)
        + bytes([_enum(PanelScanMode, mode, "mode")])
        + _window_table(windows)
    )
    return _cmd(
        Opcode.SET_PANEL_BANK_WINDOWS,
        params,
        timeout=PANEL_WRITE_TIMEOUT,
        requires=Feature.PANEL_WINDOWS,
    )


def erase_panel_bank_windows(first: int, last: int) -> Request:
    """Erase the stored scan mode and window table of panels (SET_PANEL_BANK_WINDOWS).

    The panels go back to the default of their firmware. Otherwise as
    ``set_panel_bank_windows``.
    """
    return _cmd(
        Opcode.SET_PANEL_BANK_WINDOWS,
        _panel_range(first, last) + b"\x02" + bytes(9),
        timeout=PANEL_WRITE_TIMEOUT,
        requires=Feature.PANEL_WINDOWS,
    )


def set_panel_trig_windows(
    first: int,
    last: int,
    windows: Sequence[int],
    *,
    rising_edge: bool,
    store: bool = False,
) -> Request:
    """Set the Triggered window table of panels (SET_PANEL_TRIG_WINDOWS).

    The table a panel uses for Triggered patterns (line sync of two-photon
    imaging), and the edge of the trigger it fires on. The controller
    checks the windows against the scan's limits only: whether they fit the
    rig's line period is the caller's to check. Replies as
    ``set_panel_bank_windows``; the display must be stopped.

    Args:
        first: First panel of the range (the first panel is 1).
        last: Last panel of the range.
        windows: On-time of each of the four LED banks in ns; 0 keeps a
            bank dark. One at most 45000, the four together at most 48000.
        rising_edge: Fire on the rising edge of the trigger (True) or on
            the falling edge (False). Every command sets the edge with the
            table, so there is no default. True needs controller firmware
            with ``Feature.RANGE`` as well.
        store: Also store the table and the edge in the panel.
    """
    if not isinstance(rising_edge, bool):
        raise TypeError(f"rising_edge must be True or False, got {rising_edge!r}")
    params = _panel_range(first, last) + _store_action(store) + _window_table(windows)
    if not rising_edge:  # the request without a flags byte: the falling edge
        return _cmd(
            Opcode.SET_PANEL_TRIG_WINDOWS,
            params,
            timeout=PANEL_WRITE_TIMEOUT,
            requires=Feature.PANEL_IDENTITY,
        )
    return _cmd(
        Opcode.SET_PANEL_TRIG_WINDOWS,
        params + b"\x01",
        timeout=PANEL_WRITE_TIMEOUT,
        requires=Feature.PANEL_IDENTITY | Feature.RANGE,
    )


def erase_panel_trig_windows(first: int, last: int) -> Request:
    """Erase the stored Triggered table of panels (SET_PANEL_TRIG_WINDOWS).

    The panels go back to a table derived from their standard table (a
    third of each window) and to the falling edge. Otherwise as
    ``set_panel_trig_windows``.
    """
    return _cmd(
        Opcode.SET_PANEL_TRIG_WINDOWS,
        _panel_range(first, last) + b"\x02" + bytes(8),
        timeout=PANEL_WRITE_TIMEOUT,
        requires=Feature.PANEL_IDENTITY,
    )


_LABEL_EPOCH = datetime.date(2000, 1, 1)


def set_panel_info(
    panel: int, panel_type: int, serial: int, date: datetime.date | None = None
) -> Request:
    """Store a label in one panel (SET_PANEL_INFO).

    A label is written to one panel at a time. Replies as
    ``set_panel_bank_windows``, with one result; the display must be
    stopped.

    Args:
        panel: Panel number (the first panel is 1).
        panel_type: Panel type, 0-65535.
        serial: Serial number, 0-4294967295.
        date: Date of the label, 2000-01-02 or later; None for no date.
    """
    number = _u8(panel, "panel", 1)
    days = 0
    if date is not None:
        if not isinstance(date, datetime.date):
            raise TypeError(f"date must be a date, got {type(date).__name__}")
        if isinstance(date, datetime.datetime):
            date = date.date()
        days = (date - _LABEL_EPOCH).days
        if not 1 <= days <= 0xFFFF:
            raise ValueError(f"date must be 2000-01-02 to 2179-06-06, got {date}")
    params = (
        number
        + number
        + b"\x01"
        + _u16(panel_type, "panel_type")
        + _int(serial, "serial", 0, 0xFFFFFFFF).to_bytes(4, "little")
        + days.to_bytes(2, "little")
    )
    return _cmd(
        Opcode.SET_PANEL_INFO,
        params,
        timeout=PANEL_WRITE_TIMEOUT,
        requires=Feature.PANEL_IDENTITY,
    )


def erase_panel_info(first: int, last: int) -> Request:
    """Erase the label of panels (SET_PANEL_INFO).

    Replies as ``set_panel_bank_windows``; the display must be stopped.
    """
    return _cmd(
        Opcode.SET_PANEL_INFO,
        _panel_range(first, last) + b"\x02" + bytes(8),
        timeout=PANEL_WRITE_TIMEOUT,
        requires=Feature.PANEL_IDENTITY,
    )


def get_panel_tail(panel: int | None = None) -> Request:
    """Read the panels' latest temperature and status flags (GET_PANEL_TAIL).

    Args:
        panel: None for the table of all panels; a panel number (the first
            panel is 1) for the full record of that panel.
    """
    params = b"" if panel is None else _u8(panel, "panel", 1)
    return _cmd(Opcode.GET_PANEL_TAIL, params, requires=Feature.PANEL_TAIL)


# -- response checking -------------------------------------------------------


def check(response: Response) -> Response:
    """Return the response if it succeeded, otherwise raise.

    Raises:
        CommandError: If the status is non-zero.
    """
    if not response.ok:
        raise CommandError(response.opcode, response.status, response.text)
    return response


class _Cursor:
    """Sequential little-endian reader over a payload."""

    def __init__(self, data: bytes, what: str) -> None:
        self.data = data
        self.pos = 0
        self.what = what

    @property
    def remaining(self) -> int:
        return len(self.data) - self.pos

    def take(self, fmt: str) -> tuple[int | float, ...]:
        size = struct.calcsize("<" + fmt)
        if self.remaining < size:
            raise ProtocolError(
                f"{self.what}: payload too short ({len(self.data)} bytes)"
            )
        values = struct.unpack_from("<" + fmt, self.data, self.pos)
        self.pos += size
        return values

    def u8(self) -> int:
        return int(self.take("B")[0])

    def u16(self) -> int:
        return int(self.take("H")[0])

    def i16(self) -> int:
        return int(self.take("h")[0])

    def u32(self) -> int:
        return int(self.take("I")[0])

    def raw(self, n: int) -> bytes:
        if self.remaining < n:
            raise ProtocolError(
                f"{self.what}: payload too short ({len(self.data)} bytes)"
            )
        out = self.data[self.pos : self.pos + n]
        self.pos += n
        return out

    def text(self, n: int) -> str:
        """A fixed-width text field as printing ASCII, up to a zero byte.

        The firmware pads such a field with spaces. The text goes into
        reports and records, so a zero byte ends it, and a control character
        or a byte above 0x7E reads ``?``: such a reply is damaged (or the
        text is not ASCII), and a text that lost the byte without a mark
        could pass for another, valid one. The record keeps the bytes as
        they came in its ``raw``.
        """
        field = self.raw(n).split(b"\0", 1)[0]
        return "".join(chr(b) if 0x20 <= b < 0x7F else "?" for b in field).strip(" ")


# -- simple decoders ---------------------------------------------------------


def _member(cls: type[_E], value: int) -> _E | int:
    """``value`` as a member of ``cls``, or the number if firmware added one."""
    try:
        return cls(value)
    except ValueError:
        return value


def decode_u16(payload: bytes, what: str = "reply") -> int:
    """Decode a payload holding one little-endian u16."""
    return _Cursor(payload, what).u16()


def decode_u32(payload: bytes, what: str = "reply") -> int:
    """Decode a payload holding one little-endian u32."""
    return _Cursor(payload, what).u32()


def decode_u8(payload: bytes, what: str = "reply") -> int:
    """Decode a payload holding one byte."""
    return _Cursor(payload, what).u8()


def decode_bulk_size(payload: bytes) -> int:
    """Decode the u64 size header of a bulk read."""
    c = _Cursor(payload, "bulk size header")
    lo, hi = c.u32(), c.u32()
    return lo | (hi << 32)


def decode_pattern_filename(payload: bytes) -> str:
    """Decode a GET_PATTERN_FILENAME reply (length-prefixed name)."""
    c = _Cursor(payload, "pattern filename")
    return c.raw(c.u8()).decode("ascii", errors="replace")


@dataclass(frozen=True)
class FramePosition:
    """Current frame of the open pattern.

    Attributes:
        index: 0-based frame index.
        frame_count: Frames in the open pattern (0 if none is open).
    """

    index: int
    frame_count: int


def decode_frame_position(payload: bytes) -> FramePosition:
    """Decode a GET_FRAME_POSITION reply."""
    c = _Cursor(payload, "frame position")
    return FramePosition(index=c.u16(), frame_count=c.u16())


@dataclass(frozen=True)
class PatternInfo:
    """Header metadata of a pattern on the SD card.

    Attributes:
        frame_count: Number of frames.
        gray_level: GS2 (on/off) or GS16 (16 levels).
        rows: Panel rows the pattern was made for.
        cols: Panel columns the pattern was made for.
        arena_id: Arena id stored in the header (host metadata).
        observer_id: Observer id stored in the header (host metadata).
        file_size: File size in bytes.
        stored_byte: Last byte of frame 0, panel 0: the brightness range the
            file stores, or a duty in an old file.
        old_file: The file was written before the brightness range: it stores
            a duty (a byte above 6). The controller plays it only in a trial
            that names a range.
        raw: The payload as it came (not compared), for a tool that shows
            the record's version byte or its flag bytes.
    """

    frame_count: int
    gray_level: GrayLevel
    rows: int
    cols: int
    arena_id: int
    observer_id: int
    file_size: int
    stored_byte: int
    old_file: bool
    raw: bytes = field(default=b"", repr=False, compare=False)

    @property
    def brightness_range(self) -> int | None:
        """Brightness range (0-6) stored in the file, or None for an old file."""
        return None if self.old_file else self.stored_byte


_GRAY_LEVEL_OF_CODE = {1: GrayLevel.GS2, 2: GrayLevel.GS16}


def decode_pattern_info(payload: bytes) -> PatternInfo:
    """Decode a GET_PATTERN_INFO reply.

    The reply ends with a flags byte (bit 0: old file). Without it the stored
    byte decides: above the largest range it is a duty.

    Raises:
        ProtocolError: If the reply is cut, or its levels code is neither 1
            (2 levels) nor 2 (16 levels).
    """
    c = _Cursor(payload, "pattern info")
    frame_count, gs = c.u16(), c.u8()
    rows, cols, arena_id, observer_id = c.u8(), c.u8(), c.u8(), c.u8()
    file_size, stored = c.u32(), c.u8()
    old_file = bool(c.u8() & 0x01) if c.remaining else stored > RANGE_MAX
    if gs not in _GRAY_LEVEL_OF_CODE:
        raise ProtocolError(f"pattern info: levels code {gs}, known are 1 and 2")
    return PatternInfo(
        frame_count=frame_count,
        gray_level=_GRAY_LEVEL_OF_CODE[gs],
        rows=rows,
        cols=cols,
        arena_id=arena_id,
        observer_id=observer_id,
        file_size=file_size,
        stored_byte=stored,
        old_file=old_file,
        raw=bytes(payload),
    )


#: Version of the GET_OPERATING_MODE record this library reads.
OPERATING_MODE_RECORD_VERSION = 2
_MODE_CUSTOM = 0xFF


@dataclass(frozen=True)
class OperatingModeStatus:
    """The operating mode and the settings in force (GET_OPERATING_MODE).

    Attributes:
        mode: The mode in force, or None when the settings no longer match
            the selected mode (the firmware calls this "custom"): the refresh
            rate or the panel display mode was changed after the mode was set.
        selected: The mode chosen last (``STANDARD`` after a start).
        panel_display_mode: How the panels present each frame.
        refresh_rate: Frames sent to the panels per second.
        tick_source: What starts a frame: 0 is the controller's own clock.
        running: A display is running (the mode can only be set while it is not).
        dark_on_error: An error makes the arena dark instead of showing the
            error glyph.
        metronome_hz: Rate of the controller's send clock in Hz. A refresh
            rate must divide it.
        ticks_per_frame: Clock ticks in one frame period.
        pairs_per_frame: Panel pairs sent in one frame. A frame period must
            have at least this many ticks.
        all_on_range: Brightness range ALL_ON uses when none is named.
        range_max: Largest brightness range of this firmware.
        board_id: Arena board the firmware was built for (1 = 10-10 v1.1.7,
            2 = 10-10 v2, 3 = 10-14).
    """

    mode: OperatingMode | None
    selected: OperatingMode
    panel_display_mode: PanelDisplayMode
    refresh_rate: int
    tick_source: int
    running: bool
    dark_on_error: bool
    metronome_hz: int
    ticks_per_frame: int
    pairs_per_frame: int
    all_on_range: int
    range_max: int
    board_id: int


@dataclass(frozen=True)
class OperatingModeSettings:
    """What one operating mode sets (a row of the firmware's ``OperatingMode.h``).

    Attributes:
        panel_display_mode: How the panels present each frame.
        refresh_rate: Frames sent to the panels per second.
        tick_source: What starts a frame: 0 is the controller's own clock.
        dark_on_error: An error makes the arena dark instead of showing the
            error glyph.
    """

    panel_display_mode: PanelDisplayMode
    refresh_rate: int
    tick_source: int
    dark_on_error: bool


OPERATING_MODES: Mapping[OperatingMode, OperatingModeSettings] = MappingProxyType(
    {
        OperatingMode.STANDARD: OperatingModeSettings(
            PanelDisplayMode.ONESHOT, 400, 0, False
        ),
        OperatingMode.TWO_PHOTON: OperatingModeSettings(
            PanelDisplayMode.TRIGGERED, 400, 0, True
        ),
    }
)
"""What each operating mode sets, as the firmware does at SET_OPERATING_MODE.

For judging a GET_OPERATING_MODE record: when ``mode`` is a mode (not
None, "custom"), the record's panel display mode, refresh rate, tick source
and ``dark_on_error`` are that mode's row. Copied from the firmware source;
a controller is the authority.
"""


def decode_operating_mode(payload: bytes) -> OperatingModeStatus:
    """Decode a GET_OPERATING_MODE or SET_OPERATING_MODE reply.

    Raises:
        ProtocolError: If the record is cut, has another version, or names a
            mode or a panel display mode this library does not know.
    """
    c = _Cursor(payload, "operating mode")
    version = c.u8()
    if version != OPERATING_MODE_RECORD_VERSION:
        raise ProtocolError(
            f"operating mode record is version {version}; this library reads "
            f"version {OPERATING_MODE_RECORD_VERSION}"
        )
    now, selected, panel = c.u8(), c.u8(), c.u8()
    refresh, tick_source, flags = c.u16(), c.u8(), c.u8()
    metronome_hz, ticks, pairs = c.u16(), c.u16(), c.u8()
    all_on_range, range_max, board_id = c.u8(), c.u8(), c.u8()
    try:
        return OperatingModeStatus(
            mode=None if now == _MODE_CUSTOM else OperatingMode(now),
            selected=OperatingMode(selected),
            panel_display_mode=PanelDisplayMode(panel),
            refresh_rate=refresh,
            tick_source=tick_source,
            running=bool(flags & 0x01),
            dark_on_error=bool(flags & 0x02),
            metronome_hz=metronome_hz,
            ticks_per_frame=ticks,
            pairs_per_frame=pairs,
            all_on_range=all_on_range,
            range_max=range_max,
            board_id=board_id,
        )
    except ValueError as exc:
        raise ProtocolError(f"operating mode record: {exc}") from None


@dataclass(frozen=True)
class PatternBlock:
    """A piece of a file on the SD card (GET_PATTERN_BLOCK).

    Attributes:
        file_size: Size of the whole file in bytes.
        offset: Position of ``data`` in the file (the request's, echoed).
        generation: Number of the card's file list. It changes when a file
            is added, deleted, renamed or rewritten, and starts again at
            every start of the controller: pieces with different numbers
            are not of one file.
        index: The request's index, echoed.
        data: The bytes; empty at the end of the file.
    """

    file_size: int
    offset: int
    generation: int
    index: int
    data: bytes


def decode_pattern_block(payload: bytes) -> PatternBlock:
    """Decode a GET_PATTERN_BLOCK reply (12-byte header, then the bytes).

    Raises:
        ProtocolError: The reply is short, or holds more bytes than a block
            or than the file has left.
    """
    c = _Cursor(payload, "pattern block")
    file_size, offset, generation, index = c.u32(), c.u32(), c.u16(), c.u16()
    data = c.raw(c.remaining)
    if len(data) > PATTERN_BLOCK_MAX or offset + len(data) > file_size:
        raise ProtocolError(
            f"pattern block: {len(data)} bytes at offset {offset} of a file of "
            f"{file_size} bytes"
        )
    return PatternBlock(file_size, offset, generation, index, data)


@dataclass(frozen=True)
class AnalogInputs:
    """Analog input readings (±10 V inputs).

    Attributes:
        ain1_mv: Analog In 1 in millivolts.
        ain2_mv: Analog In 2 in millivolts.
        calibrated1: Analog In 1 has a stored calibration; without one the
            reading is the nominal value.
        calibrated2: The same for Analog In 2.
        bits12: The converter runs at 12 bits.
        at_end1: Analog In 1 is at an end of the converter's range: the
            voltage is outside what the input can measure.
        at_end2: The same for Analog In 2.
        raw: The payload as it came (not compared), for a tool that shows
            the record's version byte or its flag bytes.
    """

    ain1_mv: int
    ain2_mv: int
    calibrated1: bool = False
    calibrated2: bool = False
    bits12: bool = False
    at_end1: bool = False
    at_end2: bool = False
    raw: bytes = field(default=b"", repr=False, compare=False)


def decode_analog_in(payload: bytes) -> AnalogInputs:
    """Decode a GET_ANALOG_IN reply: two readings and a flags byte (5 bytes).

    Raises:
        ProtocolError: The reply is too short. That includes the 4-byte
            reply of firmware older than the flags byte: without the byte
            nothing says whether a reading is calibrated or at an end of
            the range.
    """
    c = _Cursor(payload, "analog inputs")
    ain1, ain2 = c.i16(), c.i16()
    flags = c.u8()
    return AnalogInputs(
        ain1_mv=ain1,
        ain2_mv=ain2,
        calibrated1=bool(flags & 0x01),
        calibrated2=bool(flags & 0x02),
        bits12=bool(flags & 0x04),
        at_end1=bool(flags & 0x08),
        at_end2=bool(flags & 0x10),
        raw=bytes(payload),
    )


@dataclass(frozen=True)
class AnalogRaw:
    """Converter counts of the analog inputs (GET_ANALOG_IN_RAW).

    The counts before any calibration: 0 to 4095 with the 12-bit converter
    (``AnalogInputs.bits12``), about the middle of that at 0 V. A build that
    samples the inputs by itself gives its latest 1 ms mean, else one
    conversion. ``AnalogInputs`` of such a build comes from the filtered
    counts and from another moment, so the two agree only on a steady input.

    Attributes:
        raw1: Counts of Analog In 1.
        raw2: Counts of Analog In 2.
    """

    raw1: int
    raw2: int


def decode_analog_in_raw(payload: bytes) -> AnalogRaw:
    """Decode a GET_ANALOG_IN_RAW reply: two counts (4 bytes).

    Raises:
        ProtocolError: The reply is not 4 bytes (it has no version byte, so
            a longer one cannot be read as a newer layout).
    """
    if len(payload) != 4:
        raise ProtocolError(f"analog input counts: {len(payload)} bytes, expected 4")
    c = _Cursor(payload, "analog input counts")
    return AnalogRaw(c.u16(), c.u16())


@dataclass(frozen=True)
class AnalogOutStatus:
    """Reply to GET_AO_VOLTAGE: the analog output's converter.

    Attributes:
        mv: Level the converter holds, in millivolts (12 bits).
        boot_status: Status byte of the converter at the controller's start.
        default_mv: Level the converter starts with at power-on.
        powered_down: The output is switched off in the converter now (its
            power-down bits are not 0).
        powered_down_at_start: The stored setting switches the output off at
            the next power-on.
    """

    mv: int
    boot_status: int
    default_mv: int
    powered_down: bool
    powered_down_at_start: bool


def decode_ao_status(payload: bytes) -> AnalogOutStatus:
    """Decode a GET_AO_VOLTAGE reply (6 bytes)."""
    c = _Cursor(payload, "analog output")
    mv, boot_status, default_mv, power = c.u16(), c.u8(), c.u16(), c.u8()
    return AnalogOutStatus(
        mv=mv,
        boot_status=boot_status,
        default_mv=default_mv,
        powered_down=bool(power & 0x03),
        powered_down_at_start=bool(power >> 4 & 0x03),
    )


ANALOG_SAMPLES_VERSION = 1


@dataclass(frozen=True)
class AnalogSample:
    """One 1 ms sample of the analog inputs (GET_ANALOG_SAMPLES).

    A value that is "held" repeats the one before it: the converter gave
    none in that millisecond.

    Attributes:
        ain1_mv: Analog In 1 in millivolts (calibrated if a calibration is
            stored).
        ain2_mv: Analog In 2 in millivolts.
        supply_ma: Supply current in milliamperes (boards that measure it).
        ain1_held: ``ain1_mv`` is held.
        ain2_held: ``ain2_mv`` is held.
        supply_held: ``supply_ma`` is held (always on a board that does not
            measure it).
        ain1_at_end: Analog In 1 was at an end of the converter's range.
        ain2_at_end: The same for Analog In 2.
    """

    ain1_mv: int
    ain2_mv: int
    supply_ma: int
    ain1_held: bool
    ain2_held: bool
    supply_held: bool
    ain1_at_end: bool
    ain2_at_end: bool


@dataclass(frozen=True)
class AnalogSamples:
    """Reply to GET_ANALOG_SAMPLES: a run of 1 ms samples.

    The controller numbers its samples from 0 at its start and keeps the
    last 4096 (about 4 s). To read on, ask for ``first + len(samples)``
    (``following``). If the ``first`` of that reply is later than the number
    asked for, the samples between are lost: the reader was too slow. The
    numbers are 32 bits and the controller does not handle their wrap (49.7
    days after its start).

    Attributes:
        calibrated1: Analog In 1 has a stored calibration.
        calibrated2: The same for Analog In 2.
        supply_present: The board measures its supply current.
        next: Number the next sample will get.
        first: Number of the first sample of this reply. Later than the one
            asked for if that sample is no longer kept.
        samples: The samples, oldest first.
    """

    calibrated1: bool
    calibrated2: bool
    supply_present: bool
    next: int
    first: int
    samples: tuple[AnalogSample, ...]

    @property
    def following(self) -> int:
        """Number of the sample after the last one of this reply."""
        return self.first + len(self.samples)


@dataclass(frozen=True)
class AnalogInConfig:
    """Sampling and logging of the analog inputs (GET_ANALOG_IN_CONFIG).

    Attributes:
        ain1: Analog In 1 is active.
        ain2: Analog In 2 is active.
        sample_hz: Samples of each input a second (1000).
        log_hz: Means of each active input that go to the telemetry log a
            second; 0 = not logged.
        sampling: The inputs are being sampled. Firmware with the operating
            modes samples from its start, whatever is active; other
            firmware samples while an input is active.
        recording: Log samples are being written to the telemetry log
            (logging is on and telemetry events are on).
        samples: Samples taken of each input since sampling last started.
        missed: Samples that were not taken in time; 0 on a sound
            controller.
        log_lost: Log samples the controller could not keep.
        isr_max_us: Longest time one sample took the controller, in
            microseconds.
    """

    ain1: bool
    ain2: bool
    sample_hz: int
    log_hz: int
    sampling: bool
    recording: bool
    samples: int
    missed: int
    log_lost: int
    isr_max_us: int


#: Version byte of the analog input configuration this library reads.
ANALOG_IN_CONFIG_VERSION = 1


def decode_analog_in_config(payload: bytes) -> AnalogInConfig:
    """Decode a GET_ANALOG_IN_CONFIG reply (21 bytes, version 1).

    Raises:
        ProtocolError: The record has another version or length.
    """
    c = _Cursor(payload, "analog input configuration")
    version = c.u8()
    if version != ANALOG_IN_CONFIG_VERSION:
        raise ProtocolError(
            f"analog input configuration: record version {version}, this "
            f"library reads version {ANALOG_IN_CONFIG_VERSION}"
        )
    if len(payload) != 21:
        raise ProtocolError(
            f"analog input configuration: {len(payload)} bytes, expected 21"
        )
    mask, sample_hz, log_hz, flags = c.u8(), c.u16(), c.u16(), c.u8()
    return AnalogInConfig(
        ain1=bool(mask & 0x01),
        ain2=bool(mask & 0x02),
        sample_hz=sample_hz,
        log_hz=log_hz,
        sampling=bool(flags & 0x01),
        recording=bool(flags & 0x02),
        samples=c.u32(),
        missed=c.u32(),
        log_lost=c.u32(),
        isr_max_us=c.u16(),
    )


def decode_analog_samples(payload: bytes) -> AnalogSamples:
    """Decode a GET_ANALOG_SAMPLES reply.

    Raises:
        ProtocolError: The record has another version, or its length does
            not fit its sample count.
    """
    c = _Cursor(payload, "analog samples")
    version, flags = c.u8(), c.u8()
    if version != ANALOG_SAMPLES_VERSION:
        raise ProtocolError(
            f"analog samples: record version {version}, this library reads "
            f"version {ANALOG_SAMPLES_VERSION}"
        )
    next_number, first, count = c.u32(), c.u32(), c.u8()
    if c.remaining != count * 7:
        raise ProtocolError(
            f"analog samples: {count} samples do not fit {c.remaining} bytes"
        )
    samples = []
    for _ in range(count):
        ain1, ain2, supply, bits = c.i16(), c.i16(), c.u16(), c.u8()
        samples.append(
            AnalogSample(
                ain1_mv=ain1,
                ain2_mv=ain2,
                supply_ma=supply,
                ain1_held=bool(bits & 0x01),
                ain2_held=bool(bits & 0x02),
                supply_held=bool(bits & 0x04),
                ain1_at_end=bool(bits & 0x08),
                ain2_at_end=bool(bits & 0x10),
            )
        )
    return AnalogSamples(
        calibrated1=bool(flags & 0x01),
        calibrated2=bool(flags & 0x02),
        supply_present=bool(flags & 0x04),
        next=next_number,
        first=first,
        samples=tuple(samples),
    )


ANALOG_CAL_VERSION = 2


@dataclass(frozen=True)
class AnalogCalChannel:
    """Stored calibration of one analog input: two points (A and B).

    Attributes:
        method: How the points were taken; 0 = no calibration is stored.
        raw_a: Converter reading at point A, in counts.
        mv_a: Voltage applied at point A, in millivolts.
        raw_b: Converter reading at point B, in counts.
        mv_b: Voltage applied at point B, in millivolts.
        deadband_mv: Band around 0 V that closed-loop control reads as 0.
        unix_time: When the calibration was stored (seconds since 1970).
        held_a: A point A is taken and not yet stored.
        held_b: A point B is taken and not yet stored.
    """

    method: int
    raw_a: float
    mv_a: int
    raw_b: float
    mv_b: int
    deadband_mv: int
    unix_time: int
    held_a: bool
    held_b: bool

    @property
    def valid(self) -> bool:
        """Whether a calibration is stored for this input."""
        return self.method != 0


@dataclass(frozen=True)
class AnalogCal:
    """Reply to GET_ANALOG_CAL: the calibration of both analog inputs.

    Attributes:
        adc_bits: Resolution of the converter the points were taken with.
        source: Where the calibration in use comes from: 0 = nothing stored
            (nominal values), 1 = the controller's EEPROM.
        sd_copy_written: The copy on the SD card is written.
        one_good_copy: Only one of the two stored copies is good.
        ch2_repeat: The points of Analog In 2 were taken on the other
            converter: repeat its calibration.
        channels: Analog In 1 and Analog In 2.
        raw: The payload as it came (not compared), for a tool that shows
            the record's version byte or its flag bytes.
    """

    adc_bits: int
    source: int
    sd_copy_written: bool
    one_good_copy: bool
    ch2_repeat: bool
    channels: tuple[AnalogCalChannel, AnalogCalChannel]
    raw: bytes = field(default=b"", repr=False, compare=False)


def decode_analog_cal(payload: bytes) -> AnalogCal:
    """Decode a GET_ANALOG_CAL reply (34 bytes, record version 2).

    Raises:
        ProtocolError: The record has another version or another length.
    """
    c = _Cursor(payload, "analog calibration")
    version, adc_bits, source, flags = c.u8(), c.u8(), c.u8(), c.u8()
    if version != ANALOG_CAL_VERSION or len(payload) != 34:
        raise ProtocolError(
            f"analog calibration: record version {version} of {len(payload)} "
            f"bytes, this library reads version {ANALOG_CAL_VERSION} (34 bytes)"
        )
    channels = []
    for i in range(2):
        held = flags >> (1 + 2 * i) & 0x03
        method, raw_a, mv_a, raw_b, mv_b = c.u8(), c.u16(), c.i16(), c.u16(), c.i16()
        channels.append(
            AnalogCalChannel(
                method=method,
                raw_a=raw_a / 16,
                mv_a=mv_a,
                raw_b=raw_b / 16,
                mv_b=mv_b,
                deadband_mv=c.u16(),
                unix_time=c.u32(),
                held_a=bool(held & 0x01),
                held_b=bool(held & 0x02),
            )
        )
    return AnalogCal(
        adc_bits=adc_bits,
        source=source,
        sd_copy_written=bool(flags & 0x01),
        one_good_copy=bool(flags & 0x20),
        ch2_repeat=bool(flags & 0x40),
        channels=(channels[0], channels[1]),
        raw=bytes(payload),
    )


@dataclass(frozen=True)
class AnalogCalSample:
    """Reply to a calibration sample: what the converter read for the point.

    Attributes:
        channel: Analog In 1 or 2.
        point: Point A or B.
        mean: Mean reading, in counts.
        sd: Standard deviation of the readings, in counts.
        minimum: Lowest reading, in counts.
        maximum: Highest reading, in counts.
        conversions: Number of readings.
    """

    channel: int
    point: AnalogCalPoint
    mean: float
    sd: float
    minimum: int
    maximum: int
    conversions: int


def decode_analog_cal_sample(payload: bytes) -> AnalogCalSample:
    """Decode the reply to a calibration sample (12 bytes).

    Raises:
        ProtocolError: The reply is not 12 bytes (the calibration record,
            the reply to every other action, is 34), or it names no channel
            or point.
    """
    if len(payload) != 12:
        raise ProtocolError(
            f"analog calibration sample: {len(payload)} bytes, expected 12"
        )
    c = _Cursor(payload, "analog calibration sample")
    channel, point = c.u8(), c.u8()
    if channel not in (1, 2) or point not in (0, 1):
        raise ProtocolError(
            f"analog calibration sample: channel {channel}, point {point}"
        )
    return AnalogCalSample(
        channel=channel,
        point=AnalogCalPoint(point),
        mean=c.u16() / 16,
        sd=c.u16() / 16,
        minimum=c.u16(),
        maximum=c.u16(),
        conversions=c.u16(),
    )


def decode_digital_out(payload: bytes) -> tuple[bool, bool]:
    """Decode a GET_DIGITAL_OUT reply into (port 1 high, port 2 high)."""
    c = _Cursor(payload, "digital outputs")
    return bool(c.u8()), bool(c.u8())


@dataclass(frozen=True)
class DioPort:
    """Role and live level of one Digital IO port.

    Attributes:
        role: Configured role.
        high: Pin level (the BNC level when the port is an input).
    """

    role: DioRole
    high: bool


def decode_dio_role(payload: bytes) -> tuple[DioPort, DioPort]:
    """Decode a GET_DIO_ROLE reply into (port 1, port 2)."""
    c = _Cursor(payload, "DIO roles")
    ports = []
    for _ in range(2):
        role, level = c.u8(), c.u8()
        try:
            role_enum = DioRole(role)
        except ValueError:
            raise ProtocolError(f"unknown DIO role {role}") from None
        ports.append(DioPort(role_enum, bool(level)))
    return ports[0], ports[1]


@dataclass(frozen=True)
class Dio34Status:
    """Reply to GET_DIO34: Digital IO 3 and 4.

    Attributes:
        present: The firmware build drives the two ports. A build that runs
            on two board revisions cannot tell them apart: on a board
            without the connectors the commands succeed and the inputs read
            low. Your rig decides whether the ports exist.
        recording: Selected edges are being recorded (the telemetry is on).
        mode: Both inputs or both outputs.
        edges3: Edges of port 3 that are recorded.
        edges4: Edges of port 4 that are recorded.
        high3: Level of port 3.
        high4: Level of port 4.
        overflow_episodes: Times edges came faster than they can be
            recorded.
        raw: The payload as it came (not compared), for a tool that shows
            the record's version byte or its flag bytes.
    """

    present: bool
    recording: bool
    mode: Dio34Mode
    edges3: DioEdge
    edges4: DioEdge
    high3: bool
    high4: bool
    overflow_episodes: int
    raw: bytes = field(default=b"", repr=False, compare=False)


def decode_dio34(payload: bytes) -> Dio34Status:
    """Decode a GET_DIO34 reply (7 bytes).

    Raises:
        ProtocolError: The reply is short, or names a mode or an edge
            setting this library does not know.
    """
    c = _Cursor(payload, "Digital IO 3/4")
    flags, mode, edges = c.u8(), c.u8(), c.u8()
    if mode > Dio34Mode.OUTPUTS or edges & 0xF0:
        raise ProtocolError(f"Digital IO 3/4: unknown mode {mode} or edges {edges:#x}")
    return Dio34Status(
        present=bool(flags & 0x01),
        recording=bool(flags & 0x02),
        mode=Dio34Mode(mode),
        edges3=DioEdge(edges & 0x03),
        edges4=DioEdge(edges >> 2 & 0x03),
        high3=bool(c.u8()),
        high4=bool(c.u8()),
        overflow_episodes=c.u16(),
        raw=bytes(payload),
    )


DIO34_PWM_VERSION = 1


@dataclass(frozen=True)
class Dio34Pwm:
    """Reply to GET_DIO34_PWM and SET_DIO34_PWM: PWM on Digital IO 3 and 4.

    Attributes:
        present: The firmware build drives the two ports (see
            ``Dio34Status.present``).
        outputs: The ports are outputs (PWM needs that).
        running: The PWM timer runs.
        timed_out: The controller set the duties to 0 because no command
            arrived for ``timeout_s``, and no duty was set since.
        duty3: Time high of port 3 in thousandths of the period.
        duty4: Time high of port 4 in thousandths of the period.
        period_us: Period of both ports in microseconds.
        periods: Periods started since the controller's start.
        timeout_s: Host timeout in seconds; 0 = none.
        timeouts: Times the host timeout set the duties to 0 (stops at 255).
    """

    present: bool
    outputs: bool
    running: bool
    timed_out: bool
    duty3: int
    duty4: int
    period_us: int
    periods: int
    timeout_s: int
    timeouts: int


def decode_dio34_pwm(payload: bytes) -> Dio34Pwm:
    """Decode a GET_DIO34_PWM reply (16 bytes, record version 1).

    Raises:
        ProtocolError: The record has another version or is too short.
    """
    c = _Cursor(payload, "Digital IO 3/4 PWM")
    version, flags = c.u8(), c.u8()
    if version != DIO34_PWM_VERSION:
        raise ProtocolError(
            f"Digital IO 3/4 PWM: record version {version}, this library reads "
            f"version {DIO34_PWM_VERSION}"
        )
    return Dio34Pwm(
        present=bool(flags & 0x01),
        outputs=bool(flags & 0x02),
        running=bool(flags & 0x04),
        timed_out=bool(flags & 0x08),
        duty3=c.u16(),
        duty4=c.u16(),
        period_us=c.u32(),
        periods=c.u32(),
        timeout_s=c.u8(),
        timeouts=c.u8(),
    )


def decode_i2c_scan(payload: bytes) -> tuple[int, ...]:
    """Decode a GET_I2C_SCAN reply: the 7-bit addresses that answered.

    Raises:
        ProtocolError: The count does not fit the reply.
    """
    c = _Cursor(payload, "I2C scan")
    count = c.u8()
    if c.remaining != count:
        raise ProtocolError(
            f"I2C scan: {count} addresses do not fit {c.remaining} bytes"
        )
    return tuple(c.raw(count))


# -- identity ----------------------------------------------------------------


@dataclass(frozen=True)
class ControllerInfo:
    """Reply to GET_CONTROLLER_INFO.

    Attributes:
        protocol_version: Controller protocol version (1).
        capabilities: Advertised capability bits.
        mac: Controller MAC address ``"AA:BB:..."``, or None if not reported.
        features: The feature list that follows the MAC address (empty for
            firmware that sends none).
        raw: The payload as it came (not compared). 2 bytes: no MAC address;
            8: no feature list; 9 and more: a list, which can be empty.
    """

    protocol_version: int
    capabilities: Capability
    mac: str | None
    features: Feature = Feature(0)
    raw: bytes = field(default=b"", repr=False, compare=False)

    @property
    def feature_bytes(self) -> int | None:
        """The length byte of the feature list in ``raw``.

        None when the reply has no list (firmware older than the list), 0
        for a list of no bytes. ``features`` is empty in both cases, as it is
        for a list whose bits are all zero; this tells the three apart. It is
        read from ``raw``: None also for a record made without the payload,
        and, like ``raw``, no part of a comparison.
        """
        return self.raw[8] if len(self.raw) > 8 else None


def decode_controller_info(payload: bytes) -> ControllerInfo:
    """Decode a GET_CONTROLLER_INFO reply.

    The reply is ``version, capabilities``, then optionally the 6-byte MAC
    address, then optionally a feature list ``N, features[N]`` (bit *k* of the
    little-endian value is feature *k*).

    Raises:
        ProtocolError: If the reply ends inside the MAC address or inside the
            feature list (a reply that was cut, not older firmware).
    """
    c = _Cursor(payload, "controller info")
    version, caps = c.u8(), c.u8()
    if c.remaining == 0:
        return ControllerInfo(version, Capability(caps), None, raw=bytes(payload))
    mac = ":".join(f"{b:02X}" for b in c.raw(6))
    features = 0
    if c.remaining:
        features = int.from_bytes(c.raw(c.u8()), "little")
    return ControllerInfo(
        version, Capability(caps), mac, Feature(features), raw=bytes(payload)
    )


@dataclass(frozen=True)
class FirmwareVersion:
    """Reply to GET_FIRMWARE_VERSION: which firmware build is running.

    Attributes:
        rows: Panel rows the controller drives. A build for four rows that is
            set to two (see ``ActiveRows``) reports 2 here.
        cols: Panel columns of the arena this build drives.
        flags: Build flags (features present, debug build, dirty tree).
        git_sha: Short git commit of the build.
        build_date: Build date ``"YYYY-MM-DD"``.
        branch: Git branch of the build.
        version: Version of this record. Version 2 and later have
            GET_ACTIVE_ROWS.
        raw: The payload as it came (not compared). The three texts hold
            printing ASCII only; the bytes they were read from are here.
            Empty in a record that is not one reply as it came: a ``Device``
            empties it when its record follows a change of the active rows.
    """

    rows: int
    cols: int
    flags: FirmwareFlag
    git_sha: str
    build_date: str
    branch: str
    version: int = 1
    raw: bytes = field(default=b"", repr=False, compare=False)

    @property
    def panel_count(self) -> int:
        """Number of panels in the arena."""
        return self.rows * self.cols

    def __str__(self) -> str:
        """One-line description, e.g. ``"06a6f25 2x10 2026-09-12 main"``."""
        dirty = "*" if FirmwareFlag.DIRTY in self.flags else ""
        debug = " (debug)" if FirmwareFlag.DEBUG_BUILD in self.flags else ""
        return (
            f"{self.git_sha}{dirty} {self.rows}x{self.cols} {self.build_date} "
            f"{self.branch}{debug}"
        )


def decode_firmware_version(payload: bytes) -> FirmwareVersion:
    """Decode a GET_FIRMWARE_VERSION reply."""
    c = _Cursor(payload, "firmware version")
    version, rows, cols, flags = c.u8(), c.u8(), c.u8(), c.u8()
    return FirmwareVersion(
        rows=rows,
        cols=cols,
        flags=FirmwareFlag(flags),
        git_sha=c.text(8),
        build_date=c.text(10),
        branch=c.text(24),
        version=version,
        raw=bytes(payload),
    )


@dataclass(frozen=True)
class ActiveRows:
    """Reply to GET_ACTIVE_ROWS: the panel rows the controller drives.

    One build drives arenas with fewer rows than it was built for. Frames,
    patterns on the card and ``FirmwareVersion.rows`` follow this setting;
    rows above it are never addressed.

    Attributes:
        rows: Panel rows the controller drives now.
        build_rows: Panel rows the build can drive.
        cols: Panel columns.
        source: Where ``rows`` comes from.
    """

    rows: int
    build_rows: int
    cols: int
    source: RowsSource | int

    @property
    def stored(self) -> bool:
        """The number of rows is a stored setting (not the build's default)."""
        return self.source == RowsSource.STORED


def decode_active_rows(payload: bytes) -> ActiveRows:
    """Decode a GET_ACTIVE_ROWS reply."""
    c = _Cursor(payload, "active rows")
    rows, build_rows, cols, source = c.u8(), c.u8(), c.u8(), c.u8()
    if not 1 <= rows <= build_rows or cols == 0:
        raise ProtocolError(
            f"active rows: {rows} of {build_rows} rows, {cols} columns is not an arena"
        )
    return ActiveRows(rows, build_rows, cols, _member(RowsSource, source))


#: Version of the GET_METRONOME record this library reads.
METRONOME_RECORD_VERSION = 1


@dataclass(frozen=True)
class MetronomeStatus:
    """Reply to GET_METRONOME: counters of the clock that sends frames.

    The controller sends each frame as panel pairs, one pair on each tick of
    a fixed clock (the metronome), and samples its analog inputs between the
    ticks. The counters count from the controller's start, or from when they
    were last cleared (SET_METRONOME; ``ticks`` and ``samples`` are never
    cleared), and
    wrap at 32 bits: ``ticks`` after about 6 days.

    Attributes:
        sending: Frames are being sent.
        supply_sampled: The supply current is sampled (boards with the
            power input).
        analog_paused: The analog sampling is paused.
        metronome_hz: Ticks a second.
        ticks_per_frame: Ticks in one frame at the refresh rate.
        pairs_per_frame: Panel pairs in one frame.
        lost_ticks: Ticks that were lost (stops at 255).
        ticks: Ticks counted.
        frames: Frames sent.
        late_slots: Panel pairs sent later than their tick.
        skipped_slots: Panel pairs not sent.
        skipped_frames: Frames not sent.
        conversions: Analog conversions taken.
        conversions_skipped: Conversions skipped.
        conversions_missed: Conversions missed.
        samples: 1 ms analog samples stored.
        samples_held: Samples that repeat the one before.
        tick_isr_max_us: Longest tick interrupt in microseconds.
        frame_send_us: Duration of the last frame in microseconds.
    """

    sending: bool
    supply_sampled: bool
    analog_paused: bool
    metronome_hz: int
    ticks_per_frame: int
    pairs_per_frame: int
    lost_ticks: int
    ticks: int
    frames: int
    late_slots: int
    skipped_slots: int
    skipped_frames: int
    conversions: int
    conversions_skipped: int
    conversions_missed: int
    samples: int
    samples_held: int
    tick_isr_max_us: int
    frame_send_us: int


def decode_metronome(payload: bytes) -> MetronomeStatus:
    """Decode a GET_METRONOME reply (52 bytes).

    Raises:
        ProtocolError: The record has another version or is too short.
    """
    c = _Cursor(payload, "metronome")
    version, flags = c.u8(), c.u8()
    if version != METRONOME_RECORD_VERSION:
        raise ProtocolError(
            f"metronome: record version {version}, this library reads version "
            f"{METRONOME_RECORD_VERSION}"
        )
    return MetronomeStatus(
        sending=bool(flags & 0x01),
        supply_sampled=bool(flags & 0x02),
        analog_paused=bool(flags & 0x04),
        metronome_hz=c.u16(),
        ticks_per_frame=c.u16(),
        pairs_per_frame=c.u8(),
        lost_ticks=c.u8(),
        ticks=c.u32(),
        frames=c.u32(),
        late_slots=c.u32(),
        skipped_slots=c.u32(),
        skipped_frames=c.u32(),
        conversions=c.u32(),
        conversions_skipped=c.u32(),
        conversions_missed=c.u32(),
        samples=c.u32(),
        samples_held=c.u32(),
        tick_isr_max_us=c.u16(),
        frame_send_us=c.u16(),
    )


#: Version of the GET_POWER_INPUT record this library reads.
POWER_INPUT_RECORD_VERSION = 1


@dataclass(frozen=True)
class PowerSource:
    """One power data object a USB-C source offers.

    Attributes:
        raw: The 32-bit object as the source sent it.
    """

    raw: int

    @property
    def fixed(self) -> bool:
        """The object is a fixed supply (one voltage)."""
        return self.raw >> 30 == 0

    @property
    def millivolts(self) -> int | None:
        """Voltage of a fixed supply; None for another kind of object."""
        return ((self.raw >> 10) & 0x3FF) * 50 if self.fixed else None

    @property
    def milliamps(self) -> int | None:
        """Largest current of a fixed supply; None for another kind."""
        return (self.raw & 0x3FF) * 10 if self.fixed else None


@dataclass(frozen=True)
class PowerInputStatus:
    """Reply to GET_POWER_INPUT: the USB-C power input of the arena board.

    Attributes:
        chip: The USB-C chip answered when the controller started.
        power_good: The input switch reports power good.
        current_fresh: ``supply_ma`` is a recent reading. When False the
            number is an old one: do not use it.
        vbus_ok: Power arrives on the USB-C connector.
        contract: A Power Delivery contract is in force.
        pd_on: Power Delivery is on.
        sources_received: The source has sent its offers since Power
            Delivery was started.
        pd_state: State of the negotiation.
        cc_line: Configuration line in use (0 none, 1 or 2).
        type_c_current: Current the source advertises without Power
            Delivery (0 none, 1 default, 2 = 1.5 A, 3 = 3 A).
        supply_ma: Supply current in milliamps (nominal scale).
        contract_mv: Voltage of the contract in millivolts (meaningful
            while ``contract`` is True).
        contract_ma: Current of the contract in milliamps.
        requested_position: Position (1-based) of the offer asked for.
        messages_received: Power Delivery messages received.
        failed_transmissions: Messages the source did not acknowledge.
        hard_resets: Hard resets received.
        i2c_errors: Errors on the bus to the USB-C chip.
        power_good_drops: Times power good went low (stops at 255).
        sources: What the source offers.
        raw: The complete record, for fields added later.
    """

    chip: bool
    power_good: bool
    current_fresh: bool
    vbus_ok: bool
    contract: bool
    pd_on: bool
    sources_received: bool
    pd_state: PdState | int
    cc_line: int
    type_c_current: int
    supply_ma: int
    contract_mv: int
    contract_ma: int
    requested_position: int
    messages_received: int
    failed_transmissions: int
    hard_resets: int
    i2c_errors: int
    power_good_drops: int
    sources: tuple[PowerSource, ...]
    raw: bytes = field(default=b"", repr=False)

    @property
    def requested_source(self) -> PowerSource | None:
        """The offer that was asked for, or None if there is none.

        None while nothing was asked for (position 0) and when the position
        is not among ``sources``.
        """
        if 1 <= self.requested_position <= len(self.sources):
            return self.sources[self.requested_position - 1]
        return None


def decode_power_input(payload: bytes) -> PowerInputStatus:
    """Decode a GET_POWER_INPUT status record (24 bytes and the offers).

    Raises:
        ProtocolError: The record has another version or is too short.
    """
    c = _Cursor(payload, "power input")
    version, flags, state = c.u8(), c.u8(), c.u8()
    if version != POWER_INPUT_RECORD_VERSION:
        raise ProtocolError(
            f"power input: record version {version}, this library reads "
            f"version {POWER_INPUT_RECORD_VERSION}"
        )
    cc_line, type_c_current = c.u8(), c.u8()
    c.u8()  # device id of the USB-C chip
    c.u16()  # filtered current reading in converter counts x 16
    supply_ma, contract_mv, contract_ma = c.u16(), c.u16(), c.u16()
    requested_position, count = c.u8(), c.u8()
    messages_received, failed_transmissions = c.u16(), c.u8()
    hard_resets, i2c_errors, power_good_drops = c.u8(), c.u16(), c.u8()
    c.u8()  # type of the last message received
    return PowerInputStatus(
        chip=bool(flags & 0x01),
        power_good=bool(flags & 0x02),
        current_fresh=bool(flags & 0x04),
        vbus_ok=bool(flags & 0x08),
        contract=bool(flags & 0x10),
        pd_on=bool(flags & 0x20),
        sources_received=bool(flags & 0x40),
        pd_state=_member(PdState, state),
        cc_line=cc_line,
        type_c_current=type_c_current,
        supply_ma=supply_ma,
        contract_mv=contract_mv,
        contract_ma=contract_ma,
        requested_position=requested_position,
        messages_received=messages_received,
        failed_transmissions=failed_transmissions,
        hard_resets=hard_resets,
        i2c_errors=i2c_errors,
        power_good_drops=power_good_drops,
        sources=tuple(PowerSource(c.u32()) for _ in range(count)),
        raw=bytes(payload),
    )


@dataclass(frozen=True)
class FirmwareImageInfo:
    """Footer of the panel firmware image stored on the SD card.

    Attributes:
        magic: Image magic string.
        version: Panel firmware version string.
        crc32: CRC-32 of the image.
        size: Image size in bytes.
        raw: The payload as it came (not compared). The two texts hold
            printing ASCII only; the bytes they were read from are here.
    """

    magic: str
    version: str
    crc32: int
    size: int
    raw: bytes = field(default=b"", repr=False, compare=False)


def decode_firmware_info(payload: bytes) -> FirmwareImageInfo:
    """Decode a GET_FIRMWARE_INFO reply."""
    c = _Cursor(payload, "firmware image info")
    return FirmwareImageInfo(
        magic=c.text(8),
        version=c.text(16),
        crc32=c.u32(),
        size=c.u32(),
        raw=bytes(payload),
    )


# -- health ------------------------------------------------------------------


class HealthOp(IntEnum):
    """What the controller was doing (GET_HEALTH breadcrumb / slow-op codes)."""

    IDLE = 0
    SD_READ = 1
    SPI_FRAME = 2
    USB_WRITE = 3
    COMMAND = 4
    SD_OPEN = 5
    CMD_DISARM = 6
    CMD_PRELOAD = 7
    CMD_ARM = 8
    CMD_RESPOND = 9


class IsrId(IntEnum):
    """Interrupt handlers tracked by GET_HEALTH."""

    NONE = 0
    REFRESH = 1
    DMA = 2
    WATCHDOG = 3
    USB = 4
    SDHC = 5
    LPSPI = 6
    PIT = 7


def _op(value: int) -> HealthOp | int:
    return _member(HealthOp, value)


def _isr(value: int) -> IsrId | int:
    return _member(IsrId, value)


@dataclass(frozen=True)
class WatchdogStatus:
    """Watchdog and interrupt section of GET_HEALTH (payload version 2 and later).

    Attributes:
        prev_isr_last: Interrupt the previous boot was inside when it died.
        prev_isr_count: Interrupt entries in the previous boot.
        prev_pc: Program counter captured by the watchdog (if captured).
        prev_lr: Link register captured by the watchdog (if captured).
        flags: Raw watchdog flag bits.
        isr_last: Interrupt currently executing.
        isr_count: Interrupt entries this boot.
        kicks: Watchdog refreshes this boot.
    """

    prev_isr_last: IsrId | int
    prev_isr_count: int
    prev_pc: int
    prev_lr: int
    flags: int
    isr_last: IsrId | int
    isr_count: int
    kicks: int

    @property
    def armed(self) -> bool:
        """The watchdog is running."""
        return bool(self.flags & 0x01)

    @property
    def previous_reset_was_watchdog(self) -> bool:
        """The last reset was caused by the watchdog."""
        return bool(self.flags & 0x02)

    @property
    def previous_pc_captured(self) -> bool:
        """``prev_pc`` and ``prev_lr`` are valid."""
        return bool(self.flags & 0x04)

    @property
    def present(self) -> bool:
        """The build has the watchdog."""
        return bool(self.flags & 0x08)

    @property
    def long_window(self) -> bool:
        """The long timeout of a slow operation (30 s) is in force."""
        return bool(self.flags & 0x10)

    @property
    def starving(self) -> bool:
        """The watchdog is not refreshed, on request (a test of the reset)."""
        return bool(self.flags & 0x20)

    @property
    def setup_failed(self) -> bool:
        """The last change of the watchdog's settings failed: its state is unknown."""
        return bool(self.flags & 0x40)


@dataclass(frozen=True)
class WatchdogTimer:
    """The watchdog timer itself (GET_HEALTH payload versions 3 to 5).

    For finding out why a watchdog did or did not reset a controller; a
    program that only watches a controller does not need it. These are the
    timer's registers as the firmware read them. Counts and the timeout are
    in ticks of the watchdog's own clock, ``tick_hz`` a second.

    Attributes:
        cs_at_boot: Control register as found at the start, before the
            firmware set it.
        cs_now: Control register now.
        tick_hz: Rate of the watchdog's clock in Hz that the firmware works
            with: measured at the start (about 127), or its default of 127
            where the measurement failed (``verify`` bit 3). None before
            version 4.
        timeout_ticks: Timeout register now: the time the firmware asks for
            plus its allowance of ``WATCHDOG_OFFSET_TICKS``. None before
            version 4.
        verify: Result bits of the last check of the settings: bit 0 the
            timer was slow to take them (no fault), bit 1 it is not enabled
            as asked, bit 2 its timeout is not the one asked, bit 3 the
            clock rate is the default, not measured, bit 4 the other unlock
            key was needed. None before version 4.
        count_before_max: Largest counter value read just before a refresh.
            The firmware records the four counts to find out why the timer
            expires early by its allowance; they are not times between
            refreshes. None before version 5.
        count_after_min: Smallest counter value read just after a refresh.
            None before version 5.
        count_after_max: Largest counter value read just after a refresh.
            None before version 5.
        count_now: The counter now. None before version 5.
    """

    cs_at_boot: int
    cs_now: int
    tick_hz: int | None = None
    timeout_ticks: int | None = None
    verify: int | None = None
    count_before_max: int | None = None
    count_after_min: int | None = None
    count_after_max: int | None = None
    count_now: int | None = None

    @property
    def set_as_asked(self) -> bool | None:
        """The timer is enabled and timed as the firmware asked (None: not known)."""
        return None if self.verify is None else not self.verify & 0x06

    @property
    def rate_measured(self) -> bool | None:
        """``tick_hz`` was measured; False: it is the firmware's default."""
        return None if self.verify is None else not self.verify & 0x08

    @property
    def timeout_s(self) -> float | None:
        """Time from the last refresh to a reset, in seconds, by the firmware's rule.

        ``(timeout_ticks - WATCHDOG_OFFSET_TICKS) / tick_hz``: 2 s in normal
        work, 30 s during a slow operation. The firmware found on the bench
        that the timer expires that many ticks early and sets the register
        to allow for it. An estimate where ``rate_measured`` is False. None
        before version 4 and for a register below the allowance.
        """
        if not self.tick_hz or self.timeout_ticks is None:
            return None
        if self.timeout_ticks < WATCHDOG_OFFSET_TICKS:
            return None
        return (self.timeout_ticks - WATCHDOG_OFFSET_TICKS) / self.tick_hz


class _At:
    """A fixed-layout section at a fixed offset of a payload."""

    def __init__(self, offset: int, fmt: str) -> None:
        self.offset = offset
        self._struct = struct.Struct(fmt)
        self.size = self._struct.size

    def unpack_from(self, payload: bytes) -> tuple[int, ...]:
        return self._struct.unpack_from(payload, self.offset)


#: Ticks the firmware adds to the watchdog's timeout register: on the bench
#: the timer expired this many ticks early (firmware ``Health.h``).
WATCHDOG_OFFSET_TICKS = 190

#: The watchdog timer sections of a GET_HEALTH payload: versions 3, 4 and 5.
_HEALTH_WDOG_CS = _At(89, "<II")
_HEALTH_WDOG_TIMING = _At(97, "<IIB")
_HEALTH_WDOG_COUNTS = _At(106, "<4H")
#: The load estimate of a GET_HEALTH payload of version 6 or later.
_HEALTH_LOAD = _At(114, "<8HI3H")


def _watchdog_timer(payload: bytes, version: int) -> WatchdogTimer:
    """The timer sections a payload of this version (3 or later) must hold."""

    def section(at: _At) -> tuple[int, ...]:
        if len(payload) < at.offset + at.size:
            raise ProtocolError(
                f"health: version {version} is {len(payload)} bytes, too short "
                "for its watchdog timer sections"
            )
        return at.unpack_from(payload)

    cs_at_boot, cs_now = section(_HEALTH_WDOG_CS)
    timer = WatchdogTimer(cs_at_boot=cs_at_boot, cs_now=cs_now)
    if version >= 4:
        tick_hz, timeout_ticks, verify = section(_HEALTH_WDOG_TIMING)
        timer = replace(
            timer, tick_hz=tick_hz, timeout_ticks=timeout_ticks, verify=verify
        )
    if version >= 5:
        before_max, after_min, after_max, now = section(_HEALTH_WDOG_COUNTS)
        timer = replace(
            timer,
            count_before_max=before_max,
            count_after_min=after_min,
            count_after_max=after_max,
            count_now=now,
        )
    return timer


@dataclass(frozen=True)
class HealthLoad:
    """Estimate of the processor load over the last window of about 1 s.

    Shares are in permille of the window (1000 = no idle time).

    Attributes:
        busy_permille: Time not spent idle.
        busy_permille_max: Highest ``busy_permille`` since the start.
        isr_permille: Time in interrupts (part of ``busy_permille``).
        input_permille: Time reading commands.
        commands_permille: Time carrying out commands.
        display_permille: Time reading frames and sending them to panels.
        background_permille: Time in background work.
        output_permille: Time writing replies.
        loops_per_s: Main-loop iterations a second.
        window_ms: Length of the window (1000 when healthy).
        windows: Windows completed since the start (stops at 65535); 0 means
            no estimate yet (every share is 0).
        windows_dropped: Windows discarded because one step ran too long.
    """

    busy_permille: int
    busy_permille_max: int
    isr_permille: int
    input_permille: int
    commands_permille: int
    display_permille: int
    background_permille: int
    output_permille: int
    loops_per_s: int
    window_ms: int
    windows: int
    windows_dropped: int


@dataclass(frozen=True)
class Health:
    """Controller health counters (GET_HEALTH).

    Counters are cumulative since boot; nothing is cleared by reading. The
    "previous" fields describe the boot before the last reset (they survive a
    software or watchdog reset, not a power cycle).

    Attributes:
        version: Payload schema version.
        sd_mounted: An SD card is mounted.
        pattern_open: A pattern file is open.
        display_active: The display is running (state is not ALL_OFF).
        breadcrumb_valid: The ``previous_*`` fields are meaningful.
        uptime_ms: Milliseconds since boot (wraps after ~49.7 days).
        loop_count: Main-loop iterations since boot.
        loop_max_us: Longest main-loop iteration since boot.
        loop_max_1s_us: Longest iteration in the last full second.
        sd_reads: Frame reads from the SD card since boot.
        sd_read_max_us: Longest frame read since boot.
        sd_error: SD driver error code (0 = none).
        sd_error_data: SD driver error data.
        frames_sent: Frames pushed to the panels (same as GET_FRAMES_SENT).
        refresh_isr_count: Refresh-timer interrupts since boot.
        frame_position_commands: SET_FRAME_POSITION commands received.
        state: Current controller state.
        current_frame: Current frame index.
        reset_cause: Raw reset-cause register captured at boot.
        previous_op: What the previous boot was doing last.
        previous_op_us: Timestamp of that operation (µs).
        previous_op_arg: Opcode, when ``previous_op`` is a command.
        previous_slow_op: Slowest operation of the previous boot.
        previous_slow_us: Its duration (µs).
        slow_op: Slowest operation of this boot.
        slow_us: Its duration (µs).
        watchdog: Watchdog section (payload version 2+), else None.
        raw: The complete payload, for fields added in later versions.
        load: Processor load estimate (payload version 6+), else None.
        watchdog_timer: The watchdog timer's registers and counts (payload
            version 3+), else None.
    """

    version: int
    sd_mounted: bool
    pattern_open: bool
    display_active: bool
    breadcrumb_valid: bool
    uptime_ms: int
    loop_count: int
    loop_max_us: int
    loop_max_1s_us: int
    sd_reads: int
    sd_read_max_us: int
    sd_error: int
    sd_error_data: int
    frames_sent: int
    refresh_isr_count: int
    frame_position_commands: int
    state: ArenaState | int
    current_frame: int
    reset_cause: int
    previous_op: HealthOp | int
    previous_op_us: int
    previous_op_arg: int | None = None
    previous_slow_op: HealthOp | int | None = None
    previous_slow_us: int | None = None
    slow_op: HealthOp | int | None = None
    slow_us: int | None = None
    watchdog: WatchdogStatus | None = None
    raw: bytes = field(default=b"", repr=False)
    load: HealthLoad | None = None
    watchdog_timer: WatchdogTimer | None = None


def decode_health(payload: bytes) -> Health:
    """Decode a GET_HEALTH reply of any payload version (55 bytes or more)."""
    c = _Cursor(payload, "health")
    version, flags = c.u8(), c.u8()
    base: dict[str, object] = {
        "version": version,
        "sd_mounted": bool(flags & 0x01),
        "pattern_open": bool(flags & 0x02),
        "display_active": bool(flags & 0x04),
        "breadcrumb_valid": bool(flags & 0x08),
        "uptime_ms": c.u32(),
        "loop_count": c.u32(),
        "loop_max_us": c.u32(),
        "loop_max_1s_us": c.u32(),
        "sd_reads": c.u32(),
        "sd_read_max_us": c.u32(),
        "sd_error": c.u8(),
        "sd_error_data": c.u32(),
        "frames_sent": c.u32(),
        "refresh_isr_count": c.u32(),
        "frame_position_commands": c.u32(),
    }
    state = c.u8()
    try:
        base["state"] = ArenaState(state)
    except ValueError:
        base["state"] = state
    base["current_frame"] = c.u16()
    base["reset_cause"] = c.u32()
    base["previous_op"] = _op(c.u8())
    base["previous_op_us"] = c.u32()
    if c.remaining >= 11:
        base["previous_op_arg"] = c.u8()
        base["previous_slow_op"] = _op(c.u8())
        base["previous_slow_us"] = c.u32()
        base["slow_op"] = _op(c.u8())
        base["slow_us"] = c.u32()
    if c.remaining >= 23:
        base["watchdog"] = WatchdogStatus(
            prev_isr_last=_isr(c.u8()),
            prev_isr_count=c.u32(),
            prev_pc=c.u32(),
            prev_lr=c.u32(),
            flags=c.u8(),
            isr_last=_isr(c.u8()),
            isr_count=c.u32(),
            kicks=c.u32(),
        )
    if version >= 3:
        base["watchdog_timer"] = _watchdog_timer(payload, version)
    if version >= 6:
        # At a fixed place: the sections before it never move.
        if len(payload) < _HEALTH_LOAD.offset + _HEALTH_LOAD.size:
            raise ProtocolError(
                f"health: version {version} is {len(payload)} bytes, too short "
                "for its load estimate"
            )
        base["load"] = HealthLoad(*_HEALTH_LOAD.unpack_from(payload))
    return Health(raw=bytes(payload), **base)  # type: ignore[arg-type]


@dataclass(frozen=True)
class CrashReport:
    """Last CPU fault recorded by the Teensy core (GET_CRASHREPORT).

    Attributes:
        raw: The reply as it came (128 bytes), of which the first 44 are
            the fault record read here.
        length: Record length word (11 words when a fault was recorded).
        ipsr: Exception number of the fault.
        cfsr: Configurable fault status register.
        hfsr: Hard fault status register.
        mmfar: MemManage fault address.
        bfar: Bus fault address.
        return_address: Address of the faulting instruction.
        xpsr: Program status register.
        temperature_c: CPU temperature at the fault.
        time: RTC time of the fault.
        crc: Check word of the record (the Teensy core's own check; this
            library does not verify it). None only in a record that was made
            without it. Not compared by itself: it is part of ``raw``.
    """

    raw: bytes = field(repr=False)
    length: int
    ipsr: int
    cfsr: int
    hfsr: int
    mmfar: int
    bfar: int
    return_address: int
    xpsr: int
    temperature_c: float
    time: int
    crc: int | None = field(default=None, compare=False)

    @property
    def present(self) -> bool:
        """A fault has been recorded."""
        return self.length in (11, 44) and self.ipsr != 0

    @property
    def fault_name(self) -> str | None:
        """Name of the fault type, or None if no fault is recorded.

        ``crash_fault_name(report.ipsr)`` names the number whatever the rest
        of the record says.
        """
        return crash_fault_name(self.ipsr) if self.present else None


_FAULT_NAMES = {3: "HardFault", 4: "MemManage", 5: "BusFault", 6: "UsageFault"}

CRASH_REPORT_SIZE = 128
"""Bytes of a GET_CRASHREPORT reply (the fault record is the first 44)."""


def crash_fault_name(ipsr: int) -> str | None:
    """Name of the CPU exception number ``ipsr`` of a crash report.

    ``"HardFault"``, ``"MemManage"``, ``"BusFault"`` and ``"UsageFault"`` for
    3 to 6, ``"exception_N"`` for another number (the spelling of the lab's
    JavaScript tools, so a report reads the same from both), None for 0 (no
    exception).
    """
    if not ipsr:
        return None
    return _FAULT_NAMES.get(ipsr, f"exception_{ipsr}")


def decode_crash_report(payload: bytes) -> CrashReport:
    """Decode a GET_CRASHREPORT reply (128 bytes; the fault record is 44).

    Raises:
        ProtocolError: The reply is shorter than the 128 bytes the firmware
            sends: a reply that was cut, also when the fault record itself
            is whole.
    """
    c = _Cursor(payload, "crash report")
    if len(payload) < CRASH_REPORT_SIZE:
        raise ProtocolError(
            f"crash report: payload too short ({len(payload)} bytes, the reply "
            f"is {CRASH_REPORT_SIZE})"
        )
    length, ipsr, cfsr, hfsr, mmfar, bfar, ret, xpsr = (c.u32() for _ in range(8))
    temperature = float(c.take("f")[0])
    time = c.u32()
    return CrashReport(
        raw=bytes(payload),
        length=length,
        ipsr=ipsr,
        cfsr=cfsr,
        hfsr=hfsr,
        mmfar=mmfar,
        bfar=bfar,
        return_address=ret,
        xpsr=xpsr,
        temperature_c=temperature,
        time=time,
        crc=c.u32(),
    )


@dataclass(frozen=True)
class SdInfo:
    """SD card identity and geometry (GET_SD_INFO).

    Attributes:
        mounted: A card is mounted (other fields are zero otherwise).
        cid_valid: ``cid`` was read.
        csd_valid: ``sectors`` was read.
        card_type: 0 none, 1 SD1, 2 SD2, 3 SDHC/SDXC.
        fat_type: 12, 16 or 32 for FAT, 64 for exFAT, 0 unknown.
        sectors: Capacity in 512-byte sectors.
        bytes_per_cluster: Cluster size.
        cid: Raw 16-byte card identification register.
        legacy_seek: SD diagnostic switch: legacy seek requested.
        no_same_index_skip: SD diagnostic switch: same-index skip disabled.
        legacy_seek_applied: Legacy seek is in force for the open file.
        raw: The payload as it came (not compared), for a tool that shows
            the record's version byte or its flag bytes.
    """

    mounted: bool
    cid_valid: bool
    csd_valid: bool
    card_type: int
    fat_type: int
    sectors: int
    bytes_per_cluster: int
    cid: bytes
    legacy_seek: bool
    no_same_index_skip: bool
    legacy_seek_applied: bool
    raw: bytes = field(default=b"", repr=False, compare=False)

    @property
    def capacity_bytes(self) -> int:
        """Card capacity in bytes."""
        return self.sectors * 512

    @property
    def manufacturer_id(self) -> int:
        """Manufacturer id from the CID register."""
        return self.cid[0]

    @property
    def product_name(self) -> str:
        """Product name from the CID register."""
        return self.cid[3:8].decode("ascii", errors="replace").strip()

    @property
    def serial_number(self) -> int:
        """Product serial number from the CID register."""
        return int.from_bytes(self.cid[9:13], "big")


#: Version of the GET_SD_INFO record this library reads.
SD_INFO_VERSION = 1


def decode_sd_info(payload: bytes) -> SdInfo:
    """Decode a GET_SD_INFO reply (also valid when the status reports no card).

    Raises:
        ProtocolError: If the record is cut or has another version.
    """
    c = _Cursor(payload, "SD info")
    version = c.u8()
    if version != SD_INFO_VERSION:
        raise ProtocolError(
            f"SD info record version {version}, this library reads {SD_INFO_VERSION}"
        )
    flags = c.u8()
    card_type, fat_type = c.u8(), c.u8()
    sectors, cluster = c.u32(), c.u32()
    cid = c.raw(16)
    c.u8()  # SD status maintenance bits (not read by this firmware)
    diag = c.u8()
    return SdInfo(
        mounted=bool(flags & 0x01),
        cid_valid=bool(flags & 0x02),
        csd_valid=bool(flags & 0x04),
        card_type=card_type,
        fat_type=fat_type,
        sectors=sectors,
        bytes_per_cluster=cluster,
        cid=cid,
        legacy_seek=bool(diag & 0x01),
        no_same_index_skip=bool(diag & 0x02),
        legacy_seek_applied=bool(diag & 0x04),
        raw=bytes(payload),
    )


def decode_sd_diag(payload: bytes) -> tuple[bool, bool]:
    """Decode a SET_SD_DIAG reply into (legacy_seek, no_same_index_skip)."""
    flags = decode_u8(payload, "SD diag flags")
    return bool(flags & 0x01), bool(flags & 0x02)


# -- the panels as a fleet ---------------------------------------------------

#: Version of the panel inventory page, the identity summary, the reply
#: statistics and the panel tail table this library reads (all are 1).
PANEL_RECORD_VERSION = 1


def _version(c: _Cursor, what: str) -> None:
    version = c.u8()
    if version != PANEL_RECORD_VERSION:
        raise ProtocolError(
            f"{what}: record version {version}, this library reads version "
            f"{PANEL_RECORD_VERSION}"
        )


#: Statuses of a panel that answered the presence scan.
_PANEL_ANSWERED = (
    PanelStatus.PRESENT,
    PanelStatus.FW_MATCH,
    PanelStatus.FW_DIFFERS,
    PanelStatus.FW_NO_REFERENCE,
    PanelStatus.FW_FAILED,
)


@dataclass(frozen=True)
class PanelEntry:
    """One panel of the panel inventory.

    Attributes:
        panel: Panel number (the first panel is 1).
        status: What the inventory knows about the panel.
        crc32: Fingerprint of the panel's firmware; 0 unless ``status`` is
            one of the fingerprinted ones.
    """

    panel: int
    status: PanelStatus | int
    crc32: int

    @property
    def present(self) -> bool:
        """The panel answered the presence scan (False for an unknown status)."""
        return self.status in _PANEL_ANSWERED

    @property
    def status_name(self) -> str:
        """The status in words, e.g. ``"fw_match"``; ``"status 9"`` if unknown."""
        if isinstance(self.status, PanelStatus):
            return self.status.name.lower()
        return f"status {self.status}"

    @property
    def fingerprinted(self) -> bool:
        """``crc32`` is a fingerprint of the panel's firmware."""
        return self.status in (
            PanelStatus.FW_MATCH,
            PanelStatus.FW_DIFFERS,
            PanelStatus.FW_NO_REFERENCE,
        )


@dataclass(frozen=True)
class PanelInventory:
    """The panel inventory, or one page of it (GET_PANEL_INVENTORY).

    Attributes:
        panel_count: Panels of the rows the controller drives.
        flags: What the inventory holds.
        first: Index (0-based) of the first panel of ``entries``.
        reference_crc32: CRC of the panel image stored on the controller (0
            if there is none).
        fingerprint_length: Bytes of panel firmware each fingerprint covers.
        age_ms: Milliseconds since the presence scan finished.
        scan_id: Changes with every presence scan. Pages of one inventory
            carry the same number.
        entries: The panels, in order.
    """

    panel_count: int
    flags: PanelInventoryFlag
    first: int
    reference_crc32: int
    fingerprint_length: int
    age_ms: int
    scan_id: int
    entries: tuple[PanelEntry, ...]

    @property
    def complete(self) -> bool:
        """``entries`` holds every panel (not one page of several)."""
        return self.first == 0 and len(self.entries) == self.panel_count

    @property
    def settled(self) -> bool:
        """A presence scan is done and no scan or sweep is still due."""
        busy = PanelInventoryFlag.BOOT_SCAN_PENDING | PanelInventoryFlag.FP_IN_PROGRESS
        return PanelInventoryFlag.PRESENCE_VALID in self.flags and not self.flags & busy

    @property
    def present(self) -> tuple[int, ...]:
        """Numbers of the panels that answered."""
        return tuple(e.panel for e in self.entries if e.present)

    @property
    def absent(self) -> tuple[int, ...]:
        """Numbers of the panels that did not answer."""
        return tuple(e.panel for e in self.entries if e.status == PanelStatus.ABSENT)

    @property
    def fingerprints(self) -> dict[int, int]:
        """Panel number -> firmware fingerprint, where the inventory holds one.

        Empty until a fingerprint sweep has completed. Without a stored panel
        image (``PanelInventoryFlag.FP_PREFIX``) a fingerprint covers only the
        start of the firmware: two different images can share it.
        """
        if PanelInventoryFlag.FP_VALID not in self.flags or not self.fingerprint_length:
            return {}
        return {e.panel: e.crc32 for e in self.entries if e.fingerprinted}


def decode_panel_inventory(payload: bytes) -> PanelInventory:
    """Decode one page of the panel inventory (reply to 0xD0 and 0xD1).

    Raises:
        ProtocolError: The page has another version, its length does not fit
            the number of panels it names, or it names panels the arena does
            not have.
    """
    c = _Cursor(payload, "panel inventory")
    _version(c, "panel inventory")
    panel_count, flags, first, n = c.u8(), c.u8(), c.u8(), c.u8()
    reference, length, age_ms, scan_id = c.u32(), c.u32(), c.u32(), c.u8()
    if n > INVENTORY_PAGE_PANELS or first + n > panel_count:
        raise ProtocolError(
            f"panel inventory: a page of {n} panels from index {first} does not "
            f"fit {panel_count} panels in pages of {INVENTORY_PAGE_PANELS}"
        )
    if c.remaining != 5 * n:
        raise ProtocolError(
            f"panel inventory: {c.remaining} bytes for {n} panels of 5 bytes each"
        )
    entries = tuple(
        PanelEntry(first + k + 1, _member(PanelStatus, c.u8()), c.u32())
        for k in range(n)
    )
    return PanelInventory(
        panel_count=panel_count,
        flags=PanelInventoryFlag(flags),
        first=first,
        reference_crc32=reference,
        fingerprint_length=length,
        age_ms=age_ms,
        scan_id=scan_id,
        entries=entries,
    )


@dataclass(frozen=True)
class PanelIdentitySummary:
    """Where the identity sweep stands (GET_PANEL_IDENTITY without a panel).

    Attributes:
        completed: A sweep has completed.
        running: A sweep runs, or waits while the display runs.
        panel_count: Panels of the rows the controller drives.
        panels_read: Panels whose three pages were read.
        sweep_id: Number of the sweep.
        panel_in_progress: Panel being read (0 = none).
        age_ms: Milliseconds since the sweep ended.
    """

    completed: bool
    running: bool
    panel_count: int
    panels_read: int
    sweep_id: int
    panel_in_progress: int
    age_ms: int


def decode_panel_identity_summary(payload: bytes) -> PanelIdentitySummary:
    """Decode the summary of the identity sweep (10 bytes)."""
    c = _Cursor(payload, "panel identity summary")
    _version(c, "panel identity summary")
    flags = c.u8()
    return PanelIdentitySummary(
        completed=bool(flags & 0x01),
        running=bool(flags & 0x02),
        panel_count=c.u8(),
        panels_read=c.u8(),
        sweep_id=c.u8(),
        panel_in_progress=c.u8(),
        age_ms=c.u32(),
    )


Windows = tuple[int, int, int, int]
"""A panel's table of four bank windows, as the panel reports it."""

_PAGE_SIZE = 20


def _windows(page: bytes, at: int) -> Windows:
    a, b, c, d = struct.unpack_from("<4H", page, at)
    return (a, b, c, d)


@dataclass(frozen=True)
class PanelScanSettings:
    """A panel's scan mode and standard window table (identity page 0).

    Attributes:
        applied: The panel applied its settings.
        active_equals_stored: What is in force is what the panel stores.
        active_is_build_default: What is in force is the default of the
            panel's firmware.
        store_failed: The panel could not store its settings.
        active_mode: Scan mode in force (a ``PanelScanMode`` value).
        active_windows: Window table in force.
        stored_mode: Stored scan mode; None if the panel stores none.
        stored_windows: Stored window table; None if the panel stores none.
    """

    applied: bool
    active_equals_stored: bool
    active_is_build_default: bool
    store_failed: bool
    active_mode: int
    active_windows: Windows
    stored_mode: int | None
    stored_windows: Windows | None


@dataclass(frozen=True)
class PanelTriggerSettings:
    """A panel's Triggered window table and trigger edge (identity page 1).

    Attributes:
        applied: The panel applied its settings.
        table_set: A Triggered table was set (else it follows the standard
            table).
        active_equals_stored: What is in force is what the panel stores.
        store_failed: The panel could not store its settings.
        rising_edge: The panel triggers on the rising edge.
        windows: Window table in force.
        stored_rising_edge: Stored edge; None if the panel stores none.
        stored_windows: Stored window table; None if the panel stores none.
    """

    applied: bool
    table_set: bool
    active_equals_stored: bool
    store_failed: bool
    rising_edge: bool
    windows: Windows
    stored_rising_edge: bool | None
    stored_windows: Windows | None


@dataclass(frozen=True)
class PanelLabel:
    """A panel's chip id, label and configuration checksum (identity page 2).

    Attributes:
        chip_id: Unique id of the panel's processor, 16 hexadecimal digits.
        has_label: The panel carries a label (type, serial number, date).
        panel_type: Panel type of the label; None without a label.
        serial: Serial number of the label; None without a label.
        date: Date of the label; None without a label or a date.
        checksum: Checksum of the panel's configuration: of the scan mode,
            the standard table, the Triggered table and the trigger edge
            that are in force. For a quick comparison of panels; two
            configurations can share a checksum.
        applied: The scan runs the configuration the checksum is of.
        store_failed: The last store or erase of the label failed.
    """

    chip_id: str
    has_label: bool
    panel_type: int | None
    serial: int | None
    date: datetime.date | None
    checksum: int
    applied: bool
    store_failed: bool


def _scan_page(page: bytes) -> PanelScanSettings | None:
    if page[0] != 1:
        return None
    flags = page[1]
    stored = bool(flags & 0x02) and page[11] != 0xFF
    return PanelScanSettings(
        applied=bool(flags & 0x01),
        active_equals_stored=bool(flags & 0x04),
        active_is_build_default=bool(flags & 0x08),
        store_failed=bool(flags & 0x10),
        active_mode=page[2],
        active_windows=_windows(page, 3),
        stored_mode=page[11] if stored else None,
        stored_windows=_windows(page, 12) if stored else None,
    )


def _trigger_page(page: bytes) -> PanelTriggerSettings | None:
    if page[0] != 2:
        return None
    flags = page[1]
    stored = bool(flags & 0x02) and page[11] != 0xFF
    return PanelTriggerSettings(
        applied=bool(flags & 0x01),
        table_set=not flags & 0x08,
        active_equals_stored=bool(flags & 0x04),
        store_failed=bool(flags & 0x10),
        rising_edge=bool(page[2] & 0x01),
        windows=_windows(page, 3),
        stored_rising_edge=bool(page[11] & 0x01) if stored else None,
        stored_windows=_windows(page, 12) if stored else None,
    )


def _label_page(page: bytes) -> PanelLabel | None:
    if page[0] != 3:
        return None
    has_label = bool(page[1] & 0x02)
    panel_type, serial, days, checksum = struct.unpack_from("<HIHH", page, 10)
    date = None
    if has_label and days:
        date = _LABEL_EPOCH + datetime.timedelta(days=days)
    return PanelLabel(
        chip_id=page[2:10].hex().upper(),
        has_label=has_label,
        panel_type=panel_type if has_label else None,
        serial=serial if has_label else None,
        date=date,
        checksum=checksum,
        applied=bool(page[1] & 0x01),
        store_failed=bool(page[1] & 0x10),
    )


def _settings_page(payload: bytes, page: int) -> bytes:
    """The page of a GET_PANEL_BANK_WINDOWS reply, after its checks."""
    if len(payload) != 1 + _PAGE_SIZE:
        raise ProtocolError(
            f"panel settings: {len(payload)} bytes, expected {1 + _PAGE_SIZE}"
        )
    if payload[0] != 0:
        raise ProtocolError(
            f"panel settings: the panel answered with status {payload[0]}"
        )
    if payload[1] != page + 1:
        # Panel firmware without pages answers every page with page 0.
        raise ProtocolError(
            f"panel settings: asked for page {page} (format {page + 1}), the panel "
            f"sent format {payload[1]}: its firmware does not have this page"
        )
    return payload[1:]


def decode_panel_scan_settings(payload: bytes) -> PanelScanSettings:
    """Decode page 0 of a GET_PANEL_BANK_WINDOWS reply (21 bytes).

    Raises:
        ProtocolError: The reply has another length, the panel answered
            with an error status, or the page has another format.
    """
    scan = _scan_page(_settings_page(payload, 0))
    if scan is None:
        raise ProtocolError("panel settings: page 0 was not read")
    return scan


def decode_panel_trigger_settings(payload: bytes) -> PanelTriggerSettings:
    """Decode page 1 of a GET_PANEL_BANK_WINDOWS reply (21 bytes).

    Raises:
        ProtocolError: The reply has another length, the panel answered
            with an error status, or the page has another format (panel
            firmware without pages sends page 0).
    """
    trigger = _trigger_page(_settings_page(payload, 1))
    if trigger is None:
        raise ProtocolError("panel settings: page 1 was not read")
    return trigger


def decode_panel_label(payload: bytes) -> PanelLabel:
    """Decode page 2 of a GET_PANEL_BANK_WINDOWS reply (21 bytes).

    Raises:
        ProtocolError: The reply has another length, the panel answered
            with an error status, or the page has another format (panel
            firmware without pages sends page 0).
    """
    label = _label_page(_settings_page(payload, 2))
    if label is None:
        raise ProtocolError("panel settings: page 2 was not read")
    return label


@dataclass(frozen=True)
class PanelWrite:
    """Reply to a command that writes a setting to panels.

    The controller read every panel of the range back and compared.

    Attributes:
        first: First panel of the range (the first panel is 1).
        last: Last panel of the range.
        results: What the controller found for each panel of the range, the
            first panel first. A value the library does not name is kept as
            a number.
    """

    first: int
    last: int
    results: tuple[PanelWriteResult | int, ...]

    @property
    def ok(self) -> bool:
        """Every panel of the range holds what was asked for."""
        return all(result == PanelWriteResult.OK for result in self.results)

    @property
    def failed(self) -> dict[int, PanelWriteResult | int]:
        """The panels whose result is not ``OK``, each with its result.

        Such a panel is not known to be as asked, and not known to be as
        before either: a table can be in force and not stored, and after
        ``NO_REPLY`` nothing is known. Read the panel (``scan_settings`` and
        the others) before you decide what to do.
        """
        return {
            self.first + i: result
            for i, result in enumerate(self.results)
            if result != PanelWriteResult.OK
        }


def decode_panel_write(payload: bytes) -> PanelWrite:
    """Decode the reply of a command that writes a setting to panels.

    SET_PANEL_BANK_WINDOWS, SET_PANEL_TRIG_WINDOWS and SET_PANEL_INFO reply
    alike: ``first``, ``last``, the number of panels that are as asked, then one
    result byte for each panel of the range.

    Raises:
        ProtocolError: The length does not fit the range the reply names,
            or its count of good panels does not fit its results.
    """
    if len(payload) < 4:
        raise ProtocolError(f"panel write: {len(payload)} bytes, expected 4 or more")
    first, last, good = payload[0], payload[1], payload[2]
    if not 1 <= first <= last or len(payload) != 3 + last - first + 1:
        raise ProtocolError(
            f"panel write: {len(payload)} bytes for panels {first} to {last}"
        )
    results: list[PanelWriteResult | int] = []
    for value in payload[3:]:
        try:
            results.append(PanelWriteResult(value))
        except ValueError:
            results.append(value)
    if good != results.count(PanelWriteResult.OK):
        raise ProtocolError(
            f"panel write: the reply counts {good} good panels, its results "
            f"have {results.count(PanelWriteResult.OK)}"
        )
    return PanelWrite(first=first, last=last, results=tuple(results))


@dataclass(frozen=True)
class PanelIdentity:
    """What one panel said about itself in the last identity sweep.

    Attributes:
        asked: The panel was asked in this sweep.
        wrong_format: A page came back in another format: the panel's
            firmware is older than these pages.
        panel_status: The panel answered with an error status.
        stale: A command wrote to the panel after the sweep, so its pages
            were dropped: sweep again.
        sweep_id: Number of the sweep.
        scan: Scan mode and standard window table; None if not read.
        trigger: Triggered window table and edge; None if not read.
        label: Chip id, label and configuration checksum; None if not read.
    """

    asked: bool
    wrong_format: bool
    panel_status: bool
    stale: bool
    sweep_id: int
    scan: PanelScanSettings | None
    trigger: PanelTriggerSettings | None
    label: PanelLabel | None

    @property
    def read(self) -> bool:
        """All three pages were read."""
        return None not in (self.scan, self.trigger, self.label)


def decode_panel_identity(payload: bytes) -> PanelIdentity:
    """Decode one panel's identity record (62 bytes).

    Raises:
        ProtocolError: The record has another length (it carries no version).
    """
    if len(payload) != 2 + 3 * _PAGE_SIZE:
        raise ProtocolError(
            f"panel identity: {len(payload)} bytes, expected {2 + 3 * _PAGE_SIZE}"
        )
    c = _Cursor(payload, "panel identity")
    state, sweep_id = c.u8(), c.u8()
    pages = [c.raw(_PAGE_SIZE) for _ in range(3)]
    return PanelIdentity(
        asked=bool(state & 0x08),
        wrong_format=bool(state & 0x10),
        panel_status=bool(state & 0x20),
        stale=bool(state & 0x40),
        sweep_id=sweep_id,
        scan=_scan_page(pages[0]) if state & 0x01 else None,
        trigger=_trigger_page(pages[1]) if state & 0x02 else None,
        label=_label_page(pages[2]) if state & 0x04 else None,
    )


@dataclass(frozen=True)
class PanelReplyStats:
    """Counters of the panel reply check (GET_PANEL_REPLY_STATS).

    Every panel answers a frame with a short reply that says what it
    received before. The controller compares it with what it sent.

    Attributes:
        check_on: The check is on.
        panels: Panels of the rows the controller drives.
        checked: Replies judged: ``match``, the six kinds below and
            ``absent`` together.
        match: Replies that confirm the block the controller sent.
        empty: The panel answered that it took no block (``81 00 00``): it
            refused the block before, started again since, or was still
            busy with it.
        no_reply: Nothing drove the return line (all zeros or all ones): no
            panel, no power, or a fault on the way back.
        mismatch: The panel confirmed something else than was sent.
        psram_empty: As ``empty``, after one of the short blocks that play a
            frame from the panels' own memory. The firmware keeps these
            three apart: they are not settled as errors.
        psram_no_reply: As ``no_reply``, after such a block.
        psram_mismatch: As ``mismatch``, after such a block.
        absent: "No reply" from a position the last presence scan found
            empty: not an error.
        unchecked: Replies not judged, because the controller did not know
            what the panel received last (the first frame after a start,
            after single-panel traffic, and the like).
        shift: Of ``match``, how many matched with the reply shifted by 0, 1
            and 2 bits (the return path delays it at high SPI clocks).
        last_bad_panel: Number of the panel with the last bad reply; None if
            there was none since the counters were cleared.
        last_bad_class: Kind of that reply (1 empty, 2 none, 3 mismatch);
            None if there was none.
        last_bad_received: First 4 bytes of that reply as received.
        last_bad_expected: The 3 bytes that were expected.
        last_bad_ms: Controller time of that reply in milliseconds.
        bad_per_panel: Bad replies of each panel of the build, the first
            panel first.

    The counters are 32 bits wide and wrap: compare two readings instead of
    clearing them.
    """

    check_on: bool
    panels: int
    checked: int
    match: int
    empty: int
    no_reply: int
    mismatch: int
    psram_empty: int
    psram_no_reply: int
    psram_mismatch: int
    absent: int
    unchecked: int
    shift: tuple[int, int, int]
    last_bad_panel: int | None
    last_bad_class: int | None
    last_bad_received: bytes
    last_bad_expected: bytes
    last_bad_ms: int
    bad_per_panel: tuple[int, ...]

    @property
    def bad(self) -> int:
        """Bad replies, as the firmware counts them: empty, none and mismatch."""
        return self.empty + self.no_reply + self.mismatch

    @property
    def psram_unsettled(self) -> int:
        """Replies after a stored-frame block that were not a match."""
        return self.psram_empty + self.psram_no_reply + self.psram_mismatch


def decode_panel_reply_stats(payload: bytes) -> PanelReplyStats:
    """Decode the summary of the panel reply check (69 bytes and 2 a panel).

    Raises:
        ProtocolError: The record has another version, or its length does
            not fit the number of panels it names.
    """
    c = _Cursor(payload, "panel reply statistics")
    _version(c, "panel reply statistics")
    flags, panels, panels_max = c.u8(), c.u8(), c.u8()
    counts = [c.u32() for _ in range(10)]
    shift = (c.u32(), c.u32(), c.u32())
    bad_panel, bad_class = c.u8(), c.u8()
    received, expected, bad_ms = c.raw(4), c.raw(3), c.u32()
    if c.remaining != 2 * panels_max:
        raise ProtocolError(
            f"panel reply statistics: {c.remaining} bytes for {panels_max} "
            "panels of 2 bytes each"
        )
    if panels > panels_max:
        raise ProtocolError(
            f"panel reply statistics: {panels} panels driven of {panels_max}"
        )
    return PanelReplyStats(
        check_on=bool(flags & 0x01),
        panels=panels,
        checked=counts[0],
        match=counts[1],
        empty=counts[2],
        no_reply=counts[3],
        mismatch=counts[4],
        psram_empty=counts[5],
        psram_no_reply=counts[6],
        psram_mismatch=counts[7],
        absent=counts[8],
        unchecked=counts[9],
        shift=shift,
        last_bad_panel=None if bad_panel == 0xFF else bad_panel + 1,
        last_bad_class=None if bad_class == 0xFF else bad_class,
        last_bad_received=received,
        last_bad_expected=expected,
        last_bad_ms=bad_ms,
        bad_per_panel=tuple(c.u16() for _ in range(panels_max)),
    )


@dataclass(frozen=True)
class PanelReplyCounts:
    """Counters of the panel reply check for one panel.

    The kinds of reply are those of
    [`PanelReplyStats`][arena_interface.messages.PanelReplyStats].

    Attributes:
        panel: Panel number (the first panel is 1).
        addressed: The panel is in a row the controller drives.
        reply_known: The controller knows what this panel received last, so
            its next reply can be judged.
        absent_in_inventory: The controller takes this place as empty: the
            last presence scan found no panel, and nothing has driven the
            return line here since.
        last_class: Kind of the panel's last reply that was not a match: 1
            empty, 2 none, 3 mismatch; 5, 6 and 7 the same after a
            stored-frame block. None if there was none.
        match: Replies that confirm the block the controller sent.
        empty: The panel answered that it took no block.
        no_reply: Nothing drove the return line.
        mismatch: The panel confirmed something else than was sent.
        psram_empty: As ``empty``, after a stored-frame block.
        psram_no_reply: As ``no_reply``, after such a block.
        psram_mismatch: As ``mismatch``, after such a block.
        absent: "No reply" while the presence scan had found no panel here:
            not an error.
        last_received: First 4 bytes of that last reply, as received.
        last_expected: The 3 bytes that were expected.
    """

    panel: int
    addressed: bool
    reply_known: bool
    absent_in_inventory: bool
    last_class: int | None
    match: int
    empty: int
    no_reply: int
    mismatch: int
    psram_empty: int
    psram_no_reply: int
    psram_mismatch: int
    absent: int
    last_received: bytes
    last_expected: bytes

    @property
    def bad(self) -> int:
        """Bad replies, as the firmware counts them: empty, none and mismatch."""
        return self.empty + self.no_reply + self.mismatch

    @property
    def psram_unsettled(self) -> int:
        """Replies after a stored-frame block that were not a match."""
        return self.psram_empty + self.psram_no_reply + self.psram_mismatch


def decode_panel_reply_counts(payload: bytes) -> PanelReplyCounts:
    """Decode one panel's counters of the reply check (43 bytes).

    Raises:
        ProtocolError: The record has another version or length.
    """
    c = _Cursor(payload, "panel reply counters")
    _version(c, "panel reply counters")
    if len(payload) != 43:
        raise ProtocolError(f"panel reply counters: {len(payload)} bytes, expected 43")
    panel, flags, last_class = c.u8(), c.u8(), c.u8()
    counts = [c.u32() for _ in range(8)]
    return PanelReplyCounts(
        panel=panel,
        addressed=bool(flags & 0x01),
        reply_known=bool(flags & 0x02),
        absent_in_inventory=bool(flags & 0x04),
        last_class=None if last_class == 0xFF else last_class,
        match=counts[0],
        empty=counts[1],
        no_reply=counts[2],
        mismatch=counts[3],
        psram_empty=counts[4],
        psram_no_reply=counts[5],
        psram_mismatch=counts[6],
        absent=counts[7],
        last_received=c.raw(4),
        last_expected=c.raw(3),
    )


@dataclass(frozen=True)
class PanelTail:
    """Latest temperature and status flags of one panel.

    Attributes:
        panel: Panel number (the first panel is 1).
        temperature_c: Temperature in degrees Celsius; None before the first
            value.
        flags: Status flags; None before the first value.
        temperature_age_s: Age of the temperature in seconds (25.4 at most);
            None before the first value.
    """

    panel: int
    temperature_c: float | None
    flags: PanelTailFlag | None
    temperature_age_s: float | None


@dataclass(frozen=True)
class PanelTailTable:
    """Temperatures and status flags of every panel (GET_PANEL_TAIL).

    Attributes:
        check_on: The panel reply check is on (the values come with the
            replies).
        logging: The controller logs these values to its telemetry.
        temperature_period: Log period of a panel's temperature in units of
            100 ms (0 = when it changes).
        panels: Panels of the rows the controller drives.
        rows: One entry for each panel of the build, the first panel first.
    """

    check_on: bool
    logging: bool
    temperature_period: int
    panels: int
    rows: tuple[PanelTail, ...]


def decode_panel_tail(payload: bytes) -> PanelTailTable:
    """Decode the panel tail table (4 bytes and 4 a panel).

    Raises:
        ProtocolError: The table has another version or a length or content
            that cannot be one.
    """
    c = _Cursor(payload, "panel tail")
    _version(c, "panel tail")
    flags, period, panels = c.u8(), c.u8(), c.u8()
    if c.remaining % 4 or panels > c.remaining // 4:
        raise ProtocolError(
            f"panel tail: {c.remaining} bytes do not hold {panels} panels of "
            "4 bytes each"
        )
    rows = []
    for number in range(1, c.remaining // 4 + 1):
        temp, status, age = c.u16(), c.u8(), c.u8()
        if (temp == 0xFFFF) != (age == 0xFF):
            raise ProtocolError(
                f"panel tail: panel {number} has a temperature without an age, "
                "or an age without a temperature"
            )
        rows.append(
            PanelTail(
                panel=number,
                temperature_c=None if temp == 0xFFFF else temp / 10,
                flags=None if status == 0xFF else PanelTailFlag(status),
                temperature_age_s=None if age == 0xFF else age / 10,
            )
        )
    return PanelTailTable(
        check_on=bool(flags & 0x01),
        logging=bool(flags & 0x02),
        temperature_period=period,
        panels=panels,
        rows=tuple(rows),
    )


@dataclass(frozen=True)
class PanelTailRecord:
    """Everything the controller keeps of one panel's reply tail.

    Attributes:
        panel: Panel number (the first panel is 1).
        addressed: The panel is in a row the controller drives.
        absent: The controller takes this place as empty: the last presence
            scan found no panel, and nothing has driven the return line
            here since.
        temperature_c: Latest temperature in degrees Celsius; None before
            the first value.
        flags: Latest status flags; None before the first value.
        last_error: Latest error event the panel reported: 0 = ERR, 1 to 99
            = PE01 to PE99, 100 to 127 = a CE code. None if there was none.
        temperature_age_s: Age of the temperature in seconds; None without
            one.
        status_age_s: Age of the status flags in seconds; None without them.
        error_age_s: Age of the error event in seconds; None without one.
        accepted: Temperature, status and error messages taken.
        rejected: Messages with a wrong check value, or a jump in
            temperature that the next message did not confirm.
        stale: Messages on the first reply after a pause, not taken.
        unknown: Messages with a right check value and a type this firmware
            does not know.
        error_events: Error events received (stops at 65535).
        matched: Replies of this panel that matched (the reply check's
            count). A panel that matches and never reports has firmware
            without the tail.

    The four message counts and ``error_events`` are cleared with the reply
    check's counters; the latest values stay. An age counts milliseconds in
    32 bits: a value kept for more than 49.7 days shows its age modulo that.
    """

    panel: int
    addressed: bool
    absent: bool
    temperature_c: float | None
    flags: PanelTailFlag | None
    last_error: int | None
    temperature_age_s: float | None
    status_age_s: float | None
    error_age_s: float | None
    accepted: int
    rejected: int
    stale: int
    unknown: int
    error_events: int
    matched: int


def decode_panel_tail_record(payload: bytes) -> PanelTailRecord:
    """Decode one panel's reply tail record (41 bytes).

    Raises:
        ProtocolError: The record has another version or length, or an age
            for a value it does not have.
    """
    c = _Cursor(payload, "panel tail record")
    _version(c, "panel tail record")
    if len(payload) != 41:
        raise ProtocolError(f"panel tail record: {len(payload)} bytes, expected 41")
    panel, flags = c.u8(), c.u8()
    temp, status, error = c.u16(), c.u8(), c.u8()
    ages = [c.u32() for _ in range(3)]
    # The value says whether there is one: an age counts in ms modulo 2**32,
    # so 0xFFFFFFFF beside a value is an age like any other.
    missing = (temp == 0xFFFF, status == 0xFF, error == 0xFF)
    for name, none, age in zip(
        ("temperature", "status", "error event"), missing, ages, strict=True
    ):
        if none and age != 0xFFFFFFFF:
            raise ProtocolError(
                f"panel tail record: panel {panel} has an age without a {name}"
            )
    seconds = [
        None if none else age / 1000 for none, age in zip(missing, ages, strict=True)
    ]
    return PanelTailRecord(
        panel=panel,
        addressed=bool(flags & 0x01),
        absent=bool(flags & 0x02),
        temperature_c=None if temp == 0xFFFF else temp / 10,
        flags=None if status == 0xFF else PanelTailFlag(status),
        last_error=None if error == 0xFF else error,
        temperature_age_s=seconds[0],
        status_age_s=seconds[1],
        error_age_s=seconds[2],
        accepted=c.u32(),
        rejected=c.u32(),
        stale=c.u32(),
        unknown=c.u32(),
        error_events=c.u16(),
        matched=c.u32(),
    )


#: Format byte of the panel diagnostics record this library reads.
PANEL_DIAG_FORMAT = 1


@dataclass(frozen=True)
class PanelDiag:
    """A panel's own diagnostics record (GET_PANEL_DIAG).

    Written by the panel's firmware; the controller passes it on. The
    counters run from the panel's start and stop at their largest value.

    Attributes:
        panel_status: Status byte of the panel's answer; 0 = OK.
        temperature_c: Temperature of the panel's processor in degrees
            Celsius, smoothed over its last 8 or so samples; None before the
            first sample. The sensor is uncalibrated: good to a few degrees,
            better for comparing panels and for changes.
        temperature_last_c: The latest sample; None before the first.
        samples: Temperature samples taken.
        messages: Messages the panel received.
        queue_drops: Frames lost because the panel's display queue was full.
        errors_shown: Times the panel showed its error display.
        frames_skipped: Frames the display dropped to show a newer one.
        sample_us_max: Longest time one temperature sample took, in
            microseconds.
        scan_faults: Times the display scan had to restart itself; 0 on a
            sound panel.
    """

    panel_status: int
    temperature_c: float | None
    temperature_last_c: float | None
    samples: int
    messages: int
    queue_drops: int
    errors_shown: int
    frames_skipped: int
    sample_us_max: int
    scan_faults: int


def decode_panel_diag(payload: bytes) -> PanelDiag:
    """Decode a GET_PANEL_DIAG reply: the panel's status and its record (21 bytes).

    Raises:
        ProtocolError: The reply has another length, or the record another
            format than this library reads.
    """
    if len(payload) != 21:
        raise ProtocolError(f"panel diagnostics: {len(payload)} bytes, expected 21")
    status, fmt, avg, last, samples, messages, drops, errors, skipped, us, faults = (
        struct.unpack("<BBhhHIHHHBH", payload)
    )
    if fmt != PANEL_DIAG_FORMAT:
        raise ProtocolError(
            f"panel diagnostics: record format {fmt}, this library reads "
            f"format {PANEL_DIAG_FORMAT}"
        )
    return PanelDiag(
        panel_status=status,
        temperature_c=None if avg == -32768 else avg / 10,
        temperature_last_c=None if last == -32768 else last / 10,
        samples=samples,
        messages=messages,
        queue_drops=drops,
        errors_shown=errors,
        frames_skipped=skipped,
        sample_us_max=us,
        scan_faults=faults,
    )
