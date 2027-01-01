"""A simulated G6 arena controller for tests, examples and development.

[`FakePort`][arena_interface.testing.FakePort] behaves like a pyserial port
connected to a controller. Behind it, a
[`FakeController`][arena_interface.testing.FakeController] parses the bytes
written to the port the way the firmware does and answers with the same
replies: status codes, messages, payload layouts and side effects (error
glyphs that stop the display, commands refused while the display runs, index
shifts after deleting a pattern, and so on). It keeps an in-memory SD card,
the telemetry ring and the I/O state.

```python
from arena_interface.testing import FakePort
from arena_interface.transport import Transport

with Transport(FakePort()) as link:
    ...
```

The controller can also inject faults: unplugging the device, going silent,
delaying replies, or emitting debug text. A controller outlives its ports, so
a test can unplug, then connect a new ``FakePort(controller)`` to simulate a
reconnect.

What is not emulated: panel pixels (frames are accepted, not rendered), the
precise wording of panel-programming messages, and refresh timing beyond a
simple frames-sent estimate.
"""

from __future__ import annotations

import math
import struct
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from typing import Any, NamedTuple

import serial

from ._crc import crc8_autosar, crc16_ccitt_false, crc32
from .frame import (
    LONG_COMMANDS,
    MAX_COMMAND_LENGTH,
    MAX_PLAIN_LENGTH,
    MAX_REPLY_LENGTH,
    UNASKED,
    UNASKED_TEXT,
    Frame,
    FrameReader,
    encode_frame,
)
from .messages import INVENTORY_PAGE_PANELS, FirmwareRecord, Requirement
from .protocol import (
    ANALOG_LOG_RATES_HZ,
    ANALOG_SAMPLES_KEPT,
    ANALOG_SAMPLES_MAX,
    DURATION_TICK_S,
    DURING_UPLOAD,
    FRAME_PREFIX_SIZE,
    I2C_READ_MAX,
    MANIFEST_BIN_INDEX,
    PANEL_WINDOW_MAX_NS,
    PANEL_WINDOWS_TOTAL_MAX_NS,
    PATTERN_BLOCK_MAX,
    PWM_DUTY_MAX,
    PWM_PERIOD_MAX_US,
    PWM_PERIOD_MIN_US,
    RANGE_MAX,
    UPLOAD_CHUNK_MAX,
    UPLOAD_TARGET_FIRMWARE,
    UPLOAD_TARGET_STAGING,
    ArenaState,
    Capability,
    DioRole,
    ErrorCode,
    Feature,
    FirmwareFlag,
    GrayLevel,
    Opcode,
    PanelInventoryFlag,
    PanelScan,
    PanelStatus,
    RowsSource,
    panel_block_size,
    stream_frame_size,
)

__all__ = ["FakeController", "FakePort", "make_test_pattern"]

_HEADER_SIZE = 18
#: All-on range after the controller starts (constants.h all_on_range_default).
_ALL_ON_RANGE_AT_BOOT = 2
#: Reply text when a range is above the largest one (kRangeRefusedText).
_RANGE_REFUSED = "range must be 0 to 6 (0 = full, each step half): not sent"
_FOOTER_SIZE = 32
_MAX_PATTERNS = 256
_ERROR_HOLD_S = 0.750
_UPLOAD_OPEN = "An upload is open: commit or cancel it first"
#: What runs while an upload is open. The firmware has the LED scan's read
#: (0xDA) on its list only in a build with the LED scan; this controller is
#: a build without it.
_DURING_UPLOAD = DURING_UPLOAD - {0xDA}
#: Seconds without a chunk after which an upload that is open is ended.
_UPLOAD_IDLE_S = 30.0
_TELEMETRY_RECORD_BUDGET = 178
_DEFAULT_FLAGS = (
    FirmwareFlag.TELEMETRY
    | FirmwareFlag.CRASH_REPORT
    | FirmwareFlag.FREE_RUNNING_REFRESH
    | FirmwareFlag.SD_FAST_PATH
    | FirmwareFlag.SD_DIAG
    | FirmwareFlag.DIO34
)
_DEFAULT_CAPS = (
    Capability.G6_MODE
    | Capability.V2_LOCAL_STORAGE
    | Capability.IO_EXT
    | Capability.HEALTH
)
#: Feature bits (GET_CONTROLLER_INFO) of the commands this simulation implements.
_DEFAULT_FEATURES = (
    Feature.PANEL_INVENTORY
    | Feature.AI_SAMPLER
    | Feature.PANEL_REPLY_CHECK
    | Feature.PSRAM_RANGE
    | Feature.PANEL_DIAG
    | Feature.PANEL_TAIL
    | Feature.DIO34_PWM
    | Feature.PANEL_WINDOWS
    | Feature.PANEL_IDENTITY
    | Feature.BOOT_SCAN_FLAG
    | Feature.PATTERN_BLOCK_READ
    | Feature.RANGE
    | Feature.MODES
    | Feature.LARGER_PATTERN
    | Feature.FRAMED_LINK
)
#: Names of the files GET_PATTERN_BLOCK reads at indexes 0xFF00 and 0xFF01.
_ROOT_FILES = ("MANIFEST.bin", "MANIFEST.txt")
#: Fingerprint of the firmware the simulated panels run until one is programmed.
_PANEL_FIRMWARE_CRC = 0x0A120004
#: Bytes a fingerprint covers when the controller holds no panel image.
_FINGERPRINT_PREFIX_BYTES = 65536
#: Bytes the panel's updater erases and writes at a time.
_FLASH_SECTOR = 4096
#: Fewest bytes of the feature list in the GET_CONTROLLER_INFO reply (more are
#: sent when a higher bit is set).
_FEATURE_BYTES = 4
#: Rate of the firmware's send clock (constants.h metronome_hz).
_METRONOME_HZ = 8000
#: The firmware's operating mode table (OperatingMode.h): panel display mode,
#: refresh rate in Hz, tick source, dark on error.
_MODE_TABLE: dict[int, tuple[int, int, int, bool]] = {
    0: (0, 400, 0, False),  # Standard: one-shot
    1: (2, 400, 0, True),  # 2P imaging: triggered
}
_MODE_CUSTOM = 0xFF
#: The simulated analog inputs' calibration points, in counts times 16 as the
#: record holds them: A at 0 V, B at 5 V (12-bit converter, -10 V to +10 V).
_AIN_CAL_A, _AIN_CAL_B = 0x8143, 0xC1E4
_AIN_COUNTS_0V = _AIN_CAL_A / 16
#: One input's stored calibration as the record holds it: method, point A
#: and point B (counts times 16, millivolts), deadband, time. The stored one
#: was taken from Analog Out (method 3) at 0 V and 5 V.
_AIN_CAL_STORED = (3, _AIN_CAL_A, 0, _AIN_CAL_B, 5000, 0, 1798675200)
_AIN_CAL_NONE = (0, 0, 0, 0, 0, 0, 0)
#: A calibration sample this close to an end of the converter's range is
#: refused, in counts.
_AIN_CLIP_GUARD = 64
#: What the simulated USB-C source offers: fixed supplies of 5, 9, 15 and
#: 20 V at 3 A, as Power Delivery source objects.
_PD_OFFERS = [(mv // 50) << 10 | 300 for mv in (5000, 9000, 15000, 20000)]
#: Log intervals of the analog inputs that wait to be written at most.
_AIN_LOG_QUEUE = 2000
_AIN_COUNTS_PER_MV = (_AIN_CAL_B - _AIN_CAL_A) / 16 / 5000
_REFRESH_REFUSED = (
    "refresh rate must divide the metronome rate and leave one tick per panel pair"
)
_AIN_BAD_METHOD = (
    "method must be 1 (driven), 2 (Analog Out, meter) or 3 (Analog Out, commanded)"
)


def _ain_pair_problem(a: tuple[int, int], b: tuple[int, int], method: int) -> str:
    """Why the firmware refuses two calibration points; "" when it takes them.

    A point is (counts times 16, millivolts). The pair must span enough of
    the range and give a gain and a zero near the circuit's nominal values
    (-10 V to +10 V on a 12-bit converter through a divider of 6).
    """
    short_span = method != 1
    span_mv = b[1] - a[1]
    if abs(span_mv) < (3000 if short_span else 8000):
        volts = 3 if short_span else 8
        return f"points too close: need at least {volts} V between them"
    if b[0] == a[0]:
        return "both points read the same counts"
    mv_per_count = span_mv * 16 / (b[0] - a[0])
    nominal = 19800 / 4095
    tolerance = 0.05 if method == 3 else 0.03
    if not nominal * (1 - tolerance) <= mv_per_count <= nominal * (1 + tolerance):
        if method == 3:
            return (
                "gain off nominal by more than 5 %: wrong cable or output, "
                "or board fault"
            )
        return (
            "gain off nominal by more than 3 %: voltage mistyped, leads not "
            "swapped, or board fault"
        )
    zero_mv = a[1] + mv_per_count * (10000 / 19800 * 4095 - a[0] / 16)
    if abs(zero_mv) > 300:
        return "zero off nominal by more than 300 mV: voltage mistyped or board fault"
    return ""


#: Commands the firmware only implements in builds advertising these bits.
_GATES: dict[int, Requirement] = {
    Opcode.SET_AO_MODE: Capability.IO_EXT,
    Opcode.GET_ANALOG_IN: Capability.IO_EXT,
    Opcode.SET_DIO_ROLE: Capability.IO_EXT,
    Opcode.GET_DIO_ROLE: Capability.IO_EXT,
    Opcode.GET_HEALTH: Capability.HEALTH,
    Opcode.GET_FIRMWARE_VERSION: Capability.HEALTH,
    Opcode.SET_TELEMETRY: FirmwareFlag.TELEMETRY,
    Opcode.GET_TELEMETRY_BLOCK: FirmwareFlag.TELEMETRY,
    Opcode.GET_CRASHREPORT: FirmwareFlag.CRASH_REPORT,
    Opcode.GET_SD_INFO: FirmwareFlag.SD_FAST_PATH,
    Opcode.SET_SD_DIAG: FirmwareFlag.SD_DIAG,
    Opcode.SET_OPERATING_MODE: Feature.MODES,
    Opcode.GET_OPERATING_MODE: Feature.MODES,
    Opcode.GET_METRONOME: Feature.MODES,
    Opcode.SET_METRONOME: Feature.MODES,
    Opcode.SET_ANALOG_IN_CONFIG: Feature.AI_SAMPLER,
    Opcode.GET_ANALOG_IN_CONFIG: Feature.AI_SAMPLER,
    Opcode.GET_ANALOG_SAMPLES: Feature.MODES,
    Opcode.GET_ANALOG_IN_RAW: Capability.AI_CAL,
    Opcode.SET_ANALOG_CAL: Capability.AI_CAL,
    Opcode.GET_ANALOG_CAL: Capability.AI_CAL,
    Opcode.SET_DIO34: FirmwareFlag.DIO34,
    Opcode.GET_DIO34: FirmwareFlag.DIO34,
    Opcode.SET_DIO34_PWM: Feature.DIO34_PWM,
    Opcode.GET_DIO34_PWM: Feature.DIO34_PWM,
    Opcode.SET_POWER_INPUT: Feature.POWER_INPUT,
    Opcode.GET_POWER_INPUT: Feature.POWER_INPUT,
    Opcode.GET_ACTIVE_ROWS: FirmwareRecord(2),
    Opcode.SET_ACTIVE_ROWS: FirmwareRecord(2),
    Opcode.PANEL_INVENTORY_SCAN: Feature.PANEL_INVENTORY,
    Opcode.GET_PANEL_INVENTORY: Feature.PANEL_INVENTORY,
    Opcode.GET_PANEL_IDENTITY: Feature.PANEL_IDENTITY,
    Opcode.GET_PANEL_REPLY_STATS: Feature.PANEL_REPLY_CHECK,
    Opcode.SET_PANEL_REPLY_CHECK: Feature.PANEL_REPLY_CHECK,
    Opcode.GET_PANEL_DIAG: Feature.PANEL_DIAG,
    Opcode.GET_PANEL_TAIL: Feature.PANEL_TAIL,
    Opcode.GET_PANEL_BANK_WINDOWS: Feature.PANEL_WINDOWS,
    Opcode.SET_PANEL_BANK_WINDOWS: Feature.PANEL_WINDOWS,
    Opcode.SET_PANEL_TRIG_WINDOWS: Feature.PANEL_IDENTITY,
    Opcode.SET_PANEL_INFO: Feature.PANEL_IDENTITY,
    Opcode.GET_PATTERN_BLOCK: Feature.PATTERN_BLOCK_READ,
    Opcode.UPLOAD_BEGIN: Feature.FRAMED_LINK,
    Opcode.UPLOAD_CHUNK: Feature.FRAMED_LINK,
    Opcode.UPLOAD_COMMIT: Feature.FRAMED_LINK,
    Opcode.UPLOAD_CANCEL: Feature.FRAMED_LINK,
    Opcode.GET_LINK_COUNTERS: Feature.FRAMED_LINK,
}


# -- test pattern builder ----------------------------------------------------


def _panel_block(gray_level: GrayLevel, value: int, last_byte: int) -> bytes:
    """One panel block with every pixel at ``value`` and a valid parity bit."""
    if gray_level == GrayLevel.GS16:
        pixels = bytes([(value & 0x0F) * 0x11]) * 200
        opcode = 0x30
    else:
        pixels = (b"\xff" if value else b"\x00") * 50
        opcode = 0x10
    body = bytes([opcode]) + pixels + bytes([last_byte])
    ones = 1 + sum(bin(b).count("1") for b in body)  # version bits 0x01
    return bytes([0x01 | ((ones & 1) << 7)]) + body


def make_test_pattern(
    rows: int = 2,
    cols: int = 10,
    frame_count: int = 4,
    gray_level: GrayLevel = GrayLevel.GS16,
    *,
    brightness_range: int = 2,
    arena_id: int = 0,
) -> bytes:
    """Build a valid ``.pat`` file whose panels light up uniformly.

    Frame *f*, panel *p* has every pixel at ``(f + p) % levels``. The pattern is
    meant for tests: it exercises the file format, not the pixel layout.

    Args:
        rows: Panel rows.
        cols: Panel columns.
        frame_count: Number of frames (at least 1).
        gray_level: GS2 or GS16.
        brightness_range: Last byte of every panel block: a brightness range
            0-6. A larger value makes an old file, one that stores a duty.
        arena_id: 6-bit arena id for the header.

    Returns:
        The file contents.
    """
    if frame_count < 1:
        raise ValueError("frame_count must be at least 1")
    gray_level = GrayLevel(gray_level)
    panels = rows * cols
    header = bytearray(_HEADER_SIZE)
    header[0:4] = b"G6PT"
    header[4] = 0x20 | ((arena_id >> 2) & 0x0F)
    header[5] = (arena_id & 0x03) << 6
    struct.pack_into("<H", header, 6, frame_count)
    header[8], header[9] = rows, cols
    header[10] = 2 if gray_level == GrayLevel.GS16 else 1
    header[11:17] = ((1 << panels) - 1).to_bytes(6, "little")
    header[17] = crc8_autosar(bytes(header[:17]))
    out = bytearray(header)
    levels = int(gray_level)
    for f in range(frame_count):
        frame = bytearray(b"FR" + struct.pack("<H", f))
        for p in range(panels):
            frame += _panel_block(gray_level, (f + p) % levels, brightness_range)
        out += frame + struct.pack("<H", crc16_ccitt_false(bytes(frame)))
    return bytes(out)


# -- controller --------------------------------------------------------------


class _Reply(NamedTuple):
    """What a command answers; the frame around it is made when it is sent."""

    opcode: int
    status: int
    payload: bytes


def _resp(opcode: int, status: int = 0, payload: bytes | str = b"") -> _Reply:
    if isinstance(payload, str):
        payload = payload.encode()  # UTF-8: one of the firmware's texts has a dash
    return _Reply(int(opcode), int(status), bytes(payload))


@dataclass
class _Upload:
    """The upload that is open (UPLOAD_BEGIN to UPLOAD_COMMIT)."""

    target: int
    size: int
    crc: int
    touched: float  # when the begin or the last chunk came
    data: bytearray = field(default_factory=bytearray)
    last: tuple[int, int] | None = None  # offset and size of the last chunk


@dataclass
class _OpenPattern:
    name: str
    frame_count: int
    block_size: int
    frame_size: int  # of the file: it can hold more rows than are driven
    sent_panels: int


class _CardFiles(dict[str, bytes]):
    """The card's files; every change moves the number of the file list."""

    def __init__(
        self, changed: Callable[[], None], files: Mapping[str, bytes] | None = None
    ) -> None:
        super().__init__(files or {})
        self._changed = changed

    def __setitem__(self, name: str, data: bytes) -> None:
        super().__setitem__(name, data)
        self._changed()

    def __delitem__(self, name: str) -> None:
        super().__delitem__(name)
        self._changed()

    def pop(self, *args: Any) -> Any:
        value = super().pop(*args)
        self._changed()
        return value

    def clear(self) -> None:
        super().clear()
        self._changed()

    def update(self, *args: Any, **kwargs: bytes) -> None:
        super().update(*args, **kwargs)
        self._changed()


#: The scan a panel's firmware starts with: bank windows, and its table.
_SCAN_DEFAULT: tuple[int, tuple[int, ...]] = (1, (7700, 9900, 16100, 11300))


def _windows_problem(windows: list[int]) -> str:
    """Why the controller refuses a window table; empty if it takes it."""
    if max(windows) > PANEL_WINDOW_MAX_NS:
        return "A window is longer than 45000 ns"
    if sum(windows) > PANEL_WINDOWS_TOTAL_MAX_NS:
        return "The four windows total more than 48000 ns"
    return ""


def _derived_trig(windows: tuple[int, ...]) -> tuple[int, ...]:
    """The Triggered windows of a panel without a Triggered table.

    A third of each standard window, rounded; a bank that is on never
    gets 0, which would mean dark.
    """
    return tuple(max(1, (2 * ns + 3) // 6) if ns else 0 for ns in windows)


@dataclass
class _PanelConfig:
    """What one simulated panel holds of its settings.

    A table is ``(mode or trigger flags, four windows in ns)``; the label is
    ``(type, serial number, days since 2000-01-01)``. The panel keeps three
    records in its flash: the standard table (page 0), the Triggered table
    (page 1) and the label (page 2).
    """

    scan: tuple[int, tuple[int, ...]] = _SCAN_DEFAULT
    scan_stored: tuple[int, tuple[int, ...]] | None = None
    trig: tuple[int, tuple[int, ...]] | None = None  # None: from the scan table
    trig_stored: tuple[int, tuple[int, ...]] | None = None
    label: tuple[int, int, int] | None = None
    #: The pages whose last store or erase failed.
    store_failed: set[int] = field(default_factory=set)

    @property
    def checksum(self) -> int:
        """Checksum of the configuration in force, as the panel computes it.

        CRC-16/CCITT-FALSE over the scan mode, the standard windows, a byte
        of Triggered state (bit 0 a table is set, from bit 1 the trigger
        flags) and the Triggered windows in force.
        """
        mode, windows = self.scan
        flags, trig = self.trig or (0, _derived_trig(windows))
        state = (1 if self.trig else 0) | (flags << 1)
        return crc16_ccitt_false(struct.pack("<B4HB4H", mode, *windows, state, *trig))


class FakeController:
    """Simulated controller state and command handling.

    Args:
        rows: Panel rows of the arena this "firmware build" drives.
        cols: Panel columns.
        patterns: Initial SD-card patterns, ``{file name: contents}``. By
            default two small demo patterns matching the arena are created.
        sd_card: Whether an SD card is inserted.
        capabilities: GET_CONTROLLER_INFO capability bits. Commands gated by a
            missing bit behave as unknown commands, like older firmware.
        firmware_flags: GET_FIRMWARE_VERSION flags (gating as above).
        features: GET_CONTROLLER_INFO feature list (gating as above). The
            default is the set of features this simulation implements. None
            simulates firmware older than the feature list: the reply ends
            after the MAC address. Without ``Feature.RANGE`` the controller
            reads the last byte of a panel block as a duty, as firmware
            before the brightness range did: any value is taken, ALL_ON has
            no range, DISPLAY_PSRAM_INDEX takes the index alone,
            GET_PATTERN_INFO sends 12 bytes, and STOP_DISPLAY blanks the
            display without turning the outputs off.
        mac: Controller MAC address bytes.
        build_rows: Panel rows the build can drive, when it is set to drive
            fewer (``rows`` of them). None: the build drives ``rows`` rows.
        rows_source: Where the number of rows comes from, as GET_ACTIVE_ROWS
            reports it. None: stored when ``rows`` is below ``build_rows``,
            else the default.
        firmware_record: Version of the GET_FIRMWARE_VERSION record. Version
            1 simulates firmware without GET_ACTIVE_ROWS.
        board_id: Arena board the build is for, as GET_OPERATING_MODE reports
            it (2 = 10-10 v2, 3 = 10-14). The board does not follow from the
            panel grid: both of these are 4 x 10 builds.
        git_sha: Reported firmware commit.
        branch: Reported firmware branch.
        build_date: Reported build date.

    Attributes:
        analog_in: Millivolts reported on Analog In 1 and 2. The stored
            1 ms samples (GET_ANALOG_SAMPLES) follow the values as they were
            set over time; with ``analog_loopback`` they use the output
            level of the moment they are read.
        analog_loopback: ``(gain, offset_mv)`` to simulate a cable from the
            analog output to Analog In 1 (``ain1 = gain * out + offset``), or
            None.
        analog_out_fault: When True, the converter of Analog Out does not
            answer: SET_AO_VOLTAGE is refused, and STOP_DISPLAY stops the
            display but reports the failure and leaves the voltage.
        analog_calibrated: Whether Analog In 1 and 2 have a stored
            calibration (firmware with ``Capability.AI_CAL`` only).
        dio_inputs: BNC levels seen on Digital IO ports in an input role.
        dio34_present: Whether the board has Digital IO 3 and 4.
        dio34_inputs: BNC levels seen on Digital IO 3 and 4 as inputs.
        i2c_devices: 7-bit addresses of the devices on the I2C jack
            (firmware with ``Feature.QWIIC``).
        i2c_fault: When True, the I2C bus does not work: a scan and a
            transfer fail.
        i2c_busy: When True, a transfer is under way on the I2C bus: a
            scan and a transfer are refused ("I2C bus busy").
        i2c_memory: What the devices on the I2C jack hold, ``{address: 256
            bytes}``, made when a device is first written or read. A
            transfer treats a device as a register file: the first byte
            written is the register number, the bytes after it go into the
            registers from there, and a read gives the registers from the
            number last written.
        files: The card's files, ``{file name: contents}``: the patterns
            (``.pat``) and, if you put them there, ``MANIFEST.bin`` and
            ``MANIFEST.txt``.
        absent_panels: Numbers of the panels that do not answer (the first
            panel is 1). The controller notices at its next presence scan
            (PANEL_INVENTORY_SCAN, or a start).
        panels_without_settings: Numbers of the panels whose firmware has
            no settings query: they give no valid reply to
            GET_PANEL_BANK_WINDOWS and to the commands that write a setting.
        panels_without_pages: Numbers of the panels whose firmware answers
            every page of the settings query with page 0: it has the scan
            table only, no Triggered table and no label.
        panel_store_fails: Numbers of the panels that cannot write their
            flash: a store or an erase fails there. As on a panel, a table
            that was sent is in force all the same; what is stored stays.
        panel_writes_lost: Numbers of the panels a write does not reach:
            they answer the read-back with what they held.
        panels_not_applying: Numbers of the panels whose scan does not take
            up a configuration: they hold it and report it as not applied.
        pd_source: How the USB-C source answers in a Power Delivery
            negotiation: ``"accepts"`` (the default), ``"rejects"`` or
            ``"silent"`` (no answer). As on the controller, the negotiation
            goes on after the reply to the command that started it: that
            reply says "waiting for the source" or "requested", and a
            further request is refused meanwhile. Here the source has
            answered by the next read of the power input (GET_POWER_INPUT).
        sweep_reads: How many reads of the inventory (of the identity
            summary) a fingerprint sweep (an identity sweep) takes before it
            is done, counted while nothing is displayed. 0, the default:
            done at once. The sweep of a start is always done at once.
        response_delay: Seconds before each reply becomes readable.
        muted: When True, commands are processed but no reply is sent.
        received: Every command that was run or answered, in order (for
            assertions): its opcode, then its arguments, as
            ``Request.command`` gives them. The request number is not kept.
    """

    def __init__(
        self,
        *,
        rows: int = 2,
        cols: int = 10,
        patterns: Mapping[str, bytes] | None = None,
        sd_card: bool = True,
        capabilities: Capability = _DEFAULT_CAPS,
        firmware_flags: FirmwareFlag = _DEFAULT_FLAGS,
        features: Feature | None = _DEFAULT_FEATURES,
        mac: bytes = bytes.fromhex("04e9e5000001"),
        build_rows: int | None = None,
        rows_source: RowsSource | None = None,
        firmware_record: int = 2,
        board_id: int = 2,
        git_sha: str = "fake0001",
        branch: str = "simulated",
        build_date: str = "2026-01-01",
    ) -> None:
        """Create a controller in its power-on state."""
        self.rows, self.cols = rows, cols
        self.capabilities = Capability(capabilities)
        self.firmware_flags = FirmwareFlag(firmware_flags)
        self.features = Feature(0) if features is None else Feature(features)
        self._feature_list = features is not None
        self.mac = bytes(mac)
        self.build_rows = rows if build_rows is None else build_rows
        if not 1 <= rows <= self.build_rows:
            raise ValueError(
                f"a build for {self.build_rows} rows cannot drive {rows} rows"
            )
        if rows_source is None:
            rows_source = (
                RowsSource.STORED if rows < self.build_rows else RowsSource.DEFAULT
            )
        self.rows_source = RowsSource(rows_source)
        if self.rows_source != RowsSource.STORED and rows != self.build_rows:
            raise ValueError("without a stored setting a build drives all its rows")
        self.firmware_record = firmware_record
        self.board_id = board_id  # constants.h board_id_*
        if Feature.MODES in self.features and not self._rate_valid(_MODE_TABLE[0][1]):
            raise ValueError(
                f"{rows} x {cols} panels are {self._pairs()} panel pairs, more "
                f"than the {_METRONOME_HZ // _MODE_TABLE[0][1]} ticks of the send "
                "clock in a frame: no firmware with operating modes drives that"
            )
        self.git_sha, self.branch, self.build_date = git_sha, branch, build_date
        self.sd_card = sd_card
        if patterns is None:
            patterns = {
                "demo_gs16.pat": make_test_pattern(rows, cols, 16, GrayLevel.GS16),
                "demo_gs2.pat": make_test_pattern(rows, cols, 2, GrayLevel.GS2),
            }
        self._generation = 1  # of the card's file list
        self.files: dict[str, bytes] = _CardFiles(self._files_changed, patterns)
        self.pattern_temp: bytes | None = None
        self.firmware_image: bytes | None = None
        self._analog_steps: list[tuple[float, tuple[int, int]]] = []
        self.analog_in = (0, 0)
        self.analog_loopback: tuple[float, float] | None = None
        self.analog_out_fault = False
        self.absent_panels: set[int] = set()
        self.panels_without_settings: set[int] = set()
        self.panels_without_pages: set[int] = set()
        self.panel_store_fails: set[int] = set()
        self.panel_writes_lost: set[int] = set()
        # The clock of an upload (ended after 30 s without a chunk): a test
        # can put its own in.
        self._clock: Callable[[], float] = time.monotonic
        self.panels_not_applying: set[int] = set()
        # What each panel holds (the panels are not restarted with the
        # controller): made when a panel is first asked.
        self._panel_config: dict[int, _PanelConfig] = {}
        self.sweep_reads = 0
        self.pd_source = "accepts"
        self._panel_flash: dict[int, bytes] = {}  # flash of each programmed panel
        self._ain_cal = [list(_AIN_CAL_STORED), list(_AIN_CAL_STORED)]
        self._ain_cal_saved = True  # a record is in the EEPROM
        self.dio_inputs: list[bool] = [False, False]
        self.dio34_present = True
        self.dio34_inputs: list[bool] = [False, False]
        self.i2c_devices: list[int] = []
        self.i2c_fault = False
        self.i2c_busy = False
        self.i2c_memory: dict[int, bytearray] = {}
        self._i2c_pointer: dict[int, int] = {}
        self.response_delay = 0.0
        self.muted = False
        self.received: list[bytes] = []
        self.lock = threading.RLock()
        self._ports: list[FakePort] = []
        self._telemetry: list[bytes] = []
        self._next_seq = 1
        self._boot_count = 0
        self._boot()

    # -- public helpers ---------------------------------------------------

    @property
    def panel_count(self) -> int:
        """Panels in the arena."""
        return self.rows * self.cols

    @property
    def state(self) -> ArenaState:
        """Current controller state (time-based transitions applied)."""
        with self.lock:
            self._tick()
            return self._state

    @property
    def all_on_range(self) -> int:
        """Brightness range ALL_ON uses (2 after a start, then the last one set)."""
        return self._all_on_range

    @property
    def trial_range(self) -> int | None:
        """Brightness range of the running trial; None = the pattern's own."""
        return self._trial_range - 1 if self._trial_range else None

    @property
    def _range_rules(self) -> bool:
        """The build reads a brightness byte as a range 0-6 (else as a duty)."""
        return Feature.RANGE in self.features

    @property
    def last_error(self) -> ErrorCode | None:
        """Code of the last error since the start that calls for the error glyph.

        In an operating mode that goes dark on an error, no glyph was shown.
        """
        return ErrorCode(self._last_error) if self._last_error else None

    @property
    def pattern_names(self) -> list[str]:
        """Pattern file names in index order (index = position + 1)."""
        return sorted(n for n in self.files if n.lower().endswith(".pat"))

    def unplug(self) -> None:
        """Disconnect every open port, as if the USB cable were pulled."""
        with self.lock:
            for port in self._ports:
                port._dead = True
            self._ports.clear()

    def power_cycle(self) -> None:
        """Switch the controller off and on, as when its power is cut.

        Every open port is disconnected. Unlike after a reset, the event
        log starts empty, and its records are numbered from 1 again.
        """
        with self.lock:
            for port in self._ports:
                port._dead = True
            self._ports.clear()
            self._telemetry.clear()
            self._next_seq = 1
            self._boot_count = 0
            self._boot()

    def inject(self, data: bytes) -> None:
        """Send unsolicited bytes to every connected port (e.g. line noise)."""
        with self.lock:
            for port in self._ports:
                port._push(bytes(data), 0.0)

    # -- lifecycle --------------------------------------------------------

    def _boot(self) -> None:
        now = time.monotonic()
        self._boot_time = now
        self._state = ArenaState.ALL_OFF
        # Calibration points taken and not yet stored, for each input:
        # point number -> (counts times 16, millivolts).
        self._ain_held: list[dict[int, tuple[int, int]]] = [{}, {}]
        # Whether the last save of the calibration also reached the SD card:
        # not known after a start.
        self._ain_cal_mirror = False
        # The analog sampler: no input active, nothing logged.
        self._ain_mask = 0
        self._ain_log_hz = 0
        self._ain_started = now
        self._ain_stopped = now
        self._ain_log_start = now  # start of the first log interval
        self._ain_log_count = 0  # intervals logged since then
        self._ain_log_lost = 0  # intervals that were not kept
        self._panel_messages = 0.0  # frames the panels got since the start
        self._open: _OpenPattern | None = None
        # Frames of the pattern opened last: the firmware keeps the
        # number when the pattern is closed.
        self._last_frames = 0
        self._pattern_id = 0
        self._cur_frame = 0
        self._frame_rate = 0
        self._trial_start = now
        self._trial_start_frame = 0
        self._trial_end: float | None = None
        self._trial_range = 0  # TRIAL_PARAMS parameter 11: 0 = stored, 1-7
        self._all_on_range = _ALL_ON_RANGE_AT_BOOT
        self._last_load_error = 0
        self._generation = 1  # counts from 1 at every start
        self._last_error = 0
        self._error_until = 0.0
        self._op_mode = 0  # Standard after a start
        self._panel_mode = _MODE_TABLE[self._op_mode][0]
        self._refresh_hz = self._default_refresh(GrayLevel.GS16)
        self._refresh_explicit = False
        self._frames_sent = 0.0
        self._metronome_frames = 0.0  # its own count: 0x34 does not clear it
        self._reply_check = True  # on after a start
        self._reply_frames = 0.0  # part of a frame not yet counted
        self._reply_counts = [0, 0]  # replies that matched; of absent panels
        # The same for each panel: number -> [matched, counted as absent].
        self._reply_panel: dict[int, list[int]] = {}
        # The controller knows what the panels received last (a frame went
        # out since the check was last switched); tail messages taken from
        # each present panel since the counters were last cleared.
        self._reply_known = False
        self._tail_accepted = 2
        #: Panels that were asked a question of their own (GET_PANEL_DIAG),
        #: in order: for tests that must show a panel was left alone.
        self.panel_queries: list[int] = []
        self._tail_period = 10  # temperature log period, 100 ms units
        self._scan_id = 0
        self._panel_status: dict[int, PanelStatus] = {}
        self._panel_fp: dict[int, int] = {}  # fingerprints the inventory holds
        self._inventory_flags = PanelInventoryFlag(0)
        self._fp_reads_left: int | None = None  # a fingerprint sweep runs
        self._identity: dict[int, bytes] = {}
        self._identity_done = False
        self._identity_reads_left: int | None = None  # an identity sweep runs
        self._identity_time = now
        self._sweep_id = 0
        # The USB-C power input: the controller starts Power Delivery by
        # itself and takes the 5 V offer of a source with four offers.
        self._pd_state = 4  # PdState.CONTRACT
        self._pd_offers_seen = True
        self._pd_position = 1  # the offer asked for last
        self._pd_asked_ma = 3000
        self._pd_mv, self._pd_ma = 5000, 3000  # the contract
        self._pd_want_ma = 5000  # most current to ask for
        self._pd_reset_sent = False  # a hard reset the source has not seen yet
        self._scan_presence()  # the scan and the fingerprint sweep of a start
        self._finish_fingerprints()
        self._frames_clock = now
        self._spi_mhz = 25
        self._diag_on = False
        self._ao_mv = 0
        self._ao_mode = 0
        self._ao_lut: list[int] = []
        self._dio_role = [2, 1]  # port 1 out_programmable (low), port 2 in_trigger
        self._dio_out = [False, False]
        self._dio34_mode = 0  # inputs after a start
        self._dio34_edges = 0
        self._pwm_duty = [0, 0]  # thousandths; 0 = low, 1000 = high
        self._pwm_watched = [False, False]  # set with SET_DIO34_PWM
        self._pwm_period_us = 1000
        self._pwm_since = now  # up to here the periods are counted
        self._pwm_phase0 = now  # start of a period: both ports go high
        self._pwm_periods = 0.0
        self._pwm_timeout_s = 10
        self._pwm_timed_out = False
        self._pwm_timeouts = 0
        self._host_heard = now
        self._met_zero = (0, 0.0)  # ticks and frames when last cleared
        self._legacy_seek = False
        self._no_skip = False
        self._cmd70 = 0
        self._tel_last_frame: tuple[int, int] | None = None
        self._sd_reads = 0
        self._telemetry_events = True
        self._synthetic = False
        self._synthetic_rate = 0
        self._synthetic_clock = now
        self._synthetic_counter = 0
        # The record numbers go on over a reset, like the log (the firmware
        # keeps both in memory that a reset leaves alone).
        self._dropped = 0
        # The controller's search for command frames in what the host
        # writes: the frame reader's rules, with the controller's limit of a
        # command's length.
        self._parser = FrameReader(max_length=MAX_COMMAND_LENGTH)
        self._upload: _Upload | None = None
        # CRC-32 of the last commit done; None after a begin, a cancel or a
        # restart: a commit sent again finds it.
        self._committed: int | None = None
        # GET_LINK_COUNTERS: commands run, commands refused, replies sent
        # (the reader has the three others; no reply is ever dropped here).
        self._frames_run = self._refused = self._replies_sent = 0
        self._record_state(1, 0, 0)  # STATE(boot)

    @property
    def _metronome_rules(self) -> bool:
        """The build sends on the 8000 Hz clock and has the operating modes.

        Without ``Feature.MODES`` it is an earlier build: refresh rate by
        gray level, any rate taken.
        """
        return Feature.MODES in self.features

    def _default_refresh(self, gray: GrayLevel) -> int:
        """The operating mode's rate, the same for every gray level."""
        if not self._metronome_rules:
            small = (self.rows, self.cols) == (2, 10)
            if gray == GrayLevel.GS2:
                return 1000 if small else 1200
            return 300 if small else 400
        return _MODE_TABLE[self._op_mode][1]

    def _pairs(self) -> int:
        """Panel pairs sent in one frame (panels share a chip select in twos)."""
        return (self.rows * self.cols + 1) // 2

    def _rate_valid(self, hz: int) -> bool:
        """A frame period is a whole number of clock ticks, one or more per pair."""
        return (
            hz != 0 and _METRONOME_HZ % hz == 0 and _METRONOME_HZ // hz >= self._pairs()
        )

    def _micros(self) -> int:
        return int((time.monotonic() - self._boot_time) * 1e6) & 0xFFFFFFFF

    # -- time-based behaviour ---------------------------------------------

    def _tick(self) -> None:
        now = time.monotonic()
        if self._state != ArenaState.ALL_OFF:
            sent = (now - self._frames_clock) * self._refresh_hz
            self._frames_sent += sent
            self._panel_messages += sent  # no command clears this one
            self._metronome_frames += sent
            if self._reply_check:
                # Counted as the frames go out, for the panels as they are
                # known then: a later scan does not change what was counted.
                self._reply_frames += sent
                whole = int(self._reply_frames)
                self._reply_frames -= whole
                absent = sum(
                    s == PanelStatus.ABSENT for s in self._panel_status.values()
                )
                self._reply_counts[0] += whole * (self.panel_count - absent)
                self._reply_counts[1] += whole * absent
                self._reply_known = self._reply_known or whole > 0
                for number in range(1, self.panel_count + 1) if whole else ():
                    gone = self._panel_status.get(number) == PanelStatus.ABSENT
                    self._reply_panel.setdefault(number, [0, 0])[gone] += whole
        self._frames_clock = now
        self._log_analog(now)
        if self._state == ArenaState.ERROR_DISPLAY and now >= self._error_until:
            self._enter_all_off()
        if self._trial_end is not None and now >= self._trial_end:
            self._trial_end = None
            self._enter_all_off()
        if (
            self._state == ArenaState.OPEN_LOOP
            and self._frame_rate
            and self._open
            and self._open.frame_count > 1
        ):
            steps = int((now - self._trial_start) * abs(self._frame_rate))
            sign = 1 if self._frame_rate > 0 else -1
            new = (self._trial_start_frame + sign * steps) % self._open.frame_count
            if new != self._cur_frame:
                self._load_frame(new)
        if self._synthetic and self._synthetic_rate:
            n = int((now - self._synthetic_clock) * self._synthetic_rate)
            for _ in range(min(n, 1000)):
                self._synthetic_counter += 1
                self._record(
                    1,
                    struct.pack("<BBB", 0xFE, 0, 4)
                    + struct.pack("<I", self._synthetic_counter),
                )
            if n:
                self._synthetic_clock = now

    # -- telemetry ring ---------------------------------------------------

    def _record(self, rtype: int, body: bytes, t_us: int | None = None) -> None:
        if not self._telemetry_events:
            return
        stamp = self._micros() if t_us is None else t_us
        rec = struct.pack("<BBII", 10 + len(body), rtype, self._next_seq, stamp) + body
        self._next_seq += 1
        self._telemetry.append(rec)
        if len(self._telemetry) > 4000:  # bounded like the 64 KiB ring
            self._telemetry.pop(0)
            self._dropped += 1

    def _record_state(self, kind: int, code: int, arg: int) -> None:
        self._record(3, struct.pack("<BBH", kind, code, arg & 0xFFFF))

    # -- state transitions ------------------------------------------------

    def _set_state(self, state: ArenaState, arg: int = 0) -> None:
        if state != self._state:
            self._state = state
            self._record_state(2, int(state), arg)

    def _end_trial(self) -> None:
        """Drop what a trial owns: its end time and its per-trial range.

        Every display that is not that trial ends it (all-off, Stop, all-on,
        a streamed frame, a PSRAM frame, the error glyph), as the firmware's
        endTrial() does.
        """
        self._trial_range = 0
        self._trial_end = None

    def _enter_all_off(self) -> None:
        self._set_state(ArenaState.ALL_OFF, self._pattern_id)
        self._end_trial()

    def _show_error(self, code: int) -> None:
        self._last_error = int(code)
        if self._metronome_rules and _MODE_TABLE[self._op_mode][3]:
            # A mode that goes dark on an error (2P imaging): no glyph light
            # on the sample. Telemetry says so with arg 1.
            self._record_state(3, code, 1)
            self._enter_all_off()
            return
        self._end_trial()
        self._state = ArenaState.ERROR_DISPLAY
        self._error_until = time.monotonic() + _ERROR_HOLD_S
        self._record_state(3, code, 0)

    def _validate_header(self, data: bytes, *, for_arena: bool) -> int:
        if len(data) < _HEADER_SIZE:
            return ErrorCode.SD_FILE_ERROR
        hdr = data[:_HEADER_SIZE]
        if (
            hdr[:4] != b"G6PT"
            or (hdr[4] >> 4) != 2
            or crc8_autosar(hdr[:17]) != hdr[17]
        ):
            return ErrorCode.HEADER_CRC
        if struct.unpack_from("<H", hdr, 6)[0] == 0 or hdr[10] not in (1, 2):
            return ErrorCode.HEADER_CRC
        if for_arena:
            panels = hdr[8] * hdr[9]
            mask_bits = bin(int.from_bytes(hdr[11:17], "little")).count("1")
            if not 0 < panels <= 48 or mask_bits > panels:
                return ErrorCode.ARENA_MISMATCH
            larger = (
                Feature.LARGER_PATTERN in self.features
                and hdr[9] == self.cols
                and hdr[8] > self.rows
            )
            if (hdr[8], hdr[9]) != (self.rows, self.cols) and not larger:
                return ErrorCode.ARENA_MISMATCH
        return 0

    def _open_pattern(self, pattern_id: int) -> int:
        if not self.sd_card:
            return ErrorCode.SD_NOT_PRESENT
        names = self.pattern_names
        if not 1 <= pattern_id <= len(names):
            return ErrorCode.BAD_PARAM
        name = names[pattern_id - 1]
        data = self.files[name]
        err = self._validate_header(data, for_arena=True)
        if err:
            return err
        gray = GrayLevel.GS16 if data[10] == 2 else GrayLevel.GS2
        block = panel_block_size(gray)
        self._open = _OpenPattern(
            name=name,
            frame_count=struct.unpack_from("<H", data, 6)[0],
            block_size=block,
            frame_size=FRAME_PREFIX_SIZE + data[8] * data[9] * block + 2,
            sent_panels=self.panel_count,
        )
        self._last_frames = self._open.frame_count
        self._refresh_hz = (
            self._refresh_hz if self._refresh_explicit else self._default_refresh(gray)
        )
        return 0

    def _load_frame(self, index: int) -> bool:
        assert self._open is not None
        self._sd_reads += 1
        data = self.files.get(self._open.name, b"")
        start = _HEADER_SIZE + index * self._open.frame_size
        frame = data[start : start + self._open.frame_size]
        err = 0
        if len(frame) < self._open.frame_size:
            err = ErrorCode.SD_FILE_ERROR
        elif (
            frame[:2] != b"FR"
            or crc16_ccitt_false(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]
        ):
            err = ErrorCode.FRAME_CRC
        if not err and self._range_rules and not self._trial_range:
            # Without a per-trial range the stored bytes are sent: a byte above
            # the largest range is a duty, from a file older than the range.
            block = self._open.block_size
            # Of the blocks that are sent: a file with more rows than the
            # controller drives has blocks that are read and not sent.
            sent_end = FRAME_PREFIX_SIZE + self._open.sent_panels * block
            last_bytes = frame[FRAME_PREFIX_SIZE + block - 1 : sent_end : block]
            if max(last_bytes) > RANGE_MAX:
                err = ErrorCode.OLD_PATTERN
        self._last_load_error = err
        if err:
            self._show_error(err)
            return False
        self._cur_frame = index
        if self._ao_mode == 1:
            n = self._open.frame_count
            self._ao_mv = index * 5000 // (n - 1) if n > 1 else 0
        elif self._ao_lut:
            self._ao_mv = self._ao_lut[index % len(self._ao_lut)]
        # Like the firmware, log a FRAME only when the displayed frame changes.
        if (index, self._pattern_id) != self._tel_last_frame:
            self._tel_last_frame = (index, self._pattern_id)
            self._record(
                2,
                struct.pack(
                    "<HHIHIBB", index, self._pattern_id, 1500, 900, 2000, 0, 0x03
                ),
            )
        return True

    def _enter_pattern_mode(
        self, state: ArenaState, pattern_id: int, rate: int, init: int, ticks: int
    ) -> bool:
        err = self._open_pattern(pattern_id)
        self._last_load_error = err
        self._record_state(7, err, pattern_id)
        if err:
            self._show_error(err)
            return False
        assert self._open is not None
        self._pattern_id = pattern_id
        self._frame_rate = rate
        self._tel_last_frame = None  # a new trial logs its first frame
        if not self._load_frame(init % self._open.frame_count):
            return False
        now = time.monotonic()
        self._trial_start = now
        self._trial_start_frame = self._cur_frame
        self._trial_end = now + ticks * DURATION_TICK_S if ticks else None
        self._set_state(state, pattern_id)
        return True

    # -- the host's bytes --------------------------------------------------

    def feed(self, data: bytes) -> bytes:
        """Process bytes from the host and return the bytes sent back.

        A frame that is not whole waits for its bytes, or for the next
        marker, as long as it must.
        """
        with self.lock:
            self._tick()
            self._parser.feed(data)
            out = bytearray()
            while (frame := self._parser.next()) is not None:
                out += self._run(frame)
            return bytes(out)

    def _run(self, frame: Frame) -> bytes:
        """Carry out one command frame and return the frame of its reply."""
        if frame.request == UNASKED:
            # Number 0 is the controller's own: not run, no reply, counted.
            self._refused += 1
            return b""
        # A command, also one that is then refused: the host is there. Bytes
        # that are no command do not say so.
        self._host_heard_from()
        op, body = frame.opcode, frame.body
        self.received.append(bytes([op]) + body)
        if op not in LONG_COMMANDS and 1 + len(body) > MAX_PLAIN_LENGTH:
            self._refused += 1
            reply = _resp(op, 1, "Command too long")
        elif op not in _DURING_UPLOAD and self._upload_open() is not None:
            # Refused before it ran: nothing changes (no telemetry record,
            # no error glyph for an opcode the build lacks), and the upload
            # stays open.
            self._refused += 1
            reply = _resp(op, ErrorCode.UPLOAD_OPEN, _UPLOAD_OPEN)
        else:
            self._frames_run += 1
            if op == Opcode.STREAM_FRAME:
                reply = self._stream_frame(body)
            elif op == Opcode.UPLOAD_CHUNK and self._implements(op):
                # As the firmware: no CMD record in the telemetry log.
                reply = _HANDLERS[op](self, body)
            else:
                reply = self._binary(op, body)
        return self._reply(frame.request, reply)

    def _reply(self, request: int, reply: _Reply) -> bytes:
        if self.muted:
            return b""
        if 2 + len(reply.payload) > MAX_REPLY_LENGTH:
            raise AssertionError(f"reply to 0x{reply.opcode:02x} is too long")
        out = bytearray()
        if FirmwareFlag.DEBUG_BUILD in self.firmware_flags and self._diag_on:
            ms = int((time.monotonic() - self._boot_time) * 1000)
            text = f"[{ms}] [cmd] reply status={reply.status}"
            out += encode_frame(UNASKED, UNASKED_TEXT, text.encode())
        self._replies_sent += 1
        body = bytes([reply.status]) + reply.payload
        return bytes(out + encode_frame(request, reply.opcode, body))

    # -- handlers ---------------------------------------------------------

    def _stream_frame(self, payload: bytes) -> _Reply:
        sizes = {
            stream_frame_size(self.panel_count, GrayLevel.GS2): GrayLevel.GS2,
            stream_frame_size(self.panel_count, GrayLevel.GS16): GrayLevel.GS16,
        }
        gray = sizes.get(len(payload))
        if gray is None:
            self._enter_all_off()
            return _resp(Opcode.STREAM_FRAME, 1, "Bad stream-frame size")
        block = panel_block_size(gray)
        last_bytes = payload[FRAME_PREFIX_SIZE + block - 1 :: block]
        if self._range_rules and max(last_bytes) > RANGE_MAX:
            # The frame is not taken and the display stays as it is.
            return _resp(Opcode.STREAM_FRAME, 1, _RANGE_REFUSED)
        self._end_trial()
        if not self._refresh_explicit:
            self._refresh_hz = self._default_refresh(gray)
        self._set_state(ArenaState.STREAMING_FRAME)
        return _resp(Opcode.STREAM_FRAME)

    def _binary(self, op: int, p: bytes) -> _Reply:
        # Like the firmware, the CMD record carries the receipt time but is
        # appended after the handler, so records it causes (state changes,
        # frames) precede it in the log with later timestamps.
        t_rx = self._micros()
        if not self._implements(op):
            op = -1  # treated as unknown by this "build"
        handler = _HANDLERS.get(op)
        if handler is None:
            if op == 0x06:
                return _resp(
                    op,
                    1,
                    "SWITCH_GRAYSCALE dropped for G6; mode inferred from stream size",
                )
            echo = op if op >= 0 else self.received[-1][0]
            self._show_error(ErrorCode.UNKNOWN_CMD)
            response = _resp(echo, 1, "Unknown command")
        else:
            response = handler(self, p)
        # Reads a host polls many times a second get no CMD record: the
        # telemetry drain, and a successful read of the analog samples.
        polled = op == Opcode.GET_TELEMETRY_BLOCK or (
            op == Opcode.GET_ANALOG_SAMPLES and response.status == 0
        )
        if not polled:
            echo_op = response.opcode
            plen = min(len(p), 8)
            self._record(
                1, struct.pack("<BBB", echo_op, response.status, plen) + p[:plen], t_rx
            )
        return response

    def _implements(self, op: int) -> bool:
        gate = _GATES.get(op)
        if op in (Opcode.GET_POWER_INPUT, Opcode.SET_POWER_INPUT):
            # Every build since the power input (feature bit 16) knows the
            # command; a board without the hardware refuses it in the reply.
            return int(self.features) >> 16 != 0
        if isinstance(gate, Capability):
            return gate in self.capabilities
        if isinstance(gate, Feature):
            return gate in self.features
        if isinstance(gate, FirmwareFlag):
            return gate in self.firmware_flags
        if isinstance(gate, FirmwareRecord):
            # The record comes with GET_FIRMWARE_VERSION, which needs HEALTH.
            return (
                Capability.HEALTH in self.capabilities
                and self.firmware_record >= gate.version
            )
        return True

    def _display_running(self) -> bool:
        return self._state != ArenaState.ALL_OFF

    # Display control

    def _all_off(self, p: bytes) -> _Reply:
        self._enter_all_off()
        return _resp(Opcode.ALL_OFF, 0, "All-Off Received")

    def _all_on(self, p: bytes) -> _Reply:
        if self._range_rules:
            if len(p) > 1:
                return _resp(Opcode.ALL_ON, 1, "Expected [01 FF] or [02 FF range]")
            if p:
                if p[0] > RANGE_MAX:
                    return _resp(Opcode.ALL_ON, 1, _RANGE_REFUSED)
                self._all_on_range = p[0]
        self._end_trial()
        if not self._refresh_explicit:
            self._refresh_hz = self._default_refresh(GrayLevel.GS16)
        self._set_state(ArenaState.ALL_ON)
        return _resp(Opcode.ALL_ON, 0, "All-On Received")

    def _outputs_off(self) -> bool:
        """Every output off, as Stop does it. False: Analog Out did not answer."""
        if not self._range_rules:
            return True
        self._ao_lut = []
        for i, role in enumerate(self._dio_role):
            if role == DioRole.OUT_PROGRAMMABLE:
                self._dio_out[i] = False
        self._pwm_off()  # Digital IO 3 and 4 low; they stay outputs
        if self.analog_out_fault:
            return False  # the converter keeps its level
        self._ao_mv = 0
        return True

    def _outputs_off_before(self, op: int) -> _Reply | None:
        """Before a long operation an operator starts (0x8F, 0xC8, 0xC9, 0xD0).

        A Stop sent meanwhile runs only after it, and must find nothing left
        on. Call after the last check of the request. Returns the refusal
        when Analog Out did not answer: the operation does not begin.
        """
        if self._outputs_off():
            return None
        return _resp(op, 1, "Not started: Analog Out did not answer (I2C)")

    def _stop(self, p: bytes) -> _Reply:
        # Stop: dark, and (firmware with the brightness range) every output
        # off. ALL_OFF and the end of a timed trial blank the display only.
        outputs_ok = self._outputs_off()
        self._enter_all_off()
        if not outputs_ok:
            return _resp(
                Opcode.STOP_DISPLAY,
                1,
                "Display stopped; Analog Out did not answer (I2C)",
            )
        return _resp(Opcode.STOP_DISPLAY, 0, "Display has been stopped")

    def _system_reset(self, p: bytes) -> _Reply:
        response = _resp(Opcode.SYSTEM_RESET, 0, "rebooting")
        for port in self._ports:
            port._dead_after_drain = True
        self._ports.clear()
        self._boot_count += 1
        self._boot()
        return response

    def _trial_params(self, p: bytes) -> _Reply:
        op = Opcode.TRIAL_PARAMS
        if len(p) < 11:
            self._show_error(ErrorCode.BAD_PAYLOAD_LEN)
            return _resp(op, 1, "TRIAL_PARAMS too short")
        mode = p[0]
        pattern_id, rate, init, _gain, ticks = struct.unpack_from("<HhHhH", p, 1)
        states = {
            2: ArenaState.OPEN_LOOP,
            3: ArenaState.SHOW_FRAME,
            4: ArenaState.CLOSED_LOOP,
        }
        if mode not in states:
            self._show_error(ErrorCode.BAD_PARAM)
            return _resp(op, 1, "TRIAL_PARAMS: mode must be 2/3/4")
        range_param = p[11] if len(p) >= 12 else 0
        if self._range_rules and range_param > RANGE_MAX + 1:
            self._show_error(ErrorCode.BAD_PARAM)
            return _resp(
                op, 1, "TRIAL_PARAMS: range must be 0 (stored) or 1-7 (range 0-6)"
            )
        self._trial_range = range_param
        if self._enter_pattern_mode(states[mode], pattern_id, rate, init, ticks):
            return _resp(op)
        self._trial_range = 0
        if self._last_load_error == ErrorCode.OLD_PATTERN:
            return _resp(
                op,
                1,
                "TRIAL_PARAMS: the pattern stores a duty, not a range (old file): "
                "rewrite it or name a range",
            )
        return _resp(op, 1, "TRIAL_PARAMS: load failed")

    def _set_pattern_id(self, p: bytes) -> _Reply:
        op = Opcode.SET_PATTERN_ID
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 03 id_lo id_hi]")
        pattern_id = struct.unpack("<H", p)[0]
        self._trial_range = 0
        if not self._enter_pattern_mode(ArenaState.SHOW_FRAME, pattern_id, 0, 0, 0):
            return _resp(op, 1, "SET_PATTERN_ID: load failed")
        return _resp(op, 0, p)

    def _set_frame_position(self, p: bytes) -> _Reply:
        op = Opcode.SET_FRAME_POSITION
        self._cmd70 += 1
        if len(p) < 2:
            self._show_error(ErrorCode.BAD_PAYLOAD_LEN)
            return _resp(op, 1, "SET_FRAME_POSITION too short")
        index = struct.unpack_from("<H", p)[0]
        if self._open is None:
            self._show_error(ErrorCode.BAD_PARAM)
            return _resp(
                op,
                1,
                "SET_FRAME_POSITION: no pattern selected (send trial-params first)",
            )
        if index >= self._open.frame_count:
            self._show_error(ErrorCode.BAD_PARAM)
            return _resp(op, 1, "SET_FRAME_POSITION: index out of range")
        if not self._load_frame(index):
            return _resp(op, 1, "SET_FRAME_POSITION: frame read failed")
        self._set_state(ArenaState.SHOW_FRAME, self._pattern_id)
        return _resp(op)

    def _get_frame_position(self, p: bytes) -> _Reply:
        # As the firmware: the count of the pattern opened last, also
        # after that pattern was closed.
        return _resp(
            Opcode.GET_FRAME_POSITION,
            0,
            struct.pack("<HH", self._cur_frame, self._last_frames),
        )

    def _psram_index(self, p: bytes) -> _Reply:
        if not self._range_rules:
            if len(p) < 2:
                self._show_error(ErrorCode.BAD_PAYLOAD_LEN)
                return _resp(Opcode.DISPLAY_PSRAM_INDEX, 1, "DISPLAY_PSRAM too short")
        elif len(p) != 3:
            self._show_error(ErrorCode.BAD_PAYLOAD_LEN)
            return _resp(
                Opcode.DISPLAY_PSRAM_INDEX, 1, "DISPLAY_PSRAM needs index(2) range(1)"
            )
        elif p[2] > RANGE_MAX:
            self._show_error(ErrorCode.BAD_PARAM)
            return _resp(Opcode.DISPLAY_PSRAM_INDEX, 1, _RANGE_REFUSED)
        self._end_trial()
        self._set_state(ArenaState.PSRAM_PLAY)
        return _resp(Opcode.DISPLAY_PSRAM_INDEX)

    def _set_refresh(self, p: bytes) -> _Reply:
        if len(p) != 2:
            return _resp(Opcode.SET_REFRESH_RATE, 1, "Expected [03 16 hz_lo hz_hi]")
        hz = struct.unpack("<H", p)[0]
        if not self._metronome_rules:
            if hz > 0:  # an earlier build: 0 is acknowledged and changes nothing
                self._refresh_hz, self._refresh_explicit = hz, True
            return _resp(Opcode.SET_REFRESH_RATE)
        if hz == 0:
            return _resp(Opcode.SET_REFRESH_RATE, 1, "refresh rate must be 1 or more")
        if not self._rate_valid(hz):
            return _resp(Opcode.SET_REFRESH_RATE, 1, _REFRESH_REFUSED)
        self._refresh_hz, self._refresh_explicit = hz, True
        return _resp(Opcode.SET_REFRESH_RATE)

    def _get_refresh(self, p: bytes) -> _Reply:
        return _resp(
            Opcode.GET_REFRESH_RATE, 0, struct.pack("<H", self._refresh_hz & 0xFFFF)
        )

    def _set_panel_mode(self, p: bytes) -> _Reply:
        op = Opcode.SET_PANEL_DISPLAY_MODE
        if len(p) != 1:
            return _resp(op, 1, "Expected [02 1B mode]")
        if p[0] > 3:
            return _resp(op, 1, "mode must be 0-3 (oneshot/persist/triggered/gated)")
        self._panel_mode = p[0]
        return _resp(op, 0, p)

    def _get_panel_mode(self, p: bytes) -> _Reply:
        return _resp(Opcode.GET_PANEL_DISPLAY_MODE, 0, bytes([self._panel_mode]))

    def _set_operating_mode(self, p: bytes) -> _Reply:
        op = Opcode.SET_OPERATING_MODE
        if len(p) != 1 or p[0] not in _MODE_TABLE:
            return _resp(op, 1, "Expected [02 1D mode], mode 0 Standard, 1 2P imaging")
        if self._state != ArenaState.ALL_OFF:
            return _resp(op, 1, "stop the display first")
        if not self._rate_valid(_MODE_TABLE[p[0]][1]):
            # More panel pairs than clock ticks in the mode's frame period.
            return _resp(op, 1, "this build's metronome cannot send that mode")
        self._op_mode = p[0]
        self._panel_mode, self._refresh_hz = _MODE_TABLE[p[0]][:2]
        self._refresh_explicit = False
        return self._operating_mode_reply(op)

    def _get_operating_mode(self, p: bytes) -> _Reply:
        return self._operating_mode_reply(Opcode.GET_OPERATING_MODE)

    def _operating_mode_reply(self, op: int) -> _Reply:
        panel_mode, refresh_hz, tick_source, dark_on_error = _MODE_TABLE[self._op_mode]
        in_force = (panel_mode, refresh_hz) == (self._panel_mode, self._refresh_hz)
        record = struct.pack(
            "<BBBBHBBHHBBBB",
            2,  # record version
            self._op_mode if in_force else _MODE_CUSTOM,
            self._op_mode,
            self._panel_mode,
            self._refresh_hz & 0xFFFF,
            tick_source,
            (0x01 if self._display_running() else 0) | (0x02 if dark_on_error else 0),
            _METRONOME_HZ,
            _METRONOME_HZ // self._refresh_hz if self._refresh_hz else 0,
            self._pairs(),
            self._all_on_range,
            RANGE_MAX,
            self.board_id,
        )
        return _resp(op, 0, record)

    def _frames_sent_get(self, p: bytes) -> _Reply:
        return _resp(
            Opcode.GET_FRAMES_SENT,
            0,
            struct.pack("<I", int(self._frames_sent) & 0xFFFFFFFF),
        )

    def _frames_sent_reset(self, p: bytes) -> _Reply:
        self._frames_sent = 0.0
        return _resp(Opcode.RESET_FRAMES_SENT)

    # SD card

    def _file_count(self, p: bytes) -> _Reply:
        count = len(self.pattern_names) if self.sd_card else 0
        return _resp(Opcode.GET_FILE_COUNT, 0, struct.pack("<H", count))

    def _pattern_filename(self, p: bytes) -> _Reply:
        op = Opcode.GET_PATTERN_FILENAME
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 82 idx_lo idx_hi]")
        idx = struct.unpack("<H", p)[0]
        names = self.pattern_names if self.sd_card else []
        if not 1 <= idx <= len(names):
            return _resp(op, 1, "Index out of range")
        raw = names[idx - 1].encode()
        return _resp(op, 0, bytes([len(raw)]) + raw)

    def _pattern_info(self, p: bytes) -> _Reply:
        op = Opcode.GET_PATTERN_INFO
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 88 idx_lo idx_hi]")
        idx = struct.unpack("<H", p)[0]
        if not self.sd_card:
            return _resp(op, ErrorCode.SD_NOT_PRESENT, "pattern info read failed")
        names = self.pattern_names
        if not 1 <= idx <= len(names):
            return _resp(op, ErrorCode.BAD_PARAM, "pattern info read failed")
        data = self.files[names[idx - 1]]
        err = self._validate_header(data, for_arena=False)
        gray = GrayLevel.GS16 if len(data) > 10 and data[10] == 2 else GrayLevel.GS2
        stored_offset = _HEADER_SIZE + FRAME_PREFIX_SIZE + panel_block_size(gray) - 1
        if not err and len(data) <= stored_offset:
            err = ErrorCode.SD_FILE_ERROR
        if err:
            return _resp(op, err, "pattern info read failed")
        arena_id = ((data[4] & 0x0F) << 2) | (data[5] >> 6)
        stored = data[stored_offset]
        payload = struct.pack(
            "<HBBBBBIBB",
            struct.unpack_from("<H", data, 6)[0],
            data[10],
            data[8],
            data[9],
            arena_id,
            data[5] & 0x3F,
            len(data),
            stored,
            1 if stored > RANGE_MAX else 0,  # flags, bit 0: an old file (a duty)
        )
        if not self._range_rules:
            payload = payload[:-1]  # firmware before the range: no flags byte
        return _resp(op, 0, payload)

    def _rename(self, p: bytes) -> _Reply:
        op = Opcode.SET_PATTERN_FILENAME
        if len(p) < 3:
            return _resp(op, 1, "Too short")
        idx, name_len = struct.unpack_from("<HB", p)
        if name_len == 0 or name_len >= 64 or len(p) < 3 + name_len:
            return _resp(op, 1, "Bad name length")
        names = self.pattern_names if self.sd_card else []
        if idx > len(names):
            return _resp(op, 1, "Index out of range")
        new_name = p[3 : 3 + name_len].decode("ascii", errors="replace")
        if not self.sd_card:
            return _resp(op, ErrorCode.SD_NOT_PRESENT, "Rename failed")
        if idx == 0:
            if self.pattern_temp is None:
                return _resp(op, ErrorCode.SD_FILE_ERROR, "Rename failed")
            data, self.pattern_temp = self.pattern_temp, None
        else:
            data = self.files.pop(names[idx - 1])
            if self._open and self._open.name == names[idx - 1]:
                self._open = None
        candidate, n = new_name, 1
        while candidate in self.files and n <= 999:
            candidate, n = f"X{n:03d}_{new_name}", n + 1
        self.files[candidate] = data
        new_names = self.pattern_names
        new_idx = new_names.index(candidate) + 1 if candidate in new_names else 0
        return _resp(op, 0, struct.pack("<H", new_idx))

    def _files_changed(self) -> None:
        """A file was added, deleted, renamed or rewritten."""
        self._generation = self._generation % 0xFFFF + 1

    def _pattern_block(self, p: bytes) -> _Reply:
        op = Opcode.GET_PATTERN_BLOCK
        if self._display_running():
            return _resp(op, ErrorCode.DISPLAY_ACTIVE, "Stop display first")
        if len(p) != 8:
            return _resp(op, 1, "Expected [8C index u16, offset u32, length u16]")
        idx, offset, want = struct.unpack("<HIH", p)
        if not self.sd_card:
            return _resp(op, ErrorCode.SD_NOT_PRESENT, "SD card not present")
        if idx >= MANIFEST_BIN_INDEX:
            if idx - MANIFEST_BIN_INDEX >= len(_ROOT_FILES):
                return _resp(op, 1, "Index out of range")
            name = _ROOT_FILES[idx - MANIFEST_BIN_INDEX]
            if name not in self.files:
                return _resp(op, ErrorCode.SD_FILE_ERROR, "File not found")
        else:
            names = self.pattern_names
            if not 1 <= idx <= len(names):
                return _resp(op, 1, "Index out of range")
            name = names[idx - 1]
        data = self.files[name]
        if offset > len(data):
            return _resp(op, 1, "Offset past the end of the file")
        piece = data[offset : offset + min(want, PATTERN_BLOCK_MAX)]
        header = struct.pack("<IIHH", len(data), offset, self._generation, idx)
        return _resp(op, 0, header + piece)

    # Files in frames: begin, chunks, commit

    def _upload_open(self) -> _Upload | None:
        """The upload that is open, if it has not been left for too long."""
        upload = self._upload
        if upload is not None and self._clock() - upload.touched >= _UPLOAD_IDLE_S:
            upload = self._upload = None
        return upload

    def _upload_begin(self, p: bytes) -> _Reply:
        op = Opcode.UPLOAD_BEGIN
        if len(p) != 10:
            return _resp(op, 1, "Expected [87 target u16, size u32, CRC-32 u32]")
        target, size, crc = struct.unpack("<HII", p)
        if self._display_running():
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, "Stop display before writing to SD"
            )
        # A begin ends an upload that was left open, and what a commit
        # sent again would find.
        self._upload = self._committed = None
        if not self.sd_card:
            return _resp(op, ErrorCode.SD_NOT_PRESENT, "SD card not present")
        if size == 0:
            return _resp(op, 1, "Empty upload not supported")
        if target != UPLOAD_TARGET_FIRMWARE and target > len(self.pattern_names):
            return _resp(op, 1, "Index out of range")
        self._upload = _Upload(target, size, crc, self._clock())
        return _resp(op, 0, struct.pack("<H", UPLOAD_CHUNK_MAX))

    def _upload_chunk(self, p: bytes) -> _Reply:
        op = Opcode.UPLOAD_CHUNK
        if self._display_running():  # the upload stays open
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, "Stop display before writing to SD"
            )
        if len(p) < 5:
            return _resp(op, 1, "Expected [89 offset u32, 1 to 4096 bytes]")
        upload = self._upload_open()
        if upload is None:
            return _resp(op, ErrorCode.NO_UPLOAD, "No upload is open")
        offset, piece = struct.unpack_from("<I", p)[0], p[4:]
        if len(piece) > UPLOAD_CHUNK_MAX:
            return _resp(op, 1, "Expected 1 to 4096 bytes")
        if upload.last == (offset, len(piece)):
            # The last chunk again (its reply did not arrive): not written twice.
            upload.touched = self._clock()
            return _resp(op, 0, struct.pack("<I", len(upload.data)))
        if offset != len(upload.data):
            return _resp(op, 2, struct.pack("<I", len(upload.data)))
        if offset + len(piece) > upload.size:
            return _resp(op, 1, "More bytes than the begin named")
        if not self.sd_card:  # the card does not take the chunk
            self._upload = None
            return _resp(op, 1, "SD write error (card full?)")
        upload.data += piece
        upload.last = (offset, len(piece))
        upload.touched = self._clock()  # a chunk that is refused does not count
        return _resp(op, 0, struct.pack("<I", len(upload.data)))

    def _upload_commit(self, p: bytes) -> _Reply:
        op = Opcode.UPLOAD_COMMIT
        if self._display_running():  # the upload stays open
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, "Stop display before writing to SD"
            )
        upload = self._upload_open()
        if upload is None:
            if self._committed is not None:
                # The commit again (its reply did not arrive): the CRC-32 of
                # the one that was done.
                return _resp(op, 0, struct.pack("<I", self._committed))
            return _resp(op, ErrorCode.NO_UPLOAD, "No upload is open")
        self._upload = None  # whatever comes of it
        data = bytes(upload.data)
        if len(data) != upload.size:
            return _resp(op, 7, "Fewer bytes than the begin named")
        if crc32(data) != upload.crc:
            return _resp(op, 7, "CRC-32 does not match")
        if not self.sd_card:
            return _resp(op, 1, "SD write error (card full?)")
        # An index that named these bytes names others from here on, also
        # for the staging file: the generation of the list goes up.
        self._open = None
        if upload.target == UPLOAD_TARGET_FIRMWARE:
            self.firmware_image = data
            self._files_changed()
        elif upload.target == UPLOAD_TARGET_STAGING:
            self.pattern_temp = data
            self._files_changed()
        else:
            # The id names its file now, as in the firmware: no command
            # changes the list while an upload is open.
            self.files[self.pattern_names[upload.target - 1]] = data
        self._committed = crc32(data)
        return _resp(op, 0, struct.pack("<I", self._committed))

    def _upload_cancel(self, p: bytes) -> _Reply:
        self._upload = self._committed = None
        return _resp(Opcode.UPLOAD_CANCEL)

    def _link_counters(self, p: bytes) -> _Reply:
        reader = self._parser
        return _resp(
            Opcode.GET_LINK_COUNTERS,
            0,
            struct.pack(
                "<B7I",
                2,
                self._frames_run,
                reader.bad,
                reader.unfinished,
                self._refused,
                reader.discarded,
                self._replies_sent,
                0,  # replies dropped: this controller's USB takes them all
            ),
        )

    def _delete(self, p: bytes) -> _Reply:
        op = Opcode.DELETE_PATTERN_FILE
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 86 idx_lo idx_hi]")
        idx = struct.unpack("<H", p)[0]
        if not self.sd_card:
            return _resp(op, ErrorCode.SD_NOT_PRESENT, "Delete failed")
        if idx == 0:
            if self.pattern_temp is None:
                return _resp(op, ErrorCode.BAD_PARAM, "Delete failed")
            self.pattern_temp = None
            return _resp(op)
        names = self.pattern_names
        if idx > len(names):
            return _resp(op, ErrorCode.BAD_PARAM, "Delete failed")
        del self.files[names[idx - 1]]
        if self._open and self._open.name == names[idx - 1]:
            self._open = None
        return _resp(op)

    def _purge(self, p: bytes) -> _Reply:
        op = Opcode.PURGE_MEMORY
        if p:
            return _resp(op, 1, "Expected [01 8F]")
        if self._display_running():
            return _resp(op, ErrorCode.DISPLAY_ACTIVE, "Stop display first")
        if (refused := self._outputs_off_before(op)) is not None:
            return refused
        if not self.sd_card:
            return _resp(op, ErrorCode.SD_NOT_PRESENT, "Purge-memory failed")
        self.files.clear()
        self.pattern_temp = self.firmware_image = None
        self._open = None
        self._upload = None  # its temporary file goes with the rest
        return _resp(op)

    # Analog / digital I/O

    def _set_ao(self, p: bytes) -> _Reply:
        op = Opcode.SET_AO_VOLTAGE
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 A0 mv_lo mv_hi]")
        mv = struct.unpack("<H", p)[0]
        if mv > 5000:
            return _resp(op, 1, "mv out of range (0-5000)")
        if self._ao_mode != 0:
            return _resp(
                op, 1, "AO is in frame_number mode - SET_AO_MODE (0xA3) 0 first"
            )
        if self.analog_out_fault:
            return _resp(op, 1, "I2C write failed")
        self._ao_mv, self._ao_lut = mv, []
        return _resp(op, 0, p)

    def _get_ao(self, p: bytes) -> _Reply:
        if self.analog_out_fault:
            return _resp(Opcode.GET_AO_VOLTAGE, 1, "I2C read failed (boot status 0x00)")
        code = self._ao_mv * 4095 // 5000
        # Level, status at the start, power-on default, power-down bits.
        payload = struct.pack("<HBHB", code * 5000 // 4095, 0, 0, 0)
        return _resp(Opcode.GET_AO_VOLTAGE, 0, payload)

    def _set_ao_lut(self, p: bytes) -> _Reply:
        op = Opcode.SET_AO_LUT
        if len(p) < 5:
            return _resp(op, 1, "Too short (need mode+step_hz+count)")
        if self._ao_mode != 0:
            return _resp(
                op, 1, "AO is in frame_number mode - SET_AO_MODE (0xA3) 0 first"
            )
        mode, _step, count = struct.unpack_from("<BHH", p)
        if mode > 1:
            return _resp(op, 1, "mode must be 0 (frame-locked) or 1 (time-based)")
        if not 1 <= count <= 4096:
            return _resp(op, 1, "count out of range (1-4096)")
        if 6 + 2 * count != len(p) + 1:
            return _resp(op, 1, "count/length mismatch")
        values = list(struct.unpack_from(f"<{count}H", p, 5))
        if any(v > 5000 for v in values):
            return _resp(op, 1, "mv out of range (0-5000)")
        self._ao_lut, self._ao_mv = values, values[0]
        return _resp(op, 0, struct.pack("<H", count))

    def _set_ao_mode(self, p: bytes) -> _Reply:
        op = Opcode.SET_AO_MODE
        if len(p) != 1:
            return _resp(op, 1, "Expected [02 A3 mode]")
        if p[0] > 1:
            return _resp(op, 1, "mode must be 0 (programmable) or 1 (frame_number)")
        self._ao_mode = p[0]
        if self._ao_mode == 1:
            self._ao_lut = []
            if self._open:
                n = self._open.frame_count
                self._ao_mv = self._cur_frame * 5000 // (n - 1) if n > 1 else 0
        return _resp(op)

    @property
    def analog_in(self) -> tuple[int, int]:
        """Millivolts on Analog In 1 and 2."""
        return self._analog_steps[-1][1]

    @analog_in.setter
    def analog_in(self, mv: tuple[int, int]) -> None:
        now = time.monotonic()
        # Keep the steps the stored samples can still show, and one before.
        horizon = now - ANALOG_SAMPLES_KEPT / 1000 - 1.0
        steps = self._analog_steps
        while len(steps) > 1 and steps[1][0] < horizon:
            del steps[0]
        steps.append((now, (int(mv[0]), int(mv[1]))))

    def _analog_at(self, when: float) -> tuple[int, int]:
        """The inputs at a time: the last values set before it."""
        value = self._analog_steps[0][1]
        for t, mv in self._analog_steps:
            if t > when:
                break
            value = mv
        return self._with_loopback(value)

    def _analog_now(self) -> tuple[int, int]:
        return self._with_loopback(self.analog_in)

    def _with_loopback(self, mv: tuple[int, int]) -> tuple[int, int]:
        ain1, ain2 = mv
        if self.analog_loopback is not None:
            gain, offset = self.analog_loopback
            code = self._ao_mv * 4095 // 5000  # what the 12-bit DAC really outputs
            ain1 = max(-10000, min(10000, round(gain * code * 5000 / 4095 + offset)))
        return ain1, ain2

    @property
    def analog_calibrated(self) -> tuple[bool, bool]:
        """Whether Analog In 1 and 2 have stored calibration points.

        Setting it stores the simulation's own points (0 V and 5 V) or
        erases the points, and sets the deadband to 0.
        """
        return self._ain_cal[0][0] != 0, self._ain_cal[1][0] != 0

    @analog_calibrated.setter
    def analog_calibrated(self, value: tuple[bool, bool]) -> None:
        for cal, calibrated in zip(self._ain_cal, value, strict=True):
            cal[:] = _AIN_CAL_STORED if calibrated else _AIN_CAL_NONE
        self._ain_cal_saved = any(value)
        self._ain_cal_mirror = self._ain_cal_saved and self.sd_card

    def _analog_cal_flags(self) -> int:
        if Capability.AI_CAL not in self.capabilities:
            return 0
        return self.analog_calibrated[0] | self.analog_calibrated[1] << 1

    def _analog_in(self, p: bytes) -> _Reply:
        ain1, ain2 = self._analog_now()
        flags = (
            self._analog_cal_flags()
            | 0x04  # the converter runs at 12 bits
            | (0x08 if abs(ain1) >= 10000 else 0)
            | (0x10 if abs(ain2) >= 10000 else 0)
        )
        return _resp(Opcode.GET_ANALOG_IN, 0, struct.pack("<hhB", ain1, ain2, flags))

    def _analog_in_raw(self, p: bytes) -> _Reply:
        # The counts the calibration record below stands for: 12 bits, its
        # point A at 0 V and its point B at 5 V.
        counts = [
            max(0, min(4095, round(_AIN_COUNTS_0V + mv * _AIN_COUNTS_PER_MV)))
            for mv in self._analog_now()
        ]
        return _resp(Opcode.GET_ANALOG_IN_RAW, 0, struct.pack("<HH", *counts))

    def _analog_in_config_reply(self, op: int) -> _Reply:
        # Firmware with the operating modes samples from its start; other
        # firmware while an input is active.
        always = Feature.MODES in self.features
        sampling = always or bool(self._ain_mask)
        recording = sampling and bool(self._ain_log_hz) and self._telemetry_events
        end = time.monotonic() if sampling else self._ain_stopped
        samples = max(0, int((end - self._ain_started) * 1000)) & 0xFFFFFFFF
        record = struct.pack(
            "<BBHHBIIIH",
            1,
            self._ain_mask,
            1000,
            self._ain_log_hz,
            (0x01 if sampling else 0) | (0x02 if recording else 0),
            samples,
            0,
            self._ain_log_lost & 0xFFFFFFFF,
            2,
        )
        return _resp(op, 0, record)

    def _log_analog(self, now: float) -> None:
        """Write the log samples of the intervals that have ended.

        One STATE record of kind 18 for each active input and interval,
        with the time the interval started, as the firmware stamps its
        first conversion; the value is the input at that time, where the
        firmware logs the mean. While telemetry events are off the samples
        are dropped. After a long silence only the latest intervals are
        written, and the others counted as lost, like the firmware's queue.
        """
        if not (self._ain_mask and self._ain_log_hz):
            return
        period = 1.0 / self._ain_log_hz
        ended = int((now - self._ain_log_start) / period)
        first = max(self._ain_log_count, ended - _AIN_LOG_QUEUE)
        self._ain_log_lost += first - self._ain_log_count
        self._ain_log_count = ended
        # In whole microseconds from the start of the first interval, so that
        # the stamps are evenly spaced whatever the start time rounds to.
        start_us = round((self._ain_log_start - self._boot_time) * 1e6)
        for interval in range(first, ended):
            when = self._ain_log_start + interval * period
            values = self._analog_at(when)
            stamp = (start_us + round(interval * 1e6 * period)) & 0xFFFFFFFF
            for channel in (1, 2):
                if not self._ain_mask & channel:
                    continue
                mv = values[channel - 1]
                code = (
                    channel
                    | (0x80 if self._analog_cal_flags() & channel else 0)
                    | (0x40 if abs(mv) >= 10000 else 0)
                )
                self._record(3, struct.pack("<BBH", 18, code, mv & 0xFFFF), stamp)

    def _set_analog_in_config(self, p: bytes) -> _Reply:
        op = Opcode.SET_ANALOG_IN_CONFIG
        if len(p) != 3:
            return _resp(op, 1, "Expected [04 90 active_mask log_hz_lo log_hz_hi]")
        if self._state == ArenaState.CLOSED_LOOP:
            return _resp(op, 1, "stop the closed-loop trial first")
        mask, log_hz = struct.unpack("<BH", p)
        if mask & ~0x03:
            return _resp(op, 1, "active mask: bit0 Analog In 1, bit1 Analog In 2")
        if log_hz not in ANALOG_LOG_RATES_HZ:
            return _resp(op, 1, "log rate must be 0, 10, 50, 100, 250 or 500 Hz")
        if mask == 0 and log_hz:
            return _resp(op, 1, "logging needs an active channel")
        now = time.monotonic()
        if mask:
            self._ain_started = now  # a start begins a new run
            self._ain_log_start = now  # and drops what was not yet logged
            self._ain_log_count = 0
            self._ain_log_lost = 0
        elif self._ain_mask:
            self._ain_stopped = now  # a stop keeps the counters
        self._ain_mask, self._ain_log_hz = mask, log_hz
        return self._analog_in_config_reply(op)

    def _analog_in_config(self, p: bytes) -> _Reply:
        return self._analog_in_config_reply(Opcode.GET_ANALOG_IN_CONFIG)

    def _analog_samples(self, p: bytes) -> _Reply:
        op = Opcode.GET_ANALOG_SAMPLES
        if len(p) != 5:
            return _resp(op, 1, "Expected [06 97 first u32 max u8]")
        first, most = struct.unpack("<IB", p)
        if most == 0 or most > ANALOG_SAMPLES_MAX:
            most = ANALOG_SAMPLES_MAX
        # One sample a millisecond since the start; the last 4096 are kept.
        next_number = max(0, int((time.monotonic() - self._boot_time) * 1000))
        if first == 0xFFFFFFFF:
            first = max(next_number - most, 0)
        first = max(first, next_number - ANALOG_SAMPLES_KEPT)
        first = min(first, next_number)  # a number not yet taken: none
        count = min(most, next_number - first)
        supply = Feature.POWER_INPUT in self.features
        samples = b""
        for number in range(first, first + count):
            ain1, ain2 = self._analog_at(self._boot_time + number / 1000)
            samples += struct.pack(
                "<hhHB",
                ain1,
                ain2,
                180 if supply else 0,
                (0 if supply else 0x04)
                | (0x08 if abs(ain1) >= 10000 else 0)
                | (0x10 if abs(ain2) >= 10000 else 0),
            )
        flags = self._analog_cal_flags() | (0x04 if supply else 0)
        header = struct.pack("<BBIIB", 1, flags, next_number, first, count)
        return _resp(op, 0, header + samples)

    def _analog_cal_record(self) -> bytes:
        # Version 2, a 12-bit converter; source 1 = the EEPROM, 0 = nothing
        # stored; flags bit 0 = the last save also reached the SD card, bits
        # 1 to 4 = the points held for a commit (input 1 A and B, input 2 A
        # and B).
        flags = 0x01 if self._ain_cal_mirror else 0
        for i, held in enumerate(self._ain_held):
            flags |= ((0 in held) | (1 in held) << 1) << (1 + 2 * i)
        record = bytes([2, 12, 1 if self._ain_cal_saved else 0, flags])
        for cal in self._ain_cal:
            record += struct.pack("<BHhHhHI", *cal)
        return record

    def _analog_cal(self, p: bytes) -> _Reply:
        return _resp(Opcode.GET_ANALOG_CAL, 0, self._analog_cal_record())

    def _set_analog_cal(self, p: bytes) -> _Reply:
        op = Opcode.SET_ANALOG_CAL
        if len(p) < 2:
            return _resp(op, 1, "Expected [len A6 ch action args]")
        if self._display_running():
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, "Stop display before analog calibration"
            )
        channel, action, args = p[0], p[1], p[2:]
        if channel not in (1, 2):
            return _resp(op, 1, "ch must be 1 or 2")
        cal, held = self._ain_cal[channel - 1], self._ain_held[channel - 1]
        if action in (0, 1):  # sample point A or B
            if len(args) < 2:
                return _resp(op, 1, "sample needs the applied voltage [mv_lo mv_hi]")
            # A refused sample leaves no point held: an older one cannot be
            # committed by mistake.
            held.pop(action, None)
            volts = self._analog_now()[channel - 1]
            counts = max(0.0, min(4095.0, _AIN_COUNTS_0V + volts * _AIN_COUNTS_PER_MV))
            low, high = math.floor(counts), math.ceil(counts)
            if low < _AIN_CLIP_GUARD or high > 4095 - _AIN_CLIP_GUARD:
                return _resp(
                    op,
                    1,
                    f"input clipped (min {low} max {high} counts): point not taken",
                )
            part = counts - low  # the share of the readings one count higher
            mean, sd = round(counts * 16), round(16 * math.sqrt(part * (1 - part)))
            held[action] = (mean, int.from_bytes(args[:2], "little", signed=True))
            return _resp(
                op,
                0,
                struct.pack("<BBHHHHH", channel, action, mean, sd, low, high, 1024),
            )
        if action == 2:  # the deadband: stored at once
            if len(args) < 2:
                return _resp(op, 1, "deadband needs [mv_lo mv_hi]")
            deadband = int.from_bytes(args[:2], "little")
            if deadband > 2000:
                return _resp(op, 1, "deadband must be 0..2000 mV")
            cal[5] = deadband
        elif action == 3:  # commit: nothing, [time u32] or [time u32, method]
            if len(args) not in (0, 4, 5):
                return _resp(
                    op, 1, "commit takes nothing, [time u32] or [time u32, method]"
                )
            # A build without the feature bit does not read the method byte.
            named = len(args) == 5 and Feature.AI_CAL_SHORT_SPAN in self.features
            method = args[4] if named else 1
            if method not in (1, 2, 3):
                return _resp(op, 1, _AIN_BAD_METHOD)
            if set(held) != {0, 1}:
                return _resp(op, 1, "commit needs both points sampled (A and B)")
            problem = _ain_pair_problem(held[0], held[1], method)
            if problem:
                return _resp(op, 1, problem)
            when = int.from_bytes(args[:4], "little") if args else 0
            cal[:] = [method, *held[0], *held[1], cal[5], when]
            held.clear()
        elif action == 4:  # discard the held points
            held.clear()
        elif action == 0xFF:  # erase the stored points; the deadband stays
            cal[:] = [0, 0, 0, 0, 0, cal[5], 0]
            held.clear()
        else:
            return _resp(
                op,
                1,
                "action: 0/1 sample A/B, 2 deadband, 3 commit, 4 discard, 0xFF clear",
            )
        if action != 4:  # saved: in the EEPROM, and on the card if there is one
            self._ain_cal_saved = True
            self._ain_cal_mirror = self.sd_card
        return _resp(op, 0, self._analog_cal_record())

    def _dio_level(self, port: int) -> bool:
        if self._dio_role[port] in (2, 3):
            return self._dio_out[port]
        return self.dio_inputs[port]

    def _set_dout(self, p: bytes) -> _Reply:
        op = Opcode.SET_DIGITAL_OUT
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 AA channel state]")
        channel, state = p
        if channel in (3, 4) and FirmwareFlag.DIO34 in self.firmware_flags:
            refusal = self._dio34_refusal(channel)
            if refusal:
                return _resp(op, 1, refusal)
            # A static level: not watched by the host timeout.
            self._pwm_advance()
            self._pwm_duty[channel - 3] = PWM_DUTY_MAX if state else 0
            self._pwm_watched[channel - 3] = False
            return _resp(op)
        if channel not in (1, 2):
            known = FirmwareFlag.DIO34 in self.firmware_flags
            return _resp(op, 1, f"channel must be 1 {'to 4' if known else 'or 2'}")
        i = channel - 1
        if self._dio_role[i] == 0:
            self._dio_role[i], self._dio_out[i] = 2, False
        if self._dio_role[i] != 2:
            names = ["off", "in_trigger", "out_programmable", "out_debug_framescan"]
            return _resp(
                op,
                1,
                f"Digital IO {channel} role is {names[self._dio_role[i]]} - "
                "SET_DIO_ROLE (0xAC) it to out_programmable first",
            )
        self._dio_out[i] = bool(state)
        return _resp(op)

    def _get_dout(self, p: bytes) -> _Reply:
        return _resp(
            Opcode.GET_DIGITAL_OUT, 0, bytes([self._dio_level(0), self._dio_level(1)])
        )

    # -- Digital IO 3 and 4: one direction for both, PWM as outputs --------

    def _dio34_refusal(self, channel: int) -> str | None:
        if not self.dio34_present:
            return "this board has no Digital IO 3/4"
        if channel not in (3, 4):
            return "channel must be 3 or 4"
        if self._dio34_mode != 1:
            return "Digital IO 3/4 are inputs - SET_DIO34 (0xAE) mode 1 first"
        return None

    def _pwm_running(self) -> bool:
        return self._dio34_mode == 1 and any(
            0 < duty < PWM_DUTY_MAX for duty in self._pwm_duty
        )

    def _pwm_advance(self) -> None:
        """Count the periods up to now (call before a change)."""
        now = time.monotonic()
        if self._pwm_running():
            self._pwm_periods += (now - self._pwm_since) * 1e6 / self._pwm_period_us
        self._pwm_since = now

    def _pwm_off(self) -> None:
        self._pwm_advance()
        self._pwm_duty = [0, 0]
        self._pwm_watched = [False, False]

    def _host_heard_from(self) -> None:
        """Bytes arrived: first drop duties the host timeout has ended.

        The firmware drops them when the timeout passes; here that shows
        when the host next sends something, which is when it can look.
        """
        now = time.monotonic()
        quiet = now - self._host_heard
        self._host_heard = now
        if not self._pwm_timeout_s or quiet <= self._pwm_timeout_s:
            return
        watched = [
            i for i in range(2) if self._pwm_watched[i] and self._pwm_duty[i] > 0
        ]
        if watched:
            self._pwm_advance()
            for i in watched:
                self._pwm_duty[i], self._pwm_watched[i] = 0, False
            self._pwm_timed_out = True
            self._pwm_timeouts = min(self._pwm_timeouts + 1, 255)
            ports = sum(1 << i for i in watched)
            self._record_state(23, ports, self._pwm_timeout_s)  # ST_PWM_TIMEOUT

    def _dio34_level(self, i: int) -> bool:
        if self._dio34_mode == 0:
            return self.dio34_inputs[i]
        duty = self._pwm_duty[i]
        if duty in (0, PWM_DUTY_MAX):
            return duty == PWM_DUTY_MAX
        phase = (time.monotonic() - self._pwm_phase0) * 1e6 % self._pwm_period_us
        return phase < duty * self._pwm_period_us / PWM_DUTY_MAX

    def _set_dio34(self, p: bytes) -> _Reply:
        op = Opcode.SET_DIO34
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 AE mode edges]")
        mode, edges = p
        if not self.dio34_present:
            return _resp(op, 1, "this board has no Digital IO 3/4")
        if mode > 1:
            return _resp(op, 1, "mode must be 0=inputs 1=outputs")
        if edges & 0xF0:
            return _resp(op, 1, "edges bits 7:4 are reserved and must be 0")
        if mode == 1 and edges:
            return _resp(op, 1, "edge logging needs mode 0 (inputs)")
        if mode != self._dio34_mode:
            self._pwm_off()  # as inputs, and as new outputs: both low
            self._pwm_timed_out = False
        self._dio34_mode, self._dio34_edges = mode, edges
        return _resp(op)

    def _get_dio34(self, p: bytes) -> _Reply:
        op = Opcode.GET_DIO34
        if not self.dio34_present:
            return _resp(op, 0, bytes(7))
        flags = 0x01 | (0x02 if self._telemetry_events else 0)
        payload = bytes(
            [
                flags,
                self._dio34_mode,
                self._dio34_edges,
                self._dio34_level(0),
                self._dio34_level(1),
                0,
                0,
            ]
        )
        return _resp(op, 0, payload)

    def _pwm_record(self, op: int) -> _Reply:
        self._pwm_advance()
        flags = (
            (0x01 if self.dio34_present else 0)
            | (0x02 if self._dio34_mode == 1 else 0)
            | (0x04 if self._pwm_running() else 0)
            | (0x08 if self._pwm_timed_out else 0)
        )
        payload = struct.pack(
            "<BBHHIIBB",
            1,
            flags,
            self._pwm_duty[0],
            self._pwm_duty[1],
            self._pwm_period_us,
            int(self._pwm_periods) & 0xFFFFFFFF,
            self._pwm_timeout_s,
            self._pwm_timeouts,
        )
        return _resp(op, 0, payload)

    def _set_pwm(self, p: bytes) -> _Reply:
        op = Opcode.SET_DIO34_PWM
        if len(p) == 1:  # the host timeout, in every mode
            self._pwm_timeout_s = p[0]
            return self._pwm_record(op)
        if len(p) not in (3, 4, 7):
            return _resp(
                op,
                1,
                "Expected [02 92 timeout], [04 92 channel duty16], "
                "[05 92 period32] or [08 92 channel duty16 period32]",
            )
        has_duty, has_period = len(p) != 4, len(p) != 3
        channel = duty = period = 0
        if has_duty:
            channel, duty = struct.unpack_from("<BH", p)
        if has_period:
            period = struct.unpack_from("<I", p, 3 if has_duty else 0)[0]
        # Everything is checked, then applied in one step.
        if not self.dio34_present:
            return _resp(op, 1, "this board has no Digital IO 3/4")
        if has_duty and channel not in (3, 4):
            return _resp(op, 1, "channel must be 3 or 4")
        if has_duty and duty > PWM_DUTY_MAX:
            return _resp(op, 1, "duty must be 0 to 1000")
        if has_period and not PWM_PERIOD_MIN_US <= period <= PWM_PERIOD_MAX_US:
            return _resp(op, 1, "period must be 100 to 1000000 us")
        if self._dio34_mode != 1:
            return _resp(
                op, 1, "Digital IO 3/4 are inputs - SET_DIO34 (0xAE) mode 1 first"
            )
        self._pwm_advance()
        was_running = self._pwm_running()
        if has_duty:
            self._pwm_duty[channel - 3] = duty
            self._pwm_watched[channel - 3] = duty > 0
            self._pwm_timed_out = False
        if has_period:
            self._pwm_period_us = period
        if has_period or not was_running:
            self._pwm_phase0 = self._pwm_since  # a period starts now
        return self._pwm_record(op)

    def _get_pwm(self, p: bytes) -> _Reply:
        return self._pwm_record(Opcode.GET_DIO34_PWM)

    def _i2c_transfer(self, p: bytes) -> _Reply:
        op = Opcode.I2C_TRANSFER
        if Feature.QWIIC not in self.features:
            return _resp(op, 1, "No Qwiic jack on this hardware variant")
        if len(p) < 3:
            return _resp(op, 1, "Expected [len B1 addr wlen w... rlen]")
        address, wlen = p[0], p[1]
        if len(p) != 3 + wlen:
            return _resp(op, 1, "wlen does not match frame length")
        written, rlen = p[2 : 2 + wlen], p[2 + wlen]
        if address > 0x7F:
            return _resp(op, 1, "addr must be a 7-bit address")
        if rlen > I2C_READ_MAX:
            return _resp(op, 1, "rlen exceeds 64")
        if self.i2c_busy:
            return _resp(op, 4, "I2C bus busy")
        if self.i2c_fault:
            return _resp(op, 4, "I2C bus error/timeout")
        if address not in self.i2c_devices:
            return _resp(op, 2, "I2C NACK")
        memory = self.i2c_memory.setdefault(address, bytearray(256))
        if written:
            # The first byte is the register number; the rest goes into the
            # registers from there (the number wraps at 256).
            pointer = written[0]
            for value in written[1:]:
                memory[pointer] = value
                pointer = (pointer + 1) & 0xFF
            self._i2c_pointer[address] = pointer
        pointer = self._i2c_pointer.get(address, 0)
        read = bytes(memory[(pointer + i) & 0xFF] for i in range(rlen))
        self._i2c_pointer[address] = (pointer + rlen) & 0xFF
        return _resp(op, 0, read)

    def _i2c_scan(self, p: bytes) -> _Reply:
        op = Opcode.GET_I2C_SCAN
        if Feature.QWIIC not in self.features:
            return _resp(op, 1, "No Qwiic jack on this hardware variant")
        if self.i2c_busy:
            return _resp(op, 4, "I2C bus busy")
        if self.i2c_fault:
            return _resp(op, 4, "I2C bus error/timeout during scan")
        found = sorted({a for a in self.i2c_devices if 0x08 <= a <= 0x77})
        return _resp(op, 0, bytes([len(found), *found]))

    def _set_dio_role(self, p: bytes) -> _Reply:
        op = Opcode.SET_DIO_ROLE
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 AC port role]")
        port, role = p
        if port not in (1, 2):
            return _resp(op, 1, "port must be 1 or 2")
        if role > 3:
            return _resp(
                op,
                1,
                "role must be 0=off 1=in_trigger 2=out_programmable "
                "3=out_debug_framescan",
            )
        self._dio_role[port - 1] = role
        self._dio_out[port - 1] = False
        return _resp(op)

    def _get_dio_role(self, p: bytes) -> _Reply:
        payload = bytes(
            [
                self._dio_role[0],
                self._dio_level(0),
                self._dio_role[1],
                self._dio_level(1),
            ]
        )
        return _resp(Opcode.GET_DIO_ROLE, 0, payload)

    # Identity, health, diagnostics

    def _controller_info(self, p: bytes) -> _Reply:
        payload = bytes([1, self.capabilities]) + self.mac
        if self.mac and self._feature_list:
            # The list follows the MAC address, so firmware without one has none.
            size = max(_FEATURE_BYTES, (int(self.features).bit_length() + 7) // 8)
            payload += bytes([size]) + int(self.features).to_bytes(size, "little")
        return _resp(Opcode.GET_CONTROLLER_INFO, 0, payload)

    def _firmware_version(self, p: bytes) -> _Reply:
        payload = (
            bytes([self.firmware_record, self.rows, self.cols, self.firmware_flags])
            + self.git_sha.encode()[:8].ljust(8)
            + self.build_date.encode()[:10].ljust(10)
            + self.branch.encode()[:24].ljust(24)
        )
        return _resp(Opcode.GET_FIRMWARE_VERSION, 0, payload)

    def _health(self, p: bytes) -> _Reply:
        uptime_ms = int((time.monotonic() - self._boot_time) * 1000)
        flags = (
            (0x01 if self.sd_card else 0)
            | (0x02 if self._open else 0)
            | (0x04 if self._display_running() else 0)
            | (0x08 if self._boot_count else 0)
        )
        payload = bytearray(140)
        struct.pack_into(
            "<BBIIIIIIBIIIIBHIBI",
            payload,
            0,
            6,
            flags,
            uptime_ms & 0xFFFFFFFF,
            uptime_ms * 50 & 0xFFFFFFFF,  # loop count
            850,  # loop max µs
            600,  # loop max in last second
            self._sd_reads,
            1800,  # SD read max µs
            0,
            0,
            int(self._frames_sent) & 0xFFFFFFFF,
            int(self._frames_sent) & 0xFFFFFFFF,
            self._cmd70,
            int(self._state),
            self._cur_frame,
            0,
            4 if self._boot_count else 0,
            0,
        )
        # The watchdog: compiled in and armed, refreshed in every loop. Then
        # its timer (versions 3 to 5) as a controller reports it: control
        # register at the start and now, 127 ticks a second, a timeout of
        # 444 ticks, settings taken slowly (bit 0, no fault), and the counter
        # before a refresh (largest), after one (smallest, largest) and now.
        loops = uptime_ms * 50 & 0xFFFFFFFF
        struct.pack_into("<BIIIBBII", payload, 66, 0, 0, 0, 0, 0x09, 0, loops, loops)
        struct.pack_into(
            "<IIIIB4H", payload, 89, 0x2520, 0x35E0, 127, 444, 0x01, 190, 0, 0, 0
        )
        # Version 6: the load estimate, at a fixed place. Shares in permille:
        # busy, its maximum, interrupts, then input, commands, display,
        # background and output; loops a second; window; windows; dropped.
        # The firmware publishes one estimate for each completed window of
        # about 1 s, so there is none (all zero) in the first second. The
        # simulation does not model load: the values are fixed.
        windows = min(uptime_ms // 1000, 0xFFFF)
        if windows:
            struct.pack_into(
                "<8HI3H",
                payload,
                114,
                *(65, 520, 30),
                *(10, 20, 0, 20, 15),
                52000,
                *(1000, windows, 0),
            )
        return _resp(Opcode.GET_HEALTH, 0, bytes(payload))

    def _active_rows(self, p: bytes) -> _Reply:
        return _resp(
            Opcode.GET_ACTIVE_ROWS,
            0,
            bytes([self.rows, self.build_rows, self.cols, self.rows_source]),
        )

    def _set_active_rows(self, p: bytes) -> _Reply:
        op = Opcode.SET_ACTIVE_ROWS
        if len(p) != 1:
            return _resp(op, 1, "Expected [02 D3 rows]")
        if self._display_running():
            return _resp(
                op,
                ErrorCode.DISPLAY_ACTIVE,
                "Stop display before changing the active rows",
            )
        if p[0] > self.build_rows:
            return _resp(op, 1, "rows out of range for this build")
        panels_before = self.panel_count
        if p[0] == 0:  # erase the stored setting: every row of the build
            self.rows, self.rows_source = self.build_rows, RowsSource.DEFAULT
        else:
            self.rows, self.rows_source = p[0], RowsSource.STORED
        # Nothing checked against the old rows is used again: the open
        # pattern, a refresh rate the new number of panels cannot send, and
        # what the panels received last.
        self._open = None
        if (
            self._metronome_rules
            and self._refresh_explicit
            and not self._rate_valid(self._refresh_hz)
        ):
            self._refresh_explicit = False
            self._refresh_hz = _MODE_TABLE[self._op_mode][1]
        self._reply_known = False
        if self.panel_count != panels_before:
            # Other panels: the inventory and the identity records are void
            # until a host scans again.
            self._panel_status = {
                number: PanelStatus.UNKNOWN for number in range(1, self.panel_count + 1)
            }
            self._panel_fp = {}
            self._inventory_flags = PanelInventoryFlag(0)
            self._fingerprint_ref = self._fingerprint_len = 0
            self._fp_reads_left = None
            self._scan_id = (self._scan_id + 1) & 0xFF
            self._identity = {}
            self._identity_done = False
            self._identity_reads_left = None
        return _resp(
            op, 0, bytes([self.rows, self.build_rows, self.cols, self.rows_source])
        )

    def _set_metronome(self, p: bytes) -> _Reply:
        op = Opcode.SET_METRONOME
        if len(p) != 1 or p[0] & ~0x01:
            return _resp(
                op, 1, "Expected [02 94 flags], flags bit0 = clear the counters"
            )
        if p[0] & 0x01:
            # The counters; the tick count and the sample count go on.
            self._tick()
            ticks = int((time.monotonic() - self._boot_time) * _METRONOME_HZ)
            self._met_zero = (ticks, self._metronome_frames)
        return self._metronome_record(op)

    def _metronome(self, p: bytes) -> _Reply:
        return self._metronome_record(Opcode.GET_METRONOME)

    def _metronome_record(self, op: int) -> _Reply:
        self._tick()
        ticks = int((time.monotonic() - self._boot_time) * _METRONOME_HZ)
        counted = ticks - self._met_zero[0]  # since the counters were cleared
        flags = (0x01 if self._display_running() else 0) | (
            0x02 if Feature.POWER_INPUT in self.features else 0
        )
        payload = struct.pack(
            "<BBHHBB10IHH",
            1,
            flags,
            _METRONOME_HZ,
            _METRONOME_HZ // self._refresh_hz,
            self._pairs(),
            0,  # lost ticks
            ticks & 0xFFFFFFFF,
            int(self._metronome_frames - self._met_zero[1]) & 0xFFFFFFFF,
            0,  # late slots
            0,  # skipped slots
            0,  # skipped frames
            counted * 3 // 4 & 0xFFFFFFFF,  # conversions taken
            counted // 8 & 0xFFFFFFFF,  # conversions skipped
            0,  # conversions missed
            ticks // 8 & 0xFFFFFFFF,  # 1 ms samples
            0,  # samples held
            38,  # longest tick interrupt, µs
            1100 if self._display_running() else 0,  # last frame, µs
        )
        return _resp(op, 0, payload)

    def _power_input(self, p: bytes) -> _Reply:
        op = Opcode.GET_POWER_INPUT
        if Feature.POWER_INPUT not in self.features:
            # The build has the command, the board has no USB-C power input.
            return _resp(op, 1, "No power-input hardware on this variant")
        if p:
            # [02 9B 01..03] are bench queries the simulation does not have.
            return _resp(
                op, 1, "Expected [01 9B], [02 9B 01], [02 9B 02] or [02 9B 03]"
            )
        self._pd_advance()
        return _resp(op, 0, self._power_status())

    def _power_status(self) -> bytes:
        # A source that offers 5, 9, 15 and 20 V at up to 3 A. The firmware
        # asks only for a fixed supply of about 5 V.
        offers = _PD_OFFERS if self._pd_offers_seen else []
        contract = self._pd_state == 4
        flags = (
            0x0F  # chip, power good, current fresh, VBUS
            | (0x10 if contract else 0)
            | (0x20 if self._pd_state != 0 else 0)  # PD on
            | (0x40 if self._pd_offers_seen else 0)
        )
        payload = struct.pack(
            "<6B4H2BH2BH2B",
            1,
            flags,
            self._pd_state,
            1,  # CC line
            3,  # 3 A advertised
            0x91,  # chip id
            1500 * 16,  # filtered current reading
            1500,  # supply mA
            # The contract made last: it stays while another offer is asked
            # for, and after a refusal.
            self._pd_mv,
            self._pd_ma,
            self._pd_position,  # offer asked for
            len(offers),
            12,  # messages received
            0,
            0,
            0,
            0,
            0,
        )
        return payload + struct.pack(f"<{len(offers)}I", *offers)

    def _pd_request(self, position: int, ma: int) -> str | None:
        """Ask the source for an offer; the refusal text, or None if sent."""
        if not 1 <= position <= len(_PD_OFFERS):
            return "no such source object"
        if position != 1:
            return "object is not a fixed supply of 4.75 to 5.25 V"
        offered = (_PD_OFFERS[position - 1] & 0x3FF) * 10
        self._pd_position = position
        self._pd_asked_ma = min(ma, offered) // 10 * 10
        self._pd_state = 2  # PdState.REQUESTED
        return None

    def _pd_advance(self) -> None:
        """What the source has done since the last command (see ``pd_source``)."""
        if self._pd_reset_sent:
            # The hard reset went out: the source starts over. (The arena is
            # taken to run on another supply, so it does not restart.)
            self._pd_reset_sent = False
            self._pd_mv = self._pd_ma = 0
            self._pd_offers_seen = False
            self._pd_state = 1  # PdState.WAITING_FOR_SOURCE
        if self._pd_state == 1:
            if self.pd_source == "silent":
                self._pd_state = 5  # PdState.NO_ANSWER
                return
            # Its offers came, and the controller asked for the 5 V one.
            self._pd_offers_seen = True
            self._pd_request(1, self._pd_want_ma)
        if self._pd_state == 2:
            if self.pd_source == "rejects":
                self._pd_state = 6  # PdState.REJECTED
            elif self.pd_source == "silent":
                self._pd_state = 5
            else:
                self._pd_state = 4  # PdState.CONTRACT
                self._pd_mv, self._pd_ma = 5000, self._pd_asked_ma

    def _set_power_input(self, p: bytes) -> _Reply:
        op = Opcode.SET_POWER_INPUT
        if Feature.POWER_INPUT not in self.features:
            return _resp(op, 1, "No power-input hardware on this variant")
        action = p[0] if p else 0xFF
        off = self._pd_state in (0, 7)  # off, or the chip is not reached
        session = self._pd_offers_seen and not off
        refusal: str | None = (
            "Expected [02 9A 00] | [03 9A 00 A5] | [02 9A 01] | [04 9A 01 ma] | "
            "[05 9A 02 pos ma] | [03 9A 03 A5]"
        )
        if action == 0 and (len(p) == 1 or (len(p) == 2 and p[1] == 0xA5)):
            if session and len(p) == 1:
                refusal = (
                    "the source is in a PD session: stopping can make it cut "
                    "power; add A5 to force"
                )
            else:
                refusal, self._pd_state = None, 0
                self._pd_mv = self._pd_ma = 0
                self._pd_reset_sent = False
        elif action == 1 and len(p) in (1, 3):
            ma = struct.unpack_from("<H", p, 1)[0] if len(p) == 3 else 5000
            if not 100 <= ma <= 5000:
                refusal = "current must be 100 to 5000 mA"
            elif session:
                refusal = (
                    "the source is in a PD session: request an object (action "
                    "2), or stop PD first (action 0 with A5)"
                )
            else:
                # Starts over and waits for the source's offers.
                refusal = None
                self._pd_want_ma = ma
                self._pd_offers_seen = False
                self._pd_position = 0
                self._pd_mv = self._pd_ma = 0
                self._pd_reset_sent = False
                self._pd_state = 1  # PdState.WAITING_FOR_SOURCE
        elif action == 2 and len(p) == 4:
            position, ma = struct.unpack_from("<BH", p, 1)
            if self._pd_state not in (4, 5, 6):  # contract, no answer, rejected
                refusal = "PD is off" if off else "negotiation in progress"
            elif not self._pd_offers_seen:
                refusal = "no Source_Capabilities received yet"
            elif not 100 <= ma <= 5000:
                refusal = "current must be 100 to 5000 mA"
            else:
                refusal = self._pd_request(position, ma)
        elif action == 3 and len(p) == 2 and p[1] == 0xA5:
            # The reset goes out after the reply; the status in the reply is
            # the one before it.
            refusal = "PD is off" if off else None
            self._pd_reset_sent = refusal is None
        if refusal is not None:
            return _resp(op, 1, refusal)
        return _resp(op, 0, self._power_status())

    def _crash_report(self, p: bytes) -> _Reply:
        return _resp(Opcode.GET_CRASHREPORT, 0, bytes(128))

    def _set_telemetry(self, p: bytes) -> _Reply:
        op = Opcode.SET_TELEMETRY
        if len(p) not in (1, 3):
            return _resp(
                op, 1, "Expected [04 A8 flags rate_lo rate_hi] or [02 A8 flags]"
            )
        flags = p[0]
        if len(p) == 3:
            self._synthetic_rate = struct.unpack_from("<H", p, 1)[0]
        self._telemetry_events = bool(flags & 0x01)
        self._synthetic = bool(flags & 0x80)
        self._synthetic_clock = time.monotonic()
        self._record_state(6, flags, self._synthetic_rate)
        return _resp(op)

    def _telemetry_block(self, p: bytes) -> _Reply:
        op = Opcode.GET_TELEMETRY_BLOCK
        if len(p) < 6:
            return _resp(op, 1, "Expected [08 A9 ack_seq(4) max_bytes(2) flags]")
        ack, max_bytes = struct.unpack_from("<IH", p)
        if ack != 0xFFFFFFFF:
            self._telemetry = [
                r for r in self._telemetry if struct.unpack_from("<I", r, 2)[0] > ack
            ]
        budget = min(max_bytes, _TELEMETRY_RECORD_BUDGET)
        chosen: list[bytes] = []
        used = 0
        for rec in self._telemetry:
            if used + len(rec) > budget:
                break
            chosen.append(rec)
            used += len(rec)
        first = struct.unpack_from("<I", chosen[0], 2)[0] if chosen else 0
        flags = (0x01 if self._telemetry_events else 0) | (
            0x02 if self._boot_count else 0
        )
        flags |= 0x08 if self._synthetic else 0
        header = struct.pack(
            "<IIHIBBH",
            self._micros(),
            first,
            len(chosen),
            self._dropped,
            len(chosen) < len(self._telemetry),
            flags,
            min(self._boot_count, 0xFFFF),
        )
        return _resp(op, 0, header + b"".join(chosen))

    def _sd_info(self, p: bytes) -> _Reply:
        if not self.sd_card:
            return _resp(Opcode.GET_SD_INFO, 1, bytes([1, 0, 0, 0]) + bytes(26))
        cid = (
            bytes([0x03, 0x53, 0x44])
            + b"FAKE0"
            + bytes([0x10, 0, 0, 0, 1, 0x01, 0x9A, 0])
        )
        diag = (0x01 if self._legacy_seek else 0) | (0x02 if self._no_skip else 0)
        payload = (
            bytes([1, 0x07, 3, 32])
            + struct.pack("<II", 62_333_952, 32_768)
            + cid
            + bytes([0xFF, diag])
        )
        return _resp(Opcode.GET_SD_INFO, 0, payload)

    def _set_sd_diag(self, p: bytes) -> _Reply:
        op = Opcode.SET_SD_DIAG
        if len(p) != 1:
            return _resp(op, 1, "Expected [02 CE flags]")
        if p[0] & ~0x03:
            return _resp(op, 1, "SET_SD_DIAG: bits 2-7 reserved")
        self._legacy_seek, self._no_skip = bool(p[0] & 1), bool(p[0] & 2)
        return _resp(op, 0, p)

    def _set_diag(self, p: bytes) -> _Reply:
        self._diag_on = p[0] != 0 if p else True
        return _resp(
            Opcode.SET_DIAG_OUTPUT, 0, "diag on" if self._diag_on else "diag off"
        )

    def _get_diag(self, p: bytes) -> _Reply:
        return _resp(Opcode.GET_DIAG_OUTPUT, 0, bytes([self._diag_on]))

    def _set_spi(self, p: bytes) -> _Reply:
        op = Opcode.SET_SPI_CLOCK
        if len(p) != 2:
            return _resp(op, 1, "Expected [03 C5 mhz_lo mhz_hi]")
        self._spi_mhz = min(30, max(1, struct.unpack("<H", p)[0]))
        return _resp(op, 0, struct.pack("<H", self._spi_mhz))

    def _get_spi(self, p: bytes) -> _Reply:
        return _resp(Opcode.GET_SPI_CLOCK, 0, struct.pack("<H", self._spi_mhz))

    def _get_ip(self, p: bytes) -> _Reply:
        return _resp(Opcode.GET_ETHERNET_IP_ADDRESS, 0, "")

    # Panel firmware

    def _firmware_info(self, p: bytes) -> _Reply:
        op = Opcode.GET_FIRMWARE_INFO
        if self.firmware_image is None or not self.sd_card:
            return _resp(op, 1, "No firmware image present")
        if len(self.firmware_image) < _FOOTER_SIZE:
            return _resp(op, 1, "Firmware image too small")
        return _resp(op, 0, self.firmware_image[-_FOOTER_SIZE:])

    def _panel_isp(self, op: int, p: bytes, verb: str) -> _Reply | None:
        """What programming and verifying a panel check first, as the firmware.

        Returns the refusal, or None when the outputs are off and the command
        goes on to the image and the panel.
        """
        if self._display_running():
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, f"Stop display before {verb} a panel"
            )
        if op == Opcode.PROGRAM_PANEL and self._identity_reads_left is not None:
            # A new image between two pages would mix two firmwares in a record.
            return _resp(op, 1, "Panel identity sweep in progress")
        if len(p) != 1:
            return _resp(op, 1, f"Expected [02 {op:02X} panel_number]")
        if not 1 <= p[0] <= self.panel_count:
            return _resp(op, 1, "panel numbers are 1-based (1..N)")
        return self._outputs_off_before(op)

    def _image_footer(self) -> tuple[int, int] | str:
        """CRC and size of the stored panel image, from its 32-byte footer.

        Or the firmware's text for a file that is not an image. The bytes of
        the image are not looked at here.
        """
        image = self.firmware_image
        if image is None or not self.sd_card:
            return "no firmware on SD"
        if len(image) <= _FOOTER_SIZE:
            return "firmware too small"
        footer = image[-_FOOTER_SIZE:]
        if footer[:7] != b"G6PANFW":
            return "bad footer magic"
        image_crc, size = struct.unpack_from("<II", footer, 24)
        if size != len(image) - _FOOTER_SIZE:
            return "footer size mismatch"
        return image_crc, size

    def _running_crc(self, number: int, length: int) -> int:
        """CRC-32 the panel computes over the first ``length`` bytes of its flash.

        A panel that was programmed here holds what ``_flash_after`` left.
        Flash nothing was written to reads 0xFF: what a panel held before the
        simulation programmed it is not modeled. The firmware of a panel that
        was never programmed here is not known at all: it gives one fixed
        value for every length.
        """
        flash = self._panel_flash.get(number)
        if flash is None:
            return _PANEL_FIRMWARE_CRC
        return crc32(flash[:length].ljust(length, b"\xff"))

    @staticmethod
    def _flash_after(flash: bytes, app: bytes) -> bytes:
        """A panel's flash after an update with ``app``.

        The panel's updater writes the sectors of 4096 bytes the image
        covers and leaves the flash after them as it was, so a shorter image
        keeps the end of a longer one behind it. The rest of the last sector
        reads 0xFF here (on a panel it holds what the updater's buffer held).
        """
        covered = -(-len(app) // _FLASH_SECTOR) * _FLASH_SECTOR
        return app.ljust(covered, b"\xff") + flash[covered:]

    def _program(self, p: bytes) -> _Reply:
        op = Opcode.PROGRAM_PANEL
        if (refused := self._panel_isp(op, p, "flashing")) is not None:
            return refused
        number = p[0]
        # As the firmware: the panel's identity record is void from here on,
        # also when the flash does not happen.
        self._void_identity(number, number)
        footer = self._image_footer()
        if isinstance(footer, str):
            return _resp(op, 1, footer)
        if number in self.absent_panels:
            # The firmware's text holds a dash that is not ASCII.
            return _resp(
                op,
                1,
                "ISP_ENTER: no valid reply \u2014 is the panel at this index running "
                "this ISP firmware? (also check wiring/CIPO)",
            )
        # The panel checks the bytes it was sent against the footer's CRC
        # before it takes them.
        assert self.firmware_image is not None
        app = self.firmware_image[:-_FOOTER_SIZE]
        staged = crc32(app)
        if staged != footer[0]:
            return _resp(
                op,
                1,
                f"staged CRC mismatch: panel=0x{staged:08X} "
                f"expected=0x{footer[0]:08X} (len={footer[1]})",
            )
        # The panel runs the image now. The inventory keeps what its last
        # sweep found.
        self._panel_flash[number] = self._flash_after(
            self._panel_flash.get(number, b""), app
        )
        self._restart_panel(number)  # the panel starts the new image
        pages = -(-len(app) // 256)
        return _resp(
            op,
            0,
            f"panel {number} flashed via OTA ({len(app)} bytes) in 0.0 s "
            f"(stream 0 + verify 0 + commit 0 + boot 0 ms, {pages} pages)",
        )

    # The panels as a fleet

    @property
    def _build_panels(self) -> int:
        return self.build_rows * self.cols

    def _reference(self) -> tuple[int, int] | None:
        """CRC and size of the stored panel image, from its 32-byte footer.

        None without an image, or with one whose footer is not valid: then a
        fingerprint covers a fixed number of bytes and compares with nothing.
        """
        footer = self._image_footer()
        return None if isinstance(footer, str) else footer

    def _scan_presence(self) -> None:
        """Look for every panel; those still there keep their fingerprint."""
        old = self._panel_status
        self._panel_status = {}
        for number in range(1, self.panel_count + 1):
            if number in self.absent_panels:
                self._panel_status[number] = PanelStatus.ABSENT
                self._panel_fp.pop(number, None)
            elif old.get(number, PanelStatus.ABSENT) >= PanelStatus.PRESENT:
                self._panel_status[number] = old[number]
            else:
                self._panel_status[number] = PanelStatus.PRESENT
        self._scan_id = (self._scan_id + 1) & 0xFF
        self._scan_time = time.monotonic()
        self._inventory_flags |= PanelInventoryFlag.PRESENCE_VALID

    def _start_fingerprints(self) -> None:
        """Start a fingerprint sweep over the panels that answer."""
        self._inventory_flags &= ~(
            PanelInventoryFlag.FP_VALID
            | PanelInventoryFlag.REF_PRESENT
            | PanelInventoryFlag.FP_PREFIX
        )
        self._inventory_flags |= PanelInventoryFlag.FP_IN_PROGRESS
        self._panel_fp = {}
        for number, status in self._panel_status.items():
            if status != PanelStatus.ABSENT:
                self._panel_status[number] = PanelStatus.PRESENT
        self._fp_reads_left = self.sweep_reads
        if not self._fp_reads_left:
            self._finish_fingerprints()

    def _finish_fingerprints(self) -> None:
        """Fingerprint every panel that answers, and compare with the image."""
        reference = self._reference()
        for number, status in self._panel_status.items():
            if status == PanelStatus.ABSENT:
                continue
            running = self._running_crc(
                number, reference[1] if reference else _FINGERPRINT_PREFIX_BYTES
            )
            self._panel_fp[number] = running
            if reference is None:
                self._panel_status[number] = PanelStatus.FW_NO_REFERENCE
            elif running == reference[0]:
                self._panel_status[number] = PanelStatus.FW_MATCH
            else:
                self._panel_status[number] = PanelStatus.FW_DIFFERS
        flags = PanelInventoryFlag.PRESENCE_VALID | PanelInventoryFlag.FP_VALID
        flags |= (
            PanelInventoryFlag.FP_PREFIX
            if reference is None
            else PanelInventoryFlag.REF_PRESENT
        )
        self._inventory_flags = flags
        self._fingerprint_ref = reference[0] if reference else 0
        self._fingerprint_len = reference[1] if reference else _FINGERPRINT_PREFIX_BYTES
        self._fp_reads_left = None

    def _sweep_step(self, left: int | None) -> int | None:
        """One read of a host while a sweep runs; a display holds the sweep."""
        if left is None or self._display_running():
            return left
        return left - 1

    def _inventory_page(self, op: int, first: int) -> _Reply:
        numbers = range(
            first + 1, min(first + INVENTORY_PAGE_PANELS, self.panel_count) + 1
        )
        payload = struct.pack(
            "<5BIIIB",
            1,
            self.panel_count,
            self._inventory_flags,
            first,
            len(numbers),
            self._fingerprint_ref,
            self._fingerprint_len,
            int((time.monotonic() - self._scan_time) * 1000) & 0xFFFFFFFF,
            self._scan_id,
        )
        for number in numbers:
            payload += struct.pack(
                "<BI", self._panel_status[number], self._panel_fp.get(number, 0)
            )
        return _resp(op, 0, payload)

    def _inventory_scan(self, p: bytes) -> _Reply:
        op = Opcode.PANEL_INVENTORY_SCAN
        if len(p) != 1:
            return _resp(op, 1, "Expected [02 D0 action]")
        identity = Feature.PANEL_IDENTITY in self.features
        if p[0] > (PanelScan.IDENTITY if identity else PanelScan.FINGERPRINT):
            return _resp(
                op,
                1,
                "action must be 0 presence, 1 presence+fingerprint, "
                "2 presence+identity",
            )
        if self._display_running():
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, "Stop display before rescanning panels"
            )
        if (refused := self._outputs_off_before(op)) is not None:
            return refused
        self._scan_presence()
        if p[0] == PanelScan.FINGERPRINT:
            self._start_fingerprints()
        if p[0] == PanelScan.IDENTITY:
            self._start_identity()
        return self._inventory_page(op, 0)

    def _get_inventory(self, p: bytes) -> _Reply:
        if len(p) > 1:
            return _resp(
                Opcode.GET_PANEL_INVENTORY, 1, "Expected [01 D1] or [02 D1 first]"
            )
        self._fp_reads_left = self._sweep_step(self._fp_reads_left)
        if self._fp_reads_left is not None and self._fp_reads_left <= 0:
            self._finish_fingerprints()
        return self._inventory_page(Opcode.GET_PANEL_INVENTORY, p[0] if p else 0)

    def _start_identity(self) -> None:
        """Start an identity sweep: the old records are dropped."""
        self._sweep_id = (self._sweep_id + 1) & 0xFF
        self._identity = {}
        self._identity_done = False
        self._identity_reads_left = self.sweep_reads
        if not self._identity_reads_left:
            self._finish_identity()

    def _finish_identity(self) -> None:
        """Read the three pages of every panel that answers."""
        self._identity_done = True
        self._identity_reads_left = None
        self._identity_time = time.monotonic()
        for number, status in self._panel_status.items():
            if status == PanelStatus.ABSENT:
                continue  # not asked
            if number in self.absent_panels | self.panels_without_settings:
                # Asked, and no page read.
                self._identity[number] = bytes([0x08, self._sweep_id]) + bytes(60)
                continue
            pages = [self._panel_page(number, page) for page in range(3)]
            state = 0x0F
            if number in self.panels_without_pages:
                # Page 0 came back three times: one page read, wrong format.
                state = 0x19
                pages[1:] = [bytes(20), bytes(20)]
            self._identity[number] = bytes([state, self._sweep_id]) + b"".join(pages)

    def _panel_identity(self, p: bytes) -> _Reply:
        op = Opcode.GET_PANEL_IDENTITY
        if not p:
            self._identity_reads_left = self._sweep_step(self._identity_reads_left)
            if self._identity_reads_left is not None and self._identity_reads_left <= 0:
                self._finish_identity()
            running = self._identity_reads_left is not None
            known = self._identity_done or running
            age = (
                int((time.monotonic() - self._identity_time) * 1000)
                if self._identity_done
                else 0
            )
            summary = struct.pack(
                "<6BI",
                1,
                (0x01 if self._identity_done else 0) | (0x02 if running else 0),
                self.panel_count if known else 0,
                # The panels all three pages of which were read.
                sum(1 for record in self._identity.values() if record[0] & 7 == 7),
                self._sweep_id,
                1 if running else 0,
                age & 0xFFFFFFFF,
            )
            return _resp(op, 0, summary)
        if len(p) != 1 or not 1 <= p[0] <= self.panel_count:
            return _resp(op, 1, "Expected [01 DE] or [02 DE panel]")
        record = self._identity.get(p[0], bytes([0, self._sweep_id]) + bytes(60))
        return _resp(op, 0, record)

    def _reply_stats_reply(self, op: int) -> _Reply:
        self._tick()
        match, absent = (c & 0xFFFFFFFF for c in self._reply_counts)
        counts = [(match + absent) & 0xFFFFFFFF, match, 0, 0, 0, 0, 0, 0, absent, 0]
        payload = struct.pack(
            "<4B13I2B4s3sI",
            1,
            1 if self._reply_check else 0,
            self.panel_count,
            self._build_panels,
            *counts,
            *(match, 0, 0),  # matches with the reply shifted by 0, 1, 2 bits
            0xFF,  # no bad reply
            0xFF,
            bytes(4),
            bytes(3),
            0,
        )
        return _resp(op, 0, payload + bytes(2 * self._build_panels))

    def _reply_stats(self, p: bytes) -> _Reply:
        op = Opcode.GET_PANEL_REPLY_STATS
        if len(p) > 1:
            return _resp(op, 1, "Expected [01 D4] or [02 D4 panel]")
        if not p:
            return self._reply_stats_reply(op)
        number = p[0]
        if not 1 <= number <= self._build_panels:
            return _resp(op, 1, "Panel number out of range")
        self._tick()
        match, absent = (c & 0xFFFFFFFF for c in self._reply_panel.get(number, (0, 0)))
        flags = (
            (0x01 if number <= self.panel_count else 0)
            | (0x02 if self._reply_known and number <= self.panel_count else 0)
            | (0x04 if self._panel_status.get(number) == PanelStatus.ABSENT else 0)
        )
        # No bad reply: class 0xFF, and no bytes received or expected.
        counts = (match, 0, 0, 0, 0, 0, 0, absent)
        return _resp(op, 0, struct.pack("<4B8I7x", 1, number, flags, 0xFF, *counts))

    def _set_reply_check(self, p: bytes) -> _Reply:
        op = Opcode.SET_PANEL_REPLY_CHECK
        tail = Feature.PANEL_TAIL in self.features
        if len(p) not in ((1, 2) if tail else (1,)) or p[0] & ~0x03:
            return _resp(
                op,
                1,
                "Expected [02 D5 flags] or [03 D5 flags period], flags bit0 "
                "check, bit1 clear",
            )
        self._tick()
        if len(p) == 2:
            self._tail_period = p[1]
        if self._reply_check != bool(p[0] & 0x01):
            # Switching the check forgets what the panels received last.
            self._reply_check = bool(p[0] & 0x01)
            self._reply_known = False
        if p[0] & 0x02:
            # The counts go, the tail's message counts with them; the latest
            # temperature and status of each panel stay.
            self._reply_counts = [0, 0]
            self._reply_panel = {}
            self._tail_accepted = 0
        return self._reply_stats_reply(op)

    def _panel_tail(self, p: bytes) -> _Reply:
        op = Opcode.GET_PANEL_TAIL
        if len(p) > 1:
            return _resp(op, 1, "Expected [01 D8] or [02 D8 panel]")
        if p:
            return self._panel_tail_record(p[0])
        flags = (0x01 if self._reply_check else 0) | (
            0x02 if self._telemetry_events else 0
        )
        payload = bytes([1, flags, self._tail_period, self.panel_count])
        for number in range(1, self._build_panels + 1):
            if self._panel_status.get(number, PanelStatus.ABSENT) == PanelStatus.ABSENT:
                payload += b"\xff\xff\xff\xff"  # no value yet
            else:
                # 30.0 to 33.0 degrees, half a second old, no status flag.
                payload += struct.pack("<HBB", 300 + 6 * ((number - 1) % 6), 0, 5)
        return _resp(op, 0, payload)

    def _panel_tail_record(self, number: int) -> _Reply:
        op = Opcode.GET_PANEL_TAIL
        if not 1 <= number <= self._build_panels:
            return _resp(op, 1, "Panel number out of range")
        self._tick()
        status = self._panel_status.get(number, PanelStatus.ABSENT)
        flags = (0x01 if number <= self.panel_count else 0) | (
            0x02 if number in self._panel_status and status == PanelStatus.ABSENT else 0
        )
        matched = self._reply_panel.get(number, (0, 0))[0] & 0xFFFFFFFF
        if status == PanelStatus.ABSENT:
            # Nothing received: no temperature, status or error, no ages.
            values = (0xFFFF, 0xFF, 0xFF, *(0xFFFFFFFF,) * 3, 0)
        else:
            # As the table: 30.0 to 33.0 degrees and no status flag, half a
            # second old; never an error event; two messages taken (none
            # since the counters were cleared).
            temp = 300 + 6 * ((number - 1) % 6)
            values = (temp, 0, 0xFF, 500, 500, 0xFFFFFFFF, self._tail_accepted)
        record = struct.pack(
            "<3BH2B7IHI", 1, number, flags, *values, 0, 0, 0, 0, matched
        )
        return _resp(op, 0, record)

    # What one panel holds: the scan table, the Triggered table, the label

    def _config(self, number: int) -> _PanelConfig:
        """The settings of a panel, as its firmware starts with them."""
        config = self._panel_config.get(number)
        if config is None:
            # A label: type 5, a serial number, 2026-12-19.
            config = _PanelConfig(label=(5, 1000 + number, 9849))
            self._panel_config[number] = config
        return config

    def restart_panels(self) -> None:
        """Switch the panels off and on: what was not stored is lost."""
        with self.lock:
            for number in list(self._panel_config):
                self._restart_panel(number)
            self._void_identity(1, self._build_panels)

    def _restart_panel(self, number: int) -> None:
        """One panel starts anew: it has what its flash holds, and no flags."""
        config = self._panel_config.get(number)
        if config is not None:
            config.scan = config.scan_stored or _SCAN_DEFAULT
            config.trig = config.trig_stored
            config.store_failed.clear()

    def _panel_page(self, number: int, page: int) -> bytes:
        """A page of a panel's settings (20 bytes, the format byte first)."""
        config = self._config(number)
        if number in self.panels_without_pages:
            page = 0
        failed = 0x10 if page in config.store_failed else 0
        applied = 0 if number in self.panels_not_applying else 0x01
        if page == 0:
            mode, windows = config.scan
            stored = config.scan_stored
            flags = (
                applied  # the scan runs the table
                | (0x02 if stored else 0)
                | (0x04 if stored == config.scan else 0)
                | (0x08 if config.scan == _SCAN_DEFAULT else 0)
                | failed
            )
            return struct.pack(
                "<3B4HB4H",
                1,
                flags,
                mode,
                *windows,
                *((stored[0], *stored[1]) if stored else (0xFF, 0, 0, 0, 0)),
            )
        if page == 1:
            # Without a table of its own: a third of the standard table, and
            # the falling edge.
            edge, windows = config.trig or (0, _derived_trig(config.scan[1]))
            stored = config.trig_stored
            flags = (
                applied
                | (0x02 if stored else 0)
                | (0x04 if stored is not None and stored == config.trig else 0)
                | (0x08 if config.trig is None else 0)
                | failed
            )
            return struct.pack(
                "<3B4HB4H",
                2,
                flags,
                edge,
                *windows,
                *((stored[0], *stored[1]) if stored else (0xFF, 0, 0, 0, 0)),
            )
        chip = bytes.fromhex("e661385283") + bytes([0, number, 0x25])
        flags = applied | (0x02 if config.label else 0) | failed
        return struct.pack(
            "<2B8sHIHH", 3, flags, chip, *(config.label or (0, 0, 0)), config.checksum
        )

    def _panel_refusal(self, op: int) -> _Reply | None:
        """Why the controller does not address a panel now, if it does not."""
        if self._display_running():
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, "Stop display before addressing a panel"
            )
        if self._fp_reads_left is not None:
            return _resp(op, 1, "Panel fingerprint sweep in progress")
        if self._identity_reads_left is not None:
            return _resp(op, 1, "Panel identity sweep in progress")
        return None

    def _void_identity(self, first: int, last: int) -> None:
        """A command wrote to these panels: their identity records are void."""
        for number in range(first, last + 1):
            if number in self._identity:
                self._identity[number] = bytes([0x48, self._sweep_id]) + bytes(60)

    def _get_panel_bank_windows(self, p: bytes) -> _Reply:
        op = Opcode.GET_PANEL_BANK_WINDOWS
        pages = Feature.PANEL_IDENTITY in self.features
        if not pages and len(p) != 1:
            return _resp(op, 1, "Expected [02 DC panel]")
        if len(p) not in (1, 2) or (len(p) == 2 and p[1] > 2):
            return _resp(
                op, 1, "Expected [02 DC panel] or [03 DC panel page], page 0..2"
            )
        number = p[0]
        if not 1 <= number <= self.panel_count:  # the active rows only
            return _resp(op, 1, "Panel number out of range")
        refusal = self._panel_refusal(op)
        if refusal is not None:
            return refusal
        self.panel_queries.append(number)
        if number in self.absent_panels | self.panels_without_settings:
            return _resp(op, 1, "no valid reply:" + "00" * 24)
        page = p[1] if len(p) == 2 else 0
        return _resp(op, 0, b"\x00" + self._panel_page(number, page))

    def _write_panels(
        self,
        op: int,
        first: int,
        last: int,
        action: int,
        page: int,
        value: tuple[Any, ...],
        want: bytes,
    ) -> _Reply:
        """Send a setting to a range of panels, then read each of them back.

        ``value`` is the table or the label as ``_PanelConfig`` holds it,
        ``want`` the same as the bytes of the page.
        """
        self._void_identity(first, last)
        deaf = self.absent_panels | self.panels_without_settings
        for number in range(first, last + 1):
            self.panel_queries.append(number)
            if number in deaf | self.panel_writes_lost:
                continue
            if page and number in self.panels_without_pages:
                continue  # firmware with the scan table only
            self._panel_takes(number, action, page, value)
        results = [
            1 if number in deaf else self._read_back(number, action, page, want)
            for number in range(first, last + 1)
        ]
        return _resp(op, 0, bytes([first, last, results.count(0), *results]))

    def _panel_takes(
        self, number: int, action: int, page: int, value: tuple[Any, ...]
    ) -> None:
        """What a panel does with a setting it is sent.

        As the panel firmware: a table is in force at once, and the flash
        comes after it. So a table whose store failed is in force all the
        same, and an erase that failed leaves the stored one, with the
        default in force. A label is only ever stored.
        """
        config = self._config(number)
        new = None if action == 2 else value
        if page == 0:
            config.scan = new or _SCAN_DEFAULT
            stored: tuple[Any, ...] | None = config.scan_stored
        elif page == 1:
            config.trig = new
            stored = config.trig_stored
        else:
            stored = config.label
        if not action:
            return  # in force until a restart; the flag of the last store stays
        if action == 1 and stored == new:
            config.store_failed.discard(page)  # stored already: no flash write
        elif number in self.panel_store_fails:
            config.store_failed.add(page)
        else:
            config.store_failed.discard(page)
            if page == 0:
                config.scan_stored = new
            elif page == 1:
                config.trig_stored = new
            else:
                config.label = new

    def _read_back(self, number: int, action: int, page: int, want: bytes) -> int:
        """The result the controller gives a panel: it reads the page back."""
        reply = self._panel_page(number, page)
        if reply[0] != page + 1:
            return 4  # page 0 where another was asked for
        flags = reply[1]
        # The flag is that of the last store or erase: it does not judge a
        # table that was only set.
        if action and flags & 0x10:
            return 3
        stored = bool(flags & 0x02)
        if page == 2:
            if action == 2:
                return 2 if stored else 0
            return 0 if stored and reply[10:18] == want else 2
        done = 0 if flags & 0x01 else 5  # 5: the scan does not run it yet
        if action == 2:
            # Bit 3: the default of the build (page 0), no table set (page 1).
            erased = not stored and flags & 0x08 and (page == 0 or reply[2] == 0)
            return done if erased else 2
        if (page == 1 and flags & 0x08) or reply[2:11] != want:
            return 2
        if action == 1 and not (stored and reply[11:20] == want):
            return 2
        return done

    def _set_panel_bank_windows(self, p: bytes) -> _Reply:
        op = Opcode.SET_PANEL_BANK_WINDOWS
        if len(p) != 12:
            return _resp(op, 1, "Expected [0D DD first last action mode 4 x u16 ns]")
        first, last, action, mode, *windows = struct.unpack("<4B4H", p)
        if first < 1 or last < first or last > self.panel_count:
            return _resp(op, 1, "Panel range out of range")
        if action > 2:
            return _resp(op, 1, "Action must be 0 (RAM), 1 (store) or 2 (erase)")
        if action != 2:
            if mode > 1:
                return _resp(op, 1, "Mode must be 0 (legacy) or 1 (bank windows)")
            problem = _windows_problem(windows)
            if problem:
                return _resp(op, 1, problem)
        refusal = self._panel_refusal(op)
        if refusal is not None:
            return refusal
        table = (mode, tuple(windows))
        want = struct.pack("<B4H", mode, *windows)
        return self._write_panels(op, first, last, action, 0, table, want)

    def _set_panel_trig_windows(self, p: bytes) -> _Reply:
        op = Opcode.SET_PANEL_TRIG_WINDOWS
        with_flags = len(p) == 12 and Feature.RANGE in self.features
        if len(p) != 11 and not with_flags:
            return _resp(
                op,
                1,
                "Expected [0C DF first last action 4 x u16 ns] or [0D DF ... flags]"
                if Feature.RANGE in self.features
                else "Expected [0C DF first last action 4 x u16 ns]",
            )
        first, last, action, *windows = struct.unpack("<3B4H", p[:11])
        flags = p[11] if with_flags else 0
        if flags & ~0x01:
            return _resp(
                op, 1, "Trigger flags: bit0 = rising edge, every other bit must be 0"
            )
        if first < 1 or last < first or last > self.panel_count:
            return _resp(op, 1, "Panel range out of range")
        if action > 2:
            return _resp(op, 1, "Action must be 0 (session), 1 (store) or 2 (erase)")
        if action != 2:
            problem = _windows_problem(windows)
            if problem:
                return _resp(op, 1, problem)
        refusal = self._panel_refusal(op)
        if refusal is not None:
            return refusal
        table = (flags, tuple(windows))
        want = struct.pack("<B4H", flags, *windows)
        return self._write_panels(op, first, last, action, 1, table, want)

    def _set_panel_info(self, p: bytes) -> _Reply:
        op = Opcode.SET_PANEL_INFO
        if len(p) != 11:
            return _resp(
                op, 1, "Expected [0C D9 first last action type u16 serial u32 date u16]"
            )
        first, last, action, *label = struct.unpack("<3BHIH", p)
        if first < 1 or last < first or last > self.panel_count:
            return _resp(op, 1, "Panel range out of range")
        if action not in (1, 2):
            return _resp(op, 1, "Action must be 1 (store) or 2 (erase)")
        if action == 1 and last != first:
            return _resp(op, 1, "A label is stored on one panel: first must equal last")
        refusal = self._panel_refusal(op)
        if refusal is not None:
            return refusal
        want = struct.pack("<HIH", *label)
        return self._write_panels(op, first, last, action, 2, tuple(label), want)

    def _panel_diag(self, p: bytes) -> _Reply:
        op = Opcode.GET_PANEL_DIAG
        if len(p) != 1:
            return _resp(op, 1, "Expected [02 D6 panel]")
        number = p[0]
        if not 1 <= number <= self.panel_count:  # the active rows only
            return _resp(op, 1, "Panel number out of range")
        if self._display_running():
            return _resp(
                op, ErrorCode.DISPLAY_ACTIVE, "Stop display before querying a panel"
            )
        if self._fp_reads_left is not None or self._identity_reads_left is not None:
            return _resp(op, 1, "Panel fingerprint or identity sweep in progress")
        self.panel_queries.append(number)
        if number in self.absent_panels:
            # The panel as it is now, not as the last scan found it. Nothing
            # drives the return line: 24 bytes of zeros were read.
            return _resp(op, 1, "no valid reply:" + "00" * 24)
        # The panel's record, format 1: the temperature of the tail (smoothed
        # and latest), 100 samples, the frames it was sent since the start
        # (its own count: no command of the controller clears it), no faults.
        self._tick()
        temp = 300 + 6 * ((number - 1) % 6)
        messages = min(int(self._panel_messages), 0xFFFFFFFF)
        record = struct.pack(
            "<BBhhHIHHHBH", 0, 1, temp, temp, 100, messages, 0, 0, 0, 3, 0
        )
        return _resp(op, 0, record)

    def _verify(self, p: bytes) -> _Reply:
        """Compare the firmware the panel runs with the stored image's footer."""
        op = Opcode.VERIFY_PANEL
        if (refused := self._panel_isp(op, p, "verifying")) is not None:
            return refused
        footer = self._image_footer()
        if isinstance(footer, str):
            return _resp(op, 1, footer)
        if p[0] in self.absent_panels:
            return _resp(
                op,
                1,
                "ISP_ENTER: no valid reply (is the panel running this ISP firmware?)",
            )
        want, size = footer
        running = self._running_crc(p[0], size)
        verdict = (
            "MATCH (this firmware is installed)"
            if running == want
            else "MISMATCH (a different firmware is running)"
        )
        return _resp(
            op,
            0 if running == want else 1,
            f"panel {p[0]} running-app CRC=0x{running:08X} "
            f"expected=0x{want:08X} -> {verdict}",
        )


_HANDLERS: dict[int, Callable[[FakeController, bytes], _Reply]] = {
    Opcode.ALL_OFF: FakeController._all_off,
    Opcode.ALL_ON: FakeController._all_on,
    Opcode.STOP_DISPLAY: FakeController._stop,
    Opcode.SYSTEM_RESET: FakeController._system_reset,
    Opcode.TRIAL_PARAMS: FakeController._trial_params,
    Opcode.SET_PATTERN_ID: FakeController._set_pattern_id,
    Opcode.SET_FRAME_POSITION: FakeController._set_frame_position,
    Opcode.GET_FRAME_POSITION: FakeController._get_frame_position,
    Opcode.DISPLAY_PSRAM_INDEX: FakeController._psram_index,
    Opcode.SET_REFRESH_RATE: FakeController._set_refresh,
    Opcode.GET_REFRESH_RATE: FakeController._get_refresh,
    Opcode.SET_PANEL_DISPLAY_MODE: FakeController._set_panel_mode,
    Opcode.GET_PANEL_DISPLAY_MODE: FakeController._get_panel_mode,
    Opcode.SET_OPERATING_MODE: FakeController._set_operating_mode,
    Opcode.GET_OPERATING_MODE: FakeController._get_operating_mode,
    Opcode.GET_FRAMES_SENT: FakeController._frames_sent_get,
    Opcode.RESET_FRAMES_SENT: FakeController._frames_sent_reset,
    Opcode.GET_FILE_COUNT: FakeController._file_count,
    Opcode.GET_PATTERN_FILENAME: FakeController._pattern_filename,
    Opcode.GET_PATTERN_INFO: FakeController._pattern_info,
    Opcode.SET_PATTERN_FILENAME: FakeController._rename,
    Opcode.GET_PATTERN_BLOCK: FakeController._pattern_block,
    Opcode.DELETE_PATTERN_FILE: FakeController._delete,
    Opcode.PURGE_MEMORY: FakeController._purge,
    Opcode.UPLOAD_BEGIN: FakeController._upload_begin,
    Opcode.UPLOAD_CHUNK: FakeController._upload_chunk,
    Opcode.UPLOAD_COMMIT: FakeController._upload_commit,
    Opcode.UPLOAD_CANCEL: FakeController._upload_cancel,
    Opcode.GET_LINK_COUNTERS: FakeController._link_counters,
    Opcode.SET_AO_VOLTAGE: FakeController._set_ao,
    Opcode.GET_AO_VOLTAGE: FakeController._get_ao,
    Opcode.SET_AO_LUT: FakeController._set_ao_lut,
    Opcode.SET_AO_MODE: FakeController._set_ao_mode,
    Opcode.GET_ANALOG_IN: FakeController._analog_in,
    Opcode.GET_ANALOG_IN_RAW: FakeController._analog_in_raw,
    Opcode.SET_ANALOG_IN_CONFIG: FakeController._set_analog_in_config,
    Opcode.GET_ANALOG_IN_CONFIG: FakeController._analog_in_config,
    Opcode.GET_ANALOG_SAMPLES: FakeController._analog_samples,
    Opcode.SET_ANALOG_CAL: FakeController._set_analog_cal,
    Opcode.GET_ANALOG_CAL: FakeController._analog_cal,
    Opcode.SET_DIO34: FakeController._set_dio34,
    Opcode.GET_DIO34: FakeController._get_dio34,
    Opcode.SET_DIO34_PWM: FakeController._set_pwm,
    Opcode.GET_DIO34_PWM: FakeController._get_pwm,
    Opcode.GET_I2C_SCAN: FakeController._i2c_scan,
    Opcode.I2C_TRANSFER: FakeController._i2c_transfer,
    Opcode.SET_METRONOME: FakeController._set_metronome,
    Opcode.SET_DIGITAL_OUT: FakeController._set_dout,
    Opcode.GET_DIGITAL_OUT: FakeController._get_dout,
    Opcode.SET_DIO_ROLE: FakeController._set_dio_role,
    Opcode.GET_DIO_ROLE: FakeController._get_dio_role,
    Opcode.GET_CONTROLLER_INFO: FakeController._controller_info,
    Opcode.GET_FIRMWARE_VERSION: FakeController._firmware_version,
    Opcode.GET_HEALTH: FakeController._health,
    Opcode.GET_ACTIVE_ROWS: FakeController._active_rows,
    Opcode.SET_ACTIVE_ROWS: FakeController._set_active_rows,
    Opcode.PANEL_INVENTORY_SCAN: FakeController._inventory_scan,
    Opcode.GET_PANEL_INVENTORY: FakeController._get_inventory,
    Opcode.GET_PANEL_IDENTITY: FakeController._panel_identity,
    Opcode.GET_PANEL_REPLY_STATS: FakeController._reply_stats,
    Opcode.SET_PANEL_REPLY_CHECK: FakeController._set_reply_check,
    Opcode.GET_PANEL_DIAG: FakeController._panel_diag,
    Opcode.GET_PANEL_BANK_WINDOWS: FakeController._get_panel_bank_windows,
    Opcode.SET_PANEL_BANK_WINDOWS: FakeController._set_panel_bank_windows,
    Opcode.SET_PANEL_TRIG_WINDOWS: FakeController._set_panel_trig_windows,
    Opcode.SET_PANEL_INFO: FakeController._set_panel_info,
    Opcode.GET_PANEL_TAIL: FakeController._panel_tail,
    Opcode.GET_METRONOME: FakeController._metronome,
    Opcode.SET_POWER_INPUT: FakeController._set_power_input,
    Opcode.GET_POWER_INPUT: FakeController._power_input,
    Opcode.GET_CRASHREPORT: FakeController._crash_report,
    Opcode.SET_TELEMETRY: FakeController._set_telemetry,
    Opcode.GET_TELEMETRY_BLOCK: FakeController._telemetry_block,
    Opcode.GET_SD_INFO: FakeController._sd_info,
    Opcode.SET_SD_DIAG: FakeController._set_sd_diag,
    Opcode.SET_DIAG_OUTPUT: FakeController._set_diag,
    Opcode.GET_DIAG_OUTPUT: FakeController._get_diag,
    Opcode.SET_SPI_CLOCK: FakeController._set_spi,
    Opcode.GET_SPI_CLOCK: FakeController._get_spi,
    Opcode.GET_ETHERNET_IP_ADDRESS: FakeController._get_ip,
    Opcode.GET_FIRMWARE_INFO: FakeController._firmware_info,
    Opcode.PROGRAM_PANEL: FakeController._program,
    Opcode.VERIFY_PANEL: FakeController._verify,
}


# -- port --------------------------------------------------------------------


class FakePort:
    """A pyserial-compatible port connected to a simulated controller.

    Args:
        controller: Controller to connect to; a new default one if omitted.
        **controller_options: Passed to
            [`FakeController`][arena_interface.testing.FakeController] when no
            controller is given (e.g. ``rows=4, cols=12``).

    Example:
        >>> from arena_interface.transport import Transport
        >>> from arena_interface import messages
        >>> port = FakePort()
        >>> with Transport(port) as link:
        ...     reply = link.request(messages.Opcode.GET_FILE_COUNT)
        >>> messages.decode_u16(reply.payload)
        2
    """

    def __init__(
        self, controller: FakeController | None = None, **controller_options: object
    ) -> None:
        """Connect a new port to ``controller``."""
        if controller is None:
            controller = FakeController(**controller_options)  # type: ignore[arg-type]
        elif controller_options:
            raise TypeError("pass controller options or a controller, not both")
        self.controller = controller
        self.timeout: float | None = 0.01
        self.port = "fake://arena"
        self.is_open = True
        self._rx: list[tuple[float, bytes]] = []
        self._cond = threading.Condition()
        self._dead = False
        self._dead_after_drain = False
        with controller.lock:
            controller._ports.append(self)

    def _check(self) -> None:
        if self._dead or not self.is_open:
            raise serial.SerialException("device disconnected (simulated)")
        if self._dead_after_drain and not self._rx:
            self._dead = True
            raise serial.SerialException("device rebooted (simulated)")

    def _push(self, data: bytes, delay: float) -> None:
        if data:
            with self._cond:
                ready = time.monotonic() + delay
                if self._rx:  # a serial line keeps the order of what was sent
                    ready = max(ready, self._rx[-1][0])
                self._rx.append((ready, data))
                self._cond.notify_all()

    def _ready_bytes(self) -> int:
        now = time.monotonic()
        return sum(len(d) for t, d in self._rx if t <= now)

    def _poll(self) -> None:
        """Let the controller look at its input again: time has passed."""
        if not self._dead and self.is_open:
            self._push(self.controller.feed(b""), self.controller.response_delay)

    @property
    def in_waiting(self) -> int:
        """Bytes ready to read."""
        self._poll()
        with self._cond:
            self._check()
            return self._ready_bytes()

    def read(self, size: int = 1) -> bytes:
        """Read up to ``size`` bytes, waiting up to ``timeout`` for the first."""
        self._poll()
        deadline = time.monotonic() + (self.timeout or 0)
        with self._cond:
            while True:
                self._check()
                if self._ready_bytes():
                    break
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return b""
                pending = [t for t, _ in self._rx]
                wait = min(
                    [remaining] + [max(0.0, t - time.monotonic()) for t in pending]
                )
                self._cond.wait(max(wait, 0.0005))
            out = bytearray()
            now = time.monotonic()
            while self._rx and self._rx[0][0] <= now and len(out) < size:
                ready_at, chunk = self._rx.pop(0)
                take = size - len(out)
                out += chunk[:take]
                if take < len(chunk):
                    self._rx.insert(0, (ready_at, chunk[take:]))
            return bytes(out)

    def write(self, data: bytes, /) -> int:
        """Send bytes to the simulated controller."""
        with self._cond:
            self._check()
        reply = self.controller.feed(bytes(data))
        self._push(reply, self.controller.response_delay)
        return len(data)

    def reset_input_buffer(self) -> None:
        """Discard unread bytes; a reply that is still on its way arrives later."""
        with self._cond:
            self._check()
            now = time.monotonic()
            self._rx[:] = [(t, chunk) for t, chunk in self._rx if t > now]

    def close(self) -> None:
        """Close the port; the controller keeps its state."""
        self.is_open = False
        with self.controller.lock:
            if self in self.controller._ports:
                self.controller._ports.remove(self)
