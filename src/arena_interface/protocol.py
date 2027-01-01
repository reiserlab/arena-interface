"""Protocol constants and enumerations for the G6 arena controller.

Values come from the firmware sources (``commands.h``, ``constants.h``,
``Version.h``, ``CommandProcessor.h``); see ``docs/PROTOCOL.md``.
"""

from __future__ import annotations

from enum import IntEnum, IntFlag

__all__ = [
    "PANEL_SIZE",
    "RANGE_MAX",
    "PATTERN_BLOCK_MAX",
    "UPLOAD_CHUNK_MAX",
    "DURING_UPLOAD",
    "UPLOAD_TARGET_STAGING",
    "UPLOAD_TARGET_FIRMWARE",
    "MANIFEST_BIN_INDEX",
    "MANIFEST_TXT_INDEX",
    "AnalogCalMethod",
    "AnalogCalPoint",
    "AoLutMode",
    "AoMode",
    "ArenaState",
    "Capability",
    "Dio34Mode",
    "DioEdge",
    "DioRole",
    "ErrorCode",
    "Feature",
    "FirmwareFlag",
    "GrayLevel",
    "Opcode",
    "OperatingMode",
    "PanelDisplayMode",
    "PanelInventoryFlag",
    "PanelScan",
    "PanelStatus",
    "PanelTailFlag",
    "PdState",
    "RowsSource",
    "TrialMode",
    "panel_block_size",
    "stream_frame_size",
]

#: Pixels along each side of a G6 panel.
PANEL_SIZE = 20
#: Largest brightness range. A range is 0-6: 0 is full brightness and each
#: step halves it (range 6 is 1/64). It replaced the duty byte (1-255).
RANGE_MAX = 6
#: Most bytes of a file in one GET_PATTERN_BLOCK reply.
PATTERN_BLOCK_MAX = 4096
#: Most bytes of a file in one UPLOAD_CHUNK command.
UPLOAD_CHUNK_MAX = 4096
#: Upload target: a staging file, which SET_PATTERN_FILENAME then names.
UPLOAD_TARGET_STAGING = 0
#: Upload target: the panel firmware image.
UPLOAD_TARGET_FIRMWARE = 0xFF02
#: Index of the card's ``MANIFEST.bin`` for GET_PATTERN_BLOCK.
MANIFEST_BIN_INDEX = 0xFF00
#: Index of the card's ``MANIFEST.txt`` for GET_PATTERN_BLOCK.
MANIFEST_TXT_INDEX = 0xFF01
#: Bytes in the "FR" + frame-index prefix of every frame.
FRAME_PREFIX_SIZE = 4
#: Unit of the TRIAL_PARAMS duration field, in seconds.
DURATION_TICK_S = 0.010
#: Largest pattern name (excluding the terminating NUL the firmware adds).
MAX_PATTERN_NAME = 63
#: Most entries this library puts in one SET_AO_LUT (the controller takes
#: 124 in one command).
MAX_AO_LUT_ENTRIES = 21
#: Highest analog-output level in millivolts.
MAX_AO_MV = 5000
#: Log rates of the analog inputs that SET_ANALOG_IN_CONFIG takes, in Hz.
ANALOG_LOG_RATES_HZ = (0, 10, 50, 100, 250, 500)
#: Most bytes this library writes in one I2C_TRANSFER (the controller
#: takes 251 in one command).
I2C_WRITE_MAX = 45
#: Most bytes one I2C_TRANSFER reads.
I2C_READ_MAX = 64
#: Most 1 ms samples in one GET_ANALOG_SAMPLES reply.
ANALOG_SAMPLES_MAX = 26
#: Longest on-time of one bank in a panel's window table, in ns.
PANEL_WINDOW_MAX_NS = 45000
#: Longest sum of the four on-times of a panel's window table, in ns.
PANEL_WINDOWS_TOTAL_MAX_NS = 48000
#: Widest band around 0 V that closed-loop control can read as 0, in
#: millivolts (SET_ANALOG_CAL).
ANALOG_DEADBAND_MAX_MV = 2000
#: 1 ms samples the controller keeps (about 4 s).
ANALOG_SAMPLES_KEPT = 4096
#: Largest PWM duty of Digital IO 3 and 4, in thousandths (always high).
PWM_DUTY_MAX = 1000
#: Shortest PWM period of Digital IO 3 and 4 in microseconds (10 kHz).
PWM_PERIOD_MIN_US = 100
#: Longest PWM period of Digital IO 3 and 4 in microseconds (1 Hz).
PWM_PERIOD_MAX_US = 1_000_000
#: Payload limit of GET_TELEMETRY_BLOCK record bytes.
MAX_TELEMETRY_BYTES = 178


class Opcode(IntEnum):
    """Command opcodes implemented by this firmware (``commands.h``)."""

    ALL_OFF = 0x00
    SYSTEM_RESET = 0x01
    SET_PATTERN_ID = 0x03
    TRIAL_PARAMS = 0x08
    SET_REFRESH_RATE = 0x16
    GET_REFRESH_RATE = 0x17
    #: Low-level: the library offers the operating mode instead (0x1D).
    SET_PANEL_DISPLAY_MODE = 0x1B
    GET_PANEL_DISPLAY_MODE = 0x1C
    SET_OPERATING_MODE = 0x1D
    GET_OPERATING_MODE = 0x1E
    STOP_DISPLAY = 0x30
    STREAM_FRAME = 0x32
    GET_FRAMES_SENT = 0x33
    RESET_FRAMES_SENT = 0x34
    DISPLAY_PSRAM_INDEX = 0x3A
    # 0x3B (PSRAM_PLAY) is retired: the firmware no longer has it and keeps
    # the number unused. Sending it shows the unknown-command error glyph.
    SET_FRAME_POSITION = 0x70
    GET_FRAME_POSITION = 0x72
    GET_FILE_COUNT = 0x80
    GET_PATTERN_FILENAME = 0x82
    SET_PATTERN_FILENAME = 0x83
    # 0x84, 0x85, 0x8A and 0xE0 (raw file transfers) are retired with the
    # command frame: the numbers are not used again.
    DELETE_PATTERN_FILE = 0x86
    UPLOAD_BEGIN = 0x87
    GET_PATTERN_INFO = 0x88
    UPLOAD_CHUNK = 0x89
    UPLOAD_COMMIT = 0x8B
    GET_PATTERN_BLOCK = 0x8C
    UPLOAD_CANCEL = 0x8D
    PURGE_MEMORY = 0x8F
    SET_ANALOG_IN_CONFIG = 0x90
    GET_ANALOG_IN_CONFIG = 0x91
    SET_DIO34_PWM = 0x92
    GET_DIO34_PWM = 0x93
    SET_METRONOME = 0x94
    GET_METRONOME = 0x95
    GET_ANALOG_SAMPLES = 0x97
    SET_POWER_INPUT = 0x9A
    GET_POWER_INPUT = 0x9B
    GET_LINK_COUNTERS = 0x9C
    SET_AO_VOLTAGE = 0xA0
    GET_AO_VOLTAGE = 0xA1
    SET_AO_LUT = 0xA2
    SET_AO_MODE = 0xA3
    GET_ANALOG_IN = 0xA4
    GET_ANALOG_IN_RAW = 0xA5
    SET_ANALOG_CAL = 0xA6
    GET_ANALOG_CAL = 0xA7
    SET_TELEMETRY = 0xA8
    GET_TELEMETRY_BLOCK = 0xA9
    SET_DIGITAL_OUT = 0xAA
    GET_DIGITAL_OUT = 0xAB
    SET_DIO_ROLE = 0xAC
    GET_DIO_ROLE = 0xAD
    SET_DIO34 = 0xAE
    GET_DIO34 = 0xAF
    GET_I2C_SCAN = 0xB0
    I2C_TRANSFER = 0xB1
    GET_ETHERNET_IP_ADDRESS = 0xC1
    GET_CONTROLLER_INFO = 0xC2
    SET_DIAG_OUTPUT = 0xC3
    GET_DIAG_OUTPUT = 0xC4
    SET_SPI_CLOCK = 0xC5
    GET_SPI_CLOCK = 0xC6
    PROGRAM_PANEL = 0xC8
    VERIFY_PANEL = 0xC9
    GET_HEALTH = 0xCA
    GET_FIRMWARE_VERSION = 0xCB
    GET_CRASHREPORT = 0xCC
    GET_SD_INFO = 0xCD
    SET_SD_DIAG = 0xCE
    PANEL_INVENTORY_SCAN = 0xD0
    GET_PANEL_INVENTORY = 0xD1
    GET_ACTIVE_ROWS = 0xD2
    SET_ACTIVE_ROWS = 0xD3
    GET_PANEL_REPLY_STATS = 0xD4
    SET_PANEL_REPLY_CHECK = 0xD5
    GET_PANEL_DIAG = 0xD6
    GET_PANEL_TAIL = 0xD8
    SET_PANEL_INFO = 0xD9
    GET_PANEL_BANK_WINDOWS = 0xDC
    SET_PANEL_BANK_WINDOWS = 0xDD
    GET_PANEL_IDENTITY = 0xDE
    SET_PANEL_TRIG_WINDOWS = 0xDF
    GET_FIRMWARE_INFO = 0xE3
    ALL_ON = 0xFF


#: The commands the controller runs while an upload is open: Stop, the four
#: upload commands, and the reads (every command the firmware names
#: ``GET_``; 0xDA, the LED scan's read, has no member of ``Opcode``). Any
#: other command gets ``ErrorCode.UPLOAD_OPEN`` and changes nothing.
DURING_UPLOAD = frozenset(
    {Opcode.STOP_DISPLAY, 0x87, 0x89, 0x8B, 0x8D}
    | set(
        bytes.fromhex(
            "17 1C 1E 33 72 80 82 88 8C 91 93 95 97 9B 9C A1 A4 A5 A7 A9 AB AD"
            " AF B0 C1 C2 C4 C6 CA CB CC CD D1 D2 D4 D6 D8 DA DC DE E3"
        )
    )
)


class ErrorCode(IntEnum):
    """Controller error codes (``CE_*``), used as status bytes and error glyphs.

    Status 1 is also used for generic validation failures, so a status of 1
    does not necessarily mean an unknown command.
    """

    UNKNOWN_CMD = 1
    BAD_PAYLOAD_LEN = 2
    BAD_PARAM = 3
    SD_NOT_PRESENT = 4
    SD_FILE_ERROR = 5
    HEADER_CRC = 6
    FRAME_CRC = 7
    ARENA_MISMATCH = 8
    MANIFEST_WRITE_ERROR = 9
    DISPLAY_ACTIVE = 10
    SD_FORMAT_ERROR = 11
    OLD_PATTERN = 12
    """A pattern file stores a duty (a byte above 6), not a brightness range."""
    NO_UPLOAD = 13
    """No upload is open (a chunk or a commit without a begin, or after its end)."""
    UPLOAD_OPEN = 15
    """An upload is open: only Stop, the upload commands and reads run."""


class ArenaState(IntEnum):
    """What the controller is doing (``GET_HEALTH`` state field)."""

    ALL_OFF = 0
    ALL_ON = 1
    STREAMING_FRAME = 2
    OPEN_LOOP = 3
    SHOW_FRAME = 4
    CLOSED_LOOP = 5
    PSRAM_PLAY = 6
    ERROR_DISPLAY = 7


class TrialMode(IntEnum):
    """Display modes selectable with TRIAL_PARAMS."""

    OPEN_LOOP = 2
    """Frames advance automatically at the frame rate."""
    SHOW_FRAME = 3
    """The host chooses the frame (SET_FRAME_POSITION)."""
    CLOSED_LOOP = 4
    """Frame rate follows Analog In 1 times the gain."""


class OperatingMode(IntEnum):
    """How the arena runs (SET_OPERATING_MODE).

    One mode sets the panel display mode, the refresh rate and the tick
    source together. The controller starts in ``STANDARD``.
    """

    STANDARD = 0
    """Panels show each frame once (one-shot), 400 frames per second."""
    TWO_PHOTON = 1
    """2P imaging: panels light on a trigger, 400 frames per second, and an
    error makes the arena dark instead of showing the error glyph."""


class PanelDisplayMode(IntEnum):
    """How panels present each frame, as the operating mode status reports it.

    The operating mode chooses it; the library has no command to set it.
    """

    ONESHOT = 0
    PERSIST = 1
    TRIGGERED = 2
    GATED = 3


class DioRole(IntEnum):
    """Role of a "Digital IO (5V)" BNC port."""

    OFF = 0
    IN_TRIGGER = 1
    OUT_PROGRAMMABLE = 2
    OUT_DEBUG_FRAMESCAN = 3


class Dio34Mode(IntEnum):
    """Direction of Digital IO 3 and 4: the two ports share it."""

    INPUTS = 0
    OUTPUTS = 1


class DioEdge(IntEnum):
    """Edges of an input (Digital IO 3 or 4) the controller records."""

    OFF = 0
    RISING = 1
    FALLING = 2
    BOTH = 3


class PanelStatus(IntEnum):
    """What the panel inventory knows about one panel."""

    UNKNOWN = 0
    """Not scanned."""
    ABSENT = 1
    """No answer: missing, without power or miswired."""
    PRESENT = 2
    """Answered; its firmware was not fingerprinted."""
    FW_MATCH = 3
    """Its firmware is the image stored on the controller."""
    FW_DIFFERS = 4
    """Its firmware differs from the stored image."""
    FW_NO_REFERENCE = 5
    """Fingerprinted, but the controller holds no image to compare with."""
    FW_FAILED = 6
    """The fingerprint could not be read."""


class PanelScan(IntEnum):
    """What PANEL_INVENTORY_SCAN does after it has looked for the panels."""

    PRESENCE = 0
    """Nothing more. Panels still present keep their fingerprint."""
    FINGERPRINT = 1
    """Fingerprint the firmware of every panel again (in the background)."""
    IDENTITY = 2
    """Read every panel's identity and settings (in the background)."""


class PanelInventoryFlag(IntFlag):
    """Flags of a panel inventory page."""

    PRESENCE_VALID = 0x01
    """A presence scan has completed."""
    FP_VALID = 0x02
    """The last fingerprint sweep has completed."""
    FP_IN_PROGRESS = 0x04
    """A fingerprint sweep runs, or waits while the display runs."""
    REF_PRESENT = 0x08
    """The sweep compared with the panel image stored on the controller."""
    FP_PREFIX = 0x10
    """No stored image: fingerprints cover only the start of the firmware."""
    BOOT_SCAN_PENDING = 0x20
    """The scan the controller makes by itself after a start is still due."""


class PanelTailFlag(IntFlag):
    """Status flags a panel sends with its replies."""

    RESTARTED = 0x01
    ERROR_SHOWING = 0x02
    ERROR_EVENT = 0x04
    QUEUE_DROP = 0x08
    SCAN_FAULT = 0x10
    PSRAM_MISSING = 0x20


class RowsSource(IntEnum):
    """Where the number of panel rows a controller drives comes from."""

    DEFAULT = 0
    """Nothing stored: every row of the build."""
    STORED = 1
    """The stored setting."""
    DAMAGED = 2
    """The stored record is damaged: every row of the build."""


class PdState(IntEnum):
    """State of the USB-C Power Delivery negotiation of the power input."""

    DEFAULT_POWER = 0
    """USB-C default power: no Power Delivery."""
    WAITING_FOR_SOURCE = 1
    REQUESTED = 2
    ACCEPTED = 3
    CONTRACT = 4
    NO_ANSWER = 5
    """No Power Delivery answer from the source; still listening."""
    REJECTED = 6
    BUS_ERROR = 7
    """The controller cannot reach its USB-C chip."""


class AoMode(IntEnum):
    """What drives the analog output."""

    PROGRAMMABLE = 0
    """Set by SET_AO_VOLTAGE or a lookup table."""
    FRAME_NUMBER = 1
    """Tracks the pattern frame index, 0 V (first) to 5 V (last)."""


class AnalogCalPoint(IntEnum):
    """The two points of an analog input's calibration."""

    A = 0
    B = 1


class AnalogCalMethod(IntEnum):
    """How the two points of an analog input's calibration were taken."""

    DRIVEN = 1
    """A source on the input, read with a meter: points at least 8 V apart."""
    AO_METER = 2
    """Analog Out on the input, read with a meter: at least 3 V apart."""
    AO_COMMANDED = 3
    """Analog Out on the input, its set value taken as the voltage: at
    least 3 V apart, and a wider limit for the gain."""


class PanelScanMode(IntEnum):
    """How a panel's scan lights the four LED banks."""

    ONE_TYPE = 0
    """For a panel with one type of LED: all columns are lit in each of the
    four windows, so an LED is on for the sum of the table."""
    BANK_WINDOWS = 1
    """For a panel with four types of LED: the columns of each bank are lit
    in that bank's window, so each type is on for its own time."""


class PanelWriteResult(IntEnum):
    """What the controller found when it read a panel back after a write.

    Only ``OK`` says that the panel is as asked. The others do not say that
    nothing changed: a table can be in force and not stored.
    """

    OK = 0
    """The panel holds what was asked for."""
    NO_REPLY = 1
    """No valid reply: no panel there, or panel firmware without the
    command. What the panel holds is not known."""
    DIFFERENT = 2
    """The panel answered, and holds something else than was asked for."""
    STORE_FAILED = 3
    """The panel reports that its last store or erase failed. The controller
    compared nothing else then: a table that was sent is usually in force,
    but that and what the flash holds are known only from reading the
    panel."""
    PANEL_ERROR = 4
    """The panel answered with an error status or another page format:
    panel firmware without the command."""
    NOT_APPLIED = 5
    """The panel holds the table, and its scan does not run it yet."""


class AoLutMode(IntEnum):
    """How an analog-output lookup table advances."""

    FRAME_LOCKED = 0
    """One entry per displayed frame index."""
    TIME_BASED = 1
    """Steps at a fixed rate."""


class GrayLevel(IntEnum):
    """Brightness levels per pixel; the value is the number of levels."""

    GS2 = 2
    GS16 = 16


class Capability(IntFlag):
    """GET_CONTROLLER_INFO capability bitmap."""

    G6_MODE = 0x01
    V2_LOCAL_STORAGE = 0x02
    MODE_1_TSI = 0x04
    V3_TRIGGERED = 0x08
    V3_GATED = 0x10
    IO_EXT = 0x20
    """SET_AO_MODE, GET_ANALOG_IN, SET_DIO_ROLE, GET_DIO_ROLE."""
    AI_CAL = 0x40
    """GET_ANALOG_IN_RAW, GET_ANALOG_CAL (and SET_ANALOG_CAL)."""
    HEALTH = 0x80
    """GET_HEALTH and GET_FIRMWARE_VERSION."""


class Feature(IntFlag):
    """GET_CONTROLLER_INFO feature list (the bytes after the MAC address).

    Bit *k* of the list is feature *k*; a bit is never reused. A command that
    belongs to a feature must not be sent to a controller whose list lacks the
    bit: firmware answers an unknown command with an error glyph on the arena
    and ends the display. Bits this library does not name are kept in the
    value, so a newer controller's list survives a round trip.
    """

    PANEL_INVENTORY = 1 << 0
    """PANEL_INVENTORY_SCAN (0xD0) and GET_PANEL_INVENTORY (0xD1)."""
    QWIIC = 1 << 1
    """GET_I2C_SCAN (0xB0) and I2C_TRANSFER (0xB1); boards with the jack."""
    AI_SAMPLER = 1 << 2
    """SET/GET_ANALOG_IN_CONFIG (0x90, 0x91)."""
    PANEL_REPLY_CHECK = 1 << 3
    """GET_PANEL_REPLY_STATS (0xD4) and SET_PANEL_REPLY_CHECK (0xD5)."""
    MODE4_INPUT = 1 << 4
    """TRIAL_PARAMS parameter 12: the input of a closed-loop trial."""
    PSRAM_RANGE = 1 << 5
    """DISPLAY_PSRAM_INDEX (0x3A) takes an index and a brightness byte.

    The byte is a range 0-6 when RANGE is also set (a duty before that).
    """
    PANEL_DIAG = 1 << 6
    """GET_PANEL_DIAG (0xD6)."""
    AI_CAL_SHORT_SPAN = 1 << 7
    """SET_ANALOG_CAL (0xA6) commit takes a method byte."""
    PANEL_TAIL = 1 << 8
    """GET_PANEL_TAIL (0xD8): panel temperatures and status flags."""
    DIO34_PWM = 1 << 9
    """SET/GET_DIO34_PWM (0x92, 0x93).

    The build has the commands; the 0x93 reply says whether the board has
    the two ports.
    """
    PANEL_WINDOWS = 1 << 10
    """GET/SET_PANEL_BANK_WINDOWS (0xDC page 0, 0xDD)."""
    PANEL_IDENTITY = 1 << 11
    """GET_PANEL_IDENTITY (0xDE), the identity sweep, pages 1 and 2 of
    GET_PANEL_BANK_WINDOWS (0xDC), SET_PANEL_INFO (0xD9) and
    SET_PANEL_TRIG_WINDOWS (0xDF)."""
    BOOT_SCAN_FLAG = 1 << 12
    """The panel inventory reports a start-up scan that is still pending."""
    PATTERN_BLOCK_READ = 1 << 13
    """GET_PATTERN_BLOCK (0x8C)."""
    RANGE = 1 << 14
    """Brightness is a range 0-6 (0 = full, each step half), not a duty.

    It is the last byte of each panel block of a stream frame and of
    DISPLAY_PSRAM_INDEX, the optional byte of ALL_ON, and (plus one, 0 = the
    pattern's stored byte) parameter 11 of TRIAL_PARAMS.
    """
    MODES = 1 << 15
    """Operating modes (0x1D, 0x1E), metronome (0x94, 0x95), samples (0x97)."""
    POWER_INPUT = 1 << 16
    """SET/GET_POWER_INPUT (0x9A, 0x9B); boards with the USB-C power input."""
    LARGER_PATTERN = 1 << 17
    """A pattern with more panel rows than the controller drives is played."""
    LED_SCAN = 1 << 18
    """LED_SCAN (0xDB) and GET_LED_SCAN (0xDA)."""
    PANEL_RAW = 1 << 19
    """PANEL_RAW (0xD7)."""
    FRAMED_LINK = 1 << 20
    """The command frame (wire format version 2): every command and reply in a
    frame with a request number and a check sum, its start marked by a byte
    that stands nowhere else; files in frames (UPLOAD_BEGIN 0x87 and the
    commands with it, 4096-byte block reads); GET_LINK_COUNTERS (0x9C)."""


class FirmwareFlag(IntFlag):
    """GET_FIRMWARE_VERSION flags byte."""

    DIRTY = 0x01
    DEBUG_BUILD = 0x02
    TELEMETRY = 0x04
    """SET_TELEMETRY and GET_TELEMETRY_BLOCK."""
    CRASH_REPORT = 0x08
    """GET_CRASHREPORT."""
    FREE_RUNNING_REFRESH = 0x10
    SD_FAST_PATH = 0x20
    """GET_SD_INFO."""
    SD_DIAG = 0x40
    """SET_SD_DIAG."""
    DIO34 = 0x80
    """SET_DIO34 (0xAE) and GET_DIO34 (0xAF): the build knows Digital IO 3 and 4.

    The 0xAF reply says whether the board has the two ports.
    """


#: Panel-block size in bytes for each gray level (header, opcode, pixels, range).
_BLOCK_SIZE = {GrayLevel.GS2: 53, GrayLevel.GS16: 203}


def panel_block_size(gray_level: GrayLevel) -> int:
    """Bytes in one panel block at the given gray level (53 or 203)."""
    return _BLOCK_SIZE[GrayLevel(gray_level)]


def stream_frame_size(panel_count: int, gray_level: GrayLevel) -> int:
    """Bytes in one frame payload for an arena of ``panel_count`` panels.

    Example:
        >>> stream_frame_size(20, GrayLevel.GS2)
        1064
    """
    return FRAME_PREFIX_SIZE + panel_count * panel_block_size(gray_level)
