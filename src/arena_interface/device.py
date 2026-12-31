"""High-level interface to a G6 arena controller.

```python
from arena_interface import Device, TrialMode

with Device.open() as dev:                # auto-detect
    print(dev.firmware_version)
    dev.start_trial(1, TrialMode.OPEN_LOOP, frame_rate=60, duration=5)
```

Thread safety: a ``Device`` may be shared between threads. Each method is
atomic (the wire protocol allows only one request at a time and the device
serialises them), and multi-step methods such as
[`PatternLibrary.upload`][arena_interface.device.PatternLibrary.upload] hold a
lock for their whole sequence. Sequences of calls made by your own code are
not atomic; use your own lock if another thread must not interleave.
"""

from __future__ import annotations

import contextlib
import datetime
import logging
import threading
import time
import warnings
from collections.abc import Callable, Iterable, Iterator, Sequence
from dataclasses import dataclass, replace
from types import TracebackType
from typing import Any, NoReturn, TypeVar

from . import messages as m
from ._crc import crc32
from .arena import PRESETS, Arena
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
from .framing import MAX_BINARY_LENGTH, STREAM_FRAME_OPCODE, Response
from .messages import (
    ActiveRows,
    AnalogCal,
    AnalogCalSample,
    AnalogInConfig,
    AnalogInputs,
    AnalogOutStatus,
    AnalogRaw,
    AnalogSamples,
    ControllerInfo,
    CrashReport,
    Dio34Pwm,
    Dio34Status,
    DioPort,
    FirmwareImageInfo,
    FirmwareRecord,
    FirmwareVersion,
    FramePosition,
    Health,
    MetronomeStatus,
    OperatingModeStatus,
    PanelDiag,
    PanelIdentity,
    PanelIdentitySummary,
    PanelInventory,
    PanelLabel,
    PanelReplyCounts,
    PanelReplyStats,
    PanelScanSettings,
    PanelTailRecord,
    PanelTailTable,
    PanelTriggerSettings,
    PanelWrite,
    PatternBlock,
    PatternInfo,
    PowerInputStatus,
    Request,
    Requirement,
    SdInfo,
)
from .pattern import (
    DEFAULT_BRIGHTNESS_RANGE,
    MAX_PATTERN_PANELS,
    Origin,
    Pattern,
    stored_brightness_bytes,
)
from .playback import LatePolicy, Pacer, Playback, PlaybackReport, run_sequence
from .protocol import (
    ANALOG_SAMPLES_MAX,
    MANIFEST_BIN_INDEX,
    MANIFEST_TXT_INDEX,
    PATTERN_BLOCK_MAX,
    RANGE_MAX,
    AnalogCalMethod,
    AnalogCalPoint,
    AoLutMode,
    AoMode,
    Capability,
    Dio34Mode,
    DioEdge,
    DioRole,
    Feature,
    FirmwareFlag,
    GrayLevel,
    Opcode,
    OperatingMode,
    PanelScan,
    PanelScanMode,
    PanelWriteResult,
    RowsSource,
    TrialMode,
    stream_frame_size,
)
from .streaming import Sampler, Telemetry
from .telemetry import FrameRecord
from .testing import FakeController, FakePort
from .transport import RESYNC_LIMIT, RESYNC_QUIET, TraceHook, Transport

__all__ = [
    "Device",
    "Diagnostics",
    "IO",
    "PanelFirmware",
    "PanelCheck",
    "PatternEntry",
    "PatternLibrary",
]

_log = logging.getLogger(__name__)

_PANEL_DISPLAY_MODE_REMOVED = (
    "Device.panel_display_mode was removed: the operating mode chooses how the "
    "panels present a frame. Use Device.operating_mode (OperatingMode.STANDARD "
    "or TWO_PHOTON); operating_mode_status().panel_display_mode reports it."
)

#: Warn when fps exceeds this fraction of the refresh rate.
FPS_REFRESH_MARGIN = 0.9
_T = TypeVar("_T")

#: Bus scans tried, and seconds between them, to settle the I2C bus after a
#: transfer without its reply. A transfer ends within 50 ms.
_I2C_SETTLE_TRIES = 5
_I2C_SETTLE_WAIT = 0.03

#: Reply timeout (s) used when probing candidate ports.
PROBE_TIMEOUT = 0.5
#: Seconds before the first request of a connection, in which nothing is
#: sent. The controller drops a command it holds in part 250 ms after the
#: last byte of it, and then ignores what comes until 20 ms have passed
#: without a byte. A controller that is not busy is at the start of a
#: command after this wait, so the first request does not become the rest
#: of a command that was cut off. Every connection and every port that is
#: probed takes this much longer.
CONNECT_QUIET = 0.3
#: Quick extra tries of the first request when it goes unanswered. Each sends
#: 2 bytes, so 26 tries complete the longest binary command (50 bytes) the
#: controller may be holding from stray input it received before we connected.
RESYNC_TRIES = 26
#: Seconds to wait for an answer on each of those tries.
RESYNC_TIMEOUT = 0.1
#: The request the transport sends after an exchange that timed out, to prove
#: that no reply to an earlier request is still on its way: every build
#: answers GET_CONTROLLER_INFO at once, in every state (see Transport.marker).
_MARKER = m.get_controller_info().frame
#: The same for firmware that reports its version (``Capability.HEALTH``):
#: GET_FIRMWARE_VERSION is one of the reads that leave an LED scan running.
_MARKER_VERSION = m.get_firmware_version().frame
#: The second marker of such firmware (see Transport.marker_alt): GET_HEALTH
#: leaves an LED scan running too, and changes nothing.
_MARKER_HEALTH = m.get_health().frame
#: Reply timeout (s) for the ALL_OFF sent while closing.
CLOSE_TIMEOUT = 0.5
#: Times a file is read again in blocks when the card's files changed meanwhile.
BLOCK_READ_TRIES = 3


def _write_summary(written: PanelWrite) -> str:
    """The result of a panel write in a line, for a message."""
    if written.ok:
        return f"panels {written.first} to {written.last} are as asked"
    failed = ", ".join(
        f"panel {number} "
        + (result.name if isinstance(result, PanelWriteResult) else str(result))
        for number, result in written.failed.items()
    )
    return f"of panels {written.first} to {written.last}, not as asked: {failed}"


def _describe(requirement: Requirement) -> str:
    if isinstance(requirement, FirmwareRecord):
        return f"{requirement.name} of the firmware version record"
    if isinstance(requirement, Capability):
        kind = "capability"
    elif isinstance(requirement, Feature):
        kind = "feature"
    else:
        kind = "firmware flag"
    return f"{kind} {requirement.name}"


class Device:
    """A connection to one G6 arena controller.

    Create it with [`Device.open`][arena_interface.device.Device.open] and use
    it as a context manager, or call
    [`close`][arena_interface.device.Device.close] yourself. Closing blanks the
    arena (ALL_OFF) unless ``all_off_on_close`` is False.

    Feature groups are attributes: ``patterns`` (SD card), ``io`` (analog and
    digital BNCs), ``telemetry`` (event log), ``diagnostics`` and
    ``panel_firmware``.
    """

    def __init__(
        self,
        transport: Transport,
        *,
        all_off_on_close: bool = True,
        arena_shape: tuple[int, int] | None = None,
        simulator: FakeController | None = None,
    ) -> None:
        """Wrap an open transport; most code should use ``Device.open``.

        Args:
            transport: Connected transport.
            all_off_on_close: Send ALL_OFF when closing.
            arena_shape: Panel rows and columns of the firmware build, for
                firmware that cannot report them.
            simulator: The simulated controller, when ``transport`` is a fake.

        Raises:
            ProtocolError: If the device does not identify as a G6 controller.
        """
        self._transport = transport
        self._lock = threading.RLock()
        self.all_off_on_close = all_off_on_close
        self._simulator = simulator
        self._port_name = transport.name
        self._user_shape = arena_shape
        # Frames of the pattern that is open: None = not known (ask the
        # controller), 0 = none is open.
        self._frame_count: int | None = None
        # A command that changes the active rows was sent and its outcome
        # is not known: read the setting before the shape is used.
        self._rows_stale = False
        # The calibration points sampled through this object on this
        # connection, which the controller still holds:
        # {input: {point: (sample, applied mV)}}; and that connection.
        self._cal_points: dict[int, dict[int, tuple[AnalogCalSample, int]]] = {}
        self._cal_link: Transport | None = None
        if transport.marker is None:
            transport.marker = _MARKER
        self.patterns = PatternLibrary(self)
        """SD-card pattern library."""
        self.io = IO(self)
        """Analog and digital I/O."""
        self.diagnostics = Diagnostics(self)
        """Health and bench diagnostics."""
        self.telemetry = Telemetry(self)
        """The controller's event log (commands, frame changes, state changes)."""
        self.panel_firmware = PanelFirmware(self)
        """Panel firmware update."""
        self.panels = Panels(self)
        """The panels as a fleet: which are there, what they run and report."""
        try:
            identity = self._read_identity(transport)
        except BaseException:
            transport.close()  # do not keep the port of a device we refused
            raise
        self._set_identity(*identity)

    # -- opening and closing ----------------------------------------------

    @classmethod
    def open(
        cls,
        port: str | None = None,
        *,
        simulate: bool | FakeController = False,
        probe: bool = True,
        all_off_on_close: bool = True,
        arena_shape: tuple[int, int] | None = None,
        cache_patterns: bool = False,
        trace: TraceHook | None = None,
    ) -> Device:
        """Connect to a controller.

        Args:
            port: Serial port name. If omitted, the controller is found by its
                USB ids (see [`find_ports`][arena_interface.discovery.find_ports]).
            simulate: Connect to a simulated controller instead of hardware:
                True for a new default one, or a
                [`FakeController`][arena_interface.testing.FakeController].
            probe: When several candidate ports are found, ask each one for its
                controller info to pick the controller. Without probing, more
                than one candidate is an error.
            all_off_on_close: Blank the arena when the connection is closed.
            arena_shape: ``(rows, cols)`` of the firmware build, for firmware
                too old to report it.
            cache_patterns: Read the SD card's pattern names now and keep them,
                so choosing a pattern by name is fast (see
                [`PatternLibrary.cache`][arena_interface.device.PatternLibrary.cache]).
            trace: A function ``trace(kind, data)`` that is given every request
                and reply as bytes (see
                [`TraceHook`][arena_interface.transport.TraceHook]). Probes of
                other candidate ports are not reported.

        Connecting to a port sends three read commands: for the controller
        info, and where the firmware has them for the version record and the
        health record. The controller info is asked for again if the
        controller does not answer the first time. ``cache_patterns`` adds
        the reads of the file names; nothing else is sent.

        Returns:
            The connected device.

        Raises:
            DeviceNotFound: If no controller is found, the choice is ambiguous,
                or the port cannot be opened.
            DeviceTimeout: If the device does not answer.
            ProtocolError: If the device does not identify as a G6 controller.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     print(dev.arena_shape)
            (2, 10)
        """
        if simulate is not False:
            controller = (
                simulate if isinstance(simulate, FakeController) else FakeController()
            )
            dev = cls(
                Transport(FakePort(controller), trace=trace, marker=_MARKER),
                all_off_on_close=all_off_on_close,
                arena_shape=arena_shape,
                simulator=controller,
            )
        else:
            if port is None:
                port = cls._detect(probe)
            dev = cls(
                Transport.open(port, trace=trace, marker=_MARKER),
                all_off_on_close=all_off_on_close,
                arena_shape=arena_shape,
            )
        if cache_patterns:
            try:
                dev.patterns.cache = True
            except BaseException:
                dev.all_off_on_close = False  # a failed open changes nothing
                dev.close()
                raise
        return dev

    @staticmethod
    def _detect(probe: bool) -> str:
        candidates = find_ports()
        if not candidates:
            raise DeviceNotFound(
                "no G6 arena controller found (no USB serial port with Teensy ids "
                "16C0:0483); check the cable, or pass the port name"
            )
        if len(candidates) == 1:
            return candidates[0].device
        names = ", ".join(c.device for c in candidates)
        if not probe:
            raise DeviceNotFound(
                f"several candidate ports ({names}); pass the port name"
            )
        confirmed = [c.device for c in candidates if _is_controller(c)]
        if len(confirmed) == 1:
            return confirmed[0]
        if not confirmed:
            raise DeviceNotFound(f"none of {names} answered as a G6 arena controller")
        raise DeviceNotFound(
            f"several controllers found ({', '.join(confirmed)}); pass the port name"
        )

    def _read_identity(
        self, link: Transport
    ) -> tuple[ControllerInfo, FirmwareVersion | None, float | None]:
        """Ask the controller on ``link`` who it is; change nothing in this object.

        Args:
            link: An open transport, which need not be this object's own (a
                reconnect checks a candidate before it takes it over).

        Returns:
            Controller info, firmware version (None if the firmware cannot
            report it) and the host time of the controller's start.

        Raises:
            ProtocolError: If it is not a G6 arena controller.
        """
        with self._lock:

            def ask(req: Request) -> bytes:
                reply = link.request(req.frame, expect=req.opcode, timeout=req.timeout)
                return m.check(reply).payload

            reply = m.check(_hello(link, m.DEFAULT_TIMEOUT))
            info = m.decode_controller_info(reply.payload)
            if Capability.G6_MODE not in info.capabilities:
                raise ProtocolError(f"{self._port_name} is not a G6 arena controller")
            # Now, not after the identity: a first request that had to be
            # repeated leaves replies of the marker's own command on their way.
            _set_markers(link, Capability.HEALTH in info.capabilities)
            firmware: FirmwareVersion | None = None
            boot_time: float | None = None
            if Capability.HEALTH in info.capabilities:
                firmware = m.decode_firmware_version(ask(m.get_firmware_version()))
                # Host time of the controller's boot, to date telemetry records
                # that are older than one wrap (71.6 min) of its microsecond clock.
                t0 = time.time()
                health = m.decode_health(ask(m.get_health()))
                boot_time = (t0 + time.time()) / 2 - health.uptime_ms / 1000
            return info, firmware, boot_time

    def _set_identity(
        self,
        info: ControllerInfo,
        firmware: FirmwareVersion | None,
        boot_time: float | None,
    ) -> None:
        """Take over an identity read with ``_read_identity`` (call with the lock)."""
        self.info: ControllerInfo = info
        """Protocol version, capabilities and MAC address, read when connecting."""
        self.firmware: FirmwareVersion | None = firmware
        """Firmware build identity, or None if the firmware cannot report it."""
        self._boot_time: float | None = boot_time
        self._rows_stale = False
        _set_markers(self._transport, firmware is not None)

    def close(self) -> None:
        """Blank the arena (unless disabled) and release the port.

        The outputs stay as they are (Analog Out, digital outputs): call
        ``stop()`` first to turn them off. Safe to call more than once and
        after the device has disappeared.
        """
        with self._lock:
            if not self._transport.is_open:
                return
            if self.all_off_on_close:
                try:
                    req = m.all_off()
                    self._transport.request(
                        req.frame, expect=req.opcode, timeout=CLOSE_TIMEOUT
                    )
                except DeviceError as exc:
                    if self._transport.is_open and self._transport.marker_unanswered:
                        # The controller did not answer after a timeout, so
                        # ALL_OFF was held back. The commands so far were
                        # whole: send it all the same, for a controller that
                        # is only busy, or one whose replies do not arrive.
                        with contextlib.suppress(DeviceError):
                            self._transport.request(
                                req.frame,
                                expect=req.opcode,
                                timeout=CLOSE_TIMEOUT,
                                settle=False,
                            )
                    _log.warning(
                        "ALL_OFF was not confirmed when closing %s; the display "
                        "may still be on: %s",
                        self._port_name,
                        exc,
                    )
            self._transport.close()

    def __enter__(self) -> Device:
        """Return self."""
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        """Close the device (blanking the arena unless disabled)."""
        self.close()

    def __repr__(self) -> str:
        """Short description including the port."""
        state = "open" if self.is_open else "closed"
        return f"<Device {self._port_name} {state}>"

    @property
    def is_open(self) -> bool:
        """True while connected."""
        return self._transport.is_open

    @property
    def port_name(self) -> str:
        """Name of the serial port (``fake://arena`` when simulated)."""
        return self._port_name

    @property
    def simulator(self) -> FakeController | None:
        """The simulated controller, or None when connected to hardware."""
        return self._simulator

    def resync(self, quiet: float = RESYNC_QUIET, limit: float = RESYNC_LIMIT) -> bool:
        """Drop what the controller still sends for an exchange that went wrong.

        Waits until the controller has sent nothing for ``quiet`` seconds
        (``limit`` in all) and drops what arrives meanwhile; see
        [`Transport.resync`][arena_interface.transport.Transport.resync]. The
        library does this by itself before the first command after a
        [`DeviceTimeout`][arena_interface.errors.DeviceTimeout], and then
        waits for the answer to a request of its own, which proves that the
        earlier replies have come. Call this to wait longer, for a reply you
        know to be slow.

        Returns:
            True if the line went quiet.

        Raises:
            DeviceTimeout: Part of a reply came and the rest did not. The
                connection is closed then: connect again.
            DeviceDisconnected: The connection is closed or lost.
        """
        with self._lock:
            return self._transport.resync(quiet, limit)

    def _drop_late(self) -> None:
        """After a reply that was not the one asked for: drop the one to come.

        Never raises: the caller reports the wrong reply.
        """
        with contextlib.suppress(DeviceError):
            self.resync()

    def _recover(self) -> None:
        """Do now what the next command would do first after a timeout.

        For a caller that times its exchange. Call with the lock.
        """
        self._transport.settle()
        self._settle_rows()

    def send_raw(self, frame: bytes, *, timeout: float = m.DEFAULT_TIMEOUT) -> Response:
        """Send a command as bytes and return the reply as it is.

        For tests of the controller itself, which must send what the library
        would refuse to build: a command with too few or too many parameters,
        a value out of range, a command the controller has to refuse in its
        present state. The reply comes back whatever its status.

        Nothing about the command is checked. In particular the library does
        not look whether the firmware has it: an opcode the build does not
        know lights the error pattern on the panels and ends a display. This
        object also does not learn what the command changed: call
        ``patterns.refresh()`` after a change to the card.

        The command does what it says, whatever that is: a raw command can
        format the card, restart the controller or switch an output.

        The bytes must still be one whole command that is answered by one
        reply, so that the commands after it stay in step: a command
        ``[length, opcode, parameters...]`` whose length byte is right, or a
        stream frame ``[0x32, size (2 bytes), payload...]`` whose size is
        right and not larger than a frame of this arena with 16 levels. A
        command with fewer bytes than its length byte says would make the
        controller take the next command as the missing part, and a stream
        frame that is too large for the controller's buffer is thrown away
        there in a way that lets its payload be read as commands.

        Args:
            frame: The complete request.
            timeout: Seconds to wait for the reply.

        Returns:
            The reply, whatever its status; ``reply.frame`` gives its bytes.

        Raises:
            ValueError: If ``frame`` is not one whole command, or asks for a
                file (0x84, 0x8A; the reply is followed by raw bytes: use
                ``patterns.download`` and ``patterns.archive``).
            DeviceTimeout: If no reply arrives in time.
            DeviceDisconnected: If the connection is closed or lost.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     reply = dev.send_raw(bytes([0x02, 0x16, 0x00]))  # one byte short
            ...     print(reply.status, reply.text)
            1 Expected [03 16 hz_lo hz_hi]
        """
        frame = bytes(frame)
        expect = _raw_frame_opcode(frame)
        with self._lock:
            if not self._transport.is_open:
                raise DeviceDisconnected(f"{self._port_name} is closed")
            if expect == STREAM_FRAME_OPCODE:
                largest = stream_frame_size(self.panel_count or 20, GrayLevel.GS16)
                if len(frame) - 3 > largest:
                    raise ValueError(
                        f"stream payload of {len(frame) - 3} bytes is larger than "
                        f"a frame of this arena ({largest}); the controller's "
                        "buffer may not hold it"
                    )
            # The recovery after an earlier timeout now: when it fails, the
            # command is not sent, and nothing it would change is forgotten.
            self._transport.settle()
            self._settle_rows(expect)
            before = self._frame_count, self._rows_stale
            self._frame_count = None  # the command may load another pattern
            # Firmware without the command changes nothing (and has nothing
            # to read the rows with afterwards).
            needs = m.get_active_rows().requires
            sets_rows = expect == Opcode.SET_ACTIVE_ROWS and (
                needs is None or self.supports(needs)
            )
            if sets_rows:
                # It may change the grid, and it closes the pattern.
                self._rows_stale = True
                self._frame_count = 0
            elif expect == Opcode.SET_ANALOG_CAL:
                # It may replace or drop a held point of its input: the ones
                # this object sampled are no longer known to be the
                # controller's.
                self.io._forget_cal_points(frame[2] if len(frame) > 2 else None)
            reply = self._transport.request(frame, expect=expect, timeout=timeout)
            if sets_rows and not reply.ok:
                # Refused: the rows and the pattern are as they were.
                self._frame_count, self._rows_stale = before
            return reply

    def reset(self) -> None:
        """Reboot the controller (SYSTEM_RESET).

        The USB connection drops, so the device is closed afterwards; call
        [`reconnect`][arena_interface.device.Device.reconnect] to continue.
        """
        with self._lock:
            self._send(m.system_reset())
            self._frame_count = None
            self._transport.close()

    def reconnect(self, timeout: float = 10.0, poll_interval: float = 0.25) -> None:
        """Re-open the same controller after a reset or an unplug.

        Polls the port until the controller answers again. If the MAC address
        was known, the controller that answers must report the same one, so a
        different controller on the same port is not picked up by mistake. A
        controller that is refused is not connected: the port is closed again
        and this object keeps the identity of the controller it expects.

        Args:
            timeout: Seconds to keep trying.
            poll_interval: Seconds between attempts.

        Raises:
            DeviceNotFound: If the controller does not come back in time, or a
                different controller answers.
        """
        with self._lock:
            trace = self._transport.trace
            self._transport.close()
            old_mac = self.info.mac
            deadline = time.monotonic() + timeout
            last_error: Exception | None = None
            while True:
                # A candidate, not yet ours: it becomes this object's transport
                # only once the controller behind it is the one we expect, and
                # it is closed on every other way out (an interrupt included).
                link: Transport | None = None
                try:
                    if self._simulator is not None:
                        link = Transport(
                            FakePort(self._simulator), trace=trace, marker=_MARKER
                        )
                    else:
                        link = Transport.open(
                            self._port_name, trace=trace, marker=_MARKER
                        )
                    identity = self._read_identity(link)
                    break
                except DeviceError as exc:
                    last_error = exc
                    if link is not None:
                        link.close()
                except BaseException:
                    if link is not None:
                        link.close()
                    raise
                if time.monotonic() >= deadline:
                    raise DeviceNotFound(
                        f"{self._port_name} did not come back within {timeout:g} s"
                        + (f" ({last_error})" if last_error else "")
                    )
                time.sleep(poll_interval)
            new_mac = identity[0].mac
            if old_mac and new_mac != old_mac:
                link.close()
                raise DeviceNotFound(
                    f"a different controller ({new_mac}) answered on "
                    f"{self._port_name}; expected {old_mac}"
                    if new_mac
                    else f"the controller on {self._port_name} reports no MAC "
                    f"address, so it cannot be checked against {old_mac}"
                )
            self._transport = link
            self._set_identity(*identity)
            self._frame_count = None
            try:
                self.patterns.refresh()  # the card may have changed meanwhile
            except BaseException:
                self.patterns._forget_names()  # never keep names of before
                raise

    # -- identity ---------------------------------------------------------

    @property
    def firmware_version(self) -> str:
        """One-line firmware description, e.g. ``"06a6f25 2x10 2026-09-12 main"``."""
        return (
            str(self.firmware)
            if self.firmware
            else "unknown (firmware too old to report)"
        )

    @property
    def capabilities(self) -> Capability:
        """Capability bits advertised by the controller."""
        return self.info.capabilities

    @property
    def firmware_flags(self) -> FirmwareFlag:
        """Firmware feature flags (empty if the firmware cannot report them)."""
        return self.firmware.flags if self.firmware else FirmwareFlag(0)

    @property
    def arena_shape(self) -> tuple[int, int] | None:
        """``(rows, cols)`` of panels the firmware drives, if known.

        After a command that sets the active rows and whose outcome is not
        known (its reply did not come), the setting is read from the
        controller first. While the connection is closed, this is the shape
        last known; ``reconnect()`` reads it again.

        Raises:
            DeviceError: That reading failed: the shape is not known.
        """
        if self._rows_stale and self.is_open:
            with self._lock:
                if self._rows_stale:
                    self.active_rows()
        if self.firmware:
            return self.firmware.rows, self.firmware.cols
        return self._user_shape

    def active_rows(self) -> ActiveRows:
        """Panel rows the controller drives, and how many its build can drive.

        One build drives an arena with fewer rows than it was built for when
        it is set so; ``arena_shape`` already follows the setting.

        Reading it also brings this object up to date (``arena_shape``,
        ``panel_count``). After a ``set_active_rows`` whose reply did not
        come, ``arena_shape`` does this by itself.

        Raises:
            UnsupportedCommand: The firmware does not report the setting.
        """
        with self._lock:
            active = m.decode_active_rows(self._send(m.get_active_rows()).payload)
            self._took_rows(active)
        return active

    def _settle_rows(self, opcode: int | None = None) -> None:
        """Before a command: read the active rows if their state is not known.

        Call with the lock. After a row change whose reply did not come,
        the controller may drive other rows than this object assumes and
        have closed the pattern; a command sent in that state would be
        checked against the wrong arena, and a pattern opened by it would
        count as closed once the rows are read. The commands that switch
        the arena off do not wait for that reading: they depend on neither.
        """
        if self._rows_stale and opcode not in (
            Opcode.GET_ACTIVE_ROWS,
            Opcode.SET_ACTIVE_ROWS,
            Opcode.STOP_DISPLAY,
            Opcode.ALL_OFF,
        ):
            try:
                self.active_rows()
            except UnsupportedCommand:
                # Firmware without the setting: there is one answer only.
                self._rows_stale = False

    def _took_rows(self, active: ActiveRows) -> None:
        """Follow the rows the controller says it drives."""
        self._rows_stale = False
        if self.firmware is not None and self.firmware.rows != active.rows:
            # The version record follows the setting; so does arena_shape.
            # The controller closed the pattern when the rows changed. (Its
            # GET_FRAME_POSITION still gives the frame count of that
            # pattern, so the count is set here, not asked for.)
            self.firmware = replace(self.firmware, rows=active.rows)
            self._frame_count = 0

    def set_active_rows(self, rows: int) -> ActiveRows:
        """Store how many panel rows the controller drives.

        For an arena with fewer rows of panels than the firmware build can
        drive. The controller keeps the setting over a restart, so set it
        once for an arena, not in every run. ``arena_shape`` and
        ``panel_count`` follow at once.

        Stop the display first, and a background player too
        (``start_frames``, ``start_images``): its next frame would go to a
        pattern that is closed, or have the size of the other arena, and the
        controller would show its error pattern. The controller closes the
        pattern that was open. When the number of panels changes, what the
        controller knew of the panels is void: scan again
        (``panels.scan()``).

        Args:
            rows: Panel rows to drive, 1 up to ``active_rows().build_rows``.

        Returns:
            The setting now in force.

        Raises:
            UnsupportedCommand: The firmware does not have the setting.
            CommandError: The display runs (``ErrorCode.DISPLAY_ACTIVE``),
                the build cannot drive that many rows, or the controller
                could not store the setting. The rows it drives and the
                pattern are then as before. (After a failed store, the
                controller may all the same start with the new rows the
                next time: read ``active_rows()`` after a restart.)
            DeviceTimeout: The reply did not come. Whether the controller
                changed the rows is then not known: ``arena_shape`` reads
                the setting from the controller before it answers again,
                and the pattern counts as closed (show it again).
        """
        m.set_active_rows(rows)  # the type and the range
        if rows == 0:  # on the wire, 0 erases the setting
            raise ValueError("rows must be 1 or more (clear_active_rows() erases)")
        return self._store_active_rows(rows)

    def clear_active_rows(self) -> ActiveRows:
        """Erase the stored number of panel rows: every row of the build.

        As ``set_active_rows`` in everything else.
        """
        return self._store_active_rows(0)

    def _store_active_rows(self, rows: int) -> ActiveRows:
        request = m.set_active_rows(rows)
        with self._lock:
            self._gate(request)
            if self._rows_stale:
                # The outcome of an earlier change is not known: read the
                # rows first, so that a refusal of this one leaves the truth.
                self.active_rows()
            if not self._transport.is_open:
                raise DeviceDisconnected(f"{self._port_name} is closed")
            # The recovery after an earlier timeout now: when it fails, the
            # command is not sent, and the pattern stays open.
            self._transport.settle()
            # The controller closes the pattern when it takes the command.
            # Until the outcome is known, the pattern counts as closed and
            # the shape as not known.
            open_frames, self._frame_count = self._frame_count, 0
            self._rows_stale = True
            try:
                reply = self._send(request)
            except CommandError:
                # Refused: the rows and the pattern are as they were.
                self._frame_count, self._rows_stale = open_frames, False
                raise
            active = m.decode_active_rows(reply.payload)
            asked = active.build_rows if rows == 0 else rows
            source = RowsSource.DEFAULT if rows == 0 else RowsSource.STORED
            if active.rows != asked or active.source != source:
                # The reply of an earlier request. The one to this request
                # may still come: drop it, then read what the controller
                # drives now, so that arena_shape is right all the same.
                self._drop_late()
                with contextlib.suppress(DeviceError):
                    self.active_rows()
                raise ProtocolError(
                    f"active rows: asked for {rows or 'the default'}, the reply "
                    f"says {active.rows} (source {active.source!r})"
                )
            self._took_rows(active)
            self._frame_count = 0
        return active

    @property
    def panel_count(self) -> int | None:
        """Number of panels the firmware drives, if known."""
        shape = self.arena_shape
        return shape[0] * shape[1] if shape else None

    @property
    def arena(self) -> Arena:
        """The full panel grid the controller drives, as an ``Arena``.

        Use it to size images and patterns for this controller. It is the
        matching full-grid preset when there is one (e.g. ``G6_2x10``, whose id
        is then written to pattern headers), otherwise a plain ``Arena``.
        Panels removed from the arena do not change it.

        Raises:
            DeviceError: If the firmware does not report its grid and no
                ``arena_shape`` was given to ``Device.open()``.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     print(dev.arena.name, dev.arena.pixel_shape)
            G6_2x10 (40, 200)
        """
        shape = self.arena_shape
        if shape is None:
            raise DeviceError(
                "this firmware does not report its panel grid; pass arena_shape "
                "to Device.open()"
            )
        for preset in PRESETS.values():
            if (preset.rows, preset.cols) == shape and not preset.is_partial:
                return preset
        return Arena(*shape)

    @property
    def features(self) -> Feature:
        """Feature bits advertised by the controller (empty on old firmware)."""
        return self.info.features

    def supports(self, requirement: Requirement) -> bool:
        """True if the controller advertises a capability, firmware flag or feature.

        A ``FirmwareRecord`` asks for a version of the firmware version
        record, for the few commands that came with one.

        Commands added to the firmware over time are tied to a
        [`Feature`][arena_interface.protocol.Feature] bit. The library checks
        the bit before it sends such a command, because a controller shows an
        error glyph and ends the display when it gets a command it lacks.

        Example:
            >>> from arena_interface import Feature
            >>> with Device.open(simulate=True) as dev:
            ...     dev.supports(Feature.PANEL_RAW)
            False
        """
        if isinstance(requirement, FirmwareRecord):
            firmware = self.firmware  # read once: a reconnect may replace it
            return firmware is not None and firmware.version >= requirement.version
        if isinstance(requirement, Capability):
            return requirement in self.capabilities
        if isinstance(requirement, Feature):
            return requirement in self.features
        return requirement in self.firmware_flags

    # -- display ----------------------------------------------------------

    def all_off(self) -> None:
        """Blank the arena and stop any display."""
        self._send(m.all_off())

    def all_on(self, brightness_range: int | None = None) -> None:
        """Light every pixel.

        Args:
            brightness_range: Brightness range 0-6 (0 = full brightness, each
                step halves it). The controller keeps it as its all-on range.
                None leaves that range as it is: 2 (one quarter) after the
                controller starts.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     dev.all_on(6)  # the dimmest
        """
        self._send(m.all_on(brightness_range))

    def stop(self) -> None:
        """Stop: the arena goes dark and every output goes off.

        Analog Out goes to 0 V and its lookup table is dropped, and the
        digital outputs you set go low. ``all_off()``, the end of a timed
        trial and ``close()`` blank the arena only and leave the outputs as
        they are.

        Firmware without the brightness range (``Feature.RANGE``) blanks the
        arena and leaves the outputs: check ``supports(Feature.RANGE)``
        before you rely on this.

        A background player (``start_frames``, ``start_images``) sends
        its next frame after this call and so undoes it: stop the player
        first.

        After a timeout, the library first asks the controller a question
        of its own and sends nothing until that is answered. This command
        is the exception: when that answer does not come (or did not come
        to an earlier command), it is sent all the same, for a controller
        that is only busy, or one whose replies do not arrive. It then
        counts as done only when a reply comes that can be no other
        command's.

        Raises:
            CommandError: The arena is dark, but Analog Out did not answer
                and may still hold its voltage.
            DeviceTimeout: No reply came, or one that may be the reply to
                an earlier stop. The message says whether the command was
                sent: the outputs are then not known to be off.
        """
        req = m.stop_display()
        with self._lock:
            link = self._transport
            held: DeviceTimeout | None = None
            if not (link.is_open and link.marker_unanswered):
                try:
                    self._send(req)
                    return
                except DeviceTimeout as exc:
                    if not (link.is_open and link.marker_unanswered):
                        raise
                    held = exc
            # The stop is held back until the controller answers, and it
            # does not. The commands so far were whole, so this one is too.
            doubt = link.reply_pending(req.opcode)
            why = f"{self._port_name} did not answer after a timeout"
            try:
                reply = link.request(
                    req.frame, expect=req.opcode, timeout=CLOSE_TIMEOUT, settle=False
                )
            except DeviceTimeout as exc:
                raise DeviceTimeout(
                    f"{why}; the stop was sent all the same, and no reply came"
                ) from (held or exc)
            if doubt:
                # Before the status is looked at: a failure in this reply
                # may be an earlier stop's too.
                raise DeviceTimeout(
                    f"{why}; the stop was sent all the same. A reply came, which "
                    "may be the one to an earlier stop: the outputs are not "
                    "known to be off"
                ) from held
            m.check(reply)

    def start_trial(
        self,
        pattern: int | str,
        mode: TrialMode = TrialMode.OPEN_LOOP,
        *,
        frame_rate: int = 0,
        initial_frame: int = 0,
        gain: int = 0,
        duration: float = 0.0,
        brightness_range: int | None = None,
    ) -> None:
        """Start displaying an SD-card pattern.

        Args:
            pattern: The SD-card pattern: its file name (``.pat`` optional,
                case ignored) or its id, its number in the alphabetical list
                of file names starting at 1 (see ``device.patterns``). Ids
                change when patterns are added, renamed or deleted; names do
                not.
            mode: Open loop (auto-advance), show frame (you choose the frame)
                or closed loop (frame rate follows Analog In 1).
            frame_rate: Frames per second in open loop; negative plays backwards.
            initial_frame: Frame to start on (the first frame is 0).
            gain: Closed-loop gain in tenths of frames per second per volt.
            duration: Seconds until the controller stops by itself; 0 = never.
            brightness_range: Brightness range 0-6 (0 = full brightness, each
                step halves it) for this trial, or None for the ranges stored
                in the pattern.

        Raises:
            KeyError: If no pattern has that name.
            CommandError: If the pattern cannot be loaded (the arena shows an
                error code briefly and goes dark). A pattern file written
                before the brightness range stores a duty: it is refused
                unless the trial names a range.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     dev.start_trial("demo_gs2", frame_rate=30)  # demo_gs2.pat
            ...     dev.start_trial(1, frame_rate=30)  # the first pattern
        """
        with self._lock:
            # Checks the arguments and the firmware before anything is sent,
            # and with the lock: a reconnect cannot come in between.
            self._gate(
                m.trial_params(
                    mode,
                    1,
                    frame_rate=frame_rate,
                    initial_frame=initial_frame,
                    gain=gain,
                    duration=duration,
                    brightness_range=brightness_range,
                )
            )
            pattern_id = self._pattern_id(pattern)
            self._frame_count = None
            self._send(
                m.trial_params(
                    mode,
                    pattern_id,
                    frame_rate=frame_rate,
                    initial_frame=initial_frame,
                    gain=gain,
                    duration=duration,
                    brightness_range=brightness_range,
                )
            )
            self._frame_count = self.frame_position.frame_count

    def show_pattern(self, pattern: int | str) -> None:
        """Load a pattern and show its first frame, without advancing.

        Args:
            pattern: File name (``.pat`` optional, case ignored) or id (the
                first pattern is 1), as for ``start_trial``.

        Raises:
            KeyError: If no pattern has that name.
        """
        with self._lock:
            pattern_id = self._pattern_id(pattern)
            self._frame_count = None
            self._send(m.set_pattern_id(pattern_id))
            self._frame_count = self.frame_position.frame_count

    def _pattern_id(self, pattern: int | str) -> int:
        """The id (first pattern = 1) of a pattern given by id or file name."""
        return self.patterns._id(pattern)

    def show_frame(self, index: int) -> None:
        """Show one frame of the loaded pattern (the first frame is 0).

        Raises:
            ValueError: If no pattern is loaded, or the index is beyond the
                loaded pattern (checked locally, because the controller
                would show its error pattern).
        """
        with self._lock:
            count = self._open_frames()
            if not count:
                raise ValueError(
                    "no pattern is loaded; call show_pattern() or start_trial()"
                )
            if not 0 <= index < count:
                raise ValueError(f"frame index must be 0..{count - 1}, got {index}")
            self._send(m.set_frame_position(index))

    def _open_frames(self) -> int:
        """Frames of the pattern that is open, 0 if none is. Call with the lock."""
        count = self._frame_count
        if count is None:  # not opened through this object: ask
            if (
                self.supports(Capability.HEALTH)
                and not self.diagnostics.health().pattern_open
            ):
                # GET_FRAME_POSITION would still give the frame count of a
                # pattern that was closed.
                return 0
            count = self.frame_position.frame_count
            self._frame_count = count or None
        return count

    @property
    def frame_position(self) -> FramePosition:
        """Current frame index and frame count of the loaded pattern."""
        return m.decode_frame_position(self._send(m.get_frame_position()).payload)

    def stream_frame(self, payload: bytes) -> None:
        """Display a frame sent from the host.

        Args:
            payload: One frame: ``"FR"``, a frame index (u16) and one panel
                block per panel. Its size selects GS2 or GS16. The last byte
                of every block is its brightness range (0-6).

        Raises:
            ValueError: If the size does not match the arena.
        """
        with self._lock:  # the arena must not change between check and send
            panels = self.panel_count
            if panels is not None:
                sizes = {stream_frame_size(panels, g) for g in GrayLevel}
                if len(payload) not in sizes:
                    raise ValueError(
                        f"a frame for {panels} panels is {sorted(sizes)} bytes, "
                        f"got {len(payload)}"
                    )
            self._send(m.stream_frame(payload))

    def stream_image(
        self,
        image: Any,
        *,
        gray_level: GrayLevel = GrayLevel.GS16,
        origin: Origin = "upper",
        brightness_range: int = DEFAULT_BRIGHTNESS_RANGE,
        arena: Arena | None = None,
    ) -> None:
        """Display one image sent from the host.

        Args:
            image: Pixel rows (nested lists or a 2-D numpy array) covering the
                whole arena: 0/1 for GS2, 0-15 for GS16.
            gray_level: GS2 or GS16.
            origin: ``"upper"`` if row 0 is the top of the arena, ``"lower"``
                if it is the bottom.
            brightness_range: Brightness range 0-6 (0 = full brightness, each
                step halves it).
            arena: The rig's arena, if it differs from the controller's grid;
                the image is then fitted to the grid. If omitted, the image
                size gives the arena.

        Raises:
            ValueError: If the image does not match or fit the controller's grid.
        """
        frame = Pattern.from_frames(
            [image],
            gray_level=gray_level,
            arena=arena,
            origin=origin,
            brightness_range=brightness_range,
        )
        with self._lock:  # the arena must not change between fit and send
            shape = self.arena_shape
            if shape is not None:
                frame = frame.fit_to(*shape)
            elif frame.arena.panel_count != 20:
                raise ValueError(
                    "this firmware does not report its panel grid; pass arena_shape "
                    "to Device.open() to stream images that are not 20 panels"
                )
            self._send(m.stream_frame(frame.stream_payload(0)))

    def show_panel_frame(
        self, index: int, brightness_range: int = DEFAULT_BRIGHTNESS_RANGE
    ) -> None:
        """Show a frame stored in the panels' own memory (PSRAM).

        Args:
            index: Frame number in the panels' memory.
            brightness_range: Brightness range 0-6 (0 = full brightness, each
                step halves it).
        """
        self._send(m.display_psram_index(index, brightness_range))

    @property
    def refresh_rate(self) -> int:
        """Rate (Hz) at which the current frame is re-sent to the panels.

        The operating mode sets it (400 Hz). A rate set here stays in force
        until the controller restarts or an operating mode is set, and the
        operating mode then reads None (custom). The controller takes only a
        rate that divides its send clock (8000 Hz) and leaves one clock tick
        per pair of panels: 400, 500, 800 on a 20-panel arena, not 300 or 450.

        Raises:
            CommandError: If the controller refuses the rate.
        """
        return m.decode_u16(self._send(m.get_refresh_rate()).payload)

    @refresh_rate.setter
    def refresh_rate(self, hz: int) -> None:
        self._send(m.set_refresh_rate(hz))

    @property
    def operating_mode(self) -> OperatingMode | None:
        """How the arena runs: ``OperatingMode.STANDARD`` or ``TWO_PHOTON``.

        One mode sets how the panels present a frame, the refresh rate and
        what an error does, together. Set it while the display is stopped
        (after ``stop()`` or ``all_off()``); the controller refuses it during
        a display, so the mode never changes under a run. It stays in force
        until the controller restarts, which selects ``STANDARD``.

        Reads None when the settings no longer match the selected mode,
        because [`refresh_rate`][arena_interface.device.Device.refresh_rate]
        was set to another rate afterwards. Setting a mode again restores its
        settings. ``STANDARD`` has the value 0: compare with ``is None``, not
        by truth.
        [`operating_mode_status`][arena_interface.device.Device.operating_mode_status]
        gives the details.

        Raises:
            UnsupportedCommand: If the firmware has no operating modes
                (``Feature.MODES``).
            CommandError: If a display is running.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     dev.operating_mode = OperatingMode.TWO_PHOTON
            ...     dev.operating_mode.name
            'TWO_PHOTON'
        """
        return self.operating_mode_status().mode

    @operating_mode.setter
    def operating_mode(self, mode: OperatingMode) -> None:
        req = m.set_operating_mode(mode)
        wanted = OperatingMode(mode)
        status = m.decode_operating_mode(self._send(req).payload)
        if status.mode is not wanted or status.selected is not wanted:
            now = "custom" if status.mode is None else status.mode.name
            raise ProtocolError(
                f"asked for operating mode {wanted.name}; the controller reports "
                f"{now} in force and {status.selected.name} selected"
            )

    @property
    def panel_display_mode(self) -> NoReturn:
        """Removed: the operating mode chooses how the panels present a frame.

        Use [`operating_mode`][arena_interface.device.Device.operating_mode];
        ``operating_mode_status().panel_display_mode`` reports the panel
        display mode in force. Reading or setting this raises, so that a
        script written for the old setting does not run on as if it had
        been applied.

        Raises:
            AttributeError: Always.
        """
        raise AttributeError(_PANEL_DISPLAY_MODE_REMOVED)

    @panel_display_mode.setter
    def panel_display_mode(self, mode: object) -> None:
        raise AttributeError(_PANEL_DISPLAY_MODE_REMOVED)

    def operating_mode_status(self) -> OperatingModeStatus:
        """Read the operating mode and the settings in force.

        Returns:
            The mode, the refresh rate, how the panels present a frame, the
            controller's send clock and more: see
            [`OperatingModeStatus`][arena_interface.messages.OperatingModeStatus].

        Raises:
            UnsupportedCommand: If the firmware has no operating modes.
        """
        return m.decode_operating_mode(self._send(m.get_operating_mode()).payload)

    @property
    def frames_sent(self) -> int:
        """Frames pushed to the panels since boot or the last reset of the counter."""
        return m.decode_u32(self._send(m.get_frames_sent()).payload)

    def reset_frames_sent(self) -> None:
        """Zero the frames-sent counter."""
        self._send(m.reset_frames_sent())

    # -- host-paced playback ---------------------------------------------

    def play_frames(
        self,
        frames: Iterable[int],
        fps: float,
        *,
        pattern: int | str | None = None,
        late: LatePolicy = "skip",
        refresh_rate: int | None = None,
        verify: bool = False,
    ) -> PlaybackReport:
        """Show frames of the loaded SD pattern at a fixed rate, paced by the computer.

        Args:
            frames: Frame numbers (the first frame is 0), in the order to show
                them.
            fps: Frames per second.
            pattern: Load this pattern first (file name or id, as for
                ``show_pattern``); by default the pattern already loaded is
                used.
            late: ``"skip"`` drops frames whose time has passed, keeping the
                schedule; ``"send"`` sends every frame, possibly late.
            refresh_rate: Set the controller's refresh rate first. It stays in
                force until the controller restarts (see ``refresh_rate``).
            verify: Afterwards, read the controller's log to count the frame
                changes actually displayed (needs telemetry); the report's
                ``displayed`` then equals ``changes`` if none was lost.

        Returns:
            What happened: a
            [`PlaybackReport`][arena_interface.playback.PlaybackReport].

        Raises:
            ValueError: If no pattern is loaded or an index is out of range.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     report = dev.play_frames(range(16), fps=100, pattern=1)
            >>> report.sent
            16
        """
        job = self._frames_job(frames, fps, pattern, late, refresh_rate, verify)
        return job[0](threading.Event(), None)

    def start_frames(
        self,
        frames: Iterable[int],
        fps: float,
        *,
        pattern: int | str | None = None,
        late: LatePolicy = "skip",
        refresh_rate: int | None = None,
        verify: bool = False,
    ) -> Playback:
        """Like ``play_frames``, but in a background thread.

        Returns:
            A running [`Playback`][arena_interface.playback.Playback]; call
            ``wait()`` for the report or ``stop()`` to end early.
        """
        run, total = self._frames_job(frames, fps, pattern, late, refresh_rate, verify)
        return Playback(run, total)

    def play_images(
        self,
        images: Pattern | Sequence[Any],
        fps: float,
        *,
        gray_level: GrayLevel = GrayLevel.GS16,
        origin: Origin = "upper",
        arena: Arena | None = None,
        brightness_range: int = DEFAULT_BRIGHTNESS_RANGE,
        late: LatePolicy = "skip",
        refresh_rate: int | None = None,
    ) -> PlaybackReport:
        """Stream images to the arena at a fixed rate, paced by the computer.

        All frames are encoded before playback starts, so encoding does not
        affect the timing. The first frame is sent once while preparing, to
        put the controller in the right refresh rate for the gray level.

        Args:
            images: A [`Pattern`][arena_interface.pattern.Pattern], or images
                as for ``Pattern.from_frames`` (nested lists or numpy arrays).
            fps: Frames per second.
            gray_level: GS2 or GS16 (ignored for a ``Pattern``).
            origin: ``"upper"`` or ``"lower"`` (ignored for a ``Pattern``).
            arena: The rig's arena, if the images are drawn for a rig other
                than the controller's grid (ignored for a ``Pattern``).
            brightness_range: Brightness range 0-6 (0 = full brightness, each
                step halves it; ignored for a ``Pattern``).
            late: ``"skip"`` or ``"send"``, as for ``play_frames``.
            refresh_rate: Set the controller's refresh rate first.

        Returns:
            What happened: a
            [`PlaybackReport`][arena_interface.playback.PlaybackReport].
        """
        job = self._images_job(
            images,
            fps,
            gray_level,
            origin,
            arena,
            brightness_range,
            late,
            refresh_rate,
        )
        return job[0](threading.Event(), None)

    def start_images(
        self,
        images: Pattern | Sequence[Any],
        fps: float,
        *,
        gray_level: GrayLevel = GrayLevel.GS16,
        origin: Origin = "upper",
        arena: Arena | None = None,
        brightness_range: int = DEFAULT_BRIGHTNESS_RANGE,
        late: LatePolicy = "skip",
        refresh_rate: int | None = None,
    ) -> Playback:
        """Like ``play_images``, but in a background thread.

        Returns:
            A running [`Playback`][arena_interface.playback.Playback].
        """
        run, total = self._images_job(
            images,
            fps,
            gray_level,
            origin,
            arena,
            brightness_range,
            late,
            refresh_rate,
        )
        return Playback(run, total)

    def pace(
        self,
        rate_hz: float,
        *,
        duration: float | None = None,
        count: int | None = None,
        late: LatePolicy = "skip",
        refresh_rate: int | None = None,
    ) -> Pacer:
        """A fixed-rate clock for live (closed-loop) playback.

        Iterate over it and send one frame per tick, chosen as you go:

        ```python
        pacer = dev.pace(200, duration=10)
        for tick in pacer:
            dev.show_frame(choose_frame())
        print(pacer.report)
        ```

        Args:
            rate_hz: Ticks per second.
            duration: Stop after this many seconds (None: until you break).
            count: Stop after this many ticks.
            late: ``"skip"`` jumps over ticks whose time has passed (the next
                tick says how many); ``"send"`` delivers every tick, late.
            refresh_rate: Set the controller's refresh rate first.

        Returns:
            An iterable [`Pacer`][arena_interface.playback.Pacer].
        """
        if refresh_rate is not None:
            self.refresh_rate = refresh_rate
        current = self.refresh_rate
        self._warn_fps(rate_hz, current)
        return Pacer(
            rate_hz, duration=duration, count=count, late=late, refresh_rate=current
        )

    def _frames_job(
        self,
        frames: Iterable[int],
        fps: float,
        pattern: int | str | None,
        late: LatePolicy,
        refresh_rate: int | None,
        verify: bool,
    ) -> tuple[
        Callable[[threading.Event, Callable[[int], None] | None], PlaybackReport], int
    ]:
        """Validate and prepare frame playback; return (runner, frame count)."""
        Pacer(fps, late=late)  # validates fps and late
        if refresh_rate is not None:
            self._check_refresh_rate(refresh_rate)  # before a pattern is shown
        if pattern is not None:
            self.show_pattern(pattern)
        with self._lock:
            count = self._open_frames()
        if not count:
            raise ValueError(
                "no pattern is loaded; pass pattern= or call show_pattern()"
            )
        sequence = list(frames)
        bad = [i for i in sequence if not isinstance(i, int) or not 0 <= i < count]
        if bad:
            raise ValueError(f"frame indices must be 0..{count - 1}; got {bad[:5]}")
        if verify:
            self._gate(m.get_telemetry_block())
            # The check reads the telemetry log for itself, at the start and
            # at the end of the run, and drops what is not a frame record.
            if self.supports(Feature.AI_SAMPLER) and self.io.analog_in_config().log_hz:
                raise DeviceError(
                    "the analog inputs are being logged: a playback with "
                    "verify=True would read their samples and drop them. Switch "
                    "the logging off, or play with verify=False and count the "
                    "frame records of the telemetry yourself"
                )
        if refresh_rate is not None:
            self.refresh_rate = refresh_rate
        refresh = self.refresh_rate
        self._warn_fps(fps, refresh)
        requests = [m.set_frame_position(i) for i in sequence]

        def run(
            stop: threading.Event, progress: Callable[[int], None] | None
        ) -> PlaybackReport:
            if verify:
                showing = self.frame_position.index
                self.telemetry.drain()
            schedule, sent = run_sequence(
                len(requests),
                lambda k: self._send(requests[k]),
                fps,
                late,
                stop,
                progress,
            )
            extra: dict[str, Any] = {"refresh_rate": refresh}
            if verify:
                shown = [
                    e.record
                    for e in self.telemetry.drain()
                    if isinstance(e.record, FrameRecord)
                ]
                sent_frames = sequence[:sent] if not schedule.skipped else None
                if sent_frames is not None:
                    previous = [showing, *sent_frames[:-1]]
                    extra["changes"] = sum(
                        a != b for a, b in zip(previous, sent_frames, strict=True)
                    )
                extra["displayed"] = len(shown)
                extra["superseded"] = sum(f.superseded for f in shown)
            return schedule.report(sent, **extra)

        return run, len(requests)

    def _images_job(
        self,
        images: Pattern | Sequence[Any],
        fps: float,
        gray_level: GrayLevel,
        origin: Origin,
        arena: Arena | None,
        brightness_range: int,
        late: LatePolicy,
        refresh_rate: int | None,
    ) -> tuple[
        Callable[[threading.Event, Callable[[int], None] | None], PlaybackReport], int
    ]:
        """Validate, encode and prepare image playback; return (runner, frame count)."""
        Pacer(fps, late=late)  # validates fps and late
        # Before the refresh rate is touched: stream frames carry a range.
        self._require(Feature.RANGE, "STREAM_FRAME")
        if refresh_rate is not None:
            self._check_refresh_rate(refresh_rate)
        pattern = (
            images
            if isinstance(images, Pattern)
            else Pattern.from_frames(
                images,
                gray_level=gray_level,
                arena=arena,
                origin=origin,
                brightness_range=brightness_range,
            )
        )
        shape = self.arena_shape
        if shape is not None:
            pattern = pattern.fit_to(*shape)
        elif pattern.arena.panel_count != 20:
            raise ValueError(
                "this firmware does not report its panel grid; pass arena_shape to "
                "Device.open() to stream images that are not 20 panels"
            )
        requests = [
            m.stream_frame(pattern.stream_payload(i)) for i in range(len(pattern))
        ]
        with self._lock:
            # The frames were made for the controller as it was above. With
            # the lock, check that it still is that one (a reconnect in
            # another thread may have found other firmware) before the first
            # thing is sent.
            self._require(Feature.RANGE, "STREAM_FRAME")
            if self.arena_shape != shape:
                raise DeviceError(
                    f"the arena changed from {shape} to {self.arena_shape} "
                    "while the images were prepared: nothing was sent"
                )
            if refresh_rate is not None:
                self.refresh_rate = refresh_rate
            # The first frame, sent here: a refusal is raised now, and not
            # later in a background thread.
            self._send(requests[0])
            refresh = self.refresh_rate
        self._warn_fps(fps, refresh)

        def run(
            stop: threading.Event, progress: Callable[[int], None] | None
        ) -> PlaybackReport:
            schedule, sent = run_sequence(
                len(requests),
                lambda k: self._send(requests[k]),
                fps,
                late,
                stop,
                progress,
            )
            return schedule.report(sent, refresh_rate=refresh)

        return run, len(requests)

    def _check_refresh_rate(self, hz: int) -> None:
        """Refuse a refresh rate the controller would refuse, before anything is sent.

        Playback shows a pattern or a frame before it sets the rate; a rate
        refused only then would leave that on the arena.

        Raises:
            ValueError: If the rate does not divide the controller's send
                clock or leaves less than one tick per pair of panels.
        """
        m.set_refresh_rate(hz)  # the range of the value
        if not self.supports(Feature.MODES):
            return  # firmware without the send clock: it takes any rate
        status = self.operating_mode_status()
        ticks, rest = divmod(status.metronome_hz, hz)
        if rest or ticks < status.pairs_per_frame:
            raise ValueError(
                f"refresh rate {hz} Hz: the controller takes only a rate that "
                f"divides its {status.metronome_hz} Hz send clock and leaves one "
                f"tick for each of the {status.pairs_per_frame} panel pairs "
                f"(at most {status.metronome_hz // status.pairs_per_frame} Hz)"
            )

    def _warn_fps(self, fps: float, refresh: int) -> None:
        if fps > FPS_REFRESH_MARGIN * refresh:
            warnings.warn(
                f"{fps:g} frames/s is too close to (or above) the controller's refresh "
                f"rate of {refresh} Hz: frames can be replaced before they are "
                "displayed. Lower fps or raise refresh_rate.",
                PerformanceWarning,
                stacklevel=4,
            )

    # -- periodic reads ---------------------------------------------------

    def sample(
        self,
        read: Callable[[], _T],
        rate_hz: float,
        *,
        duration: float | None = None,
        count: int | None = None,
    ) -> Sampler[_T]:
        """Call ``read`` at a fixed rate and yield timestamped results.

        Args:
            read: Any function without arguments, typically a read method such
                as ``device.io.read_analog_in`` or ``lambda: device.frame_position``.
            rate_hz: Readings per second. Each reading is one USB round trip
                (about 1 ms), so a few hundred Hz is the practical limit.
            duration: Stop after this many seconds.
            count: Stop after this many samples.

        Returns:
            An iterable [`Sampler`][arena_interface.streaming.Sampler]; its
            ``skipped`` attribute counts readings dropped because one was late.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     samples = list(dev.sample(dev.io.read_digital, 50, count=3))
            >>> len(samples)
            3
        """
        return Sampler(read, rate_hz, duration, count)

    # -- plumbing ---------------------------------------------------------

    def _gate(self, req: Request) -> None:
        """Refuse a request the firmware does not advertise, before any effect.

        ``_send`` checks every request. A method with several steps calls this
        first with the request that needs the most, so that a refusal leaves
        the controller and this object as they were.
        """
        if req.requires is not None:
            self._require(req.requires, req.opcode.name)

    def _require(self, requirement: Requirement, command: str) -> None:
        if not self.supports(requirement):
            raise UnsupportedCommand(
                f"{command} needs {_describe(requirement)}, which this "
                f"firmware ({self.firmware_version}) does not advertise"
            )

    def _send(self, req: Request, *, check: bool = True) -> Response:
        with self._lock:
            # Checked under the lock: a reconnect in another thread may have
            # changed what the firmware advertises.
            self._gate(req)
            if not self._transport.is_open:
                raise DeviceDisconnected(f"{self._port_name} is closed")
            self._settle_rows(req.opcode)
            if req.exchange is m.Exchange.BULK_WRITE:
                reply = self._transport.request_bulk_write(
                    req.frame, req.data, expect=req.opcode, timeout=req.timeout
                )
            else:
                reply = self._transport.request(
                    req.frame, expect=req.opcode, timeout=req.timeout
                )
        return m.check(reply) if check else reply

    def _bulk_read(self, req: Request) -> bytes:
        with self._lock:
            self._gate(req)
            self._settle_rows(req.opcode)
            header, data = self._transport.request_bulk_read(
                req.frame, expect=req.opcode, timeout=req.timeout
            )
        m.check(header)
        return data


def _set_markers(link: Transport, reports_version: bool) -> None:
    """Give ``link`` the marker requests for the firmware behind it.

    A transport whose marker was set to None is left alone: switched off by
    hand.
    """
    if link.marker is None:
        return
    if reports_version:
        link.marker, link.marker_alt = _MARKER_VERSION, _MARKER_HEALTH
    else:
        # GET_CONTROLLER_INFO is the one read every build has.
        link.marker, link.marker_alt = _MARKER, None


def _raw_frame_opcode(frame: bytes) -> int:
    """The opcode a whole request frame is answered with, for ``send_raw``.

    Raises:
        ValueError: If the bytes are not one whole request with one reply.
    """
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
            "or 0x32 (stream frame); renames and uploads go through patterns"
        )
    if len(frame) != first + 1:
        raise ValueError(
            f"length byte says {first} bytes follow, {len(frame) - 1} do; the "
            "controller would take the next command as the missing part"
        )
    opcode = frame[1]
    if opcode in (Opcode.GET_PATTERN_FILE, Opcode.GET_SD_ARCHIVE):
        raise ValueError(
            f"0x{opcode:02x} is answered with raw bytes after the reply; use "
            "patterns.download() or patterns.archive()"
        )
    return opcode


def _hello(link: Transport, timeout: float) -> Response:
    """Ask for the controller info, first clearing junk the controller may hold.

    A command that was cut off (a write that failed halfway, a program that
    was stopped) stays with the controller for 250 ms after its last byte.
    In that time the controller would take our request as the rest of that
    command: as the last values of a command that stores something, if it
    was one. So nothing is sent for ``CONNECT_QUIET`` seconds first; a
    controller whose main loop runs has dropped such a command by then.
    This lowers the risk and proves nothing: a controller that is busy for
    longer (a step of a panel sweep can take 3.4 s) reads our bytes before
    it looks at the time, and an upload that was cut off takes the next
    bytes as the rest of its file. A reply to a command we did not send is
    logged as a stale response.

    Bytes the controller receives after that and before our request (for
    example its own start-up text echoed back by the computer's serial
    driver) can still leave it holding the start of a command; it then
    takes our request as the rest of that command and does not answer.
    Sending the
    request again a few more times completes the stray command (which the
    controller answers or rejects; the reply is discarded) and gets ours
    answered. Leftover bytes of these requests are harmless: each is either a
    whole GET_CONTROLLER_INFO or a lone byte the controller discards.

    Raises:
        DeviceTimeout: If the controller answers none of the tries.
    """
    req = m.get_controller_info()
    time.sleep(CONNECT_QUIET)
    link.discard_input()
    try:
        return link.request(req.frame, expect=req.opcode, timeout=timeout)
    except DeviceTimeout:
        pass
    _log.info(
        "no answer from %s; resending to clear stray input it may be holding",
        link.name,
    )
    for extra in range(1, RESYNC_TRIES + 1):
        try:
            # settle=False: the tries follow each other at once; an answer to
            # an earlier try is as good as one to this try.
            reply = link.request(
                req.frame, expect=req.opcode, timeout=RESYNC_TIMEOUT, settle=False
            )
        except DeviceTimeout:
            continue
        link.resync()  # late answers to earlier tries
        _log.info("%s answered after %d extra request(s)", link.name, extra)
        return reply
    raise DeviceTimeout(
        f"no response to 0x{req.opcode:02x} from {link.name} ({RESYNC_TRIES + 1} tries)"
    )


def _is_controller(port: PortInfo) -> bool:
    try:
        with Transport.open(port.device) as link:
            reply = _hello(link, PROBE_TIMEOUT)
            info = m.decode_controller_info(m.check(reply).payload)
    except DeviceError as exc:
        _log.debug("probe of %s failed: %s", port.device, exc)
        return False
    return Capability.G6_MODE in info.capabilities


# -- feature groups ----------------------------------------------------------


@dataclass(frozen=True)
class PatternEntry:
    """A pattern on the SD card.

    Attributes:
        pattern_id: Number in the alphabetical list of patterns, starting
            at 1 (it changes when patterns are added, renamed or deleted).
        name: File name.
    """

    pattern_id: int
    name: str


class PatternLibrary:
    """Patterns stored on the controller's SD card (``device.patterns``).

    Patterns are addressed by an id: their number in the alphabetical list
    of file names, starting at 1 for the first. Uploading, renaming and
    deleting re-sort the list, so ids can change; the methods that change the
    library return the new id.

    Downloading, uploading, formatting and archiving need the display to be
    off (call ``device.stop()`` first); otherwise the controller refuses with a
    [`CommandError`][arena_interface.errors.CommandError].

    Looking a pattern up by name reads every name from the card, one request
    per pattern. Turn on [`cache`][arena_interface.device.PatternLibrary.cache]
    to keep the names instead.
    """

    def __init__(self, device: Device) -> None:
        """Bind to a device."""
        self._dev = device
        self._names: list[str] | None = None  # cached names in id order

    @property
    def cache(self) -> bool:
        """Keep the pattern names, so name lookups are fast (default off).

        Setting it to True reads the names from the card at once; setting it
        to False drops them, and every lookup reads the card again.

        While it is on:

        * a name lookup (``find`` and the ``pattern`` argument of
          ``start_trial`` and friends) takes one request instead of one per
          pattern on the card: the card's name at the cached id is checked,
          so a stale cache never selects the wrong pattern. If the check
          fails, or the name is not cached, the names are read again before
          giving up;
        * ``upload``, ``rename``, ``delete`` and ``format_card`` re-read the
          names, as does ``Device.reconnect``;
        * listing the patterns (``len``, iteration, ``entries``) still reads
          the card.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     dev.patterns.cache = True       # reads the names now
            ...     dev.start_trial("demo_gs2", frame_rate=30)
        """
        return self._names is not None

    @cache.setter
    def cache(self, enabled: bool) -> None:
        with self._dev._lock:
            if not enabled:
                self._names = None
            elif self._names is None:
                self._names = self._read_names()

    def refresh(self) -> None:
        """Re-read the cached names from the card (nothing to do if the cache is off).

        Only needed if the card was changed by something other than this
        ``Device`` and you want the next lookup to skip the check.
        """
        with self._dev._lock:
            if self._names is not None:
                self._names = self._read_names()

    def _read_names(self) -> list[str]:
        return [entry.name for entry in self.entries()]

    def _forget_names(self) -> None:
        """Empty the cache (if on), so the next lookup reads the card."""
        if self._names is not None:
            self._names = []

    def __len__(self) -> int:
        """Number of patterns on the card."""
        return m.decode_u16(self._dev._send(m.get_file_count()).payload)

    def __iter__(self) -> Iterator[PatternEntry]:
        """Iterate over a snapshot of the patterns, in id order."""
        return iter(self.entries())

    def entries(self) -> list[PatternEntry]:
        """All patterns, in id order."""
        with self._dev._lock:
            return [PatternEntry(i, self.name(i)) for i in range(1, len(self) + 1)]

    def name(self, pattern: int | str) -> str:
        """File name of a pattern, as stored on the card.

        Args:
            pattern: Id, or a name to look up (``.pat`` optional, case
                ignored): ``name("grating")`` gives e.g. ``"Grating.pat"``.

        Raises:
            KeyError: If no pattern has that name.
        """
        return m.decode_pattern_filename(
            self._dev._send(m.get_pattern_filename(self._id(pattern))).payload
        )

    def _id(self, pattern: int | str) -> int:
        """The id of a pattern given by id or file name (KeyError if unknown)."""
        if not isinstance(pattern, str):
            return pattern
        found = self.find(pattern)
        if found is None:
            names = [e.name for e in self.entries()]
            shown = ", ".join(names[:20]) + (", ..." if len(names) > 20 else "")
            raise KeyError(
                f"no pattern named {pattern!r} on the SD card"
                + (f"; patterns: {shown}" if names else " (it has no patterns)")
            )
        return found

    def find(self, name: str) -> int | None:
        """Id of the pattern with this file name, or None.

        The match ignores case (as the SD card's file system does), and the
        ``.pat`` extension may be left out: ``"Grating"`` finds
        ``grating.pat``. Each call reads the names from the controller, one
        request per pattern.
        """
        wanted = name.strip().lower()
        if not wanted.endswith(".pat"):
            wanted += ".pat"
        with self._dev._lock:
            if self._names is None:
                return _index_of(wanted, self._read_names())
            found = _index_of(wanted, self._names)
            if found is not None and self._name_is(found, wanted):
                return found
            self._names = self._read_names()  # stale or missing: read again
            return _index_of(wanted, self._names)

    def _name_is(self, pattern_id: int, wanted: str) -> bool:
        """Whether the card's pattern ``pattern_id`` has this (lower-case) name."""
        try:
            return self.name(pattern_id).lower() == wanted
        except CommandError:  # the id is past the end of the list
            return False

    def info(self, pattern: int | str) -> PatternInfo:
        """Header metadata of a pattern (works while the display is running).

        Args:
            pattern: File name (``.pat`` optional, case ignored) or id.

        Raises:
            KeyError: If no pattern has that name.
        """
        with self._dev._lock:
            return m.decode_pattern_info(
                self._dev._send(m.get_pattern_info(self._id(pattern))).payload
            )

    def download(self, pattern: int | str, *, blocks: bool = False) -> bytes:
        """Contents of a pattern file.

        Args:
            pattern: File name (``.pat`` optional, case ignored) or id.
            blocks: Read the file as a series of small replies
                (GET_PATTERN_BLOCK, ``Feature.PATTERN_BLOCK_READ``) instead
                of one stream. Slower (one request for every 184 bytes, with
                the device held for the whole read); for a serial link that
                loses bytes of a long stream.

        Raises:
            KeyError: If no pattern has that name.
            ProtocolError: With ``blocks``: the card's files changed while
                the file was read. A pattern given by name is looked up and
                read again a few times first; one given by id is not, since
                the id may name another file by then.
        """
        with self._dev._lock:
            if not blocks:
                return self._dev._bulk_read(m.get_pattern_file(self._id(pattern)))
            self._dev._gate(m.get_pattern_block(1, 0))  # before any request
            if not isinstance(pattern, str):
                if not 1 <= pattern < MANIFEST_BIN_INDEX:
                    raise ValueError(f"pattern ids are 1 to 65279, got {pattern}")
                data = self._read_blocks_once(pattern)
                if data is None:
                    raise ProtocolError(
                        f"the card's files changed while pattern {pattern} was "
                        "read in blocks: the id may name another file now"
                    )
                return data
            wanted = pattern.strip().lower()
            if not wanted.endswith(".pat"):
                wanted += ".pat"
            for _ in range(BLOCK_READ_TRIES):
                pattern_id = self._id(pattern)
                data = self._read_blocks_once(pattern_id)
                # The id is a position in the list of names: the bytes are
                # this file's only if the list did not change during the
                # read and the id still has the name afterwards.
                if data is not None and self._name_is(pattern_id, wanted):
                    return data
                self._forget_names()
            raise ProtocolError(
                f"the card's files changed while {pattern!r} was read in blocks"
            )

    def manifest(self, *, text: bool = False) -> bytes:
        """The card's manifest file: what the web tools wrote about the patterns.

        Read in blocks (``Feature.PATTERN_BLOCK_READ``), again if the card's
        files change meanwhile. The display must be off.

        Args:
            text: Read ``MANIFEST.txt`` instead of ``MANIFEST.bin``.

        Raises:
            CommandError: The file is not on the card
                (``ErrorCode.SD_FILE_ERROR``), or there is no card.
            ProtocolError: The card's files changed every time it was read.
        """
        index = MANIFEST_TXT_INDEX if text else MANIFEST_BIN_INDEX
        with self._dev._lock:  # another command would close the file
            for _ in range(BLOCK_READ_TRIES):  # the index always names this file
                data = self._read_blocks_once(index)
                if data is not None:
                    return data
        raise ProtocolError(
            "the card's files changed while the manifest was read in blocks"
        )

    def _read_blocks_once(self, index: int) -> bytes | None:
        """Read one file of the card block by block.

        Every reply names its file, its offset and the number of the card's
        file list. A reply that does not fit the request, or that holds fewer
        bytes than a block of that place in the file, is an error.

        Returns:
            The file, or None if the file list changed between two blocks
            (the bytes may be of two files).
        """
        with self._dev._lock:  # another command would close the file
            data = bytearray()
            first: PatternBlock | None = None
            while True:
                reply = self._dev._send(m.get_pattern_block(index, len(data)))
                block = m.decode_pattern_block(reply.payload)
                if (block.index, block.offset) != (index, len(data)):
                    raise ProtocolError(
                        f"asked for file {index} at offset {len(data)}, got file "
                        f"{block.index} at offset {block.offset}"
                    )
                if first is None:
                    first = block
                elif (block.generation, block.file_size) != (
                    first.generation,
                    first.file_size,
                ):
                    return None
                left = block.file_size - len(data)
                if len(block.data) != min(PATTERN_BLOCK_MAX, left):
                    raise ProtocolError(
                        f"file {index}: {len(block.data)} bytes at offset "
                        f"{len(data)} of {block.file_size}"
                    )
                data += block.data
                if len(data) == block.file_size:
                    return bytes(data)

    def upload(
        self, name: str, data: bytes | Pattern, *, overwrite: bool = False
    ) -> int:
        """Store a pattern on the card.

        Args:
            name: File name, ending in ``.pat`` (1-63 ASCII characters).
            data: A [`Pattern`][arena_interface.pattern.Pattern], or complete
                ``.pat`` file contents. A ``Pattern`` drawn for a rig smaller
                than the controller's grid is fitted to the grid first (see
                [`Pattern.fit_to`][arena_interface.pattern.Pattern.fit_to]).
                Firmware with ``Feature.LARGER_PATTERN`` also takes a
                pattern with the controller's columns and more rows, as it
                is: the controller plays the rows it drives.
            overwrite: Replace an existing pattern with the same name.

        Returns:
            The pattern's id after the upload.

        Raises:
            FileExistsError: If the name exists and ``overwrite`` is False.
            ValueError: If the name is invalid, the pattern does not match
                (or fit) the controller's panel grid, the file is shorter
                than its header says, or the file stores a duty in place of a
                brightness range (an old file) in any of its panels, also
                one of a row the controller does not drive now.
            UnsupportedCommand: If the firmware does not have the brightness
                range (it would play the stored ranges as duties).
        """
        if not name.lower().endswith(".pat"):
            raise ValueError(f"pattern file names must end in .pat, got {name!r}")
        with self._dev._lock:
            # Fitted and checked with the lock: against the controller that
            # then takes the file, not one a reconnect has since replaced.
            if isinstance(data, Pattern):
                shape = self._dev.arena_shape
                grid = (data.arena.rows, data.arena.cols)
                if shape and not self._plays(grid, shape):
                    data = data.fit_to(*shape)
                data = data.to_bytes()
            self._dev._gate(m.set_pattern_file(0, data))
            self._check_file(data)
            # A change to the card can close the pattern that is open.
            self._dev._frame_count = None
            existing = self.find(name)
            if existing is not None:
                if not overwrite:
                    raise FileExistsError(
                        f"pattern {name!r} already exists (id {existing})"
                    )
                self._dev._send(m.set_pattern_file(existing, data))
                return existing
            self._dev._send(m.set_pattern_file(0, data))
            return self.rename(0, name)

    def rename(self, pattern: int | str, name: str) -> int:
        """Rename a pattern and return its new id.

        If the name is taken, the controller adds an ``X001_``-style prefix;
        check [`name`][arena_interface.device.PatternLibrary.name] afterwards.

        Args:
            pattern: The pattern to rename: file name (``.pat`` optional,
                case ignored) or id.
            name: Its new file name, ending in ``.pat``.

        Raises:
            KeyError: If no pattern has the old name.
        """
        with self._dev._lock:
            pattern_id = self._id(pattern)
            self._dev._frame_count = None  # as upload
            new_id = m.decode_u16(
                self._dev._send(m.set_pattern_filename(pattern_id, name)).payload
            )
            self.refresh()
            return new_id

    def delete(self, pattern: int | str) -> None:
        """Delete a pattern; ids of later patterns move down by one.

        Args:
            pattern: File name (``.pat`` optional, case ignored) or id. A name
                is the safer choice: an id can point at a different file
                after the card changes.

        Raises:
            KeyError: If no pattern has that name.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     dev.patterns.delete("demo_gs2")
            ...     print(dev.patterns.find("demo_gs2"), len(dev.patterns))
            None 1
        """
        with self._dev._lock:
            pattern_id = self._id(pattern)
            self._dev._frame_count = None  # as upload
            self._dev._send(m.delete_pattern_file(pattern_id))
            self.refresh()

    def format_card(self) -> None:
        """Erase the whole SD card: patterns, panel firmware and manifests."""
        with self._dev._lock:
            self._dev._frame_count = None  # as upload
            self._dev._send(m.purge_memory())
            self.refresh()

    def archive(self) -> bytes:
        """The SD card contents as a ZIP file."""
        return self._dev._bulk_read(m.get_sd_archive())

    def _check_file(self, data: bytes) -> None:
        """Refuse a pattern file the controller would store but not play."""
        if len(data) < 10 or data[:4] != b"G6PT":
            return  # not a pattern file at all: the controller judges it
        try:
            _lo, largest = stored_brightness_bytes(data)
        except ProtocolError as exc:
            raise ValueError(f"the pattern file is not usable: {exc}") from None
        if largest > RANGE_MAX:
            raise ValueError(
                f"the pattern file stores a duty ({largest}), not a brightness "
                "range (it was written before the range), so the controller "
                "would refuse to play it. Read it with Pattern.from_bytes(data, "
                "brightness_range=...) and upload that"
            )
        shape = self._dev.arena_shape
        if shape is None:
            return
        if not self._plays((data[8], data[9]), shape):
            raise ValueError(
                f"pattern is {data[8]}x{data[9]} panels but the controller drives "
                f"{shape[0]}x{shape[1]}; it would be rejected when played"
            )

    def _plays(self, grid: tuple[int, int], shape: tuple[int, int]) -> bool:
        """Whether the controller plays a pattern of ``grid`` rows and columns.

        Its own grid, or, with ``Feature.LARGER_PATTERN``, its columns and
        more rows (it sends the rows it drives), up to the 48 panels a
        pattern file can hold.
        """
        if grid == shape:
            return True
        return (
            self._dev.supports(Feature.LARGER_PATTERN)
            and grid[1] == shape[1]
            and grid[0] > shape[0]
            and grid[0] * grid[1] <= MAX_PATTERN_PANELS
        )


def _index_of(wanted: str, names: list[str]) -> int | None:
    """Id (position + 1) of a lower-case name in a list of names, or None."""
    for i, name in enumerate(names, start=1):
        if name.lower() == wanted:
            return i
    return None


class IO:
    """Analog and digital BNC connections (``device.io``)."""

    def __init__(self, device: Device) -> None:
        """Bind to a device."""
        self._dev = device
        # An I2C transfer got no reply, or another one's: a reply may still
        # be on its way (see _i2c_settle).
        self._i2c_unsettled = False

    @property
    def _cal_points(self) -> dict[int, dict[int, tuple[AnalogCalSample, int]]]:
        """The calibration points sampled on this connection (kept by the device)."""
        return self._dev._cal_points

    def _forget_cal_points(self, channel: int | None = None) -> None:
        """The held points are no longer known to be the ones sampled here.

        Those of one input, or of all (None, or no such input).
        """
        if channel in self._cal_points:
            self._cal_points[channel].clear()
        else:
            for points in self._cal_points.values():
                points.clear()

    def _cal_ready(self, request: m.Request) -> None:
        """Before a command that changes the calibration (call with the lock).

        The first one on a connection reads the record first: an older
        firmware has the same command with other actions, which store at
        once, and its record has another version, which the read refuses.
        """
        self._dev._require(Capability.AI_CAL, request.opcode.name)
        self._dev._gate(request)
        if self._dev._cal_link is not self._dev._transport:
            self.analog_calibration()
            self._dev._cal_points = {1: {}, 2: {}}
            self._dev._cal_link = self._dev._transport

    @property
    def analog_out(self) -> int:
        """Analog output in millivolts (0-5000), as read back from the DAC.

        Setting it stops any lookup table.
        """
        return m.decode_u16(self._dev._send(m.get_ao_voltage()).payload)

    @analog_out.setter
    def analog_out(self, mv: int) -> None:
        self._dev._send(m.set_ao_voltage(mv))

    def set_analog_out_mode(self, mode: AoMode) -> None:
        """Choose whether the analog output is programmable or tracks the frame."""
        self._dev._send(m.set_ao_mode(mode))

    def load_analog_table(
        self,
        values_mv: list[int] | tuple[int, ...],
        mode: AoLutMode = AoLutMode.FRAME_LOCKED,
        step_hz: int = 0,
    ) -> None:
        """Load and start an analog-output lookup table (1-21 levels)."""
        self._dev._send(m.set_ao_lut(values_mv, mode, step_hz))

    def analog_out_status(self) -> AnalogOutStatus:
        """The analog output's converter: its level, and how it starts."""
        return m.decode_ao_status(self._dev._send(m.get_ao_voltage()).payload)

    def read_analog_in(self) -> AnalogInputs:
        """Read both analog inputs (±10 V).

        The result says whether each reading is calibrated and whether an
        input is at an end of its range.
        """
        return m.decode_analog_in(self._dev._send(m.get_analog_in()).payload)

    def read_analog_in_raw(self) -> AnalogRaw:
        """Read the converter counts of both analog inputs, uncalibrated.

        For checking or taking a calibration: counts of the converter
        that ``read_analog_in`` reads in millivolts. The two are separate
        readings (and the millivolts of a sampling build are filtered), so
        compare them on a steady input.

        Raises:
            UnsupportedCommand: The firmware has no calibration
                (``Capability.AI_CAL``).
            CommandError: The controller has no reading yet (just after its
                start); read again.
        """
        return m.decode_analog_in_raw(self._dev._send(m.get_analog_in_raw()).payload)

    def analog_samples(
        self, first: int | None = None, count: int = ANALOG_SAMPLES_MAX
    ) -> AnalogSamples:
        """Read stored 1 ms samples of the analog inputs and the supply current.

        The controller samples by itself, also while a display runs, and
        keeps the last 4096 samples (about 4 s).

        To read without a gap, ask for ``following`` of the reply before,
        often enough: the samples of 4 s need 158 requests. If the ``first``
        of a reply is later than the number asked for, the samples between
        are lost.

        Args:
            first: Number of the first sample wanted; None for the latest
                ``count`` samples.
            count: Most samples in the reply, 1-26.

        Raises:
            UnsupportedCommand: The firmware does not keep the samples
                (``Feature.MODES``).
        """
        reply = self._dev._send(m.get_analog_samples(first, count))
        return m.decode_analog_samples(reply.payload)

    def analog_calibration(self) -> AnalogCal:
        """The stored calibration of the analog inputs.

        Raises:
            UnsupportedCommand: The firmware has no calibration
                (``Capability.AI_CAL``).
        """
        return m.decode_analog_cal(self._dev._send(m.get_analog_cal()).payload)

    def sample_analog_calibration(
        self, channel: int, point: AnalogCalPoint | int, applied_mv: int
    ) -> AnalogCalSample:
        """Take one point of an analog input's calibration.

        Put a steady, known voltage on the input first. The controller
        reads the input for 200 ms and holds the mean with ``applied_mv``;
        nothing is stored before ``commit_analog_calibration``. A new
        sample of a point replaces the held one. The held points are lost
        when the controller restarts.

        The controller holds one pair of points for each input, whoever
        took them: calibrate from one program and one thread at a time.

        Args:
            channel: Analog In 1 or 2.
            point: Point A or B (``AnalogCalPoint``).
            applied_mv: The voltage on the input now, in millivolts (-10000
                to 10000): what a meter reads, or what Analog Out is set to.

        Returns:
            What the converter read. A large ``sd`` means the voltage was
            not steady.

        Raises:
            UnsupportedCommand: The firmware has no calibration
                (``Capability.AI_CAL``).
            CommandError: A display runs (stop it first), or the input is at
                an end of the converter's range (an open input, or more than
                about 9.5 V). After the second, no point is held for
                ``point``; after either, this object counts none as its own:
                sample again.
        """
        request = m.sample_analog_cal(channel, point, applied_mv)
        asked = (channel, AnalogCalPoint(point))
        with self._dev._lock:
            self._cal_ready(request)
            # The controller drops the held point before it reads the input.
            # A request it refuses before that leaves the point, which this
            # object then no longer counts as its own: sample again.
            self._cal_points[channel].pop(asked[1], None)
            try:
                sample = m.decode_analog_cal_sample(self._dev._send(request).payload)
                if (sample.channel, sample.point) != asked:
                    raise ProtocolError(
                        f"analog calibration sample: asked for channel {channel} "
                        f"point {asked[1].name}, got channel {sample.channel} "
                        f"point {sample.point.name}"
                    )
            except ProtocolError:
                # The reply of an earlier calibration action. The reply to
                # this sample may still come: not for the next command.
                self._dev._drop_late()
                raise
            self._cal_points[channel][asked[1]] = (sample, applied_mv)
        return sample

    def commit_analog_calibration(
        self,
        channel: int,
        *,
        method: AnalogCalMethod | int = AnalogCalMethod.DRIVEN,
        unix_time: int | None = None,
        replace_driven: bool = False,
    ) -> AnalogCal:
        """Check the two held points of an input and store them.

        The controller refuses a pair that is too close together (8 V for
        ``DRIVEN``, 3 V for the Analog Out methods), or whose gain or zero
        is far from the circuit's nominal values: a mistyped voltage, the
        wrong cable or a board fault. The stored calibration and the held
        points then stay as they were.

        A commit replaces the stored points, whatever made them, and the
        controller keeps no history: read ``analog_calibration()`` first
        and keep the record. The Analog Out methods are less exact than a
        driven source (``AO_COMMANDED`` is about 2 % off in gain), so this
        method refuses to replace a ``DRIVEN`` calibration with one of them
        unless ``replace_driven`` is True.

        Readings in millivolts follow the calibration in force when they
        are read, also the samples the controller took before the commit:
        read what you need first.

        Args:
            channel: Analog In 1 or 2.
            method: How the points were taken (``AnalogCalMethod``); stored
                with the points.
            unix_time: When the calibration was taken (seconds since 1970);
                None for this computer's time now, 0 for no time.
            replace_driven: Replace a stored ``DRIVEN`` calibration also by
                an Analog Out method.

        Returns:
            The calibration record after the commit.

        The controller stores the points it holds. This method sends the
        commit only for points this object sampled on this connection, but
        it cannot see a point that another program replaced meanwhile
        (through the other connection, or with ``send_raw``): the
        controller stores that point, and the record in the reply then
        differs from the samples. Keep every other program off the
        controller while you calibrate.

        Raises:
            UnsupportedCommand: The firmware has no calibration
                (``Capability.AI_CAL``), or does not take a method other
                than ``DRIVEN`` (``Feature.AI_CAL_SHORT_SPAN``).
            ProtocolError: The record in the reply is not the one asked
                for: a reply of another calibration action, or points that
                another program took. Read ``analog_calibration()`` to see
                what is stored now.
            DeviceError: The input holds a ``DRIVEN`` calibration, the
                method is another, and ``replace_driven`` is False. Nothing
                was sent to change it.
            CommandError: A display runs, a point is missing, the pair is
                refused, or the record could not be written.
        """
        if not isinstance(replace_driven, bool):
            raise TypeError(
                f"replace_driven must be True or False, got {replace_driven!r}"
            )
        when = int(time.time()) if unix_time is None else unix_time
        request = m.commit_analog_cal(channel, unix_time=when, method=method)
        how = AnalogCalMethod(method)
        with self._dev._lock:
            # The method byte is gated on its feature bit (the request says
            # so); the command itself needs the calibration all the same.
            self._cal_ready(request)
            points = self._cal_points[channel]
            if set(points) != {AnalogCalPoint.A, AnalogCalPoint.B}:
                # Points the controller holds from another program, or from
                # before this connection, are not this calibration's.
                raise DeviceError(
                    f"Analog In {channel}: sample point A and point B with "
                    "this connection before the commit (a point the "
                    "controller still holds may be from another attempt)"
                )
            if how is not AnalogCalMethod.DRIVEN and not replace_driven:
                stored = self.analog_calibration().channels[channel - 1]
                if stored.method == AnalogCalMethod.DRIVEN:
                    raise DeviceError(
                        f"Analog In {channel} holds a calibration from a driven "
                        f"source; {how.name} is less exact. Pass "
                        "replace_driven=True to replace it."
                    )

            (a, mv_a), (b, mv_b) = points[AnalogCalPoint.A], points[AnalogCalPoint.B]

            def stored_as_asked(cal: AnalogCal) -> bool:
                now = cal.channels[channel - 1]
                return (
                    now.method == how
                    and now.unix_time == when
                    and not (now.held_a or now.held_b)
                    and (now.raw_a, now.mv_a) == (a.mean, mv_a)
                    and (now.raw_b, now.mv_b) == (b.mean, mv_b)
                )

            try:
                cal = self._analog_cal_action(request, stored_as_asked)
            except CommandError:
                raise  # refused: the controller keeps the held points
            except BaseException:
                points.clear()  # what the controller holds now is not known
                raise
            points.clear()  # the controller holds none any more
            return cal

    def _analog_cal_action(
        self, request: m.Request, as_asked: Callable[[AnalogCal], bool]
    ) -> AnalogCal:
        """Send a calibration action that is answered with the record.

        Every such action is answered with the same record, so the reply
        to an earlier one would pass for the reply to this one. The record
        must therefore show what this action does.
        """
        with self._dev._lock:
            self._cal_ready(request)
            try:
                cal = m.decode_analog_cal(self._dev._send(request).payload)
                if not as_asked(cal):
                    raise ProtocolError(
                        "analog calibration: the record in the reply does not "
                        "show what was asked for; read analog_calibration()"
                    )
            except ProtocolError:
                # The reply of an earlier action. The reply to this action
                # may still come: not for the next command.
                self._dev._drop_late()
                raise
        return cal

    def discard_analog_calibration(self, channel: int) -> AnalogCal:
        """Forget the held points of an input; the stored calibration stays.

        Returns:
            The calibration record.

        Raises:
            UnsupportedCommand: The firmware has no calibration
                (``Capability.AI_CAL``).
            CommandError: A display runs.
        """
        request = m.discard_analog_cal(channel)
        index = channel - 1

        def none_held(cal: AnalogCal) -> bool:
            return not (cal.channels[index].held_a or cal.channels[index].held_b)

        with self._dev._lock:
            try:
                return self._analog_cal_action(request, none_held)
            finally:
                self._cal_points.get(channel, {}).clear()

    def clear_analog_calibration(self, channel: int) -> AnalogCal:
        """Erase the stored calibration points of an input.

        The input then reads with the circuit's nominal values, and
        ``read_analog_in`` reports it as not calibrated. The deadband stays;
        held points are forgotten.

        Returns:
            The calibration record after the change.

        Raises:
            UnsupportedCommand: The firmware has no calibration
                (``Capability.AI_CAL``).
            CommandError: A display runs, or the record could not be written.
        """
        request = m.clear_analog_cal(channel)
        index = channel - 1

        def erased(cal: AnalogCal) -> bool:
            now = cal.channels[index]
            return not (now.valid or now.held_a or now.held_b)

        with self._dev._lock:
            try:
                return self._analog_cal_action(request, erased)
            finally:
                self._cal_points.get(channel, {}).clear()

    def set_analog_deadband(self, channel: int, deadband_mv: int) -> AnalogCal:
        """Set an input's deadband around 0 V.

        Closed-loop control reads an input inside the band as 0. It uses
        the deadband of Analog In 1, also when it follows the difference of
        the two inputs; the deadband of Analog In 2 is stored and not used.

        Stored at once, with or without calibration points.

        Args:
            channel: Analog In 1 or 2.
            deadband_mv: Half width of the band in millivolts, 0-2000.

        Returns:
            The calibration record after the change.

        Raises:
            UnsupportedCommand: The firmware has no calibration
                (``Capability.AI_CAL``).
            CommandError: A display runs, or the record could not be written.
        """
        request = m.set_analog_deadband(channel, deadband_mv)
        index = channel - 1

        def band_set(cal: AnalogCal) -> bool:
            return cal.channels[index].deadband_mv == deadband_mv

        return self._analog_cal_action(request, band_set)

    def set_digital_out(self, port: int, high: bool) -> None:
        """Drive a Digital IO port high or low.

        Port 1 or 2: a port in role OFF becomes OUT_PROGRAMMABLE; a port in
        an input or frame-scan role is refused. Port 3 or 4 (boards that
        have them): the two must be outputs, see ``set_dio34``; the level
        is the same as a PWM duty of 0 or 1000 and replaces a duty.

        The level stays until you change it: closing the device, the end of
        a trial and a program that ends leave it. ``Device.stop`` sets every
        output low on firmware with the brightness range
        (``Feature.RANGE``).
        """
        self._dev._send(m.set_digital_out(port, high))

    def read_digital(self) -> tuple[bool, bool]:
        """Levels of Digital IO ports 1 and 2."""
        return m.decode_digital_out(self._dev._send(m.get_digital_out()).payload)

    def set_dio_role(self, port: int, role: DioRole) -> None:
        """Configure the role of Digital IO port 1 or 2."""
        self._dev._send(m.set_dio_role(port, role))

    def dio_roles(self) -> tuple[DioPort, DioPort]:
        """Roles and levels of Digital IO ports 1 and 2."""
        return m.decode_dio_role(self._dev._send(m.get_dio_role()).payload)

    def set_dio34(
        self,
        mode: Dio34Mode,
        *,
        edges3: DioEdge = DioEdge.OFF,
        edges4: DioEdge = DioEdge.OFF,
    ) -> None:
        """Make Digital IO 3 and 4 inputs or outputs (they share a direction).

        As inputs, the controller can record their edges in the telemetry
        (while telemetry events are on; ``StateKind.DIO_EDGE``). As outputs
        they start low; drive them with ``set_digital_out`` or ``set_pwm``.
        Going back to inputs ends any PWM.

        The direction, the PWM period and the host timeout belong to both
        ports: one part of a program should own the pair.

        Args:
            mode: Both inputs or both outputs.
            edges3: Edges of port 3 to record (inputs only).
            edges4: Edges of port 4 to record (inputs only).

        Raises:
            UnsupportedCommand: The firmware does not know the two ports.
            CommandError: The firmware build does not drive them.
        """
        self._dev._send(m.set_dio34(mode, edges3, edges4))

    def dio34(self) -> Dio34Status:
        """Direction and levels of Digital IO 3 and 4.

        ``present`` of the result says whether the firmware build drives
        the ports, not whether the board has the connectors: a build that
        runs on two board revisions cannot tell them apart.
        """
        return m.decode_dio34(self._dev._send(m.get_dio34()).payload)

    def set_pwm(
        self,
        port: int | None = None,
        duty: int | None = None,
        *,
        period_us: int | None = None,
    ) -> Dio34Pwm:
        """Set the PWM of Digital IO 3 and 4: for slow loads such as a heater.

        The ports must be outputs (``set_dio34``). Both ports share one
        period and go high together at its start.

        Turn the output off yourself, in a ``finally``: ``set_pwm(port, 0)``
        or ``Device.stop``. Closing the device does not. As a last line of
        defense the controller sets a duty to 0 when it has received nothing
        from any computer for the host timeout (10 s after a start, see
        ``set_pwm_timeout``). That catches a computer that is gone. It does
        not catch a program that still talks to the controller: any command
        renews the timeout, also one from a sampling thread, a streamed
        frame, or another program on the Ethernet port. A load that can
        overheat needs its own cutoff.

        Args:
            port: 3 or 4, with ``duty``.
            duty: Time high in thousandths of the period: 0 is low, 1000 is
                high.
            period_us: Period of both ports in microseconds, 100-1000000.
                A new period starts the period again.

        Returns:
            The PWM state after the change. After a ``DeviceTimeout`` the
            state is not known: read ``pwm()``.

        Raises:
            UnsupportedCommand: The firmware has no PWM, or is older than
                the brightness range (``Feature.RANGE``).
            CommandError: The ports are inputs, or the build drives none.
        """
        reply = self._dev._send(m.set_dio34_pwm(port, duty, period_us))
        return m.decode_dio34_pwm(reply.payload)

    def set_pwm_timeout(self, seconds: int) -> Dio34Pwm:
        """Set the host timeout of the PWM (see ``set_pwm``).

        Args:
            seconds: 1-255, or 0 for no timeout: a duty then stays when the
                computer stops talking to the controller.
        """
        reply = self._dev._send(m.set_dio34_pwm_timeout(seconds))
        return m.decode_dio34_pwm(reply.payload)

    def pwm(self) -> Dio34Pwm:
        """PWM state of Digital IO 3 and 4."""
        return m.decode_dio34_pwm(self._dev._send(m.get_dio34_pwm()).payload)

    def analog_in_config(self) -> AnalogInConfig:
        """Which analog inputs are sampled and logged, and the sampler's counters.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.AI_SAMPLER``.
        """
        reply = self._dev._send(m.get_analog_in_config())
        return m.decode_analog_in_config(reply.payload)

    def set_analog_in_config(
        self, ain1: bool, ain2: bool, log_hz: int = 0
    ) -> AnalogInConfig:
        """Choose the analog inputs that are sampled and logged.

        An active input is sampled 1000 times a second, and with ``log_hz``
        the mean of each interval goes to the telemetry log as a record of
        kind ``StateKind.AIN_SAMPLE``: read the records with ``telemetry``
        and take ``record.analog_sample`` of each. Two inputs at 500 a
        second fill the log in a few seconds, so keep reading; samples are
        lost when the log overflows (``telemetry.lost``) and when the
        controller cannot write them in time (``log_lost`` of the
        configuration). Firmware with the operating modes samples both
        inputs from its start: there this chooses only what is logged.
        A playback with ``verify=True`` is refused while samples are
        logged: it reads the log for itself.

        The controller does not store this, and it keeps logging after this
        program has ended, until it restarts: send it after each connection,
        and switch the logging off (``set_analog_in_config(False, False)``)
        when the run is done.

        Each call with an active input starts a new run, also one that
        changes nothing: the controller drops the samples it has not yet
        written to the log and starts the counters at 0. To leave a running
        log alone, read ``analog_in_config()`` first and send only what
        differs.

        Args:
            ain1: Analog In 1 is active.
            ain2: Analog In 2 is active.
            log_hz: 0 (not logged), 10, 50, 100, 250 or 500.

        Returns:
            The configuration now in force.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.AI_SAMPLER``.
            CommandError: A closed-loop trial runs, or the controller cannot
                sample.
        """
        reply = self._dev._send(m.set_analog_in_config(ain1, ain2, log_hz))
        return m.decode_analog_in_config(reply.payload)

    def i2c_transfer(self, address: int, write: bytes = b"", read: int = 0) -> bytes:
        """Write to a device on the board's I2C jack, then read from it.

        To read a register, write its number and read in the same call
        (``i2c_transfer(0x6A, bytes([0x0F]), 1)``): the read follows
        without a stop between. A device that needs time between a command
        and its answer takes two calls, a write and then a read. The bytes
        go to whatever is plugged in: this library does not know the
        device, and a write can change it.

        Args:
            address: 7-bit address of the device (see ``i2c_scan``).
            write: Bytes to write first, at most 45. Bytes, not a number:
                ``bytes([0x0F])`` for register 0x0F.
            read: Number of bytes to read, at most 64.

        Returns:
            The bytes read (empty for a write).

        Raises:
            UnsupportedCommand: The board has no I2C jack
                (``Feature.QWIIC``).
            CommandError: The device did not answer (status 2), the bus is
                busy or does not work (status 4), or fewer bytes came than
                asked for (status 5).
            DeviceTimeout: No reply came. Whether the bytes were written is
                then not known. The next transfer first waits until the
                reply to this one cannot come any more (it scans the bus
                for that, as ``i2c_scan`` does).
            ProtocolError: The reply does not have the number of bytes
                asked for: it belongs to another transfer.
        """
        request = m.i2c_transfer(address, write, read)
        with self._dev._lock:
            self._i2c_settle()
            try:
                reply = self._dev._send(request)
            except DeviceTimeout:
                self._i2c_unsettled = True
                raise
            if len(reply.payload) != read:
                # The reply to this request may still be on its way.
                self._i2c_unsettled = True
                raise ProtocolError(
                    f"I2C transfer: asked for {read} bytes, got {len(reply.payload)}"
                )
        return reply.payload

    def _i2c_settle(self) -> None:
        """After a transfer without its reply: make sure none is on its way.

        A reply does not say which transfer it answers, so a late one would
        be taken for the reply to the next transfer: a read would give
        another register's bytes, a write would seem done. The controller
        accepts a bus scan only when no transfer is under way and the reply
        to the last one is sent. Replies come in the order they were sent,
        so when the scan's reply is here, a late reply came before it and
        was dropped.
        """
        if not self._i2c_unsettled:
            return
        for _ in range(_I2C_SETTLE_TRIES):
            reply = self._dev._send(m.get_i2c_scan(), check=False)
            busy = reply.status == 4 and b"busy" in reply.payload
            if not busy:  # the scan ran (or failed on the bus itself)
                self._i2c_unsettled = False
                return
            time.sleep(_I2C_SETTLE_WAIT)
        raise DeviceTimeout(
            "the I2C bus stays busy after a transfer that got no reply; "
            "nothing was sent"
        )

    def i2c_scan(self) -> tuple[int, ...]:
        """7-bit addresses of the devices that answer on the board's I2C jack.

        Raises:
            UnsupportedCommand: The board has no I2C jack
                (``Feature.QWIIC``).
            CommandError: The bus is busy or does not work.
        """
        return m.decode_i2c_scan(self._dev._send(m.get_i2c_scan()).payload)


class Diagnostics:
    """Health and bench diagnostics (``device.diagnostics``)."""

    def __init__(self, device: Device) -> None:
        """Bind to a device."""
        self._dev = device

    def health(self) -> Health:
        """Controller health counters and previous-boot breadcrumbs."""
        return m.decode_health(self._dev._send(m.get_health()).payload)

    def metronome(self) -> MetronomeStatus:
        """Counters of the clock that sends frames: late and skipped sends."""
        return m.decode_metronome(self._dev._send(m.get_metronome()).payload)

    def clear_metronome(self) -> MetronomeStatus:
        """Clear the counters of the send clock and return them.

        ``ticks`` and ``samples`` are not cleared. For one measurement it is
        better to read ``metronome()`` before and after and take the
        difference: cleared counters are gone, also for other programs that
        read them.
        """
        return m.decode_metronome(self._dev._send(m.set_metronome()).payload)

    def power_input(self) -> PowerInputStatus:
        """State of the USB-C power input (boards that have one).

        Raises:
            UnsupportedCommand: The firmware has no power input
                (``Feature.POWER_INPUT``).
        """
        return m.decode_power_input(self._dev._send(m.get_power_input()).payload)

    def start_power_delivery(self, max_ma: int = 5000) -> PowerInputStatus:
        """Start Power Delivery on the USB-C power input.

        The controller does this by itself when it starts; use it after
        ``stop_power_delivery``. It asks the source for its 5 V supply. The
        status returned is that of the moment: the negotiation runs on, and
        the source can still refuse or not answer. Read ``power_input()``
        until ``contract`` is true (or the state says why not) before you
        rely on the current.

        Args:
            max_ma: Most current to ask for, 100 to 5000 mA.

        Raises:
            UnsupportedCommand: The firmware has no power input
                (``Feature.POWER_INPUT``).
            CommandError: A session runs already (ask for an offer with
                ``request_power_source``, or stop first), or no source is
                connected.
        """
        reply = self._dev._send(m.start_power_delivery(max_ma))
        return m.decode_power_input(reply.payload)

    def stop_power_delivery(self, *, force: bool = False) -> PowerInputStatus:
        """Stop Power Delivery: back to the source's default power.

        A source that has sent its offers expects answers. Without them it
        may cut the power, and an arena that runs on this input then
        restarts. The controller therefore refuses to stop during a session
        unless ``force`` is True.

        Raises:
            UnsupportedCommand: The firmware has no power input.
            CommandError: A session runs and ``force`` is False.
        """
        reply = self._dev._send(m.stop_power_delivery(force=force))
        return m.decode_power_input(reply.payload)

    def request_power_source(self, position: int, ma: int) -> PowerInputStatus:
        """Ask the USB-C source for one of its offers.

        Args:
            position: Position of the offer in ``power_input().sources``;
                the first is 1. Only a fixed supply of about 5 V is taken.
            ma: Current to ask for, 100 to 5000 mA; the controller asks for
                at most what the offer has.

        Returns:
            The status of the moment: the request is out, the source's
            answer may not be in yet (read ``power_input()``).

        Raises:
            UnsupportedCommand: The firmware has no power input.
            CommandError: Power Delivery is off, a negotiation runs, there
                is no such offer, or the offer is not a 5 V supply.
        """
        reply = self._dev._send(m.request_power_source(position, ma))
        return m.decode_power_input(reply.payload)

    def power_hard_reset(self) -> PowerInputStatus:
        """Send a Power Delivery hard reset to the USB-C source.

        The source switches its power off and on. An arena that runs on
        the USB-C power input restarts: the reply may then not come
        (``DeviceTimeout`` or ``DeviceDisconnected``); ``reconnect()``
        afterwards, and call ``telemetry.restart()`` before the next read
        of the event log: the controller's log starts again, with its
        numbers, when its power comes back.

        Raises:
            UnsupportedCommand: The firmware has no power input.
            CommandError: Power Delivery is off.
        """
        return m.decode_power_input(self._dev._send(m.power_hard_reset()).payload)

    def crash_report(self) -> CrashReport:
        """The last CPU fault recorded by the controller, if any."""
        return m.decode_crash_report(self._dev._send(m.get_crash_report()).payload)

    def sd_info(self) -> SdInfo:
        """SD card identity and geometry (``mounted`` is False without a card)."""
        reply = self._dev._send(m.get_sd_info(), check=False)
        if not reply.ok and len(reply.payload) < 30:
            m.check(reply)
        return m.decode_sd_info(reply.payload)

    def set_sd_diag(
        self, *, legacy_seek: bool = False, no_same_index_skip: bool = False
    ) -> tuple[bool, bool]:
        """Set the SD bench switches and return the flags now in force."""
        reply = self._dev._send(
            m.set_sd_diag(
                legacy_seek=legacy_seek, no_same_index_skip=no_same_index_skip
            )
        )
        return m.decode_sd_diag(reply.payload)

    @property
    def debug_output(self) -> bool:
        """Debug text output on the USB link (effective on debug builds only)."""
        return bool(m.decode_u8(self._dev._send(m.get_diag_output()).payload))

    @debug_output.setter
    def debug_output(self, on: bool) -> None:
        self._dev._send(m.set_diag_output(on))

    @property
    def spi_clock_mhz(self) -> int:
        """Panel SPI clock in MHz (1-30)."""
        return m.decode_u16(self._dev._send(m.get_spi_clock()).payload)

    @spi_clock_mhz.setter
    def spi_clock_mhz(self, mhz: int) -> None:
        self._dev._send(m.set_spi_clock(mhz))

    def ip_address(self) -> str:
        """Ethernet IP address (empty while Ethernet is not running)."""
        return self._dev._send(m.get_ethernet_ip_address()).text


@dataclass(frozen=True)
class PanelCheck:
    """Result of verifying a panel's firmware.

    Attributes:
        matches: The panel runs the stored image.
        message: The controller's report.
    """

    matches: bool
    message: str


class PanelFirmware:
    """Update the panels' own firmware (``device.panel_firmware``).

    The controller keeps one panel image on its SD card; upload it, then
    program and verify panels one at a time, by panel number (the first
    panel is 1). The display must be off.
    """

    def __init__(self, device: Device) -> None:
        """Bind to a device."""
        self._dev = device

    def upload(self, image: bytes) -> int:
        """Store a panel firmware image and return its CRC-32.

        Raises:
            ProtocolError: If the controller's CRC differs from the local one.
        """
        reply = self._dev._send(m.set_firmware_file(image))
        remote = m.decode_u32(reply.payload)
        if remote != crc32(image):
            raise ProtocolError(
                f"stored image CRC 0x{remote:08x} differs from 0x{crc32(image):08x}"
            )
        return remote

    def info(self) -> FirmwareImageInfo | None:
        """Footer of the stored image, or None if no image is stored."""
        reply = self._dev._send(m.get_firmware_info(), check=False)
        if reply.status == 1 and reply.text == "No firmware image present":
            return None
        return m.decode_firmware_info(m.check(reply).payload)

    def program(self, panel_number: int) -> str:
        """Flash one panel from the stored image and return the controller's report."""
        return self._dev._send(m.program_panel(panel_number)).text

    def verify(self, panel_number: int) -> PanelCheck:
        """Check whether a panel runs the stored image."""
        reply = self._dev._send(m.verify_panel(panel_number), check=False)
        if reply.status not in (0, 1):
            m.check(reply)
        return PanelCheck(matches=reply.ok, message=reply.text)


#: Times the panel inventory is read again when it changes between two pages.
INVENTORY_TRIES = 3


class Panels:
    """The panels as a fleet (``device.panels``).

    Which panels answer, which firmware they run, what they say about
    themselves, whether they received what was sent, and how warm they are.
    Panel numbers start at 1, as on the panel map.
    """

    def __init__(self, device: Device) -> None:
        """Bind to a device."""
        self._dev = device

    def inventory(self) -> PanelInventory:
        """Which panels answered the last scan, and their firmware fingerprints.

        Reads what the controller holds; no panel is addressed. The
        controller scans by itself after a start: ``settled`` of the result
        is False while that scan or a fingerprint sweep is still due. A
        sweep waits while a display runs, so poll with a time limit. While
        the controller works through the panels a reply to any command can
        take a few seconds.

        Raises:
            ProtocolError: The inventory changed every time it was read.
        """
        with self._dev._lock:  # the pages of one read belong together
            for _ in range(INVENTORY_TRIES):
                first = m.decode_panel_inventory(
                    self._dev._send(m.get_panel_inventory()).payload
                )
                whole = self._rest(first)
                if whole is not None:
                    return whole
        raise ProtocolError("the panel inventory changed while it was read")

    def scan(self, action: PanelScan = PanelScan.PRESENCE) -> PanelInventory:
        """Look for the panels again and return the new inventory.

        Stop the display first. With ``PanelScan.FINGERPRINT`` or
        ``PanelScan.IDENTITY`` the controller then works through the panels
        in the background: read ``inventory()`` until it is ``settled``, or
        ``identity_summary()`` until it is ``completed`` with a new
        ``sweep_id``. That work waits while a display runs, so poll with a
        time limit.

        ``PanelScan.IDENTITY`` is for panels whose firmware answers the
        identity queries. A panel with older firmware shows its error
        display (PE04) when asked, and the controller cannot tell which
        firmware a panel runs before it asks.

        Args:
            action: What follows the presence scan.

        Raises:
            CommandError: The display runs (``ErrorCode.DISPLAY_ACTIVE``).
        """
        with self._dev._lock:  # no other request between the scan and its pages
            first = m.decode_panel_inventory(
                self._dev._send(m.panel_inventory_scan(action)).payload
            )
            # The controller can scan again by itself (the retry after a
            # start): then the newest inventory is the answer.
            return self._rest(first) or self.inventory()

    def _rest(self, first: PanelInventory) -> PanelInventory | None:
        """Add the pages after ``first``; None if they are of another scan."""
        entries = list(first.entries)
        while len(entries) < first.panel_count:
            reply = self._dev._send(m.get_panel_inventory(len(entries)))
            page = m.decode_panel_inventory(reply.payload)
            if (
                page.scan_id != first.scan_id
                or page.panel_count != first.panel_count
                or page.first != len(entries)
                or not page.entries
            ):
                return None
            entries += page.entries
        if first.first != 0 or len(entries) != first.panel_count:
            return None
        return replace(first, entries=tuple(entries))

    def identity_summary(self) -> PanelIdentitySummary:
        """Where the identity sweep stands (see ``scan``)."""
        reply = self._dev._send(m.get_panel_identity())
        return m.decode_panel_identity_summary(reply.payload)

    def identity(self, panel_number: int) -> PanelIdentity:
        """What one panel said about itself in the last identity sweep.

        Its chip id and label, its scan mode and its window tables. Reads
        what the controller holds; start a sweep with
        ``scan(PanelScan.IDENTITY)``.
        """
        reply = self._dev._send(m.get_panel_identity(panel_number))
        return m.decode_panel_identity(reply.payload)

    def reply_stats(self) -> PanelReplyStats:
        """Counters of the panel reply check: did the panels get the frames?"""
        reply = self._dev._send(m.get_panel_reply_stats())
        return m.decode_panel_reply_stats(reply.payload)

    def reply_counts(self, panel_number: int) -> PanelReplyCounts:
        """One panel's counters of the reply check, and its last bad reply.

        ``reply_stats().bad_per_panel`` says which panels to ask; its
        counts stop at 65535, these are 32 bits wide. One request a panel:
        ask the panels that need it, not all of them in a fast loop.

        Args:
            panel_number: The panel; the first panel is 1. Every panel of
                the build can be asked, also one in a row that is not driven.

        Raises:
            ProtocolError: The reply is for another panel (a late reply to
                an earlier request).
        """
        reply = self._dev._send(m.get_panel_reply_stats(panel_number))
        counts = m.decode_panel_reply_counts(reply.payload)
        self._same_panel(counts.panel, panel_number, "reply counters")
        return counts

    def set_reply_check(
        self,
        check: bool = True,
        *,
        clear: bool = False,
        temperature_period: int | None = None,
    ) -> PanelReplyStats:
        """Turn the panel reply check on or off, or clear its counters.

        The check is on after a start. Allowed while the display runs.

        For one trial, read ``reply_stats()`` before and after it and take
        the difference: cleared counters are gone, also for other programs
        that read them.

        Args:
            check: Check what every panel answers. Every call sets this:
                ``set_reply_check(clear=True)`` also turns the check on.
            clear: Clear the counters.
            temperature_period: How often the controller logs each panel's
                temperature to its telemetry, in units of 100 ms (10 = once
                a second, 0 = when it changes). None leaves it as it is. A
                short period fills the telemetry log fast (about 2.8 kB a
                second for 20 panels at 1).

        Returns:
            The counters after the change.
        """
        req = m.set_panel_reply_check(
            check, clear=clear, temperature_period=temperature_period
        )
        return m.decode_panel_reply_stats(self._dev._send(req).payload)

    def tail(self) -> PanelTailTable:
        """Every panel's latest temperature and status flags.

        The panels send them with their replies ("reply tail"), so they are
        current only while frames are sent and the reply check is on.
        """
        return m.decode_panel_tail(self._dev._send(m.get_panel_tail()).payload)

    def tail_record(self, panel_number: int) -> PanelTailRecord:
        """All the controller keeps of one panel's reply tail.

        More than a row of ``tail()``: the panel's latest error event, the
        ages of its values, and how many of its messages
        were taken or not. Read from the controller's memory, so allowed
        while the display runs.

        Args:
            panel_number: The panel; the first panel is 1.

        Raises:
            ProtocolError: The reply is for another panel (a late reply to
                an earlier request).
        """
        reply = self._dev._send(m.get_panel_tail(panel_number))
        record = m.decode_panel_tail_record(reply.payload)
        self._same_panel(record.panel, panel_number, "tail record")
        return record

    def diagnostics(self, panel_number: int) -> PanelDiag:
        """Ask one panel for its own diagnostics: temperature and counters.

        Unlike ``tail_record``, the controller asks the panel now, so stop
        the display first. The controller also refuses while it works
        through the panels after a scan: wait until ``inventory().settled``
        is true and ``identity_summary().running`` is false.

        Only for a panel whose firmware has the query. A panel with older
        firmware shows its error display (PE04) when asked, and the
        controller cannot tell which firmware a panel runs. A panel whose
        identity the controller could read (``identity``) has the query.

        If the panel gives no valid reply (``CommandError`` with "no valid
        reply" and the bytes that came), it may still wait to be read, and
        would lose the next message sent to it. This method then sends the
        panels dark frames (the all-off command: the display is off
        already, and the outputs stay as they are) before it raises, and
        no other thread's command comes between. It does the same when the
        controller's reply to the query does not come (``DeviceTimeout``).
        When the controller does not answer after an earlier timeout, the
        query is not sent, and neither are the dark frames.

        Args:
            panel_number: The panel; the first panel is 1. Within the rows
                the controller drives.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.PANEL_DIAG``.
            CommandError: The display runs (``ErrorCode.DISPLAY_ACTIVE``),
                the controller is working through the panels, there is no
                such panel, or the panel gave no valid reply.
        """
        reply = self._ask_panel(m.get_panel_diag(panel_number))
        return m.decode_panel_diag(reply.payload)

    def _ask_panel(self, request: m.Request) -> Response:
        """Send a query that the controller passes on to one panel.

        After no valid reply of the panel, and after no reply of the
        controller to the query, the panels get dark frames before the
        error is raised (see ``diagnostics``).
        """
        with self._dev._lock:
            self._dev._gate(request)
            # The recovery after an earlier timeout first, and outside the
            # handler below: when it fails, the query was not sent, and the
            # display that may run is left alone.
            self._dev._recover()
            self._no_reply_in_doubt(request)
            try:
                return self._dev._send(request)
            except (CommandError, DeviceTimeout) as err:
                if isinstance(err, DeviceTimeout) or "no valid reply" in err.message:
                    self._dark_frames(err)
                raise

    def _no_reply_in_doubt(self, request: m.Request) -> None:
        """Refuse a request when the reply to an earlier one may still come.

        For the requests whose reply does not say which panels it is for (a
        page of settings, a diagnostics record), or says it and nothing
        more (a write): such a reply, late, would pass for the reply to
        this request. After a timeout the answer to a marker rules that
        out; this is for the case that only the quiet line was known. Call
        with the lock, after ``_recover``.
        """
        if self._dev._transport.reply_pending(request.opcode):
            raise DeviceTimeout(
                f"{request.opcode.name}: an earlier request of this command "
                "timed out, and its reply may still come; it could not be "
                "told from the reply to this one. Nothing was sent: "
                "connect again first"
            )

    def _dark_frames(self, err: DeviceError) -> None:
        """Send the panels dark frames after ``err``, which the caller raises.

        A panel that was asked and gave no valid reply may still wait to be
        read, and would lose the next message sent to it. A failure of the
        dark frames becomes a note on ``err``.
        """
        try:
            self._dev._send(m.all_off())
        except DeviceError as second:
            err.add_note(f"The dark frames were not sent either: {second}")

    def scan_settings(self, panel_number: int) -> PanelScanSettings:
        """Ask one panel for its scan mode and standard window table.

        What ``identity(panel_number).scan`` holds from the last sweep,
        read from the panel now. The rules of ``diagnostics`` apply: stop
        the display first, only a panel whose firmware has the query, and
        dark frames follow a panel that gives no valid reply.

        Args:
            panel_number: The panel; the first panel is 1. Within the rows
                the controller drives.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.PANEL_WINDOWS``.
            CommandError: The display runs (``ErrorCode.DISPLAY_ACTIVE``),
                the controller is working through the panels, there is no
                such panel, or the panel gave no valid reply.
            ProtocolError: The panel answered with an error status.
        """
        reply = self._ask_panel(m.get_panel_bank_windows(panel_number))
        return m.decode_panel_scan_settings(reply.payload)

    def trigger_settings(self, panel_number: int) -> PanelTriggerSettings:
        """Ask one panel for its Triggered window table and trigger edge.

        As ``scan_settings``, for what ``identity(panel_number).trigger``
        holds from the last sweep.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.PANEL_IDENTITY``.
            CommandError: As ``scan_settings``.
            ProtocolError: The panel answered with an error status, or with
                another page: its firmware does not have this one.
        """
        reply = self._ask_panel(m.get_panel_bank_windows(panel_number, 1))
        return m.decode_panel_trigger_settings(reply.payload)

    def label(self, panel_number: int) -> PanelLabel:
        """Ask one panel for its chip id, label and configuration checksum.

        As ``scan_settings``, for what ``identity(panel_number).label``
        holds from the last sweep.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.PANEL_IDENTITY``.
            CommandError: As ``scan_settings``.
            ProtocolError: The panel answered with an error status, or with
                another page: its firmware does not have this one.
        """
        reply = self._ask_panel(m.get_panel_bank_windows(panel_number, 2))
        return m.decode_panel_label(reply.payload)

    def _write_panels(self, request: m.Request, first: int, last: int) -> PanelWrite:
        """Send a command that writes a setting to a range of panels."""
        with self._dev._lock:
            self._dev._gate(request)
            self._dev._recover()  # so that a failure below is the write's own
            # The reply to a write names its range and nothing else: for
            # the same panels a late one would pass for the reply to this
            # write, whatever this one asks for.
            self._no_reply_in_doubt(request)
            try:
                reply = self._dev._send(request)
            except DeviceTimeout as err:
                # The controller may have written to some of the panels, and
                # a panel may wait to be read.
                err.add_note(
                    "The panels may hold the setting in part: read them "
                    "before you write again."
                )
                self._dark_frames(err)
                raise
            try:
                written = m.decode_panel_write(reply.payload)
                if (written.first, written.last) != (first, last):
                    raise ProtocolError(
                        f"panel write: asked for panels {first} to {last}, the "
                        f"reply is for {written.first} to {written.last}"
                    )
            except ProtocolError as err:
                # The reply of an earlier write, or one that cannot be read.
                # The reply to this one may still come: not for the next
                # command. What the panels took is not known.
                self._dev._drop_late()
                err.add_note(
                    "The panels may hold the setting in part: read them "
                    "before you write again."
                )
                self._dark_frames(err)
                raise
            if PanelWriteResult.NO_REPLY in written.results:
                # A panel that gave no valid reply may still wait to be
                # read, and would lose the next message sent to it.
                try:
                    self._dev._send(m.all_off())
                except DeviceError as err:
                    # The write was answered: its result goes with the error.
                    err.add_note(
                        "The dark frames after a panel write were not sent. "
                        f"The write itself was answered: {_write_summary(written)}"
                    )
                    raise
        return written

    def set_scan_table(
        self,
        first: int,
        last: int,
        mode: PanelScanMode | int,
        windows: Sequence[int],
        *,
        store: bool = False,
    ) -> PanelWrite:
        """Set the scan mode and standard window table of a range of panels.

        The controller sends the table to each panel, reads the panel back
        and compares. The call returns also when panels did not take the
        table: check ``ok`` of the result, or ``failed`` for the panels and
        the reasons. A panel that is not ``OK`` is not known to be as
        before: read it (``scan_settings``). The same holds for every panel
        of the range after a ``DeviceTimeout`` of this call.

        Nothing brings back what a panel held: read the panels and keep
        what you read before you change or erase a setting you may want
        again. Let one program at a time write to the panels: the
        controller does not tell two writers apart.

        Stop the display first; the controller also refuses while it works
        through the panels after a scan. Only for panels whose firmware has
        the command: a panel with older firmware shows its error display
        (PE04), and its result is ``NO_REPLY``. After a ``NO_REPLY`` this
        method sends the panels dark frames, as ``diagnostics`` does. What
        the controller knew of these panels from an identity sweep is void
        afterwards: sweep again (``scan(PanelScan.IDENTITY)``).

        Args:
            first: First panel of the range; the first panel is 1.
            last: Last panel of the range.
            mode: ``PanelScanMode.BANK_WINDOWS`` (1) for a panel with four
                types of LED: each bank is lit in its own window.
                ``PanelScanMode.ONE_TYPE`` (0) for a panel with one type:
                all columns are lit in every window, so an LED is on for
                the sum of the four.
            windows: The four windows in ns (in bank-window mode the
                on-time of each LED bank): one at most 45000, the four
                together at most 48000.
            store: Also store the table in the panel, so that it survives a
                restart of the panel. Without, it is in force until then.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.PANEL_WINDOWS``.
            CommandError: The display runs (``ErrorCode.DISPLAY_ACTIVE``),
                the controller is working through the panels, or the range
                is not within the rows the controller drives.
            DeviceTimeout: No reply came (the panels then get dark frames,
                and may hold the table in part), or a reply to an earlier
                write of this kind may still come and nothing was sent:
                connect again then.
            ProtocolError: The reply is not one to this write. As after a
                timeout.
        """
        request = m.set_panel_bank_windows(first, last, mode, windows, store=store)
        return self._write_panels(request, first, last)

    def erase_scan_table(self, first: int, last: int) -> PanelWrite:
        """Erase the stored scan mode and window table of a range of panels.

        The panels go back to the default of their firmware. As
        ``set_scan_table`` in everything else.
        """
        return self._write_panels(m.erase_panel_bank_windows(first, last), first, last)

    def set_trigger_table(
        self,
        first: int,
        last: int,
        windows: Sequence[int],
        *,
        rising_edge: bool,
        store: bool = False,
    ) -> PanelWrite:
        """Set the Triggered window table and trigger edge of a range of panels.

        The table a panel uses for Triggered patterns (line sync of
        two-photon imaging). The controller checks the windows against the
        scan's limits only: whether they fit the rig is yours to check. The
        row a trigger starts is longer than the sum of the four windows: by
        0.2 us for each bank that is lit, 0.7 us for each dark one and 0.07
        us, and the panel starts it about 1 us after the edge. Check that
        against the scanner's turnaround gap and the line period.

        Set the table with no Triggered pattern on the display. A panel
        that restarted, or whose stored table cannot be read, runs the
        derived table and the falling edge again and lights as if nothing
        were wrong. So before every Triggered display read
        ``trigger_settings`` of every panel and see ``applied``, the edge
        and the windows you expect (``label(n).checksum`` is the short
        form). Panel firmware from before the edge could be set shows an
        error display (PE05) on ``rising_edge=True`` and stays on the
        falling edge: the read shows that too. As ``set_scan_table`` in
        everything else.

        Args:
            first: First panel of the range; the first panel is 1.
            last: Last panel of the range.
            windows: On-time of each of the four LED banks in ns; 0 keeps a
                bank dark. One at most 45000, the four together at most
                48000.
            rising_edge: Fire on the rising edge of the trigger (True) or
                on the falling edge (False). Every call sets the edge with
                the table, so there is no default: say which.
            store: Also store the table and the edge in the panel.

        Raises:
            UnsupportedCommand: The firmware has no
                ``Feature.PANEL_IDENTITY``, or ``rising_edge`` is True and
                it has no ``Feature.RANGE``.
            CommandError: As ``set_scan_table``.
            DeviceTimeout: As ``set_scan_table``.
        """
        request = m.set_panel_trig_windows(
            first, last, windows, rising_edge=rising_edge, store=store
        )
        return self._write_panels(request, first, last)

    def erase_trigger_table(self, first: int, last: int) -> PanelWrite:
        """Erase the stored Triggered table of a range of panels.

        The panels go back to a table derived from their standard table and
        to the falling edge. As ``set_scan_table`` in everything else.
        """
        return self._write_panels(m.erase_panel_trig_windows(first, last), first, last)

    def set_label(
        self,
        panel_number: int,
        panel_type: int,
        serial: int,
        date: datetime.date | None = None,
    ) -> PanelWrite:
        """Store a label in one panel: its type, serial number and date.

        One panel at a time. As ``set_scan_table`` in everything else; the
        result has one entry.

        Args:
            panel_number: The panel; the first panel is 1.
            panel_type: Panel type, 0-65535.
            serial: Serial number, 0-4294967295.
            date: Date of the label; None for no date.

        Raises:
            UnsupportedCommand: The firmware has no ``Feature.PANEL_IDENTITY``.
            CommandError: As ``set_scan_table``.
        """
        request = m.set_panel_info(panel_number, panel_type, serial, date)
        return self._write_panels(request, panel_number, panel_number)

    def erase_label(self, first: int, last: int) -> PanelWrite:
        """Erase the label of a range of panels.

        A label that was erased is gone: read the labels (``label``) and
        keep them first if the panels may need them again. As
        ``set_scan_table`` in everything else.
        """
        return self._write_panels(m.erase_panel_info(first, last), first, last)

    def _same_panel(self, got: int, asked: int, what: str) -> None:
        """A one-panel reply names its panel: refuse one for another panel.

        Replies are matched to requests by opcode only, so the reply to a
        request that timed out can arrive as the answer to the next one of
        its kind. The reply to this request is then still on its way: it is
        dropped here, so that the next request gets its own.
        """
        if got != asked:
            self._dev._drop_late()
            raise ProtocolError(
                f"panel {what}: asked for panel {asked}, got panel {got}"
            )
