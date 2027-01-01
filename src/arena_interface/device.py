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
import io
import logging
import threading
import time
import warnings
import zipfile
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
    TransferStopped,
    UnsupportedCommand,
)
from .frame import Response, as_bytes, command_parts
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
    LinkCounters,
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
    UPLOAD_CHUNK_MAX,
    UPLOAD_TARGET_FIRMWARE,
    UPLOAD_TARGET_STAGING,
    AnalogCalMethod,
    AnalogCalPoint,
    AoLutMode,
    AoMode,
    Capability,
    Dio34Mode,
    DioEdge,
    DioRole,
    ErrorCode,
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
from .transport import TraceHook, Transport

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

#: Reply timeout (s) used when probing candidate ports.
PROBE_TIMEOUT = 0.5
#: What a user is told when the first command of a connection gets no reply.
NO_ANSWER = (
    "The controller does not answer. Its firmware may be older than this "
    "program, or another program may be using it."
)
#: Times a chunk of an upload is sent in all when its reply does not come
#: (the first time and once again).
CHUNK_TRIES = 2
#: Times an upload goes on at the offset the controller names (status 2).
UPLOAD_JUMPS = 3
#: Reply timeout (s) for the ALL_OFF sent while closing.
CLOSE_TIMEOUT = 0.5
#: A verified playback waits this long for the record of its last frame: a
#: frame is shown at the next refresh after its command, and the record is
#: written then. In refresh periods, plus seconds.
LAST_FRAME_REFRESHES = 3
LAST_FRAME_EXTRA = 0.01
#: Times a close() sends a Stop for stop() calls that came while it sent
#: the one before; stop() calls after that find the port closed.
CLOSE_STOP_ROUNDS = 3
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


class _WaitingStop:
    """One ``stop()`` call that waits for the device."""

    __slots__ = ("done", "error")

    def __init__(self) -> None:
        self.done = False  # a Stop sent for this call got its reply or failed
        self.error: DeviceError | None = None  # of that Stop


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
        self._uploading = False  # an upload of this program is open
        # stop() calls that wait for the lock. A thread in a file transfer
        # sends one Stop for them before its next command (_send), a close()
        # before it closes; otherwise the first of them to get the lock does.
        self._waiting_stops: list[_WaitingStop] = []
        self._stops_guard = threading.Lock()
        # What a file transfer in progress is called: it ends when it sends
        # such a Stop (TransferStopped). None outside a transfer.
        self._transfer: str | None = None
        # A command that changes the active rows was sent and its outcome
        # is not known: read the setting before the shape is used.
        self._rows_stale = False
        # The calibration points sampled through this object on this
        # connection, which the controller still holds:
        # {input: {point: (sample, applied mV)}}; and that connection.
        self._cal_points: dict[int, dict[int, tuple[AnalogCalSample, int]]] = {}
        self._cal_link: Transport | None = None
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
        health record. ``cache_patterns`` adds the reads of the file names;
        nothing else is sent.

        Returns:
            The connected device.

        Raises:
            DeviceNotFound: If no controller is found, the choice is ambiguous,
                or the port cannot be opened.
            DeviceTimeout: If the device does not answer: its firmware may
                be older than the command frame this library speaks, or
                another program may be using the port.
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
                Transport(FakePort(controller), trace=trace),
                all_off_on_close=all_off_on_close,
                arena_shape=arena_shape,
                simulator=controller,
            )
        else:
            if port is None:
                port = cls._detect(probe)
            dev = cls(
                Transport.open(port, trace=trace),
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
                reply = link.request(req.opcode, req.body, timeout=req.timeout)
                return m.check(reply).payload

            reply = m.check(_hello(link, m.DEFAULT_TIMEOUT))
            info = m.decode_controller_info(reply.payload)
            if Capability.G6_MODE not in info.capabilities:
                raise ProtocolError(f"{self._port_name} is not a G6 arena controller")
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

    def close(self) -> None:
        """Blank the arena (unless disabled) and release the port.

        The outputs stay as they are (Analog Out, digital outputs): call
        ``stop()`` first to turn them off. Safe to call more than once and
        after the device has disappeared. The ALL_OFF is sent on a
        connection that is ended too (``NoFreeRequestNumber``); a warning
        is logged when it is not confirmed.
        """
        with self._lock:
            if not self._transport.is_open:
                return
            # A stop() of another thread that waits is not lost to the
            # close: its Stop goes out first, and once more below for one
            # that came during the ALL_OFF.
            self._serve_stops()
            if self.all_off_on_close and self._transport.is_open:
                req = m.all_off()
                link = self._transport
                try:
                    reply = link.request(req.opcode, req.body, timeout=CLOSE_TIMEOUT)
                    if reply.status == ErrorCode.UPLOAD_OPEN:
                        # An upload that was left open: ended, as in _send.
                        # A cancel without a reply may have run all the same.
                        with contextlib.suppress(DeviceTimeout, CommandError):
                            self._end_left_upload(link, CLOSE_TIMEOUT)
                        reply = link.request(
                            req.opcode, req.body, timeout=CLOSE_TIMEOUT
                        )
                    m.check(reply)
                except DeviceError as exc:
                    _log.warning(
                        "ALL_OFF was not confirmed when closing %s; the display "
                        "may still be on: %s",
                        self._port_name,
                        exc,
                    )
            for rounds_left in range(CLOSE_STOP_ROUNDS, -1, -1):
                # One step for a stop() in another thread: either it is on
                # the list here and its Stop goes out, or it finds the port
                # closed and raises DeviceDisconnected. Not for ever: calls
                # that keep coming while a Stop is sent end up there too.
                with self._stops_guard:
                    if not self._waiting_stops or not rounds_left:
                        self._transport.close()
                        break
                self._serve_stops()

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

    @property
    def stale_replies(self) -> int:
        """Replies dropped since the port was opened: they came after their time.

        A reply carries the number of its request. One that answers an
        earlier request than the one that waits is dropped and counted here.
        A reconnect opens the port anew and starts at 0.
        """
        return self._transport.stale

    @property
    def discarded_bytes(self) -> int:
        """Bytes received since the port was opened that were no frame.

        Part of a reply, or noise: skipped, and what follows is still read.
        A frame counts here too (a late reply, text a debug build sends
        unasked) when only its first part had arrived as the next command
        went out. A reconnect opens the port anew and starts at 0.
        """
        return self._transport.discarded

    def send_raw(
        self, opcode: int, body: bytes = b"", *, timeout: float = m.DEFAULT_TIMEOUT
    ) -> Response:
        """Send a command as an opcode and bytes, and return the reply as it is.

        For tests of the controller itself, which must send what the library
        would refuse to build: a command with too few or too many arguments,
        a value out of range, a command the controller has to refuse in its
        present state. The reply comes back whatever its status.

        Nothing about the command is checked. In particular the library does
        not look whether the firmware has it: an opcode the build does not
        know lights the error pattern on the panels and ends a display. This
        object also does not learn what the command changed: call
        ``patterns.refresh()`` after a change to the card.

        The command does what it says, whatever that is: a raw command can
        format the card, restart the controller or switch an output.

        The command goes out in a frame like every other, so the commands
        after it stay in step whatever it holds.

        Args:
            opcode: The command.
            body: Its arguments, as they are.
            timeout: Seconds to wait for the reply.

        Returns:
            The reply, whatever its status; ``reply.frame`` gives its bytes.

        Raises:
            TypeError: If the opcode is no int or the body no bytes. Nothing
                was sent.
            ValueError: If the opcode is not 0..255 or the arguments are more
                than any frame carries. Nothing was sent.
            DeviceTimeout: If no reply arrives in time.
            DeviceDisconnected: If the connection is closed or lost.

        Example:
            >>> with Device.open(simulate=True) as dev:
            ...     reply = dev.send_raw(0x16, bytes([0x00]))  # one byte short
            ...     print(reply.status, reply.text)
            1 Expected [03 16 hz_lo hz_hi]
        """
        opcode, body = command_parts(opcode, body)
        with self._lock:
            if not self._transport.is_open:
                raise DeviceDisconnected(f"{self._port_name} is closed")
            self._settle_rows(opcode)
            before = self._frame_count, self._rows_stale
            self._frame_count = None  # the command may load another pattern
            # Firmware without the command changes nothing (and has nothing
            # to read the rows with afterwards).
            needs = m.get_active_rows().requires
            sets_rows = opcode == Opcode.SET_ACTIVE_ROWS and (
                needs is None or self.supports(needs)
            )
            if sets_rows:
                # It may change the grid, and it closes the pattern.
                self._rows_stale = True
                self._frame_count = 0
            elif opcode == Opcode.SET_ANALOG_CAL:
                # It may replace or drop a held point of its input: the ones
                # this object sampled are no longer known to be the
                # controller's.
                self.io._forget_cal_points(body[0] if body else None)
            reply = self._transport.request(opcode, body, timeout=timeout)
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
                        link = Transport(FakePort(self._simulator), trace=trace)
                    else:
                        link = Transport.open(self._port_name, trace=trace)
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
            # No longer the reply as it came, so it does not keep its bytes.
            self.firmware = replace(self.firmware, rows=active.rows, raw=b"")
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
                # Not what was asked for: read what the controller drives
                # now, so that arena_shape is right all the same.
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
        return m.meets(requirement, self.info, self.firmware)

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

        Raises:
            CommandError: The arena is dark, but Analog Out did not answer
                and may still hold its voltage.
            DeviceTimeout: No reply came: the outputs are then not known
                to be off. The command can be sent again at once.
                Also on a connection that is ended, when every request
                number is owed a reply: the Stop is sent all the same, and
                no reply can be taken for it (``NoFreeRequestNumber`` is
                never raised for a Stop).

        Called while another thread has the device, this waits for it as
        any command does, with one difference. If that thread uploads a
        file or reads the card (``patterns.upload``, ``download``,
        ``archive``, ``manifest``, a panel firmware image), it sends the
        Stop before its own next command, and the transfer ends there with
        ``TransferStopped``. After the commit of an upload the rest (the
        new file's name) is still done. A transfer that begins while this
        call waits ends at its first command in the same way. A ``close()``
        in another thread sends the Stop before it closes, also for a call
        that comes while it blanks the arena. This call returns when the
        other thread lets go of the device, and raises what the Stop
        raised. A call that comes after the port is closed raises
        ``DeviceDisconnected``.
        In a transfer the command that is on the wire is waited for:
        milliseconds, or its reply time when the controller does not
        answer (up to 30 s for a block of a file).
        """
        mine = _WaitingStop()
        try:
            with self._stops_guard:
                self._waiting_stops.append(mine)
            with self._lock:
                # Mine too, unless the thread that had the device sent it.
                self._serve_stops()
                if not mine.done:
                    # Taken off the list by a thread that was interrupted
                    # before it sent the Stop.
                    self._exchange(m.stop_display(), check=True)
                    mine.done = True
        finally:
            with self._stops_guard:
                if mine in self._waiting_stops:
                    self._waiting_stops.remove(mine)
        if mine.error is not None:
            raise mine.error

    def _serve_stops(self) -> list[_WaitingStop]:
        """Send one Stop for all ``stop()`` calls that wait. Call with the lock.

        Returns:
            The calls the Stop was sent for (none: no Stop was sent). What
            the Stop raised (a ``DeviceError``) is given to each of them,
            not raised here. Each is marked done.
        """
        with self._stops_guard:
            waiting, self._waiting_stops = self._waiting_stops, []
        if not waiting:
            return waiting
        try:
            error: DeviceError | None = None
            try:
                self._exchange(m.stop_display(), check=True)
            except DeviceError as exc:
                error = exc
            for call in waiting:
                call.error, call.done = error, True
        except BaseException:
            # Not sent (an interrupt): the calls send it themselves. One
            # that is not done and not on the list (an interrupt before
            # this block) does so too, see stop().
            left = [call for call in waiting if not call.done]
            for call in left:
                call.error = None  # of this try, not of the next
            with self._stops_guard:
                self._waiting_stops[:0] = left
            raise
        return waiting

    @contextlib.contextmanager
    def _transfer_of(self, what: str) -> Iterator[None]:
        """A file transfer that a ``stop()`` of another thread ends.

        Call with the lock. Inside, a command that finds a ``stop()``
        waiting sends the Stop and raises ``TransferStopped`` in place of
        itself.
        """
        outer, self._transfer = self._transfer, what
        try:
            yield
        finally:
            self._transfer = outer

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
                ``displayed`` then equals ``changes`` if none was lost. The
                last frame's record is waited for, a few refresh periods
                at most.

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
                # The frames the run changed to, in order (a frame equal to
                # the one before it is no change). None: frames were
                # skipped, and which were sent is not kept.
                wanted: list[int] | None = None
                if not schedule.skipped:
                    sent_frames = sequence[:sent]
                    previous = [showing, *sent_frames][:sent]
                    wanted = [
                        b for a, b in zip(previous, sent_frames, strict=True) if a != b
                    ]
                    extra["changes"] = len(wanted)
                # The last frame is shown at the next refresh after its
                # command: its record may not be written yet.
                shown: list[FrameRecord] = []
                at = 0  # in wanted: the first change a record can be of
                deadline = (
                    time.monotonic() + LAST_FRAME_REFRESHES / refresh + LAST_FRAME_EXTRA
                )
                while True:
                    for event in self.telemetry.drain():
                        record = event.record
                        if not isinstance(record, FrameRecord):
                            continue
                        if wanted is None:
                            shown.append(record)
                            continue
                        # A record of this run is of a change not yet
                        # found, in the order of the run; changes between
                        # two records were replaced unseen. Others are not
                        # counted: above all the record of the frame asked
                        # for just before the run (the frame on show when
                        # it began), which is written at the next refresh.
                        if not at and record.index == showing:
                            continue
                        try:
                            at = wanted.index(record.index, at) + 1
                        except ValueError:
                            continue
                        shown.append(record)
                    if wanted is not None and at >= len(wanted):
                        break  # the record of the last change is there
                    if time.monotonic() >= deadline:
                        break
                    time.sleep(0.5 / refresh)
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
            self._end_transfer_if_stopped(req)
            return self._exchange(req, check=check, transfer=True)

    def _end_transfer_if_stopped(self, req: Request) -> None:
        """In a file transfer: send the Stop of a ``stop()`` that waits.

        Call with the lock, before ``req`` goes out. In a file transfer a
        stop() of another thread goes first and ends the transfer
        (``TransferStopped``). Outside one it waits for the lock as any
        command does: sent between two commands of one operation, the rest
        of the operation would undo it.
        """
        served = self._serve_stops() if self._transfer is not None else []
        if not served:
            return
        text = (
            f"{self._transfer} ended: stop() was called in another "
            f"thread (0x{req.opcode:02x} was not sent)"
        )
        failed = served[0].error
        if failed is None:
            raise TransferStopped(text)
        stopped = TransferStopped(f"{text}. The Stop itself failed: {failed}")
        stopped.stop_error = failed
        raise stopped from failed

    def _exchange(
        self, req: Request, *, check: bool, transfer: bool = False
    ) -> Response:
        """Send one command and return its reply.

        Callers hold the lock; it is taken again here, which costs nothing.
        ``transfer``: the command may be one of a file transfer, which a
        ``stop()`` that came while the rows were read ends before it.
        """
        with self._lock:
            # Checked under the lock: a reconnect in another thread may have
            # changed what the firmware advertises.
            self._gate(req)
            if not self._transport.is_open:
                raise DeviceDisconnected(f"{self._port_name} is closed")
            self._settle_rows(req.opcode)
            if transfer:
                self._end_transfer_if_stopped(req)
            link = self._transport
            reply = link.request(req.opcode, req.body, timeout=req.timeout)
            if reply.status == ErrorCode.UPLOAD_OPEN and not self._uploading:
                # An upload is open that is not this program's (one that
                # was left behind): it is ended. The command changed
                # nothing, so it is sent once more.
                self._end_left_upload(link)
                reply = link.request(req.opcode, req.body, timeout=req.timeout)
        return m.check(reply) if check else reply

    def _end_left_upload(self, link: Transport, timeout: float | None = None) -> None:
        """Cancel an upload that is open and is not this program's."""
        _log.warning("%s: an upload was left open; it is canceled", self._port_name)
        cancel = m.upload_cancel()
        wait = cancel.timeout if timeout is None else timeout
        m.check(link.request(cancel.opcode, cancel.body, timeout=wait))

    def _upload(
        self, target: int, data: bytes, begun: Callable[[], None] | None = None
    ) -> int:
        """Send a file to the controller in frames: begin, chunks, commit.

        Call with the lock. The target is as it was until the commit; an
        upload that fails is canceled, so that none is left open. ``begun``
        is called when the upload is open: what it raises ends the upload.

        Returns:
            The CRC-32 of the bytes the controller wrote.

        A commit whose reply does not come is sent again: the controller
        then answers with the CRC-32 of the commit it did, or with
        ``ErrorCode.NO_UPLOAD`` when it did none.

        Raises:
            CommandError: The controller refused: a display runs
                (``ErrorCode.DISPLAY_ACTIVE``), there is no card, the bytes
                written do not match (status 7), or the controller knows
                of no commit (``ErrorCode.NO_UPLOAD`` to a commit sent
                again: it was not done, or the controller restarted after
                it): upload again.
            DeviceTimeout: A reply did not come. When it is the commit's,
                twice, whether the file is in place is not known, and the
                text says so: upload again.
            ProtocolError: A reply does not fit the upload.
            TransferStopped: ``stop()`` was called in another thread.
        """
        data = as_bytes(data)
        crc = crc32(data)
        begin = m.upload_begin(target, len(data), crc)
        self._gate(begin)
        # The commit closes the pattern that is open, whatever the target.
        self._frame_count = None
        self._uploading = True
        try:
            with self._transfer_of("upload"):
                largest = m.decode_u16(self._send(begin).payload)
                if not 1 <= largest <= UPLOAD_CHUNK_MAX:
                    raise ProtocolError(f"upload: largest chunk of {largest} bytes")
                if begun is not None:
                    begun()
                offset = jumps = 0
                while offset < len(data):
                    piece = data[offset : offset + largest]
                    reply = self._send_twice(m.upload_chunk(offset, piece))
                    if reply.status == 2:
                        # Not the place the controller is at: it says where.
                        expected = m.decode_u32(reply.payload)
                        jumps += 1
                        if jumps > UPLOAD_JUMPS or expected > len(data):
                            raise ProtocolError(
                                f"upload: sent offset {offset} of {len(data)} "
                                f"bytes, the controller expects {expected}"
                            )
                        offset = expected
                        continue
                    after = m.decode_u32(m.check(reply).payload)
                    if after != offset + len(piece):
                        raise ProtocolError(
                            f"upload: sent {len(piece)} bytes at offset {offset}, "
                            f"the controller is at {after}"
                        )
                    offset = after
                try:
                    # The commit may have been done and its reply lost: a second
                    # one finds no upload open and gets the CRC-32 of the first.
                    done = self._send_twice(m.upload_commit())
                except DeviceTimeout as exc:
                    raise DeviceTimeout(
                        f"upload: {exc}. Whether the file is in place is not "
                        "known: upload again"
                    ) from exc
                stored = m.decode_u32(m.check(done).payload)
        except BaseException as failed:
            # None is left open, whatever failed. After a commit that got no
            # reply this also ends what the controller remembers of it: the
            # way on is a new upload, not a question.
            try:
                # Not through _send, which would end a transfer once more:
                # a Stop that waits goes out first, then the cancel.
                self._serve_stops()
                self._exchange(m.upload_cancel(), check=True)
            except DeviceError as exc:
                failed.add_note(
                    f"The cancel was not confirmed either ({exc}): the "
                    "controller ends the upload after 30 s without a chunk, "
                    "or the next command does."
                )
                if isinstance(failed, TransferStopped):
                    failed.cancel_error = exc
            raise
        finally:
            self._uploading = False
        if stored != crc:
            raise ProtocolError(
                f"stored file CRC 0x{stored:08x} differs from 0x{crc:08x}"
            )
        return stored

    def _send_twice(self, request: Request) -> Response:
        """Send a chunk or the commit; when its reply does not come, once more.

        The controller takes the last chunk a second time without writing
        it twice, and answers with the same offset. To a commit sent again
        it answers with the CRC-32 of the commit it did.
        """
        unanswered = False
        for left in range(CHUNK_TRIES - 1, -1, -1):
            try:
                return self._send(request, check=False)
            except DeviceTimeout:
                if not left:
                    raise
                unanswered = True
            except TransferStopped as stopped:
                if unanswered:
                    stopped.unanswered = request.opcode
                    stopped.add_note(
                        f"0x{request.opcode:02x} had got no reply before "
                        "that: it may have run."
                    )
                raise
        raise AssertionError("unreachable")


def _hello(link: Transport, timeout: float) -> Response:
    """Ask for the controller info: the first command of a connection.

    A controller that holds part of a command from before (a write that
    failed halfway, a program that was stopped) still finds this one: a
    frame is found by its marker and proved by its check sum.

    Raises:
        DeviceTimeout: The controller does not answer (``NO_ANSWER``). The
            earlier request forms are not tried.
    """
    req = m.get_controller_info()
    try:
        return link.request(req.opcode, req.body, timeout=timeout)
    except DeviceTimeout as exc:
        raise DeviceTimeout(f"{link.name}: {NO_ANSWER}") from exc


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

    def download(self, pattern: int | str) -> bytes:
        """Contents of a pattern file, read in blocks; the display must be off.

        Args:
            pattern: File name (``.pat`` optional, case ignored) or id.

        Raises:
            KeyError: If no pattern has that name.
            ProtocolError: The card's files changed while the file was
                read. A pattern given by name is looked up and read again a
                few times first; one given by id is not, since the id may
                name another file by then.
            TransferStopped: ``stop()`` was called in another thread.
        """
        with self._dev._lock, self._dev._transfer_of("read of the card"):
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
                try:
                    data = self._read_blocks_once(pattern_id)
                except CommandError:
                    # The list got shorter under the read? Then the id names
                    # another file now, or none.
                    if self._name_is(pattern_id, wanted):
                        raise
                    data = None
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

        Read in blocks, again if the card's files change meanwhile. The
        display must be off.

        Args:
            text: Read ``MANIFEST.txt`` instead of ``MANIFEST.bin``.

        Raises:
            CommandError: The file is not on the card
                (``ErrorCode.SD_FILE_ERROR``), or there is no card.
            ProtocolError: The card's files changed every time it was read.
            TransferStopped: ``stop()`` was called in another thread.
        """
        index = MANIFEST_TXT_INDEX if text else MANIFEST_BIN_INDEX
        # another command would close the file
        with self._dev._lock, self._dev._transfer_of("read of the card"):
            for _ in range(BLOCK_READ_TRIES):  # the index always names this file
                data = self._read_blocks_once(index)
                if data is not None:
                    return data
        raise ProtocolError(
            "the card's files changed while the manifest was read in blocks"
        )

    def _read_blocks_once(self, index: int) -> bytes | None:
        """Read one file of the card block by block (see ``_read_file``)."""
        read = self._read_file(index)
        return None if read is None else read[0]

    def _read_file(self, index: int) -> tuple[bytes, int] | None:
        """Read one file of the card block by block.

        Every reply names its file, its offset and the number of the card's
        file list. A reply that does not fit the request, or that holds fewer
        bytes than a block of that place in the file, is an error.

        Returns:
            The file and the number of the file list it was read under, or
            None if the file list changed between two blocks (the bytes may
            be of two files).
        """
        # another command would close the file
        with self._dev._lock, self._dev._transfer_of("read of the card"):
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
                    return bytes(data), first.generation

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

        The file goes to the controller in frames and is put in place when
        all of it is there and its check sum fits: until then the card is
        as it was. The display must be off.

        Raises:
            FileExistsError: If the name exists and ``overwrite`` is False.
            CommandError: The controller refused the upload: a display runs
                (``ErrorCode.DISPLAY_ACTIVE``), or there is no card.
            ProtocolError: The card's files changed between the look-up of
                the name and the begin of the upload; nothing was replaced.
            ValueError: If the name is invalid, the pattern does not match
                (or fit) the controller's panel grid, the file is shorter
                than its header says, or the file stores a duty in place of a
                brightness range (an old file) in any of its panels, also
                one of a row the controller does not drive now.
            UnsupportedCommand: If the firmware does not have the brightness
                range (it would play the stored ranges as duties).
            TransferStopped: ``stop()`` was called in another thread before
                the commit was answered: the upload was canceled. The card
                is as it was, unless the commit had been sent and got no
                reply (``unanswered`` on the error is then the commit's
                opcode): the file may be in place.
        """
        if not name.lower().endswith(".pat"):
            raise ValueError(f"pattern file names must end in .pat, got {name!r}")
        # The whole name is checked before a byte goes to the card: a name
        # refused after the upload would leave the staging file behind.
        m.set_pattern_filename(0, name)
        with self._dev._lock:
            # Fitted and checked with the lock: against the controller that
            # then takes the file, not one a reconnect has since replaced.
            if isinstance(data, Pattern):
                shape = self._dev.arena_shape
                grid = (data.arena.rows, data.arena.cols)
                if shape and not self._plays(grid, shape):
                    data = data.fit_to(*shape)
                data = data.to_bytes()
            data = as_bytes(data)
            # The file stores brightness ranges, which firmware without the
            # range would play as duties.
            with self._dev._transfer_of("upload"):
                self._dev._require(Feature.RANGE, "a pattern upload")
                self._dev._gate(m.upload_begin(UPLOAD_TARGET_STAGING, len(data), 0))
                self._check_file(data)
                # A change to the card can close the pattern that is open.
                self._dev._frame_count = None
                existing = self.find(name)
                if existing is not None:
                    if not overwrite:
                        raise FileExistsError(
                            f"pattern {name!r} already exists (id {existing})"
                        )
                    wanted = name.strip().lower()

                    def same_file() -> None:
                        # The controller ties the upload to its list of files as
                        # it is at the begin: the id must name this file then.
                        if not self._name_is(existing, wanted):
                            self._forget_names()
                            raise ProtocolError(
                                f"pattern {existing} is not {name!r} any more: the "
                                "card's files changed. Nothing was replaced"
                            )

                    self._dev._upload(existing, data, same_file)
                    return existing
                self._dev._upload(UPLOAD_TARGET_STAGING, data)
            new_id = self._rename(0, name)
            # A stop() that waits is not kept waiting while the names are
            # read again (a command for each file of the card): its Stop
            # goes out now. One that comes during that reading ends it;
            # the names are then read at the next look-up. The upload is
            # done either way.
            self._dev._serve_stops()
            try:
                with self._dev._transfer_of("reading of the names"):
                    self.refresh()
            except TransferStopped:
                self._forget_names()
            if new_id == 0:
                # The controller lists a fixed number of patterns.
                raise ProtocolError(
                    f"{name!r} is on the card, but the controller's list of "
                    "patterns is full: the file has no id. Delete a pattern "
                    "and restart the controller to list it"
                )
            return new_id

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
            new_id = self._rename(self._id(pattern), name)
            self.refresh()
            return new_id

    def _rename(self, pattern_id: int, name: str) -> int:
        """Send the rename and return the new id. Call with the lock."""
        self._dev._frame_count = None  # as upload
        return m.decode_u16(
            self._dev._send(m.set_pattern_filename(pattern_id, name)).payload
        )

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
        """Erase the whole SD card: patterns, panel firmware and manifests.

        The controller turns every output off first, as ``stop()`` does.
        """
        with self._dev._lock:
            self._dev._frame_count = None  # as upload
            self._dev._send(m.purge_memory())
            self.refresh()

    def archive(self) -> bytes:
        """The SD card contents as a ZIP file; the display must be off.

        Built here from block reads: ``MANIFEST.bin`` and ``MANIFEST.txt``
        where the card has them, then every pattern as
        ``patterns/<file name>``, stored without compression. Read again a
        few times if the card's files change meanwhile.

        Raises:
            ProtocolError: The card's files changed every time it was read,
                or two file names read as the same (names that are not
                ASCII).
            TransferStopped: ``stop()`` was called in another thread.
        """
        # another command would close the file
        with self._dev._lock, self._dev._transfer_of("read of the card"):
            for _ in range(BLOCK_READ_TRIES):
                files = self._read_card()
                if files is not None:
                    break
                self._forget_names()
            else:
                raise ProtocolError(
                    "the card's files changed while the card was read in blocks"
                )
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_STORED) as archive:
            for name, data in files:
                # A fixed date: the same card gives the same bytes.
                archive.writestr(zipfile.ZipInfo(name, (1980, 1, 1, 0, 0, 0)), data)
        return buf.getvalue()

    def _read_card(self) -> list[tuple[str, bytes]] | None:
        """Every file of the card, or None if the file list changed meanwhile."""
        files: list[tuple[str, bytes]] = []
        generations = set()
        absent = []
        for index, name in (
            (MANIFEST_BIN_INDEX, "MANIFEST.bin"),
            (MANIFEST_TXT_INDEX, "MANIFEST.txt"),
        ):
            try:
                read = self._read_file(index)
            except CommandError as err:
                if err.status == ErrorCode.SD_FILE_ERROR:
                    absent.append(index)  # the card has no such file
                    continue
                raise
            if read is None:
                return None
            files.append((name, read[0]))
            generations.add(read[1])
        names = self._read_names()
        for number, name in enumerate(names, start=1):
            try:
                read = self._read_file(number)
            except CommandError:
                # A pattern that went since the names were read?
                if self._read_names() != names:
                    return None
                raise
            if read is None:
                return None
            files.append((f"patterns/{name}", read[0]))
            generations.add(read[1])
        if len(generations) > 1 or self._read_names() != names:
            return None
        for index in absent:  # still not there? (nothing tells of a new one)
            reply = self._dev._send(m.get_pattern_block(index, 0, 1), check=False)
            if reply.status != ErrorCode.SD_FILE_ERROR:
                m.check(reply)
                return None
        members = [member for member, _ in files]
        if len(set(members)) != len(members):
            # A name that is not ASCII is read with a replacement character.
            twice = sorted({n for n in members if members.count(n) > 1})
            raise ProtocolError(
                f"two files of the card read as {twice[0]!r}: an archive "
                "would hold one of them. Download the patterns by id"
            )
        return files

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
            sample = m.decode_analog_cal_sample(self._dev._send(request).payload)
            if (sample.channel, sample.point) != asked:
                raise ProtocolError(
                    f"analog calibration sample: asked for channel {channel} "
                    f"point {asked[1].name}, got channel {sample.channel} "
                    f"point {sample.point.name}"
                )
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

        Every such action is answered with the same record. The record
        must show what this action does.
        """
        with self._dev._lock:
            self._cal_ready(request)
            cal = m.decode_analog_cal(self._dev._send(request).payload)
            if not as_asked(cal):
                raise ProtocolError(
                    "analog calibration: the record in the reply does not "
                    "show what was asked for; read analog_calibration()"
                )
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
        renews the timeout, also one from a sampling thread and a streamed
        frame. A load that can overheat needs its own cutoff.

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
                then not known.
            ProtocolError: The reply does not have the number of bytes
                asked for.
        """
        reply = self._dev._send(m.i2c_transfer(address, write, read))
        if len(reply.payload) != read:
            raise ProtocolError(
                f"I2C transfer: asked for {read} bytes, got {len(reply.payload)}"
            )
        return reply.payload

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

    def link_counters(self) -> LinkCounters:
        """What the controller counted on the link since it started.

        Commands run, bad frames (check sum, length or escape wrong),
        frames that the next one ended before their last byte, commands
        refused before they ran, bytes outside good frames, replies sent
        and replies dropped (not read for 1 s). For this side of the link
        see ``Device.stale_replies`` and ``Device.discarded_bytes``.
        """
        return m.decode_link_counters(self._dev._send(m.get_link_counters()).payload)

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
            TransferStopped: ``stop()`` was called in another thread.
        """
        with self._dev._lock:
            return self._dev._upload(UPLOAD_TARGET_FIRMWARE, image)

    def info(self) -> FirmwareImageInfo | None:
        """Footer of the stored image, or None if no image is stored."""
        reply = self._dev._send(m.get_firmware_info(), check=False)
        if reply.status == 1 and reply.text == "No firmware image present":
            return None
        return m.decode_firmware_info(m.check(reply).payload)

    def program(self, panel_number: int) -> str:
        """Flash one panel from the stored image and return the controller's report.

        The controller turns every output off first, as ``stop()`` does.
        """
        return self._dev._send(m.program_panel(panel_number)).text

    def verify(self, panel_number: int) -> PanelCheck:
        """Check whether a panel runs the stored image.

        The controller turns every output off first, as ``stop()`` does.
        """
        reply = self._dev._send(m.verify_panel(panel_number), check=False)
        if reply.status not in (0, 1) or reply.text.startswith(NOT_STARTED):
            # Not a result: the check did not run (Analog Out did not
            # answer when the outputs were turned off).
            m.check(reply)
        return PanelCheck(matches=reply.ok, message=reply.text)


#: Times the panel inventory is read again when it changes between two pages.
INVENTORY_TRIES = 3
#: How a refusal begins when a command did not begin (outputs not off).
NOT_STARTED = "Not started"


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

        Stop the display first; the controller turns every output off
        before the scan, as ``stop()`` does. With ``PanelScan.FINGERPRINT`` or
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
            # Outside the handler below: when this fails, the query was not
            # sent, and the display that may run is left alone.
            self._dev._settle_rows()
            try:
                return self._dev._send(request)
            except (CommandError, DeviceTimeout) as err:
                if isinstance(err, DeviceTimeout) or "no valid reply" in err.message:
                    self._dark_frames(err)
                raise

    def _dark_frames(self, err: DeviceError) -> None:
        """Send the panels dark frames after ``err``, which the caller raises.

        A panel that was asked and gave no valid reply may still wait to be
        read, and would lose the next message sent to it. A failure of the
        dark frames becomes a note on ``err``.
        """
        try:
            self._dev._send(m.all_off())
        except DeviceError as second:
            err.add_note(f"The dark frames were not confirmed either: {second}")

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
            self._dev._settle_rows()  # so that a failure below is the write's own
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
                # A reply that cannot be read, or is for other panels. What
                # the panels took is not known.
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
        """A one-panel reply names its panel: refuse one for another panel."""
        if got != asked:
            raise ProtocolError(
                f"panel {what}: asked for panel {asked}, got panel {got}"
            )
