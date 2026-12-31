"""Serial transport: the one place where bytes are written to and read from the port.

[`Transport`][arena_interface.transport.Transport] wraps a pyserial-like port
and provides request/response exchanges on top of
[`framing`][arena_interface.framing]:

* [`request`][arena_interface.transport.Transport.request]: send a frame and
  wait for the response whose echo opcode matches;
* [`request_bulk_read`][arena_interface.transport.Transport.request_bulk_read]:
  the same, then receive the raw bytes that follow a size header (0x84, 0x8A);
* [`request_bulk_write`][arena_interface.transport.Transport.request_bulk_write]:
  send a header plus a raw payload, then wait for the response (0x85, 0xE0).

The protocol has no request id, so exchanges are strictly one at a time. A
lock serialises them, which makes a ``Transport`` safe to share between
threads (each call is atomic; sequences of calls are not).

A reply that does not come in time may still come later, and nothing in it
says which request it answers. After a timeout the transport therefore waits,
before the next exchange, until the controller has sent nothing but text
lines for [`RESYNC_QUIET`][arena_interface.transport.RESYNC_QUIET] seconds,
and drops what arrives meanwhile (see
[`resync`][arena_interface.transport.Transport.resync]). Then it sends a
request of its own (the ``marker``, if it was given one) and waits for the
answer: the controller answers in the order it receives, so every earlier
reply has then come. This covers a reply that is late. The marker is a
request of another command than the ones that timed out, so that its answer
cannot be the late reply itself.

Where the transport can no longer know what the next bytes mean, it closes
the port instead of going on: after a write that timed out or was
interrupted (the controller may hold part of a request and would take the
next command as the rest), after a bulk transfer that failed (raw bytes
of a file may still arrive, and they can look like replies), and when part
of a reply came and the rest did not (the rest, if it came later, would be
read as replies). Nothing more is sent then, not by ``Device.close``
either; connect again.

Traffic is logged at DEBUG level on the ``arena_interface.transport`` logger.
Diagnostic text lines from DEBUG_SERIAL firmware builds are logged at INFO
level on ``arena_interface.firmware``. A ``trace`` function given to the
transport receives the same traffic as bytes (see
[`TraceHook`][arena_interface.transport.TraceHook]).
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Callable
from types import TracebackType
from typing import NoReturn, Protocol

import serial

from .errors import DeviceDisconnected, DeviceNotFound, DeviceTimeout
from .framing import (
    DIAGNOSTIC_SENTINEL,
    MAX_BINARY_LENGTH,
    DiagnosticLine,
    FrameReader,
    Response,
)

__all__ = [
    "DEFAULT_BULK_IDLE_TIMEOUT",
    "DEFAULT_TIMEOUT",
    "RESYNC_LIMIT",
    "RESYNC_QUIET",
    "SerialPortLike",
    "TraceHook",
    "Transport",
]

_log = logging.getLogger(__name__)
_device_log = logging.getLogger("arena_interface.firmware")

#: Default time (s) to wait for a response.
DEFAULT_TIMEOUT = 1.0
#: Default time (s) a bulk transfer may go without receiving a byte.
DEFAULT_BULK_IDLE_TIMEOUT = 5.0
#: Port read timeout (s): how long one read() blocks waiting for data.
POLL_INTERVAL = 0.01
#: Port write timeout (s).
WRITE_TIMEOUT = 5.0
#: Size of the bulk-transfer size header payload (u64).
_BULK_SIZE_BYTES = 8
#: Chunk size for writing bulk payloads.
_WRITE_CHUNK = 64 * 1024
#: Longest hex dump written to the traffic log.
_LOG_LIMIT = 48
#: Longest time (s) spent reading the port's input buffer empty before it is reset.
_DRAIN_TIME = 0.25
#: Most bytes of one item that is not whole yet: a reply has 199 at most, a
#: text line of the firmware fewer than 256. More is neither.
_HELD_MAX = 1024

RESYNC_QUIET = 0.3
"""Seconds without a byte from the controller (text lines of a debug build
aside) after which the line counts as quiet again, following an exchange that
timed out."""
RESYNC_LIMIT = 3.0
"""Longest time (s) to wait for a quiet line."""
MARKER_TIMEOUT = 5.0
"""Longest time (s) to wait for the answer to the marker request that follows
an exchange that timed out (see ``Transport.marker``)."""

TraceHook = Callable[[str, bytes], None]
"""A function ``trace(kind, data)`` that is given all bytes that cross the port.

``kind`` says what ``data`` is:

* ``"tx"``: a request frame (or the header of a bulk write), before it is
  written;
* ``"tx-raw"``: raw bytes of a bulk write, in chunks;
* ``"rx"``: one response frame, ``[length, status, echo, payload...]``, also
  one that is skipped because it answers an earlier request;
* ``"rx-raw"``: raw bytes of a bulk read, in chunks;
* ``"text"``: one text line of the firmware, ``0xFF ... newline``;
* ``"drop"``: bytes that were received and thrown away (not a valid frame,
  left over after a timeout, or received while waiting for a quiet line).

Events come in the order in which the transport handles the bytes. That is
the order on the wire, with one exception: the transport reads only during an
exchange, so what the controller sends between two exchanges (text of a debug
build) is reported after the ``"tx"`` of the next one, and what is still
unread when the port is closed is not reported. For proof of what was on the
wire, byte for byte, record in a port object of your own (see
[`SerialPortLike`][arena_interface.transport.SerialPortLike]).

The function is called with the transport's lock held and inside the
exchange: it must not use the transport or the device (that would block for
good), and the time it takes delays the exchange, so a display that is paced
by the computer slows down with a slow function. If it raises, the error is
logged and the exchange goes on.
"""


class SerialPortLike(Protocol):
    """The subset of ``serial.Serial`` used by the transport.

    ``arena_interface.testing.FakePort`` implements it for tests and examples.
    A port object of your own works as well (a link to another simulated
    controller, a recording wrapper): ``read`` must return after at most
    ``timeout`` seconds, with ``b""`` when nothing came (the transport sets
    ``timeout`` to 10 ms); ``write`` returns how many bytes it took (the
    transport sends the rest again) or None for all; bytes must arrive in the
    order the other side sent them; and a failed link must raise ``OSError``
    or ``serial.SerialException``, which the transport reports as
    [`DeviceDisconnected`][arena_interface.errors.DeviceDisconnected].
    """

    timeout: float | None

    @property
    def in_waiting(self) -> int:
        """Number of bytes ready to read."""
        ...

    def read(self, size: int = 1) -> bytes:
        """Read up to ``size`` bytes, blocking at most ``timeout`` seconds."""
        ...

    def write(self, data: bytes, /) -> int | None:
        """Write bytes."""
        ...

    def reset_input_buffer(self) -> None:
        """Discard bytes received but not yet read."""
        ...

    def close(self) -> None:
        """Release the port."""
        ...


def _whole_command(frame: bytes | None) -> bytes | None:
    """Check a marker request: one whole command with a length byte."""
    if frame is None:
        return None
    frame = bytes(frame)
    if (
        len(frame) < 2
        or not 1 <= frame[0] <= MAX_BINARY_LENGTH
        or frame[0] != len(frame) - 1
    ):
        # Part of a command would make the controller take the next request
        # as the rest of it; a first byte above the largest length starts a
        # stream frame or raw bytes, which are read by other rules.
        raise ValueError(
            f"marker must be one whole command [length, opcode, ...], "
            f"got {frame.hex(' ')!r}"
        )
    return frame


def _hex(data: bytes) -> str:
    if len(data) <= _LOG_LIMIT:
        return data.hex(" ")
    return f"{data[:16].hex(' ')} ... ({len(data)} bytes)"


class Transport:
    """Request/response exchanges with the controller over one serial port.

    Args:
        port: An open pyserial-like port. The transport sets its read timeout
            and takes ownership: closing the transport closes the port.
        name: Port name used in log and error messages.
        trace: A function that is given all traffic as bytes (see
            [`TraceHook`][arena_interface.transport.TraceHook]). It can also be
            set or replaced later through the ``trace`` attribute.
        marker: A complete request that the controller answers at once in
            every state, with nothing else changed (see the ``marker``
            attribute). None for no marker.
        marker_alt: A second such request, of another command (see the
            ``marker_alt`` attribute).

    Wrapping a port sends nothing and reads nothing.

    Example:
        >>> from arena_interface.framing import encode_binary
        >>> with Transport.open("/dev/ttyACM0") as t:  # doctest: +SKIP
        ...     reply = t.request(encode_binary(0x17), expect=0x17)
        ...     print(int.from_bytes(reply.payload, "little"), "Hz")
    """

    def __init__(
        self,
        port: SerialPortLike,
        *,
        name: str | None = None,
        trace: TraceHook | None = None,
        marker: bytes | None = None,
        marker_alt: bytes | None = None,
    ) -> None:
        """Wrap an already open port."""
        self._port: SerialPortLike | None = port
        self.name = name or str(getattr(port, "port", None) or "<port>")
        self.trace: TraceHook | None = trace
        """Function that is given all traffic as bytes, or None."""
        self._marker: bytes | None = None
        self._marker_alt: bytes | None = None
        self.marker = marker
        self.marker_alt = marker_alt
        self._reader = FrameReader(on_drop=self._dropped)
        self._lock = threading.Lock()
        # True after an exchange that timed out, until the line is known to
        # carry no reply to it any more.
        self._unsettled = False
        # Number of the request sent last (markers count).
        self._sent = 0
        # The requests whose reply may still come (they timed out, or were
        # interrupted) since the line was last known clean: for each opcode
        # the number of the latest such request.
        self._late: dict[int, int] = {}
        # The marker requests that were sent and not answered yet, in the
        # order sent: (opcode, number).
        self._markers_out: list[tuple[int, int]] = []
        # The commands a request of which timed out, after which the line
        # was only known quiet: a reply of such a command may come at any
        # time. A marker of it proves nothing, and a reply of it cannot be
        # told from the reply to a later request.
        self._spent: set[int] = set()
        port.timeout = POLL_INTERVAL

    @property
    def marker(self) -> bytes | None:
        """Request sent after an exchange that timed out, or None.

        Replies carry no request number, so a reply that comes late would
        be taken for the reply to the next request of its command. The
        controller answers requests in the order it received them. So after
        a timeout, and once the line is quiet, the transport sends this
        request and waits for its answer before it sends anything else: when
        that answer is here, the reply to every request sent before it has
        come too, and was dropped.

        The answer must not be one that could be a late reply itself. So
        the transport sends this request only if no request of the same
        command timed out before, and no marker of that command is still
        without its answer; otherwise it sends ``marker_alt``. Give both.

        While a marker has not been answered, nothing else is sent (a
        request with ``settle=False`` aside). The next exchange sends the
        other marker, if that one is free, and waits for its answer, which
        proves as much; this is how the transport gets going again after a
        controller that was away for a moment and never saw the first
        marker. With no marker left to send, each exchange waits again for
        the answer to the marker sent last and fails with ``DeviceTimeout``
        without it: connect again then.

        If no marker can serve when one is needed (none was given, or a
        request of each marker's command has timed out), the quiet line is
        all the transport goes by. A marker whose command timed out then
        stays out of use, also after later timeouts, until the answer to
        the other marker has come or the port is opened anew: a late reply
        of its command would pass for its answer. Every command a request of
        which timed out is remembered for as long (``reply_pending``).

        The request must be a read that the firmware answers in every
        state, with no effect on the controller. A whole command,
        ``[length, opcode, ...]``.
        """
        return self._marker

    @marker.setter
    def marker(self, frame: bytes | None) -> None:
        self._marker = _whole_command(frame)

    @property
    def marker_alt(self) -> bytes | None:
        """A second marker request, of another command than ``marker``, or None.

        Sent in place of ``marker`` when that one cannot serve (see there).
        """
        return self._marker_alt

    @marker_alt.setter
    def marker_alt(self, frame: bytes | None) -> None:
        self._marker_alt = _whole_command(frame)

    @property
    def marker_unanswered(self) -> bool:
        """A marker request is on its way and not answered yet.

        Until an answer comes, each exchange waits for it and sends at most
        another marker (a request with ``settle=False`` aside).
        """
        return bool(self._markers_out)

    def reply_pending(self, opcode: int) -> bool:
        """A request of this command timed out, and its reply may still come.

        Before the next exchange has settled the line, and after it when
        the quiet line was all there was to go by (see ``marker``). A reply
        to a request of the command that is sent now can then be that
        earlier one, where the reply itself does not tell them apart.
        """
        with self._lock:
            return opcode in self._late or opcode in self._spent

    @classmethod
    def open(
        cls,
        port_name: str,
        *,
        baudrate: int = 115200,
        trace: TraceHook | None = None,
        marker: bytes | None = None,
        marker_alt: bytes | None = None,
    ) -> Transport:
        """Open a serial port by name.

        Args:
            port_name: OS port name, e.g. ``"/dev/ttyACM0"`` or ``"COM5"``.
            baudrate: Ignored by the device (USB CDC); kept for completeness.
            trace: A function that is given all traffic as bytes.
            marker: Request sent after an exchange that timed out (see the
                ``marker`` attribute).
            marker_alt: A second such request (see ``marker_alt``).

        Returns:
            A connected transport.

        Raises:
            DeviceNotFound: If the port does not exist or cannot be opened.
        """
        # Before the port is opened: a wrong marker must not leave it open.
        marker, marker_alt = _whole_command(marker), _whole_command(marker_alt)
        try:
            port = serial.Serial(
                port_name,
                baudrate=baudrate,
                timeout=POLL_INTERVAL,
                write_timeout=WRITE_TIMEOUT,
            )
        except (serial.SerialException, OSError, ValueError) as exc:
            raise DeviceNotFound(f"cannot open {port_name}: {exc}") from exc
        return cls(
            port, name=port_name, trace=trace, marker=marker, marker_alt=marker_alt
        )

    # -- lifecycle --------------------------------------------------------

    @property
    def is_open(self) -> bool:
        """True until the transport is closed or the connection is lost."""
        return self._port is not None

    def close(self) -> None:
        """Close the port. Safe to call more than once."""
        port, self._port = self._port, None
        if port is not None:
            try:
                port.close()
            except (serial.SerialException, OSError) as exc:  # pragma: no cover
                _log.debug("error closing %s: %s", self.name, exc)

    def __enter__(self) -> Transport:
        """Return self; the port is already open."""
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        """Close the port."""
        self.close()

    # -- exchanges --------------------------------------------------------

    def request(
        self,
        frame: bytes,
        *,
        expect: int,
        timeout: float = DEFAULT_TIMEOUT,
        settle: bool = True,
    ) -> Response:
        """Send a frame and return the device's response to it.

        Responses whose echo opcode differs from ``expect`` are late replies to
        an earlier request; they are logged and skipped. If the exchange
        before this one timed out, the transport first waits for a quiet line
        (see [`resync`][arena_interface.transport.Transport.resync]) and then
        for the answer to its marker request (see ``marker``), so that a late
        reply to that exchange is not taken for the reply to this one. If
        the line does not go quiet, or the marker is not answered, the
        request is not sent; the next exchange tries again.

        Args:
            frame: Complete request frame.
            expect: Opcode the response must echo.
            timeout: Seconds to wait for the response.
            settle: False sends at once, also after a timeout (for a caller
                that repeats one request until it is answered, and for a last
                command before the port is closed). The reply may then be one
                to an earlier request.

        Returns:
            The response (any status; the caller interprets it).

        Raises:
            DeviceTimeout: If no matching response arrives in time. Whether
                the controller received and carried out the request is then
                not known. Also if, after an earlier timeout, the controller
                keeps sending or does not answer the marker request; the
                request was then not sent.
            DeviceDisconnected: If the port fails.
        """
        with self._lock:
            if settle:
                self._settle_if_needed()
            self._sent += 1
            self._write(frame)
            return self._await_reply(expect, timeout)

    def settle(self) -> None:
        """Recover now from an exchange that timed out, if one did.

        What the next exchange would do first (see ``request``). For a
        caller that times its own exchange and does not want the recovery
        in that time.

        Raises:
            DeviceTimeout: As ``request``, for the recovery.
            DeviceDisconnected: If the port fails.
        """
        with self._lock:
            self._settle_if_needed()

    def request_bulk_read(
        self,
        frame: bytes,
        *,
        expect: int,
        timeout: float = DEFAULT_TIMEOUT,
        idle_timeout: float = DEFAULT_BULK_IDLE_TIMEOUT,
    ) -> tuple[Response, bytes]:
        """Send a frame, then receive a size-prefixed raw byte stream.

        The device first answers with a normal response whose payload is the
        size (u64 LE), then sends that many raw bytes. A failed request
        (non-zero status) has no raw part.

        Args:
            frame: Complete request frame.
            expect: Opcode the response must echo.
            timeout: Seconds to wait for the size header.
            idle_timeout: Seconds the raw stream may stall before giving up.

        Returns:
            The header response and the raw bytes (empty on failure).

        Raises:
            DeviceTimeout: If the header does not arrive, or the stream stalls
                before all bytes are received. The port is then closed: raw
                bytes may still arrive, and they cannot be told from replies.
            DeviceDisconnected: If the port fails.
        """
        with self._lock:
            self._settle_if_needed()
            self._write(frame)
            try:
                # The raw bytes follow the header at once: take no text after it.
                header = self._await_response(expect, timeout, text_after=False)
                if not header.ok or len(header.payload) < _BULK_SIZE_BYTES:
                    return header, b""
                size = int.from_bytes(header.payload[:_BULK_SIZE_BYTES], "little")
                return header, self._read_raw(size, idle_timeout)
            except BaseException as exc:
                self._give_up(exc, "raw bytes of the transfer may still arrive")

    def request_bulk_write(
        self,
        header: bytes,
        data: bytes,
        *,
        expect: int,
        timeout: float = DEFAULT_TIMEOUT,
    ) -> Response:
        """Send a header and a raw payload, then return the device's response.

        The device answers only after it has read the whole payload.

        Args:
            header: Opcode-first command header.
            data: Raw payload following the header.
            expect: Opcode the response must echo.
            timeout: Seconds to wait for the response once all data is written.

        Returns:
            The response.

        Raises:
            DeviceTimeout: If no response arrives in time. The port is then
                closed: the controller may still wait for bytes of the
                payload, and would take the next command for them.
            DeviceDisconnected: If the port fails or a write times out.
        """
        with self._lock:
            self._settle_if_needed()
            self._write(header)
            try:
                view = memoryview(data)
                for start in range(0, len(view), _WRITE_CHUNK):
                    self._write(bytes(view[start : start + _WRITE_CHUNK]), raw=True)
                _log.debug("-> %d raw bytes", len(data))
                return self._await_response(expect, timeout)
            except BaseException as exc:
                self._give_up(exc, "the controller may still wait for the payload")

    def discard_input(self) -> int:
        """Drop all received but unprocessed bytes; return how many were dropped."""
        with self._lock:
            return self._discard_input()

    def resync(self, quiet: float = RESYNC_QUIET, limit: float = RESYNC_LIMIT) -> bool:
        """Drop what the controller sends until it has sent nothing for a while.

        Use it after an exchange went wrong, when a reply may still be on its
        way: replies carry no request number, so a late one would otherwise be
        taken for the reply to the next request of the same command. The
        transport does this by itself before the first exchange after a
        timeout; call it yourself to do it at a time of your choosing, or
        with other times. Text lines of a debug build are logged as always
        and do not count: such a build may print all the time.

        By itself it cannot help when the controller answers later than
        ``quiet`` seconds after the last byte it sent: that is what the
        marker request is for, which the transport sends before the next
        exchange after a timeout, and after a call of this method (see
        ``marker``). While a marker is on its way, this method waits for its
        answer instead (up to ``limit`` seconds) and drops nothing unread;
        with that answer the line is known clean, and the next exchange
        sends no marker. It does not complete a request the controller
        received only in part.

        Args:
            quiet: Seconds without a byte after which the line counts as quiet.
            limit: Longest time to wait in all.

        Returns:
            True if the line went quiet (or the marker on its way was
            answered); False if bytes that are not text kept coming for
            ``limit`` seconds (a download that is still running), or that
            marker was not answered. The next exchange then waits again, and fails with
            [`DeviceTimeout`][arena_interface.errors.DeviceTimeout] without
            sending if the line is still not quiet.

        Raises:
            ValueError: If the times are not positive numbers, or ``limit``
                is shorter than ``quiet``.
            DeviceTimeout: If part of a reply came and then nothing. The
                port is closed then: the rest of that reply, if it still
                came, could not be told from a reply.
            DeviceDisconnected: If the port fails.
        """
        if not (math.isfinite(quiet) and math.isfinite(limit) and 0 < quiet <= limit):
            raise ValueError(
                f"quiet and limit must be positive, quiet <= limit; "
                f"got {quiet}, {limit}"
            )
        with self._lock:
            if self._markers_out:
                # Dropping input unread could take the marker's answer away:
                # wait for that answer, which says more than a quiet line.
                try:
                    self._await_marker(limit)
                except DeviceTimeout:
                    return False
                return True
            went_quiet = self._settle(quiet, limit)
            if self._marker is not None or self._marker_alt is not None:
                # The caller says a reply may still be on its way: the next
                # exchange asks for the marker first.
                self._unsettled = True
            return went_quiet

    # -- internals --------------------------------------------------------

    def _require_port(self) -> SerialPortLike:
        if self._port is None:
            raise DeviceDisconnected(f"{self.name} is closed")
        return self._port

    def _trace(self, kind: str, data: bytes) -> None:
        hook = self.trace
        if hook is None or not data:
            return
        try:
            hook(kind, bytes(data))
        except Exception:
            _log.exception("the trace function failed (%s, %d bytes)", kind, len(data))

    def _dropped(self, data: bytes) -> None:
        self._trace("drop", data)

    def _write(self, data: bytes, *, raw: bool = False) -> None:
        port = self._require_port()
        if not raw:
            _log.debug("-> %s", _hex(data))
        self._trace("tx-raw" if raw else "tx", data)
        try:
            view = memoryview(data)
            while len(view):
                # A port may take only part of the bytes (pyserial takes all).
                taken = port.write(bytes(view) if len(view) < len(data) else data)
                if taken is None:
                    break
                if taken <= 0:
                    raise OSError("the port took no bytes")
                view = view[taken:]
        except serial.SerialTimeoutException as exc:
            # Part of the request may be out: the controller would take the
            # next command as the rest of it.
            self.close()
            raise DeviceDisconnected(
                f"write to {self.name} timed out; the connection was closed, "
                "because the controller may hold part of a request"
            ) from exc
        except (serial.SerialException, OSError) as exc:
            self._lost(exc)
        except BaseException:
            self.close()  # interrupted in the middle of a request
            raise

    def _give_up(self, exc: BaseException, why: str) -> NoReturn:
        """Close after a bulk exchange failed; the bytes that follow mean nothing."""
        was_open = self.is_open
        self.close()
        if isinstance(exc, DeviceTimeout) and was_open:
            raise DeviceTimeout(
                f"{exc}; the connection was closed, because {why}"
            ) from exc
        raise exc

    def _await_reply(self, expect: int, timeout: float) -> Response:
        """Wait for the reply to an ordinary request that was just written."""
        # Set until the reply is here: a timeout or an interrupt leaves a reply
        # on its way, which the next exchange must not take for its own.
        self._unsettled = True
        earlier = expect in self._late  # a request of this command timed out
        self._late[expect] = self._sent
        reply = self._await_response(expect, timeout)
        if not earlier:
            del self._late[expect]
        # else: the reply may be the one to that request, and the one to
        # this request still on its way.
        # After requests sent with settle=False, replies to earlier ones may
        # still come, and a marker may still be out.
        self._unsettled = bool(self._late or self._markers_out)
        return reply

    def _read_some(self) -> bytes:
        port = self._require_port()
        try:
            waiting = port.in_waiting
            data = port.read(waiting if waiting > 0 else 1)
        except (serial.SerialException, OSError) as exc:
            self._lost(exc)
        return data

    def _lost(self, exc: BaseException) -> NoReturn:
        self.close()
        raise DeviceDisconnected(f"connection to {self.name} lost: {exc}") from exc

    def _text(self, item: DiagnosticLine) -> None:
        _device_log.info("%s", item.text)
        self._trace("text", item.raw)

    def _await_response(
        self, expect: int, timeout: float, *, text_after: bool = True
    ) -> Response:
        """Wait for the response that echoes ``expect``.

        At a timeout, what was received of a reply that is not whole yet
        stays in the reader: the rest completes it when it comes. Dropped,
        that rest would be read as replies of its own.
        """
        deadline = time.monotonic() + timeout
        while True:
            item = self._reader.next()
            if isinstance(item, Response):
                _log.debug(
                    "<- status=%d opcode=0x%02x payload=%s",
                    item.status,
                    item.opcode,
                    _hex(item.payload),
                )
                self._trace("rx", item.frame)
                if item.opcode == expect:
                    # Text that came in with the response belongs before the
                    # next request, in the log and in a trace.
                    while text_after and (line := self._reader.next_text()):
                        self._text(line)
                    return item
                _log.warning(
                    "skipping stale response for 0x%02x (waiting for 0x%02x)",
                    item.opcode,
                    expect,
                )
                self._marker_seen(item.opcode)
                continue
            if isinstance(item, DiagnosticLine):
                self._text(item)
                continue
            self._check_held()
            if time.monotonic() >= deadline:
                held = len(self._reader)
                raise DeviceTimeout(
                    f"no response to 0x{expect:02x} from {self.name} within "
                    f"{timeout:g} s"
                    + (f" (part of a reply came: {held} byte(s))" if held else "")
                )
            self._reader.feed(self._read_some())

    def _read_raw(self, size: int, idle_timeout: float) -> bytes:
        chunks = [self._reader.take_raw(size)]
        self._trace("rx-raw", chunks[0])
        received = len(chunks[0])
        last_progress = time.monotonic()
        while received < size:
            data = self._read_some()
            if data:
                chunk = data[: size - received]
                self._trace("rx-raw", chunk)
                chunks.append(chunk)
                received += len(chunk)
                if len(chunk) < len(data):  # pragma: no cover - device never does this
                    self._reader.feed(data[len(chunk) :])
                last_progress = time.monotonic()
            elif time.monotonic() - last_progress >= idle_timeout:
                self._discard_input()
                raise DeviceTimeout(
                    f"bulk transfer from {self.name} stalled: received {received} "
                    f"of {size} bytes"
                )
        _log.debug("<- %d raw bytes", received)
        return b"".join(chunks)

    def _discard_input(self) -> int:
        held = self._drain()
        self._trace("drop", held)
        return len(held)

    def _drain(self) -> bytes:
        """Take all bytes received so far off the reader and the port."""
        held = self._reader.take_raw(len(self._reader))
        port = self._port
        if port is not None:
            try:
                # Read rather than reset, so that a trace shows the bytes.
                deadline = time.monotonic() + _DRAIN_TIME
                while (waiting := port.in_waiting) > 0:
                    read = port.read(waiting)
                    held += read
                    if not read or time.monotonic() >= deadline:
                        break
                unseen = port.in_waiting
                if unseen > 0:  # a port that never runs empty
                    _log.warning(
                        "%d more byte(s) from %s discarded unread", unseen, self.name
                    )
                port.reset_input_buffer()
            except (serial.SerialException, OSError) as exc:
                self._lost(exc)
        return held

    def _settle_if_needed(self) -> None:
        # More than one round only after a request that was sent with
        # settle=False while a marker was out, and timed out: the marker's
        # answer says nothing about that request.
        while self._unsettled:
            if not self._markers_out:
                self._quiet_line()
            # else: a marker is on its way, and no input is dropped unread.
            # With part of a reply here (a marker's answer that is not whole
            # yet), nothing is sent that would be answered behind it: the
            # answer to that would be read as the rest.
            marker = None if len(self._reader) else self._free_marker()
            if marker is not None:
                # The line was quiet for a moment, which does not say that no
                # reply is still to come. The answer to the marker does: the
                # controller answers in the order it received. After a marker
                # that was not answered, the other one: the controller may
                # never have seen the first (it was starting, say), and the
                # answer to the second proves as much, for it was sent later.
                self._sent += 1
                self._write(marker)
                self._markers_out.append((marker[1], self._sent))
            elif not self._markers_out:
                # No marker to send: the quiet line is all there is to go by.
                # It does not prove that the replies have come. So a marker
                # whose command timed out stays out of use: its late reply
                # would pass for the answer to it, after a later timeout.
                markers = {
                    marker[1]
                    for marker in (self._marker, self._marker_alt)
                    if marker is not None
                }
                if (markers & set(self._late)) - self._spent:
                    _log.warning(
                        "%s: no marker request can serve after this timeout; "
                        "going by the quiet line",
                        self.name,
                    )
                # Every command, not the markers' only: its late reply would
                # pass for the reply to a later request of it too.
                self._spent |= set(self._late)
                self._late.clear()
                self._unsettled = False
                return
            # else: every marker is on its way. The answer to the one sent
            # last is still the proof. A marker of a command that has one out
            # is not sent again: the two answers could not be told apart, and
            # the earlier one, taken for the later one's, would leave an
            # answer on its way, which a later timeout would take for its
            # proof.
            self._await_marker(MARKER_TIMEOUT)

    def _free_marker(self) -> bytes | None:
        """The marker to send now, or None.

        One whose answer cannot be mistaken: no request of its command timed
        out since the line was last clean, and no marker of its command is
        still without its answer.
        """
        out = {opcode for opcode, _ in self._markers_out}
        for marker in (self._marker, self._marker_alt):
            if (
                marker is not None
                and marker[1] not in self._late
                and marker[1] not in self._spent
                and marker[1] not in out
            ):
                return marker
        return None

    def _marker_seen(self, opcode: int) -> None:
        """A reply that was not waited for: the answer to a marker, if it is one.

        The answer of a marker can come while a request sent with
        ``settle=False`` waits for its reply. It proves what an answer
        proves that was waited for, and it is not waited for again.
        """
        if opcode in self._late:
            return  # it may be the reply to a request of that command
        for i, (marker, number) in enumerate(self._markers_out):
            if marker == opcode:
                del self._markers_out[: i + 1]
                self._late = {
                    op: sent for op, sent in self._late.items() if sent > number
                }
                self._spent.clear()
                return

    def _quiet_line(self) -> None:
        if not self._settle(RESYNC_QUIET, RESYNC_LIMIT):
            raise DeviceTimeout(
                f"{self.name} keeps sending after an exchange that timed out; "
                "nothing was sent"
            )

    def _await_marker(self, timeout: float) -> None:
        """Wait for the answer to the marker sent last.

        That answer came after the replies to everything sent before the
        marker, the earlier markers included (or those never reached the
        controller). It says nothing about a request sent after it (one
        with ``settle=False``): such a request stays on the list.
        """
        opcode, number = self._markers_out[-1]
        try:
            self._await_response(opcode, timeout)
        except DeviceTimeout as exc:
            raise DeviceTimeout(
                f"{self.name} does not answer after an exchange that timed out; "
                "nothing else was sent"
            ) from exc
        self._markers_out.clear()
        self._spent.clear()
        self._late = {op: sent for op, sent in self._late.items() if sent > number}
        self._unsettled = bool(self._late)

    def _check_held(self) -> None:
        """Close the port when more is held than a reply or a text line has.

        Call when the reader has no whole item. What is held is then
        neither a reply nor a text line, and what follows it could not be
        understood.
        """
        if len(self._reader) > _HELD_MAX:
            self._trace("drop", self._reader.take_raw(len(self._reader)))
            self.close()
            raise DeviceTimeout(
                f"{self.name} sends bytes that are neither replies nor text "
                "lines; the connection was closed"
            )

    def _settle(self, quiet: float, limit: float) -> bool:
        """Drop input until none came for ``quiet`` seconds (``limit`` in all).

        Text lines of the firmware are logged, not dropped, and do not count
        as input: a debug build may print all the time.
        """
        start = time.monotonic()
        last_other = last_byte = start
        dropped = 0
        went_quiet = False
        while True:
            # First what is here already, then what still arrives. Read as
            # replies and text lines, not as loose bytes: a reply that is
            # not whole yet must stay in one piece.
            junk = self._reader.discarded
            while (item := self._reader.next()) is not None:
                if isinstance(item, DiagnosticLine):
                    self._text(item)
                else:
                    self._trace("drop", item.frame)
                    dropped += len(item.frame)
                    last_other = time.monotonic()
            if self._reader.discarded != junk:  # bytes that are no reply
                dropped += self._reader.discarded - junk
                last_other = time.monotonic()
            now = time.monotonic()
            if now - last_other >= quiet and (
                not len(self._reader) or now - last_byte >= quiet
            ):
                went_quiet = True
                break
            self._check_held()
            if now - start >= limit:
                break
            data = self._read_some()
            if data:
                last_byte = time.monotonic()
                self._reader.feed(data)
        if went_quiet and len(self._reader):
            # Something that is not whole, and nothing more came.
            held = self._reader.take_raw(len(self._reader))
            self._trace("drop", held)
            if held[0] != DIAGNOSTIC_SENTINEL:
                # Part of a reply. Its rest, if it still came, would be
                # read as replies: they could pass for the marker's answer
                # and for the reply to a command.
                self.close()
                raise DeviceTimeout(
                    f"{self.name} sent part of a reply ({len(held)} byte(s)) and "
                    "then nothing; the connection was closed, because the "
                    "rest of it could not be told from a reply"
                )
            dropped += len(held)  # the start of a text line that never ended
        if not went_quiet:
            self._unsettled = True
        elif self._marker is None and self._marker_alt is None:
            # The quiet line is all there is to go by: a reply of these
            # commands may still come (``reply_pending``).
            self._spent |= set(self._late)
            self._late.clear()
            self._unsettled = False
        # With a marker, only its answer says that no reply is still to come.
        if dropped:
            _log.warning(
                "dropped %d byte(s) from %s that arrived after a timeout",
                dropped,
                self.name,
            )
        if not went_quiet:
            _log.warning("%s kept sending for %g s", self.name, limit)
        return went_quiet
