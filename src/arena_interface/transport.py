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
[`resync`][arena_interface.transport.Transport.resync]). This covers a reply
that is late.

Where the transport can no longer know what the next bytes mean, it closes
the port instead of going on: after a write that timed out or was
interrupted (the controller may hold part of a request and would take the
next command as the rest), and after a bulk transfer that failed (raw bytes
of a file may still arrive, and they can look like replies). Nothing more is
sent then, not by ``Device.close`` either; connect again.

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
from .framing import DIAGNOSTIC_SENTINEL, DiagnosticLine, FrameReader, Response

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
#: Longest text line of the firmware (bytes) that a wait for quiet looks for.
_TEXT_LINE_MAX = 256
#: Longest time (s) spent reading the port's input buffer empty before it is reset.
_DRAIN_TIME = 0.25

RESYNC_QUIET = 0.3
"""Seconds without a byte from the controller (text lines of a debug build
aside) after which the line counts as quiet again, following an exchange that
timed out."""
RESYNC_LIMIT = 3.0
"""Longest time (s) to wait for a quiet line."""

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
    ) -> None:
        """Wrap an already open port."""
        self._port: SerialPortLike | None = port
        self.name = name or str(getattr(port, "port", None) or "<port>")
        self.trace: TraceHook | None = trace
        """Function that is given all traffic as bytes, or None."""
        self._reader = FrameReader(on_drop=self._dropped)
        self._lock = threading.Lock()
        # True after an exchange that timed out, until the line was quiet.
        self._unsettled = False
        port.timeout = POLL_INTERVAL

    @classmethod
    def open(
        cls,
        port_name: str,
        *,
        baudrate: int = 115200,
        trace: TraceHook | None = None,
    ) -> Transport:
        """Open a serial port by name.

        Args:
            port_name: OS port name, e.g. ``"/dev/ttyACM0"`` or ``"COM5"``.
            baudrate: Ignored by the device (USB CDC); kept for completeness.
            trace: A function that is given all traffic as bytes.

        Returns:
            A connected transport.

        Raises:
            DeviceNotFound: If the port does not exist or cannot be opened.
        """
        try:
            port = serial.Serial(
                port_name,
                baudrate=baudrate,
                timeout=POLL_INTERVAL,
                write_timeout=WRITE_TIMEOUT,
            )
        except (serial.SerialException, OSError, ValueError) as exc:
            raise DeviceNotFound(f"cannot open {port_name}: {exc}") from exc
        return cls(port, name=port_name, trace=trace)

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
        (see [`resync`][arena_interface.transport.Transport.resync]), so that
        a late reply to that exchange is not taken for the reply to this one.
        If the line does not go quiet, nothing is sent.

        Args:
            frame: Complete request frame.
            expect: Opcode the response must echo.
            timeout: Seconds to wait for the response.
            settle: False sends at once, also after a timeout (for a caller
                that repeats one request until it is answered).

        Returns:
            The response (any status; the caller interprets it).

        Raises:
            DeviceTimeout: If no matching response arrives in time. Whether
                the controller received and carried out the request is then
                not known. Also if, after an earlier timeout, the controller
                keeps sending; the request was then not sent.
            DeviceDisconnected: If the port fails.
        """
        with self._lock:
            if settle:
                self._settle_if_needed()
            self._write(frame)
            return self._await_reply(expect, timeout)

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

        It cannot help when the controller answers later than ``quiet`` seconds
        after the last byte it sent, and it does not complete a request the
        controller received only in part.

        Args:
            quiet: Seconds without a byte after which the line counts as quiet.
            limit: Longest time to wait in all.

        Returns:
            True if the line went quiet; False if bytes that are not text
            kept coming for ``limit`` seconds (a download that is still
            running). The next exchange then waits again, and fails with
            [`DeviceTimeout`][arena_interface.errors.DeviceTimeout] without
            sending if the line is still not quiet.

        Raises:
            ValueError: If the times are not positive numbers, or ``limit``
                is shorter than ``quiet``.
            DeviceDisconnected: If the port fails.
        """
        if not (math.isfinite(quiet) and math.isfinite(limit) and 0 < quiet <= limit):
            raise ValueError(
                f"quiet and limit must be positive, quiet <= limit; "
                f"got {quiet}, {limit}"
            )
        with self._lock:
            return self._settle(quiet, limit)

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
        reply = self._await_response(expect, timeout)
        self._unsettled = False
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
                continue
            if isinstance(item, DiagnosticLine):
                self._text(item)
                continue
            if time.monotonic() >= deadline:
                dropped = self._discard_input()
                raise DeviceTimeout(
                    f"no response to 0x{expect:02x} from {self.name} within "
                    f"{timeout:g} s"
                    + (f" ({dropped} unparsed byte(s) discarded)" if dropped else "")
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
        if self._unsettled and not self._settle(RESYNC_QUIET, RESYNC_LIMIT):
            raise DeviceTimeout(
                f"{self.name} keeps sending after an exchange that timed out; "
                "nothing was sent"
            )

    def _settle(self, quiet: float, limit: float) -> bool:
        """Drop input until none came for ``quiet`` seconds (``limit`` in all).

        Text lines of the firmware are logged, not dropped, and do not count
        as input: a debug build may print all the time.
        """
        start = time.monotonic()
        last_other = last_byte = start
        pending = bytearray()  # a text line that is not complete yet
        dropped = 0
        went_quiet = False
        first = True
        while True:
            # First what is here already, then what still arrives.
            data = self._drain() if first else self._read_some()
            first = False
            now = time.monotonic()
            if data:
                last_byte = now
                pending += data
                other = self._take_text(pending)
                if other:
                    dropped += other
                    last_other = now
            if now - last_other >= quiet and (not pending or now - last_byte >= quiet):
                went_quiet = True
                break
            if now - start >= limit:
                break
        if pending:  # the start of a line that never ended
            dropped += len(pending)
            self._trace("drop", bytes(pending))
        self._unsettled = not went_quiet
        if dropped:
            _log.warning(
                "dropped %d byte(s) from %s that arrived after a timeout",
                dropped,
                self.name,
            )
        if not went_quiet:
            _log.warning("%s kept sending for %g s", self.name, limit)
        return went_quiet

    def _take_text(self, pending: bytearray) -> int:
        """Remove what is complete in ``pending``; return how many bytes were not text.

        Complete text lines are logged and traced, other bytes are traced as
        dropped, both in the order they came. The start of a line that has
        not ended yet stays in ``pending``.
        """
        count = 0
        other = bytearray()

        def flush() -> None:
            nonlocal count
            count += len(other)
            self._trace("drop", bytes(other))
            other.clear()

        while pending:
            if pending[0] != DIAGNOSTIC_SENTINEL:
                cut = pending.find(bytes([DIAGNOSTIC_SENTINEL]))
                cut = len(pending) if cut < 0 else cut
                other += pending[:cut]
                del pending[:cut]
                continue
            end = pending.find(b"\n", 0, _TEXT_LINE_MAX)
            if end < 0:
                if len(pending) < _TEXT_LINE_MAX:
                    break  # may still become a line
                other.append(pending.pop(0))  # not a line: the 0xFF is data
                continue
            flush()
            self._text(DiagnosticLine.from_raw(bytes(pending[: end + 1])))
            del pending[: end + 1]
        flush()
        return count
