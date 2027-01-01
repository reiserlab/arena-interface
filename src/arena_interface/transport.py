"""Serial transport: the one place where bytes are written to and read from the port.

[`Transport`][arena_interface.transport.Transport] wraps a pyserial-like port
and carries commands in frames (see [`frame`][arena_interface.frame]):
[`request`][arena_interface.transport.Transport.request] sends one command
and returns the reply to it.

Every command is stamped with a request number, which the controller copies
into its reply. Exchanges are one at a time (a lock serializes them, which
makes a ``Transport`` safe to share between threads; each call is atomic,
sequences of calls are not), so the number is not a key into a table of open
requests. It tells the reply to this request from the reply to an earlier
one that comes late: a reply with another number is dropped, and counted.
Nothing else is needed after a timeout. The next request can be sent at
once.

The numbers go from 1 to 255 and start again. That is enough: the
controller answers in the order it was asked, so once a reply has come, no
reply to an earlier request can follow it. A late reply could carry the
number of the request that waits only after 255 requests in a row with no
reply to any of them. It does not come to that: the requests sent since a
reply was last taken are counted, and after 254 of them the connection is
ended for every command but a Stop and an ALL_OFF (see
[`request`][arena_interface.transport.Transport.request]).

A frame carries a check sum, and the reader finds a frame by its marker,
which stands on the wire nowhere else: inside a frame its value is sent as
two bytes. So bytes that are no frame (a reply that was cut, noise) are
skipped and counted, and the next frame is read whatever came before it: a
cut reply ends at the next marker, and nothing among its bytes can be taken
for a frame. The controller does the same with a command that was not
written whole, so the transport may write again at once, after a timeout
and after a write that did not end.

Traffic is logged at DEBUG level on the ``arena_interface.transport`` logger.
What the controller sends unasked (text of a debug build) is logged at INFO
level on ``arena_interface.firmware``. A ``trace`` function given to the
transport receives the same traffic as bytes (see
[`TraceHook`][arena_interface.transport.TraceHook]).
"""

from __future__ import annotations

import errno
import logging
import random
import sys
import threading
import time
from collections.abc import Callable
from types import TracebackType
from typing import Any, NoReturn, Protocol

import serial

try:  # POSIX
    import fcntl
    import termios
except ImportError:  # Windows: a port is opened for one program there anyway
    fcntl = termios = None  # type: ignore[assignment]

from .errors import (
    DeviceDisconnected,
    DeviceNotFound,
    DeviceTimeout,
    NoFreeRequestNumber,
)
from .frame import (
    FIRST_REQUEST,
    LAST_REQUEST,
    UNASKED,
    UNASKED_TEXT,
    Frame,
    FrameReader,
    Response,
    encode_frame,
    next_request_number,
)
from .protocol import Opcode

__all__ = [
    "DEFAULT_TIMEOUT",
    "MAX_UNANSWERED",
    "SerialPortLike",
    "TraceHook",
    "Transport",
]

_log = logging.getLogger(__name__)
_device_log = logging.getLogger("arena_interface.firmware")

#: Default time (s) to wait for a response.
DEFAULT_TIMEOUT = 1.0
#: Port read timeout (s): how long one read() blocks waiting for data.
POLL_INTERVAL = 0.01
#: Port write timeout (s).
WRITE_TIMEOUT = 5.0
#: Longest hex dump written to the traffic log.
_LOG_LIMIT = 48
#: Longest time (s) spent reading what came between two exchanges.
_DRAIN_TIME = 0.25
#: A new connection may still be sent replies to the requests of the program
#: that had the port before: the system can hold a megabyte of them, and
#: emptying the port's buffer does not remove them. Before the first command
#: the port is read until this many seconds bring nothing (0: not at all).
#: Not after a time-out: the late reply carries another request number, and
#: a Stop must not wait.
QUIET_TIME = 0.02
#: The longest that reading lasts, for a controller that sends without end.
QUIET_LIMIT = 1.0
#: The request numbers there are (255).
_NUMBERS = LAST_REQUEST - FIRST_REQUEST + 1
#: Requests in a row without a reply that was taken, after which the
#: connection is ended (254). The controller sends at most one reply to a
#: command, and the replies in the order of the commands, so a request number
#: is free again when the reply to it or to a later command has come; a time
#: limit alone does not free it. After ``_NUMBERS`` requests without a reply
#: the next would carry the number of one whose reply can still come.
#: Commands end one request before that (the G6 Studio page's link ends at
#: the same count).
MAX_UNANSWERED = _NUMBERS - 1
#: The two commands that are sent on an ended connection too: the Stop,
#: which turns every output off, and ALL_OFF, which blanks the arena.
_OFF_COMMANDS = frozenset({int(Opcode.STOP_DISPLAY), int(Opcode.ALL_OFF)})

TraceHook = Callable[[str, bytes], None]
"""A function ``trace(kind, data)`` that is given all bytes that cross the port.

``kind`` says what ``data`` is:

* ``"tx"``: a command frame, before it is written;
* ``"rx"``: the frame of the reply to the request that waits for it;
* ``"unasked"``: a frame the controller sent unasked (request number 0:
  text of a debug build);
* ``"drop"``: bytes that were received and thrown away: the frame of a reply
  to another request than the one waiting, or bytes that are no frame.

Events come in the order in which the transport handles the bytes. That is
the order on the wire, with one exception: the transport reads only during an
exchange, so what the controller sends between two exchanges (text of a debug
build) is reported at the start of the next one, and what is still unread
when the port is closed is not reported. For proof of what was on the wire,
byte for byte, record in a port object of your own (see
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

    def close(self) -> None:
        """Release the port."""
        ...


def _open_error(port_name: str, exc: BaseException) -> str:
    """The text for a port that could not be opened."""
    text = f"cannot open {port_name}: {exc}"
    busy = (
        getattr(exc, "errno", None) in (errno.EBUSY, errno.EAGAIN)
        or "exclusively lock" in str(exc)  # pyserial: the lock is taken
        or "Access is denied" in str(exc)  # Windows: the port is open elsewhere
    )
    if busy:
        text += ". Another program may be using the port: close it there first"
    return text


def _keep_others_out(port: serial.Serial, port_name: str) -> bool:
    """Have the system refuse every later open of the port (POSIX).

    pyserial's lock keeps out programs that ask for the same lock. This
    keeps out the others too, a browser or a terminal program, until the
    port is closed. It does not end an open that another program already
    has. Not having it is no error.

    Returns:
        True if the system now refuses later opens.
    """
    if fcntl is None or not hasattr(termios, "TIOCEXCL"):
        return False
    try:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
    except (OSError, ValueError, AttributeError) as exc:
        _log.warning(
            "%s: the system does not keep other programs off the port (%s); "
            "only programs that ask for pyserial's lock are refused",
            port_name,
            exc,
        )
        return False
    return True


def _let_others_in(port: Any, port_name: str) -> None:
    """Undo ``_keep_others_out`` before the port is closed.

    The close ends it as a rule; on Linux it stays while another descriptor
    of the same terminal is open (a child process, a pseudo terminal).
    """
    if fcntl is None or not hasattr(termios, "TIOCNXCL"):
        return
    try:
        fcntl.ioctl(port.fileno(), termios.TIOCNXCL)
    except (OSError, ValueError, AttributeError) as exc:
        _log.debug("%s: TIOCNXCL failed: %s", port_name, exc)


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
        >>> with Transport.open("/dev/ttyACM0") as t:  # doctest: +SKIP
        ...     reply = t.request(0x17)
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
        self._skipped = 0  # bytes that were no frame, not yet in the log
        # A new connection: old replies may still come. The port is read
        # until it is quiet before the first command.
        self._settle = True
        self._exclusive = False  # see exclusive
        self._lock = threading.Lock()
        # The number of the request sent last. The first number is drawn, so
        # that a reply still owed to the program that had the port before
        # seldom carries the number of a request of this one.
        self._number = random.randint(FIRST_REQUEST, LAST_REQUEST)
        self.stale = 0
        """Replies dropped so far because they answer another request than
        the one waiting (a reply that came after its time)."""
        # Requests written since a reply was last taken as an answer, and
        # what ``stale`` was then.
        self._unanswered = 0
        self._stale_then = 0
        # Set for good once MAX_UNANSWERED requests in a row had no reply:
        # the text of the refusal that every other command then gets.
        self._ended: str | None = None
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

        The port is opened for this program alone: the link carries one
        command at a time, and a second program's commands and replies
        would mix with this one's. A port that another program holds is
        refused, and while this one holds it the system refuses others
        (macOS and Linux: a program that runs as root still gets in;
        Windows opens a port for one program anyway). ``exclusive`` says
        whether the system took that request. A program that had the port
        open before this one, without pyserial's lock, is not noticed and
        not shut out: close it yourself.

        Raises:
            DeviceNotFound: If the port does not exist or cannot be opened,
                also because another program is using it.
        """
        try:
            port = serial.Serial(
                port_name,
                baudrate=baudrate,
                timeout=POLL_INTERVAL,
                write_timeout=WRITE_TIMEOUT,
                exclusive=True,
            )
        except (serial.SerialException, OSError, ValueError) as exc:
            raise DeviceNotFound(_open_error(port_name, exc)) from exc
        link = cls(port, name=port_name, trace=trace)
        link._exclusive = sys.platform == "win32" or _keep_others_out(port, port_name)
        return link

    # -- lifecycle --------------------------------------------------------

    @property
    def exclusive(self) -> bool:
        """True if the system refuses other programs' later opens of the port.

        So after ``Transport.open`` on macOS and Linux when the system took
        the request, and on Windows, until the port is closed. False for a
        port object of your own, and when only pyserial's lock keeps others
        out. It says nothing about a program that had the port open before.
        """
        return self._exclusive

    @property
    def is_open(self) -> bool:
        """True until the transport is closed or the connection is lost."""
        return self._port is not None

    def close(self) -> None:
        """Close the port. Safe to call more than once."""
        port, self._port = self._port, None
        if port is not None:
            if self._exclusive:
                _let_others_in(port, self.name)
                self._exclusive = False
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

    @property
    def discarded(self) -> int:
        """Bytes received so far that belonged to no frame, and were skipped."""
        return self._reader.discarded

    @property
    def unanswered(self) -> int:
        """Requests sent since a reply was last taken as an answer.

        A reply that came after its time and was dropped does not lower it.
        At ``MAX_UNANSWERED`` (254) the connection is ended (see ``ended``).
        """
        return self._unanswered

    @property
    def ended(self) -> bool:
        """Whether the connection is ended for every command but Stop and ALL_OFF.

        It is, for good, once 254 requests in a row got no reply that was
        taken (see ``request``). The port is still open.
        """
        return self._ended is not None

    # -- the exchange -----------------------------------------------------

    def request(
        self,
        opcode: int,
        body: bytes = b"",
        *,
        timeout: float = DEFAULT_TIMEOUT,
    ) -> Response:
        """Send a command and return the controller's reply to it.

        The reply is the frame that carries this request's number and
        opcode. What came before the command was written cannot answer it
        and is dropped first; a reply with another number that comes while
        this one waits answers an earlier request, and is dropped too
        (``stale`` counts them).

        A time limit alone does not free a request number: the reply can
        still come, until the reply to a later command has come. So the
        requests sent since a reply was last taken are counted. After
        ``MAX_UNANSWERED`` of them (254) the connection is ended: the
        number after the next could be one whose reply is still owed. A
        command is then not sent (``NoFreeRequestNumber``), and that stays
        so until the port is closed. Two commands are sent all the same,
        always: a Stop (0x30) and an ALL_OFF (0x00). The first of them has
        a number that no request still owed a reply can have, and its reply
        is taken as always. With every number owed a reply, the reply to
        one of them could not be told from a late one: it is sent, no reply
        is taken for it, and after its time limit it raises
        ``DeviceTimeout`` as a command without a reply does.

        Args:
            opcode: The command.
            body: Its arguments.
            timeout: Seconds to wait for the reply.

        Returns:
            The reply (any status; the caller interprets it).

        Raises:
            ValueError: If the command is larger than a frame. Nothing was
                sent.
            DeviceTimeout: If the reply does not arrive in time; whether the
                controller received and carried out the command is then not
                known. Also if the write did not end in time: how much of
                the command went out is then not known either (the
                controller does not carry out a part of one).
            NoFreeRequestNumber: If the connection is ended (no reply was
                taken for ``MAX_UNANSWERED`` requests in a row). Nothing
                was sent. Not raised for a Stop or an ALL_OFF.
            DeviceDisconnected: If the port is closed or fails.
        """
        with self._lock:
            self._require_port()
            number = next_request_number(self._number)
            frame = encode_frame(number, opcode, body)
            if self._ended is None and self._unanswered >= MAX_UNANSWERED:
                self._ended = self._end()
            if self._ended is not None and opcode not in _OFF_COMMANDS:
                raise NoFreeRequestNumber(
                    f"{self._ended}, and 0x{opcode:02x} was not sent. A Stop "
                    "or an ALL_OFF is still sent. Close the connection and "
                    "open it again to go on."
                )
            # A Stop or an ALL_OFF is always written. With every number owed
            # a reply, no reply can be taken for it.
            in_doubt = self._unanswered >= _NUMBERS
            try:
                self._take_early()
                # Counted before the write: of a write that fails it is not
                # known how much went out. And before the number is taken,
                # so that an interrupt between the two leaves the count too
                # high, never too low.
                self._unanswered += 1
                self._number = number
                self._write(frame)
                if in_doubt:
                    self._await_nothing(opcode, timeout)
                reply = self._await(number, opcode, timeout)
                self._unanswered = 0
                self._stale_then = self.stale
                return reply
            finally:
                self._say_skipped()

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
        self._skipped += len(data)
        self._trace("drop", data)

    def _say_skipped(self) -> None:
        # Once for an exchange: a run of markers is that many pieces.
        if self._skipped:
            _log.warning(
                "skipping %d byte(s) from %s that are no frame",
                self._skipped,
                self.name,
            )
            self._skipped = 0

    def _lost(self, exc: BaseException) -> NoReturn:
        self.close()
        raise DeviceDisconnected(f"connection to {self.name} lost: {exc}") from exc

    def _end(self) -> str:
        """The connection is ended: what every refusal says from now on."""
        dropped = self.stale - self._stale_then
        text = (
            f"the connection to {self.name} is ended: no reply was taken for "
            f"{self._unanswered} requests in a row"
            + (f" ({dropped} replies were dropped)" if dropped else "")
        )
        _log.warning("%s; only a Stop or an ALL_OFF is still sent", text)
        return text

    def _write(self, data: bytes) -> None:
        port = self._require_port()
        _log.debug("-> %s", _hex(data))
        self._trace("tx", data)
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
            raise DeviceTimeout(
                f"write to {self.name} timed out; it is not known how much "
                "of the command was sent, or whether the controller carried "
                "it out"
            ) from exc
        except (serial.SerialException, OSError) as exc:
            self._lost(exc)

    def _read_some(self) -> bytes:
        port = self._require_port()
        try:
            waiting = port.in_waiting
            data = port.read(waiting if waiting > 0 else 1)
        except (serial.SerialException, OSError) as exc:
            self._lost(exc)
        return data

    def _take_early(self) -> None:
        """Take what came since the last exchange: it answers no request to come.

        Afterwards the reader holds nothing. The start of a frame that is
        not whole is dropped too: its rest, when it still comes, would make
        a reply that began before the command was written. Without its
        marker that rest is no frame.
        """
        port = self._require_port()
        try:
            if self._settle and QUIET_TIME > 0:
                self._read_until_quiet(port)
            self._settle = False
            deadline = time.monotonic() + _DRAIN_TIME
            while (waiting := port.in_waiting) > 0:
                self._reader.feed(port.read(waiting))
                if time.monotonic() >= deadline:  # a port that never runs empty
                    break
        except (serial.SerialException, OSError) as exc:
            self._lost(exc)
        while (frame := self._reader.next()) is not None:
            self._sort(frame, None, None)
        self._reader.clear()

    def _read_until_quiet(self, port: SerialPortLike) -> None:
        """Read until ``QUIET_TIME`` brings nothing: old replies may still come.

        What is waiting in the port's buffer is not all there is. Frames
        are taken as they come, so that the reader does not fill up.
        """
        start = last = time.monotonic()
        while True:
            waiting = port.in_waiting
            data = port.read(waiting if waiting > 0 else 1)
            now = time.monotonic()
            if data:
                last = now
                self._reader.feed(data)
                while (frame := self._reader.next()) is not None:
                    self._sort(frame, None, None)
            if now - last >= QUIET_TIME or now - start >= QUIET_LIMIT:
                return

    def _sort(
        self, frame: Frame, number: int | None, opcode: int | None
    ) -> Response | None:
        """Take one received frame: return it if it is the reply waited for."""
        if frame.request == UNASKED:
            # Sent unasked. One kind is defined: text of a debug build. A
            # kind this library does not know is passed over.
            if frame.opcode == UNASKED_TEXT:
                text = frame.body.decode("utf-8", errors="replace")
                _device_log.info("%s", text.rstrip("\r\n"))
            self._trace("unasked", frame.encoded)
            return None
        if frame.request == number and frame.opcode == opcode and frame.body:
            reply = Response.from_frame(frame)
            _log.debug(
                "<- status=%d opcode=0x%02x payload=%s",
                reply.status,
                reply.opcode,
                _hex(reply.payload),
            )
            self._trace("rx", frame.encoded)
            return reply
        self.stale += 1
        _log.warning(
            "dropping a reply to request %d (0x%02x) from %s: %s",
            frame.request,
            frame.opcode,
            self.name,
            "it answers no request that waits (it came after its time)"
            if frame.body
            else "it has no status byte",
        )
        self._trace("drop", frame.encoded)
        return None

    def _await(self, number: int, opcode: int, timeout: float) -> Response:
        """Wait for the reply that carries ``number`` and ``opcode``."""
        deadline = time.monotonic() + timeout
        while True:
            frame = self._reader.next()
            if frame is not None:
                reply = self._sort(frame, number, opcode)
                if reply is not None:
                    return reply
                continue
            if time.monotonic() >= deadline:
                raise DeviceTimeout(
                    f"no response to 0x{opcode:02x} from {self.name} within "
                    f"{timeout:g} s"
                )
            self._reader.feed(self._read_some())

    def _await_nothing(self, opcode: int, timeout: float) -> NoReturn:
        """Read for the time limit and take no reply: none could be told apart."""
        deadline = time.monotonic() + timeout
        while True:
            frame = self._reader.next()
            if frame is not None:
                self._sort(frame, None, None)
                continue
            if time.monotonic() >= deadline:
                raise DeviceTimeout(
                    f"no response to 0x{opcode:02x} from {self.name} can be "
                    "taken: it was sent, but every request number is owed a "
                    "reply, so its reply could not be told from a late one. "
                    "Whether the controller carried it out is not known. "
                    "Close the connection and open it again."
                )
            self._reader.feed(self._read_some())
