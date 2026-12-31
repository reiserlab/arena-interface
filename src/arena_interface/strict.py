"""One request, one reply, and a fault at the first thing that does not fit.

Experimental: tried on scripted ports and the simulated controller, and in
one run on a controller (reads, one owed reply recovered, a Stop); its rules
may still change.

[`Transport`][arena_interface.transport.Transport] is made for a program that
keeps going: it passes over a reply to another command, drops bytes that are
no reply, sends nothing while the line is not quiet, and closes the port when
it cannot tell what follows. A program that *judges* a controller (a
bring-up or acceptance test) needs the opposite in each case, and it must
still be able to send Stop at the end. [`StrictLink`][arena_interface.strict.StrictLink]
is the exchange for that program:

1. The reply is the first frame after the request, whatever command it
   answers. The caller compares the echo and looks at the status.
2. One request has one reply: a second frame, or bytes that are no text line,
   in the same read are a fault.
3. Bytes that are neither a reply nor a text line are a fault at the first of
   them. A text line is a ``0xFF``, UTF-8 text without control bytes, and a
   newline, 512 bytes at most.
4. What is on the line before a request cannot answer it (replies carry no
   request number). [`request`][arena_interface.strict.StrictLink.request]
   then writes nothing and raises [`NotSent`][arena_interface.errors.NotSent].
5. A request that may have been written and was not answered with its own
   echo, alone, leaves its reply *owed*
   ([`owed`][arena_interface.strict.StrictLink.owed]): that reply may still
   come, and would pass for a later one. ``request`` then sends nothing
   until [`resync`][arena_interface.strict.StrictLink.resync] has shown
   with a marker request that the owed replies have come or never will.
   A quiet line proves nothing: a reply can be seconds late.
6. Once bytes were lost or thrown away that were no whole reply and no
   whole text line (bytes that are no reply, a read that failed), nothing
   says where a reply starts; after a write that did not end, the
   controller may hold a part of a command
   ([`broken`][arena_interface.strict.StrictLink.broken]). That does not
   mend: the link sends nothing more with ``request``, and no resync
   succeeds. The start of a reply whose rest has not come is kept, never
   dropped: the rest would be read as replies.
7. [`request_last`][arena_interface.strict.StrictLink.request_last] always
   writes (for Stop and the like), and raises after it read a reply when
   any of the above holds, so that no reply of doubtful age confirms
   anything. Sending Stop and knowing that it was carried out are two
   things.
8. After a write that did not end (an interrupt, a port error, a short
   count) only ``request_last`` still writes, and it waits 0.4 s first: the
   controller drops a command that is not whole 250 ms after its last
   byte, and would else read the request as the rest of it. A controller
   that is busy for longer still can: a Stop may then be taken for the
   missing bytes of the cut command.
9. [`leftover`][arena_interface.strict.StrictLink.leftover] looks at the line
   once more after the last request of a run. A second reply that comes in
   a later read than the first is found there, or by the next request.
10. A failed read leaves the port open: a later request may still go out.

A link carries requests with one reply each (commands and stream frames), as
whole frames; no file transfers. It checks no feature bits. It is used by
one thread. Making a link sends nothing.

What no rule can give, because a reply carries no request number: a reply
that this link does not owe (of another program, or of a program that used
the port before) passes for the reply to a request with the same opcode
when it comes after the write, the marker of a resync included. A link
that was just opened knows of no owed reply: a ``resync`` first narrows
that (a late reply to any other command is dropped), and cannot close it.

Example:
    >>> from arena_interface import messages as m
    >>> from arena_interface.strict import StrictLink
    >>> from arena_interface.testing import FakePort
    >>> with StrictLink(FakePort()) as link:
    ...     reply = link.request(m.get_refresh_rate())
    ...     reply.opcode == m.get_refresh_rate().opcode and reply.ok
    True
"""

from __future__ import annotations

import contextlib
import logging
import math
import time
from collections.abc import Iterator
from types import TracebackType
from typing import Self

import serial

from .errors import DeviceNotFound, LinkFault, LinkTimeout, NotSent
from .framing import (
    DIAGNOSTIC_SENTINEL,
    MAX_TEXT_LINE,
    STREAM_FRAME_OPCODE,
    FrameReader,
    Response,
)
from .messages import Exchange, Request, raw_request_opcode
from .protocol import GrayLevel, Opcode, stream_frame_size
from .transport import SerialPortLike, TraceHook

__all__ = [
    "MARKER_TIMEOUT",
    "PARTIAL_COMMAND_WAIT",
    "RESYNC_LIMIT",
    "RESYNC_QUIET",
    "STREAM_MAX",
    "StrictLink",
]

RESYNC_QUIET = 0.3
"""Seconds with nothing on the line but whole text lines of the firmware
after which [`resync`][arena_interface.strict.StrictLink.resync] takes the
line for quiet, and writes its marker."""
RESYNC_LIMIT = 3.0
"""Longest time (s) a resync waits for a quiet line."""
MARKER_TIMEOUT = 5.0
"""Seconds a resync waits for the reply to its marker. One step of a panel
sweep on a panel that does not answer holds any reply for about 3.4 s."""
PARTIAL_COMMAND_WAIT = 0.4
"""Seconds the next request waits after a write that did not end. The
firmware drops a command that is not whole 250 ms after its last byte
(``SerialManager.h``, ``partial_cmd_timeout_ms``); it reads waiting bytes
before it looks at that limit, so a controller that is busy for longer can
still take the next request for the rest."""

STREAM_MAX = stream_frame_size(20, GrayLevel.GS16)
"""Largest payload (bytes) of a stream frame a link carries by default: a
frame of 20 panels with 16 levels. A controller throws away a frame its
buffer cannot hold and reads the payload as commands."""

_FILE_REPLIES = (Opcode.GET_PATTERN_FILE, Opcode.GET_SD_ARCHIVE)
_POLL = 0.01  # seconds one read of the port waits
_WRITE_TIMEOUT = 2.0
_READ_MAX = 4096  # bytes taken from the port in one read
_BEFORE_READS = 64  # reads of what is on the line before a request
_BEFORE_LIMIT = 0.5  # and the longest that look takes (s)
_LEFTOVER_LINE = 0.3  # a text line that has begun gets this long to end (s)
_SHOWN = 16  # bytes of a fault that a message shows
# Reads that change nothing, the transport's markers. The first is in every
# build; the others need the health capability.
_MARKERS = (
    Opcode.GET_CONTROLLER_INFO,
    Opcode.GET_FIRMWARE_VERSION,
    Opcode.GET_HEALTH,
)

_log = logging.getLogger(__name__)


def _shown(data: bytes, total: int | None = None) -> str:
    total = len(data) if total is None else total
    more = f" ... and {total - _SHOWN} more" if total > _SHOWN else ""
    return bytes(data[:_SHOWN]).hex(" ") + more


def _seconds(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        kind = type(value).__name__
        raise TypeError(f"{name} must be a number of seconds, got {kind}")
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"{name} must be 0 or more seconds, got {value}")
    return float(value)


def _stream_max(value: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        kind = type(value).__name__
        raise TypeError(f"stream_max must be an int, got {kind}")
    if not 1 <= value <= 0xFFFF:
        raise ValueError(f"stream_max must be 1..65535, got {value}")
    return value


class _PortFailed(LinkFault):
    """The port could not be asked or read."""


class StrictLink:
    """Strict exchanges with a controller over a port object.

    Attributes:
        name: The port's name, for messages.
        trace: A function that is given the traffic as bytes, with the kinds
            ``"tx"``, ``"rx"``, ``"text"`` and ``"drop"`` of
            [`TraceHook`][arena_interface.transport.TraceHook]. Other than
            there, ``"tx"`` comes after the write, with the bytes the port
            took (none when the write raised). A function that raises is
            logged and does not stop an exchange.
        wrote: False while the request (or resync) in work has written
            nothing. Read it after an interrupt to know whether the command
            may have reached the controller.
        resync_fault: Why the last resync failed, in words; empty after one
            that succeeded.
        unasked: How often something was on the line that no request
            awaited (replies, other bytes).
        text_lines: Text lines of the firmware seen so far.
        stream_max: Largest payload (bytes) of a stream frame that is sent.
            Set it to the largest frame of the arena under test.
    """

    def __init__(
        self,
        port: SerialPortLike,
        *,
        name: str | None = None,
        trace: TraceHook | None = None,
        stream_max: int = STREAM_MAX,
    ) -> None:
        """Take an open port. Sends nothing and reads nothing.

        Args:
            port: A pyserial port or an object like one (see
                [`SerialPortLike`][arena_interface.transport.SerialPortLike]).
                Its ``timeout`` is set to 10 ms.
            name: Name for messages; the port's own name if it has one.
            trace: See the ``trace`` attribute.
            stream_max: See the ``stream_max`` attribute: the largest frame
                of the arena, where that has more than 20 panels.
        """
        self.stream_max = _stream_max(stream_max)
        port.timeout = _POLL
        self._port: SerialPortLike | None = port
        self.name = name or str(getattr(port, "name", None) or "the controller")
        self.trace = trace
        self.wrote = True
        self.resync_fault = ""
        self.unasked = 0
        self.text_lines = 0
        self._junk = bytearray()  # the first bytes the reader dropped
        self._junk_count = 0
        self._reader = FrameReader(on_drop=self._dropped, max_line=MAX_TEXT_LINE)
        self._cut_at: float | None = None  # end of a write that did not end
        self._owed: list[int] = []  # requests written whose reply was not read
        self._broken = ""  # why nothing says where a reply starts
        self._busy = False
        self._replies_dropped: list[int] = []  # opcodes, by the resync in work

    @classmethod
    def open(
        cls,
        port_name: str,
        *,
        trace: TraceHook | None = None,
        stream_max: int = STREAM_MAX,
    ) -> Self:
        """Open the serial port named, and wait until its line is quiet.

        The port is opened for this program alone where the system can do
        that (POSIX, and only against programs that ask for the same), so
        that two programs do not take each other's replies. Nothing is
        sent. What waited in the port before is not seen: pyserial empties
        the input when it opens a port, which can cut a reply in two. The
        wait (0.3 s or more) also lets the controller drop a
        command that another program left cut off. It does not prove that
        no reply to a program before this one is still on its way: a
        ``resync`` narrows that, and cannot close it (see the notes of the
        module).

        Args:
            port_name: OS port name, e.g. ``"/dev/ttyACM0"`` or ``"COM5"``.
            trace: See the ``trace`` attribute.
            stream_max: See the ``stream_max`` attribute.

        Raises:
            DeviceNotFound: If the port does not exist or cannot be opened.
            LinkFault: If the line did not become quiet: the controller keeps
                sending (a stream or a scan is running, or another program
                uses it), the start of a reply came without its rest, or
                the port cannot be read. Also if any byte came that is no
                reply and no text line, or a text line began and did not
                end: none is passed over, since what it was a part of is
                not known. The port is closed, and nothing was sent.
        """
        _stream_max(stream_max)
        port = None
        try:
            port = serial.Serial(
                port_name,
                115200,
                timeout=_POLL,
                write_timeout=_WRITE_TIMEOUT,
                exclusive=True,
            )
            link = cls(port, name=port_name, trace=trace, stream_max=stream_max)
        except (serial.SerialException, OSError, ValueError) as exc:
            if port is not None:
                with contextlib.suppress(Exception):
                    port.close()
            raise DeviceNotFound(f"cannot open {port_name}: {exc}") from exc
        try:
            why = link._quiet()
        except LinkFault as exc:
            why = str(exc)
        except BaseException:  # an interrupt while the line is drained
            link.close()
            raise
        if why:
            link.close()
            raise LinkFault(
                f"{port_name} cannot be used yet: {why}. Close every other "
                "program that uses the arena, stop a running stream or scan, "
                "then try again"
            )
        return link

    # -- lifecycle --------------------------------------------------------

    @property
    def is_open(self) -> bool:
        """True until the link is closed."""
        return self._port is not None

    @property
    def owed(self) -> tuple[int, ...]:
        """Opcodes of the requests that may have been written and were not answered.

        Oldest first. While this is not empty a reply that comes may answer
        one of them: ``request`` sends nothing, ``request_last`` trusts no
        reply. A resync that succeeds empties the list, and nothing else
        does (a reply that comes late is not counted off).
        """
        return tuple(self._owed)

    @property
    def broken(self) -> str:
        """Why nothing says where a reply starts any more, or an empty string.

        Set when bytes were lost or thrown away that were no whole reply
        and no whole text line, and when a write did not end (the
        controller may hold a part of a command). It stays: ``request``
        sends nothing more, ``request_last`` trusts no reply, ``resync``
        fails. A new link on the port opened anew starts afresh.
        """
        return self._broken

    def close(self) -> None:
        """Close the port. Sends nothing. Safe to call twice."""
        port, self._port = self._port, None
        if port is not None:
            with contextlib.suppress(Exception):  # closing must not raise
                port.close()

    def __enter__(self) -> Self:
        """Return the link."""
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
        self, request: Request | bytes, timeout: float | None = None
    ) -> Response:
        """Send one request and return its reply.

        The reply is the first frame that comes after the request, whatever
        command it answers and whatever its status: compare ``opcode`` and
        look at ``status`` yourself.

        Args:
            request: A request of ``arena_interface.messages`` with one
                reply, or the bytes of one: a command ``[length, opcode,
                parameters...]`` with the right length byte, or a stream
                frame of the size it names. The parameters are sent as they
                are.
            timeout: Seconds to wait for the reply; default the request's
                own, or 2 s for bytes. It ends the wait, to within a read
                of the port (10 ms), and measures nothing: a reply that is
                there when the link looks is taken.

        Raises:
            NotSent: Nothing was written: the line was not clean before the
                write (something else talks to this controller, or a reply
                came late), a reply is owed, the link is broken, the port
                took no byte, or the link is closed.
            LinkTimeout: No reply came in time. The reply is owed now:
                ``resync`` before the next request.
            LinkFault: The write did not end, the port failed, or what came
                is not one reply: the reply, if one was read, is not used.
            ValueError: If the bytes are not one whole request with one
                reply (a cut command would take the next one as its rest),
                or the timeout is not a time. Nothing was written.
        """
        with self._one_at_a_time():
            return self._exchange(request, timeout, always=False)

    def request_last(
        self, request: Request | bytes, timeout: float | None = None
    ) -> Response:
        """Send one request in every case, for Stop and other last resorts.

        As [`request`][arena_interface.strict.StrictLink.request], but the
        request is written also when the line is not clean, a reply is
        owed or the link is broken. It then raises ``LinkFault`` after a
        reply was read: that reply may be an older one, and confirms
        nothing.

        Raises:
            NotSent: The port took no byte, or the link is closed.
            LinkTimeout: No reply came in time.
            LinkFault: The line was not clean, a reply was owed, the link
                is broken, the write did not end, the port failed, or what
                came is not one reply.
            ValueError: As for ``request``. Nothing was written.
        """
        with self._one_at_a_time():
            return self._exchange(request, timeout, always=True)

    def _exchange(
        self, request: Request | bytes, timeout: float | None, always: bool
    ) -> Response:
        self.wrote = False
        frame, opcode = self._frame_of(request)
        if timeout is None:
            timeout = request.timeout if isinstance(request, Request) else 2.0
        timeout = _seconds(timeout, "timeout")
        port = self._port
        if port is None:
            raise NotSent("not sent: the link is closed")
        if self._broken and not always:
            raise NotSent(f"not sent: {self._doubt('')}")
        # The look at the line comes after this wait: what arrives during it
        # is seen.
        self._wait_out_a_cut_write()
        early = self._doubt(self._before())
        if early and not always:
            raise NotSent(f"not sent: {early}")
        self.wrote = True
        # Owed from before the write: a write that raises may have sent it all.
        self._owed.append(opcode)
        try:
            self._write(port, frame)
        except NotSent:
            self.wrote = False
            del self._owed[-1]
            raise
        end = time.monotonic() + timeout
        looked = False
        while True:
            try:
                reply = self._next_frame()
                if reply is not None:
                    break
                if looked and time.monotonic() >= end:
                    held = self._reader.held
                    text = f"{self.name} did not answer in time"
                    if held:
                        # Kept: when the rest comes, it is read with them.
                        text += (
                            f"; {len(held)} byte(s) that did not end as a "
                            f"reply came ({_shown(held)})"
                        )
                    raise LinkTimeout(text)
                self._take_some()
                looked = True  # also with a timeout of 0: one look at the port
            except LinkFault as exc:
                if early:
                    raise type(exc)(f"{early}; then {exc}") from None
                raise
        if early:
            raise LinkFault(f"{early}; the reply read now confirms nothing")
        more = self._with_reply()
        if more:
            raise LinkFault(f"{more}; the reply to this command was read and not used")
        if reply.opcode == opcode:
            del self._owed[-1]  # the one entry: its own reply, and alone
        return reply

    # -- the line between exchanges ---------------------------------------

    def leftover(self, wait: float = 0.05) -> str:
        """Say what is on the line that no request asked for.

        For the end of a run: a request looks at the line before it writes,
        and after the last request nothing would look. It is one look after
        ``wait``: what comes later is not seen.

        Args:
            wait: Seconds to wait before the look.

        Returns:
            An empty string when nothing is there but whole text lines, no
            reply is owed and the link is not broken; else what was found,
            in words.
        """
        if self._port is None:
            return self._doubt("", hint=False)  # the line cannot be looked at
        when = "after the last request"
        with self._one_at_a_time():
            time.sleep(wait)
            left = self._before(when)
            end = time.monotonic() + _LEFTOVER_LINE
            while not left and len(self._reader) and time.monotonic() < end:
                time.sleep(0.01)  # a text line has begun: it may end
                left = self._before(when)
            if not left and len(self._reader):
                held = self._reader.held
                left = f"a text line that did not end was left {when} ({_shown(held)})"
            return self._doubt(left, hint=False)

    def resync(
        self,
        marker: Request | bytes,
        *,
        marker_timeout: float = MARKER_TIMEOUT,
    ) -> bool:
        """Show that the owed replies have come or never will.

        For after a reply that did not come or did not fit, and for the
        start of a run (where a late reply to the marker's own command, from
        a program before, can still pass for the marker's). First the line
        must become quiet: nothing but whole
        text lines of the firmware for 0.3 s (a debug build may print all
        the time); replies that come meanwhile are dropped. A reply can be
        later than that, so the marker is then written, a read (see
        ``marker`` for what it still does), and replies are dropped until
        the marker's own comes: the
        controller answers in the order it receives, so every earlier reply
        has come by then, or never will.

        Args:
            marker: One of three reads, or the bytes of one.
                ``messages.get_controller_info()`` is in every build, and
                ends a running LED scan. ``get_firmware_version()`` and
                ``get_health()`` end no display and no scan, and need a
                build with the health capability (an opcode a build lacks
                lights the error pattern). Like every command, a marker
                renews the PWM host timeout and ends a block read. Its
                opcode must not be that of an owed request, whose late
                reply would pass for the marker's.
            marker_timeout: Seconds to wait for the marker's reply.

        Returns:
            True when the marker's reply came, with status 0 and nothing
            with it: nothing is owed any more. False otherwise;
            ``resync_fault`` says why: the link is broken, other bytes kept
            coming for 3 s, the start of a reply is held and its rest does
            not come (no marker is written then), the marker was not
            answered (its reply is owed too then), something that is no
            reply came, or the port cannot be used.

        Raises:
            ValueError: If the marker is not one of the three reads, or an
                owed request has its opcode. Nothing was done.
        """
        with self._one_at_a_time():
            frame, echo = self._frame_of(marker)
            if echo not in _MARKERS:
                raise ValueError(
                    f"0x{echo:02x} is no marker: use get_controller_info(), "
                    "get_firmware_version() or get_health()"
                )
            marker_timeout = _seconds(marker_timeout, "marker_timeout")
            if echo in self._owed:
                raise ValueError(
                    f"the reply to an earlier 0x{echo:02x} is owed and would "
                    "pass for the marker's: give another marker"
                )
            self.wrote = False
            self.resync_fault = self._resync(frame, echo, marker_timeout)
            return not self.resync_fault

    def _resync(self, frame: bytes, echo: int, timeout: float) -> str:
        """Do a resync; say why it failed, or an empty string."""
        port = self._port
        if port is None:
            return "the link is closed"
        if self._broken:
            return f"the link is broken: {self._broken}"
        awaited = list(self._owed)
        self._replies_dropped = []
        try:
            why = self._quiet() or self._marker(port, frame, echo, timeout)
        except LinkFault as exc:  # the port failed, or the link broke
            why = str(exc)
        self._count_unasked(self._replies_dropped, awaited)
        return why

    def _quiet(self) -> str:
        """Read and drop until the line is quiet; say why not, or an empty string.

        What the reader holds already is looked at first. Whole replies and
        whole text lines are dropped. Anything else is a ``LinkFault``, also
        on a port just opened: a byte that is no reply may be all that is
        left of one, and the reader's guess where the next starts is a guess.
        """
        start = quiet_since = time.monotonic()
        first = True
        while True:
            if not first:
                now = time.monotonic()
                # Quiet: no reply for the time, no line that began and did
                # not end, and nothing unread in the port (the time may
                # have passed in a trace function, with bytes waiting).
                if (
                    now - quiet_since >= RESYNC_QUIET
                    and not len(self._reader)
                    and self._waiting() <= 0
                ):
                    return ""
                if now - start >= RESYNC_LIMIT:
                    return self._not_quiet()
                if not self._take_some():
                    continue
            other = False
            while (reply := self._next_frame(kind="drop")) is not None:
                self._replies_dropped.append(reply.opcode)
                other = True
            if not first and self._part_held():
                other = True  # the start of a reply: its rest may come
            if other:
                quiet_since = time.monotonic()
            first = False

    def _not_quiet(self) -> str:
        """Say why the line did not become quiet in the time.

        What the reader holds stays with it: thrown away, the rest of a
        reply would be read as replies, and the rest of a line as bytes
        that are no reply.
        """
        held = self._reader.held
        if self._part_held():
            return f"the start of a reply came without its rest ({_shown(held)})"
        if held:
            # A line that lost its newline would take the next reply along.
            return f"a text line began and did not end ({_shown(held)})"
        return (
            f"the line did not become quiet in {RESYNC_LIMIT:g} s: "
            "the controller keeps sending"
        )

    def _marker(
        self, port: SerialPortLike, frame: bytes, echo: int, timeout: float
    ) -> str:
        """Write the marker and drop replies until its own comes, alone."""
        # What waits in the port now was sent before the marker: it is read
        # first, so that no reply from before can pass for the marker's.
        for _ in range(_BEFORE_READS):
            waiting = self._waiting()
            if waiting <= 0:
                break
            self._take(min(waiting, _READ_MAX))
            while (reply := self._next_frame(kind="drop")) is not None:
                self._replies_dropped.append(reply.opcode)
        else:
            return "the line did not become empty before the marker"
        if self._part_held():
            return (
                "the start of a reply came without its rest "
                f"({_shown(self._reader.held)})"
            )
        self.wrote = True
        self._owed.append(echo)
        try:
            self._write(port, frame)
        except NotSent:
            self.wrote = False
            del self._owed[-1]
            raise
        end = time.monotonic() + timeout
        looked = False
        while True:
            reply = self._next_frame(kind="")
            if reply is None:
                if looked and time.monotonic() >= end:
                    return f"the marker 0x{echo:02x} was not answered in {timeout:g} s"
                self._take_some()
                looked = True
            elif reply.opcode != echo:
                self._trace("drop", reply.frame)  # an older reply
                self._replies_dropped.append(reply.opcode)
            else:
                self._trace("rx", reply.frame)
                if not reply.ok:
                    return f"the marker was answered with status {reply.status}"
                more = self._with_reply()
                if more:
                    return more  # not one reply: the line is not clean
                self._owed.clear()
                return ""

    # -- internals --------------------------------------------------------

    def _trace(self, kind: str, data: bytes) -> None:
        hook = self.trace
        if hook is None or not data:
            return
        try:
            hook(kind, bytes(data))
        except Exception:  # a log that fails must not stop a Stop
            _log.exception("the trace function failed (%s, %d bytes)", kind, len(data))

    def _text(self, raw: bytes) -> None:
        self.text_lines += 1
        self._trace("text", raw)

    def _dropped(self, data: bytes) -> None:
        self._trace("drop", data)
        self._junk_count += len(data)
        if len(self._junk) < _SHOWN:
            self._junk += data[: _SHOWN - len(self._junk)]

    def _lost(self, exc: Exception) -> str:
        return f"the link to {self.name} failed: {exc}"

    @contextlib.contextmanager
    def _one_at_a_time(self) -> Iterator[None]:
        if self._busy:
            raise RuntimeError(
                "a strict link runs one exchange at a time (a trace function "
                "must not use the link)"
            )
        self._busy = True
        try:
            yield
        finally:
            self._busy = False

    def _frame_of(self, request: Request | bytes) -> tuple[bytes, int]:
        """The bytes of a request with one reply, and the opcode the reply echoes."""
        if isinstance(request, Request):
            if request.exchange is not Exchange.COMMAND:
                raise ValueError(
                    "a strict link carries requests with one reply, no file transfers"
                )
            frame = request.frame
        else:
            frame = bytes(request)
        opcode = raw_request_opcode(frame)
        if opcode == STREAM_FRAME_OPCODE and len(frame) - 3 > self.stream_max:
            raise ValueError(
                f"stream payload of {len(frame) - 3} bytes is larger than "
                f"stream_max ({self.stream_max}); a controller whose buffer "
                "cannot hold it reads the payload as commands"
            )
        return frame, opcode

    def _count_unasked(self, came: list[int], awaited: list[int]) -> None:
        """Count once when a reply came that no owed request accounts for."""
        left = list(awaited)
        for opcode in came:
            if opcode in left:
                left.remove(opcode)
            else:
                self.unasked += 1
                return

    def _part_held(self) -> bool:
        """Whether the reader holds the start of a reply (not of a text line)."""
        held = self._reader.held
        return bool(held) and held[0] != DIAGNOSTIC_SENTINEL

    def _doubt(self, found: str, hint: bool = True) -> str:
        """Why a reply that comes now cannot be trusted, or an empty string.

        ``found`` is what the look at the line found.
        """
        part = self._part_held()
        if not found and self._broken:
            found = f"earlier, {self._broken}"
        elif not found and self._owed:
            found = (
                f"the reply to an earlier request ({self._owed_text()}) has "
                "not come, and a reply now may be that one"
            )
        if not found or not hint:
            return found
        if self._broken:
            return found + "; this link confirms nothing more: open the port anew"
        if self._owed or part:
            return found + "; resync() first"
        return found  # what was on the line was taken off

    def _owed_text(self) -> str:
        shown = ", ".join(f"0x{opcode:02x}" for opcode in self._owed[:8])
        return shown + (" ..." if len(self._owed) > 8 else "")

    def _wait_out_a_cut_write(self) -> None:
        """Let the controller drop a command that a write left cut off."""
        if self._cut_at is not None:
            wait = self._cut_at + PARTIAL_COMMAND_WAIT - time.monotonic()
            if wait > 0:
                time.sleep(wait)

    def _write(self, port: SerialPortLike, frame: bytes) -> None:
        """Write a whole frame, or raise and note when the write was cut."""
        whole, count = False, None
        try:
            # No flush(): draining the output can block without a limit on a
            # stalled device. A serial port has its own limit for the write.
            count = port.write(frame)
            whole = count is None or count == len(frame)
        except Exception as exc:
            raise LinkFault(
                f"{self._lost(exc)} (while the command was written; the "
                "controller may hold a part of it)"
            ) from exc
        finally:
            # Also on an interrupt. The time is taken when the write ends.
            if not whole and count != 0:
                self._cut_at = time.monotonic()
                self._broken = self._broken or (
                    "a write did not end, and the controller may hold a part "
                    "of a command"
                )
        if count == 0:
            raise NotSent("not sent: the port took none of the command's bytes")
        if not whole:
            self._trace("tx", frame[:count])
            raise LinkFault(
                f"only {count} of {len(frame)} bytes of the command were "
                "written; the controller may hold a part of it"
            )
        self._trace("tx", frame)

    def _waiting(self) -> int:
        """Bytes that wait in the port. Takes none."""
        port = self._port
        if port is None:
            raise _PortFailed("the link is closed")
        try:
            return port.in_waiting
        except Exception as exc:
            # The port went away (cable, reset). It stays open: a later
            # request may still go out.
            raise _PortFailed(self._lost(exc)) from exc

    def _take(self, size: int) -> int:
        """Read up to ``size`` bytes into the reader; return how many came."""
        port = self._port
        if port is None:
            raise _PortFailed("the link is closed")
        try:
            data = port.read(size)
            self._reader.feed(data)
        except BaseException as exc:
            # A read that fails, or is interrupted, may have taken bytes:
            # where a reply starts is not known any more.
            what = str(exc) or type(exc).__name__
            text = f"a read of {self.name} did not end and may have lost bytes ({what})"
            self._broken = self._broken or text
            if isinstance(exc, Exception):
                raise _PortFailed(self._lost(exc)) from exc
            raise
        return len(data)

    def _take_some(self) -> int:
        waiting = self._waiting()
        return self._take(min(waiting, _READ_MAX) if waiting > 0 else 1)

    def _next_frame(self, kind: str = "rx") -> Response | None:
        """Give the next whole reply the reader holds, or None.

        Text lines are counted and passed over. Bytes that are no reply and
        no text line are a ``LinkFault`` at once, and break the link: what
        follows them cannot be trusted, also when it looks like a reply.
        ``kind`` is what a reply is traced as (empty: the caller does it).
        """
        while True:
            item = self._reader.next()
            if self._junk_count:
                # What the reader found behind those bytes is shown too.
                if isinstance(item, Response):
                    self._trace("drop", item.frame)
                elif item is not None:
                    self._trace("drop", item.raw)
                text = (
                    f"{self.name} sent {self._junk_count} byte(s) that are "
                    f"not a reply ({_shown(bytes(self._junk), self._junk_count)})"
                )
                self._junk, self._junk_count = bytearray(), 0
                self.unasked += 1
                self._broken = self._broken or (
                    text + ", and nothing says where a reply starts"
                )
                raise LinkFault(text)
            if item is None:
                held = self._reader.held
                if not self._reader.no_text and held[:1] not in (b"\x00", b"\x01"):
                    return None
                # A 0xFF and no text after it, known before a newline comes;
                # or a length byte that no reply has.
                wrong = self._reader.take_raw(len(self._reader))
            elif isinstance(item, Response):
                if item.ok and item.opcode in _FILE_REPLIES:
                    # Never asked for by this link, and what follows it is
                    # a file: bytes that would be read as replies.
                    self._trace("drop", item.frame)
                    self.unasked += 1
                    text = (
                        f"{self.name} began to send a file (a reply to "
                        f"0x{item.opcode:02x}): its bytes are no replies"
                    )
                    self._broken = self._broken or text
                    raise LinkFault(text)
                if kind:
                    self._trace(kind, item.frame)
                return item
            elif item.is_text:
                self._text(item.raw)
                continue
            else:
                wrong = item.raw  # 0xFF ... newline, and no text between
            self._trace("drop", wrong)
            self.unasked += 1
            text = (
                f"{self.name} sent {len(wrong)} byte(s) that are not a reply "
                f"({_shown(wrong)})"
            )
            self._broken = self._broken or (
                text + ", and nothing says where a reply starts"
            )
            raise LinkFault(text)

    def _before(self, when: str = "before the command was sent") -> str:
        """Look at what is on the line before a command is written.

        An empty string when nothing is there, or only text lines. Else what
        was found: a reply that is here now would be taken for the reply to
        the command that is about to go out. Whole replies found here are
        taken off the line, so that the request after this one starts clean.
        The start of a reply stays with the reader, so that its rest is read
        with it; until that comes (or a resync) the line is not clean.

        The look has a bound in reads and in time. When the line is not
        empty at that bound, only a part of what waits was seen, also when
        all of it was text: a reply may wait behind it. That is not a clean
        line.
        """
        problem = ""
        came: list[int] = []  # opcodes of the replies found
        first = b""
        empty = False
        end = time.monotonic() + _BEFORE_LIMIT
        try:
            for _ in range(_BEFORE_READS):
                waiting = self._waiting()
                if waiting <= 0:
                    empty = True
                    break
                self._take(min(waiting, _READ_MAX))
                while (reply := self._next_frame()) is not None:
                    came.append(reply.opcode)
                    first = first or reply.frame
                if came or time.monotonic() >= end:
                    break
            if not empty and not came:
                empty = self._waiting() <= 0
        except _PortFailed as exc:  # what the reader holds is looked at below
            problem = f"the line could not be read {when} ({exc})"
        except LinkFault as exc:
            problem = f"{when}, {exc}"
        try:
            while (reply := self._next_frame()) is not None:
                came.append(reply.opcode)
                first = first or reply.frame
        except LinkFault as exc:
            problem = problem or f"{when}, {exc}"
        if came:
            self._count_unasked(came, self._owed)
            count = "a reply" if len(came) == 1 else f"{len(came)} replies"
            return f"{count} came {when} ({_shown(first)})"
        if problem:
            return problem
        if self._part_held():
            return (
                f"the start of a reply is on the line {when} "
                f"({_shown(self._reader.held)}), and its rest has not come"
            )
        # Else nothing, or the start of a text line: its end comes before
        # the reply.
        if not empty:
            return (
                f"text lines kept coming {when}, and the line did not become "
                "empty: what waits behind them was not seen"
            )
        return ""

    def _with_reply(self) -> str:
        """Say what the reader holds right after a reply was taken.

        Without a read. An empty string when nothing, or text. The
        controller answers one command with one frame, so anything more that
        came in the same read is another program's reply, or the line is
        broken. Bytes that are the start of a reply stay with the reader.
        """
        try:
            reply = self._next_frame()
        except LinkFault as exc:
            return f"with the reply, {exc}"
        if reply is not None:
            self.unasked += 1
            return f"a second reply came with the reply ({_shown(reply.frame)})"
        if self._part_held():
            self.unasked += 1
            return f"more bytes came with the reply ({_shown(self._reader.held)})"
        return ""
