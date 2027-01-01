"""The command frame: one envelope for every command and every reply.

This module is pure (no I/O). It is the one place that knows the envelope
(wire format version 2 of 2026-12-31, "G6 controller link"); the layout is
given by the constants below.

```
byte 0      marker          F5
bytes 1-2   length N        little-endian; counts the opcode and the body
byte 3      request number  1-255 from the host; 0: sent by the controller unasked
byte 4      opcode          (of an unasked frame: its kind)
bytes 5..   body            command: the arguments
                            reply:   the status byte, then the payload
last 2      check sum       CRC-16/CCITT-FALSE over bytes 1 to the end of the
                            body, low byte first
```

The same in both directions. That is the frame before it is sent, N + 6
bytes. On the wire every byte behind the marker that has the marker's value
is sent as two, ``F6 01``, and every ``F6`` as ``F6 02`` (the check sum
bytes too). So ``F5`` on the wire is always the start of a frame, and a
frame that was cut takes nothing of the next with it. The length and the
check sum are those of the frame before it is sent.

A reply carries the request number and the opcode of the command it
answers.

[`Transport`][arena_interface.transport.Transport] writes and reads these
frames; the simulated controller of
[`testing`][arena_interface.testing] reads them by the controller's rules.
"""

from __future__ import annotations

import binascii
import re
from collections.abc import Callable
from dataclasses import dataclass
from typing import Final, Literal

__all__ = [
    "FIRST_REQUEST",
    "FRAME_ESCAPE",
    "FRAME_MARKER",
    "FRAME_OVERHEAD",
    "LAST_REQUEST",
    "LONG_COMMANDS",
    "MAX_COMMAND_LENGTH",
    "MAX_PLAIN_LENGTH",
    "MAX_REPLY_LENGTH",
    "UNASKED",
    "UNASKED_TEXT",
    "Frame",
    "FrameReader",
    "Response",
    "check_command",
    "crc16",
    "encode_frame",
    "escape",
    "next_request_number",
]

#: First byte of every frame, and on the wire nowhere else.
FRAME_MARKER = 0xF5
#: On the wire, the first of the two bytes that stand for a marker value or
#: for this value inside a frame.
FRAME_ESCAPE = 0xF6
#: The second of the two bytes, for each value that is sent as two.
_ESCAPED: Final = {FRAME_MARKER: 0x01, FRAME_ESCAPE: 0x02}
_UNESCAPED: Final = {second: value for value, second in _ESCAPED.items()}
#: The two bytes that are looked at one by one when a frame is read.
_SPECIAL: Final = re.compile(b"[" + re.escape(bytes(_ESCAPED)) + b"]")
#: Largest length field of a frame to the controller: the opcode and a
#: 16-level frame of 40 panels.
MAX_COMMAND_LENGTH = 8125
#: Largest length field of a command other than a stream frame and an upload
#: chunk; the controller refuses a longer one (status 1). It holds an Analog
#: Out table of 124 points and an I2C write of 251 bytes.
MAX_PLAIN_LENGTH = 255
#: The commands that may be longer than ``MAX_PLAIN_LENGTH``: a stream
#: frame (0x32) and an upload chunk (0x89).
LONG_COMMANDS = frozenset({0x32, 0x89})
#: Largest length field of a reply: a block read of 4096 bytes.
MAX_REPLY_LENGTH = 4110
#: Bytes of a frame that are not its body: marker, length (2), request
#: number, opcode, check sum (2). On the wire a frame is longer by one byte
#: for each of its bytes behind the marker that is sent as two.
FRAME_OVERHEAD = 7
#: Request number of a frame the controller sends unasked. Such a frame has
#: no status byte; its opcode byte is its kind.
UNASKED = 0
#: Kind of an unasked frame: debug text (UTF-8, one line, no newline), which
#: only a debug build sends. A host drops kinds it does not know.
UNASKED_TEXT = 0x01
#: The request numbers a host uses, in turn; after the last comes the first.
FIRST_REQUEST, LAST_REQUEST = 1, 255

#: Offsets and sizes of the header fields.
_LENGTH_AT, _REQUEST_AT, _OPCODE_AT, _BODY_AT = 1, 3, 4, 5
_CHECK_SIZE = 2
_BYTE_ORDER: Final[Literal["little"]] = "little"
#: Start value of the check sum (CRC-16/CCITT-FALSE: polynomial 0x1021).
_CRC_INIT = 0xFFFF


def crc16(data: bytes) -> int:
    """The check sum of a frame: CRC-16/CCITT-FALSE of ``data``.

    The same sum that pattern files carry.

    Example:
        >>> hex(crc16(b"123456789"))
        '0x29b1'
    """
    return binascii.crc_hqx(data, _CRC_INIT)


def next_request_number(number: int) -> int:
    """The request number that follows ``number`` (after the last, the first).

    Never the number of an unasked frame.

    Raises:
        ValueError: If ``number`` is not 0..255.
    """
    _check_byte(number, "number")
    return FIRST_REQUEST if number >= LAST_REQUEST else number + 1


def _check_byte(value: int, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool):
        raise TypeError(f"{name} must be an int, got {type(value).__name__}")
    if not 0 <= value <= 0xFF:
        raise ValueError(f"{name} must be 0..255, got {value}")
    return value


def as_bytes(data: bytes, name: str = "data") -> bytes:
    """``data`` as bytes, if it is bytes-like: ``bytes(5)`` would be five zeros.

    Raises:
        TypeError: If ``data`` is not bytes, a bytearray or a memoryview.
    """
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise TypeError(f"{name} must be bytes, got {type(data).__name__}")
    return bytes(data)


def command_parts(opcode: int, body: bytes = b"") -> tuple[int, bytes]:
    """The opcode and the arguments of a command, checked: an int and bytes.

    Nothing is converted that could turn into another command: ``True`` is
    not opcode 1, and ``5`` is not five zero bytes.

    Raises:
        TypeError: If the opcode is no int, or the body no bytes.
        ValueError: If the opcode is not 0..255, or the body is longer than
            any frame carries (``MAX_COMMAND_LENGTH``).

    Example:
        >>> opcode, body = command_parts(0x16, bytearray([0x90, 0x01]))
        >>> opcode, body.hex(" ")
        (22, '90 01')
    """
    _check_byte(opcode, "opcode")
    body = as_bytes(body, "body")
    if 1 + len(body) > MAX_COMMAND_LENGTH:
        raise ValueError(
            f"a frame carries at most {MAX_COMMAND_LENGTH - 1} body bytes, "
            f"got {len(body)}"
        )
    return int(opcode), body


def escape(data: bytes) -> bytes:
    """The bytes behind a frame's marker as they go on the wire.

    Example:
        >>> escape(bytes.fromhex("01 f5 02 f6 03")).hex(" ")
        '01 f6 01 02 f6 02 03'
    """
    for value in (FRAME_ESCAPE, FRAME_MARKER):  # the escape byte itself first
        pair = bytes([FRAME_ESCAPE, _ESCAPED[value]])
        data = data.replace(bytes([value]), pair)
    return bytes(data)


def encode_frame(request: int, opcode: int, body: bytes = b"") -> bytes:
    """Build a frame: the bytes to write for a command, or of a reply.

    Args:
        request: Request number, 0..255 (a host uses 1..255).
        opcode: Command opcode, 0..255.
        body: The arguments of a command; of a reply, the status byte and
            the payload.

    Returns:
        The frame, as it goes on the wire.

    Raises:
        TypeError: If a number is no int, or the body no bytes.
        ValueError: If a number is out of range or the body is longer than
            any frame carries (``MAX_COMMAND_LENGTH``). The smaller limits
            of a reply and of a plain command are the caller's.

    Example:
        >>> encode_frame(7, 0x30).hex(" ")
        'f5 01 00 07 30 b0 5d'
        >>> encode_frame(7, 0x16, bytes([0xF5, 0x00])).hex(" ")  # 245 Hz
        'f5 03 00 07 16 f6 01 00 2a 8c'
    """
    _check_byte(request, "request")
    opcode, body = command_parts(opcode, body)
    length = 1 + len(body)
    checked = length.to_bytes(2, _BYTE_ORDER) + bytes([request, opcode]) + body
    check = crc16(checked).to_bytes(_CHECK_SIZE, _BYTE_ORDER)
    return bytes([FRAME_MARKER]) + escape(checked + check)


def check_command(opcode: int, body: bytes) -> None:
    """Check that a command is one the controller takes: its size.

    A frame can carry more than the controller accepts for most commands
    (it answers a longer one with status 1): ``MAX_PLAIN_LENGTH`` bytes of
    opcode and arguments, and ``MAX_COMMAND_LENGTH`` for the two
    ``LONG_COMMANDS``.

    Raises:
        ValueError: If the command is longer.
    """
    _check_byte(opcode, "opcode")
    limit = MAX_COMMAND_LENGTH if opcode in LONG_COMMANDS else MAX_PLAIN_LENGTH
    if 1 + len(body) > limit:
        raise ValueError(
            f"command 0x{opcode:02x} carries at most {limit - 1} bytes of "
            f"arguments, got {len(body)}"
        )


@dataclass(frozen=True)
class Frame:
    """One frame, as sent or received.

    Attributes:
        request: The request number.
        opcode: The command.
        body: The bytes after the opcode.
    """

    request: int
    opcode: int
    body: bytes = b""

    @property
    def encoded(self) -> bytes:
        """The bytes of the frame on the wire."""
        return encode_frame(self.request, self.opcode, self.body)


@dataclass(frozen=True)
class Response:
    """The reply to a command.

    Attributes:
        status: Status byte; 0 means success.
        opcode: Opcode of the request this answers.
        payload: Bytes after the status byte; binary data or a message
            (ASCII, but for a dash in one of the firmware's texts).
        request: The number of the request this answers, 1..255.
    """

    status: int
    opcode: int
    payload: bytes
    request: int

    @classmethod
    def from_frame(cls, frame: Frame) -> Response:
        """Read a frame as a reply: its body is the status, then the payload.

        Raises:
            ValueError: If the frame was sent unasked (request number 0:
                it has no status byte, its opcode is its kind), or the body
                is empty (a reply has a status byte).
        """
        if frame.request == UNASKED:
            raise ValueError(
                f"a frame sent unasked (kind 0x{frame.opcode:02x}) is no reply"
            )
        if not frame.body:
            raise ValueError(f"the reply to 0x{frame.opcode:02x} has no status byte")
        return cls(frame.body[0], frame.opcode, frame.body[1:], frame.request)

    @property
    def ok(self) -> bool:
        """True if the device reported success (status 0)."""
        return self.status == 0

    @property
    def text(self) -> str:
        """The payload decoded as a message: UTF-8, invalid bytes replaced.

        The firmware's messages are ASCII but for a dash in one or two.
        """
        return self.payload.decode("utf-8", errors="replace")

    @property
    def frame(self) -> bytes:
        """The bytes of the reply on the wire.

        Raises:
            ValueError: If this is no reply a controller can send: request
                number 0, or more payload than a reply carries.
        """
        if self.request == UNASKED:
            raise ValueError("a reply carries the number of its request, 1..255")
        body = bytes([self.status]) + self.payload
        if 1 + len(body) > MAX_REPLY_LENGTH:
            raise ValueError(
                f"a reply carries at most {MAX_REPLY_LENGTH - 2} payload bytes, "
                f"got {len(self.payload)}"
            )
        return encode_frame(self.request, self.opcode, body)


class FrameReader:
    """Incremental parser of a byte stream that carries frames.

    Feed it bytes as they arrive and pull whole frames with
    [`next`][arena_interface.frame.FrameReader.next]. The rules:

    1. Bytes before a marker are skipped.
    2. A marker starts a frame, always. A frame that was begun and is not
       whole is given up then.
    3. Behind the marker ``F6 01`` is read as ``F5`` and ``F6 02`` as
       ``F6``. ``F6`` before any other byte ends the frame: it is given up.
    4. A length that no frame has ends the frame: it is given up.
    5. When all bytes of a frame are there, the check sum decides. Good: the
       frame is given out. Bad: it is given up.
    6. A frame that is not whole waits for its bytes, or for the next
       marker, as long as it must: no rule has a time in it.

    The bytes of a frame that is given up are skipped, all of them: none of
    them is a marker, so no frame can begin among them. The reader counts
    them (``discarded``) and the frames, by the two ways a frame ends
    without being given out (``bad`` and ``unfinished``), as the
    controller's link counters do.

    Example:
        >>> reader = FrameReader()
        >>> reader.feed(bytes.fromhex("ff f5 01 00 07"))
        >>> reader.next() is None  # not whole yet
        True
        >>> reader.feed(bytes.fromhex("30 b0 5d"))
        >>> reader.next()
        Frame(request=7, opcode=48, body=b'')
        >>> reader.discarded  # the byte before the marker
        1
    """

    def __init__(
        self,
        on_drop: Callable[[bytes], None] | None = None,
        *,
        max_length: int = MAX_REPLY_LENGTH,
    ) -> None:
        """Create an empty reader.

        Args:
            on_drop: Called with the bytes the reader skips because they
                belong to no frame.
            max_length: Largest length field of a frame. The default is a
                reply's, for a host.
        """
        self._buf = bytearray()  # received, not looked at yet
        self._raw = bytearray()  # the frame begun, as received; empty: none
        self._got = bytearray()  # the same behind its marker, as it was sent
        self._pair = False  # the last byte looked at was the first of two
        self._on_drop = on_drop
        self._max_length = max_length
        #: Number of bytes skipped so far that belonged to no good frame.
        self.discarded = 0
        #: Frames given up because the check sum, the length or an escape
        #: was wrong.
        self.bad = 0
        #: Frames given up because the next marker came before their last
        #: byte.
        self.unfinished = 0

    def __len__(self) -> int:
        """Number of buffered bytes that are not given out or skipped yet."""
        return len(self._raw) + len(self._buf)

    @property
    def held(self) -> bytes:
        """The buffered bytes, not removed: the start of a frame, if any."""
        return bytes(self._raw + self._buf)

    def feed(self, data: bytes) -> None:
        """Append bytes received."""
        self._buf += data

    def next(self) -> Frame | None:
        """Return the next whole frame, or None.

        Returns:
            A frame whose check sum is good, or None: every byte received
            was looked at, and more are needed. The start of a frame, if
            there is one, is kept.
        """
        buf, raw, got = self._buf, self._raw, self._got
        while buf:
            if not raw:  # between two frames
                at = buf.find(FRAME_MARKER)
                if at != 0:
                    self._skip(len(buf) if at < 0 else at)
                    continue
                self._take(1, keep=False)
                continue
            if self._pair:
                value = _UNESCAPED.get(buf[0])
                if value is None:  # no pair: the frame ends here
                    self._give_up(unfinished=buf[0] == FRAME_MARKER)
                    continue
                got.append(value)
                self._pair = False
                self._take(1, keep=False)
            else:
                need = self._missing()
                special = _SPECIAL.search(buf, 0, need)
                plain = need if special is None else special.start()
                if plain:
                    self._take(plain)
                elif buf[0] == FRAME_MARKER:  # a new start
                    self._give_up(unfinished=True)
                    continue
                else:
                    self._pair = True
                    self._take(1, keep=False)
                    continue
            if len(got) < _REQUEST_AT - 1:
                continue
            length = int.from_bytes(got[: _REQUEST_AT - 1], _BYTE_ORDER)
            if not 1 <= length <= self._max_length:
                self._give_up()
                continue
            if self._missing():
                continue
            end = len(got) - _CHECK_SIZE
            if crc16(bytes(got[:end])) != int.from_bytes(got[end:], _BYTE_ORDER):
                self._give_up()
                continue
            frame = Frame(
                got[_REQUEST_AT - 1],
                got[_OPCODE_AT - 1],
                bytes(got[_BODY_AT - 1 : end]),
            )
            raw.clear()
            got.clear()
            return frame
        return None

    def _missing(self) -> int:
        """Bytes (as sent) that the frame begun still lacks, as far as known."""
        got = self._got
        if len(got) < _REQUEST_AT - 1:
            return _REQUEST_AT - 1 - len(got)
        length = int.from_bytes(got[: _REQUEST_AT - 1], _BYTE_ORDER)
        return _OPCODE_AT - 1 + length + _CHECK_SIZE - len(got)

    def _take(self, n: int, *, keep: bool = True) -> None:
        """Move ``n`` bytes received to the frame begun."""
        buf = self._buf
        self._raw += buf[:n]
        if keep:
            self._got += buf[:n]
        del buf[:n]

    def _give_up(self, *, unfinished: bool = False) -> None:
        """Skip the frame begun: its bytes belong to no frame."""
        if unfinished:
            self.unfinished += 1
        else:
            self.bad += 1
        dropped = bytes(self._raw)
        self._raw.clear()
        self._got.clear()
        self._pair = False
        self._report(dropped)

    def _skip(self, n: int) -> None:
        dropped = bytes(self._buf[:n])
        del self._buf[:n]
        self._report(dropped)

    def _report(self, dropped: bytes) -> None:
        # The reader's own state first: the function may raise, or use the
        # reader.
        self.discarded += len(dropped)
        if self._on_drop is not None:
            self._on_drop(dropped)

    def clear(self) -> int:
        """Skip everything buffered and return how many bytes that was.

        The start of a frame goes with it, and is not counted as a frame.
        """
        n = len(self)
        if n:
            dropped = bytes(self._raw + self._buf)
            self._buf.clear()
            self._raw.clear()
            self._got.clear()
            self._pair = False
            self._report(dropped)
        return n
