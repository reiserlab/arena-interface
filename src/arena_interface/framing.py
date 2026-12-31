r"""Byte-level framing of the controller's serial protocol.

This module is pure (no I/O). It builds request frames and splits the byte
stream coming back from the device into response frames and diagnostic text
lines. See ``docs/PROTOCOL.md`` § Message framing for the wire format.

Request framings:

* binary command: ``[len, opcode, params...]`` with ``len`` = bytes after it,
  at most ``0x31``;
* stream frame: ``[0x32, len_lo, len_hi, payload...]``;
* opcode-first commands (``0x83``, ``0x85``, ``0xE0``): the opcode, then the
  arguments, with no length.

[`encode_request`][arena_interface.framing.encode_request] is the one place
that chooses among them: the message layer names a command by its opcode and
its arguments, and does not know the envelope.

Device output:

* response frame: ``[len, status, echo_opcode, payload...]``;
* diagnostic line (DEBUG_SERIAL firmware builds only): ``0xFF`` followed by
  text (UTF-8) up to and including ``\n``.
"""

from __future__ import annotations

import codecs
import logging
from collections.abc import Callable
from dataclasses import dataclass, field

__all__ = [
    "DIAGNOSTIC_SENTINEL",
    "MAX_BINARY_LENGTH",
    "MAX_BINARY_PARAMS",
    "MAX_RESPONSE_LENGTH",
    "MAX_STREAM_PAYLOAD",
    "MAX_TEXT_LINE",
    "OPCODE_FIRST",
    "STREAM_FRAME_OPCODE",
    "DiagnosticLine",
    "FrameReader",
    "Response",
    "check_request",
    "encode_binary",
    "encode_request",
    "encode_stream",
]

_log = logging.getLogger(__name__)

#: Largest legal length byte of a binary command (firmware ``0x31``).
MAX_BINARY_LENGTH = 0x31
#: Most parameter bytes a binary command can carry (length byte minus opcode).
MAX_BINARY_PARAMS = MAX_BINARY_LENGTH - 1
#: Opcode / discriminator of a stream frame.
STREAM_FRAME_OPCODE = 0x32
#: Largest stream-frame payload the u16 length field can describe.
MAX_STREAM_PAYLOAD = 0xFFFF
#: Opcodes of the requests that begin with the opcode and have no length:
#: the rename, and the headers of the pattern and the firmware upload.
OPCODE_FIRST = frozenset({0x83, 0x85, 0xE0})
_RENAME = 0x83
#: Longest name of a rename (the controller drops a longer one unanswered).
_MAX_RENAME = 63
#: Bytes after the opcode in the header of an upload: the pattern index (2)
#: and the size (8), or the size alone. The file follows the header.
_UPLOAD_HEADER = {0x85: 10, 0xE0: 8}
#: First byte of a diagnostic text line; never a valid response length.
DIAGNOSTIC_SENTINEL = 0xFF
#: Largest response length byte (200-byte buffer minus the length byte).
MAX_RESPONSE_LENGTH = 198
#: Smallest response length byte (status + echo opcode).
MIN_RESPONSE_LENGTH = 2
#: A bound for one diagnostic line, the ``0xFF`` and the newline included,
#: for a reader that is given one (``FrameReader(max_line=MAX_TEXT_LINE)``).
#: The firmware reckons with 110 bytes a line and does not enforce that; this
#: number is the library's.
MAX_TEXT_LINE = 512


def _is_text(body: bytes, whole: bool = True) -> bool:
    """Whether ``body`` (between ``0xFF`` and the newline) can be text.

    Text is UTF-8 (the firmware prints a dash and a plus-minus sign) with no
    control byte other than tab and carriage return. ``whole`` False: the
    line has not ended, and may stop inside a character of several bytes.
    """
    if any((b < 0x20 and b not in (0x09, 0x0D)) or b == 0x7F for b in body):
        return False
    decoder = codecs.getincrementaldecoder("utf-8")()
    try:
        decoder.decode(body, final=whole)
    except UnicodeDecodeError:
        return False
    cut = decoder.getstate()[0]  # the bytes of a character that is not whole
    if not cut:
        return True
    # The decoder waits for the rest of some starts that no rest can
    # complete (ED A0 ..., a surrogate). The lowest or the highest rest
    # completes every start that can be completed.
    missing = _missing(cut)
    return any(_decodes(cut + bytes([rest]) * missing) for rest in (0x80, 0xBF))


def _missing(cut: bytes) -> int:
    """Bytes that the character begun by ``cut`` still lacks."""
    lead = cut[0]
    size = 4 if lead >= 0xF0 else 3 if lead >= 0xE0 else 2
    return size - len(cut)


def _decodes(data: bytes) -> bool:
    try:
        data.decode("utf-8")
    except UnicodeDecodeError:
        return False
    return True


def _check_byte(value: int, name: str) -> int:
    if not isinstance(value, int) or isinstance(value, bool):
        raise TypeError(f"{name} must be an int, got {type(value).__name__}")
    if not 0 <= value <= 0xFF:
        raise ValueError(f"{name} must be 0..255, got {value}")
    return value


def encode_binary(opcode: int, params: bytes = b"") -> bytes:
    """Build a binary command frame ``[len, opcode, params...]``.

    Args:
        opcode: Command opcode, 0..255.
        params: Parameter bytes, at most 48 of them.

    Returns:
        The frame to write to the port.

    Raises:
        ValueError: If the opcode is out of range or there are too many
            parameter bytes for binary framing.

    Example:
        >>> encode_binary(0x70, bytes([5, 0])).hex(" ")
        '03 70 05 00'
    """
    _check_byte(opcode, "opcode")
    params = bytes(params)
    if len(params) > MAX_BINARY_PARAMS:
        raise ValueError(
            f"binary commands carry at most {MAX_BINARY_PARAMS} parameter bytes, "
            f"got {len(params)}"
        )
    return bytes([len(params) + 1, opcode]) + params


def encode_stream(payload: bytes) -> bytes:
    """Build a stream frame ``[0x32, len_lo, len_hi, payload...]``.

    Args:
        payload: Frame payload ("FR" prefix plus panel blocks).

    Returns:
        The frame to write to the port.

    Raises:
        ValueError: If the payload is empty or longer than 65535 bytes.
    """
    payload = bytes(payload)
    if not 0 < len(payload) <= MAX_STREAM_PAYLOAD:
        raise ValueError(
            f"stream payload must be 1..{MAX_STREAM_PAYLOAD} bytes, got {len(payload)}"
        )
    return bytes([STREAM_FRAME_OPCODE]) + len(payload).to_bytes(2, "little") + payload


def check_request(opcode: int, body: bytes = b"") -> None:
    """Refuse a command that no request framing carries as one whole request.

    A command with a length byte holds 48 argument bytes at most, a stream
    frame 1 to 65535. The three requests that begin with their opcode have
    no length the controller could go by, so their arguments must have the
    size the controller counts: a rename the index, the length of the name
    (1 to 63) and a name of that length; the header of an upload its 10 or
    8 bytes. Fewer bytes would make the controller take the next command as
    the rest, more would be read as a command of their own.

    Raises:
        ValueError: If the opcode is out of range or the arguments do not fit.
    """
    _check_byte(opcode, "opcode")
    size = len(body)
    if opcode == STREAM_FRAME_OPCODE:
        if not 0 < size <= MAX_STREAM_PAYLOAD:
            raise ValueError(
                f"stream payload must be 1..{MAX_STREAM_PAYLOAD} bytes, got {size}"
            )
    elif opcode == _RENAME:
        if not (size >= 4 and 1 <= body[2] <= _MAX_RENAME and size == 3 + body[2]):
            raise ValueError(
                "a rename is the index (2 bytes), the length of the name "
                f"(1..{_MAX_RENAME}) and a name of that length"
            )
    elif opcode in _UPLOAD_HEADER:
        if size != _UPLOAD_HEADER[opcode]:
            raise ValueError(
                f"the header of upload 0x{opcode:02x} has "
                f"{_UPLOAD_HEADER[opcode]} bytes after the opcode, got {size}"
            )
    elif size > MAX_BINARY_PARAMS:
        raise ValueError(
            f"binary commands carry at most {MAX_BINARY_PARAMS} parameter bytes, "
            f"got {size}"
        )


def encode_request(opcode: int, body: bytes = b"") -> bytes:
    """Put the envelope around a command: the bytes to write for it.

    The one place that knows which of the request framings a command has.

    Args:
        opcode: Command opcode, 0..255.
        body: The command's arguments (for a stream frame: the payload; for
            an upload: the header's fields, without the file).

    Returns:
        The request as written to the port: one whole request (for an
        upload: the whole header).

    Raises:
        ValueError: As [`check_request`][arena_interface.framing.check_request].

    Example:
        >>> encode_request(0x70, bytes([5, 0])).hex(" ")
        '03 70 05 00'
        >>> encode_request(0x32, b"FR").hex(" ")
        '32 02 00 46 52'
    """
    body = bytes(body)
    check_request(opcode, body)
    if opcode == STREAM_FRAME_OPCODE:
        return bytes([opcode]) + len(body).to_bytes(2, "little") + body
    if opcode in OPCODE_FIRST:
        return bytes([opcode]) + body
    return bytes([len(body) + 1, opcode]) + body


@dataclass(frozen=True)
class Response:
    """One response frame from the device.

    Attributes:
        status: Status byte; 0 means success.
        opcode: Opcode of the request this answers (the echo byte).
        payload: Bytes after the echo byte; binary data or an ASCII message.
    """

    status: int
    opcode: int
    payload: bytes

    @property
    def ok(self) -> bool:
        """True if the device reported success (status 0)."""
        return self.status == 0

    @property
    def text(self) -> str:
        """The payload decoded as an ASCII message (invalid bytes replaced)."""
        return self.payload.decode("ascii", errors="replace")

    @property
    def frame(self) -> bytes:
        """The bytes of the response: ``[length, status, echo, payload...]``."""
        return bytes([len(self.payload) + 2, self.status, self.opcode]) + self.payload


@dataclass(frozen=True)
class DiagnosticLine:
    """A debug text line emitted by DEBUG_SERIAL firmware builds.

    Attributes:
        text: The line without the sentinel byte and trailing newline
            (bytes that are no UTF-8 replaced).
        raw: The line as it was on the wire, sentinel and newline included
            (not compared: two lines with the same text are equal).
        is_text: False when what stands between the ``0xFF`` and the newline
            is not text (UTF-8 without control bytes other than tab and
            carriage return): the bytes are then something else that began
            with ``0xFF`` and held a newline. What to make of that is the
            caller's: the library's transport logs such a line like any
            other. Not compared: two lines with the same text are equal
            (and one member of a set) whatever ``is_text`` says.
    """

    text: str
    raw: bytes = field(default=b"", compare=False, repr=False)
    is_text: bool = field(default=True, compare=False)

    @classmethod
    def from_raw(cls, raw: bytes) -> DiagnosticLine:
        """Make a line from its bytes, ``0xFF ... newline``."""
        body = bytes(raw[1:-1])
        text = body.decode("utf-8", errors="replace")
        return cls(text.rstrip("\r"), bytes(raw), _is_text(body))


class FrameReader:
    r"""Incremental parser for the device-to-host byte stream.

    Feed it bytes as they arrive and pull complete items with
    [`next`][arena_interface.framing.FrameReader.next]. Bytes that cannot start
    a valid frame are dropped (and logged) so the reader resynchronises on its
    own. During a bulk transfer the caller takes raw bytes with
    [`take_raw`][arena_interface.framing.FrameReader.take_raw] instead.

    Everything from a ``0xFF`` to the next newline is given out as one
    [`DiagnosticLine`][arena_interface.framing.DiagnosticLine], whose
    ``is_text`` says whether it is text; nothing in it is read as a frame,
    since a reply could be made of it. A caller that judges the link can
    know more, and sooner:
    [`no_text`][arena_interface.framing.FrameReader.no_text] says that the
    bytes held after a ``0xFF`` cannot be a text line, before a newline
    comes, and with ``max_line`` the reader looks for the newline within
    that many bytes only. When it does not come, the reader holds what it
    has and gives out nothing more
    ([`lost`][arena_interface.framing.FrameReader.lost]): nothing says where
    the next reply starts.

    What none of this can tell: a line that lost its newline and is followed
    by a reply. The line then ends at the next newline byte, which may be a
    byte of that reply (the size header of a file transfer starts with one),
    and what the reader gives out is text all the same. The protocol has no
    check byte.

    Example:
        >>> reader = FrameReader()
        >>> reader.feed(bytes([0x04, 0x00, 0x17, 0x2C]))
        >>> reader.next() is None  # incomplete: one byte missing
        True
        >>> reader.feed(b"\x01")
        >>> reader.next()
        Response(status=0, opcode=23, payload=b',\x01')
    """

    def __init__(
        self,
        on_drop: Callable[[bytes], None] | None = None,
        *,
        max_line: int | None = None,
    ) -> None:
        """Create an empty reader.

        Args:
            on_drop: Called with the bytes the reader drops because they
                cannot start a valid frame.
            max_line: Most bytes of a diagnostic line, the ``0xFF`` and the
                newline included (``MAX_TEXT_LINE`` is a value to use).
                Default: no bound, a line ends at the next newline whenever
                that comes. With a bound, look at ``lost`` when ``next``
                returns None: ``feed`` still appends then (the bytes may be
                the raw part of a bulk transfer).
        """
        if max_line is not None:
            if not isinstance(max_line, int) or isinstance(max_line, bool):
                kind = type(max_line).__name__
                raise TypeError(f"max_line must be an int or None, got {kind}")
            if max_line < 2:
                raise ValueError(f"max_line must be 2 or more, got {max_line}")
        self._buf = bytearray()
        self._on_drop = on_drop
        self._max_line = max_line
        #: Number of bytes dropped while resynchronising.
        self.discarded = 0

    def __len__(self) -> int:
        """Number of buffered, not yet parsed bytes."""
        return len(self._buf)

    @property
    def held(self) -> bytes:
        """The buffered bytes, not removed.

        After ``next`` returned None: the start of a reply or of a line.
        """
        return bytes(self._buf)

    @property
    def no_text(self) -> bool:
        """True when the held bytes start with ``0xFF`` and cannot be a text line.

        What follows the ``0xFF`` is not text, or (with ``max_line``) the
        line cannot end within the bound. Known before the newline comes.
        Each call looks through the held line again: a caller that asks
        after every read should give the reader a bound.
        """
        if not self._buf or self._buf[0] != DIAGNOSTIC_SENTINEL:
            return False
        end = self._line_end()
        if end >= 0:
            return not _is_text(bytes(self._buf[1:end]))
        if self._max_line is None:
            return not _is_text(bytes(self._buf[1:]), whole=False)
        body = bytes(self._buf[1 : self._max_line])
        if not _is_text(body, whole=False):
            return True
        # Room for the rest of a character that is not whole, and the newline.
        cut = codecs.getincrementaldecoder("utf-8")()
        cut.decode(body)
        pending = cut.getstate()[0]
        need = (_missing(pending) if pending else 0) + 1
        return len(self._buf) + need > self._max_line

    @property
    def lost(self) -> bool:
        """True when a ``0xFF`` is held and no newline came within ``max_line``.

        The reader then gives out nothing more: what is held is no line and
        no reply, and nothing says where the next reply starts. The reader
        keeps what it is fed, so the caller must act: ``clear`` ends the
        state and drops the bytes, ``take_raw`` hands them over (what stays
        behind is then parsed from its first byte, which need not be the
        start of anything). Always False without ``max_line``.
        """
        return (
            self._max_line is not None
            and len(self._buf) >= self._max_line
            and self._buf[0] == DIAGNOSTIC_SENTINEL
            and self._line_end() < 0
        )

    def _line_end(self) -> int:
        """Index of the newline of the line at the start of the buffer, or -1."""
        if self._max_line is None:
            return self._buf.find(b"\n", 1)
        return self._buf.find(b"\n", 1, self._max_line)

    def feed(self, data: bytes) -> None:
        """Append bytes received from the device."""
        self._buf += data

    def next(self) -> Response | DiagnosticLine | None:
        """Return the next complete item, or None.

        None: more bytes are needed, or (``lost``) no more bytes can help.
        """
        while self._buf:
            first = self._buf[0]
            if first == DIAGNOSTIC_SENTINEL:
                end = self._line_end()
                if end < 0:
                    return None  # the line has not ended, or never will (lost)
                raw = bytes(self._buf[: end + 1])
                del self._buf[: end + 1]
                return DiagnosticLine.from_raw(raw)
            if first > MAX_RESPONSE_LENGTH:
                self._drop(1, f"invalid length byte 0x{first:02x}")
                continue
            total = 1 + first
            if len(self._buf) < total:
                return None
            if first < MIN_RESPONSE_LENGTH:
                self._drop(total, "runt frame")
                continue
            frame = bytes(self._buf[:total])
            del self._buf[:total]
            return Response(status=frame[1], opcode=frame[2], payload=frame[3:])
        return None

    def next_text(self) -> DiagnosticLine | None:
        """Return the next item only if it is a complete line (``0xFF ... newline``).

        For text the device sent right after a response: it can be taken
        without touching bytes that may be the raw part of a bulk transfer.
        """
        if not self._buf or self._buf[0] != DIAGNOSTIC_SENTINEL:
            return None
        if self._line_end() < 0:
            return None
        item = self.next()
        assert isinstance(item, DiagnosticLine)
        return item

    def take_raw(self, max_bytes: int) -> bytes:
        """Remove and return up to ``max_bytes`` buffered bytes, unparsed."""
        out = bytes(self._buf[:max_bytes])
        del self._buf[:max_bytes]
        return out

    def clear(self) -> int:
        """Discard everything buffered and return how many bytes were dropped."""
        n = len(self._buf)
        self._buf.clear()
        return n

    def _drop(self, n: int, reason: str) -> None:
        _log.warning("dropping %d byte(s) from device: %s", n, reason)
        if self._on_drop is not None:
            self._on_drop(bytes(self._buf[:n]))
        del self._buf[:n]
        self.discarded += n
