from collections.abc import Callable

import pytest

from arena_interface.framing import (
    MAX_TEXT_LINE,
    DiagnosticLine,
    FrameReader,
    Response,
    check_request,
    encode_binary,
    encode_request,
    encode_stream,
)

# -- encode_binary ----------------------------------------------------------


@pytest.mark.parametrize(
    ("opcode", "params", "expected"),
    [
        (0x00, b"", "01 00"),  # ALL_OFF
        (0xFF, b"", "01 ff"),  # ALL_ON
        (0x70, bytes([0x05, 0x01]), "03 70 05 01"),  # SET_FRAME_POSITION 261
        (0x1B, bytes([1]), "02 1b 01"),
    ],
)
def test_encode_binary(opcode: int, params: bytes, expected: str) -> None:
    assert encode_binary(opcode, params).hex(" ") == expected


def test_encode_binary_max_length() -> None:
    frame = encode_binary(0xA2, bytes(48))
    assert frame[0] == 0x31
    assert len(frame) == 50


def test_encode_binary_too_long() -> None:
    with pytest.raises(ValueError, match="at most 48"):
        encode_binary(0xA2, bytes(49))


@pytest.mark.parametrize("opcode", [-1, 256])
def test_encode_binary_bad_opcode(opcode: int) -> None:
    with pytest.raises(ValueError):
        encode_binary(opcode)


def test_encode_binary_opcode_type() -> None:
    with pytest.raises(TypeError):
        encode_binary(True)


# -- encode_stream ----------------------------------------------------------


def test_encode_stream_header() -> None:
    payload = bytes(range(256)) * 4 + bytes(40)  # 1064 bytes = 2x10 GS2 frame
    frame = encode_stream(payload)
    assert frame[:3] == bytes([0x32, 0x28, 0x04])
    assert frame[3:] == payload


def test_encode_request_chooses_the_framing() -> None:
    assert encode_request(0x17) == encode_binary(0x17)
    assert encode_request(0x16, bytes([5, 0])) == bytes([0x03, 0x16, 5, 0])
    assert encode_request(0x32, b"FR\0\0") == encode_stream(b"FR\0\0")
    # Opcode first, no length: the rename and the two upload headers.
    assert encode_request(0x83, bytes([1, 0, 1, 97])) == bytes([0x83, 1, 0, 1, 97])
    assert encode_request(0x85, bytes(10)) == bytes([0x85]) + bytes(10)
    assert encode_request(0xE0, bytes(8)) == bytes([0xE0]) + bytes(8)
    with pytest.raises(ValueError):
        encode_request(0x100)


@pytest.mark.parametrize(
    ("opcode", "body"),
    [
        (0x17, bytes(49)),
        (0x32, b""),
        (0x32, bytes(0x10000)),
        # A rename that is cut would take the next command as its name; one
        # with bytes behind the name would have them read as a command.
        (0x83, b""),
        (0x83, bytes([1, 0, 0])),
        (0x83, bytes([1, 0, 3, 97, 98])),
        (0x83, bytes([1, 0, 1, 97, 0x01, 0xFF])),
        (0x83, bytes([1, 0, 64]) + b"a" * 64),
        # The header of an upload has one size.
        (0x85, bytes(9)),
        (0x85, bytes(11)),
        (0xE0, b""),
        (0xE0, bytes(9)),
    ],
)
def test_a_request_that_is_not_whole_is_not_encoded(opcode: int, body: bytes) -> None:
    with pytest.raises(ValueError):
        check_request(opcode, body)
    with pytest.raises(ValueError):
        encode_request(opcode, body)


def test_check_request_passes_what_is_encoded() -> None:
    for opcode, body in (
        (0x17, b""),
        (0x17, bytes(48)),
        (0x32, bytes(0xFFFF)),
        (0x83, bytes([0, 0, 63]) + b"a" * 63),
        (0x85, bytes(10)),
        (0xE0, bytes(8)),
    ):
        check_request(opcode, body)
        assert encode_request(opcode, body).endswith(body)


@pytest.mark.parametrize("size", [0, 0x10000])
def test_encode_stream_bad_size(size: int) -> None:
    with pytest.raises(ValueError):
        encode_stream(bytes(size))


# -- FrameReader ------------------------------------------------------------


def test_reader_single_frame() -> None:
    r = FrameReader()
    r.feed(bytes([0x04, 0x00, 0x17, 0x2C, 0x01]))
    assert r.next() == Response(status=0, opcode=0x17, payload=b"\x2c\x01")
    assert r.next() is None
    assert len(r) == 0


def test_reader_split_across_feeds() -> None:
    data = bytes([0x05, 0x01, 0x82]) + b"bad"
    r = FrameReader()
    for b in data[:-1]:
        r.feed(bytes([b]))
        assert r.next() is None
    r.feed(data[-1:])
    resp = r.next()
    assert isinstance(resp, Response)
    assert not resp.ok
    assert resp.text == "bad"


def test_reader_multiple_frames_in_one_chunk() -> None:
    r = FrameReader()
    r.feed(bytes([2, 0, 0x30, 2, 0, 0x00]))
    first, second = r.next(), r.next()
    assert isinstance(first, Response) and first.opcode == 0x30
    assert isinstance(second, Response) and second.opcode == 0x00


def test_reader_diagnostic_line() -> None:
    r = FrameReader()
    r.feed(b"\xff[123] hello")
    assert r.next() is None  # no newline yet
    r.feed(b" world\r\n" + bytes([2, 0, 0x33]))
    assert r.next() == DiagnosticLine("[123] hello world")
    resp = r.next()
    assert isinstance(resp, Response) and resp.opcode == 0x33


@pytest.mark.parametrize("runt", [bytes([0]), bytes([1, 0x55])])
def test_reader_drops_runt_frames(runt: bytes) -> None:
    r = FrameReader()
    r.feed(runt + bytes([2, 0, 0x34]))
    resp = r.next()
    assert isinstance(resp, Response) and resp.opcode == 0x34
    assert r.discarded == len(runt)


def test_reader_drops_invalid_length_byte() -> None:
    r = FrameReader()
    r.feed(bytes([0xC7, 2, 0, 0x34]))  # 199 > max response length
    resp = r.next()
    assert isinstance(resp, Response) and resp.opcode == 0x34
    assert r.discarded == 1


def test_reader_take_raw_and_clear() -> None:
    r = FrameReader()
    r.feed(b"abcdef")
    assert r.take_raw(4) == b"abcd"
    assert r.take_raw(10) == b"ef"
    r.feed(b"xyz")
    assert r.clear() == 3
    assert len(r) == 0


def test_response_frame_is_the_bytes_on_the_wire() -> None:
    r = FrameReader()
    wire = bytes([0x04, 0x01, 0x17, 0x2C, 0x01])
    r.feed(wire)
    reply = r.next()
    assert isinstance(reply, Response)
    assert reply.frame == wire
    assert Response(status=0, opcode=0x30, payload=b"").frame == b"\x02\x00\x30"


def test_diagnostic_line_keeps_its_bytes() -> None:
    r = FrameReader()
    r.feed(b"\xff[1] hi\r\n")
    line = r.next()
    assert isinstance(line, DiagnosticLine)
    assert line.raw == b"\xff[1] hi\r\n"
    assert line == DiagnosticLine("[1] hi")  # the bytes are not compared


def test_reader_reports_the_bytes_it_drops() -> None:
    dropped: list[bytes] = []
    r = FrameReader(on_drop=dropped.append)
    r.feed(b"\xfe\x01\x00" + bytes([0x02, 0x00, 0x30]))
    assert r.next() == Response(status=0, opcode=0x30, payload=b"")
    assert dropped == [b"\xfe", b"\x01\x00"]  # bad length byte, then a runt
    assert r.discarded == 3


_TEXT = "[ain] nominal \u00b110 V \u2014 no record\tok"


def _bounded() -> FrameReader:
    return FrameReader(max_line=MAX_TEXT_LINE)


@pytest.mark.parametrize("cut", range(1, len(_TEXT.encode()) + 2))
@pytest.mark.parametrize("reader", [FrameReader, _bounded])
def test_text_line_is_utf8(cut: int, reader: Callable[[], FrameReader]) -> None:
    """The firmware prints a dash and a plus-minus sign; a read may end in one."""
    r = reader()
    wire = b"\xff" + _TEXT.encode() + b"\r\n"
    r.feed(wire[:cut])
    assert r.next() is None and not r.no_text and not r.lost
    assert r.held == wire[:cut]
    r.feed(wire[cut:])
    line = r.next()
    assert line == DiagnosticLine(_TEXT) and line.is_text


_NO_TEXT = [
    bytes.fromhex("ff 00 c8 00 10 0a"),  # control bytes
    b"\xff\x1b[0m\n",  # an escape
    b"\xffabc\x7f\n",  # delete
    b"\xff\xc3\x28\n",  # no UTF-8
    b"\xffab\xe2\x82\n",  # a character that is cut off by the newline
    b"\xff[\x000] " + b"x" * 86 + b"\n",  # holds what could pass for a reply
]


@pytest.mark.parametrize("junk", _NO_TEXT)
@pytest.mark.parametrize("piecewise", [False, True])
@pytest.mark.parametrize("reader", [FrameReader, _bounded])
def test_a_line_that_is_no_text_is_one_item_and_says_so(
    junk: bytes, piecewise: bool, reader: Callable[[], FrameReader]
) -> None:
    """Nothing after the 0xFF is read as a frame, and the reply after it is found."""
    r = reader()
    wire = junk + bytes([2, 0, 0x34])
    items = []
    for piece in [wire[i : i + 1] for i in range(len(wire))] if piecewise else [wire]:
        r.feed(piece)
        while (item := r.next()) is not None:
            items.append(item)
    line, reply = items
    assert isinstance(line, DiagnosticLine) and line.raw == junk
    assert not line.is_text
    assert reply == Response(status=0, opcode=0x34, payload=b"")
    assert r.discarded == 0 and len(r) == 0


def test_no_text_is_known_before_the_newline_comes() -> None:
    r = FrameReader()
    r.feed(b"\xffab")
    assert r.next() is None and not r.no_text
    r.feed(b"\x00")
    assert r.next() is None and r.no_text and not r.lost
    assert r.held == b"\xffab\x00" and r.next_text() is None
    r.feed(b"\n")
    assert r.no_text
    line = r.next()
    assert isinstance(line, DiagnosticLine) and not line.is_text
    assert not r.no_text


@pytest.mark.parametrize(
    ("start", "text"),
    [
        (b"\xc2", True),
        (b"\xe2\x80", True),
        (b"\xed", True),
        (b"\xed\x9f", True),
        (b"\xed\xa0", False),  # a surrogate: no third byte makes a character
        (b"\xf0", True),
        (b"\xf4\x90", False),  # beyond the last code point
        (b"\xe0\x80", False),  # too long a form
        (b"\xc0", False),
        (b"\x80", False),  # a continuation byte and no start
    ],
)
def test_no_text_knows_a_character_that_cannot_be_finished(
    start: bytes, text: bool
) -> None:
    r = FrameReader()
    r.feed(b"\xffab" + start)
    assert r.next() is None and r.no_text is not text


def test_a_reader_without_a_bound_waits_for_the_newline() -> None:
    """As before: a line ends at the next newline, whenever it comes."""
    r = FrameReader()
    r.feed(b"\xff" + b"a" * 5000)
    assert r.next() is None and not r.no_text and not r.lost
    r.feed(b"\n")
    line = r.next()
    assert isinstance(line, DiagnosticLine) and len(line.raw) == 5002 and line.is_text


def test_a_bounded_reader_takes_a_line_up_to_its_bound() -> None:
    r = _bounded()
    r.feed(b"\xff" + b"a" * (MAX_TEXT_LINE - 2) + b"\n")
    line = r.next()
    assert isinstance(line, DiagnosticLine) and len(line.raw) == MAX_TEXT_LINE
    assert line.is_text

    r = _bounded()
    r.feed(b"\xff" + b"a" * (MAX_TEXT_LINE - 2))
    assert r.next() is None  # the newline may still come
    assert not r.no_text and not r.lost
    r.feed(b"a")
    assert r.next() is None and r.no_text and r.lost  # it cannot any more


@pytest.mark.parametrize(
    ("tail", "fits"),
    [
        (b"aaa", True),  # 511 bytes: the newline still fits
        (b"a\xc2\xb1", True),  # a whole character of two bytes
        (b"aa\xc2", False),  # its second byte and the newline do not fit
        (b"\xe2\x80\x94", True),  # a whole dash
        (b"a\xe2\x80", False),
    ],
)
def test_no_text_counts_the_room_a_cut_character_needs(tail: bytes, fits: bool) -> None:
    r = _bounded()
    r.feed(b"\xff" + b"a" * (MAX_TEXT_LINE - 5) + tail)
    assert len(r) == MAX_TEXT_LINE - 1
    assert r.next() is None and r.no_text is not fits and not r.lost


@pytest.mark.parametrize("piece", [1, 100, 5000])
def test_a_line_without_an_end_is_lost_whatever_the_reads(piece: int) -> None:
    """The newline comes too late, and a reply after it: nothing is given out."""
    wire = b"\xff" + bytes(MAX_TEXT_LINE - 1) + b"\n" + bytes([2, 0, 0x34])
    r = _bounded()
    for i in range(0, len(wire), piece):
        r.feed(wire[i : i + piece])
        assert r.next() is None
    assert r.lost and r.discarded == 0 and len(r) == len(wire)
    assert r.next_text() is None
    # The caller ends that state.
    assert r.clear() == len(wire) and not r.lost and not r.no_text
    r.feed(bytes([2, 0, 0x34]))
    assert r.next() == Response(status=0, opcode=0x34, payload=b"")


def test_take_raw_hands_over_what_a_lost_line_held() -> None:
    wire = b"\xff" + b"a" * MAX_TEXT_LINE
    r = _bounded()
    r.feed(wire + bytes([2, 0, 0x34]))
    assert r.next() is None and r.lost
    assert r.take_raw(len(wire)) == wire and not r.lost
    assert r.next() == Response(status=0, opcode=0x34, payload=b"")


@pytest.mark.parametrize("reader", [FrameReader, _bounded])
def test_a_lost_newline_before_a_reply_cannot_be_told(
    reader: Callable[[], FrameReader],
) -> None:
    """The reply's first byte is a newline: the line ends there, as text."""
    header = bytes([0x0A, 0x00, 0x84]) + (256).to_bytes(8, "little")
    r = reader()
    r.feed(b"\xff[1] hi")  # its newline was lost
    assert r.next() is None and not r.no_text and not r.lost
    r.feed(header)
    line = r.next()
    assert isinstance(line, DiagnosticLine) and line.is_text
    assert line.raw == b"\xff[1] hi\n"
    # The rest of the header is not found as a reply.
    rest = []
    while (item := r.next()) is not None:
        rest.append(item)
    assert Response(0, 0x84, header[3:]) not in rest


@pytest.mark.parametrize("bad", [2.5, True, "512"])
def test_max_line_must_be_an_int(bad: object) -> None:
    with pytest.raises(TypeError, match="max_line"):
        FrameReader(max_line=bad)  # type: ignore[arg-type]
    assert FrameReader(max_line=2).next() is None  # the smallest bound


def test_no_text_and_lost_are_about_a_line_only() -> None:
    r = _bounded()
    assert not r.no_text and not r.lost and r.held == b""
    r.feed(bytes([150]) + bytes(140))  # the start of a long reply
    assert r.next() is None and not r.no_text and not r.lost
    with pytest.raises(ValueError, match="max_line"):
        FrameReader(max_line=1)


def test_next_text_gives_a_line_that_is_no_text_too() -> None:
    """In its place in the stream: the caller looks at ``is_text``."""
    r = FrameReader()
    raw = bytes.fromhex("ff 00 c8 00 10 0a")
    r.feed(raw + b"\xffok\n")
    first, second = r.next_text(), r.next_text()
    assert first is not None and first.raw == raw and not first.is_text
    assert second == DiagnosticLine("ok") and second.is_text
    assert first == DiagnosticLine(first.text)  # is_text is not compared
