"""The command frame: encoding, and the reader's search rules.

``data/command_frame_vectors.json`` is the firmware session's file of
2026-12-31 (wire format version 1a), as it came. The reader here is a
host's: the controller's rules with their times are tested on the simulated
controller (``test_fake_port.py``), with the sequences of the same file.
"""

import hashlib
import json
import random
from pathlib import Path

import pytest

from arena_interface._crc import crc16_ccitt_false
from arena_interface.frame import (
    FIRST_REQUEST,
    FRAME_MARKER,
    FRAME_OVERHEAD,
    LAST_REQUEST,
    MAX_COMMAND_LENGTH,
    MAX_PLAIN_LENGTH,
    MAX_REPLY_LENGTH,
    UNASKED,
    UNASKED_TEXT,
    Frame,
    FrameReader,
    Response,
    command_parts,
    crc16,
    encode_frame,
    next_request_number,
)

_PATH = Path(__file__).parent / "data" / "command_frame_vectors.json"
_FILE = json.loads(_PATH.read_text())
VECTORS = [
    pytest.param(
        v["request"],
        v["opcode"],
        bytes.fromhex(v["body"]),
        bytes.fromhex(v["frame"]),
        v["direction"],
        id=v["name"],
    )
    for v in _FILE["frames"]
]
REPLIES = [v for v in _FILE["frames"] if v["direction"] == "controller to host"]

STOP = encode_frame(9, 0x30)
ALL_ON = encode_frame(8, 0xFF, b"\x03")


def _all(reader: FrameReader, *, final: bool = False) -> list[Frame]:
    out = []
    while (frame := reader.next(final=final)) is not None:
        out.append(frame)
    return out


# -- encoding ---------------------------------------------------------------


def test_the_vector_file_is_the_one_expected() -> None:
    """The copy of 2026-12-31 10:23, version 1a (see ``data/README.md``)."""
    assert hashlib.sha256(_PATH.read_bytes()).hexdigest() == (
        "41e2872f85c918b572fe9d4d97a385ef0b3afc862dad1bc1d05b4dcc7ddd3a4d"
    )
    assert len(VECTORS) == 17 and len(REPLIES) == 7 and len(_FILE["sequences"]) == 14


@pytest.mark.parametrize(
    ("request_", "opcode", "body", "expected", "direction"), VECTORS
)
def test_encode_frame(
    request_: int, opcode: int, body: bytes, expected: bytes, direction: str
) -> None:
    frame = encode_frame(request_, opcode, body)
    assert frame == expected
    assert len(frame) == FRAME_OVERHEAD + len(body)
    assert Frame(request_, opcode, body).encoded == frame
    largest = MAX_REPLY_LENGTH if "to host" in direction else MAX_COMMAND_LENGTH
    reader = FrameReader(max_length=largest)
    reader.feed(frame)
    assert reader.next() == Frame(request_, opcode, body)
    assert reader.next() is None and len(reader) == 0 and reader.discarded == 0


def test_the_limits() -> None:
    """Section 3 of the wire format."""
    assert MAX_COMMAND_LENGTH == 1 + 4 + 40 * 203  # a 16-level frame of 40 panels
    assert MAX_REPLY_LENGTH == 1 + 1 + 12 + 4096  # a block read of 4096 bytes
    assert MAX_PLAIN_LENGTH == 67


def test_the_layout() -> None:
    frame = encode_frame(0x12, 0x34, b"\xaa\xbb\xcc")
    assert frame[0] == FRAME_MARKER == 0xF5
    assert int.from_bytes(frame[1:3], "little") == 4  # the opcode and the body
    assert frame[3] == 0x12 and frame[4] == 0x34 and frame[5:8] == b"\xaa\xbb\xcc"
    # The check sum covers the length to the end of the body, low byte first.
    assert int.from_bytes(frame[8:], "little") == crc16(frame[1:8])


def test_the_check_sum_is_the_pattern_files() -> None:
    assert crc16(b"123456789") == 0x29B1
    rng = random.Random(1)
    for size in (0, 1, 7, 1071, 4071):
        data = rng.randbytes(size)
        assert crc16(data) == crc16_ccitt_false(data)


def test_stream_frame_sizes() -> None:
    """Seven bytes around the payload (the design note's table)."""
    for payload, total in ((1064, 1071), (4064, 4071), (8124, 8131)):
        assert len(encode_frame(10, 0x32, bytes(payload))) == total
    with pytest.raises(ValueError, match="at most 8124 body bytes"):
        encode_frame(1, 0x32, bytes(8125))


@pytest.mark.parametrize(("request_", "opcode"), [(-1, 0), (256, 0), (0, -1), (0, 256)])
def test_encode_frame_bad_numbers(request_: int, opcode: int) -> None:
    with pytest.raises(ValueError):
        encode_frame(request_, opcode)


def test_encode_frame_number_types() -> None:
    with pytest.raises(TypeError):
        encode_frame("1", 0x30)  # type: ignore[arg-type]
    with pytest.raises(TypeError):
        encode_frame(1, True)


def test_request_numbers_go_round_without_the_unasked_one() -> None:
    assert (UNASKED, FIRST_REQUEST, LAST_REQUEST) == (0, 1, 255)
    assert UNASKED_TEXT == 0x01
    number, seen = LAST_REQUEST, []
    for _ in range(255):
        number = next_request_number(number)
        seen.append(number)
    assert seen == list(range(1, 256))
    assert next_request_number(255) == 1 and next_request_number(0) == 1
    for bad in (-1, 256):
        with pytest.raises(ValueError):
            next_request_number(bad)


# -- a reply ----------------------------------------------------------------


def test_a_reply_is_status_then_payload() -> None:
    reply = Response.from_frame(Frame(7, 0x17, b"\x00\x2c\x01"))
    assert reply == Response(0, 0x17, b"\x2c\x01", 7)
    assert reply.ok and reply.request == 7
    assert reply.frame == encode_frame(7, 0x17, b"\x00\x2c\x01")
    refused = Response.from_frame(Frame(8, 0x16, b"\x01No"))
    assert not refused.ok and refused.text == "No"


def test_a_reply_without_a_status_byte_is_none() -> None:
    with pytest.raises(ValueError, match="no status byte"):
        Response.from_frame(Frame(7, 0x17))


def test_a_frame_sent_unasked_is_no_reply() -> None:
    """Its first body byte is text, not a status."""
    text = next(v for v in _FILE["frames"] if v["request"] == 0)
    frame = Frame(0, text["opcode"], bytes.fromhex(text["body"]))
    assert (frame.opcode, frame.body) == (UNASKED_TEXT, b"[1234] hello")
    with pytest.raises(ValueError, match="unasked"):
        Response.from_frame(frame)
    with pytest.raises(ValueError, match="1..255"):
        _ = Response(0, 0x17, b"", 0).frame


def test_a_reply_has_its_largest_payload() -> None:
    largest = Response(0, 0x8C, bytes(MAX_REPLY_LENGTH - 2), 5)
    reader = FrameReader()
    reader.feed(largest.frame)
    assert reader.next() == Frame(5, 0x8C, bytes(MAX_REPLY_LENGTH - 1))
    with pytest.raises(ValueError, match="at most 4108 payload bytes"):
        _ = Response(0, 0x8C, bytes(MAX_REPLY_LENGTH - 1), 5).frame


# -- the reader -------------------------------------------------------------


def test_frames_in_one_write_and_byte_by_byte() -> None:
    frames = [Frame(1, 0x30), Frame(2, 0xFF, b"\x03"), Frame(3, 0x1E)]
    stream = b"".join(frame.encoded for frame in frames)
    reader = FrameReader()
    reader.feed(stream)
    assert _all(reader) == frames
    reader = FrameReader()
    got = []
    for byte in stream:
        reader.feed(bytes([byte]))
        got += _all(reader)
    assert got == frames and reader.discarded == 0


def test_bytes_before_a_marker_are_skipped() -> None:
    dropped: list[bytes] = []
    reader = FrameReader(on_drop=dropped.append)
    reader.feed(b"\x01\x30\xff junk" + STOP)
    assert reader.next() == Frame(9, 0x30)
    assert reader.discarded == 8 and b"".join(dropped) == b"\x01\x30\xff junk"
    reader.feed(b"no marker here")
    assert reader.next() is None and len(reader) == 0
    assert reader.discarded == 8 + 14


@pytest.mark.parametrize("cut", range(1, len(ALL_ON)))
def test_a_command_left_unfinished_then_a_stop(cut: int) -> None:
    """The known fault of the earlier forms, for these two frames."""
    reader = FrameReader()
    reader.feed(ALL_ON[:cut] + STOP)
    got = _all(reader)
    # When the cut frame's count is filled, the check sum fails and the Stop
    # is found at once; otherwise it waits until the start is given up.
    assert got in ([], [Frame(9, 0x30)])
    got += _all(reader, final=True)
    assert got == [Frame(9, 0x30)]
    assert len(reader) == 0 and reader.discarded == cut


def test_a_frame_cut_before_its_last_byte_can_take_the_next_marker() -> None:
    """What a host's reader does not deal with (replies come whole).

    All on with request number 149 ends in the marker value. Written
    without that byte, it is made whole by the marker of the Stop behind
    it: this reader gives the all on out and not the Stop. The controller
    looks at such a last byte a second time, as a start, and runs both (the
    simulated controller does too): a host need not wait after a cut write.
    """
    on, stop = encode_frame(149, 0xFF, b"\x03"), encode_frame(150, 0x30)
    assert on[-1] == FRAME_MARKER
    reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
    reader.feed(on[:-1])
    assert reader.next() is None
    reader.feed(stop)
    assert _all(reader, final=True) == [Frame(149, 0xFF, b"\x03")]
    assert reader.discarded == len(stop) - 1
    # Given up before the Stop comes, the Stop is whole.
    reader.feed(on[:-1])
    assert reader.next(final=True) is None
    reader.feed(stop)
    assert _all(reader) == [Frame(150, 0x30)]


def test_a_whole_frame_inside_a_cut_body_is_given_out() -> None:
    """The other thing the format cannot rule out."""
    chunk = encode_frame(3, 0x89, bytes(4) + b"file bytes " + ALL_ON + b" more")
    reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
    reader.feed(chunk[:-3] + STOP)
    assert _all(reader, final=True) == [Frame(8, 0xFF, b"\x03"), Frame(9, 0x30)]


def test_final_gives_up_a_start_that_is_not_whole() -> None:
    reader = FrameReader()
    reader.feed(ALL_ON[:5])
    assert reader.next() is None and reader.held == ALL_ON[:5]
    assert reader.next(final=True) is None
    assert len(reader) == 0 and reader.discarded == 5
    # A lone marker, and a marker with half a length.
    for start in (b"\xf5", b"\xf5\x01"):
        reader.feed(start)
        assert reader.next() is None and len(reader) == len(start)
        assert reader.next(final=True) is None and len(reader) == 0


@pytest.mark.parametrize("opcode", [True, 1.0, "1", None, b"\x01"])
def test_an_opcode_is_an_int_and_nothing_like_one(opcode: object) -> None:
    """``True`` would be opcode 1, the restart of the controller."""
    with pytest.raises(TypeError, match="opcode must be an int"):
        command_parts(opcode)  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="opcode must be an int"):
        encode_frame(1, opcode)  # type: ignore[arg-type]


@pytest.mark.parametrize("body", [5, "ab", [1, 2], None])
def test_a_body_is_bytes_and_nothing_like_them(body: object) -> None:
    """``bytes(5)`` would be five zero bytes."""
    with pytest.raises(TypeError, match="body must be bytes"):
        command_parts(0x16, body)  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="body must be bytes"):
        encode_frame(1, 0x16, body)  # type: ignore[arg-type]


def test_command_parts() -> None:
    assert command_parts(0x30) == (0x30, b"")
    assert command_parts(0x16, memoryview(b"\x90\x01")) == (0x16, b"\x90\x01")
    for opcode in (-1, 256):
        with pytest.raises(ValueError, match="0..255"):
            command_parts(opcode)
    assert command_parts(0x32, bytes(MAX_COMMAND_LENGTH - 1))[0] == 0x32
    with pytest.raises(ValueError, match="at most 8124 body bytes"):
        command_parts(0x32, bytes(MAX_COMMAND_LENGTH))


def test_a_wrong_check_sum_is_no_frame() -> None:
    for at in range(1, len(ALL_ON)):
        bad = bytearray(ALL_ON)
        bad[at] ^= 0x01
        reader = FrameReader()
        reader.feed(bytes(bad) + STOP)
        assert _all(reader, final=True) == [Frame(9, 0x30)], at


@pytest.mark.parametrize("length", [0, MAX_REPLY_LENGTH + 1, 0xFFFF])
def test_a_length_no_frame_has_is_no_start(length: int) -> None:
    reader = FrameReader()
    reader.feed(bytes([FRAME_MARKER]) + length.to_bytes(2, "little") + STOP)
    # Found without waiting for bytes that the length would call for.
    assert reader.next() == Frame(9, 0x30)
    assert reader.discarded == 3


def test_the_largest_length_is_the_readers() -> None:
    """A host reads replies, a controller commands: section 3."""
    big = encode_frame(1, 0x32, bytes(MAX_REPLY_LENGTH))  # N one above a reply's
    host, controller = FrameReader(), FrameReader(max_length=MAX_COMMAND_LENGTH)
    for reader in (host, controller):
        reader.feed(big + STOP)
    assert _all(host, final=True) == [Frame(9, 0x30)]
    assert _all(controller) == [Frame(1, 0x32, bytes(MAX_REPLY_LENGTH)), Frame(9, 0x30)]
    largest = encode_frame(2, 0x8C, bytes(MAX_REPLY_LENGTH - 1))
    host.feed(largest)
    assert host.next() == Frame(2, 0x8C, bytes(MAX_REPLY_LENGTH - 1))


@pytest.mark.parametrize("reply", REPLIES, ids=lambda v: v["name"])
def test_a_damaged_a_cut_and_a_doubled_reply(reply: dict[str, object]) -> None:
    """The three checks the wire format asks of a host's reader."""
    frame = bytes.fromhex(str(reply["frame"]))
    whole = Frame(int(str(reply["request"])), int(str(reply["opcode"])), frame[5:-2])
    for at in range(1, len(frame)):  # one bit wrong anywhere behind the marker
        damaged = bytearray(frame)
        damaged[at] ^= 0x10
        reader = FrameReader()
        reader.feed(bytes(damaged) + frame)
        assert _all(reader, final=True) == [whole], at
    for cut in range(1, len(frame)):
        reader = FrameReader()
        reader.feed(frame[:cut])
        assert reader.next() is None
        reader.feed(frame)  # the next reply follows the cut one
        assert _all(reader, final=True) == [whole], cut
    reader = FrameReader()
    reader.feed(frame + frame)
    assert _all(reader) == [whole, whole] and reader.discarded == 0


def test_the_parser_sequences_give_the_frames_expected() -> None:
    """The sequences of the vector file, without their times.

    A reader has no clock: a start that stays incomplete is given up when
    the reader is told to, here at the end of a sequence. The sequences
    about a cut frame whose last byte is the marker are left to the
    simulated controller: they need the controller's second look at that
    byte, or its clock.
    """
    read = 0
    for sequence in _FILE["sequences"]:
        name = sequence["name"]
        if "cut before that byte" in name or name.startswith("the same"):
            continue
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        got = []
        for _, data in sequence["writes"]:
            reader.feed(bytes.fromhex(data))
            got += _all(reader)
        got += _all(reader, final=True)
        assert got == [
            Frame(r, op, bytes.fromhex(body)) for r, op, body in sequence["expect"]
        ], name
        assert len(reader) == 0
        read += 1
    assert read == 11


def test_on_drop_may_use_the_reader_and_may_raise() -> None:
    reader = FrameReader(on_drop=lambda data: seen.append(reader.next()))
    seen: list[Frame | None] = []
    reader.feed(b"x" + STOP + STOP)
    assert reader.next() == Frame(9, 0x30)  # the second: the function took the first
    assert seen == [Frame(9, 0x30)] and len(reader) == 0

    def fail(data: bytes) -> None:
        raise RuntimeError("no")

    reader = FrameReader(on_drop=fail)
    reader.feed(b"x" + STOP)
    with pytest.raises(RuntimeError):
        reader.next()
    assert reader.next() == Frame(9, 0x30) and reader.discarded == 1


def test_a_marker_inside_a_body_is_no_fault() -> None:
    body = bytes([FRAME_MARKER]) * 40 + STOP + bytes([FRAME_MARKER, 1, 0])
    frame = Frame(5, 0x32, body)
    reader = FrameReader()
    reader.feed(frame.encoded + STOP)
    assert _all(reader) == [frame, Frame(9, 0x30)]
    assert reader.discarded == 0


def test_a_frame_inside_failed_bytes_is_found() -> None:
    """A stream frame cut after 1 kB of pixels, then a Stop."""
    rng = random.Random(391)
    for _ in range(50):
        cut = encode_frame(10, 0x32, b"FR\0\0" + rng.randbytes(8120))[:1000]
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        reader.feed(cut + STOP)
        assert reader.next() is None  # the stream frame waits for its bytes
        assert _all(reader, final=True) == [Frame(9, 0x30)]
        assert reader.discarded == 1000


def test_random_bytes_give_no_frame() -> None:
    rng = random.Random(2)
    reader = FrameReader()
    for _ in range(256):
        reader.feed(rng.randbytes(4096))
        assert _all(reader, final=True) == []
    assert reader.discarded == 256 * 4096


def test_frames_between_junk_are_all_found() -> None:
    rng = random.Random(3)
    frames = [
        Frame(rng.randrange(256), rng.randrange(256), rng.randbytes(size))
        for size in (0, 1, 5, 200, 4064) * 20
    ]
    stream = b"".join(rng.randbytes(rng.randrange(30)) + f.encoded for f in frames)
    reader = FrameReader()
    got = []
    for i in range(0, len(stream), 97):
        reader.feed(stream[i : i + 97])
        got += _all(reader)
    got += _all(reader, final=True)
    # Junk can hold a marker and so delay a frame, never lose it; a frame
    # that junk happens to make (1 in 65536 per marker) is not expected here.
    assert got == frames


def test_old_form_bytes_are_no_frames() -> None:
    old = (
        bytes([0x01, 0x30, 0x02, 0xFF, 0x01, 0x01, 0x1E, 0x32, 0x04, 0x00]) + b"FR\0\0"
    )
    reader = FrameReader()
    reader.feed(old + STOP)
    assert _all(reader, final=True) == [Frame(9, 0x30)]


def test_clear() -> None:
    dropped: list[bytes] = []
    reader = FrameReader(on_drop=dropped.append)
    reader.feed(ALL_ON[:4])
    assert reader.clear() == 4 and len(reader) == 0 and dropped == [ALL_ON[:4]]
    assert reader.clear() == 0 and reader.discarded == 4
