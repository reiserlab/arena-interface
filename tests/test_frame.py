"""The command frame: encoding, and the reader's search rules.

``data/command_frame_vectors.json`` is the firmware session's file of
2026-12-31 (wire format version 2), as it came: whole frames, sequences for
a controller's reader and byte streams for a host's. One reader reads all of
them; the two sides differ in the largest length only.
"""

import hashlib
import json
import random
from pathlib import Path

import pytest

from arena_interface._crc import crc16_ccitt_false
from arena_interface.frame import (
    FIRST_REQUEST,
    FRAME_ESCAPE,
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
    escape,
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
SEQUENCES = [pytest.param(v, id=v["name"]) for v in _FILE["sequences"]]
STREAMS = [pytest.param(v, id=v["name"]) for v in _FILE["replies"]]

STOP = encode_frame(9, 0x30)
ALL_ON = encode_frame(8, 0xFF, b"\x03")


def _all(reader: FrameReader) -> list[Frame]:
    out = []
    while (frame := reader.next()) is not None:
        out.append(frame)
    return out


def _expected(case: dict[str, list[list[object]]]) -> list[Frame]:
    return [
        Frame(int(str(r)), int(str(op)), bytes.fromhex(str(body)))
        for r, op, body in case["expect"]
    ]


# -- encoding ---------------------------------------------------------------


def test_the_vector_file_is_the_one_expected() -> None:
    """The copy of 2026-12-31 12:20, version 2 (see ``data/README.md``)."""
    assert hashlib.sha256(_PATH.read_bytes()).hexdigest() == (
        "1bb0d197bc81b4e974a2215f5a3dc86b30c8c73cd188f6f15ffb48e75c0af893"
    )
    assert _FILE["format"] == "G6 controller link, wire format version 2"
    assert (len(VECTORS), len(REPLIES)) == (24, 9)
    assert (len(SEQUENCES), len(STREAMS)) == (19, 6)


@pytest.mark.parametrize(
    ("request_", "opcode", "body", "expected", "direction"), VECTORS
)
def test_encode_frame(
    request_: int, opcode: int, body: bytes, expected: bytes, direction: str
) -> None:
    frame = encode_frame(request_, opcode, body)
    assert frame == expected
    # The marker stands at the start and nowhere else.
    assert frame[0] == FRAME_MARKER and frame.count(FRAME_MARKER) == 1
    assert Frame(request_, opcode, body).encoded == frame
    largest = MAX_REPLY_LENGTH if "to host" in direction else MAX_COMMAND_LENGTH
    for pieces in ([frame], [bytes([b]) for b in frame]):
        reader = FrameReader(max_length=largest)
        got = []
        for piece in pieces:
            reader.feed(piece)
            got += _all(reader)
        assert got == [Frame(request_, opcode, body)]
        assert len(reader) == 0 and reader.discarded == 0
        assert (reader.bad, reader.unfinished) == (0, 0)


def test_the_two_special_bytes_are_sent_as_two() -> None:
    assert (FRAME_MARKER, FRAME_ESCAPE) == (0xF5, 0xF6)
    assert escape(b"") == b""
    assert escape(b"\x00\xf4\xf7\xff\x01\x02") == b"\x00\xf4\xf7\xff\x01\x02"
    assert escape(b"\xf5") == b"\xf6\x01" and escape(b"\xf6") == b"\xf6\x02"
    # The escape byte's own pair is not escaped a second time.
    assert escape(b"\xf5\xf6\x01\xf6\xf5") == bytes.fromhex("f601 f602 01 f602 f601")


def test_escaping_covers_every_field_behind_the_marker() -> None:
    """Length, request number, opcode, body and check sum (the vectors)."""
    by_name = {v["name"]: bytes.fromhex(v["frame"]) for v in _FILE["frames"]}
    assert by_name["Request number F5"].hex(" ") == "f5 01 00 f6 01 1e bf ed"
    assert by_name["Request number F6"].hex(" ") == "f5 01 00 f6 02 1e ec b8"
    length_f5 = by_name["Length F5 (a chunk of 240 bytes)"]
    assert length_f5[:4] == bytes.fromhex("f5 f6 01 00")
    last_f5 = next(
        f for n, f in by_name.items() if n.startswith("Check sum ending in F5")
    )
    assert last_f5[-2:] == b"\xf6\x01"
    # An opcode with a special value (none is assigned) would be sent so too.
    assert encode_frame(1, 0xF6)[4:6] == b"\xf6\x02"


def test_length_and_check_sum_are_those_before_escaping() -> None:
    body = bytes([FRAME_MARKER, FRAME_ESCAPE]) * 3
    frame = encode_frame(7, 0x16, body)
    plain = (1 + len(body)).to_bytes(2, "little") + bytes([7, 0x16]) + body
    plain += crc16(plain).to_bytes(2, "little")
    assert frame == bytes([FRAME_MARKER]) + escape(plain)
    assert len(frame) == FRAME_OVERHEAD + len(body) + plain.count(0xF5) + plain.count(
        0xF6
    )


def test_a_frame_without_special_bytes_is_sent_as_it_is() -> None:
    frame = encode_frame(0x12, 0x34, b"\xaa\xbb\xcc")
    assert len(frame) == FRAME_OVERHEAD + 3
    assert FRAME_ESCAPE not in frame


def test_a_large_frame_on_the_wire() -> None:
    """16131 bytes when every pixel byte of 40 panels is the marker's value."""
    largest = next(v for v in _FILE["frames"] if v["name"].startswith("Largest"))
    wire, body = bytes.fromhex(largest["frame"]), bytes.fromhex(largest["body"])
    assert len(body) == MAX_COMMAND_LENGTH - 1 and len(wire) == 16131
    assert body.count(FRAME_MARKER) == 40 * 200
    # That is not the longest: the request number can need two bytes too,
    # and so can the bytes of the check sum.
    assert len(encode_frame(0xF5, 0x32, body)) == 16132
    # No frame is longer than the marker and twice the rest.
    bound = 1 + 2 * (MAX_COMMAND_LENGTH + 5)
    assert bound == 16261 and 1 + 2 * (MAX_REPLY_LENGTH + 5) == 8231
    longest = max(
        len(encode_frame(request, 0x32, bytes([value]) * (MAX_COMMAND_LENGTH - 1)))
        for request in (0xF5, 0xF6, 7)
        for value in (0xF5, 0xF6)
    )
    assert 16132 < longest <= bound


def test_the_limits() -> None:
    """Section 6 of the wire format."""
    assert MAX_COMMAND_LENGTH == 1 + 4 + 40 * 203  # a 16-level frame of 40 panels
    assert MAX_REPLY_LENGTH == 1 + 1 + 12 + 4096  # a block read of 4096 bytes
    assert MAX_PLAIN_LENGTH == 255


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
    """Seven bytes around a payload without special bytes."""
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


SPECIAL = encode_frame(20, 0x16, b"\xf5\xf6")  # two escapes in its body


@pytest.mark.parametrize("frame", [ALL_ON, SPECIAL], ids=["plain", "escaped"])
def test_a_command_left_unfinished_then_a_stop(frame: bytes) -> None:
    """The known fault of the earlier forms: gone at every place of a cut.

    The Stop is found at once, with no wait and whatever the cut frame's
    length field asked for.
    """
    for cut in range(1, len(frame)):
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        reader.feed(frame[:cut])
        assert reader.next() is None and reader.held == frame[:cut]
        reader.feed(STOP)
        assert _all(reader) == [Frame(9, 0x30)], cut
        assert len(reader) == 0 and reader.discarded == cut
        assert (reader.bad, reader.unfinished) == (0, 1)


def test_a_frame_cut_before_its_last_byte_takes_nothing_of_the_next() -> None:
    """All on with request number 149 ends in the marker's value."""
    on, stop = encode_frame(149, 0xFF, b"\x03"), encode_frame(150, 0x30)
    assert on[-2:] == b"\xf6\x01"
    for cut in (len(on) - 2, len(on) - 1):  # before the pair, and inside it
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        reader.feed(on[:cut])
        assert reader.next() is None
        reader.feed(stop)
        assert _all(reader) == [Frame(150, 0x30)]
        assert reader.discarded == cut and reader.unfinished == 1


def test_a_whole_frame_inside_a_cut_body_is_not_given_out() -> None:
    """File bytes that are a frame: on the wire their marker is two bytes."""
    chunk = encode_frame(3, 0x89, bytes(4) + b"file bytes " + ALL_ON + b" more")
    assert chunk.count(FRAME_MARKER) == 1
    for cut in range(1, len(chunk)):
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        reader.feed(chunk[:cut] + STOP)
        assert _all(reader) == [Frame(9, 0x30)], cut
    # Whole, with one bit of its check sum wrong: nothing inside is searched.
    wrong = bytearray(chunk)
    wrong[-1] ^= 0x01
    reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
    reader.feed(bytes(wrong) + STOP)
    assert _all(reader) == [Frame(9, 0x30)]
    assert (reader.bad, reader.unfinished, reader.discarded) == (1, 0, len(chunk))


def test_a_frame_waits_for_its_bytes_as_long_as_it_must() -> None:
    """No rule has a time in it: the reader has no clock."""
    reader = FrameReader()
    reader.feed(ALL_ON[:5])
    for _ in range(3):
        assert reader.next() is None and reader.held == ALL_ON[:5]
    assert len(reader) == 5 and reader.discarded == 0
    reader.feed(ALL_ON[5:])
    assert reader.next() == Frame(8, 0xFF, b"\x03")
    # A lone marker, and a marker with half a length, wait too.
    for start in (b"\xf5", b"\xf5\x01"):
        reader = FrameReader()
        reader.feed(start)
        assert reader.next() is None and len(reader) == len(start)
        reader.feed(STOP)
        assert _all(reader) == [Frame(9, 0x30)] and reader.unfinished == 1


def test_the_escape_byte_stands_before_01_and_02_only() -> None:
    for second in set(range(256)) - {0x01, 0x02, FRAME_MARKER}:
        reader = FrameReader()
        reader.feed(ALL_ON[:5] + bytes([FRAME_ESCAPE, second]) + ALL_ON[5:] + STOP)
        assert _all(reader) == [Frame(9, 0x30)], second
        # The frame ends at the wrong pair; its rest belongs to no frame.
        assert (reader.bad, reader.unfinished) == (1, 0)
        assert reader.discarded == len(ALL_ON) + 2
    # The escape byte and then a marker: the marker starts a frame, as always.
    reader = FrameReader()
    reader.feed(ALL_ON[:5] + bytes([FRAME_ESCAPE]) + STOP)
    assert _all(reader) == [Frame(9, 0x30)]
    assert (reader.bad, reader.unfinished, reader.discarded) == (0, 1, 6)


def test_a_pair_parted_between_two_reads() -> None:
    reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
    at = SPECIAL.index(FRAME_ESCAPE)
    reader.feed(SPECIAL[: at + 1])
    assert reader.next() is None
    reader.feed(SPECIAL[at + 1 :])
    assert reader.next() == Frame(20, 0x16, b"\xf5\xf6") and len(reader) == 0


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
        assert _all(reader) == [Frame(9, 0x30)], at
        assert reader.bad + reader.unfinished == 1


@pytest.mark.parametrize("length", [0, MAX_REPLY_LENGTH + 1, 0xFFFF])
def test_a_length_no_frame_has_is_no_start(length: int) -> None:
    reader = FrameReader()
    reader.feed(bytes([FRAME_MARKER]) + length.to_bytes(2, "little") + STOP)
    # Found without waiting for bytes that the length would call for.
    assert reader.next() == Frame(9, 0x30)
    assert reader.discarded == 3 and (reader.bad, reader.unfinished) == (1, 0)


def test_the_largest_length_is_the_readers() -> None:
    """A host reads replies, a controller commands: section 6."""
    big = encode_frame(1, 0x32, bytes(MAX_REPLY_LENGTH))  # N one above a reply's
    host, controller = FrameReader(), FrameReader(max_length=MAX_COMMAND_LENGTH)
    for reader in (host, controller):
        reader.feed(big + STOP)
    assert _all(host) == [Frame(9, 0x30)]
    assert _all(controller) == [Frame(1, 0x32, bytes(MAX_REPLY_LENGTH)), Frame(9, 0x30)]
    largest = encode_frame(2, 0x8C, bytes(MAX_REPLY_LENGTH - 1))
    host.feed(largest)
    assert host.next() == Frame(2, 0x8C, bytes(MAX_REPLY_LENGTH - 1))


@pytest.mark.parametrize("reply", REPLIES, ids=lambda v: v["name"])
def test_a_damaged_a_cut_and_a_doubled_reply(reply: dict[str, object]) -> None:
    """The three checks the wire format asks of a host's reader."""
    frame = bytes.fromhex(str(reply["frame"]))
    whole = Frame(
        int(str(reply["request"])),
        int(str(reply["opcode"])),
        bytes.fromhex(str(reply["body"])),
    )
    for at in range(1, len(frame)):  # one bit wrong anywhere behind the marker
        damaged = bytearray(frame)
        damaged[at] ^= 0x10
        reader = FrameReader()
        reader.feed(bytes(damaged) + frame)
        assert _all(reader) == [whole], at
    for cut in range(1, len(frame)):
        reader = FrameReader()
        reader.feed(frame[:cut])
        assert reader.next() is None
        reader.feed(frame)  # the next reply follows the cut one
        assert _all(reader) == [whole], cut
        assert reader.discarded == cut
    reader = FrameReader()
    reader.feed(frame + frame)
    assert _all(reader) == [whole, whole] and reader.discarded == 0


@pytest.mark.parametrize("sequence", SEQUENCES)
def test_the_sequences_for_a_controllers_reader(
    sequence: dict[str, list[list[object]]],
) -> None:
    """Each command is given out when its last byte was read.

    The times of the writes do not matter: no rule has a time in it.
    """
    writes = [bytes.fromhex(str(data)) for _, data in sequence["writes"]]
    for pieces in (writes, [bytes([b]) for data in writes for b in data]):
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        got = []
        for piece in pieces:
            reader.feed(piece)
            got += _all(reader)
        assert got == _expected(sequence)
        assert len(reader) == 0


@pytest.mark.parametrize("stream", STREAMS)
def test_what_a_hosts_reader_finds(stream: dict[str, list[list[object]]]) -> None:
    sent = bytes.fromhex(str(stream["bytes"]))
    for pieces in ([sent], [bytes([b]) for b in sent]):
        reader = FrameReader()
        got = []
        for piece in pieces:
            reader.feed(piece)
            got += _all(reader)
        assert got == _expected(stream)
        assert len(reader) == 0


def test_the_readers_counters_tell_the_two_ways_a_frame_ends() -> None:
    """As the controller's link counters do (section 8)."""
    counted = {}
    for sequence in _FILE["sequences"]:
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        for _, data in sequence["writes"]:
            reader.feed(bytes.fromhex(data))
            _all(reader)
        counted[sequence["name"]] = (reader.bad, reader.unfinished, reader.discarded)
    assert counted["two frames in one write"] == (0, 0, 0)
    assert counted["all on cut before its argument, then Stop at once"] == (0, 1, 5)
    assert counted["the marker twice"] == (0, 1, 1)
    assert counted["one bit wrong in all on, then Stop"] == (1, 0, 8)
    assert counted["bytes of the old form, then Stop"] == (0, 0, 7)
    assert counted["length 0 and length 8126 are no frames"] == (2, 0, 6)
    assert counted["F6 before a byte other than 01 and 02 ends the frame"] == (1, 0, 10)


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


def test_special_bytes_inside_a_body_are_no_fault() -> None:
    body = bytes([FRAME_MARKER]) * 40 + STOP + bytes([FRAME_ESCAPE, 1, 0xF6, 2])
    frame = Frame(5, 0x32, body)
    assert frame.encoded.count(FRAME_MARKER) == 1
    reader = FrameReader()
    reader.feed(frame.encoded + STOP)
    assert _all(reader) == [frame, Frame(9, 0x30)]
    assert reader.discarded == 0


def test_a_stop_behind_a_cut_stream_frame_is_found_at_once() -> None:
    """A stream frame cut after 1 kB of pixels, then a Stop."""
    rng = random.Random(391)
    for _ in range(50):
        cut = encode_frame(10, 0x32, b"FR\0\0" + rng.randbytes(8120))[:1000]
        reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
        reader.feed(cut + STOP)
        assert _all(reader) == [Frame(9, 0x30)]
        assert reader.discarded == 1000


def test_random_bytes_give_no_frame() -> None:
    rng = random.Random(2)
    reader = FrameReader()
    for _ in range(256):
        reader.feed(rng.randbytes(4096))
        assert _all(reader) == []
    # All of them dropped but a start that still waits for its bytes.
    assert reader.discarded + len(reader) == 256 * 4096
    reader.feed(STOP)
    assert _all(reader) == [Frame(9, 0x30)] and len(reader) == 0


def test_random_frames_cut_anywhere_behind_random_bytes() -> None:
    """Bodies full of the two special bytes and of their second bytes."""
    rng = random.Random(5)
    for _ in range(2000):
        body = bytes(
            rng.choice(b"\xf5\xf6\x01\x02\x00") for _ in range(rng.randrange(40))
        )
        frame = Frame(rng.choice([0xF5, 0xF6, 1, 2, 77]), rng.randrange(256), body)
        wire = frame.encoded
        assert wire.count(FRAME_MARKER) == 1
        junk = bytes(
            rng.choice(b"\xf5\xf6\x01\x02\x00") for _ in range(rng.randrange(8))
        )
        at = rng.randrange(len(wire) + 1)
        reader = FrameReader()
        got = []
        for piece in (
            junk + wire[:at],
            wire[at:],
            wire[: rng.randrange(len(wire))],
            STOP,
        ):
            reader.feed(piece)
            got += _all(reader)
        assert got == [frame, Frame(9, 0x30)]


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
    # Junk can hold a marker; the frame's own marker ends what it began. A
    # frame that junk happens to make (1 in 65536 per marker) is not
    # expected here.
    assert got == frames


def test_old_form_bytes_are_no_frames() -> None:
    old = (
        bytes([0x01, 0x30, 0x02, 0xFF, 0x01, 0x01, 0x1E, 0x32, 0x04, 0x00]) + b"FR\0\0"
    )
    reader = FrameReader()
    reader.feed(old + STOP)
    assert _all(reader) == [Frame(9, 0x30)]


def test_clear() -> None:
    dropped: list[bytes] = []
    reader = FrameReader(on_drop=dropped.append)
    reader.feed(ALL_ON[:4])
    assert reader.clear() == 4 and len(reader) == 0 and dropped == [ALL_ON[:4]]
    assert reader.clear() == 0 and reader.discarded == 4
    assert (reader.bad, reader.unfinished) == (0, 0)
    # In the middle of a pair: the next byte is not taken for its second.
    reader.feed(SPECIAL[: SPECIAL.index(FRAME_ESCAPE) + 1])
    assert reader.next() is None and reader.clear() == 6
    reader.feed(b"\x01" + STOP)
    assert _all(reader) == [Frame(9, 0x30)] and reader.discarded == 4 + 6 + 1
