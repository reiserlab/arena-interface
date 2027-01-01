import itertools
import logging
import os
import sys
import threading
import time

import pytest
import serial
from _ports import ScriptedPort, answer, command, echo_handler, response

from arena_interface import (
    DeviceDisconnected,
    DeviceError,
    DeviceNotFound,
    DeviceTimeout,
    NoFreeRequestNumber,
)
from arena_interface import transport as transport_module
from arena_interface.frame import (
    MAX_REPLY_LENGTH,
    UNASKED,
    UNASKED_TEXT,
    encode_frame,
)
from arena_interface.protocol import GrayLevel, Opcode, stream_frame_size
from arena_interface.testing import FakeController, FakePort
from arena_interface.transport import MAX_UNANSWERED, TraceHook, Transport

Trace = list[tuple[str, bytes]]


def _recorder() -> tuple[Trace, TraceHook]:
    events: Trace = []
    return events, lambda kind, data: events.append((kind, data))


def _numbered(monkeypatch: pytest.MonkeyPatch, last: int) -> None:
    """Make the next transport count on from ``last``: its first request is last + 1."""
    monkeypatch.setattr(transport_module.random, "randint", lambda _a, _b: last)


# -- request ----------------------------------------------------------------


def test_old_replies_that_still_come_are_read_before_the_first_command(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """They are not in the port's buffer at Connect: the system sends them on."""
    _numbered(monkeypatch, 6)

    def slow(data: bytes) -> bytes:
        time.sleep(0.02)  # the old reply would be there first
        return answer(data, payload=b"new!")

    port = ScriptedPort(slow)
    old = response(7, 0x72, 0, b"old!")  # the number the first command gets

    def later() -> None:
        time.sleep(0.008)
        port.push(old)

    t = Transport(port)
    assert port.in_waiting == 0
    sender = threading.Thread(target=later)
    sender.start()
    reply = t.request(0x72)
    sender.join()
    assert reply.payload == b"new!"
    assert port.written and command(port.written[0]).request == 7
    assert t.stale == 1


def test_the_quiet_read_is_for_the_first_command_only(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """After a time-out the next command, a Stop say, goes at once."""
    port = ScriptedPort()
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(0x72, timeout=0.03)
    monkeypatch.setattr(transport_module, "QUIET_TIME", 5.0)
    port.handler = answer
    started = time.monotonic()
    assert t.request(0x30).ok
    assert time.monotonic() - started < 1.0


def test_request_returns_matching_response() -> None:
    port = ScriptedPort(lambda data: answer(data, payload=(300).to_bytes(2, "little")))
    t = Transport(port)
    reply = t.request(0x17)
    assert reply.ok
    assert int.from_bytes(reply.payload, "little") == 300
    (written,) = port.written  # the whole frame in one write
    sent = command(written)
    assert (sent.opcode, sent.body) == (0x17, b"")
    assert reply.request == sent.request


def test_request_sends_the_arguments_as_the_body() -> None:
    port = ScriptedPort(echo_handler())
    assert Transport(port).request(0x16, b"\x90\x01").ok
    sent = command(port.written[0])
    assert (sent.opcode, sent.body) == (0x16, b"\x90\x01")


def test_request_returns_error_status_without_raising() -> None:
    port = ScriptedPort(lambda data: answer(data, 1, b"Expected [03 16]"))
    reply = Transport(port).request(0x16)
    assert reply.status == 1
    assert reply.text == "Expected [03 16]"


def test_request_handles_byte_by_byte_delivery() -> None:
    port = ScriptedPort(lambda data: answer(data, payload=bytes(8)))
    port.max_read = 1
    reply = Transport(port).request(0xC2)
    assert len(reply.payload) == 8


def test_the_largest_reply_is_read() -> None:
    block = bytes(range(256)) * 16 + bytes(12)  # a block read of 4096 bytes
    assert 2 + len(block) == MAX_REPLY_LENGTH
    port = ScriptedPort(lambda data: answer(data, payload=block))
    assert Transport(port).request(0x8C, bytes(8)).payload == block


def test_a_command_larger_than_a_frame_is_not_sent() -> None:
    port = ScriptedPort(echo_handler())
    t = Transport(port)
    with pytest.raises(ValueError, match="8125"):
        t.request(0x32, bytes(8125))
    assert port.written == []
    assert t.request(0x30).ok


# -- request numbers ----------------------------------------------------------


def test_request_numbers_count_up_and_go_from_255_to_1(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _numbered(monkeypatch, 253)
    port = ScriptedPort(echo_handler())
    t = Transport(port)
    for _ in range(4):
        assert t.request(0x17).ok
    assert [command(w).request for w in port.written] == [254, 255, 1, 2]


def test_the_first_request_number_is_drawn() -> None:
    first = set()
    for _ in range(40):
        port = ScriptedPort(echo_handler())
        Transport(port).request(0x17)
        first.add(command(port.written[0]).request)
    assert len(first) > 1 and all(1 <= n <= 255 for n in first)


def test_a_reply_with_another_number_is_dropped(
    caplog: pytest.LogCaptureFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    _numbered(monkeypatch, 9)
    # The reply to an earlier request of the same command, then the own one.
    port = ScriptedPort(
        lambda _: (
            response(9, 0x72, payload=b"old!") + response(10, 0x72, payload=b"new!")
        )
    )
    t = Transport(port)
    with caplog.at_level(logging.WARNING):
        reply = t.request(0x72)
    assert (reply.payload, reply.request) == (b"new!", 10)
    assert t.stale == 1 and t.discarded == 0
    assert "dropping a reply to request 9 (0x72)" in caplog.text


def test_a_reply_with_the_number_and_another_opcode_is_dropped(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _numbered(monkeypatch, 9)
    port = ScriptedPort(lambda _: response(10, 0x70) + response(10, 0x72))
    t = Transport(port)
    assert t.request(0x72).opcode == 0x72
    assert t.stale == 1


def test_a_reply_without_a_status_byte_is_dropped_and_named(
    caplog: pytest.LogCaptureFixture, monkeypatch: pytest.MonkeyPatch
) -> None:
    _numbered(monkeypatch, 9)
    port = ScriptedPort(lambda _: encode_frame(10, 0x72) + response(10, 0x72))
    t = Transport(port)
    with caplog.at_level(logging.WARNING):
        assert t.request(0x72).ok
    assert t.stale == 1
    assert "request 10 (0x72)" in caplog.text and "no status byte" in caplog.text
    assert "after its time" not in caplog.text


def test_a_reply_without_a_status_byte_is_no_reply(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _numbered(monkeypatch, 9)
    t = Transport(ScriptedPort(lambda _: encode_frame(10, 0x72)))
    with pytest.raises(DeviceTimeout):
        t.request(0x72, timeout=0.05)
    assert t.stale == 1 and t.is_open


def test_a_doubled_reply_is_not_taken_for_the_next_request() -> None:
    port = ScriptedPort(lambda data: answer(data, payload=b"A") * 2)
    t = Transport(port)
    assert t.request(0x72).payload == b"A"
    assert t.stale == 0
    port.handler = lambda data: answer(data, payload=b"B")
    assert t.request(0x72).payload == b"B"  # the same command
    assert t.stale == 1


def test_late_reply_is_not_taken_for_the_next_reply() -> None:
    port = ScriptedPort()
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(0x72, timeout=0.03)
    late = answer(port.written[0], payload=b"old!")
    # It comes before the next request is written ...
    port.push(late)
    port.handler = lambda data: answer(data, payload=b"new!")
    started = time.monotonic()
    assert t.request(0x72).payload == b"new!"
    assert time.monotonic() - started < 0.2  # no wait after a timeout
    assert t.stale == 1
    # ... or while the next one waits for its own reply.
    port.handler = lambda data: late + answer(data, payload=b"newer")
    assert t.request(0x72).payload == b"newer"
    assert t.stale == 2


def _silent() -> tuple[ScriptedPort, Transport]:
    """A controller that answers nothing, and a short wait for each read."""
    port = ScriptedPort()
    t = Transport(port)
    port.timeout = 0.0005
    return port, t


def _without_reply(t: Transport, count: int, opcode: int = 0x72) -> None:
    """Requests that are sent and get no reply."""
    for _ in range(count):
        with pytest.raises(DeviceTimeout, match="no response"):
            t.request(opcode, timeout=0)


_IN_DOUBT = "it was sent, but every request number is owed a reply"


@pytest.mark.parametrize("off", [Opcode.STOP_DISPLAY, Opcode.ALL_OFF])
def test_after_254_requests_without_a_reply_the_connection_is_ended(
    off: Opcode, caplog: pytest.LogCaptureFixture
) -> None:
    port, t = _silent()
    _without_reply(t, MAX_UNANSWERED)
    assert MAX_UNANSWERED == 254 and t.unanswered == 254 and not t.ended
    with caplog.at_level("WARNING", logger="arena_interface.transport"):
        for _ in range(2):
            with pytest.raises(NoFreeRequestNumber, match="is ended") as no:
                t.request(0x72)
    assert "no reply was taken for 254 requests in a row" in str(no.value)
    assert "0x72 was not sent. A Stop or an ALL_OFF is still sent" in str(no.value)
    assert not isinstance(no.value, DeviceDisconnected)
    assert caplog.text.count("only a Stop or an ALL_OFF is still sent") == 1
    assert len(port.written) == 254 and t.ended
    assert t.is_open and not port.closed  # the caller closes it
    # The first Stop or ALL_OFF has a number that no request still owed a
    # reply has: it is sent and waited for as always.
    with pytest.raises(DeviceTimeout, match="no response to 0x.. from"):
        t.request(off, timeout=0)
    assert len(port.written) == 255 and command(port.written[-1]).opcode == off
    assert len({command(sent).request for sent in port.written}) == 255
    # After it every number is owed a reply. A Stop and an ALL_OFF are sent
    # all the same; no reply is taken for them.
    for opcode in (Opcode.STOP_DISPLAY, Opcode.ALL_OFF):
        with pytest.raises(DeviceTimeout, match=_IN_DOUBT):
            t.request(opcode, timeout=0)
        assert command(port.written[-1]).opcode == opcode
    assert len(port.written) == 257
    with pytest.raises(NoFreeRequestNumber):
        t.request(0x72)
    assert len(port.written) == 257 and t.is_open


def test_a_stop_that_is_answered_is_confirmed_and_the_end_stays() -> None:
    port, t = _silent()
    _without_reply(t, MAX_UNANSWERED)
    port.handler = echo_handler()
    assert t.request(Opcode.STOP_DISPLAY).ok
    assert t.unanswered == 0 and t.ended
    with pytest.raises(NoFreeRequestNumber, match="is ended"):
        t.request(0x72)
    assert t.request(Opcode.ALL_OFF).ok and t.request(Opcode.STOP_DISPLAY).ok
    assert len(port.written) == 254 + 3


def test_without_the_rule_a_late_reply_would_be_taken_for_the_next_one(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """What the rule is for: the 256th request carries the first one's number."""
    monkeypatch.setattr(transport_module, "MAX_UNANSWERED", 10**6)
    monkeypatch.setattr(transport_module, "_NUMBERS", 10**6)
    port, t = _silent()
    _without_reply(t, 255)
    late = answer(port.written[0], payload=b"old!")
    port.handler = lambda _data: late
    reply = t.request(0x72)
    assert command(port.written[255]).request == command(port.written[0]).request
    assert reply.payload == b"old!"  # the reply to the first request


def test_the_late_reply_to_a_stop_does_not_confirm_a_stop_255_requests_later() -> None:
    """The same number and the same opcode: a Stop that failed must not read as done."""
    port, t = _silent()
    _without_reply(t, 1, Opcode.STOP_DISPLAY)
    _without_reply(t, 253)
    _without_reply(t, 1, Opcode.STOP_DISPLAY)  # the number that was left
    late = answer(port.written[0])
    port.handler = lambda _data: late
    with pytest.raises(DeviceTimeout, match=_IN_DOUBT):
        t.request(Opcode.STOP_DISPLAY, timeout=0.02)
    assert len(port.written) == 256 and t.stale == 1
    first, last = command(port.written[0]), command(port.written[255])
    assert (first.request, first.opcode) == (last.request, last.opcode)


def test_a_reply_with_an_error_status_frees_the_numbers_too() -> None:
    port, t = _silent()
    _without_reply(t, MAX_UNANSWERED - 1)
    assert t.unanswered == 253
    port.handler = lambda data: answer(data, status=1, payload=b"no")
    assert t.request(0x72).status == 1
    assert t.unanswered == 0 and not t.ended
    port.handler = lambda _data: b""
    _without_reply(t, MAX_UNANSWERED)
    assert len(port.written) == 253 + 1 + 254


def test_replies_that_all_come_one_request_late_free_no_number() -> None:
    """A dropped reply does not lower the count: its number is not trusted."""
    port, t = _silent()

    def one_behind(_data: bytes) -> bytes:
        # The reply to the request before this one (none for the first).
        return answer(port.written[-2]) if len(port.written) > 1 else b""

    port.handler = one_behind
    for _ in range(MAX_UNANSWERED):
        with pytest.raises(DeviceTimeout, match="no response"):
            t.request(0x72, timeout=0.002)
    assert t.stale == 253 and t.unanswered == 254
    with pytest.raises(NoFreeRequestNumber, match=r"\(253 replies were dropped\)"):
        t.request(0x72)
    assert len(port.written) == 254


def test_a_write_that_does_not_end_counts_as_a_request_without_a_reply() -> None:
    port, t = _silent()

    def stuck(_data: bytes) -> int:
        raise serial.SerialTimeoutException("write timeout")

    port.write = stuck  # type: ignore[method-assign]
    for _ in range(MAX_UNANSWERED):
        with pytest.raises(DeviceTimeout, match="write to"):
            t.request(0x72)
    with pytest.raises(NoFreeRequestNumber):
        t.request(0x72)


def test_a_command_that_is_not_sent_is_not_counted() -> None:
    port, t = _silent()
    for _ in range(3):
        with pytest.raises(ValueError, match="8125"):
            t.request(0x32, bytes(8125))
    assert t.unanswered == 0 and port.written == []


def test_a_command_that_is_not_sent_takes_no_request_number() -> None:
    """Refused for its size, or because the connection is ended: the next
    request that is sent has the number after the last one that was sent."""
    port, t = _silent()
    _without_reply(t, MAX_UNANSWERED - 1)
    refusals = 300  # more than there are request numbers
    for _ in range(refusals):
        with pytest.raises(ValueError, match="8125"):
            t.request(0x32, bytes(8125))
    _without_reply(t, 1)
    for _ in range(refusals):
        with pytest.raises(NoFreeRequestNumber):
            t.request(0x72)
        with pytest.raises(ValueError, match="8125"):
            t.request(0x32, bytes(8125))
    assert t.unanswered == MAX_UNANSWERED
    port.handler = echo_handler()
    assert t.request(Opcode.STOP_DISPLAY).ok
    numbers = [command(frame).request for frame in port.written]
    assert len(numbers) == 255 == len(set(numbers))
    assert all(
        after == before % 255 + 1 for before, after in itertools.pairwise(numbers)
    )


def test_a_new_connection_starts_its_count_at_zero() -> None:
    _port, t = _silent()
    _without_reply(t, MAX_UNANSWERED)
    with pytest.raises(NoFreeRequestNumber):
        t.request(0x72)
    t.close()
    again = Transport(ScriptedPort(echo_handler()))
    assert again.unanswered == 0
    assert again.request(0x72).ok


@pytest.mark.skipif(sys.platform == "win32", reason="needs a pseudo terminal")
def test_the_port_is_opened_for_one_program_alone() -> None:
    """A second open of the same port is refused, and says why.

    On macOS this shows pyserial's lock: the system's own refusal
    (``TIOCEXCL``) does nothing on a pseudo terminal there and needs a real
    port. On Linux it acts on a pseudo terminal too, and stays while this
    test's own descriptors are open, so the close has to give it back for
    the last open here to work.
    """
    master, slave = os.openpty()
    try:
        name = os.ttyname(slave)
        with Transport.open(name) as first:
            assert first.is_open
            with pytest.raises(DeviceNotFound, match="Another program may be using"):
                Transport.open(name)
            assert first.is_open  # the refusal did not touch it
        # Closed: the port is free again.
        with Transport.open(name) as again:
            assert again.is_open
    finally:
        os.close(master)
        os.close(slave)


class _Ioctl:
    """Stands in for ``fcntl`` in the transport module."""

    def __init__(self, fail: bool = False) -> None:
        self.fail = fail
        self.calls: list[int] = []

    def ioctl(self, fd: int, request: int, *args: object) -> int:
        self.calls.append(request)
        if self.fail:
            raise OSError(25, "Inappropriate ioctl for device")
        return 0


@pytest.mark.skipif(sys.platform == "win32", reason="needs a pseudo terminal")
def test_the_systems_refusal_is_asked_for_and_given_back(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import termios

    stand_in = _Ioctl()
    monkeypatch.setattr(transport_module, "fcntl", stand_in)
    master, slave = os.openpty()
    try:
        link = Transport.open(os.ttyname(slave))
        assert link.exclusive and stand_in.calls == [termios.TIOCEXCL]
        link.close()
        assert not link.exclusive
        assert stand_in.calls == [termios.TIOCEXCL, termios.TIOCNXCL]
        link.close()  # a second close asks for nothing
        assert len(stand_in.calls) == 2
    finally:
        os.close(master)
        os.close(slave)


@pytest.mark.skipif(sys.platform == "win32", reason="needs a pseudo terminal")
def test_a_port_the_system_does_not_keep_for_one_program_says_so(
    monkeypatch: pytest.MonkeyPatch, caplog: pytest.LogCaptureFixture
) -> None:
    """The port works; ``exclusive`` and a warning say what is missing."""
    stand_in = _Ioctl(fail=True)
    monkeypatch.setattr(transport_module, "fcntl", stand_in)
    master, slave = os.openpty()
    try:
        with (
            caplog.at_level(logging.WARNING, logger="arena_interface"),
            Transport.open(os.ttyname(slave)) as link,
        ):
            assert link.is_open and not link.exclusive
        assert "does not keep other programs off the port" in caplog.text
        assert len(stand_in.calls) == 1  # nothing to give back
    finally:
        os.close(master)
        os.close(slave)


def test_a_port_object_of_your_own_is_not_called_exclusive() -> None:
    assert not Transport(ScriptedPort(echo_handler())).exclusive


def test_a_port_that_does_not_exist_is_not_called_busy() -> None:
    with pytest.raises(DeviceNotFound) as caught:
        Transport.open("/dev/no-such-port-for-arena-interface")
    assert "Another program" not in str(caught.value)


def test_a_reply_that_never_comes_leaves_the_port_open() -> None:
    port = ScriptedPort()
    t = Transport(port)
    for _ in range(3):
        with pytest.raises(DeviceTimeout, match="no response to 0x30"):
            t.request(0x30, timeout=0.02)
    assert t.is_open and len(port.written) == 3
    port.handler = echo_handler()
    assert t.request(0x30).ok


def test_timeout_is_a_device_error_and_builtin_timeout() -> None:
    with pytest.raises(DeviceTimeout) as excinfo:
        Transport(ScriptedPort()).request(0x00, timeout=0.02)
    assert isinstance(excinfo.value, DeviceError)
    assert isinstance(excinfo.value, TimeoutError)


# -- bytes that are no frame --------------------------------------------------


def test_part_of_a_reply_and_nothing_more_is_a_timeout() -> None:
    part: list[bytes] = []

    def handler(data: bytes) -> bytes:
        part.append(answer(data, payload=bytes(8))[:-3])
        return part[0]

    port = ScriptedPort(handler)
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(0x88, b"\x01\x00", timeout=0.05)
    assert t.is_open
    assert t.discarded == 0  # the start waits: no time ends a frame
    port.handler = echo_handler()
    assert t.request(0x88, b"\x01\x00").ok
    # Dropped before the next command went out: it cannot be its reply.
    assert t.discarded == len(part[0]) and t.stale == 0


def test_a_whole_reply_behind_a_cut_one_is_found() -> None:
    def handler(data: bytes) -> bytes:
        whole = answer(data, payload=bytes(40))
        return whole[:20] + whole

    port = ScriptedPort(handler)
    t = Transport(port)
    assert t.request(0x88, b"\x01\x00", timeout=0.2).payload == bytes(40)
    assert t.discarded == 20 and t.stale == 0


def test_a_reply_behind_a_start_that_stays_incomplete_is_found_at_once() -> None:
    # A marker and a length of 4000 that nothing follows: the reply's marker
    # ends that frame.
    port = ScriptedPort(lambda data: b"\xf5\xa0\x0f" + answer(data))
    t = Transport(port)
    started = time.monotonic()
    assert t.request(0x30, timeout=1.0).ok
    assert time.monotonic() - started < 0.5
    assert t.discarded == 3


def test_a_reply_inside_a_cut_one_is_not_taken(monkeypatch: pytest.MonkeyPatch) -> None:
    """A block read whose data are a whole reply to the next request.

    The block's reply is cut behind them and the time runs out. The bytes
    still held then are an old refresh rate, framed for the request that
    comes next. On the wire their marker is two bytes: no frame begins
    there.
    """
    _numbered(monkeypatch, 6)
    old = response(8, 0x17, payload=(200).to_bytes(2, "little"))
    block = response(7, 0x8C, payload=bytes(12) + old + bytes(50))
    assert block.count(0xF5) == 1
    replies = [block[:40], response(8, 0x17, payload=(400).to_bytes(2, "little"))]
    port = ScriptedPort(lambda data: replies.pop(0))
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(0x8C, bytes(8), timeout=0.05)
    assert t.request(0x17).payload == (400).to_bytes(2, "little")
    assert (t.stale, t.discarded) == (0, 40)


def test_a_late_reply_in_two_pieces_around_the_next_request() -> None:
    """Its start is dropped as the next command goes out; its rest is no frame."""
    late: list[bytes] = []

    def handler(data: bytes) -> bytes:
        if not late:
            late.append(answer(data, payload=b"old"))
            return late[0][:4]
        return late[0][4:] + answer(data, payload=b"new")

    port = ScriptedPort(handler)
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(0x17, timeout=0.05)
    assert t.request(0x17).payload == b"new"
    assert (t.stale, t.discarded) == (0, len(late[0]))


def test_a_reply_that_began_before_the_command_cannot_answer_it(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Also when it carries the command's number and opcode.

    A reply of an earlier connection, with the number this connection draws
    for its first command: its first bytes wait in the port, its rest comes
    behind the command.
    """
    _numbered(monkeypatch, 6)
    old = response(7, 0x17, payload=(200).to_bytes(2, "little"))
    port = ScriptedPort()
    port.push(old[:4])
    port.handler = lambda data: (
        old[4:] + answer(data, payload=(400).to_bytes(2, "little"))
    )
    t = Transport(port)
    reply = t.request(0x17)
    assert (reply.request, reply.payload) == (7, (400).to_bytes(2, "little"))
    assert (t.stale, t.discarded) == (0, len(old))
    # Whole before the command: a reply that no request waits for.
    port.push(response(8, 0x17, payload=(200).to_bytes(2, "little")))
    assert t.request(0x17).payload == (400).to_bytes(2, "little")
    assert t.stale == 1


@pytest.mark.parametrize("last", [6, 0xF4, 0xF5])  # the numbers F5, F6: sent as two
def test_a_damaged_reply_is_not_taken(
    monkeypatch: pytest.MonkeyPatch, last: int
) -> None:
    _numbered(monkeypatch, last)
    sent: list[bytes] = []

    def handler(data: bytes) -> bytes:
        reply = bytearray(answer(data, payload=b"\x90\x01"))
        reply[-3] ^= 0x04  # one bit of the payload
        sent.append(bytes(reply))
        return sent[0]

    port = ScriptedPort(handler)
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(0x17, timeout=0.05)
    assert t.is_open and t.stale == 0 and t.discarded == len(sent[0])


def test_noise_before_a_reply_is_skipped(caplog: pytest.LogCaptureFixture) -> None:
    port = ScriptedPort(lambda data: b"\x02\x00\x30" + answer(data))  # the old form
    t = Transport(port)
    with caplog.at_level(logging.WARNING):
        assert t.request(0x30).ok
    assert t.discarded == 3
    assert "skipping 3 byte(s)" in caplog.text


def test_a_run_of_markers_is_one_line_in_the_log(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """Each marker ends the frame before it: 500 pieces, one warning."""
    port = ScriptedPort(lambda data: b"\xf5" * 500 + answer(data))
    t = Transport(port)
    with caplog.at_level(logging.WARNING):
        assert t.request(0x30).ok
    lines = [r.getMessage() for r in caplog.records if "no frame" in r.getMessage()]
    assert len(lines) == 1 and "skipping 500 byte(s)" in lines[0]
    assert t.discarded == 500


def test_a_port_that_never_runs_empty_does_not_hold_a_request_for_good(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(transport_module, "_DRAIN_TIME", 0.02)
    monkeypatch.setattr(transport_module, "QUIET_LIMIT", 0.05)

    class Babbling(ScriptedPort):
        @property
        def in_waiting(self) -> int:
            return 64

        def read(self, size: int = 1) -> bytes:
            return bytes(size)

    t = Transport(Babbling())
    started = time.monotonic()
    with pytest.raises(DeviceTimeout):
        t.request(0x30, timeout=0.05)
    assert time.monotonic() - started < 1.0


# -- frames sent unasked ------------------------------------------------------


def test_text_sent_unasked_is_logged(caplog: pytest.LogCaptureFixture) -> None:
    text = encode_frame(UNASKED, UNASKED_TEXT, b"[42] [cmd] hi")
    port = ScriptedPort(lambda data: text + answer(data))
    t = Transport(port)
    with caplog.at_level(logging.INFO, logger="arena_interface.firmware"):
        assert t.request(0x00).ok
    assert "[42] [cmd] hi" in caplog.text
    assert t.stale == 0 and t.discarded == 0


def test_an_unasked_frame_of_an_unknown_kind_is_passed_over(
    caplog: pytest.LogCaptureFixture,
) -> None:
    events, hook = _recorder()
    other = encode_frame(UNASKED, 0x30, b"\x00not a reply")  # kind 0x30, not Stop
    port = ScriptedPort(lambda data: other + answer(data))
    t = Transport(port, trace=hook)
    with caplog.at_level(logging.INFO):
        assert t.request(0x30).ok
    assert [kind for kind, _ in events] == ["tx", "unasked", "rx"]
    assert t.stale == 0 and caplog.text == ""


# -- the port -----------------------------------------------------------------


def test_disconnect_closes_transport() -> None:
    port = ScriptedPort()
    port.fail_reads = True
    t = Transport(port)
    with pytest.raises(DeviceDisconnected, match="unplugged"):
        t.request(0x00)
    assert not t.is_open
    assert port.closed
    assert port.written == []  # the port is read before it is written to
    with pytest.raises(DeviceDisconnected, match="closed"):
        t.request(0x00)


def test_a_port_that_fails_during_the_wait_is_a_disconnect() -> None:
    port = ScriptedPort()

    def unplug(_data: bytes) -> bytes:
        port.fail_reads = True
        return b""

    port.handler = unplug
    t = Transport(port)
    with pytest.raises(DeviceDisconnected, match="unplugged"):
        t.request(0x00)
    assert not t.is_open and len(port.written) == 1


def test_write_failure_is_disconnect() -> None:
    port = ScriptedPort()

    def broken_write(_data: bytes) -> int:
        raise OSError("write failed")

    port.write = broken_write  # type: ignore[method-assign]
    t = Transport(port)
    with pytest.raises(DeviceDisconnected):
        t.request(0x00)
    assert not t.is_open


def test_context_manager_closes_port() -> None:
    port = ScriptedPort()
    with Transport(port) as t:
        assert t.is_open
    assert port.closed
    t.close()  # idempotent


def test_wrapping_a_port_sends_and_reads_nothing() -> None:
    port = ScriptedPort()
    port.push(b"\x02\x00\x00")
    Transport(port)
    assert port.written == []
    assert port.in_waiting == 3


def test_requests_are_serialized_between_threads() -> None:
    in_flight = 0
    overlap = False
    lock = threading.Lock()

    def handler(data: bytes) -> bytes:
        nonlocal in_flight, overlap
        with lock:
            in_flight += 1
            overlap |= in_flight > 1
        time.sleep(0.005)
        with lock:
            in_flight -= 1
        return answer(data)

    port = ScriptedPort(handler)
    t = Transport(port)
    errors: list[BaseException] = []

    def worker(opcode: int) -> None:
        try:
            for _ in range(10):
                assert t.request(opcode).opcode == opcode
        except BaseException as exc:  # pragma: no cover - reported below
            errors.append(exc)

    threads = [threading.Thread(target=worker, args=(op,)) for op in (0x17, 0x1C, 0xC4)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()
    assert not errors
    assert not overlap
    numbers = [command(w).request for w in port.written]
    assert len(numbers) == 30
    assert all(b == a % 255 + 1 for a, b in zip(numbers, numbers[1:], strict=False))
    assert t.stale == 0


def test_echo_handler_delay_is_within_timeout() -> None:
    t = Transport(ScriptedPort(echo_handler(delay=0.02)))
    assert t.request(0x34).ok


# -- a write that does not end --------------------------------------------------


def test_write_timeout_is_a_timeout_and_the_next_request_goes_at_once() -> None:
    port = ScriptedPort(echo_handler())
    real_write = port.write

    def stuck(_data: bytes) -> int:
        raise serial.SerialTimeoutException("Write timeout")

    port.write = stuck  # type: ignore[method-assign]
    t = Transport(port)
    # The port may have taken all of it: the text claims nothing about that.
    with pytest.raises(DeviceTimeout, match="write.*timed out.*not known how much"):
        t.request(0x16, b"\x90\x01")
    assert t.is_open and not port.closed
    port.write = real_write  # type: ignore[method-assign]
    started = time.monotonic()
    assert t.request(0x30).ok
    assert time.monotonic() - started < 0.2


def test_stop_runs_behind_a_command_whose_write_was_interrupted() -> None:
    """The controller finds the next command behind one that was cut."""
    ctrl = FakeController()
    port = FakePort(ctrl)
    real_write = port.write

    def cut(data: bytes) -> int:
        real_write(data[: len(data) // 2])
        raise KeyboardInterrupt

    with Transport(port) as t:
        assert t.request(Opcode.ALL_ON).ok
        port.write = cut  # type: ignore[method-assign]
        with pytest.raises(KeyboardInterrupt):
            t.request(Opcode.STREAM_FRAME, bytes(stream_frame_size(20, GrayLevel.GS2)))
        assert t.is_open
        port.write = real_write  # type: ignore[method-assign]
        # The Stop's marker ends the cut frame, and the Stop runs. No wait
        # by the host, no closed port.
        assert t.request(Opcode.STOP_DISPLAY).ok
        assert t.stale == 0 and t.discarded == 0
        counters = t.request(Opcode.GET_LINK_COUNTERS).payload
        assert int.from_bytes(counters[9:13], "little") == 1  # unfinished frames


def test_interrupted_wait_for_a_reply_is_followed_by_the_next_request() -> None:
    port = ScriptedPort(answer)
    t = Transport(port)
    assert t.request(0x30).ok
    port.handler = lambda _data: b""
    del port.written[:]
    real_read = port.read

    def interrupted(_size: int = 1) -> bytes:
        raise KeyboardInterrupt

    port.read = interrupted  # type: ignore[method-assign]
    with pytest.raises(KeyboardInterrupt):
        t.request(0x72)
    port.read = real_read  # type: ignore[method-assign]
    port.push(answer(port.written[0], payload=b"old!"))  # to the interrupted one
    port.handler = lambda data: answer(data, payload=b"new!")
    assert t.request(0x72).payload == b"new!"
    assert t.stale == 1


def test_port_that_takes_part_of_the_bytes_gets_the_rest() -> None:
    port = ScriptedPort()
    taken = bytearray()

    whole: list[int] = []

    def short_write(data: bytes) -> int:
        whole.append(len(data))
        taken.extend(data[:3])
        if len(taken) == whole[0]:
            port.push(answer(bytes(taken)))
        return min(3, len(data))

    port.write = short_write  # type: ignore[method-assign]
    assert Transport(port).request(0x16, b"\x90\x01", timeout=0.2).ok
    assert len(whole) == -(-whole[0] // 3)  # in pieces of three bytes
    sent = command(bytes(taken))
    assert (sent.opcode, sent.body) == (0x16, b"\x90\x01")


def test_port_that_takes_no_bytes_is_a_disconnect() -> None:
    port = ScriptedPort()
    port.write = lambda _data: 0  # type: ignore[method-assign]
    with pytest.raises(DeviceDisconnected, match="took no bytes"):
        Transport(port).request(0x00)


# -- trace --------------------------------------------------------------------


def test_trace_sees_request_and_reply_as_bytes(monkeypatch: pytest.MonkeyPatch) -> None:
    _numbered(monkeypatch, 8)
    events, hook = _recorder()
    port = ScriptedPort(lambda data: answer(data, payload=b"\x90\x01"))
    reply = Transport(port, trace=hook).request(0x17)
    # The vectors of the wire format: get refresh rate, request 9, 400 Hz.
    assert events == [
        ("tx", bytes.fromhex("f5 01 00 09 17 3a 2a")),
        ("rx", bytes.fromhex("f5 04 00 09 17 00 90 01 34 da")),
    ]
    assert reply.frame == events[1][1]


def test_trace_sees_late_replies_unasked_frames_and_dropped_bytes(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _numbered(monkeypatch, 9)
    events, hook = _recorder()
    late = response(9, 0x70)
    text = encode_frame(UNASKED, UNASKED_TEXT, b"[1] hi")
    own = response(10, 0x72)
    t = Transport(ScriptedPort(lambda _: b"\xfe" + late + text + own))
    t.trace = hook
    assert t.request(0x72).ok
    assert events == [
        ("tx", encode_frame(10, 0x72)),
        ("drop", b"\xfe"),
        ("drop", late),
        ("unasked", text),
        ("rx", own),
    ]


def test_what_came_between_two_exchanges_is_reported_before_the_next() -> None:
    events, hook = _recorder()
    text = encode_frame(UNASKED, UNASKED_TEXT, b"[1] done")
    port = ScriptedPort(lambda data: answer(data) + text)
    t = Transport(port, trace=hook)
    assert t.request(0x34).ok
    port.handler = echo_handler()
    assert t.request(0x34).ok
    assert [kind for kind, _ in events] == ["tx", "rx", "unasked", "tx", "rx"]


def test_trace_that_raises_does_not_break_the_exchange(
    caplog: pytest.LogCaptureFixture,
) -> None:
    def hook(kind: str, data: bytes) -> None:
        raise RuntimeError("disk full")

    t = Transport(ScriptedPort(echo_handler()), trace=hook)
    with caplog.at_level(logging.ERROR):
        assert t.request(0x34).ok
        assert t.request(0x34).ok
    assert "trace function failed" in caplog.text


def test_trace_shows_what_a_timeout_left_behind() -> None:
    events, hook = _recorder()
    port = ScriptedPort(lambda data: answer(data, payload=bytes(8))[:5])
    t = Transport(port, trace=hook)
    with pytest.raises(DeviceTimeout):
        t.request(0x88, b"\x01\x00", timeout=0.05)
    assert [kind for kind, _ in events] == ["tx"]  # the start still waits
    port.handler = echo_handler()
    assert t.request(0x30).ok
    # Dropped before the next command is written.
    assert [kind for kind, _ in events] == ["tx", "drop", "tx", "rx"]
    assert events[1][1] == answer(port.written[0], payload=bytes(8))[:5]
