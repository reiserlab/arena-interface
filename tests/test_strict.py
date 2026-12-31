"""The strict exchange: one request, one reply, a fault at anything else."""

from __future__ import annotations

import time

import pytest
from _ports import ScriptedPort, echo_handler, response

from arena_interface import ArenaState, RowsSource, strict
from arena_interface import messages as m
from arena_interface.errors import (
    DeviceError,
    DeviceNotFound,
    DeviceTimeout,
    LinkFault,
    LinkTimeout,
    NotSent,
)
from arena_interface.framing import MAX_TEXT_LINE, encode_binary
from arena_interface.strict import StrictLink
from arena_interface.testing import FakeController, FakePort

STOP = encode_binary(0x30)
RATE = encode_binary(0x17)
INFO = encode_binary(0xC2)
TEXT = b"\xff[12] ain \xc2\xb110 V\r\n"


class Port(ScriptedPort):
    """A scripted port whose write can fail, stop short or be interrupted."""

    def __init__(self, handler=None) -> None:  # type: ignore[no-untyped-def]
        super().__init__(handler or echo_handler())
        self.write_error: BaseException | None = None
        self.write_error_after: BaseException | None = None
        self.write_count: int | None = None
        self.read_error: Exception | None = None
        self.read_error_after: Exception | None = None

    def write(self, data: bytes, /) -> int:
        if self.write_error is not None:
            error, self.write_error = self.write_error, None
            raise error
        if self.write_count is not None:
            count, self.write_count = self.write_count, None
            self.written.append(bytes(data[:count]))
            return count
        count = super().write(data)
        if self.write_error_after is not None:
            error, self.write_error_after = self.write_error_after, None
            raise error
        return count

    @property
    def in_waiting(self) -> int:
        if self.read_error is not None:
            raise self.read_error
        return super().in_waiting

    def read(self, size: int = 1) -> bytes:
        if self.read_error is not None:
            raise self.read_error
        data = super().read(size)
        if self.read_error_after is not None:
            error, self.read_error_after = self.read_error_after, None
            raise error  # the bytes were taken, and are lost
        return data


@pytest.fixture
def port() -> Port:
    return Port()


@pytest.fixture
def link(port: Port) -> StrictLink:
    return StrictLink(port, name="port")


@pytest.fixture
def short_wait(monkeypatch: pytest.MonkeyPatch) -> list[float]:
    """Record the sleeps of the module instead of waiting."""
    slept: list[float] = []
    real = time.sleep

    def sleep(seconds: float) -> None:
        slept.append(seconds)
        real(min(seconds, 0.001))

    monkeypatch.setattr(strict.time, "sleep", sleep)
    return slept


# -- the reply ---------------------------------------------------------------


def test_request_returns_the_reply(link: StrictLink, port: Port) -> None:
    reply = link.request(STOP)
    assert (reply.opcode, reply.status, reply.payload) == (0x30, 0, b"")
    assert port.written == [STOP] and link.wrote and link.unasked == 0


def test_making_a_link_sends_and_reads_nothing(port: Port) -> None:
    port.push(response(0x30))
    link = StrictLink(port)
    assert port.written == [] and port.in_waiting == 3 and link.is_open


def test_request_takes_a_request_of_the_messages_module() -> None:
    ctrl = FakeController()
    with StrictLink(FakePort(ctrl)) as link:
        request = m.get_refresh_rate()
        reply = link.request(request)
        assert reply.opcode == request.opcode and reply.ok
        assert m.decode_u16(reply.payload) > 0
    assert not link.is_open


def test_a_reply_to_another_command_is_returned_as_it_is(port: Port) -> None:
    """The caller compares the echo and stops its run."""
    port.handler = lambda frame: response(0x17, payload=b"\x2c\x01")
    link = StrictLink(port)
    assert link.request(STOP).opcode == 0x17


def test_a_refusal_is_returned_not_raised(port: Port) -> None:
    port.handler = lambda frame: response(0x30, status=10, payload=b"no")
    reply = StrictLink(port).request(STOP)
    assert reply.status == 10 and reply.text == "no"


def test_text_lines_are_counted_and_passed_over(port: Port) -> None:
    port.handler = lambda frame: TEXT + response(frame[1]) + TEXT
    seen: list[tuple[str, bytes]] = []
    link = StrictLink(port, trace=lambda kind, data: seen.append((kind, data)))
    assert link.request(STOP).opcode == 0x30
    assert link.request(RATE).opcode == 0x17  # the text after the reply is no fault
    assert link.text_lines == 4 and link.unasked == 0
    assert seen[:3] == [("tx", STOP), ("text", TEXT), ("rx", response(0x30))]


def test_a_reply_in_pieces(port: Port) -> None:
    port.max_read = 1
    port.handler = lambda frame: TEXT + response(0x30, payload=b"abc")
    assert StrictLink(port).request(STOP).payload == b"abc"


def test_a_second_reply_in_the_same_read_is_a_fault(
    link: StrictLink, port: Port
) -> None:
    port.handler = lambda frame: response(0x30) + response(0x30)
    with pytest.raises(LinkFault, match="second reply.*read and not used"):
        link.request(STOP)
    assert link.unasked == 1 and link.is_open


def test_more_bytes_with_the_reply_are_a_fault(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.handler = lambda frame: response(0x30) + b"\x05\x00"
    with pytest.raises(LinkFault, match=r"more bytes came with the reply \(05 00\)"):
        link.request(STOP)
    assert link.owed == (0x30,)  # its reply was read and not used
    # They stay with the reader: their rest, if it comes, is read with them.
    port.handler = echo_handler()
    with pytest.raises(NotSent, match="start of a reply.*rest has not come.*resync"):
        link.request(STOP)
    port.push(bytes(4))  # the rest: a reply nobody asked for
    with pytest.raises(NotSent, match=r"a reply came before.*\(05( 00){5}\); resync"):
        link.request(STOP)
    assert link.resync(INFO) and link.owed == () and not link.broken
    assert link.request(STOP).opcode == 0x30


@pytest.mark.parametrize(
    "junk",
    [b"\x00", b"\xc8", bytes.fromhex("ff 00 c8 00 10 0a"), b"\xff" + b"a" * 600],
)
def test_bytes_that_are_no_reply_are_a_fault_at_the_first(
    port: Port, junk: bytes
) -> None:
    port.handler = lambda frame: junk + response(0x30)
    link = StrictLink(port)
    with pytest.raises(LinkFault, match="not a reply") as fault:
        link.request(STOP)
    assert not isinstance(fault.value, (NotSent, LinkTimeout))
    assert link.unasked == 1 and link.is_open


def test_bytes_that_are_no_text_are_a_fault_before_a_newline_comes(
    link: StrictLink, port: Port
) -> None:
    port.handler = lambda frame: b"\xffab\x00"
    start = time.monotonic()
    with pytest.raises(
        LinkFault, match=r"4 byte\(s\) that are not a reply \(ff 61 62 00\)"
    ):
        link.request(STOP, timeout=2.0)
    assert time.monotonic() - start < 0.5 and link.unasked == 1
    # Bytes were thrown away: nothing says where a reply starts. That stays.
    port.handler = echo_handler()
    assert "ff 61 62 00" in link.broken and link.owed == (0x30,)
    with pytest.raises(NotSent, match="nothing says where.*open the port anew"):
        link.request(STOP)
    assert not link.resync(INFO) and len(port.written) == 1
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)  # is written all the same
    assert len(port.written) == 2 and "ff 61 62 00" in link.leftover(wait=0)


@pytest.mark.parametrize(("extra", "fault"), [(0, False), (1, True)])
def test_a_text_line_has_512_bytes_at_most(port: Port, extra: int, fault: bool) -> None:
    line = b"\xff" + b"a" * (MAX_TEXT_LINE - 2 + extra) + b"\n"
    port.max_read = 7
    port.handler = lambda frame: line + response(0x30)
    link = StrictLink(port)
    if fault:
        with pytest.raises(LinkFault, match="not a reply"):
            link.request(STOP)
    else:
        assert link.request(STOP).opcode == 0x30 and link.text_lines == 1


def test_no_reply_in_time(link: StrictLink, port: Port) -> None:
    port.handler = lambda frame: b""
    start = time.monotonic()
    with pytest.raises(LinkTimeout, match="did not answer in time") as lost:
        link.request(STOP, timeout=0.05)
    assert 0.05 <= time.monotonic() - start < 0.5
    assert isinstance(lost.value, DeviceTimeout) and link.wrote


def test_part_of_a_reply_in_time(link: StrictLink, port: Port, quick: None) -> None:
    port.handler = lambda frame: b"\x05\x00\x30"
    with pytest.raises(LinkTimeout, match=r"3 byte\(s\).*\(05 00 30\)"):
        link.request(STOP, timeout=0.05)
    assert link.owed == (0x30,)
    # The part is kept. When its rest comes, the two are the late reply.
    port.handler = echo_handler()
    port.push(b"abc")
    with pytest.raises(NotSent, match=r"a reply came before.*\(05 00 30 61 62 63\)"):
        link.request(STOP)
    assert link.owed == (0x30,) and link.unasked == 0  # only a marker proves it
    assert link.resync(INFO) and link.owed == ()
    assert link.request(STOP).opcode == 0x30


def test_the_rest_of_a_late_reply_cannot_confirm_a_stop(
    link: StrictLink, port: Port
) -> None:
    """A frame position ``06 00 72 00 | 02 00 30`` that comes in two parts."""
    port.handler = lambda frame: bytes.fromhex("06 00 72 00")
    with pytest.raises(LinkTimeout):
        link.request(encode_binary(0x72), timeout=0.03)
    port.handler = lambda frame: bytes.fromhex("02 00 30")  # no Stop reply at all
    with pytest.raises(LinkFault, match="has not come.*confirms nothing") as fault:
        link.request_last(STOP, timeout=0.05)
    assert not isinstance(fault.value, (NotSent, LinkTimeout))
    assert port.written[-1] == STOP and link.owed == (0x72, 0x30)
    assert "0x72, 0x30" in link.leftover(wait=0)


def test_a_text_line_without_its_newline_cannot_hide_the_start_of_a_reply(
    link: StrictLink, port: Port, quick: None
) -> None:
    """``ff "A" | 06 00 72 00 | 02 00 30``: the line's newline was lost."""
    port.handler = lambda frame: b"\xffA" + bytes.fromhex("06 00 72 00")
    with pytest.raises(LinkFault, match="not a reply"):
        link.request(encode_binary(0x72), timeout=0.05)
    port.handler = lambda frame: bytes.fromhex("02 00 30")
    assert link.broken and not link.resync(INFO)
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP, timeout=0.05)
    assert link.leftover(wait=0) != ""


def test_two_stops_without_a_reply_stay_owed_until_a_marker(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(STOP, timeout=0.03)
    with pytest.raises(LinkTimeout):
        link.request_last(STOP, timeout=0.03)
    assert link.owed == (0x30, 0x30)
    port.push(response(0x30))  # the first comes late
    with pytest.raises(NotSent, match="a reply came before"):
        link.request(STOP)
    assert link.owed == (0x30, 0x30)  # not counted off
    # The second comes later still, ahead of the answer to a third Stop.
    port.handler = lambda frame: response(0x30) + response(0x30, 1, b"failed")
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)
    port.handler = echo_handler()
    assert link.resync(INFO) and link.owed == ()
    assert link.request(STOP).ok and link.leftover(wait=0) == ""


def test_a_late_reply_is_not_taken_for_the_next(link: StrictLink, port: Port) -> None:
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(RATE, timeout=0.03)
    port.handler = lambda frame: response(0x17, payload=b"new!")
    with pytest.raises(NotSent, match="0x17.*has not come"):
        link.request(RATE)
    assert port.written == [RATE] and not link.wrote


def test_the_timeout_of_a_request_object(port: Port) -> None:
    port.handler = lambda frame: b""
    request = m.Request(m.stop_display().opcode, timeout=0.03)
    assert request.frame == STOP
    start = time.monotonic()
    with pytest.raises(LinkTimeout):
        StrictLink(port).request(request)
    assert time.monotonic() - start < 0.5


# -- the line before a request -----------------------------------------------


def test_a_reply_on_the_line_before_the_request_means_not_sent(
    link: StrictLink, port: Port
) -> None:
    port.push(response(0x30))
    with pytest.raises(NotSent, match=r"a reply came before the command was sent"):
        link.request(STOP)
    assert port.written == [] and not link.wrote and link.unasked == 1
    # The reply was taken off the line.
    assert link.request(STOP).opcode == 0x30 and link.wrote


def test_the_start_of_a_reply_before_the_request(link: StrictLink, port: Port) -> None:
    port.push(b"\x05\x00")
    with pytest.raises(NotSent, match="the start of a reply"):
        link.request(STOP)
    assert port.written == []


def test_other_bytes_before_the_request(link: StrictLink, port: Port) -> None:
    port.push(b"\x00\xc8")
    with pytest.raises(NotSent, match="not a reply"):
        link.request(STOP)
    assert port.written == []


def test_text_before_the_request_is_no_fault(link: StrictLink, port: Port) -> None:
    port.push(TEXT + TEXT[:5])  # a whole line and the start of one
    port.handler = lambda frame: TEXT[5:] + response(0x30)
    assert link.request(STOP).opcode == 0x30
    assert link.text_lines == 2


def test_text_that_never_stops_is_not_a_clean_line(
    link: StrictLink, port: Port, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(strict, "_BEFORE_READS", 3)
    port.max_read = len(TEXT)
    port.push(TEXT * 10)
    with pytest.raises(NotSent, match="text lines kept coming"):
        link.request(STOP)
    assert port.written == []


def test_request_last_writes_on_a_line_that_is_not_clean(
    link: StrictLink, port: Port
) -> None:
    port.push(response(0x30))
    with pytest.raises(
        LinkFault, match="a reply came before.*confirms nothing"
    ) as fault:
        link.request_last(STOP)
    assert not isinstance(fault.value, NotSent)
    assert port.written == [STOP] and link.wrote


def test_request_last_on_a_clean_line(link: StrictLink, port: Port) -> None:
    assert link.request_last(STOP).opcode == 0x30


def test_request_last_without_a_reply_names_both(link: StrictLink, port: Port) -> None:
    port.push(response(0x17))
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout, match="a reply came before.*then.*did not answer"):
        link.request_last(STOP, timeout=0.05)
    assert port.written == [STOP]


# -- the port ----------------------------------------------------------------


def test_a_failed_read_leaves_the_port_open(
    link: StrictLink, port: Port, monkeypatch: pytest.MonkeyPatch
) -> None:
    port.handler = lambda frame: b""
    port.read_error = OSError("device unplugged")
    with pytest.raises(NotSent, match="could not be read"):
        link.request(STOP)
    assert link.is_open and not port.closed and port.written == []
    # Stop goes out all the same, and no reply is trusted.
    with pytest.raises(LinkFault, match="could not be read.*then.*failed") as fault:
        link.request_last(STOP)
    assert not isinstance(fault.value, NotSent)
    assert port.written == [STOP] and link.is_open
    port.read_error = None
    port.handler = echo_handler()
    assert link.owed == (0x30,)  # that Stop was not answered
    monkeypatch.setattr(strict, "RESYNC_QUIET", 0.03)
    assert link.resync(INFO) and link.owed == ()
    assert link.request(STOP).opcode == 0x30


def test_a_read_that_fails_during_the_wait(link: StrictLink, port: Port) -> None:
    def unplug(frame: bytes) -> bytes:
        port.read_error = OSError("gone")
        return b""

    port.handler = unplug
    with pytest.raises(LinkFault, match="the link to port failed: gone"):
        link.request(STOP)
    assert link.is_open and link.wrote


def test_a_write_that_fails_ends_all_but_the_last_request(
    link: StrictLink, port: Port, short_wait: list[float]
) -> None:
    port.write_error = OSError("write timeout")
    with pytest.raises(LinkFault, match="may hold a part of it") as fault:
        link.request(STOP)
    assert not isinstance(fault.value, NotSent) and link.wrote
    assert link.owed == (0x30,)  # the port may have sent all of it
    assert "a write did not end" in link.broken
    with pytest.raises(NotSent, match="a write did not end.*open the port anew"):
        link.request(STOP)
    assert short_wait == []  # nothing is written: nothing to wait for
    assert not link.resync(INFO) and "broken" in link.resync_fault
    # The last request waits until the controller has dropped the cut command.
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)
    assert len(short_wait) == 1 and 0.3 < short_wait[0] <= strict.PARTIAL_COMMAND_WAIT
    assert port.written == [STOP]


def test_a_write_that_fails_after_the_bytes_went_out_leaves_a_reply_owed(
    link: StrictLink, port: Port, quick: None
) -> None:
    """The port took the whole command and then raised: its reply comes late."""
    port.write_error_after = OSError("write timeout")
    port.handler = lambda frame: b""
    with pytest.raises(LinkFault, match="while the command was written"):
        link.request(RATE)
    assert port.written == [RATE] and link.owed == (0x17,) and link.broken
    port.handler = lambda frame: response(0x17, payload=b"old!")  # the late reply
    with pytest.raises(NotSent):
        link.request(RATE)
    assert not link.resync(INFO)
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(RATE)
    assert port.written == [RATE, RATE]


def test_a_read_that_fails_after_it_took_bytes_breaks_the_link(
    link: StrictLink, port: Port, quick: None
) -> None:
    """``06 00 72 00`` is lost with the read; ``02 00 30`` comes later."""
    port.push(bytes.fromhex("06 00 72 00"))
    port.read_error_after = OSError("device reports readiness to read")
    with pytest.raises(NotSent, match="could not be read"):
        link.request(STOP)
    assert "may have lost bytes" in link.broken and port.in_waiting == 0
    port.handler = lambda frame: bytes.fromhex("02 00 30")  # no Stop reply at all
    with pytest.raises(LinkFault, match="may have lost bytes.*confirms nothing"):
        link.request_last(STOP)
    assert not link.resync(INFO) and link.leftover(wait=0) != ""


def test_a_read_that_is_interrupted_breaks_the_link(
    link: StrictLink, port: Port
) -> None:
    port.push(bytes.fromhex("06 00 72 00"))
    port.read_error_after = KeyboardInterrupt()  # type: ignore[assignment]
    with pytest.raises(KeyboardInterrupt):
        link.request(STOP)
    assert "may have lost bytes" in link.broken and not link.wrote
    port.handler = lambda frame: bytes.fromhex("02 00 30")  # no Stop reply at all
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)
    assert port.written == [STOP] and link.leftover(wait=0) != ""


def test_an_interrupt_during_the_wait_breaks_the_link(
    link: StrictLink, port: Port
) -> None:
    def cut(frame: bytes) -> bytes:
        port.read_error_after = KeyboardInterrupt()  # type: ignore[assignment]
        return bytes.fromhex("06 00 72 00")

    port.handler = cut
    with pytest.raises(KeyboardInterrupt):
        link.request(encode_binary(0x72))
    assert link.wrote and link.broken and link.owed == (0x72,)


def test_a_port_that_cannot_be_asked_breaks_nothing(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.read_error = OSError("gone")  # in_waiting raises: no byte was taken
    with pytest.raises(NotSent, match="could not be read"):
        link.request(STOP)
    port.read_error = None
    assert not link.broken and link.request(STOP).opcode == 0x30


def test_a_short_write_delays_the_next_request(
    link: StrictLink, port: Port, short_wait: list[float]
) -> None:
    port.write_count = 1
    with pytest.raises(LinkFault, match="only 1 of 2 bytes"):
        link.request(STOP)
    assert link.wrote and port.written == [STOP[:1]]
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)  # the cut command may be answered yet
    assert len(short_wait) == 1 and short_wait[0] > 0.3


def test_an_interrupted_write_delays_the_next_request(
    link: StrictLink, port: Port, short_wait: list[float]
) -> None:
    port.write_error = KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        link.request(STOP)
    assert link.wrote  # the command may have reached the controller
    assert link.owed == (0x30,)
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)
    assert len(short_wait) == 1 and short_wait[0] > 0.3


def test_a_write_that_takes_no_byte_is_not_sent(
    link: StrictLink, port: Port, short_wait: list[float]
) -> None:
    port.write_count = 0
    with pytest.raises(NotSent, match="took none"):
        link.request(STOP)
    assert not link.wrote
    link.request(STOP)
    assert short_wait == []  # nothing is held by the controller


def test_a_closed_link_sends_nothing(link: StrictLink, port: Port) -> None:
    link.close()
    link.close()
    assert port.closed and not link.is_open
    with pytest.raises(NotSent, match="closed"):
        link.request_last(STOP)
    assert not link.wrote and link.leftover() == "" and not link.resync(INFO)


def test_a_command_has_two_bytes_or_more(link: StrictLink, port: Port) -> None:
    with pytest.raises(ValueError, match="two bytes"):
        link.request(b"\x01")
    assert not link.wrote and port.written == []


def test_a_bulk_request_is_refused(link: StrictLink, port: Port) -> None:
    with pytest.raises(ValueError, match="one reply"):
        link.request(m.get_pattern_file(1))
    assert port.written == []


@pytest.mark.parametrize(
    "frame",
    [
        bytes([0x03, 0x17]),  # says three bytes follow, one does
        bytes([0x01, 0x30, 0x00]),  # one byte too many
        encode_binary(0x84, b"\x01\x00"),  # a download: raw bytes follow
        m.set_pattern_file(1, b"ab").frame,  # the header of an upload
        bytes([0x32, 5, 0, 1]),  # a stream frame that is cut short
        b"",
    ],
)
def test_bytes_that_are_not_one_whole_request_are_refused(
    link: StrictLink, port: Port, frame: bytes
) -> None:
    for send in (link.request, link.request_last):
        with pytest.raises(ValueError, match="request|stream frame|length|raw bytes"):
            send(frame)
    assert port.written == [] and not link.wrote


def test_a_command_with_wrong_parameters_is_sent_as_it_is(
    link: StrictLink, port: Port
) -> None:
    short = bytes([0x02, 0x16, 0x00])  # SET_REFRESH_RATE, one parameter byte short
    assert link.request(short).opcode == 0x16 and port.written == [short]


def test_a_stream_frame_is_one_request(link: StrictLink, port: Port) -> None:
    frame = m.stream_frame(b"FR\x00\x00" + bytes(8)).frame
    port.handler = lambda _: response(0x32)
    assert link.request(frame).opcode == 0x32
    assert link.request(m.stream_frame(b"FR\x00\x00" + bytes(8))).opcode == 0x32


def test_bytes_that_are_no_whole_request_are_not_sent() -> None:
    """On the simulated controller: nothing of them is there to take the Stop."""
    ctrl = FakeController()
    link = StrictLink(FakePort(ctrl))
    assert link.request(m.all_on(2)).ok and ctrl.state is ArenaState.ALL_ON
    with pytest.raises(ValueError):
        link.request(bytes([0x03, 0x17]))
    with pytest.raises(ValueError):
        link.request(m.set_pattern_file(1, b"ab").frame)
    stop = link.request_last(m.stop_display())
    assert stop.opcode == m.stop_display().opcode and stop.ok
    assert ctrl.state is ArenaState.ALL_OFF


class _CutPort(FakePort):
    """A simulated port whose next write takes ``cut`` bytes and no more."""

    cut: int | None = None

    def write(self, data: bytes, /) -> int:
        if self.cut is None:
            return super().write(data)
        count, self.cut = self.cut, None
        return super().write(bytes(data)[:count])


def test_a_stop_after_a_cut_write_can_end_the_cut_command(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """What the link cannot prevent, on the simulated controller.

    A controller that is busy for longer than the wait still holds the
    start of the cut command, here ``02 D3``, and takes the first byte of
    Stop for its rest: one row is stored. The link says that the Stop is
    not confirmed, and stays broken.
    """
    monkeypatch.setattr(strict, "PARTIAL_COMMAND_WAIT", 0.0)
    ctrl = FakeController()
    started = time.monotonic()
    ctrl._clock = lambda: started  # busy: however long this test is held up
    port = _CutPort(ctrl)
    link = StrictLink(port)
    rows = ctrl.rows
    assert rows > 1
    port.cut = 2
    with pytest.raises(LinkFault):
        link.request(m.set_active_rows(rows))
    assert link.broken and ctrl.rows == rows
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(m.stop_display())
    assert ctrl.rows == 1 and ctrl.rows_source is RowsSource.STORED
    assert link.broken


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -1.0, "2", None, True])
def test_a_timeout_is_a_time(link: StrictLink, port: Port, bad: object) -> None:
    if bad is None:
        assert link.request(STOP, timeout=None).opcode == 0x30  # the default
        return
    with pytest.raises((ValueError, TypeError), match="timeout"):
        link.request(STOP, timeout=bad)  # type: ignore[arg-type]
    with pytest.raises((ValueError, TypeError), match="marker_timeout"):
        link.resync(INFO, marker_timeout=bad)  # type: ignore[arg-type]
    assert port.written == []


def test_a_trace_function_that_fails_does_not_stop_a_stop(port: Port) -> None:
    def trace(kind: str, data: bytes) -> None:
        raise OSError("disk full")

    port.push(b"\x05\x00")
    link = StrictLink(port, trace=trace)
    with pytest.raises(LinkFault, match="start of a reply"):
        link.request_last(STOP)
    assert port.written == [STOP]


def test_the_trace_shows_a_reply_that_came_behind_other_bytes(port: Port) -> None:
    seen: list[tuple[str, bytes]] = []
    link = StrictLink(port, trace=lambda kind, data: seen.append((kind, data)))
    port.handler = lambda frame: b"\x00" + response(0x30)
    with pytest.raises(LinkFault, match="not a reply"):
        link.request(STOP)
    assert seen == [("tx", STOP), ("drop", b"\x00"), ("drop", response(0x30))]
    assert link.owed == (0x30,)  # that reply was not used


def test_the_faults_are_device_errors() -> None:
    assert issubclass(LinkFault, DeviceError)
    assert issubclass(NotSent, LinkFault) and issubclass(LinkTimeout, LinkFault)


# -- the end of a run --------------------------------------------------------


def test_leftover_on_a_clean_line(link: StrictLink, port: Port) -> None:
    link.request(STOP)
    port.push(TEXT)
    assert link.leftover(wait=0) == ""
    assert link.text_lines == 1


def test_leftover_of_a_closed_link_says_what_is_owed(
    link: StrictLink, port: Port
) -> None:
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(STOP, timeout=0.03)
    link.close()
    assert "0x30" in link.leftover(wait=0)


def test_leftover_finds_a_reply(link: StrictLink, port: Port) -> None:
    link.request(STOP)
    port.push(response(0x30))
    assert "a reply came after the last request (02 00 30)" in link.leftover(wait=0)
    assert link.unasked == 1


def test_leftover_waits_for_a_text_line_to_end(
    link: StrictLink, port: Port, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(strict, "_LEFTOVER_LINE", 0.05)
    port.push(TEXT[:6])
    assert "a text line that did not end" in link.leftover(wait=0)
    port.push(TEXT[6:])
    assert link.leftover(wait=0) == ""


# -- resync ------------------------------------------------------------------


@pytest.fixture
def quick(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(strict, "RESYNC_QUIET", 0.03)
    monkeypatch.setattr(strict, "RESYNC_LIMIT", 0.3)


def test_resync_drops_what_is_on_the_line(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.push(response(0x30) + TEXT + response(0x17))
    port.handler = lambda frame: TEXT + response(frame[1])
    seen: list[tuple[str, bytes]] = []
    link.trace = lambda kind, data: seen.append((kind, data))
    assert link.resync(INFO)
    assert seen == [
        ("drop", response(0x30)),
        ("text", TEXT),
        ("drop", response(0x17)),
        ("tx", INFO),
        ("text", TEXT),
        ("rx", response(0xC2)),
    ]
    assert port.in_waiting == 0 and link.unasked >= 1
    port.handler = echo_handler()
    assert link.request(STOP).opcode == 0x30


def test_resync_cannot_mend_a_broken_link(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.push(b"\x00")
    assert not link.resync(INFO) and link.broken and port.written == []
    assert not link.resync(INFO) and port.written == []
    with pytest.raises(NotSent, match="open the port anew"):
        link.request(STOP)


def test_resync_looks_at_what_the_reader_holds_before_it_writes(
    link: StrictLink, port: Port, quick: None
) -> None:
    """An old reply with the marker's echo, read with a fault: not the marker's."""
    port.handler = lambda frame: response(0x30) + response(0x17) + response(0xC2)
    with pytest.raises(LinkFault, match="second reply"):
        link.request(STOP)
    port.handler = lambda frame: b""  # the marker is not answered
    assert not link.resync(INFO, marker_timeout=0.05)
    assert link.owed == (0x30, 0xC2) and port.written == [STOP, INFO]


def test_resync_keeps_the_start_of_a_reply_and_fails(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.handler = lambda frame: b"\x05\x00"
    with pytest.raises(LinkTimeout):
        link.request(STOP, timeout=0.03)
    seen: list[tuple[str, bytes]] = []
    link.trace = lambda kind, data: seen.append((kind, data))
    # Not dropped: its rest would be read as replies (as the marker's, even).
    assert not link.resync(INFO) and not link.resync(m.get_health())
    assert link.owed == (0x30,) and seen == [] and len(port.written) == 1
    with pytest.raises(NotSent):
        link.request(STOP)
    # The rest comes after all: the two are the late reply.
    port.push(b"\x30abc")
    port.handler = echo_handler()
    assert link.resync(INFO) and link.owed == () and not link.broken
    assert seen == [
        ("drop", b"\x05\x00\x30abc"),
        ("tx", INFO),
        ("rx", response(0xC2)),
    ]
    assert link.request(STOP).opcode == 0x30 and link.leftover(wait=0) == ""


def test_the_rest_of_a_reply_cannot_pass_for_the_markers(
    link: StrictLink, port: Port, quick: None
) -> None:
    """``06 00 72 00 | 02 00 c2``: a frame position in two parts."""
    port.handler = lambda frame: bytes.fromhex("06 00 72 00")
    with pytest.raises(LinkTimeout):
        link.request(encode_binary(0x72), timeout=0.03)
    port.handler = lambda frame: bytes.fromhex("02 00 c2")
    assert not link.resync(INFO)
    assert INFO not in port.written  # no marker while a part is held
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)
    # A new link on the port starts afresh.
    port.handler = echo_handler()
    assert StrictLink(port).request(STOP).opcode == 0x30


def test_only_a_read_that_changes_nothing_is_a_marker(
    link: StrictLink, port: Port, quick: None
) -> None:
    for request in (STOP, m.all_on(2), m.stream_frame(b"FR\x00\x00" + bytes(8))):
        with pytest.raises(ValueError, match="is no marker"):
            link.resync(request)
    assert port.written == []
    assert link.resync(m.get_health()) and link.resync(m.get_firmware_version())
    assert link.resync(INFO) and len(port.written) == 3


@pytest.mark.parametrize("more", [b"\x00", response(0xC2), b"\x05\x00"])
def test_a_marker_reply_with_more_bytes_fails_the_resync(
    link: StrictLink, port: Port, quick: None, more: bytes
) -> None:
    port.handler = lambda frame: response(frame[1]) + more
    assert not link.resync(INFO, marker_timeout=0.05)


def test_a_reply_with_another_echo_leaves_the_own_reply_owed(
    link: StrictLink, port: Port
) -> None:
    port.handler = lambda frame: response(0x17)
    assert link.request(STOP).opcode == 0x17  # given out: the caller compares
    assert link.owed == (0x30,)
    with pytest.raises(NotSent, match="0x30.*has not come"):
        link.request(STOP)


@pytest.mark.parametrize("first", [b"\x00", b"\x01"])
def test_a_length_byte_that_no_reply_has_is_a_fault_at_once(
    link: StrictLink, port: Port, first: bytes
) -> None:
    port.handler = lambda frame: first
    start = time.monotonic()
    with pytest.raises(LinkFault, match="not a reply") as fault:
        link.request(STOP, timeout=2.0)
    assert not isinstance(fault.value, LinkTimeout)
    assert time.monotonic() - start < 0.5


def test_a_stream_frame_larger_than_the_buffer_is_refused(port: Port) -> None:
    def frame(size: int) -> bytes:
        return bytes([0x32]) + size.to_bytes(2, "little") + bytes(size)

    port.handler = lambda _: response(0x32)
    link = StrictLink(port)
    assert link.stream_max == strict.STREAM_MAX == 4064
    assert link.request(frame(4064)).opcode == 0x32
    for send in (link.request, link.request_last):
        with pytest.raises(ValueError, match="stream_max"):
            send(frame(4096))  # 4096 bytes that a controller may read as commands
    assert len(port.written) == 1
    assert StrictLink(port, stream_max=8124).request(frame(4096)).opcode == 0x32


def test_a_trace_function_cannot_use_the_link(
    port: Port, caplog: pytest.LogCaptureFixture
) -> None:
    def trace(kind: str, data: bytes) -> None:
        if kind == "tx":
            link.request(RATE)

    link = StrictLink(port, trace=trace)
    assert link.request(STOP).opcode == 0x30
    assert port.written == [STOP] and "one exchange at a time" in caplog.text


def test_resync_with_a_marker_drops_a_reply_that_comes_late(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(RATE, timeout=0.03)
    # The reply to that request comes after the line was quiet, with the
    # marker's: the controller answers in the order it receives.
    port.handler = lambda frame: response(0x17, payload=b"old!") + response(frame[1])
    seen: list[tuple[str, bytes]] = []
    link.trace = lambda kind, data: seen.append((kind, data))
    assert link.resync(m.get_controller_info()) and link.owed == ()
    assert seen == [
        ("tx", INFO),
        ("drop", response(0x17, payload=b"old!")),
        ("rx", response(0xC2)),
    ]
    port.handler = lambda frame: response(frame[1], payload=b"new!")
    assert link.request(RATE).payload == b"new!"


def test_resync_refuses_a_marker_whose_reply_is_owed(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(INFO, timeout=0.03)
    with pytest.raises(ValueError, match="0xc2 is owed"):
        link.resync(INFO)
    with pytest.raises(ValueError, match="one reply"):
        link.resync(m.get_pattern_file(1))
    assert port.written == [INFO] and link.owed == (0xC2,)


def test_a_marker_that_is_not_answered_is_owed(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(RATE, timeout=0.03)
    assert not link.resync(INFO, marker_timeout=0.05)
    assert link.owed == (0x17, 0xC2)
    with pytest.raises(NotSent, match=r"0x17, 0xc2"):
        link.request(RATE)
    port.handler = echo_handler()
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)  # is written; its reply may be an older one
    assert port.written == [RATE, INFO, STOP]


@pytest.mark.parametrize("junk", [b"\x00", b"\xff\x00\n", b"\xffab\x00"])
def test_other_bytes_after_the_marker_fail_the_resync(
    link: StrictLink, port: Port, quick: None, junk: bytes
) -> None:
    port.handler = lambda frame: junk + response(frame[1])
    assert not link.resync(INFO, marker_timeout=0.05)
    assert link.owed == (0xC2,)


def test_resync_on_a_quiet_line(link: StrictLink, port: Port, quick: None) -> None:
    start = time.monotonic()
    assert link.resync(INFO)
    assert 0.03 <= time.monotonic() - start < 0.25 and link.unasked == 0


def test_resync_gives_up_on_a_line_that_keeps_sending(
    link: StrictLink, port: Port, quick: None
) -> None:
    real = port.read

    def read(size: int = 1) -> bytes:
        port.push(response(0x30))
        return real(size)

    port.read = read  # type: ignore[method-assign]
    assert not link.resync(INFO)


def test_resync_takes_text_lines_for_quiet(
    link: StrictLink, port: Port, quick: None
) -> None:
    real = port.read
    reads = [0]

    def read(size: int = 1) -> bytes:
        reads[0] += 1
        if reads[0] % 6 == 2:
            port.push(TEXT)  # a debug build that prints all the time
        return real(size)

    port.read = read  # type: ignore[method-assign]
    port.max_read = 7  # reads end inside a line
    assert link.resync(INFO), link.resync_fault
    port.read = real  # type: ignore[method-assign]
    port.max_read = None
    assert link.text_lines >= 1 and link.unasked == 0
    # A line that the last read cut is finished as text, not read as a reply.
    assert link.request(STOP).opcode == 0x30 and link.unasked == 0


def _push_at_read(port: Port, count: int, data: bytes) -> None:
    """Let ``data`` come with the read number ``count`` from now."""
    real, reads = port.read, [0]

    def read(size: int = 1) -> bytes:
        reads[0] += 1
        if reads[0] == count:
            port.push(data)
        return real(size)

    port.read = read  # type: ignore[method-assign]


def test_resync_waits_for_a_text_line_to_end(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.push(TEXT[:4])
    _push_at_read(port, 5, TEXT[4:])
    assert link.resync(INFO) and link.text_lines == 1


def test_resync_fails_on_a_text_line_that_does_not_end(
    link: StrictLink, port: Port, quick: None
) -> None:
    """A line that lost its newline would take the marker's reply along."""
    port.push(TEXT[:4])
    assert not link.resync(INFO)
    assert "a text line began and did not end" in link.resync_fault
    assert port.written == [] and not link.broken and not link.wrote
    port.push(TEXT[4:])
    assert link.resync(INFO)


@pytest.mark.parametrize("opcode", [0x84, 0x8A])
def test_a_reply_that_starts_a_file_breaks_the_link(
    link: StrictLink, port: Port, quick: None, opcode: int
) -> None:
    """The file's bytes follow it, and would be read as replies."""
    port.push(response(opcode))
    assert not link.resync(INFO)
    assert "began to send a file" in link.resync_fault and link.broken
    assert port.written == []
    port.push(response(0x30))
    with pytest.raises(LinkFault, match="confirms nothing"):
        link.request_last(STOP)


def test_a_refused_file_request_is_a_reply_like_any_other(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.push(response(0x84, status=1, payload=b"no such pattern"))
    assert link.resync(INFO) and not link.broken


def test_resync_fails_when_the_line_never_becomes_empty(
    link: StrictLink, port: Port, quick: None
) -> None:
    real = port.read

    def read(size: int = 1) -> bytes:
        port.push(TEXT)
        return real(size)

    port.read = read  # type: ignore[method-assign]
    assert not link.resync(INFO)
    assert "did not become quiet" in link.resync_fault and port.written == []


def test_what_waits_in_the_port_is_read_before_the_marker_is_written(
    link: StrictLink, port: Port, monkeypatch: pytest.MonkeyPatch
) -> None:
    """An old reply with the marker's echo, still in the port after the quiet time."""
    monkeypatch.setattr(StrictLink, "_quiet", lambda self: "")
    port.push(TEXT + response(0xC2))
    port.handler = lambda frame: b""  # the marker is not answered
    assert not link.resync(INFO, marker_timeout=0.05)
    assert "not answered" in link.resync_fault and link.owed == (0xC2,)
    assert link.unasked == 1 and link.wrote  # a reply came that nobody owed


def test_a_marker_that_is_refused_fails_the_resync(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.handler = lambda frame: response(frame[1], 1, b"no")
    assert not link.resync(INFO)
    assert "status 1" in link.resync_fault and link.owed == (0xC2,)


def test_a_reply_nobody_owed_is_counted_by_a_resync(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.push(response(0x30))
    assert link.resync(INFO) and link.unasked == 1 and link.resync_fault == ""
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(STOP, timeout=0.03)
    port.push(response(0x30))  # the owed reply, late: asked for
    port.handler = echo_handler()
    assert link.resync(INFO) and link.unasked == 1
    # A reply to another command than the one that is owed was not asked for.
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(RATE, timeout=0.03)
    port.push(response(0x30))
    port.handler = echo_handler()
    assert link.resync(INFO) and link.unasked == 2
    with pytest.raises(LinkTimeout):
        port.handler = lambda frame: b""
        link.request(RATE, timeout=0.03)
    port.push(response(0x30))
    with pytest.raises(NotSent, match="a reply came before"):
        link.request(RATE)
    assert link.unasked == 3


def test_a_timeout_of_zero_takes_what_is_there(link: StrictLink, port: Port) -> None:
    assert link.request(STOP, timeout=0).opcode == 0x30
    port.handler = lambda frame: b""
    with pytest.raises(LinkTimeout):
        link.request(STOP, timeout=0)


def test_resync_reports_a_port_that_cannot_be_read(
    link: StrictLink, port: Port, quick: None
) -> None:
    port.read_error = OSError("gone")
    assert not link.resync(INFO) and link.is_open


# -- opening a port ----------------------------------------------------------


class _Serial(Port):
    made: list[_Serial] = []
    waiting = b""
    read_at_most: int | None = None
    later = b""  # comes with the fifth read

    def __init__(self, name: str, baudrate: int, **options: object) -> None:
        super().__init__()
        self.max_read = self.read_at_most
        if self.later:
            _push_at_read(self, 5, self.later)
        self.name, self.options = name, options
        self.push(self.waiting)
        self.made.append(self)


def test_open_waits_for_a_quiet_line(
    monkeypatch: pytest.MonkeyPatch, quick: None
) -> None:
    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(_Serial, "waiting", response(0x30))
    monkeypatch.setattr(strict.serial, "Serial", _Serial)
    with StrictLink.open("/dev/arena") as link:
        port = _Serial.made[0]
        assert port.options["exclusive"] is True and port.written == []
        assert link.name == "/dev/arena" and port.in_waiting == 0
        assert link.request(STOP).opcode == 0x30
    assert port.closed


def test_open_closes_a_port_that_keeps_sending(
    monkeypatch: pytest.MonkeyPatch, quick: None
) -> None:
    class Busy(_Serial):
        def read(self, size: int = 1) -> bytes:
            self.push(response(0x30))
            return super().read(size)

    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(strict.serial, "Serial", Busy)
    with pytest.raises(LinkFault, match="did not become quiet"):
        StrictLink.open("/dev/arena")
    assert _Serial.made[0].closed and _Serial.made[0].written == []


def test_open_closes_a_port_that_cannot_be_set_up(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class Stuck(_Serial):
        def __setattr__(self, name: str, value: object) -> None:
            if name == "timeout" and "closed" in self.__dict__:
                raise OSError("cannot set the timeout")
            super().__setattr__(name, value)

    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(strict.serial, "Serial", Stuck)
    with pytest.raises(DeviceNotFound, match="cannot set the timeout"):
        StrictLink.open("/dev/arena")
    assert _Serial.made[0].closed


def test_open_fails_on_the_start_of_a_reply(
    monkeypatch: pytest.MonkeyPatch, quick: None
) -> None:
    """Its rest could come after the first request, and pass for the reply."""
    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(_Serial, "waiting", bytes.fromhex("06 00 72 00"))
    monkeypatch.setattr(strict.serial, "Serial", _Serial)
    with pytest.raises(LinkFault, match="start of a reply came without its rest"):
        StrictLink.open("/dev/arena")
    assert _Serial.made[0].closed and _Serial.made[0].written == []


def test_open_drops_whole_replies_and_text_lines(
    monkeypatch: pytest.MonkeyPatch, quick: None
) -> None:
    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(_Serial, "waiting", TEXT + response(0x30) + TEXT)
    monkeypatch.setattr(strict.serial, "Serial", _Serial)
    with StrictLink.open("/dev/arena") as link:
        assert not link.broken and link.unasked == 0
        assert link.request(STOP).opcode == 0x30


@pytest.mark.parametrize("read_at_most", [None, 1, 2, 3, 4, 5, 6, 7])
@pytest.mark.parametrize(
    "waiting",
    [
        bytes.fromhex("00"),
        bytes.fromhex("00 fe") + TEXT + response(0x30),
        bytes.fromhex("ff 41 08 00 a1 00"),
        bytes.fromhex("ff 41 08 00 0a"),
        # A byte in front of the line, which the reader drops alone (00) or
        # with the byte after it (01): the line behind it is not hidden.
        bytes.fromhex("00 ff 41 08 00 0a"),
        bytes.fromhex("00 ff 41 06 00 72 0a"),
        bytes.fromhex("01 ff 04 06 00 72 0a"),
        bytes.fromhex("01 30 04 06 00 72 0a"),
    ],
)
def test_open_fails_on_any_byte_that_is_no_reply_and_no_text(
    monkeypatch: pytest.MonkeyPatch,
    quick: None,
    waiting: bytes,
    read_at_most: int | None,
) -> None:
    """What such a byte was a part of is not known, however the bytes are read.

    ``01 ff 04 06 00 72 0a``: the reader drops ``01 ff`` and reads a whole
    reply behind it, where the start of a reply, ``06 00 72 0a ...``, stood
    in a line. Its rest would pass for the reply to a Stop.
    """
    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(_Serial, "waiting", waiting)
    monkeypatch.setattr(_Serial, "read_at_most", read_at_most)
    monkeypatch.setattr(strict.serial, "Serial", _Serial)
    with pytest.raises(LinkFault, match="cannot be used yet.*not a reply"):
        StrictLink.open("/dev/arena")
    assert _Serial.made[0].closed and _Serial.made[0].written == []


@pytest.mark.parametrize("read_at_most", [None, 1])
@pytest.mark.parametrize("waiting", [b"\xff", b"\xffA", b"\xff\xc3", TEXT[:-1]])
def test_open_fails_on_a_text_line_that_does_not_end(
    monkeypatch: pytest.MonkeyPatch,
    quick: None,
    waiting: bytes,
    read_at_most: int | None,
) -> None:
    """It would take the reply to the first request along."""
    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(_Serial, "waiting", waiting)
    monkeypatch.setattr(_Serial, "read_at_most", read_at_most)
    monkeypatch.setattr(strict.serial, "Serial", _Serial)
    with pytest.raises(LinkFault, match="cannot be used yet.*did not end"):
        StrictLink.open("/dev/arena")
    assert _Serial.made[0].closed and _Serial.made[0].written == []


def test_open_waits_for_a_text_line_to_end(
    monkeypatch: pytest.MonkeyPatch, quick: None
) -> None:
    monkeypatch.setattr(_Serial, "made", [])
    monkeypatch.setattr(_Serial, "waiting", TEXT[:4])
    monkeypatch.setattr(_Serial, "later", TEXT[4:])
    monkeypatch.setattr(strict.serial, "Serial", _Serial)
    with StrictLink.open("/dev/arena") as link:
        assert link.text_lines == 1 and link.leftover(wait=0) == ""


@pytest.mark.parametrize("bad", [float("nan"), 4064.0, True, 0, 70000])
def test_stream_max_is_a_count_of_bytes(port: Port, bad: object) -> None:
    with pytest.raises((TypeError, ValueError), match="stream_max"):
        StrictLink(port, stream_max=bad)  # type: ignore[arg-type]
    with pytest.raises((TypeError, ValueError), match="stream_max"):
        StrictLink.open("/dev/none", stream_max=bad)  # type: ignore[arg-type]


def test_open_a_port_that_is_not_there(monkeypatch: pytest.MonkeyPatch) -> None:
    def no_port(*args: object, **options: object) -> None:
        raise OSError("no such port")

    monkeypatch.setattr(strict.serial, "Serial", no_port)
    with pytest.raises(DeviceNotFound, match="cannot open /dev/none"):
        StrictLink.open("/dev/none")
