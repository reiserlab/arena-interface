import contextlib
import logging
import threading
import time
from collections.abc import Iterator

import pytest
import serial
from _ports import ScriptedPort, echo_handler, response

from arena_interface import DeviceDisconnected, DeviceError, DeviceTimeout
from arena_interface import transport as transport_module
from arena_interface.framing import encode_binary
from arena_interface.transport import TraceHook, Transport

Trace = list[tuple[str, bytes]]

# -- request ----------------------------------------------------------------


def test_request_returns_matching_response() -> None:
    port = ScriptedPort(lambda _: response(0x17, payload=(300).to_bytes(2, "little")))
    t = Transport(port)
    reply = t.request(encode_binary(0x17), expect=0x17)
    assert reply.ok
    assert int.from_bytes(reply.payload, "little") == 300
    assert port.written == [bytes([0x01, 0x17])]


def test_request_returns_error_status_without_raising() -> None:
    port = ScriptedPort(lambda _: response(0x16, status=1, payload=b"Expected [03 16]"))
    reply = Transport(port).request(encode_binary(0x16), expect=0x16)
    assert reply.status == 1
    assert reply.text == "Expected [03 16]"


def test_request_handles_byte_by_byte_delivery() -> None:
    port = ScriptedPort(lambda _: response(0xC2, payload=bytes(8)))
    port.max_read = 1
    reply = Transport(port).request(encode_binary(0xC2), expect=0xC2)
    assert len(reply.payload) == 8


def test_request_skips_stale_response(caplog: pytest.LogCaptureFixture) -> None:
    port = ScriptedPort(lambda _: response(0x70) + response(0x72, payload=bytes(4)))
    with caplog.at_level(logging.WARNING):
        reply = Transport(port).request(encode_binary(0x72), expect=0x72)
    assert reply.opcode == 0x72
    assert "stale response for 0x70" in caplog.text


def test_request_logs_diagnostic_lines(caplog: pytest.LogCaptureFixture) -> None:
    port = ScriptedPort(lambda _: b"\xff[42] [cmd] hi\n" + response(0x00))
    with caplog.at_level(logging.INFO, logger="arena_interface.firmware"):
        Transport(port).request(encode_binary(0x00), expect=0x00)
    assert "[42] [cmd] hi" in caplog.text


def test_request_timeout_discards_partial_input() -> None:
    port = ScriptedPort(lambda _: bytes([5, 0, 0x88]))  # truncated frame
    t = Transport(port)
    start = time.monotonic()
    with pytest.raises(DeviceTimeout, match=r"0x88.*3 unparsed"):
        t.request(encode_binary(0x88, b"\x01\x00"), expect=0x88, timeout=0.1)
    assert time.monotonic() - start < 1.0
    # The leftover bytes are gone, so the next exchange is clean.
    port.handler = lambda _: response(0x80, payload=b"\x02\x00")
    assert t.request(encode_binary(0x80), expect=0x80).payload == b"\x02\x00"


def test_timeout_is_a_device_error_and_builtin_timeout() -> None:
    with pytest.raises(DeviceTimeout) as excinfo:
        Transport(ScriptedPort()).request(
            encode_binary(0x00), expect=0x00, timeout=0.02
        )
    assert isinstance(excinfo.value, DeviceError)
    assert isinstance(excinfo.value, TimeoutError)


def test_disconnect_closes_transport() -> None:
    port = ScriptedPort()
    port.fail_reads = True
    t = Transport(port)
    with pytest.raises(DeviceDisconnected, match="unplugged"):
        t.request(encode_binary(0x00), expect=0x00)
    assert not t.is_open
    assert port.closed
    with pytest.raises(DeviceDisconnected, match="closed"):
        t.request(encode_binary(0x00), expect=0x00)


def test_write_failure_is_disconnect() -> None:
    port = ScriptedPort()

    def broken_write(_data: bytes) -> int:
        raise OSError("write failed")

    port.write = broken_write  # type: ignore[method-assign]
    with pytest.raises(DeviceDisconnected):
        Transport(port).request(encode_binary(0x00), expect=0x00)


def test_context_manager_closes_port() -> None:
    port = ScriptedPort()
    with Transport(port) as t:
        assert t.is_open
    assert port.closed
    t.close()  # idempotent


def test_requests_are_serialised_between_threads() -> None:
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
        return response(data[1])

    t = Transport(ScriptedPort(handler))
    errors: list[BaseException] = []

    def worker(opcode: int) -> None:
        try:
            for _ in range(10):
                assert t.request(encode_binary(opcode), expect=opcode).opcode == opcode
        except BaseException as exc:  # pragma: no cover - reported below
            errors.append(exc)

    threads = [threading.Thread(target=worker, args=(op,)) for op in (0x17, 0x1C, 0xC4)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()
    assert not errors
    assert not overlap


# -- bulk read --------------------------------------------------------------


def _bulk_reply(opcode: int, body: bytes) -> bytes:
    return response(opcode, payload=len(body).to_bytes(8, "little")) + body


def test_bulk_read_receives_body() -> None:
    body = bytes(range(256)) * 40
    port = ScriptedPort(lambda _: _bulk_reply(0x84, body))
    header, data = Transport(port).request_bulk_read(
        encode_binary(0x84, b"\x01\x00"), expect=0x84
    )
    assert header.ok
    assert data == body


def test_bulk_read_body_in_small_reads() -> None:
    body = b"PK" + bytes(500)
    port = ScriptedPort(lambda _: _bulk_reply(0x8A, body))
    port.max_read = 7
    _, data = Transport(port).request_bulk_read(encode_binary(0x8A), expect=0x8A)
    assert data == body


def test_bulk_read_empty_file() -> None:
    port = ScriptedPort(lambda _: _bulk_reply(0x84, b""))
    header, data = Transport(port).request_bulk_read(
        encode_binary(0x84, b"\x01\x00"), expect=0x84
    )
    assert header.ok
    assert data == b""


def test_bulk_read_error_status_has_no_body() -> None:
    port = ScriptedPort(
        lambda _: response(0x84, status=10, payload=b"Stop display first")
    )
    header, data = Transport(port).request_bulk_read(
        encode_binary(0x84, b"\x01\x00"), expect=0x84
    )
    assert header.status == 10
    assert data == b""


def test_bulk_read_stall_raises() -> None:
    body = bytes(1000)
    port = ScriptedPort(lambda _: _bulk_reply(0x84, body)[:-400])  # 400 bytes lost
    t = Transport(port)
    with pytest.raises(DeviceTimeout, match="received 600 of 1000"):
        t.request_bulk_read(
            encode_binary(0x84, b"\x01\x00"), expect=0x84, idle_timeout=0.1
        )


# -- bulk write -------------------------------------------------------------


def test_bulk_write_sends_header_and_data() -> None:
    received = bytearray()
    header = bytes([0x85, 0x00, 0x00]) + (200_000).to_bytes(8, "little")
    data = bytes(i % 251 for i in range(200_000))

    def handler(chunk: bytes) -> bytes:
        received.extend(chunk)
        if len(received) == len(header) + len(data):
            return response(0x85)
        return b""

    port = ScriptedPort(handler)
    reply = Transport(port).request_bulk_write(header, data, expect=0x85)
    assert reply.ok
    assert bytes(received) == header + data
    assert len(port.written) > 2  # payload written in chunks


def test_discard_input() -> None:
    port = ScriptedPort()
    t = Transport(port)
    port.push(b"\x05\x00\x01")
    assert t.discard_input() == 3


def test_echo_handler_delay_is_within_timeout() -> None:
    t = Transport(ScriptedPort(echo_handler(delay=0.02)))
    assert t.request(encode_binary(0x34), expect=0x34).ok


# -- trace --------------------------------------------------------------------


def _recorder() -> tuple[Trace, TraceHook]:
    events: Trace = []
    return events, lambda kind, data: events.append((kind, data))


def test_wrapping_a_port_sends_and_reads_nothing() -> None:
    port = ScriptedPort()
    port.push(b"\x02\x00\x00")
    Transport(port)
    assert port.written == []
    assert port.in_waiting == 3


def test_trace_sees_request_and_reply_as_bytes() -> None:
    events, hook = _recorder()
    port = ScriptedPort(lambda _: response(0x17, payload=b"\x2c\x01"))
    reply = Transport(port, trace=hook).request(encode_binary(0x17), expect=0x17)
    assert events == [("tx", b"\x01\x17"), ("rx", b"\x04\x00\x17\x2c\x01")]
    assert reply.frame == b"\x04\x00\x17\x2c\x01"


def test_trace_sees_stale_replies_text_lines_and_dropped_bytes() -> None:
    events, hook = _recorder()
    reply = b"\xfe" + response(0x70) + b"\xff[1] hi\r\n" + response(0x72)
    t = Transport(ScriptedPort(lambda _: reply))
    t.trace = hook
    assert t.request(encode_binary(0x72), expect=0x72).ok
    assert events == [
        ("tx", b"\x01\x72"),
        ("drop", b"\xfe"),
        ("rx", b"\x02\x00\x70"),
        ("text", b"\xff[1] hi\r\n"),
        ("rx", b"\x02\x00\x72"),
    ]


def test_trace_sees_bulk_bytes_both_ways() -> None:
    events, hook = _recorder()
    body = bytes(range(200))
    t = Transport(ScriptedPort(lambda _: _bulk_reply(0x84, body)), trace=hook)
    _, data = t.request_bulk_read(encode_binary(0x84, b"\x01\x00"), expect=0x84)
    assert data == body
    assert b"".join(d for k, d in events if k == "rx-raw") == body
    assert [k for k, _ in events][:2] == ["tx", "rx"]

    events.clear()
    header = bytes([0x85, 0x00, 0x00]) + (5).to_bytes(8, "little")
    got = bytearray()

    def handler(chunk: bytes) -> bytes:
        got.extend(chunk)
        return response(0x85) if len(got) == len(header) + 5 else b""

    t = Transport(ScriptedPort(handler), trace=hook)
    assert t.request_bulk_write(header, b"hello", expect=0x85).ok
    assert events == [("tx", header), ("tx-raw", b"hello"), ("rx", b"\x02\x00\x85")]


def test_trace_that_raises_does_not_break_the_exchange(
    caplog: pytest.LogCaptureFixture,
) -> None:
    def hook(kind: str, data: bytes) -> None:
        raise RuntimeError("disk full")

    t = Transport(ScriptedPort(echo_handler()), trace=hook)
    with caplog.at_level(logging.ERROR):
        assert t.request(encode_binary(0x34), expect=0x34).ok
        assert t.request(encode_binary(0x34), expect=0x34).ok
    assert "trace function failed" in caplog.text


def test_trace_shows_what_a_timeout_left_behind() -> None:
    events, hook = _recorder()
    port = ScriptedPort(lambda _: bytes([5, 0, 0x88]))  # truncated frame
    t = Transport(port, trace=hook)
    with pytest.raises(DeviceTimeout):
        t.request(encode_binary(0x88, b"\x01\x00"), expect=0x88, timeout=0.05)
    assert events == [("tx", b"\x03\x88\x01\x00"), ("drop", b"\x05\x00\x88")]


# -- after a timeout ----------------------------------------------------------


def test_late_reply_is_not_taken_for_the_next_reply() -> None:
    events, hook = _recorder()
    port = ScriptedPort()
    t = Transport(port, trace=hook)
    with pytest.raises(DeviceTimeout):
        t.request(encode_binary(0x72), expect=0x72, timeout=0.05)
    port.push(response(0x72, payload=b"old!"))  # the answer, too late
    port.handler = lambda _: response(0x72, payload=b"new!")
    assert t.request(encode_binary(0x72), expect=0x72).payload == b"new!"
    assert ("drop", response(0x72, payload=b"old!")) in events


def test_reply_that_arrives_while_waiting_for_quiet_is_dropped() -> None:
    port = ScriptedPort()
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(encode_binary(0x72), expect=0x72, timeout=0.05)
    late = threading.Timer(0.15, port.push, [response(0x72, payload=b"old!")])
    late.start()
    port.handler = lambda _: response(0x72, payload=b"new!")
    start = time.monotonic()
    assert t.request(encode_binary(0x72), expect=0x72).payload == b"new!"
    late.join()
    # Quiet is counted from the late reply: 0.15 s + 0.3 s.
    assert 0.4 < time.monotonic() - start < 1.5
    # Only the first exchange after the timeout waits.
    start = time.monotonic()
    assert t.request(encode_binary(0x72), expect=0x72).payload == b"new!"
    assert time.monotonic() - start < 0.2


def test_no_wait_without_a_timeout() -> None:
    t = Transport(ScriptedPort(echo_handler()))
    start = time.monotonic()
    for _ in range(20):
        assert t.request(encode_binary(0x34), expect=0x34).ok
    assert time.monotonic() - start < 0.25


def test_settle_false_sends_at_once_after_a_timeout() -> None:
    port = ScriptedPort()
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(encode_binary(0xC2), expect=0xC2, timeout=0.05)
    port.handler = echo_handler()
    start = time.monotonic()
    assert t.request(encode_binary(0xC2), expect=0xC2, settle=False).ok
    assert time.monotonic() - start < 0.2


def test_stalled_bulk_read_closes_the_port() -> None:
    """The rest of the file may still come, and can look like a reply."""
    body = bytes(1000)
    port = ScriptedPort(lambda _: _bulk_reply(0x84, body)[:-400])
    t = Transport(port)
    with pytest.raises(DeviceTimeout, match="received 600 of 1000.*closed"):
        t.request_bulk_read(
            encode_binary(0x84, b"\x01\x00"), expect=0x84, idle_timeout=0.05
        )
    assert not t.is_open and port.closed
    port.push(response(0x34, payload=b"file") * 50)  # file bytes, shaped as replies
    port.handler = lambda _: response(0x34, payload=b"real")
    sent = len(port.written)
    with pytest.raises(DeviceDisconnected):
        t.request(encode_binary(0x34), expect=0x34)
    assert len(port.written) == sent


def test_bulk_read_without_a_header_closes_the_port() -> None:
    """The header and the file may still come later."""
    t = Transport(ScriptedPort())
    with pytest.raises(DeviceTimeout, match="closed"):
        t.request_bulk_read(encode_binary(0x8A), expect=0x8A, timeout=0.05)
    assert not t.is_open


def test_refused_bulk_read_keeps_the_port_open() -> None:
    port = ScriptedPort(lambda _: response(0x84, status=2, payload=b"no such file"))
    t = Transport(port)
    header, data = t.request_bulk_read(encode_binary(0x84, b"\x09\x00"), expect=0x84)
    assert (header.status, data) == (2, b"")
    assert t.is_open


def test_bulk_write_without_a_reply_closes_the_port() -> None:
    """The controller may still wait for payload bytes."""
    port = ScriptedPort()
    t = Transport(port)
    header = bytes([0x85, 0x00, 0x00]) + (4).to_bytes(8, "little")
    with pytest.raises(DeviceTimeout, match="closed.*payload"):
        t.request_bulk_write(header, b"abcd", expect=0x85, timeout=0.05)
    assert not t.is_open


def test_write_timeout_closes_the_port() -> None:
    """Part of the request may be out; the next command would complete it."""
    port = ScriptedPort()

    def stuck(_data: bytes) -> int:
        raise serial.SerialTimeoutException("Write timeout")

    port.write = stuck  # type: ignore[method-assign]
    t = Transport(port)
    with pytest.raises(DeviceDisconnected, match="write.*timed out.*closed"):
        t.request(encode_binary(0x16, b"\x90\x01"), expect=0x16)
    assert not t.is_open and port.closed


def test_interrupted_write_closes_the_port() -> None:
    port = ScriptedPort()

    def interrupted(_data: bytes) -> int:
        raise KeyboardInterrupt

    port.write = interrupted  # type: ignore[method-assign]
    t = Transport(port)
    with pytest.raises(KeyboardInterrupt):
        t.request(encode_binary(0x16, b"\x90\x01"), expect=0x16)
    assert not t.is_open


def test_interrupted_wait_for_a_reply_is_followed_by_a_wait_for_quiet() -> None:
    port = ScriptedPort()
    t = Transport(port)
    real_read = port.read

    def interrupted(_size: int = 1) -> bytes:
        raise KeyboardInterrupt

    port.read = interrupted  # type: ignore[method-assign]
    with pytest.raises(KeyboardInterrupt):
        t.request(encode_binary(0x72), expect=0x72)
    port.read = real_read  # type: ignore[method-assign]
    port.push(response(0x72, payload=b"old!"))  # the reply to the interrupted one
    port.handler = lambda _: response(0x72, payload=b"new!")
    assert t.request(encode_binary(0x72), expect=0x72).payload == b"new!"


@pytest.mark.parametrize(
    ("quiet", "limit"),
    [(0, 1), (-1, 1), (0.5, 0.1), (float("nan"), 1), (0.1, float("inf"))],
)
def test_resync_refuses_times_that_make_no_sense(quiet: float, limit: float) -> None:
    with pytest.raises(ValueError, match="quiet"):
        Transport(ScriptedPort()).resync(quiet=quiet, limit=limit)


def test_resync_reports_whether_the_line_went_quiet() -> None:
    events, hook = _recorder()
    port = ScriptedPort()
    t = Transport(port, trace=hook)
    port.push(b"\x02\x00\x30")
    start = time.monotonic()
    assert t.resync(quiet=0.1) is True
    assert 0.1 <= time.monotonic() - start < 0.5
    assert events == [("drop", b"\x02\x00\x30")]

    with _chatter(port, b"\x02\x00\x30"):  # a download that keeps running
        start = time.monotonic()
        assert t.resync(quiet=0.1, limit=0.3) is False
        assert 0.3 <= time.monotonic() - start < 1.0


@contextlib.contextmanager
def _chatter(port: ScriptedPort, data: bytes) -> Iterator[None]:
    """Make the port receive ``data`` every 20 ms."""
    stop = threading.Event()

    def run() -> None:
        while not stop.is_set():
            port.push(data)
            time.sleep(0.02)

    thread = threading.Thread(target=run)
    thread.start()
    try:
        yield
    finally:
        stop.set()
        thread.join()


def test_text_lines_do_not_keep_the_line_busy(
    caplog: pytest.LogCaptureFixture,
) -> None:
    """A debug build prints all the time; that is not a reply on its way."""
    events, hook = _recorder()
    port = ScriptedPort()
    t = Transport(port, trace=hook)
    with (
        _chatter(port, b"\xff[7] tick\r\n"),
        caplog.at_level(logging.INFO, logger="arena_interface.firmware"),
    ):
        time.sleep(0.05)
        port.push(b"\x02\x00\x30")  # one late reply among the text
        start = time.monotonic()
        assert t.resync(quiet=0.1, limit=2.0) is True
        assert time.monotonic() - start < 1.0
    assert "[7] tick" in caplog.text
    kinds = {kind for kind, _ in events}
    assert kinds == {"text", "drop"}
    assert b"".join(d for k, d in events if k == "drop") == b"\x02\x00\x30"
    assert all(d == b"\xff[7] tick\r\n" for k, d in events if k == "text")


def test_nothing_is_sent_while_the_line_stays_busy(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(transport_module, "RESYNC_QUIET", 0.1)
    monkeypatch.setattr(transport_module, "RESYNC_LIMIT", 0.3)
    port = ScriptedPort()
    t = Transport(port)
    with pytest.raises(DeviceTimeout):
        t.request(encode_binary(0x72), expect=0x72, timeout=0.05)
    port.handler = echo_handler()
    sent = len(port.written)
    with _chatter(port, bytes(range(1, 40))):
        with pytest.raises(DeviceTimeout, match="keeps sending.*nothing was sent"):
            t.request(encode_binary(0x72), expect=0x72)
        assert len(port.written) == sent
    # Once the line is quiet the next request goes out.
    assert t.request(encode_binary(0x72), expect=0x72).ok


def test_discard_reads_everything_a_port_hands_out_in_pieces() -> None:
    events, hook = _recorder()
    port = ScriptedPort()
    port.max_read = 1
    t = Transport(port, trace=hook)
    data = bytes(range(1, 101))
    port.push(data)
    assert t.discard_input() == 100
    assert b"".join(d for _, d in events) == data


def test_bytes_and_text_are_reported_in_the_order_they_came() -> None:
    events, hook = _recorder()
    port = ScriptedPort()
    t = Transport(port, trace=hook)
    port.push(b"ABC\xffdebug\nDEF")
    assert t.resync(quiet=0.05) is True
    assert events == [("drop", b"ABC"), ("text", b"\xffdebug\n"), ("drop", b"DEF")]


def test_text_after_a_reply_is_reported_before_the_next_request() -> None:
    events, hook = _recorder()
    port = ScriptedPort(lambda _: response(0x34) + b"\xff[1] done\n")
    t = Transport(port, trace=hook)
    assert t.request(encode_binary(0x34), expect=0x34).ok
    port.handler = echo_handler()
    assert t.request(encode_binary(0x34), expect=0x34).ok
    assert [kind for kind, _ in events] == ["tx", "rx", "text", "tx", "rx"]


def test_text_after_a_bulk_header_is_file_data() -> None:
    body = b"\xff[1] not text\n" + bytes(20)
    t = Transport(ScriptedPort(lambda _: _bulk_reply(0x84, body)))
    _, data = t.request_bulk_read(encode_binary(0x84, b"\x01\x00"), expect=0x84)
    assert data == body


def test_port_that_takes_part_of_the_bytes_gets_the_rest() -> None:
    port = ScriptedPort()
    frame = encode_binary(0x16, b"\x90\x01")  # four bytes
    taken = bytearray()

    def short_write(data: bytes) -> int:
        taken.extend(data[:3])
        if len(taken) == len(frame):
            port.push(response(0x16))
        return min(3, len(data))

    port.write = short_write  # type: ignore[method-assign]
    assert Transport(port).request(frame, expect=0x16, timeout=0.2).ok
    assert bytes(taken) == frame


def test_port_that_takes_no_bytes_is_a_disconnect() -> None:
    port = ScriptedPort()
    port.write = lambda _data: 0  # type: ignore[method-assign]
    with pytest.raises(DeviceDisconnected, match="took no bytes"):
        Transport(port).request(encode_binary(0x00), expect=0x00)


def test_resync_on_a_failed_port_is_a_disconnect() -> None:
    port = ScriptedPort()
    t = Transport(port)
    port.fail_reads = True
    with pytest.raises(DeviceDisconnected):
        t.resync(quiet=0.05)
    assert not t.is_open
