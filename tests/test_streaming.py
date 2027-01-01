"""Telemetry event streaming and periodic sampling."""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Iterator
from itertools import islice
from types import SimpleNamespace

import pytest

from arena_interface import (
    ArenaState,
    CommandRecord,
    Device,
    FramePosition,
    StateKind,
    StateRecord,
    TelemetryBlock,
    streaming,
)
from arena_interface.protocol import Opcode
from arena_interface.streaming import Telemetry, TelemetryEvent
from arena_interface.testing import FakeController


@pytest.fixture
def ctrl() -> FakeController:
    return FakeController()


@pytest.fixture
def dev(ctrl: FakeController) -> Iterator[Device]:
    dev = Device.open(simulate=ctrl)
    dev.telemetry.drain()  # start from an empty log
    yield dev
    dev.close()


def _seqs(events: list) -> list[int]:
    return [e.seq for e in events]


# -- drain ------------------------------------------------------------------


def test_drain_returns_new_events_once(dev: Device) -> None:
    dev.all_on()
    dev.all_off()
    first = dev.telemetry.drain()
    opcodes = [e.record.opcode for e in first if isinstance(e.record, CommandRecord)]
    assert opcodes == [Opcode.ALL_ON, Opcode.ALL_OFF]
    states = [e.record.new_state for e in first if isinstance(e.record, StateRecord)]
    assert ArenaState.ALL_ON in states
    assert dev.telemetry.drain() == []


def test_event_times_are_wall_clock(dev: Device) -> None:
    t0 = time.time()
    dev.refresh_rate  # noqa: B018 - a command that leaves a CMD record
    t1 = time.time()
    (event,) = [e for e in dev.telemetry.drain() if isinstance(e.record, CommandRecord)]
    assert event.time is not None
    assert t0 - 0.05 <= event.time <= t1 + 0.05


def test_command_times_with_out_of_order_records(dev: Device) -> None:
    """Found on hardware: a CMD record carries its receipt time but is logged
    after the STATE record it causes; chaining back must not see a wrap."""
    t0 = time.time()
    dev.all_on()
    dev.all_off()
    t1 = time.time()
    events = dev.telemetry.drain()
    assert any(isinstance(e.record, StateRecord) for e in events)
    for e in events:
        assert e.time is not None and t0 - 0.05 <= e.time <= t1 + 0.05


# -- events() ---------------------------------------------------------------


def test_events_stop_after_duration(dev: Device) -> None:
    start = time.monotonic()
    assert list(dev.telemetry.events(duration=0.1, poll_interval=0.01)) == []
    assert 0.1 <= time.monotonic() - start < 1.0


def test_events_see_commands_from_another_thread(dev: Device) -> None:
    def commander() -> None:
        time.sleep(0.05)
        dev.all_on()
        dev.all_off()

    thread = threading.Thread(target=commander)
    thread.start()
    events = list(dev.telemetry.events(duration=0.3, poll_interval=0.01))
    thread.join()
    states = [e.record.new_state for e in events if isinstance(e.record, StateRecord)]
    assert states[:2] == [ArenaState.ALL_ON, ArenaState.ALL_OFF]


def test_breaking_out_loses_and_repeats_nothing(dev: Device) -> None:
    for _ in range(30):  # far more than one 178-byte block holds
        dev.refresh_rate  # noqa: B018
    first = list(islice(dev.telemetry.events(), 5))
    rest = dev.telemetry.drain()
    seqs = _seqs(first) + _seqs(rest)
    assert len(seqs) == 30
    assert seqs == list(range(seqs[0], seqs[0] + 30))


def test_reading_gives_way_when_records_come_as_fast_as_they_are_read(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Two inputs logged 500 times a second, on a slow line: 1000 records a second."""
    monkeypatch.setattr(streaming, "CATCH_UP_S", 0.1)
    dev.io.set_analog_in_config(True, True, log_hz=500)
    ctrl.response_delay = 0.02  # a block of 12 records every 20 ms: 600 a second
    time.sleep(0.05)
    start = time.monotonic()
    first = dev.telemetry.drain()
    assert time.monotonic() - start < 0.5  # not for as long as the logging lasts
    assert first
    count = 0
    for _event in dev.telemetry.events(duration=0.1):
        count += 1
    assert time.monotonic() - start < 1.0 and count
    dev.stop()  # other commands get their turn
    ctrl.response_delay = 0.0
    dev.io.set_analog_in_config(False, False)
    rest = dev.telemetry.drain()
    samples = [
        e.record.analog_sample
        for e in rest
        if isinstance(e.record, StateRecord) and e.record.analog_sample
    ]
    assert samples and dev.telemetry.lost == 0
    assert dev.telemetry.drain() == []


def test_lost_records_are_counted(
    dev: Device, ctrl: FakeController, caplog: pytest.LogCaptureFixture
) -> None:
    dev.all_on()
    dev.telemetry.drain()
    for _ in range(3):
        dev.refresh_rate  # noqa: B018
    del ctrl._telemetry[1]  # the ring "overflowed" and lost one record
    stream = dev.telemetry.events(duration=0.05)
    with caplog.at_level(logging.WARNING):
        events = list(stream)
    assert len(events) == 2
    assert stream.lost == 1
    assert dev.telemetry.lost == 1
    assert "1 telemetry record(s) lost" in caplog.text


def test_records_from_before_a_reset_have_no_time(dev: Device) -> None:
    dev.all_on()  # written by the boot that is about to end
    dev.reset()
    dev.reconnect(timeout=1)
    events = dev.telemetry.drain()
    boot = [
        e
        for e in events
        if isinstance(e.record, StateRecord) and e.record.kind == StateKind.BOOT
    ]
    assert boot, "the reboot leaves a BOOT record"
    boot_seq = boot[-1].seq
    assert all(e.time is None for e in events if e.seq < boot_seq)
    assert all(e.time is not None for e in events if e.seq >= boot_seq)


def test_log_of_a_controller_that_lost_its_power(
    dev: Device, ctrl: FakeController
) -> None:
    for _ in range(5):
        dev.all_on()
        dev.all_off()
    before = dev.telemetry.drain()
    assert len(before) > 5
    # Events read from the controller and not handed out yet.
    dev.all_on()
    stream = iter(dev.telemetry.events(duration=0.2))
    first = next(stream)
    stream.close()
    waiting = len(dev.telemetry._backlog)
    assert waiting > 0 and first.time is not None
    ctrl.power_cycle()  # the log is empty, its numbers start again
    dev.reconnect(timeout=1)
    dev.telemetry.restart()
    events = dev.telemetry.drain()
    # First the ones of before, in their order and without a time (the
    # controller's clock started again); then the new log from its start.
    old, events = events[:waiting], events[waiting:]
    assert [e.seq for e in old] == sorted(e.seq for e in old)
    assert old[0].seq > first.seq and all(e.time is None for e in old)
    assert events and events[0].seq < before[-1].seq
    assert any(
        isinstance(e.record, StateRecord) and e.record.kind == StateKind.BOOT
        for e in events
    )
    assert all(e.time is not None for e in events)
    assert dev.telemetry.lost == 0
    # From here on as always: nothing twice.
    dev.all_on()
    more = dev.telemetry.drain()
    assert more and more[0].seq > events[-1].seq


def test_log_after_a_reset_and_then_a_power_loss(
    dev: Device, ctrl: FakeController
) -> None:
    """A restart record among the events kept does not void the new times."""

    def boots(events: list[TelemetryEvent]) -> int:
        return sum(
            isinstance(e.record, StateRecord) and e.record.kind == StateKind.BOOT
            for e in events
        )

    dev.all_on()
    dev.reset()
    dev.reconnect(timeout=1)
    dev.all_on()
    stream = iter(dev.telemetry.events(duration=0.2))
    next(stream)
    stream.close()
    kept = len(dev.telemetry._backlog)
    assert boots(dev.telemetry._backlog) == 1  # the reset, not handed out yet
    assert dev.telemetry.read_block().boot_count == 1
    ctrl.power_cycle()
    dev.reconnect(timeout=1)
    assert dev.telemetry.read_block().boot_count == 0  # no reset survived
    dev.telemetry.restart()
    dev.all_on()
    events = dev.telemetry.drain()
    old, new = events[:kept], events[kept:]
    assert boots(old) == 1 and all(e.time is None for e in old)
    assert boots(new) == 1 and new[0].seq == 1
    assert all(e.time is not None for e in new)
    # In the reads that follow as well, and in a stream.
    dev.all_off()
    more = dev.telemetry.drain()
    assert more and all(e.time is not None for e in more)
    dev.all_on()
    assert all(e.time is not None for e in dev.telemetry.events(duration=0.05))


def test_timing_survives_controller_clock_wrap() -> None:
    no_uptime = SimpleNamespace(_boot_time=None)  # _accept does no I/O
    tel = Telemetry(no_uptime)  # type: ignore[arg-type]
    record = CommandRecord(seq=1, t_us=2**32 - 500_000, opcode=0, status=0, params=b"")
    block = TelemetryBlock(
        t_now_us=250_000,  # 0.75 s after the record, across the wrap
        first_seq=1,
        dropped=0,
        more=False,
        events_enabled=True,
        survived_reboot=False,
        heap_collision=False,
        synthetic=False,
        boot_count=0,
        records=(record,),
    )
    tel._accept([(block, 1000.0)])
    (event,) = tel._backlog
    assert event.time == pytest.approx(1000.0 - 0.75)


def test_records_older_than_one_clock_wrap() -> None:
    """Found on hardware: a controller up 2 h 10 min dated boot-time records
    one 71.6-minute wrap too recent."""
    ctrl = FakeController()
    ctrl._boot_time -= 7800.0  # pretend it booted 7800 s ago (> one wrap)
    with Device.open(simulate=ctrl) as dev:
        now = time.time()
        events = dev.telemetry.drain()
    boot = next(e for e in events if isinstance(e.record, StateRecord))
    assert boot.record.kind == StateKind.BOOT
    assert boot.time == pytest.approx(now - 7800.0, abs=1.0)
    newest = events[-1]
    assert newest.time == pytest.approx(now, abs=1.0)


# -- sample() ---------------------------------------------------------------


def test_sample_count_and_values(dev: Device) -> None:
    dev.show_pattern(1)
    samples = list(dev.sample(lambda: dev.frame_position, rate_hz=200, count=5))
    assert len(samples) == 5
    assert all(s.value == FramePosition(0, 16) for s in samples)
    times = [s.time for s in samples]
    assert times == sorted(times)


def test_sample_rate_and_duration(dev: Device) -> None:
    samples = list(dev.sample(dev.io.read_digital, rate_hz=50, duration=0.2))
    assert 9 <= len(samples) <= 11
    gaps = [b.time - a.time for a, b in zip(samples, samples[1:], strict=False)]
    assert sum(gaps) / len(gaps) == pytest.approx(0.02, abs=0.005)


def test_sample_skips_late_readings() -> None:
    def slow() -> int:
        time.sleep(0.025)
        return 1

    with Device.open(simulate=True) as dev:
        sampler = dev.sample(slow, rate_hz=100, duration=0.2)
        samples = list(sampler)
    assert len(samples) < 20
    assert sampler.skipped >= 10
    assert len(samples) + sampler.skipped >= 18


def test_sample_rejects_bad_rate(dev: Device) -> None:
    with pytest.raises(ValueError):
        dev.sample(dev.io.read_digital, rate_hz=0)


def test_record_numbers_go_on_after_a_reset_of_a_log_that_was_read(
    dev: Device, ctrl: FakeController
) -> None:
    """The log's numbers survive a reset, also when every record was read."""
    dev.all_on()
    dev.telemetry.configure(events=False)  # so that the reset finds it empty
    last = dev.telemetry.drain()[-1].seq
    dev.telemetry.drain()  # acknowledges what the first call read
    assert not ctrl._telemetry
    dev.reset()
    dev.reconnect(timeout=1)
    dev.all_on()
    events = dev.telemetry.drain()
    # The first record of the new run follows the last one read: none is
    # taken for one that was read before.
    first = events[0]
    assert first.seq == last + 1
    assert isinstance(first.record, StateRecord) and first.record.kind == StateKind.BOOT
    ctrl.power_cycle()
    dev.reconnect(timeout=1)
    dev.telemetry.restart()
    assert dev.telemetry.drain()[0].seq == 1
