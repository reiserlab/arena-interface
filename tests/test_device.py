"""High-level Device API, against the simulated controller."""

from __future__ import annotations

import contextlib
import dataclasses
import datetime
import struct
import threading
import time
from collections.abc import Iterator
from typing import Any

import numpy as np
import pytest

from arena_interface import (
    AnalogCalMethod,
    AnalogCalPoint,
    AnalogLogSample,
    AoMode,
    ArenaState,
    Capability,
    CommandError,
    Device,
    DeviceDisconnected,
    DeviceError,
    DeviceNotFound,
    DeviceTimeout,
    Dio34Mode,
    DioEdge,
    DioRole,
    ErrorCode,
    Feature,
    FirmwareFlag,
    FirmwareRecord,
    OperatingMode,
    PanelDisplayMode,
    PanelInventory,
    PanelScan,
    PanelStatus,
    Pattern,
    PortInfo,
    ProtocolError,
    StateRecord,
    TelemetryEvent,
    TrialMode,
    UnsupportedCommand,
    testing,
)
from arena_interface import device as device_module
from arena_interface import messages as m
from arena_interface._crc import crc16_ccitt_false
from arena_interface.device import IO
from arena_interface.protocol import (
    GrayLevel,
    Opcode,
    PanelScanMode,
    PanelWriteResult,
    PdState,
    stream_frame_size,
)
from arena_interface.testing import FakeController, FakePort, make_test_pattern
from arena_interface.transport import Transport


@pytest.fixture
def ctrl() -> FakeController:
    return FakeController()


@pytest.fixture
def dev(ctrl: FakeController) -> Iterator[Device]:
    dev = Device.open(simulate=ctrl)
    yield dev
    dev.close()


# -- connecting -------------------------------------------------------------


def test_open_reads_identity(dev: Device) -> None:
    assert dev.is_open
    assert dev.port_name == "fake://arena"
    assert dev.arena_shape == (2, 10)
    assert dev.panel_count == 20
    assert dev.info.mac == "04:E9:E5:00:00:01"
    assert dev.firmware_version == "fake0001 2x10 2026-01-01 simulated"
    assert dev.supports(Capability.IO_EXT)
    assert dev.supports(FirmwareFlag.TELEMETRY)
    assert dev.simulator is not None


def test_context_manager_sends_all_off(ctrl: FakeController) -> None:
    with Device.open(simulate=ctrl) as dev:
        dev.all_on()
    assert ctrl.state is ArenaState.ALL_OFF
    assert ctrl.received[-1] == bytes([0x01, 0x00])
    assert not dev.is_open


def test_all_off_on_close_can_be_disabled(ctrl: FakeController) -> None:
    with Device.open(simulate=ctrl, all_off_on_close=False) as dev:
        dev.all_on()
    assert ctrl.state is ArenaState.ALL_ON


def test_close_after_unplug_does_not_raise(dev: Device, ctrl: FakeController) -> None:
    ctrl.unplug()
    dev.close()
    dev.close()
    assert not dev.is_open


class _OwnPort:
    """A port object of the caller: not a FakePort, not a serial port."""

    def __init__(self, ctrl: FakeController) -> None:
        self._inner = FakePort(ctrl)
        self.closed = False

    @property
    def timeout(self) -> float | None:
        return self._inner.timeout

    @timeout.setter
    def timeout(self, value: float | None) -> None:
        self._inner.timeout = value

    @property
    def in_waiting(self) -> int:
        return self._inner.in_waiting

    def read(self, size: int = 1) -> bytes:
        return self._inner.read(size)

    def write(self, data: bytes, /) -> int:
        return self._inner.write(data)

    def reset_input_buffer(self) -> None:
        self._inner.reset_input_buffer()

    def close(self) -> None:
        self.closed = True
        self._inner.close()


def _sent(events: list[tuple[str, bytes]]) -> list[int]:
    """Opcodes of the requests in a trace."""
    return [data[1] for kind, data in events if kind == "tx"]


def test_device_on_a_port_object_of_the_caller(ctrl: FakeController) -> None:
    events: list[tuple[str, bytes]] = []
    port = _OwnPort(ctrl)
    link = Transport(port, name="sim", trace=lambda k, d: events.append((k, d)))
    with Device(link, all_off_on_close=False) as dev:
        assert dev.port_name == "sim"
        assert dev.arena_shape == (2, 10)
        # Opening only reads: controller info, version record, health record.
        assert _sent(events) == [0xC2, 0xCB, 0xCA]
        dev.all_on()
        assert dev.frame_position.frame_count == 0
    assert _sent(events) == [0xC2, 0xCB, 0xCA, 0xFF, 0x72]  # nothing at close
    assert ctrl.state is ArenaState.ALL_ON
    assert port.closed
    # Every request and every reply, in order, as whole frames.
    assert [kind for kind, _ in events] == ["tx", "rx"] * 5
    assert all(d[0] == len(d) - 1 for _, d in events)


def test_open_with_trace_and_default_close(ctrl: FakeController) -> None:
    events: list[tuple[str, bytes]] = []
    with Device.open(simulate=ctrl, trace=lambda k, d: events.append((k, d))):
        pass
    assert _sent(events) == [0xC2, 0xCB, 0xCA, 0x00]  # ALL_OFF unless switched off


def test_trace_is_kept_over_a_reconnect(ctrl: FakeController) -> None:
    events: list[tuple[str, bytes]] = []
    with Device.open(
        simulate=ctrl, all_off_on_close=False, trace=lambda k, d: events.append((k, d))
    ) as dev:
        dev.reset()
        events.clear()
        dev.reconnect()
        assert _sent(events)[:3] == [0xC2, 0xCB, 0xCA]


def test_send_raw_returns_a_refusal_as_it_is(dev: Device, ctrl: FakeController) -> None:
    reply = dev.send_raw(bytes([0x02, 0x16, 0x00]))  # SET_REFRESH_RATE, one byte short
    assert (reply.status, reply.opcode) == (1, 0x16)
    assert reply.text == "Expected [03 16 hz_lo hz_hi]"
    assert reply.frame == bytes([2 + len(reply.payload), 1, 0x16]) + reply.payload
    assert ctrl.received[-1] == bytes([0x02, 0x16, 0x00])
    ok = dev.send_raw(m.get_refresh_rate().frame)
    assert ok.ok and int.from_bytes(ok.payload, "little") == dev.refresh_rate


def test_send_raw_is_not_gated(ctrl: FakeController) -> None:
    ctrl.features &= ~Feature.MODES
    with Device.open(simulate=ctrl) as dev:
        with pytest.raises(UnsupportedCommand):
            _ = dev.operating_mode
        reply = dev.send_raw(m.get_operating_mode().frame)
        assert reply.status == ErrorCode.UNKNOWN_CMD
        assert ctrl.state is ArenaState.ERROR_DISPLAY  # the price of not checking


def test_send_raw_takes_a_stream_frame(dev: Device, ctrl: FakeController) -> None:
    frame = m.stream_frame(bytes(stream_frame_size(20, GrayLevel.GS2))).frame
    assert dev.send_raw(frame).opcode == 0x32
    # The size is right for the frame, wrong for the arena: the controller's call.
    reply = dev.send_raw(bytes([0x32, 0x04, 0x00, 1, 2, 3, 4]))
    assert (reply.status, reply.opcode) == (1, 0x32)


@pytest.mark.parametrize(
    ("frame", "why"),
    [
        (b"", "at least two bytes"),
        (b"\x01", "at least two bytes"),
        (bytes([0x03, 0xAA, 0x01]), "length byte says 3 bytes follow, 2 do"),
        (bytes([0x01, 0x30, 0x00]), "length byte says 1 bytes follow, 2 do"),
        (bytes([0x32, 0x04, 0x00, 1, 2]), "stream frame says 4 payload bytes, has 2"),
        (bytes([0x85, 0x01, 0x00]) + bytes(8), "not a length"),
        (bytes([0x83, 0x01, 0x00, 0x01, 0x41]), "not a length"),
        (bytes([0x03, 0x84, 0x01, 0x00]), "raw bytes after the reply"),
        (bytes([0x01, 0x8A]), "raw bytes after the reply"),
    ],
)
def test_send_raw_refuses_what_would_put_the_link_out_of_step(
    dev: Device, ctrl: FakeController, frame: bytes, why: str
) -> None:
    """One whole command with one reply, or nothing is sent."""
    before = len(ctrl.received)
    with pytest.raises(ValueError, match=why):
        dev.send_raw(frame)
    assert len(ctrl.received) == before
    assert dev.refresh_rate == 400  # still in step


def test_send_raw_refuses_a_stream_frame_the_buffer_may_not_hold(
    dev: Device, ctrl: FakeController
) -> None:
    """The controller throws such a frame away and reads its payload as commands."""
    largest = stream_frame_size(20, GrayLevel.GS16)
    payload = bytes([0x01, 0xFF]) * 2048  # 4096 bytes of ALL_ON
    assert len(payload) > largest
    before = len(ctrl.received)
    with pytest.raises(ValueError, match="larger than a frame of this arena"):
        dev.send_raw(bytes([0x32]) + len(payload).to_bytes(2, "little") + payload)
    assert len(ctrl.received) == before
    assert ctrl.state is not ArenaState.ALL_ON
    # The largest real frame goes through.
    frame = bytes([0x32]) + largest.to_bytes(2, "little") + bytes(largest)
    assert dev.send_raw(frame).opcode == 0x32


def test_close_says_when_all_off_was_not_confirmed(
    ctrl: FakeController, caplog: pytest.LogCaptureFixture
) -> None:
    dev = Device.open(simulate=ctrl)
    dev.all_on()
    ctrl.muted = True
    with caplog.at_level("WARNING", logger="arena_interface.device"):
        dev.close()
    assert "display may still be on" in caplog.text
    assert not dev.is_open


def test_close_sends_all_off_to_a_controller_that_does_not_answer(
    ctrl: FakeController,
    caplog: pytest.LogCaptureFixture,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Replies do not arrive, commands do: the display is not left on."""
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.2)
    dev = Device.open(simulate=ctrl)
    dev.all_on()
    ctrl.muted = True
    with pytest.raises(DeviceTimeout):
        dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
    # The marker request that follows the timeout is not answered either.
    with pytest.raises(DeviceTimeout, match="does not answer"):
        dev.all_on(1)
    assert ctrl.received[-1] == m.get_firmware_version().frame  # held back
    with caplog.at_level("WARNING", logger="arena_interface.device"):
        dev.close()
    assert "display may still be on" in caplog.text
    assert ctrl.received[-1] == m.all_off().frame
    assert ctrl.state is ArenaState.ALL_OFF
    assert not dev.is_open


def test_stop_is_sent_to_a_controller_that_does_not_answer(
    ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A stop is not held back for good: the outputs must not stay on."""
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.2)
    monkeypatch.setattr("arena_interface.device.CLOSE_TIMEOUT", 0.1)
    with Device.open(simulate=ctrl) as dev:
        dev.all_on()
        ctrl.muted = True
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
        with pytest.raises(DeviceTimeout, match="sent all the same"):
            dev.stop()
        assert ctrl.received[-2:] == [
            m.get_firmware_version().frame,
            m.stop_display().frame,
        ]
        assert ctrl.state is ArenaState.ALL_OFF
        # A timeout of the stop itself is not one of these: nothing twice.
        ctrl.muted = False
        assert dev.refresh_rate == 400
        dev.all_on()
        ctrl.muted = True
        sent = len(ctrl.received)
        with pytest.raises(DeviceTimeout, match="no response"):
            dev.send_raw(m.stop_display().frame, timeout=0.05)
        assert len(ctrl.received) == sent + 1
        # The device goes on once the replies arrive again, and the reply
        # to the next stop is its own.
        ctrl.muted = False
        dev.all_on()
        dev.stop()
        assert ctrl.state is ArenaState.ALL_OFF
        assert not dev._transport.marker_unanswered


def test_stop_is_not_confirmed_by_the_reply_to_an_earlier_stop(
    ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Replies carry no request number: this one may be the earlier stop's."""
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.2)
    with Device.open(simulate=ctrl) as dev:
        dev.all_on()
        ctrl.response_delay = 1.0  # every reply comes a second late
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.stop_display().frame, timeout=0.05)
        sent = len(ctrl.received)
        # The marker is not answered in time; the stop goes out all the
        # same, and the reply that comes within its time is the first one's.
        with pytest.raises(DeviceTimeout, match="may be the one to an earlier stop"):
            dev.stop()
        assert ctrl.received[sent:] == [
            m.get_firmware_version().frame,
            m.stop_display().frame,
        ]
        # Asked again while the marker is still without its answer: sent at
        # once, with no further wait for that answer.
        start = time.monotonic()
        with pytest.raises(DeviceTimeout, match="sent all the same"):
            dev.stop()
        assert time.monotonic() - start < 0.9
        assert ctrl.received[sent + 2 :] == [m.stop_display().frame]
        ctrl.response_delay = 0.0
        time.sleep(1.1)  # the late replies come in, in their order
        assert dev.refresh_rate == 400
        dev.stop()  # confirmed again
        assert not dev._transport.marker_unanswered


def test_device_goes_on_after_a_controller_that_was_away(
    ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The first marker went unanswered; the second one is the proof."""
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.2)
    with Device.open(simulate=ctrl) as dev:
        dev.all_on()
        ctrl.muted = True
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
        with pytest.raises(DeviceTimeout, match="does not answer"):
            dev.all_on(1)
        assert ctrl.state is ArenaState.ALL_ON
        ctrl.muted = False
        sent = len(ctrl.received)
        dev.all_off()  # without a reconnect
        assert ctrl.received[sent] == m.get_health().frame  # the second marker
        assert ctrl.state is ArenaState.ALL_OFF
        assert not dev._transport.marker_unanswered


def test_marker_requests_of_a_device(ctrl: FakeController) -> None:
    """The requests that prove the line clear after a timeout."""
    with Device.open(simulate=ctrl) as dev:
        # Two of the reads that leave an LED scan running.
        assert dev._transport.marker == m.get_firmware_version().frame
        assert dev._transport.marker_alt == m.get_health().frame
    old = FakeController(capabilities=ctrl.capabilities & ~Capability.HEALTH)
    with Device.open(simulate=old) as dev:
        # The one read that every build has.
        assert dev._transport.marker == m.get_controller_info().frame
        assert dev._transport.marker_alt is None
    # A transport built by hand gets them too.
    with Device(Transport(FakePort(ctrl))) as dev:
        assert dev._transport.marker == m.get_firmware_version().frame
        assert dev._transport.marker_alt == m.get_health().frame


def test_failed_download_closes_and_close_sends_nothing(ctrl: FakeController) -> None:
    """After a download that stalls, file bytes may follow: nothing more is sent."""
    dev = Device.open(simulate=ctrl)
    dev.all_on()
    ctrl.muted = True  # the header never comes
    with pytest.raises(DeviceTimeout, match="closed"):
        dev._bulk_read(dataclasses.replace(m.get_sd_archive(), timeout=0.05))
    ctrl.muted = False
    assert not dev.is_open
    before = len(ctrl.received)
    dev.close()
    assert len(ctrl.received) == before
    dev.reconnect()
    assert dev.refresh_rate == 400


def test_failed_open_does_not_blank_the_display(
    ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    with Device.open(simulate=ctrl, all_off_on_close=False) as first:
        first.all_on()

    def broken(_self: object) -> list[str]:
        raise CommandError(0x80, 2, "card not readable")

    monkeypatch.setattr(device_module.PatternLibrary, "_read_names", broken)
    with pytest.raises(CommandError):
        Device.open(simulate=ctrl, cache_patterns=True)
    assert ctrl.state is ArenaState.ALL_ON
    assert ctrl.received[-1] != bytes([0x01, 0x00])


def test_send_raw_on_a_closed_device(dev: Device) -> None:
    dev.close()
    with pytest.raises(DeviceDisconnected):
        dev.send_raw(bytes([0x01, 0x30]))


def test_frame_index_is_still_checked_after_a_raw_command(
    dev: Device, ctrl: FakeController
) -> None:
    dev.show_pattern(1)
    count = dev.frame_position.frame_count
    assert dev.send_raw(m.get_refresh_rate().frame).ok
    with pytest.raises(ValueError, match="frame index"):
        dev.show_frame(count)  # would end the display on the controller
    assert ctrl.state is not ArenaState.ERROR_DISPLAY
    dev.show_frame(count - 1)
    # A pattern loaded by a raw command is the one the check uses.
    assert dev.send_raw(m.set_pattern_id(2).frame).ok
    other = dev.frame_position.frame_count
    with pytest.raises(ValueError, match="frame index"):
        dev.show_frame(other)


def test_lost_reply_does_not_shift_later_replies(ctrl: FakeController) -> None:
    """A reply that comes too late is dropped, not taken for the next one."""
    events: list[tuple[str, bytes]] = []
    with Device.open(simulate=ctrl, trace=lambda k, d: events.append((k, d))) as dev:
        before = dev.refresh_rate
        assert before != 250
        ctrl.response_delay = 0.15
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
        ctrl.response_delay = 0.0
        dev.refresh_rate = 250  # set while the old reply is still on its way
        assert dev.refresh_rate == 250
        late = bytes([0x04, 0x00, 0x17]) + before.to_bytes(2, "little")
        assert b"".join(data for kind, data in events if kind == "drop") == late


def test_reply_later_than_the_quiet_time_keeps_its_place_in_line(
    ctrl: FakeController,
) -> None:
    """The simulated port hands out bytes in the order they were sent."""
    with Device.open(simulate=ctrl) as dev:
        before = dev.refresh_rate
        ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
        ctrl.response_delay = 0.0
        # Another command: its reply comes after the late one, which is skipped.
        assert dev.frame_position.frame_count == 0
        assert dev.refresh_rate == before


def test_late_reply_to_a_write_is_not_taken_for_the_next_one() -> None:
    """Commands whose replies look alike: each gets its own after a timeout."""
    plain = FakeController()
    ctrl = FakeController(
        rows=4,
        cols=10,
        capabilities=plain.capabilities | Capability.AI_CAL,
        features=plain.features | Feature.POWER_INPUT,
    )

    def lost(dev: Device, request: m.Request) -> None:
        """The controller carries the request out; its reply comes 0.6 s late."""
        ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
        with pytest.raises(DeviceTimeout):
            dev.send_raw(request.frame, timeout=0.05)
        ctrl.response_delay = 0.0

    with Device.open(simulate=ctrl) as dev:
        # The record of a discard (of the other input) is not the answer to
        # a commit: that record would show the points as still held.
        ctrl.analog_in = (-4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
        ctrl.analog_in = (4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        lost(dev, m.discard_analog_cal(2))
        stored = dev.io.commit_analog_calibration(1, unix_time=1).channels[0]
        assert (stored.mv_a, stored.mv_b, stored.unix_time) == (-4500, 4500, 1)
        assert ctrl.received[-2] == m.get_firmware_version().frame  # the marker
        # Two rows stored; the reply to the erase says four.
        lost(dev, m.set_active_rows(2))
        assert dev.clear_active_rows().rows == 4
        assert dev.arena_shape == (4, 10)
        # The status after a request is not the answer to a stop that is refused.
        lost(dev, m.request_power_source(1, 2000))
        with pytest.raises(CommandError, match="add A5 to force"):
            dev.diagnostics.stop_power_delivery()


@pytest.mark.parametrize("read", ["reply_counts", "tail_record"])
def test_one_panel_reply_for_another_panel_is_refused(read: str) -> None:
    """A late reply of the same kind names another panel: not taken for this one.

    The check of the reply by itself, without the transport's marker request.
    """
    ctrl = FakeController()
    build = {"reply_counts": m.get_panel_reply_stats, "tail_record": m.get_panel_tail}
    with Device.open(simulate=ctrl) as dev:
        dev._transport.marker = dev._transport.marker_alt = None
        ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
        with pytest.raises(DeviceTimeout):
            dev.send_raw(build[read](1).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        with pytest.raises(ProtocolError, match="asked for panel 2, got panel 1"):
            getattr(dev.panels, read)(2)
        # The reply for panel 2 was dropped: the next request gets its own.
        assert getattr(dev.panels, read)(3).panel == 3


def test_resync_waits_for_a_slow_reply(ctrl: FakeController) -> None:
    with Device.open(simulate=ctrl) as dev:
        ctrl.response_delay = 0.5
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
        ctrl.response_delay = 0.0
        assert dev.resync(quiet=0.7) is True
        dev.refresh_rate = 250
        assert dev.refresh_rate == 250


def test_old_firmware_without_build_info() -> None:
    ctrl = FakeController(capabilities=Capability.G6_MODE)
    with Device.open(simulate=ctrl) as dev:
        assert dev.firmware is None
        assert dev.arena_shape is None
        assert dev.firmware_version.startswith("unknown")
    with Device.open(simulate=ctrl, arena_shape=(2, 10)) as dev:
        assert dev.panel_count == 20


def test_non_g6_device_is_rejected() -> None:
    with pytest.raises(ProtocolError):
        Device.open(simulate=FakeController(capabilities=Capability(0)))


# -- auto-detect ------------------------------------------------------------


def _port(name: str) -> PortInfo:
    return PortInfo(name, "Teensyduino Serial", 0x16C0, 0x0483, None)


@pytest.fixture
def fake_ports(monkeypatch: pytest.MonkeyPatch) -> dict[str, FakeController | None]:
    """Map port names to controllers (None = a silent non-controller Teensy)."""
    ports: dict[str, FakeController | None] = {}

    def fake_find_ports() -> list[PortInfo]:
        return [_port(n) for n in sorted(ports)]

    def fake_open(cls: type[Transport], name: str, **_: object) -> Transport:
        if name not in ports:
            raise DeviceNotFound(f"cannot open {name}")
        target = ports[name]
        if target is None:
            target = FakeController()
            target.muted = True
        return Transport(FakePort(target), name=name)

    monkeypatch.setattr(device_module, "find_ports", fake_find_ports)
    monkeypatch.setattr(Transport, "open", classmethod(fake_open))
    return ports


def test_detect_none(fake_ports: dict[str, FakeController | None]) -> None:
    with pytest.raises(DeviceNotFound, match="no G6 arena controller"):
        Device.open()


def test_detect_single(fake_ports: dict[str, FakeController | None]) -> None:
    fake_ports["/dev/ttyACM0"] = FakeController()
    with Device.open() as dev:
        assert dev.port_name == "/dev/ttyACM0"


def test_detect_probes_to_find_controller(
    fake_ports: dict[str, FakeController | None],
) -> None:
    fake_ports["/dev/ttyACM0"] = None  # some other Teensy
    fake_ports["/dev/ttyACM1"] = FakeController()
    with Device.open() as dev:
        assert dev.port_name == "/dev/ttyACM1"


def test_detect_without_probe_is_ambiguous(
    fake_ports: dict[str, FakeController | None],
) -> None:
    fake_ports["/dev/ttyACM0"] = None
    fake_ports["/dev/ttyACM1"] = FakeController()
    with pytest.raises(DeviceNotFound, match="several candidate ports"):
        Device.open(probe=False)


def test_detect_two_controllers(fake_ports: dict[str, FakeController | None]) -> None:
    fake_ports["/dev/ttyACM0"] = FakeController()
    fake_ports["/dev/ttyACM1"] = FakeController()
    with pytest.raises(DeviceNotFound, match="several controllers"):
        Device.open()


def test_explicit_port_skips_detection(
    fake_ports: dict[str, FakeController | None],
) -> None:
    fake_ports["/dev/ttyACM0"] = None  # would be probed if detection ran
    fake_ports["/dev/ttyACM1"] = FakeController()
    with Device.open("/dev/ttyACM1") as dev:
        assert dev.port_name == "/dev/ttyACM1"


# -- gating -----------------------------------------------------------------


def test_unsupported_command_is_not_sent() -> None:
    ctrl = FakeController(
        capabilities=Capability.G6_MODE | Capability.HEALTH,
        firmware_flags=FirmwareFlag(0),
    )
    with Device.open(simulate=ctrl) as dev:
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="TELEMETRY"):
            dev.telemetry.read_block()
        with pytest.raises(UnsupportedCommand, match="IO_EXT"):
            dev.io.read_analog_in()
        assert len(ctrl.received) == sent
        assert ctrl.state is ArenaState.ALL_OFF  # no error glyph


def test_feature_bits_gate_commands() -> None:
    ctrl = FakeController(features=Feature.PANEL_INVENTORY | Feature.RANGE)
    request = m.Request(
        m.Opcode.GET_CONTROLLER_INFO, b"\x01\xc2", requires=Feature.PANEL_RAW
    )
    with Device.open(simulate=ctrl) as dev:
        assert dev.features == Feature.PANEL_INVENTORY | Feature.RANGE
        assert dev.supports(Feature.RANGE)
        assert not dev.supports(Feature.PANEL_RAW)
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="feature PANEL_RAW"):
            dev._send(request)
        assert len(ctrl.received) == sent


def test_active_rows_needs_the_newer_version_record() -> None:
    with Device.open(simulate=FakeController(build_rows=4)) as dev:
        rows = dev.active_rows()
        assert (rows.rows, rows.build_rows, rows.stored) == (2, 4, True)
        assert dev.arena_shape == (2, 10)
    old = FakeController(firmware_record=1)
    with Device.open(simulate=old) as dev:
        assert not dev.supports(FirmwareRecord(2))
        sent = len(old.received)
        with pytest.raises(UnsupportedCommand, match="version 2 of the firmware"):
            dev.active_rows()
        assert len(old.received) == sent
    # Firmware that cannot report its version at all has no such command either.
    oldest = FakeController(capabilities=Capability.G6_MODE)
    dev = Device.open(simulate=oldest, arena_shape=(2, 10))
    with dev, pytest.raises(UnsupportedCommand):
        dev.active_rows()


def test_set_active_rows() -> None:
    ctrl = FakeController(rows=4, cols=10)
    with Device.open(simulate=ctrl) as dev:
        assert dev.arena_shape == (4, 10) and dev.panel_count == 40
        assert dev.firmware is not None and dev.firmware.raw[1] == 4
        rows = dev.set_active_rows(2)
        assert (rows.rows, rows.build_rows, rows.stored) == (2, 4, True)
        # The shape this object reports follows, without a new connection.
        assert dev.arena_shape == (2, 10) and dev.panel_count == 20
        assert "2x10" in dev.firmware_version
        # The record is no longer the reply as it came: it keeps no bytes
        # that say four rows.
        assert dev.firmware.rows == 2 and dev.firmware.raw == b""
        assert dev.panels.inventory().present == ()  # scan again
        dev.all_on()
        with pytest.raises(CommandError, match="Stop display") as running:
            dev.set_active_rows(4)
        assert running.value.status == ErrorCode.DISPLAY_ACTIVE
        assert dev.arena_shape == (2, 10)
        dev.all_off()
        with pytest.raises(CommandError, match="out of range for this build"):
            dev.set_active_rows(5)
        sent = len(ctrl.received)
        for rows_arg in (0, -1, 256):
            with pytest.raises(ValueError, match="rows"):
                dev.set_active_rows(rows_arg)
        for rows_arg in (2.0, None, True):
            with pytest.raises(TypeError, match="rows"):
                dev.set_active_rows(rows_arg)  # type: ignore[arg-type]
        assert len(ctrl.received) == sent
        cleared = dev.clear_active_rows()
        assert (cleared.rows, cleared.stored) == (4, False)
        assert dev.arena_shape == (4, 10)
    with Device.open(simulate=ctrl) as dev:
        assert dev.arena_shape == (4, 10)
    # A reply that did not come: reading the setting repairs the shape.
    with Device.open(simulate=ctrl) as dev:
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.set_active_rows(2).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        # The shape is read from the controller before it is used again.
        sent = len(ctrl.received)
        assert dev.arena_shape == (2, 10) and dev.panel_count == 20
        assert ctrl.received[sent:] == [
            m.get_firmware_version().frame,  # the marker after the timeout
            m.get_active_rows().frame,
        ]
        assert dev.active_rows().rows == 2
        # The reply of an earlier request is not taken for this one's. Here
        # without what keeps it out: the transport's marker request, and
        # the read of the rows that follows a change with no reply.
        dev._transport.marker = dev._transport.marker_alt = None
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.set_active_rows(4).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        dev._rows_stale = False
        with pytest.raises(ProtocolError, match="asked for 3, the reply says 4"):
            dev.set_active_rows(3)
        assert dev.arena_shape == (3, 10)  # read again after the mismatch
        assert dev.active_rows().rows == 3
        dev.clear_active_rows()
    # A reply that did not come, then a change that is refused: the shape is
    # the one the controller drives, not the one of before.
    with Device.open(simulate=ctrl) as dev:
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.set_active_rows(2).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        with pytest.raises(CommandError, match="out of range for this build"):
            dev.set_active_rows(5)
        assert dev.arena_shape == (2, 10)
        dev.clear_active_rows()
    # The method's own reply does not come: the shape counts as not known.
    with Device.open(simulate=ctrl) as dev:
        dev.set_active_rows(2)
        ctrl.response_delay = 1.2  # later than the method waits
        with pytest.raises(DeviceTimeout):
            dev.clear_active_rows()
        ctrl.response_delay = 0.0
        assert dev.firmware is not None and dev.firmware.rows == 2  # as before
        assert dev.arena_shape == (4, 10)  # read from the controller
        assert dev.firmware.rows == 4
    old = FakeController(firmware_record=1)
    with Device.open(simulate=old) as dev:
        sent = len(old.received)
        for call in (lambda: dev.set_active_rows(2), dev.clear_active_rows):
            with pytest.raises(UnsupportedCommand, match="version 2 of the firmware"):
                call()
        assert len(old.received) == sent


def test_changing_the_rows_closes_the_pattern() -> None:
    """The controller still reports the frame count of the closed pattern."""
    ctrl = FakeController(rows=4, cols=10)
    ctrl.files["four.pat"] = make_test_pattern(4, 10, 5)
    with Device.open(simulate=ctrl) as dev:
        dev.patterns.refresh()
        dev.show_pattern("four")
        dev.all_off()
        assert dev.frame_position.frame_count == 5
        # A refusal changes nothing: the pattern is still open.
        with pytest.raises(CommandError, match="out of range for this build"):
            dev.set_active_rows(5)
        dev.play_frames([0, 1], fps=100)
        dev.all_off()
        dev.set_active_rows(2)
        assert dev.frame_position.frame_count == 5  # the firmware's number
        sent = len(ctrl.received)
        with pytest.raises(ValueError, match="no pattern is loaded"):
            dev.play_frames([0, 1], fps=100)
        assert len(ctrl.received) == sent  # no frame position was sent
        assert ctrl.state is ArenaState.ALL_OFF
        # One frame is refused here as well (the controller would show its
        # error pattern), also after a raw command made this object ask
        # the controller again.
        with pytest.raises(ValueError, match="no pattern is loaded"):
            dev.show_frame(0)
        assert len(ctrl.received) == sent
        dev.send_raw(m.get_refresh_rate().frame)
        sent = len(ctrl.received)
        with pytest.raises(ValueError, match="no pattern is loaded"):
            dev.show_frame(0)
        assert ctrl.received[sent:] == [m.get_health().frame]
        with pytest.raises(ValueError, match="no pattern is loaded"):
            dev.play_frames([0, 1], fps=100)
    # A pattern opened after a row change whose reply did not come stays
    # open: the rows are read before the pattern is opened, not after.
    ctrl = FakeController(rows=4, cols=10)
    ctrl.files["two.pat"] = make_test_pattern(2, 10, 5)
    with Device.open(simulate=ctrl) as dev:
        dev.patterns.refresh()
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.set_active_rows(2).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        dev.show_pattern("two")
        dev.all_off()
        assert dev.arena_shape == (2, 10)
        dev.play_frames([0, 1], fps=100)
        dev.all_off()


def test_raw_row_change_that_changes_nothing() -> None:
    """Refused, or not known to the firmware: nothing is read again for it."""
    ctrl = FakeController(rows=4, cols=10)
    ctrl.files["four.pat"] = make_test_pattern(4, 10, 5)
    with Device.open(simulate=ctrl) as dev:
        dev.patterns.refresh()
        dev.show_pattern("four")
        dev.all_off()
        reply = dev.send_raw(bytes([0x02, Opcode.SET_ACTIVE_ROWS, 9]))
        assert not reply.ok and "out of range" in reply.text
        sent = len(ctrl.received)
        dev.show_frame(1)  # the pattern is still open, and counted as open
        assert ctrl.received[sent:] == [m.set_frame_position(1).frame]
        assert dev.arena_shape == (4, 10)
        assert len(ctrl.received) == sent + 1
    old = FakeController(firmware_record=1)
    with Device.open(simulate=old) as dev:
        dev.send_raw(m.set_active_rows(2).frame)
        sent = len(old.received)
        dev.all_off()
        assert dev.refresh_rate == 400
        assert old.received[sent:] == [
            m.all_off().frame,
            m.get_refresh_rate().frame,
        ]
        # However the question came up: such firmware has one answer only.
        dev._rows_stale = True
        assert dev.refresh_rate == 400
        assert not dev._rows_stale
        assert len(old.received) == sent + 3


def test_stop_does_not_wait_for_the_rows() -> None:
    """Switching the arena off depends on neither the rows nor the pattern."""
    ctrl = FakeController(rows=4, cols=10)
    with Device.open(simulate=ctrl) as dev:
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.set_active_rows(2).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        sent = len(ctrl.received)
        dev.stop()
        dev.all_off()
        assert m.get_active_rows().frame not in ctrl.received[sent:]
        assert ctrl.received[-2:] == [m.stop_display().frame, m.all_off().frame]
        assert dev.arena_shape == (2, 10)  # read now
        assert ctrl.received[-1] == m.get_active_rows().frame


def test_power_delivery() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES | Feature.POWER_INPUT)
    with Device.open(simulate=ctrl) as dev:
        # The reply is the status of the moment: asked for, and the contract
        # made before is still the one in force.
        asked = dev.diagnostics.request_power_source(1, 2000)
        assert asked.pd_state is PdState.REQUESTED and not asked.contract
        assert asked.contract_ma == 3000
        with pytest.raises(CommandError, match="negotiation in progress"):
            dev.diagnostics.request_power_source(1, 1000)
        power = dev.diagnostics.power_input()
        assert power.contract and power.contract_ma == 2000
        with pytest.raises(CommandError, match="add A5 to force"):
            dev.diagnostics.stop_power_delivery()
        assert not dev.diagnostics.stop_power_delivery(force=True).pd_on
        started = dev.diagnostics.start_power_delivery()
        assert started.pd_state is PdState.WAITING_FOR_SOURCE
        assert not started.contract and not started.sources_received
        assert dev.diagnostics.power_input().contract_ma == 3000
        # The status in the reply to a hard reset is the one before it.
        assert dev.diagnostics.power_hard_reset().contract
        again = dev.diagnostics.power_input()
        assert again.contract and again.contract_ma == 3000
        sent = len(ctrl.received)
        with pytest.raises(ValueError, match="100..5000"):
            dev.diagnostics.start_power_delivery(6000)
        assert len(ctrl.received) == sent
    plain = FakeController()  # a board without the USB-C power input
    with Device.open(simulate=plain) as dev:
        sent = len(plain.received)
        for call in (
            dev.diagnostics.start_power_delivery,
            dev.diagnostics.stop_power_delivery,
            lambda: dev.diagnostics.request_power_source(1, 500),
            dev.diagnostics.power_hard_reset,
        ):
            with pytest.raises(UnsupportedCommand, match="POWER_INPUT"):
                call()
        assert len(plain.received) == sent


def test_power_source_that_refuses_or_does_not_answer() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES | Feature.POWER_INPUT)
    with Device.open(simulate=ctrl) as dev:
        ctrl.pd_source = "rejects"
        dev.diagnostics.request_power_source(1, 1000)
        refused = dev.diagnostics.power_input()
        assert refused.pd_state is PdState.REJECTED and not refused.contract
        assert refused.contract_ma == 3000  # the contract made before stays
        ctrl.pd_source = "silent"
        dev.diagnostics.request_power_source(1, 1000)  # a new try is allowed
        assert dev.diagnostics.power_input().pd_state is PdState.NO_ANSWER
        dev.diagnostics.power_hard_reset()
        silent = dev.diagnostics.power_input()
        assert silent.pd_state is PdState.NO_ANSWER and silent.pd_on
        assert silent.contract_ma == 0 and not silent.sources_received
        # The source sent no offers after the reset: no session to break.
        assert not dev.diagnostics.stop_power_delivery().pd_on
    # The controller restarts with the hard reset: no reply, a new connection.
    with Device.open(simulate=ctrl) as dev:
        ctrl.pd_source = "accepts"
        dev.diagnostics.start_power_delivery()
        ctrl.muted = True
        with pytest.raises(DeviceTimeout):
            dev.diagnostics.power_hard_reset()
        ctrl.power_cycle()
        ctrl.muted = False
        with pytest.raises(DeviceDisconnected):
            dev.diagnostics.power_input()
        dev.reconnect(timeout=1)
        assert dev.diagnostics.power_input().contract


def test_metronome_and_power_input() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES | Feature.POWER_INPUT)
    with Device.open(simulate=ctrl) as dev:
        assert dev.diagnostics.metronome().metronome_hz == 8000
        assert dev.diagnostics.power_input().contract_mv == 5000
        load = dev.diagnostics.health().load
        assert load is not None and load.windows == 0  # the first second
    plain = FakeController()  # a board without the USB-C power input
    with Device.open(simulate=plain) as dev:
        sent = len(plain.received)
        with pytest.raises(UnsupportedCommand, match="POWER_INPUT"):
            dev.diagnostics.power_input()
        assert len(plain.received) == sent
    older = FakeController(features=Feature.RANGE)
    dev = Device.open(simulate=older)
    with dev, pytest.raises(UnsupportedCommand, match="MODES"):
        dev.diagnostics.metronome()


def _info_reply(ctrl: FakeController) -> bytes:
    """The payload of the controller's GET_CONTROLLER_INFO reply."""
    reply = ctrl._binary(0xC2, b"")
    assert reply[0] == len(reply) - 1 and reply[1] == 0 and reply[2] == 0xC2
    return reply[3:]


def test_firmware_without_feature_list_supports_no_feature() -> None:
    ctrl = FakeController(features=None)
    assert len(_info_reply(ctrl)) == 8  # version, capability, MAC
    with Device.open(simulate=ctrl) as dev:
        assert dev.info.mac == "04:E9:E5:00:00:01"
        assert dev.features == Feature(0)
        assert not dev.supports(Feature.RANGE)


def test_firmware_without_mac_connects() -> None:
    ctrl = FakeController(mac=b"", features=Feature.RANGE)
    assert len(_info_reply(ctrl)) == 2  # the feature list follows the MAC
    with Device.open(simulate=ctrl) as dev:
        assert dev.info.mac is None
        assert dev.features == Feature(0)


def test_feature_list_reaches_the_device() -> None:
    ctrl = FakeController(features=Feature.QWIIC | Feature.PANEL_RAW)
    assert _info_reply(ctrl)[8:] == bytes([4, 0x02, 0x00, 0x08, 0x00])
    with Device.open(simulate=ctrl) as dev:
        assert dev.features == Feature.QWIIC | Feature.PANEL_RAW
    # A list longer than four bytes, from firmware newer than this library.
    wide = FakeController(features=Feature(1 << 33) | Feature.RANGE)
    assert _info_reply(wide)[8:] == bytes([5, 0x00, 0x40, 0x00, 0x00, 0x02])
    with Device.open(simulate=wide) as dev:
        assert int(dev.features) == (1 << 33) | (1 << 14)
        assert dev.supports(Feature.RANGE)


# -- display ----------------------------------------------------------------


def test_trial_and_frames(dev: Device, ctrl: FakeController) -> None:
    dev.start_trial(1, TrialMode.SHOW_FRAME)
    dev.show_frame(5)
    assert dev.frame_position.index == 5
    with pytest.raises(ValueError, match="0..15"):
        dev.show_frame(16)
    assert ctrl.state is ArenaState.SHOW_FRAME  # nothing sent, display still running


def test_show_pattern(dev: Device, ctrl: FakeController) -> None:
    dev.show_pattern(2)
    assert dev.frame_position.frame_count == 2
    assert ctrl.state is ArenaState.SHOW_FRAME


def test_start_trial_failure_raises(dev: Device) -> None:
    with pytest.raises(CommandError, match="load failed"):
        dev.start_trial(9)


def test_stream_frame_size_checked(dev: Device, ctrl: FakeController) -> None:
    dev.stream_frame(bytes(stream_frame_size(20, GrayLevel.GS2)))
    assert ctrl.state is ArenaState.STREAMING_FRAME
    with pytest.raises(ValueError, match="1064, 4064"):
        dev.stream_frame(bytes(100))


def test_settings(dev: Device) -> None:
    assert dev.refresh_rate == 400  # the Standard mode's rate
    dev.refresh_rate = 500
    assert dev.refresh_rate == 500
    dev.all_on()
    time.sleep(0.02)
    assert dev.frames_sent > 0
    dev.reset_frames_sent()
    dev.stop()


def test_stop_turns_the_outputs_off(dev: Device, ctrl: FakeController) -> None:
    dev.io.analog_out = 2500
    dev.all_on()
    dev.stop()
    assert ctrl.state is ArenaState.ALL_OFF
    assert dev.io.analog_out == 0


def test_stop_raises_when_analog_out_does_not_answer(
    dev: Device, ctrl: FakeController
) -> None:
    dev.io.analog_out = 2500
    dev.all_on()
    ctrl.analog_out_fault = True
    with pytest.raises(CommandError, match="Analog Out did not answer"):
        dev.stop()
    assert ctrl.state is ArenaState.ALL_OFF  # dark all the same
    with pytest.raises(CommandError, match="I2C read failed"):
        _ = dev.io.analog_out  # a converter that does not answer
    ctrl.analog_out_fault = False
    assert dev.io.analog_out > 2400  # it kept its level


def test_operating_mode(dev: Device, ctrl: FakeController) -> None:
    assert dev.operating_mode is OperatingMode.STANDARD
    dev.operating_mode = OperatingMode.TWO_PHOTON
    assert dev.operating_mode is OperatingMode.TWO_PHOTON
    status = dev.operating_mode_status()
    assert status.dark_on_error and status.refresh_rate == 400
    assert not status.running
    dev.operating_mode = OperatingMode.STANDARD
    assert not dev.operating_mode_status().dark_on_error


def test_operating_mode_is_refused_during_a_display(
    dev: Device, ctrl: FakeController
) -> None:
    dev.all_on()
    with pytest.raises(CommandError, match="stop the display first"):
        dev.operating_mode = OperatingMode.TWO_PHOTON
    # Refused in the reply only: the display runs on and no glyph is shown.
    assert ctrl.state is ArenaState.ALL_ON
    assert dev.operating_mode is OperatingMode.STANDARD
    dev.stop()
    dev.operating_mode = OperatingMode.TWO_PHOTON


def test_operating_mode_reads_none_after_a_refresh_rate(dev: Device) -> None:
    dev.refresh_rate = 800
    assert dev.operating_mode is None  # custom
    status = dev.operating_mode_status()
    assert status.selected is OperatingMode.STANDARD and status.refresh_rate == 800
    dev.operating_mode = OperatingMode.STANDARD  # restores the mode's rate
    assert dev.refresh_rate == 400


def test_operating_mode_checks_the_reply(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    # A reply that names another mode than the one asked for is not taken as
    # done (here: the controller answers as if 2P imaging were not set).
    standard = dev._send(m.get_operating_mode())
    monkeypatch.setattr(dev, "_send", lambda req: standard)
    with pytest.raises(ProtocolError, match="asked for operating mode TWO_PHOTON"):
        dev.operating_mode = OperatingMode.TWO_PHOTON


def test_panel_display_mode_was_removed(dev: Device, ctrl: FakeController) -> None:
    # A script written for the old setting must not run on as if it had been
    # applied: reading and setting both raise, and nothing is sent.
    sent = len(ctrl.received)
    with pytest.raises(AttributeError, match="operating_mode"):
        dev.panel_display_mode = 2  # type: ignore[assignment]
    with pytest.raises(AttributeError, match="operating_mode"):
        dev.panel_display_mode  # noqa: B018
    assert len(ctrl.received) == sent


def test_operating_mode_rejects_other_values(dev: Device, ctrl: FakeController) -> None:
    sent = len(ctrl.received)
    with pytest.raises(ValueError):
        dev.operating_mode = 2  # type: ignore[assignment]
    for wrong in (None, True, 1.0, "STANDARD"):  # 1.0 and True are 1 for an enum
        with pytest.raises(TypeError, match="OperatingMode or an int"):
            dev.operating_mode = wrong  # type: ignore[assignment]
    # A member of another enumeration: PERSIST is 1, as TWO_PHOTON is.
    with pytest.raises(ValueError):
        dev.operating_mode = PanelDisplayMode.PERSIST  # type: ignore[assignment]
    assert len(ctrl.received) == sent


def test_operating_mode_needs_firmware_with_modes() -> None:
    # Firmware without the modes takes 0x1D / 0x1E as unknown commands (error
    # glyph, display ended): they must not be sent.
    ctrl = FakeController(features=Feature.RANGE)
    with Device.open(simulate=ctrl) as dev:
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="MODES"):
            dev.operating_mode  # noqa: B018
        with pytest.raises(UnsupportedCommand):
            dev.operating_mode = OperatingMode.STANDARD
        with pytest.raises(UnsupportedCommand):
            dev.operating_mode_status()
        assert len(ctrl.received) == sent
        assert ctrl.last_error is None


def test_all_on_with_a_range(dev: Device, ctrl: FakeController) -> None:
    dev.all_on()
    assert ctrl.all_on_range == 2
    dev.all_on(6)
    assert (ctrl.state, ctrl.all_on_range) == (ArenaState.ALL_ON, 6)
    with pytest.raises(ValueError, match="0..6"):
        dev.all_on(7)
    assert ctrl.all_on_range == 6


def test_trial_with_a_range(dev: Device, ctrl: FakeController) -> None:
    dev.start_trial(1, TrialMode.SHOW_FRAME)
    assert ctrl.trial_range is None
    dev.start_trial(1, TrialMode.SHOW_FRAME, brightness_range=0)
    assert ctrl.trial_range == 0
    dev.start_trial(1, frame_rate=10, brightness_range=5)
    assert ctrl.trial_range == 5


def test_stream_image_range(dev: Device, ctrl: FakeController) -> None:
    image = np.full((40, 200), 15, dtype=np.uint8)
    dev.stream_image(image)
    block = ctrl.received[-1][3 + 4 :][:203]
    assert block[-1] == 2  # the default range
    dev.stream_image(image, brightness_range=6)
    assert ctrl.received[-1][-1] == 6
    with pytest.raises(ValueError, match="0..6"):
        dev.stream_image(image, brightness_range=128)


def test_old_pattern_file_is_not_uploaded(dev: Device, ctrl: FakeController) -> None:
    old = make_test_pattern(2, 10, 3, brightness_range=128)  # stores a duty
    before = dict(ctrl.files)
    sent = len(ctrl.received)
    with pytest.raises(ValueError, match="stores a duty"):
        dev.patterns.upload("old.pat", old)
    with pytest.raises(ValueError, match="stores a duty"):
        dev.patterns.upload("demo_gs16.pat", old, overwrite=True)
    assert ctrl.files == before and len(ctrl.received) == sent
    # Read with a range, the same file uploads and plays.
    new = Pattern.from_bytes(old, brightness_range=3)
    pid = dev.patterns.upload("new.pat", new)
    info = dev.patterns.info(pid)
    assert (info.brightness_range, info.old_file) == (3, False)
    dev.start_trial(pid, TrialMode.SHOW_FRAME)


def test_old_pattern_file_with_extra_bytes_is_not_uploaded(
    dev: Device, ctrl: FakeController
) -> None:
    old = make_test_pattern(2, 10, 3, brightness_range=128) + b"\0"
    before = dict(ctrl.files)
    with pytest.raises(ValueError, match="stores a duty"):
        dev.patterns.upload("demo_gs16.pat", old, overwrite=True)
    assert ctrl.files == before


def test_cut_pattern_file_is_not_uploaded(dev: Device, ctrl: FakeController) -> None:
    cut = make_test_pattern(2, 10, 3)[:-40]
    before = dict(ctrl.files)
    with pytest.raises(ValueError, match="truncated"):
        dev.patterns.upload("demo_gs16.pat", cut, overwrite=True)
    assert ctrl.files == before


def test_patterns_are_not_uploaded_to_firmware_without_the_range() -> None:
    # Firmware that reads the byte as a duty would show range 0 (full) as dark.
    ctrl = FakeController(features=None)
    pattern = Pattern.from_frames([np.zeros((40, 200), dtype=np.uint8)])
    with Device.open(simulate=ctrl) as dev:
        before = dict(ctrl.files)
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.patterns.upload("new.pat", pattern)
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.patterns.upload("demo_gs16.pat", pattern.to_bytes(), overwrite=True)
        assert ctrl.files == before and len(ctrl.received) == sent


def test_refused_playback_leaves_the_refresh_rate() -> None:
    ctrl = FakeController(features=None)
    image = np.zeros((40, 200), dtype=np.uint8)
    with Device.open(simulate=ctrl) as dev:
        rate = dev.refresh_rate
        with pytest.raises(UnsupportedCommand):
            dev.play_images([image], fps=10, refresh_rate=rate + 100)
        with pytest.raises(UnsupportedCommand):
            dev.start_images([image], fps=10, refresh_rate=rate + 100)
        assert dev.refresh_rate == rate


def test_refused_trial_keeps_the_loaded_pattern_checks() -> None:
    ctrl = FakeController(features=None)
    with Device.open(simulate=ctrl) as dev:
        dev.show_pattern("demo_gs16")
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand):
            dev.start_trial("demo_gs2", brightness_range=1)
        assert len(ctrl.received) == sent
        # The frame count of the pattern still loaded is still checked locally:
        # an index beyond it would stop the display with an error glyph.
        with pytest.raises(ValueError, match="frame index"):
            dev.show_frame(1000)
        assert ctrl.state is ArenaState.SHOW_FRAME


def test_trial_by_name_with_a_range(dev: Device, ctrl: FakeController) -> None:
    dev.start_trial("demo_gs2", TrialMode.OPEN_LOOP, frame_rate=5, brightness_range=4)
    assert (ctrl.state, ctrl.trial_range) == (ArenaState.OPEN_LOOP, 4)


def test_old_pattern_on_the_card_needs_a_range() -> None:
    old = make_test_pattern(2, 10, 3, brightness_range=200)
    ctrl = FakeController(patterns={"old.pat": old})
    with Device.open(simulate=ctrl) as dev:
        info = dev.patterns.info(1)
        assert info.old_file and info.brightness_range is None
        with pytest.raises(CommandError, match="stores a duty"):
            dev.start_trial(1)
        dev.start_trial(1, brightness_range=2)
        assert ctrl.state is ArenaState.OPEN_LOOP


def test_display_commands_are_not_sent_to_firmware_without_the_range() -> None:
    ctrl = FakeController(features=None)  # firmware that still reads a duty
    image = np.zeros((40, 200), dtype=np.uint8)
    with Device.open(simulate=ctrl) as dev:
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.stream_image(image)
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.all_on(2)
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.start_trial(1, brightness_range=2)
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.show_panel_frame(0)
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.play_images([image], fps=10)
        assert len(ctrl.received) == sent
        dev.all_on()  # no range named: sent as before
        assert ctrl.state is ArenaState.ALL_ON


def test_panel_memory_frame(dev: Device, ctrl: FakeController) -> None:
    dev.show_panel_frame(3)
    assert ctrl.state is ArenaState.PSRAM_PLAY
    assert ctrl.received[-1] == bytes([0x04, 0x3A, 3, 0, 2])  # the default range
    dev.show_panel_frame(3, brightness_range=6)
    assert ctrl.received[-1] == bytes([0x04, 0x3A, 3, 0, 6])
    assert not hasattr(dev, "play_panel_frames")  # 0x3B is retired


# -- reset / reconnect / disconnect -----------------------------------------


def test_reset_and_reconnect(dev: Device, ctrl: FakeController) -> None:
    dev.refresh_rate = 800
    dev.reset()
    assert not dev.is_open
    with pytest.raises(DeviceDisconnected):
        dev.all_on()
    dev.reconnect(timeout=1)
    assert dev.is_open
    assert dev.refresh_rate == 400  # controller rebooted


def test_reconnect_after_unplug(dev: Device, ctrl: FakeController) -> None:
    ctrl.unplug()
    with pytest.raises(DeviceDisconnected):
        dev.all_off()
    dev.reconnect(timeout=1)
    dev.all_off()


def test_reconnect_rejects_other_controller(dev: Device, ctrl: FakeController) -> None:
    ours = dev.info.mac
    other = FakeController(mac=bytes(6), features=Feature(0))
    dev._simulator = other  # the "port" now leads to a different unit
    with pytest.raises(DeviceNotFound, match="different controller"):
        dev.reconnect(timeout=0.5)
    # The other unit's identity is not taken over: we still expect ours, so a
    # second attempt refuses it again and our own controller is accepted.
    assert not dev.is_open
    assert dev.info.mac == ours
    assert dev.supports(Feature.RANGE)
    with pytest.raises(DeviceNotFound, match="different controller"):
        dev.reconnect(timeout=0.5)
    dev._simulator = ctrl
    dev.reconnect(timeout=0.5)
    assert dev.is_open and dev.info.mac == ours


def test_reconnect_reads_the_identity_again(dev: Device, ctrl: FakeController) -> None:
    # Same unit, other firmware (reflashed while unplugged): what it offers
    # is read again, so commands are gated on the build that now answers.
    reflashed = FakeController(mac=ctrl.mac, features=Feature(0))
    dev._simulator = reflashed
    dev.reconnect(timeout=0.5)
    assert not dev.supports(Feature.RANGE)
    with pytest.raises(UnsupportedCommand):
        dev.all_on(brightness_range=3)


def test_reconnect_rejects_a_controller_without_mac(
    dev: Device, ctrl: FakeController
) -> None:
    # Old firmware reports no MAC address. It cannot be told from our
    # controller, so it is refused and the address we expect is kept.
    ours = dev.info.mac
    dev._simulator = FakeController(mac=b"")
    with pytest.raises(DeviceNotFound, match="reports no MAC"):
        dev.reconnect(timeout=0.5)
    assert not dev.is_open and dev.info.mac == ours
    dev._simulator = FakeController(mac=bytes(6))
    with pytest.raises(DeviceNotFound, match="different controller"):
        dev.reconnect(timeout=0.5)


def test_reconnect_without_known_mac_takes_what_answers() -> None:
    # A first connection to firmware without a MAC address has nothing to
    # compare with: reconnecting works as before.
    with Device.open(simulate=FakeController(mac=b"")) as dev:
        assert dev.info.mac is None
        dev.reconnect(timeout=0.5)
        assert dev.is_open


def test_interrupted_reconnect_leaves_nothing_connected(
    dev: Device, monkeypatch: pytest.MonkeyPatch
) -> None:
    ours = dev.info.mac
    other = FakeController(mac=bytes(6))
    dev._simulator = other

    def interrupted(payload: bytes) -> object:
        raise KeyboardInterrupt

    # Ctrl-C while the controller that answered is being identified.
    monkeypatch.setattr(m, "decode_firmware_version", interrupted)
    with pytest.raises(KeyboardInterrupt):
        dev.reconnect(timeout=0.5)
    monkeypatch.undo()
    assert not dev.is_open and dev.info.mac == ours
    with pytest.raises(DeviceDisconnected):
        dev.all_on()
    assert other.state is ArenaState.ALL_OFF  # the other unit was not driven


def test_reconnect_with_unreadable_card_forgets_the_cached_names(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    dev.patterns.cache = True

    def failing() -> list[str]:
        raise DeviceTimeout("no answer")

    monkeypatch.setattr(dev.patterns, "_read_names", failing)
    with pytest.raises(DeviceTimeout):
        dev.reconnect(timeout=0.5)
    monkeypatch.undo()
    # Connected to the right controller, and no name of before is trusted.
    assert dev.is_open and dev.patterns.cache
    assert dev.patterns.find("demo_gs2") == 2


class _ImagesThenReconnect(list):  # type: ignore[type-arg]
    """One image; once it has been read, the device reconnects to ``to``.

    Stands for a reconnect in another thread that comes in while the images
    of a playback are being prepared.
    """

    def __init__(self, dev: Device, to: FakeController) -> None:
        super().__init__([np.zeros((40, 200), dtype=np.uint8)])
        self._dev, self._to = dev, to

    def __iter__(self) -> Iterator[np.ndarray]:
        yield from super().__iter__()
        self._dev._simulator = self._to
        self._dev.reconnect(timeout=0.5)


def _refresh_rate(ctrl: FakeController) -> bytes:
    return ctrl.feed(m.get_refresh_rate().frame)


def test_images_prepared_for_other_firmware_are_not_sent(
    dev: Device, ctrl: FakeController
) -> None:
    # Between the first check and the first frame, the same unit comes back
    # with firmware that has no brightness range: nothing may be sent, and
    # the refresh rate must not be touched.
    reflashed = FakeController(mac=ctrl.mac, features=Feature(0))
    before = _refresh_rate(reflashed)
    with pytest.raises(UnsupportedCommand):
        dev.play_images(_ImagesThenReconnect(dev, reflashed), fps=10, refresh_rate=400)
    assert dev.info.features == Feature(0)  # the reconnect did come in between
    assert _refresh_rate(reflashed) == before
    assert reflashed.state is ArenaState.ALL_OFF


def test_images_prepared_for_another_arena_are_not_sent(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    # The frames are fitted to 2 rows of panels; before the first is sent the
    # same unit comes back as a 4-row build.
    taller = FakeController(mac=ctrl.mac, rows=4)
    before = _refresh_rate(taller)
    fit_to = Pattern.fit_to

    def fit_then_reconnect(self: Pattern, rows: int, cols: int) -> Pattern:
        fitted = fit_to(self, rows, cols)
        dev._simulator = taller
        dev.reconnect(timeout=0.5)
        return fitted

    monkeypatch.setattr(Pattern, "fit_to", fit_then_reconnect)
    images = [np.zeros((40, 200), dtype=np.uint8)]
    with pytest.raises(DeviceError, match="arena changed"):
        dev.play_images(images, fps=10, refresh_rate=400)
    assert dev.arena_shape == (4, 10)  # the reconnect did come in between
    assert _refresh_rate(taller) == before
    assert taller.state is ArenaState.ALL_OFF


@pytest.mark.usefixtures("quick_resync")
@pytest.mark.parametrize(
    ("fault", "error"), [("not_g6", ProtocolError), ("silent", DeviceTimeout)]
)
def test_failed_connection_releases_the_port(
    fault: str, error: type[Exception]
) -> None:
    controller = FakeController(capabilities=Capability(0))
    if fault == "silent":
        controller = FakeController()
        controller.muted = True
    transport = Transport(FakePort(controller))
    with pytest.raises(error):
        Device(transport)
    assert not transport.is_open


# -- patterns ---------------------------------------------------------------


def test_pattern_listing(dev: Device) -> None:
    assert len(dev.patterns) == 2
    assert [e.name for e in dev.patterns] == ["demo_gs16.pat", "demo_gs2.pat"]
    assert dev.patterns.find("demo_gs2.pat") == 2
    assert dev.patterns.find("missing.pat") is None
    assert dev.patterns.info(1).frame_count == 16


@pytest.mark.parametrize(
    "name", ["demo_gs2.pat", "demo_gs2", "DEMO_GS2.PAT", "Demo_GS2", " demo_gs2 "]
)
def test_pattern_find_is_forgiving(dev: Device, name: str) -> None:
    assert dev.patterns.find(name) == 2


def test_patterns_selected_by_name_or_id(dev: Device) -> None:
    # demo_gs16.pat (id 1) has 16 frames, demo_gs2.pat (id 2) has 2.
    dev.start_trial("demo_gs2", frame_rate=10)
    assert dev.frame_position.frame_count == 2
    dev.start_trial(1, frame_rate=10)
    assert dev.frame_position.frame_count == 16
    dev.show_pattern("Demo_GS2.pat")
    assert dev.frame_position.frame_count == 2
    report = dev.play_frames([0, 15, 3], fps=200, pattern="demo_gs16")
    assert report.sent == 3
    assert dev.frame_position.frame_count == 16


def test_unknown_pattern_name_lists_the_card(dev: Device) -> None:
    with pytest.raises(KeyError, match="demo_gs16.pat, demo_gs2.pat"):
        dev.start_trial("grating", frame_rate=10)
    with pytest.raises(KeyError, match="no pattern named 'missing'"):
        dev.start_frames(range(2), fps=100, pattern="missing")


def test_library_methods_take_names(dev: Device) -> None:
    assert dev.patterns.name("DEMO_GS2") == "demo_gs2.pat"
    assert dev.patterns.info("demo_gs16").frame_count == 16
    assert dev.patterns.download("demo_gs2.pat") == dev.patterns.download(2)
    new_id = dev.patterns.rename("demo_gs2", "a_renamed.pat")
    assert (new_id, dev.patterns.name(new_id)) == (1, "a_renamed.pat")
    dev.patterns.delete("A_Renamed")
    assert [e.name for e in dev.patterns] == ["demo_gs16.pat"]
    for call in (
        lambda: dev.patterns.delete("missing"),
        lambda: dev.patterns.rename("missing", "x.pat"),
        lambda: dev.patterns.info("missing"),
    ):
        with pytest.raises(KeyError, match="patterns: demo_gs16.pat"):
            call()
    assert len(dev.patterns) == 1  # nothing was deleted or renamed


def test_pattern_upload_download_delete(dev: Device) -> None:
    data = make_test_pattern(2, 10, 3)
    new_id = dev.patterns.upload("b_stripes.pat", data)
    assert dev.patterns.name(new_id) == "b_stripes.pat"
    assert dev.patterns.download(new_id) == data
    with pytest.raises(FileExistsError):
        dev.patterns.upload("b_stripes.pat", data)
    replacement = make_test_pattern(2, 10, 5)
    assert dev.patterns.upload("b_stripes.pat", replacement, overwrite=True) == new_id
    assert dev.patterns.info(new_id).frame_count == 5
    dev.patterns.delete(new_id)
    assert dev.patterns.find("b_stripes.pat") is None


def test_pattern_upload_checks_arena_size(dev: Device) -> None:
    with pytest.raises(ValueError, match="4x12"):
        dev.patterns.upload("big.pat", make_test_pattern(4, 12, 1))
    with pytest.raises(ValueError, match=".pat"):
        dev.patterns.upload("notes.txt", make_test_pattern())


def test_download_while_displaying(dev: Device) -> None:
    dev.all_on()
    with pytest.raises(CommandError) as excinfo:
        dev.patterns.download(1)
    assert excinfo.value.status == ErrorCode.DISPLAY_ACTIVE


def test_rename_archive_format(dev: Device) -> None:
    new_id = dev.patterns.rename(2, "a_first.pat")
    assert new_id == 1
    assert dev.patterns.archive()[:2] == b"PK"
    dev.patterns.format_card()
    assert len(dev.patterns) == 0


# -- I/O --------------------------------------------------------------------


def test_io(dev: Device, ctrl: FakeController) -> None:
    dev.io.analog_out = 2500
    assert abs(dev.io.analog_out - 2500) <= 2
    dev.io.load_analog_table([0, 5000])
    dev.io.set_analog_out_mode(AoMode.FRAME_NUMBER)
    ctrl.analog_in = (100, -200)
    assert dev.io.read_analog_in().ain2_mv == -200
    dev.io.set_digital_out(1, True)
    assert dev.io.read_digital()[0] is True
    dev.io.set_dio_role(2, DioRole.OUT_PROGRAMMABLE)
    assert dev.io.dio_roles()[1].role is DioRole.OUT_PROGRAMMABLE


def test_analog_readings_and_samples(dev: Device, ctrl: FakeController) -> None:
    dev.io.analog_out = 1000
    status = dev.io.analog_out_status()
    assert abs(status.mv - 1000) <= 2 and not status.powered_down
    ctrl._boot_time -= 1.0
    ctrl.analog_in = (10000, -200)
    time.sleep(0.03)
    reading = dev.io.read_analog_in()
    assert reading.at_end1 and not reading.at_end2 and reading.bits12
    first = dev.io.analog_samples(count=10)
    assert len(first.samples) == 10 and first.samples[-1].ain2_mv == -200
    assert first.samples[-1].ain1_at_end
    more = dev.io.analog_samples(first.following)
    assert more.first == first.following  # read on without a gap


def test_analog_calibration_needs_the_capability() -> None:
    plain = FakeController()
    with Device.open(simulate=plain) as dev:
        sent = len(plain.received)
        with pytest.raises(UnsupportedCommand, match="AI_CAL"):
            dev.io.analog_calibration()
        assert len(plain.received) == sent
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Device.open(simulate=ctrl) as dev:
        cal = dev.io.analog_calibration()
        assert cal.adc_bits == 12 and all(ch.valid for ch in cal.channels)
        assert dev.io.read_analog_in().calibrated1


def test_analog_calibration_from_analog_out() -> None:
    plain = FakeController()
    ctrl = FakeController(
        capabilities=plain.capabilities | Capability.AI_CAL,
        features=plain.features | Feature.AI_CAL_SHORT_SPAN,
    )
    ctrl.analog_loopback = (1.0, 0.0)  # a cable from Analog Out to Analog In 1
    ctrl.analog_calibrated = (False, True)
    with Device.open(simulate=ctrl) as dev:
        dev.io.analog_out = 500
        a = dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 500)
        dev.io.analog_out = 4500
        b = dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        assert (a.point, b.point) == (AnalogCalPoint.A, AnalogCalPoint.B)
        assert b.mean - a.mean == pytest.approx(4000 * 4095 / 19800, abs=1)
        assert not dev.io.read_analog_in().calibrated1
        earliest = int(time.time())
        cal = dev.io.commit_analog_calibration(1, method=AnalogCalMethod.AO_COMMANDED)
        first = cal.channels[0]
        assert first.method == AnalogCalMethod.AO_COMMANDED
        assert (first.mv_a, first.mv_b) == (500, 4500)
        assert earliest <= first.unix_time <= time.time()
        assert dev.io.read_analog_in().calibrated1
        assert dev.io.analog_calibration() == cal
        # A time given is stored as given; 0 means no time.
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 4500)
        dev.io.analog_out = 500
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 500)
        dated = dev.io.commit_analog_calibration(
            1, method=AnalogCalMethod.AO_METER, unix_time=0
        )
        assert dated.channels[0].unix_time == 0 and dated.channels[0].mv_a == 4500
        assert dev.io.set_analog_deadband(1, 50).channels[0].deadband_mv == 50
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 500)
        assert dev.io.analog_calibration().channels[0].held_a
        assert not dev.io.discard_analog_calibration(1).channels[0].held_a
        sent = len(ctrl.received)
        with pytest.raises(DeviceError, match="sample point A and point B"):
            dev.io.commit_analog_calibration(1)
        assert len(ctrl.received) == sent
        erased = dev.io.clear_analog_calibration(1).channels[0]
        assert not erased.valid and erased.deadband_mv == 50
        assert not dev.io.read_analog_in().calibrated1
        # 4 V apart is not enough for a driven source.
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 500)
        dev.io.analog_out = 4500
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        with pytest.raises(CommandError, match="at least 8 V"):
            dev.io.commit_analog_calibration(1)
        # Not while a display runs.
        dev.all_on()
        with pytest.raises(CommandError, match="Stop display") as refused:
            dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 500)
        assert refused.value.status == ErrorCode.DISPLAY_ACTIVE
        dev.all_off()
        # A wrong value sends nothing.
        sent = len(ctrl.received)
        with pytest.raises(ValueError, match="channel must be 1..2"):
            dev.io.sample_analog_calibration(3, AnalogCalPoint.A, 0)
        with pytest.raises(ValueError, match="deadband_mv must be 0..2000"):
            dev.io.set_analog_deadband(1, 5000)
        with pytest.raises(ValueError, match="method"):
            dev.io.commit_analog_calibration(1, method=7)
        with pytest.raises(TypeError, match="positional"):
            dev.io.commit_analog_calibration(1, AnalogCalMethod.AO_METER)  # type: ignore[misc]
        for flag in (1, "yes", None):
            with pytest.raises(TypeError, match="replace_driven"):
                dev.io.commit_analog_calibration(
                    1,
                    method=AnalogCalMethod.AO_METER,
                    replace_driven=flag,  # type: ignore[arg-type]
                )
        assert len(ctrl.received) == sent


def test_analog_calibration_reply_of_an_earlier_action() -> None:
    """A late reply of another calibration action is not taken for this one.

    The check of the reply by itself, without the transport's marker request.
    """
    plain = FakeController()
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Device.open(simulate=ctrl) as dev:
        dev._transport.marker = dev._transport.marker_alt = None
        dev.io.discard_analog_calibration(1)  # the record was read before it
        ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.sample_analog_cal(2, 0, 0).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        with pytest.raises(ProtocolError, match="asked for channel 1 point A"):
            dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 0)
        # The reply to that sample was dropped: the next action gets its own.
        cal = dev.io.discard_analog_calibration(1)
        assert not cal.channels[0].held_a and cal.channels[1].held_a
        # A sample's reply where the record is expected, and the reverse.
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.sample_analog_cal(1, 1, 0).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        with pytest.raises(ProtocolError, match="analog calibration"):
            dev.io.discard_analog_calibration(2)
        assert dev.io.analog_calibration().channels[1].held_a is False
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.discard_analog_cal(1).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        with pytest.raises(ProtocolError, match="expected 12"):
            dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 0)
        assert dev.io.discard_analog_calibration(1).channels[0].held_b is False


def test_analog_calibration_needs_its_bits() -> None:
    plain = FakeController()
    with Device.open(simulate=plain) as dev:  # a build without the commands
        sent = len(plain.received)
        for call in (
            lambda: dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 0),
            lambda: dev.io.commit_analog_calibration(1),
            lambda: dev.io.discard_analog_calibration(1),
            lambda: dev.io.clear_analog_calibration(1),
            lambda: dev.io.set_analog_deadband(1, 20),
        ):
            with pytest.raises(UnsupportedCommand, match="AI_CAL"):
                call()
        assert len(plain.received) == sent
    old = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Device.open(simulate=old) as dev:  # a build without the method byte
        old.analog_in = (-4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
        old.analog_in = (4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        sent = len(old.received)
        with pytest.raises(UnsupportedCommand, match="AI_CAL_SHORT_SPAN"):
            dev.io.commit_analog_calibration(1, method=AnalogCalMethod.AO_METER)
        assert len(old.received) == sent
        cal = dev.io.commit_analog_calibration(1)
        assert cal.channels[0].method == AnalogCalMethod.DRIVEN


def test_loopback_calibration_does_not_replace_a_driven_one() -> None:
    plain = FakeController()
    ctrl = FakeController(
        capabilities=plain.capabilities | Capability.AI_CAL,
        features=plain.features | Feature.AI_CAL_SHORT_SPAN,
    )
    ctrl.analog_calibrated = (False, False)
    with Device.open(simulate=ctrl) as dev:
        ctrl.analog_in = (-4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
        ctrl.analog_in = (4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        before = dev.io.commit_analog_calibration(1, unix_time=5)
        assert before.channels[0].method == AnalogCalMethod.DRIVEN
        ctrl.analog_loopback = (1.0, 0.0)  # now a cable from Analog Out

        def sample_both() -> None:
            dev.io.analog_out = 500
            dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 500)
            dev.io.analog_out = 4500
            dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)

        sample_both()
        sent = len(ctrl.received)
        with pytest.raises(DeviceError, match="replace_driven=True") as kept:
            dev.io.commit_analog_calibration(1, method=AnalogCalMethod.AO_METER)
        assert type(kept.value) is DeviceError
        # Only the record was read; the points are held and nothing changed.
        assert ctrl.received[sent:] == [m.get_analog_cal().frame]
        now = dev.io.analog_calibration().channels[0]
        assert now.held_a and now.held_b
        assert (
            dataclasses.replace(now, held_a=False, held_b=False) == before.channels[0]
        )
        cal = dev.io.commit_analog_calibration(
            1, method=AnalogCalMethod.AO_METER, replace_driven=True
        )
        assert cal.channels[0].method == AnalogCalMethod.AO_METER
        # A loopback calibration is replaced by another without the flag,
        # and a driven one replaces anything.
        sample_both()
        again = dev.io.commit_analog_calibration(1, method=AnalogCalMethod.AO_COMMANDED)
        assert again.channels[0].method == AnalogCalMethod.AO_COMMANDED
        ctrl.analog_loopback = None  # the cable is off again
        ctrl.analog_in = (-4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
        ctrl.analog_in = (4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        driven = dev.io.commit_analog_calibration(1)
        assert driven.channels[0].method == AnalogCalMethod.DRIVEN


def test_calibration_points_of_another_connection_are_not_committed() -> None:
    plain = FakeController()
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    ctrl.analog_calibrated = (False, False)
    with Device.open(simulate=ctrl) as dev:
        ctrl.analog_in = (-4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
    with Device.open(simulate=ctrl) as dev:
        ctrl.analog_in = (4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        held = dev.io.analog_calibration().channels[0]
        assert held.held_a and held.held_b  # the controller would take them
        sent = len(ctrl.received)
        with pytest.raises(DeviceError, match="sample point A and point B"):
            dev.io.commit_analog_calibration(1)
        assert len(ctrl.received) == sent
        # A sample the controller refuses is not counted either.
        ctrl.analog_in = (-4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
        ctrl.analog_in = (9900, 0)
        with pytest.raises(CommandError, match="input clipped"):
            dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 9900)
        with pytest.raises(DeviceError, match="sample point A and point B"):
            dev.io.commit_analog_calibration(1)
        ctrl.analog_in = (4500, 0)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        assert dev.io.commit_analog_calibration(1, unix_time=9).channels[0].valid
        # The points are used up by the commit.
        with pytest.raises(DeviceError, match="sample point A and point B"):
            dev.io.commit_analog_calibration(1)


def test_raw_calibration_command_voids_the_points_sampled() -> None:
    """A commit must not store a point that this object did not sample."""
    plain = FakeController()
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Device.open(simulate=ctrl) as dev:
        before = dev.io.analog_calibration().channels[0]
        ctrl.analog_in = (-4500, -4500)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
        dev.io.sample_analog_calibration(2, AnalogCalPoint.A, -4500)
        ctrl.analog_in = (4500, 4500)
        dev.io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        dev.io.sample_analog_calibration(2, AnalogCalPoint.B, 4500)
        # Another point A of Analog In 1, taken past this object's methods.
        ctrl.analog_in = (-4200, 0)
        assert dev.send_raw(m.sample_analog_cal(1, 0, -4200).frame).ok
        sent = len(ctrl.received)
        with pytest.raises(DeviceError, match="sample point A and point B"):
            dev.io.commit_analog_calibration(1)
        assert len(ctrl.received) == sent  # refused before anything is stored
        after = dev.io.analog_calibration().channels[0]
        assert (after.raw_a, after.mv_a, after.unix_time) == (
            before.raw_a,
            before.mv_a,
            before.unix_time,
        )
        # The points of the other input are still this object's.
        stored = dev.io.commit_analog_calibration(2, unix_time=5).channels[1]
        assert (stored.mv_a, stored.mv_b, stored.unix_time) == (-4500, 4500, 5)


def test_calibration_points_belong_to_the_device() -> None:
    """A second ``IO`` on the device has no points of its own."""
    plain = FakeController()
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Device.open(simulate=ctrl) as dev:
        other = IO(dev)
        ctrl.analog_in = (-4500, 0)
        other.sample_analog_calibration(1, AnalogCalPoint.A, -4500)
        ctrl.analog_in = (4500, 0)
        other.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
        dev.send_raw(m.discard_analog_cal(1).frame)
        sent = len(ctrl.received)
        with pytest.raises(DeviceError, match="sample"):
            other.commit_analog_calibration(1)
        assert len(ctrl.received) == sent


def test_calibration_of_an_older_record_version_is_left_alone(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Firmware with record version 1 has other actions under the same opcode."""
    plain = FakeController()
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    monkeypatch.setattr(ctrl, "_analog_cal_record", lambda: bytes([1, 12]) + bytes(32))
    with Device.open(simulate=ctrl) as dev:
        for call in (
            lambda: dev.io.sample_analog_calibration(1, AnalogCalPoint.A, 0),
            lambda: dev.io.discard_analog_calibration(1),
            lambda: dev.io.clear_analog_calibration(1),
            lambda: dev.io.set_analog_deadband(1, 20),
            lambda: dev.io.commit_analog_calibration(1),
        ):
            with pytest.raises(ProtocolError, match="record version 1"):
                call()
        assert not any(frame[1] == 0xA6 for frame in ctrl.received)


def test_analog_calibration_record_of_an_earlier_action() -> None:
    """A record that does not show what was asked for is not returned.

    The check of the reply by itself, without the transport's marker request.
    """
    plain = FakeController()
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Device.open(simulate=ctrl) as dev:
        dev._transport.marker = dev._transport.marker_alt = None
        dev.io.discard_analog_calibration(2)  # the record was read before it
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.discard_analog_cal(1).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        with pytest.raises(ProtocolError, match="does not show what was asked"):
            dev.io.set_analog_deadband(1, 77)
        # The controller did store it; the late reply was dropped.
        assert dev.io.analog_calibration().channels[0].deadband_mv == 77
        assert dev.io.set_analog_deadband(1, 78).channels[0].deadband_mv == 78


def test_short_span_bit_without_the_calibration() -> None:
    """The method byte's bit does not stand in for the command's own bit."""
    plain = FakeController()
    ctrl = FakeController(features=plain.features | Feature.AI_CAL_SHORT_SPAN)
    with Device.open(simulate=ctrl) as dev:
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="AI_CAL"):
            dev.io.commit_analog_calibration(
                1, method=AnalogCalMethod.AO_METER, replace_driven=True
            )
        assert len(ctrl.received) == sent


def test_analog_counts_need_the_capability() -> None:
    plain = FakeController()
    with Device.open(simulate=plain) as dev:
        sent = len(plain.received)
        with pytest.raises(UnsupportedCommand, match="AI_CAL"):
            dev.io.read_analog_in_raw()
        assert len(plain.received) == sent
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Device.open(simulate=ctrl) as dev:
        ctrl.analog_in = (0, 2500)
        counts = dev.io.read_analog_in_raw()
        assert 2040 < counts.raw1 < 2100 and counts.raw2 > counts.raw1 + 400


def test_digital_io_3_and_4(dev: Device, ctrl: FakeController) -> None:
    ctrl.dio34_inputs = [False, True]
    status = dev.io.dio34()
    assert status.present and status.mode is Dio34Mode.INPUTS and status.high4
    with pytest.raises(CommandError, match="mode 1 first"):
        dev.io.set_digital_out(3, True)
    dev.io.set_dio34(Dio34Mode.INPUTS, edges3=DioEdge.FALLING)
    assert dev.io.dio34().edges3 is DioEdge.FALLING
    dev.io.set_dio34(Dio34Mode.OUTPUTS)
    dev.io.set_digital_out(3, True)
    assert dev.io.dio34().high3
    pwm = dev.io.set_pwm(4, 250, period_us=20_000)
    assert pwm.running and (pwm.duty3, pwm.duty4, pwm.period_us) == (1000, 250, 20_000)
    assert dev.io.set_pwm(period_us=1000).period_us == 1000
    assert dev.io.set_pwm_timeout(30).timeout_s == 30
    assert dev.io.pwm().duty4 == 250
    dev.stop()  # every output off
    assert (dev.io.pwm().duty3, dev.io.pwm().duty4) == (0, 0)
    with pytest.raises(ValueError):
        dev.io.set_pwm(3)


def test_digital_io_3_and_4_are_not_sent_to_firmware_without_them() -> None:
    flags = FakeController().firmware_flags & ~FirmwareFlag.DIO34
    ctrl = FakeController(firmware_flags=flags, features=Feature.RANGE | Feature.MODES)
    with Device.open(simulate=ctrl) as dev:
        sent = len(ctrl.received)
        for call in (
            lambda: dev.io.set_digital_out(3, True),
            lambda: dev.io.set_dio34(Dio34Mode.OUTPUTS),
            dev.io.dio34,
        ):
            with pytest.raises(UnsupportedCommand, match="DIO34"):
                call()
        for call in (lambda: dev.io.set_pwm(3, 10), dev.io.pwm):
            with pytest.raises(UnsupportedCommand, match="DIO34_PWM"):
                call()
        with pytest.raises(UnsupportedCommand, match="QWIIC"):
            dev.io.i2c_scan()
        with pytest.raises(UnsupportedCommand, match="QWIIC"):
            dev.io.i2c_transfer(0x44, b"\x00", 1)
        assert len(ctrl.received) == sent
        dev.io.set_digital_out(1, False)  # ports 1 and 2 as before
    # Firmware older than the brightness range had the two PWM opcodes the
    # other way round under the same bit: nothing is sent to it.
    swapped = FakeController(features=Feature.MODES | Feature.DIO34_PWM)
    with Device.open(simulate=swapped) as dev:
        sent = len(swapped.received)
        for call in (lambda: dev.io.set_pwm(3, 0), dev.io.pwm):
            with pytest.raises(UnsupportedCommand, match="RANGE"):
                call()
        assert len(swapped.received) == sent
    older = FakeController(features=Feature.RANGE)
    with Device.open(simulate=older) as dev:
        for call in (dev.io.analog_samples, dev.diagnostics.clear_metronome):
            with pytest.raises(UnsupportedCommand, match="MODES"):
                call()


def test_analog_in_config(dev: Device, ctrl: FakeController) -> None:
    assert not dev.io.analog_in_config().ain1
    config = dev.io.set_analog_in_config(True, True, log_hz=50)
    assert config.ain1 and config.ain2 and config.log_hz == 50 and config.recording
    assert dev.io.analog_in_config().log_hz == 50
    with pytest.raises(ValueError, match="log_hz"):
        dev.io.set_analog_in_config(True, True, log_hz=60)
    assert not dev.io.set_analog_in_config(False, False).ain1
    sent = len(ctrl.received)
    with pytest.raises(TypeError, match="ain2"):
        dev.io.set_analog_in_config(True, "no")  # type: ignore[arg-type]
    assert len(ctrl.received) == sent
    older = FakeController(features=Feature.RANGE)
    with Device.open(simulate=older) as old:
        sent = len(older.received)
        for call in (
            old.io.analog_in_config,
            lambda: old.io.set_analog_in_config(True, True),
        ):
            with pytest.raises(UnsupportedCommand, match="AI_SAMPLER"):
                call()
        assert len(older.received) == sent


def _analog_samples(events: list[TelemetryEvent]) -> list[AnalogLogSample]:
    records = [e.record for e in events]
    return [
        r.analog_sample
        for r in records
        if isinstance(r, StateRecord) and r.analog_sample is not None
    ]


def test_logged_analog_samples(dev: Device, ctrl: FakeController) -> None:
    ctrl.analog_in = (1250, -3000)
    dev.io.set_analog_in_config(True, True, log_hz=250)
    time.sleep(0.03)
    samples = _analog_samples(dev.telemetry.drain())
    assert len(samples) >= 10
    assert set(samples) == {
        AnalogLogSample(1, 1250, False, False),
        AnalogLogSample(2, -3000, False, False),
    }
    dev.io.set_analog_in_config(False, False)


def test_verified_playback_is_refused_while_analog_inputs_are_logged(
    dev: Device, ctrl: FakeController
) -> None:
    """The check reads the telemetry for itself: it would drop the samples."""
    ctrl.analog_in = (500, 0)
    dev.show_pattern(1)
    dev.io.set_analog_in_config(True, False, log_hz=500)
    time.sleep(0.01)
    for play in (dev.play_frames, dev.start_frames):
        with pytest.raises(DeviceError, match="analog inputs are being logged"):
            play(range(8), fps=200, verify=True)
    # Not refused: a playback that does not read the telemetry.
    assert dev.play_frames(range(8), fps=200).sent == 8
    samples = _analog_samples(dev.telemetry.drain())
    assert len(samples) >= 20 and set(samples) == {
        AnalogLogSample(1, 500, False, False)
    }
    # Sampled but not logged, or logging off: the check runs.
    dev.io.set_analog_in_config(True, False)
    assert dev.play_frames(range(8), fps=200, verify=True).displayed >= 7
    dev.io.set_analog_in_config(False, False)
    assert dev.play_frames([3, 4], fps=200, verify=True).displayed == 2


def test_i2c_transfer() -> None:
    ctrl = FakeController(features=FakeController().features | Feature.QWIIC)
    ctrl.i2c_devices = [0x44]
    ctrl.i2c_memory[0x44] = bytearray(256)
    ctrl.i2c_memory[0x44][0x0F] = 0x6C  # an identity register
    with Device.open(simulate=ctrl) as dev:
        assert dev.io.i2c_transfer(0x44, b"\x0f", 1) == b"\x6c"
        assert dev.io.i2c_transfer(0x44, b"\x20\x55") == b""  # a write
        assert ctrl.i2c_memory[0x44][0x20] == 0x55
        with pytest.raises(CommandError, match="NACK") as nack:
            dev.io.i2c_transfer(0x45, read=1)
        assert nack.value.status == 2
        sent = len(ctrl.received)
        with pytest.raises(ValueError):
            dev.io.i2c_transfer(0x44, bytes(46))
        with pytest.raises(TypeError, match="bytes"):
            dev.io.i2c_transfer(0x44, 0x0F, 1)  # type: ignore[arg-type]
        assert len(ctrl.received) == sent
        assert ctrl.i2c_memory[0x44][:0x20] == bytes(0x0F) + b"\x6c" + bytes(0x10)


def _i2c_controller() -> FakeController:
    ctrl = FakeController(features=FakeController().features | Feature.QWIIC)
    ctrl.i2c_devices = [0x6A]
    ctrl.i2c_memory[0x6A] = bytearray(range(256))
    return ctrl


def test_i2c_reply_of_an_earlier_transfer_is_refused() -> None:
    """A late reply of another length is not taken for this transfer.

    The check of the reply by itself, without the transport's marker request.
    """
    ctrl = _i2c_controller()
    with Device.open(simulate=ctrl) as dev:
        dev._transport.marker = dev._transport.marker_alt = None
        ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.i2c_transfer(0x6A, b"\x10", 2).frame, timeout=0.05)
        ctrl.response_delay = 0.0
        with pytest.raises(ProtocolError, match="asked for 6 bytes, got 2"):
            dev.io.i2c_transfer(0x6A, b"\x40", 6)
        # The reply to that transfer is dropped before the next one is sent
        # (a bus scan comes first), also one of the same length.
        assert dev.io.i2c_transfer(0x6A, b"\x80", 6) == bytes(range(0x80, 0x86))
        assert [f[1] for f in ctrl.received[-2:]] == [0xB0, 0xB1]
        assert dev.io.i2c_transfer(0x6A, b"\x90", 6) == bytes(range(0x90, 0x96))
        assert ctrl.received[-2][1] == 0xB1  # no scan before a normal transfer


def test_i2c_transfer_after_one_that_timed_out(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A late reply of the same length is not taken for the next transfer."""
    ctrl = _i2c_controller()
    with Device.open(simulate=ctrl) as dev:
        monkeypatch.setattr(m, "I2C_TRANSFER_TIMEOUT", 0.05)
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.io.i2c_transfer(0x6A, b"\x10", 2)
        ctrl.response_delay = 0.0
        # Same length as the late reply: the bytes are those asked for.
        assert dev.io.i2c_transfer(0x6A, b"\x40", 2) == b"\x40\x41"
        assert dev.io.i2c_transfer(0x6A, b"\x50", 2) == b"\x50\x51"
        # A write that got no reply, then a write to a device that is not
        # there: not taken for done.
        ctrl.response_delay = 0.6
        with pytest.raises(DeviceTimeout):
            dev.io.i2c_transfer(0x6A, b"\x20\x99")
        assert ctrl.i2c_memory[0x6A][0x20] == 0x99  # it was written all the same
        ctrl.response_delay = 0.0
        with pytest.raises(CommandError, match="NACK"):
            dev.io.i2c_transfer(0x6B, b"\x20\x77")
        assert dev.io.i2c_transfer(0x6A, b"\x20\x55") == b""
        assert ctrl.i2c_memory[0x6A][0x20] == 0x55


def test_i2c_bus_that_stays_busy_after_a_timeout(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    ctrl = _i2c_controller()
    monkeypatch.setattr(device_module, "_I2C_SETTLE_WAIT", 0.0)
    with Device.open(simulate=ctrl) as dev:
        dev.io._i2c_unsettled = True
        ctrl.i2c_busy = True
        sent = len(ctrl.received)
        with pytest.raises(DeviceTimeout, match="stays busy"):
            dev.io.i2c_transfer(0x6A, b"\x10", 2)
        assert {f[1] for f in ctrl.received[sent:]} == {0xB0}  # scans only
        ctrl.i2c_busy = False
        assert dev.io.i2c_transfer(0x6A, b"\x10", 2) == b"\x10\x11"


def test_i2c_scan() -> None:
    ctrl = FakeController(features=FakeController().features | Feature.QWIIC)
    ctrl.i2c_devices = [0x44, 0x6A]
    with Device.open(simulate=ctrl) as dev:
        assert dev.io.i2c_scan() == (0x44, 0x6A)
        ctrl.i2c_fault = True
        with pytest.raises(CommandError, match="bus error"):
            dev.io.i2c_scan()


def test_clear_metronome(dev: Device, ctrl: FakeController) -> None:
    ctrl._boot_time -= 5.0
    before = dev.diagnostics.metronome()
    assert before.conversions >= 30_000
    cleared = dev.diagnostics.clear_metronome()
    assert cleared.conversions < 8000 and cleared.ticks >= before.ticks


# -- diagnostics ------------------------------------------------------------


def test_diagnostics(dev: Device) -> None:
    assert dev.diagnostics.health().state is ArenaState.ALL_OFF
    assert not dev.diagnostics.crash_report().present
    assert dev.diagnostics.sd_info().mounted
    assert dev.diagnostics.set_sd_diag(legacy_seek=True) == (True, False)
    dev.diagnostics.debug_output = True
    assert dev.diagnostics.debug_output
    dev.diagnostics.spi_clock_mhz = 12
    assert dev.diagnostics.spi_clock_mhz == 12
    assert dev.diagnostics.ip_address() == ""


def test_sd_info_without_card() -> None:
    with Device.open(simulate=FakeController(sd_card=False)) as dev:
        assert not dev.diagnostics.sd_info().mounted


# -- panel firmware ---------------------------------------------------------


def test_panel_firmware(dev: Device) -> None:
    assert dev.panel_firmware.info() is None
    image = bytes(4096) + b"G6PANEL\0" + b"v2".ljust(16, b"\0") + bytes(8)
    dev.panel_firmware.upload(image)
    assert dev.panel_firmware.info().version == "v2"
    assert "OK" in dev.panel_firmware.program(1)
    assert dev.panel_firmware.verify(1).matches
    assert not dev.panel_firmware.verify(20 + 1).matches


# -- threads ----------------------------------------------------------------


def test_device_shared_between_threads(dev: Device) -> None:
    errors: list[BaseException] = []

    def worker() -> None:
        try:
            for _ in range(20):
                assert dev.refresh_rate > 0
                assert len(dev.patterns) == 2
        except BaseException as exc:  # pragma: no cover - reported below
            errors.append(exc)

    threads = [threading.Thread(target=worker) for _ in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert not errors


# -- dev.arena ---------------------------------------------------------------


@pytest.mark.parametrize(
    ("rows", "cols", "name", "arena_id"),
    [(2, 10, "G6_2x10", 1), (4, 10, "G6_4x10", 6), (1, 10, "", 0)],
)
def test_arena_property(rows: int, cols: int, name: str, arena_id: int) -> None:
    with Device.open(simulate=FakeController(rows=rows, cols=cols)) as dev:
        assert dev.arena.name == name
        assert dev.arena.arena_id == arena_id
        assert dev.arena.pixel_shape == (rows * 20, cols * 20)
        assert not dev.arena.is_partial


def test_arena_id_reaches_pattern_header() -> None:
    with Device.open(simulate=True) as dev:
        h, w = dev.arena.pixel_shape
        p = Pattern.from_frames([[[0] * w for _ in range(h)]], arena=dev.arena)
        pid = dev.patterns.upload("ided.pat", p)
        assert dev.patterns.info(pid).arena_id == 1


def test_arena_property_on_old_firmware() -> None:
    ctrl = FakeController(capabilities=Capability.G6_MODE)
    with (
        Device.open(simulate=ctrl) as dev,
        pytest.raises(DeviceError, match="arena_shape"),
    ):
        dev.arena  # noqa: B018
    with Device.open(simulate=ctrl, arena_shape=(2, 10)) as dev:
        assert dev.arena.name == "G6_2x10"


# -- pattern-name cache -------------------------------------------------------


@pytest.fixture
def requests(dev: Device, monkeypatch: pytest.MonkeyPatch) -> list[int]:
    """Count the requests the device sends (one list entry per request)."""
    sent: list[int] = []
    original = dev._send

    def counting(req, **kwargs):  # type: ignore[no-untyped-def]
        sent.append(1)
        return original(req, **kwargs)

    monkeypatch.setattr(dev, "_send", counting)
    return sent


def test_cache_off_reads_the_card_for_each_lookup(
    dev: Device, requests: list[int]
) -> None:
    assert not dev.patterns.cache
    assert dev.patterns.find("demo_gs2") == 2
    assert len(requests) == 3  # count + two names


def test_cache_on_makes_lookups_one_request(dev: Device, requests: list[int]) -> None:
    dev.patterns.cache = True  # reads the names now
    assert len(requests) == 3
    requests.clear()
    assert dev.patterns.find("DEMO_GS2") == 2
    assert len(requests) == 1  # just the check of the cached id
    dev.patterns.cache = False
    assert not dev.patterns.cache


def test_cache_follows_library_changes(dev: Device, requests: list[int]) -> None:
    dev.patterns.cache = True
    dev.patterns.upload("a_first.pat", make_test_pattern(2, 10, 3))  # ids shift
    requests.clear()
    assert dev.patterns.find("demo_gs2") == 3
    assert dev.patterns.find("a_first") == 1
    assert len(requests) == 2
    dev.patterns.rename(1, "z_last.pat")
    assert dev.patterns.find("z_last") == 3
    dev.patterns.delete(3)
    assert dev.patterns.find("z_last") is None
    dev.patterns.format_card()
    assert dev.patterns.find("demo_gs2") is None


def test_cache_survives_changes_made_elsewhere(
    dev: Device, ctrl: FakeController
) -> None:
    dev.patterns.cache = True
    # Changed behind the library's back: ids of both demo patterns shift.
    ctrl.files["a_new.pat"] = make_test_pattern(2, 10, 3)
    assert dev.patterns.find("demo_gs2") == 3  # check fails, names re-read
    ctrl.files["b_other.pat"] = make_test_pattern(2, 10, 4)
    assert dev.patterns.find("b_other") == 2  # not cached: re-read
    del ctrl.files["demo_gs2.pat"]
    del ctrl.files["demo_gs16.pat"]
    assert dev.patterns.find("b_other") == 2
    dev.start_trial("a_new", frame_rate=10)
    assert dev.frame_position.frame_count == 3


def test_cache_from_open_and_after_reconnect(ctrl: FakeController) -> None:
    with Device.open(simulate=ctrl, cache_patterns=True) as dev:
        assert dev.patterns.cache
        dev.reset()
        ctrl.files["a_new.pat"] = make_test_pattern(2, 10, 3)
        dev.reconnect(timeout=2)
        assert dev.patterns._names == ["a_new.pat", "demo_gs16.pat", "demo_gs2.pat"]


# -- stray input held by the controller --------------------------------------


@pytest.fixture
def quick_resync(monkeypatch: pytest.MonkeyPatch) -> None:
    """Shorter waits: the simulator answers at once."""
    from arena_interface import messages

    monkeypatch.setattr(messages, "DEFAULT_TIMEOUT", 0.1)
    # Longer than the 20 ms for which a controller ignores input after a
    # byte it cannot read: tries that follow faster would all be ignored.
    monkeypatch.setattr(device_module, "RESYNC_TIMEOUT", 0.03)


@pytest.mark.parametrize(
    "junk",
    [
        b" G6 arena controller fw 1",  # echoed start-up text (seen on hardware)
        b"\x31x",  # the longest binary command: 48 more bytes needed
        b"2\x10\x00",  # a stream-frame header waiting for 16 bytes
        b"+GCAP\r",  # a modem probe
    ],
)
@pytest.mark.usefixtures("quick_resync")
def test_open_clears_stray_input_held_by_the_controller(
    ctrl: FakeController, junk: bytes, caplog: pytest.LogCaptureFixture
) -> None:
    ctrl.feed(junk)  # received before we connect; the controller waits for more
    caplog.set_level("INFO", logger="arena_interface.device")
    with Device.open(simulate=ctrl) as dev:
        assert Capability.G6_MODE in dev.capabilities
        assert dev.patterns.find("demo_gs2") == 2  # later exchanges are in step
    assert "extra request" in caplog.text


def test_open_without_stray_input_needs_no_retries(
    ctrl: FakeController, caplog: pytest.LogCaptureFixture
) -> None:
    caplog.set_level("INFO", logger="arena_interface.device")
    with Device.open(simulate=ctrl):
        pass
    assert "extra request" not in caplog.text


@pytest.mark.connect_wait  # the wait as the library has it
@pytest.mark.usefixtures("quick_resync")
def test_open_does_not_complete_a_command_that_was_cut_off(
    ctrl: FakeController,
    monkeypatch: pytest.MonkeyPatch,
    caplog: pytest.LogCaptureFixture,
) -> None:
    """The first request must not become the last bytes of a stored write."""
    day = datetime.date(2027, 1, 5)
    cut_off = m.set_panel_info(1, 6, 123456, day).frame[:-2]
    ctrl.feed(cut_off)
    caplog.set_level("INFO", logger="arena_interface")
    with Device.open(simulate=ctrl) as dev:
        # The controller dropped the command during the wait.
        assert dev.panels.label(1).serial == 1001
    assert "extra request" not in caplog.text and "stale" not in caplog.text
    assert not any(frame[1] == Opcode.SET_PANEL_INFO for frame in ctrl.received)
    # What the wait prevents: without it the request, 01 C2, is taken for
    # the date, and the label is stored. The log shows a reply nobody asked
    # for.
    monkeypatch.setattr(device_module, "CONNECT_QUIET", 0.0)
    hasty = FakeController()
    started = time.monotonic()
    hasty._clock = lambda: started  # however long this test is held up
    hasty.feed(cut_off)
    caplog.clear()
    with Device.open(simulate=hasty) as dev:
        label = dev.panels.label(1)
        assert label.serial == 123456 and label.date not in (None, day)
    assert "skipping stale response for 0xd9" in caplog.text


@pytest.mark.usefixtures("quick_resync")
def test_open_gives_up_on_a_silent_controller(ctrl: FakeController) -> None:
    ctrl.muted = True
    with pytest.raises(DeviceTimeout, match="27 tries"):
        Device.open(simulate=ctrl)


# -- the panels as a fleet ---------------------------------------------------


def test_panel_inventory_reads_every_page() -> None:
    ctrl = FakeController(rows=4, cols=10)
    with Device.open(simulate=ctrl) as dev:
        inv = dev.panels.inventory()
        assert inv.complete and inv.settled and len(inv.entries) == 40
        assert inv.present == tuple(range(1, 41))
        ctrl.absent_panels = {35}
        inv = dev.panels.scan()
        assert inv.complete and inv.absent == (35,)
        assert inv.entries[34].status is PanelStatus.ABSENT
        assert dev.panels.scan(PanelScan.FINGERPRINT).fingerprints.keys() == set(
            range(1, 41)
        ) - {35}


def test_panel_inventory_is_read_again_when_a_scan_falls_between_pages() -> None:
    ctrl = FakeController(rows=4, cols=10)
    old = testing._HANDLERS[0xD1]
    calls: list[bytes] = []

    def rescan_once(self: FakeController, p: bytes) -> bytes:
        calls.append(p)
        if len(calls) == 2:  # between page 1 and page 2 of the first read
            self._scan_presence()
        return old(self, p)

    with Device.open(simulate=ctrl) as dev:
        testing._HANDLERS[0xD1] = rescan_once
        try:
            inv = dev.panels.inventory()
        finally:
            testing._HANDLERS[0xD1] = old
        assert inv.complete and len(calls) == 4  # two pages, twice
        assert [e.panel for e in inv.entries] == list(range(1, 41))


def test_panel_inventory_that_never_holds_still_is_an_error() -> None:
    ctrl = FakeController(rows=4, cols=10)
    old = testing._HANDLERS[0xD1]

    def always_rescan(self: FakeController, p: bytes) -> bytes:
        self._scan_presence()
        return old(self, p)

    with Device.open(simulate=ctrl) as dev:
        testing._HANDLERS[0xD1] = always_rescan
        try:
            with pytest.raises(ProtocolError, match="changed while it was read"):
                dev.panels.inventory()
        finally:
            testing._HANDLERS[0xD1] = old


def test_a_panel_scan_is_not_mixed_with_another_thread_s_scan() -> None:
    """Two threads scan a 40-panel arena: each gets the pages of its own scan."""
    ctrl = FakeController(rows=4, cols=10)
    old = testing._HANDLERS[0xD1]
    second_page = threading.Event()
    other_done = threading.Event()
    results: dict[str, object] = {}

    def slow_second_page(self: FakeController, p: bytes) -> bytes:
        if p and not second_page.is_set():
            second_page.set()
            other_done.wait(0.3)  # the other thread tries to get in here
        return old(self, p)

    with Device.open(simulate=ctrl) as dev:

        def other() -> None:
            second_page.wait(2)
            results["other"] = dev.panels.scan()
            other_done.set()

        testing._HANDLERS[0xD1] = slow_second_page
        thread = threading.Thread(target=other)
        thread.start()
        try:
            mine = dev.panels.scan()
        finally:
            thread.join(5)
            testing._HANDLERS[0xD1] = old
        theirs = results["other"]
        assert isinstance(theirs, PanelInventory)
        # The other scan came after mine was read whole, not between its pages.
        assert mine.complete and theirs.complete
        assert theirs.scan_id == (mine.scan_id + 1) & 0xFF


def test_waiting_for_a_sweep(dev: Device, ctrl: FakeController) -> None:
    ctrl.sweep_reads = 3
    assert not dev.panels.scan(PanelScan.FINGERPRINT).settled
    reads = 1
    while not dev.panels.inventory().settled:
        reads += 1
    assert reads == 3
    before = dev.panels.identity_summary().sweep_id
    dev.panels.scan(PanelScan.IDENTITY)
    summary = dev.panels.identity_summary()
    assert summary.running and summary.sweep_id == before + 1
    while not (summary := dev.panels.identity_summary()).completed:
        pass
    assert summary.sweep_id == before + 1 and summary.panels_read == 20


def test_panel_identity_reply_check_and_tail(dev: Device, ctrl: FakeController) -> None:
    assert not dev.panels.identity_summary().completed
    dev.panels.scan(PanelScan.IDENTITY)
    assert dev.panels.identity_summary().panels_read == 20
    label = dev.panels.identity(4).label
    assert label is not None and label.serial == 1004
    dev.all_on()
    time.sleep(0.03)
    stats = dev.panels.reply_stats()
    assert stats.check_on and stats.checked > 0 and stats.bad == 0
    assert dev.panels.set_reply_check(clear=True).checked < stats.checked
    assert not dev.panels.set_reply_check(False).check_on
    assert dev.panels.tail().rows[0].temperature_c == 30.0
    counts = dev.panels.reply_counts(3)  # allowed while the display runs
    assert counts.panel == 3 and counts.addressed and counts.bad == 0
    record = dev.panels.tail_record(3)
    assert record.temperature_c == 31.2 and record.flags == 0
    with pytest.raises(CommandError, match="out of range"):
        dev.panels.reply_counts(21)
    with pytest.raises(CommandError, match="Stop display"):
        dev.panels.scan()
    with pytest.raises(CommandError, match="Stop display") as refused:
        dev.panels.diagnostics(3)
    assert refused.value.status == ErrorCode.DISPLAY_ACTIVE
    dev.stop()
    diag = dev.panels.diagnostics(3)  # asks the panel: the display is stopped
    assert diag.temperature_c == 31.2 and diag.messages > 0
    assert (diag.panel_status, diag.errors_shown, diag.scan_faults) == (0, 0, 0)
    assert ctrl.received[-1] == m.get_panel_diag(3).frame  # nothing after it


def test_panel_without_a_reply_gets_dark_frames(
    dev: Device, ctrl: FakeController
) -> None:
    """A panel that may wait to be read is sent dark frames before the error."""
    ctrl.absent_panels = {4}
    with pytest.raises(CommandError, match="no valid reply") as silent:
        dev.panels.diagnostics(4)
    assert silent.value.status == 1 and silent.value.message.endswith("00" * 24)
    assert ctrl.received[-2:] == [m.get_panel_diag(4).frame, m.all_off().frame]
    # Another refusal sends nothing more.
    with pytest.raises(CommandError, match="out of range"):
        dev.panels.diagnostics(21)
    assert ctrl.received[-1] == m.get_panel_diag(21).frame


def test_panel_query_without_a_reply_gets_dark_frames(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """No reply from the controller: the panel may wait to be read all the same."""
    monkeypatch.setattr(m, "PANEL_READ_TIMEOUT", 0.05)
    ctrl.response_delay = 0.6
    with pytest.raises(DeviceTimeout) as lost:
        dev.panels.diagnostics(4)
    # The dark frames were sent (after the marker request that follows a
    # timeout), and their reply came after the late one.
    assert ctrl.received[-3:] == [
        m.get_panel_diag(4).frame,
        m.get_firmware_version().frame,
        m.all_off().frame,
    ]
    assert not getattr(lost.value, "__notes__", [])
    ctrl.response_delay = 0.0
    assert dev.panels.diagnostics(5).temperature_c == 32.4


def test_panel_commands_are_not_sent_to_firmware_without_them() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.PANEL_INVENTORY)
    with Device.open(simulate=ctrl) as dev:
        assert dev.panels.inventory().complete
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="PANEL_IDENTITY"):
            dev.panels.scan(PanelScan.IDENTITY)
        with pytest.raises(UnsupportedCommand, match="PANEL_IDENTITY"):
            dev.panels.identity(1)
        with pytest.raises(UnsupportedCommand, match="PANEL_REPLY_CHECK"):
            dev.panels.reply_stats()
        with pytest.raises(UnsupportedCommand, match="PANEL_TAIL"):
            dev.panels.tail()
        with pytest.raises(UnsupportedCommand, match="PANEL_REPLY_CHECK"):
            dev.panels.reply_counts(1)
        with pytest.raises(UnsupportedCommand, match="PANEL_TAIL"):
            dev.panels.tail_record(1)
        with pytest.raises(UnsupportedCommand, match="PANEL_DIAG"):
            dev.panels.diagnostics(1)
        assert len(ctrl.received) == sent and ctrl.panel_queries == []
        assert ctrl.state is ArenaState.ALL_OFF


# -- reading a file of the card in blocks ------------------------------------


def test_download_in_blocks_is_the_same_file(dev: Device, ctrl: FakeController) -> None:
    data = make_test_pattern(2, 10, 3)
    new_id = dev.patterns.upload("b_stripes.pat", data)
    sent = len(ctrl.received)
    assert dev.patterns.download(new_id, blocks=True) == data
    blocks = [f for f in ctrl.received[sent:] if f[1] == 0x8C]
    assert len(blocks) == -(-len(data) // 184)  # the last block ends the file
    assert dev.patterns.download("b_stripes", blocks=True) == dev.patterns.download(
        new_id
    )


def test_manifest(dev: Device, ctrl: FakeController) -> None:
    with pytest.raises(CommandError) as excinfo:
        dev.patterns.manifest()
    assert excinfo.value.status == ErrorCode.SD_FILE_ERROR
    ctrl.files["MANIFEST.bin"] = bytes(range(256)) * 3
    ctrl.files["MANIFEST.txt"] = b"three patterns\n"
    assert dev.patterns.manifest() == bytes(range(256)) * 3
    assert dev.patterns.manifest(text=True) == b"three patterns\n"
    ctrl.files["MANIFEST.txt"] = b""
    assert dev.patterns.manifest(text=True) == b""


@contextlib.contextmanager
def _patched_block(handler: Any) -> Iterator[None]:
    """The simulated controller answers 0x8C with ``handler(self, p, old)``."""
    old = testing._HANDLERS[0x8C]
    testing._HANDLERS[0x8C] = lambda self, p: handler(self, p, old)
    try:
        yield
    finally:
        testing._HANDLERS[0x8C] = old


def test_block_read_by_name_follows_the_file_when_the_list_changes(
    dev: Device, ctrl: FakeController
) -> None:
    # A file sorted before it is added between two blocks: the id of
    # demo_gs2.pat moves from 2 to 3, and id 2 now names another file.
    data = ctrl.files["demo_gs2.pat"]
    assert dev.patterns.find("demo_gs2") == 2
    calls: list[bytes] = []

    def add_once(self: FakeController, p: bytes, old: Any) -> bytes:
        calls.append(p)
        if len(calls) == 2:
            self.files["demo_gs1.pat"] = make_test_pattern(2, 10, 5)
        return old(self, p)

    with _patched_block(add_once):
        assert dev.patterns.download("demo_gs2", blocks=True) == data
    assert ctrl.pattern_names.index("demo_gs2.pat") == 2  # id 3 now
    assert struct.unpack("<H", calls[-1][:2])[0] == 3  # read under its new id


def test_block_read_by_name_does_not_trust_names_read_earlier(
    dev: Device, ctrl: FakeController
) -> None:
    assert dev.patterns.find("demo_gs2") == 2  # the names are now cached
    ctrl.files["demo_gs1.pat"] = make_test_pattern(2, 10, 5)  # card changed
    data = ctrl.files["demo_gs2.pat"]
    assert dev.patterns.download("demo_gs2.pat", blocks=True) == data


def test_block_read_by_id_fails_when_the_files_change(
    dev: Device, ctrl: FakeController
) -> None:
    calls: list[bytes] = []

    def change_once(self: FakeController, p: bytes, old: Any) -> bytes:
        calls.append(p)
        if len(calls) == 2:
            self.files["demo_gs1.pat"] = make_test_pattern(2, 10, 5)
        return old(self, p)

    with (
        _patched_block(change_once),
        pytest.raises(ProtocolError, match="may name another file"),
    ):
        dev.patterns.download(2, blocks=True)
    assert len(calls) == 2  # not read again: the id may be of another file


def test_block_read_gives_up_when_the_files_keep_changing(
    dev: Device, ctrl: FakeController
) -> None:
    ctrl.files["MANIFEST.bin"] = bytes(400)
    calls: list[bytes] = []

    def always_change(self: FakeController, p: bytes, old: Any) -> bytes:
        calls.append(p)
        self._files_changed()
        return old(self, p)

    with _patched_block(always_change):
        with pytest.raises(ProtocolError, match="changed while"):
            dev.patterns.download("demo_gs2", blocks=True)
        assert len(calls) == 2 * 3  # three tries of two blocks each
        with pytest.raises(ProtocolError, match="changed while"):
            dev.patterns.manifest()


def test_block_read_refuses_a_file_that_changes_size(
    dev: Device, ctrl: FakeController
) -> None:
    calls: list[bytes] = []

    def grows(self: FakeController, p: bytes, old: Any) -> bytes:
        calls.append(p)
        reply = bytearray(old(self, p))
        if len(calls) == 2:  # same file list number, another size
            reply[3:7] = struct.pack("<I", struct.unpack("<I", reply[3:7])[0] + 184)
        return bytes(reply)

    with _patched_block(grows), pytest.raises(ProtocolError, match="may name another"):
        dev.patterns.download(1, blocks=True)


def test_block_read_refuses_a_short_block_and_another_offset(
    dev: Device, ctrl: FakeController
) -> None:
    def short(self: FakeController, p: bytes, old: Any) -> bytes:
        return old(self, p[:6] + bytes([100]))  # 100 bytes where 184 are due

    with _patched_block(short), pytest.raises(ProtocolError, match="100 bytes at"):
        dev.patterns.download(1, blocks=True)

    def empty(self: FakeController, p: bytes, old: Any) -> bytes:
        return old(self, p[:6] + bytes([0]))  # no progress: must not loop

    with _patched_block(empty), pytest.raises(ProtocolError, match="0 bytes at"):
        dev.patterns.download(1, blocks=True)

    def shifted(self: FakeController, p: bytes, old: Any) -> bytes:
        idx, offset, want = struct.unpack("<HIB", p)
        return old(self, struct.pack("<HIB", idx, offset + 4, want))

    with _patched_block(shifted), pytest.raises(ProtocolError, match="got file 1 at"):
        dev.patterns.download(1, blocks=True)


def test_block_read_takes_pattern_ids_only(dev: Device, ctrl: FakeController) -> None:
    sent = len(ctrl.received)
    for bad in (0, 0xFF00, 0xFF01):
        with pytest.raises(ValueError, match="pattern ids"):
            dev.patterns.download(bad, blocks=True)
    assert len(ctrl.received) == sent


def test_block_read_refuses_a_reply_of_another_request(
    dev: Device, ctrl: FakeController
) -> None:
    old = testing._HANDLERS[0x8C]

    def other_file(self: FakeController, p: bytes) -> bytes:
        return old(self, bytes([2, 0]) + p[2:])  # answers for pattern 2

    testing._HANDLERS[0x8C] = other_file
    try:
        with pytest.raises(ProtocolError, match="got file 2"):
            dev.patterns.download(1, blocks=True)
    finally:
        testing._HANDLERS[0x8C] = old


def test_block_read_is_not_sent_to_firmware_without_it() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES)
    with Device.open(simulate=ctrl) as dev:
        sent = len(ctrl.received)
        with pytest.raises(UnsupportedCommand, match="PATTERN_BLOCK_READ"):
            dev.patterns.download(1, blocks=True)
        with pytest.raises(UnsupportedCommand, match="PATTERN_BLOCK_READ"):
            dev.patterns.manifest()
        with pytest.raises(UnsupportedCommand, match="PATTERN_BLOCK_READ"):
            dev.patterns.download("demo_gs2", blocks=True)  # no name lookup
        with pytest.raises(UnsupportedCommand, match="PATTERN_BLOCK_READ"):
            dev.patterns.download("no_such_file", blocks=True)
        assert len(ctrl.received) == sent
        assert dev.patterns.download(1) == ctrl.files[ctrl.pattern_names[0]]


# -- a pattern with more rows than the controller drives ----------------------


def test_upload_accepts_a_pattern_with_more_rows() -> None:
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    with Device.open(simulate=ctrl) as dev:
        tall = dev.patterns.upload("tall.pat", make_test_pattern(4, 10, 2))
        dev.start_trial(tall, TrialMode.OPEN_LOOP, frame_rate=0, duration=0.2)
        assert ctrl.state is ArenaState.OPEN_LOOP
        dev.stop()
        with pytest.raises(ValueError, match="1x10"):  # fewer rows
            dev.patterns.upload("short.pat", make_test_pattern(1, 10, 2))
        with pytest.raises(ValueError, match="4x12"):  # other columns
            dev.patterns.upload("wide.pat", make_test_pattern(4, 12, 2))


def test_upload_refuses_a_pattern_with_more_rows_without_the_feature() -> None:
    ctrl = FakeController(
        rows=2, cols=10, build_rows=4, features=Feature.RANGE | Feature.MODES
    )
    with Device.open(simulate=ctrl) as dev, pytest.raises(ValueError, match="4x10"):
        dev.patterns.upload("tall.pat", make_test_pattern(4, 10, 2))


def test_upload_takes_a_taller_pattern_object_as_it_takes_its_bytes() -> None:
    data = make_test_pattern(4, 10, 2)
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    with Device.open(simulate=ctrl) as dev:
        dev.patterns.upload("tall.pat", Pattern.from_bytes(data))
        assert ctrl.files["tall.pat"] == data  # not fitted: stored as it is
    old = FakeController(
        rows=2, cols=10, build_rows=4, features=Feature.RANGE | Feature.MODES
    )
    with Device.open(simulate=old) as dev:
        with pytest.raises(ValueError):
            dev.patterns.upload("tall.pat", Pattern.from_bytes(data))
        assert "tall.pat" not in old.files


def test_upload_refuses_more_panels_than_a_pattern_file_holds() -> None:
    # 5 x 10 = 50 panels: the right columns and more rows, but no controller
    # plays a file of more than 48 panels.
    data = bytearray(make_test_pattern(4, 10, 1))
    block = (len(data) - 18 - 4 - 2) // 40
    frame = bytearray(data[18 : 18 + 4 + 40 * block] + data[22 : 22 + 10 * block])
    data[8] = 5
    whole = bytes(data[:18]) + bytes(frame)
    whole += struct.pack("<H", crc16_ccitt_false(bytes(frame)))
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    with Device.open(simulate=ctrl) as dev:
        mine = dev.patterns.upload("mine.pat", make_test_pattern(2, 10, 2))
        kept = ctrl.files["mine.pat"]
        sent = len(ctrl.received)
        with pytest.raises(ValueError):
            dev.patterns.upload("mine.pat", whole, overwrite=True)
        assert len(ctrl.received) == sent and ctrl.files["mine.pat"] == kept
        assert dev.patterns.find("mine") == mine


# -- what a recovery that fails must leave alone ------------------------------


def test_panel_query_that_was_not_sent_gets_no_dark_frames(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The controller does not answer after a timeout: the display stays."""
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.1)
    dev.all_on()
    ctrl.muted = True
    with pytest.raises(DeviceTimeout):
        dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
    sent = len(ctrl.received)
    with pytest.raises(DeviceTimeout, match="does not answer") as lost:
        dev.panels.diagnostics(4)
    # One marker, and neither the query nor the dark frames.
    assert ctrl.received[sent:] == [m.get_firmware_version().frame]
    assert not getattr(lost.value, "__notes__", [])
    assert ctrl.state is ArenaState.ALL_ON


def test_failure_of_an_earlier_stop_is_not_taken_for_this_ones(
    ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.2)
    with Device.open(simulate=ctrl) as dev:
        dev.io.analog_out = 2500
        dev.all_on()
        ctrl.analog_out_fault = True
        ctrl.response_delay = 1.0  # every reply comes a second late
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.stop_display().frame, timeout=0.05)
        # The reply that comes is the first stop's, with its failure. What
        # this stop did is not known: a timeout, not a command error.
        with pytest.raises(DeviceTimeout, match="may be the one to an earlier stop"):
            dev.stop()
        ctrl.response_delay = 0.0
        ctrl.analog_out_fault = False
        time.sleep(1.1)  # the late replies come in
        assert dev.refresh_rate == 400
        dev.stop()  # confirmed again


def test_row_change_that_was_not_sent_leaves_the_pattern_open(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.1)
    ctrl = FakeController(rows=4, cols=10)
    ctrl.files["four.pat"] = make_test_pattern(4, 10, 5)
    with Device.open(simulate=ctrl) as dev:
        dev.patterns.refresh()
        dev.show_pattern("four")
        dev.all_off()
        ctrl.response_delay = 0.5
        with pytest.raises(DeviceTimeout):
            dev.send_raw(m.get_refresh_rate().frame, timeout=0.05)
        sent = len(ctrl.received)
        # The marker is not answered in time: the command is not sent.
        with pytest.raises(DeviceTimeout, match="does not answer"):
            dev.set_active_rows(2)
        with pytest.raises(DeviceTimeout, match="does not answer"):
            dev.send_raw(m.set_active_rows(2).frame)
        assert m.set_active_rows(2).frame not in ctrl.received[sent:]
        # Not known (a raw command was sent), which is not "closed".
        assert dev._frame_count is None and not dev._rows_stale
        ctrl.response_delay = 0.0
        time.sleep(0.6)  # the late replies come in
        dev.show_frame(1)  # the pattern still counts as open
        assert ctrl.received[-1] == m.set_frame_position(1).frame
        assert dev.arena_shape == (4, 10)


def test_frame_count_is_asked_again_after_a_change_to_the_card(
    dev: Device, ctrl: FakeController
) -> None:
    """The controller can close the pattern when the card changes."""

    def show() -> None:
        dev.show_pattern(1)
        dev.all_off()
        assert dev._frame_count

    show()
    dev.patterns.upload("more.pat", dev.patterns.download(1))
    assert dev._frame_count is None
    show()
    dev.patterns.upload("more.pat", dev.patterns.download(1), overwrite=True)
    assert dev._frame_count is None
    show()
    dev.patterns.rename("more.pat", "other.pat")
    assert dev._frame_count is None
    show()
    dev.patterns.delete("other.pat")
    assert dev._frame_count is None
    sent = len(ctrl.received)
    with contextlib.suppress(ValueError):  # whether or not it is still open
        dev.show_frame(0)
    assert ctrl.received[sent] == m.get_health().frame  # asked, not assumed
    show()
    dev.patterns.format_card()
    assert dev._frame_count is None


# -- panel settings -----------------------------------------------------------

_TABLE = (7700, 9900, 16100, 11300)  # the table a panel's firmware starts with
_OTHER = (5000, 6000, 7000, 8000)


def test_panel_settings_are_read_from_the_panel(
    dev: Device, ctrl: FakeController
) -> None:
    scan = dev.panels.scan_settings(3)
    assert scan.applied and (scan.active_mode, scan.active_windows) == (1, _TABLE)
    trigger = dev.panels.trigger_settings(3)
    assert not trigger.table_set and trigger.windows == (2567, 3300, 5367, 3767)
    label = dev.panels.label(3)
    assert (label.panel_type, label.serial) == (5, 1003)
    assert label.date == datetime.date(2026, 12, 19)
    assert ctrl.received[-3:] == [
        m.get_panel_bank_windows(3).frame,
        m.get_panel_bank_windows(3, 1).frame,
        m.get_panel_bank_windows(3, 2).frame,
    ]
    assert ctrl.panel_queries == [3, 3, 3]
    # What the last sweep read is the same.
    dev.panels.scan(PanelScan.IDENTITY)
    assert dev.panels.identity(3).scan == scan


def test_panel_settings_of_a_panel_without_a_reply(
    dev: Device, ctrl: FakeController
) -> None:
    """The panel may wait to be read: dark frames follow, as for diagnostics."""
    ctrl.panels_without_settings = {4}
    for read in (
        dev.panels.scan_settings,
        dev.panels.trigger_settings,
        dev.panels.label,
    ):
        sent = len(ctrl.received)
        with pytest.raises(CommandError, match="no valid reply"):
            read(4)
        assert len(ctrl.received) == sent + 2
        assert ctrl.received[-1] == m.all_off().frame
    # Panel firmware with the scan table only: the other pages are refused
    # by the library, which knows the page by its format.
    ctrl.panels_without_pages = {5}
    assert dev.panels.scan_settings(5).active_windows == _TABLE
    with pytest.raises(ProtocolError, match="does not have this page"):
        dev.panels.trigger_settings(5)
    with pytest.raises(ProtocolError, match="does not have this page"):
        dev.panels.label(5)


def test_set_and_erase_panel_tables(dev: Device, ctrl: FakeController) -> None:
    written = dev.panels.set_scan_table(1, 4, 0, _OTHER)
    assert written.ok and (written.first, written.last) == (1, 4)
    assert ctrl.received[-1] == m.set_panel_bank_windows(1, 4, 0, _OTHER).frame
    scan = dev.panels.scan_settings(2)
    assert (scan.active_mode, scan.active_windows) == (0, _OTHER)
    assert scan.stored_windows is None
    assert dev.panels.set_scan_table(
        1, 4, PanelScanMode.BANK_WINDOWS, _OTHER, store=True
    ).ok
    assert dev.panels.scan_settings(2).stored_windows == _OTHER
    assert dev.panels.erase_scan_table(1, 4).ok
    assert dev.panels.scan_settings(2).active_is_build_default
    # The Triggered table, and the edge that every call sets with it.
    windows = (1000, 2000, 0, 0)
    assert dev.panels.set_trigger_table(1, 4, windows, rising_edge=True).ok
    trigger = dev.panels.trigger_settings(4)
    assert trigger.table_set and trigger.rising_edge and trigger.windows == windows
    assert dev.panels.set_trigger_table(1, 4, windows, rising_edge=False).ok
    assert not dev.panels.trigger_settings(4).rising_edge
    assert dev.panels.erase_trigger_table(1, 4).ok
    assert not dev.panels.trigger_settings(4).table_set
    # Checked before anything is sent.
    sent = len(ctrl.received)
    with pytest.raises(ValueError, match="at most 48000"):
        dev.panels.set_scan_table(1, 4, 1, (20000, 20000, 8000, 1))
    with pytest.raises(ValueError, match="window"):
        dev.panels.set_trigger_table(1, 4, (45001, 0, 0, 0), rising_edge=False)
    with pytest.raises(ValueError, match="four on-times"):
        dev.panels.set_scan_table(1, 4, 1, (1, 2, 3))
    with pytest.raises(ValueError, match="last must not be before first"):
        dev.panels.erase_scan_table(4, 1)
    with pytest.raises(TypeError, match="store"):
        dev.panels.set_scan_table(1, 4, 1, _OTHER, store="no")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="mode must be one of"):
        # Another enumeration's 0 is not a scan mode.
        dev.panels.set_scan_table(1, 4, PanelDisplayMode.ONESHOT, _OTHER)
    with pytest.raises(TypeError, match="rising_edge"):
        # Every call sets the edge with the table: say which.
        dev.panels.set_trigger_table(1, 4, windows)  # type: ignore[call-arg]
    assert len(ctrl.received) == sent
    # Refused by the controller: a range beyond the arena, a display that runs.
    with pytest.raises(CommandError, match="Panel range out of range"):
        dev.panels.set_scan_table(1, 21, 1, _OTHER)
    dev.all_on()
    with pytest.raises(CommandError, match="Stop display") as busy:
        dev.panels.set_trigger_table(1, 4, windows, rising_edge=False)
    assert busy.value.status == ErrorCode.DISPLAY_ACTIVE
    dev.all_off()


def test_panel_label(dev: Device, ctrl: FakeController) -> None:
    date = datetime.date(2027, 1, 5)
    written = dev.panels.set_label(7, 6, 123456, date)
    assert written.ok and written.results == (PanelWriteResult.OK,)
    label = dev.panels.label(7)
    assert (label.panel_type, label.serial, label.date) == (6, 123456, date)
    assert dev.panels.set_label(7, 6, 5).ok
    assert dev.panels.label(7).date is None
    assert dev.panels.erase_label(7, 8).ok
    assert not dev.panels.label(8).has_label
    sent = len(ctrl.received)
    with pytest.raises(ValueError, match="date"):
        dev.panels.set_label(7, 6, 5, datetime.date(1999, 12, 31))
    with pytest.raises(TypeError, match="date"):
        dev.panels.set_label(7, 6, 5, "2027-01-05")  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="serial"):
        dev.panels.set_label(7, 6, 2**32)
    assert len(ctrl.received) == sent


def test_panel_write_reports_each_panel(dev: Device, ctrl: FakeController) -> None:
    """The call returns when panels did not take the setting: read the result."""
    ctrl.panels_without_pages = {2}
    ctrl.panel_store_fails = {3}
    written = dev.panels.set_trigger_table(1, 4, _OTHER, rising_edge=False, store=True)
    assert not written.ok
    assert written.failed == {
        2: PanelWriteResult.PANEL_ERROR,
        3: PanelWriteResult.STORE_FAILED,
    }
    assert (
        ctrl.received[-1]
        == m.set_panel_trig_windows(1, 4, _OTHER, rising_edge=False, store=True).frame
    )
    # A panel that gave no valid reply may wait to be read: dark frames.
    ctrl.absent_panels = {4}
    written = dev.panels.set_scan_table(4, 5, 1, _OTHER)
    assert written.failed == {4: PanelWriteResult.NO_REPLY}
    assert ctrl.received[-1] == m.all_off().frame
    # What an identity sweep read of these panels is void after a write.
    ctrl.absent_panels = ctrl.panels_without_pages = set()
    dev.panels.scan(PanelScan.IDENTITY)
    assert dev.panels.identity(1).read
    dev.panels.erase_scan_table(1, 1)
    assert dev.panels.identity(1).stale and dev.panels.identity(2).read


def test_panel_write_reply_of_an_earlier_write(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A late reply for another range is not taken for this write."""
    ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
    with pytest.raises(DeviceTimeout):
        dev.send_raw(m.set_panel_bank_windows(1, 2, 1, _OTHER).frame, timeout=0.05)
    ctrl.response_delay = 0.0
    # The answer to the marker comes after the late reply, which is dropped.
    assert dev.panels.set_scan_table(3, 4, 1, _OTHER).ok
    assert ctrl.received[-2] == m.get_firmware_version().frame
    # Without a marker the quiet line is all there is to go by. A reply
    # names its range and nothing else: one that came late for the same
    # panels would pass for the reply to another write to them. So no
    # write of the kind is sent until the connection is made anew.
    dev._transport.marker = dev._transport.marker_alt = None
    monkeypatch.setattr(m, "PANEL_WRITE_TIMEOUT", 0.05)
    ctrl.response_delay = 0.6
    with pytest.raises(DeviceTimeout):
        dev.panels.set_scan_table(1, 2, 1, _OTHER, store=True)
    ctrl.response_delay = 0.0
    monkeypatch.setattr(m, "PANEL_WRITE_TIMEOUT", 2.0)
    sent = len(ctrl.received)
    for write in (
        lambda: dev.panels.erase_scan_table(1, 2),
        lambda: dev.panels.set_scan_table(3, 4, 1, _OTHER),
    ):
        with pytest.raises(DeviceTimeout, match="Nothing was sent: connect again"):
            write()
    assert len(ctrl.received) == sent
    # The other kinds of write, and everything else, go on.
    assert dev.panels.set_trigger_table(1, 2, _OTHER, rising_edge=False).ok
    assert dev.panels.scan_settings(1).active_windows == _OTHER


def test_panel_query_is_not_sent_while_a_reply_is_in_doubt(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A page of settings does not name its panel: a late one would pass."""
    dev._transport.marker = dev._transport.marker_alt = None
    monkeypatch.setattr(m, "PANEL_READ_TIMEOUT", 0.05)
    ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
    with pytest.raises(DeviceTimeout):
        dev.panels.label(1)
    ctrl.response_delay = 0.0
    monkeypatch.setattr(m, "PANEL_READ_TIMEOUT", 2.0)
    sent = len(ctrl.received)
    for query in (
        lambda: dev.panels.label(2),
        lambda: dev.panels.scan_settings(2),
    ):
        with pytest.raises(DeviceTimeout, match="Nothing was sent: connect again"):
            query()
    assert len(ctrl.received) == sent
    # Queries of another command go on.
    assert dev.panels.diagnostics(2) is not None


def test_panel_query_after_a_timeout_with_a_marker(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The marker's answer says that the late page was dropped."""
    monkeypatch.setattr(m, "PANEL_READ_TIMEOUT", 0.05)
    ctrl.response_delay = 0.2
    with pytest.raises(DeviceTimeout):
        dev.panels.label(1)
    ctrl.response_delay = 0.0
    monkeypatch.setattr(m, "PANEL_READ_TIMEOUT", 2.0)
    assert dev.panels.label(2).serial == 1002
    assert dev.panels.label(3).serial == 1003


def test_panel_write_reply_that_cannot_be_read(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """What the panels took is not known: a note, and dark frames."""
    garbled = testing._resp(Opcode.SET_PANEL_BANK_WINDOWS, 0, bytes([1, 2, 5, 0]))
    monkeypatch.setattr(ctrl, "_write_panels", lambda *args: garbled)
    with pytest.raises(ProtocolError, match="panel write") as bad:
        dev.panels.set_scan_table(1, 2, 1, _OTHER)
    assert "may hold the setting in part" in "".join(bad.value.__notes__)
    assert ctrl.received[-1] == m.all_off().frame


def test_panel_write_reply_for_another_range(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The range of the reply is checked, whatever else guards the write."""
    dev._transport.marker = dev._transport.marker_alt = None
    monkeypatch.setattr(dev._transport, "reply_pending", lambda opcode: False)
    ctrl.response_delay = 0.6  # later than the 0.3 s the library waits
    with pytest.raises(DeviceTimeout):
        dev.send_raw(m.set_panel_bank_windows(1, 2, 1, _OTHER).frame, timeout=0.05)
    with pytest.raises(ProtocolError, match="asked for panels 3 to 4.*1 to 2"):
        dev.panels.set_scan_table(3, 4, 1, _OTHER)
    ctrl.response_delay = 0.0
    time.sleep(0.5)  # the reply to that write comes in
    dev.resync()
    assert dev.panels.set_scan_table(5, 6, 1, _OTHER).ok


def test_panel_write_without_a_reply_gets_dark_frames(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The controller may have written to some panels, and one may wait."""
    monkeypatch.setattr(m, "PANEL_WRITE_TIMEOUT", 0.05)
    ctrl.response_delay = 0.2
    with pytest.raises(DeviceTimeout) as lost:
        dev.panels.set_scan_table(1, 2, 1, _OTHER)
    ctrl.response_delay = 0.0
    assert "may hold the setting in part" in "".join(lost.value.__notes__)
    # After the marker, whose answer says that the late reply was dropped.
    assert ctrl.received[-2:] == [m.get_firmware_version().frame, m.all_off().frame]
    # A refusal is no reason for dark frames: they would end the display.
    dev.all_on()
    with pytest.raises(CommandError, match="Stop display"):
        dev.panels.set_scan_table(1, 2, 1, _OTHER)
    assert ctrl.received[-1] != m.all_off().frame
    assert ctrl._display_running()
    dev.all_off()


def test_panel_write_timeout_when_the_controller_stays_silent(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    """The dark frames are an attempt: no answer to the marker, none sent."""
    monkeypatch.setattr(m, "PANEL_WRITE_TIMEOUT", 0.05)
    monkeypatch.setattr("arena_interface.transport.MARKER_TIMEOUT", 0.2)
    ctrl.muted = True
    with pytest.raises(DeviceTimeout) as lost:
        dev.panels.set_scan_table(1, 2, 1, _OTHER)
    notes = "".join(lost.value.__notes__)
    assert "may hold the setting in part" in notes
    assert "The dark frames were not sent either" in notes
    assert ctrl.received[-1] == m.get_firmware_version().frame
    assert m.all_off().frame not in ctrl.received


def test_panel_write_result_is_kept_when_the_dark_frames_fail(
    dev: Device, ctrl: FakeController, monkeypatch: pytest.MonkeyPatch
) -> None:
    ctrl.absent_panels = {4}
    send = dev._send

    def no_dark_frames(req: m.Request, **kwargs: Any) -> Any:
        if req.opcode == Opcode.ALL_OFF:
            raise DeviceTimeout("no response to 0x00")
        return send(req, **kwargs)

    with monkeypatch.context() as patch:
        patch.setattr(dev, "_send", no_dark_frames)
        with pytest.raises(DeviceTimeout, match="0x00") as failed:
            dev.panels.set_scan_table(3, 5, 1, _OTHER)
    note = "".join(failed.value.__notes__)
    assert "The write itself was answered" in note
    assert "of panels 3 to 5, not as asked: panel 4 NO_REPLY" in note


def test_panel_settings_are_not_sent_to_firmware_without_them() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.PANEL_INVENTORY)
    with Device.open(simulate=ctrl) as dev:
        sent = len(ctrl.received)
        for call in (
            lambda: dev.panels.scan_settings(1),
            lambda: dev.panels.set_scan_table(1, 1, 1, _OTHER),
            lambda: dev.panels.erase_scan_table(1, 1),
        ):
            with pytest.raises(UnsupportedCommand, match="PANEL_WINDOWS"):
                call()
        for call in (
            lambda: dev.panels.trigger_settings(1),
            lambda: dev.panels.label(1),
            lambda: dev.panels.set_trigger_table(1, 1, _OTHER, rising_edge=False),
            lambda: dev.panels.erase_trigger_table(1, 1),
            lambda: dev.panels.set_label(1, 5, 1),
            lambda: dev.panels.erase_label(1, 1),
        ):
            with pytest.raises(UnsupportedCommand, match="PANEL_IDENTITY"):
                call()
        assert len(ctrl.received) == sent and ctrl.panel_queries == []
    # A command needs every feature it came with, not the latest alone: a
    # build that advertises the later one only is not sent it either. The
    # display that runs is left alone.
    pages = FakeController(features=Feature.PANEL_INVENTORY | Feature.PANEL_IDENTITY)
    with Device.open(simulate=pages) as dev:
        dev.all_on()
        sent = len(pages.received)
        for call in (
            lambda: dev.panels.trigger_settings(1),
            lambda: dev.panels.label(1),
        ):
            with pytest.raises(UnsupportedCommand, match="PANEL_WINDOWS"):
                call()
        assert len(pages.received) == sent and pages._display_running()
    edge = FakeController(
        features=Feature.PANEL_INVENTORY | Feature.PANEL_WINDOWS | Feature.RANGE
    )
    with Device.open(simulate=edge) as dev:
        dev.all_on()
        sent = len(edge.received)
        with pytest.raises(UnsupportedCommand, match="PANEL_IDENTITY"):
            dev.panels.set_trigger_table(1, 1, _OTHER, rising_edge=True)
        assert len(edge.received) == sent and edge._display_running()
    # The trigger edge came with the brightness range.
    old = Feature.PANEL_INVENTORY | Feature.PANEL_WINDOWS | Feature.PANEL_IDENTITY
    with Device.open(simulate=FakeController(features=old)) as dev:
        assert dev.panels.set_trigger_table(1, 1, _OTHER, rising_edge=False).ok
        with pytest.raises(UnsupportedCommand, match="RANGE"):
            dev.panels.set_trigger_table(1, 1, _OTHER, rising_edge=True)
