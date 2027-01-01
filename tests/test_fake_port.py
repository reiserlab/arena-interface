"""Behaviour of the simulated controller, driven through the real transport."""

from __future__ import annotations

import datetime
import json
import logging
import struct
import time
from collections.abc import Callable, Iterator
from dataclasses import replace
from pathlib import Path

import pytest

from arena_interface import DeviceDisconnected, DeviceTimeout, ProtocolError, testing
from arena_interface import messages as m
from arena_interface._crc import crc16_ccitt_false, crc32
from arena_interface.frame import (
    MAX_PLAIN_LENGTH,
    UNASKED,
    UNASKED_TEXT,
    Frame,
    FrameReader,
    Response,
    encode_frame,
)
from arena_interface.protocol import (
    DURING_UPLOAD,
    MANIFEST_BIN_INDEX,
    MANIFEST_TXT_INDEX,
    PATTERN_BLOCK_MAX,
    UPLOAD_CHUNK_MAX,
    UPLOAD_TARGET_FIRMWARE,
    AnalogCalMethod,
    AnalogCalPoint,
    AoMode,
    ArenaState,
    Capability,
    Dio34Mode,
    DioEdge,
    DioRole,
    ErrorCode,
    Feature,
    FirmwareFlag,
    GrayLevel,
    Opcode,
    OperatingMode,
    PanelDisplayMode,
    PanelInventoryFlag,
    PanelScan,
    PanelStatus,
    PanelWriteResult,
    PdState,
    RowsSource,
    TrialMode,
    panel_block_size,
    stream_frame_size,
)
from arena_interface.telemetry import (
    CommandRecord,
    StateKind,
    StateRecord,
    decode_telemetry_block,
)
from arena_interface.testing import FakeController, FakePort, make_test_pattern
from arena_interface.transport import Transport


@pytest.fixture
def ctrl() -> FakeController:
    return FakeController()


@pytest.fixture
def link(ctrl: FakeController) -> Iterator[Transport]:
    with Transport(FakePort(ctrl)) as t:
        yield t


def send(link: Transport, req: m.Request) -> Response:
    return link.request(req.opcode, req.body, timeout=req.timeout)


def ok(link: Transport, req: m.Request) -> bytes:
    return m.check(send(link, req)).payload


def raw(link: Transport, command: bytes) -> Response:
    """Send what the builders would not make: the opcode, then the arguments."""
    return link.request(command[0], command[1:])


def upload(link: Transport, target: int, data: bytes, chunk: int = 4096) -> Response:
    """Begin, chunks, commit: the commit's reply, or the first that is not OK."""
    reply = send(link, m.upload_begin(target, len(data), crc32(data)))
    for at in range(0, len(data), chunk):
        if not reply.ok:
            break
        reply = send(link, m.upload_chunk(at, data[at : at + chunk]))
    return send(link, m.upload_commit()) if reply.ok else reply


def download(link: Transport, index: int) -> bytes:
    """A file of the card, read in blocks."""
    data = bytearray()
    while True:
        block = m.decode_pattern_block(ok(link, m.get_pattern_block(index, len(data))))
        assert (block.index, block.offset) == (index, len(data))
        data += block.data
        if len(data) == block.file_size:
            return bytes(data)
        assert block.data, "a block without bytes before the end of the file"


def frames(data: bytes) -> list[Frame]:
    """The frames in bytes the controller sent; nothing else may be there."""
    reader = FrameReader()
    reader.feed(data)
    found = []
    while (frame := reader.next()) is not None:
        found.append(frame)
    assert reader.discarded == 0 and len(reader) == 0
    return found


# -- identity ---------------------------------------------------------------


def test_controller_info_and_version(link: Transport, ctrl: FakeController) -> None:
    info = m.decode_controller_info(ok(link, m.get_controller_info()))
    assert info.capabilities & Capability.HEALTH
    assert info.mac == "04:E9:E5:00:00:01"
    assert info.features == ctrl.features
    ctrl.features = Feature.MODES | Feature.PANEL_INVENTORY
    assert m.decode_controller_info(ok(link, m.get_controller_info())).features == (
        Feature.MODES | Feature.PANEL_INVENTORY
    )
    version = m.decode_firmware_version(ok(link, m.get_firmware_version()))
    assert (version.rows, version.cols) == (2, 10)
    assert FirmwareFlag.TELEMETRY in version.flags


def test_custom_geometry() -> None:
    with Transport(FakePort(rows=4, cols=10)) as t:
        version = m.decode_firmware_version(ok(t, m.get_firmware_version()))
        assert version.panel_count == 40
        # default demo patterns match the arena, so they open fine
        ok(t, m.set_pattern_id(1))


def test_grid_the_send_clock_cannot_serve() -> None:
    # 48 panels are 24 pairs, more than the 20 clock ticks of a 400 Hz frame:
    # no firmware with operating modes drives that (the 12-18 board is retired).
    with pytest.raises(ValueError, match="24 panel pairs"):
        FakeController(rows=4, cols=12)
    # A build from before the send clock did.
    early = FakeController(rows=4, cols=12, features=Feature.RANGE)
    with Transport(FakePort(early)) as t:
        assert m.decode_u16(ok(t, m.get_refresh_rate())) == 400  # its GS16 rate
        ok(t, m.set_pattern_id(2))
        assert m.decode_u16(ok(t, m.get_refresh_rate())) == 1200  # GS2


def test_refresh_rate_of_a_build_without_the_send_clock() -> None:
    # Without Feature.MODES: a rate by gray level, any rate taken, 0 ignored.
    with Transport(FakePort(FakeController(features=Feature.RANGE))) as t:
        assert m.decode_u16(ok(t, m.get_refresh_rate())) == 300
        ok(t, m.set_pattern_id(2))
        assert m.decode_u16(ok(t, m.get_refresh_rate())) == 1000
        assert raw(t, b"\x16\x00\x00").status == 0
        ok(t, m.set_refresh_rate(777))
        assert m.decode_u16(ok(t, m.get_refresh_rate())) == 777


def test_gated_command_on_older_firmware_shows_glyph() -> None:
    ctrl = FakeController(capabilities=Capability.G6_MODE)
    with Transport(FakePort(ctrl)) as t:
        reply = send(t, m.get_health())
    assert reply.status == 1 and reply.text == "Unknown command"
    assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_unknown_opcode_glyph_then_all_off(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.all_on())
    reply = raw(link, bytes([0x71]))  # reserved opcode
    assert (reply.status, reply.text) == (1, "Unknown command")
    assert ctrl.state is ArenaState.ERROR_DISPLAY
    time.sleep(0.8)
    assert ctrl.state is ArenaState.ALL_OFF


# -- display control --------------------------------------------------------


def test_all_on_all_off_texts(link: Transport, ctrl: FakeController) -> None:
    assert send(link, m.all_on()).text == "All-On Received"
    assert ctrl.state is ArenaState.ALL_ON
    assert send(link, m.stop_display()).text == "Display has been stopped"
    assert ctrl.state is ArenaState.ALL_OFF


def test_show_frame_trial(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.trial_params(3, 1))
    assert ctrl.state is ArenaState.SHOW_FRAME
    ok(link, m.set_frame_position(7))
    pos = m.decode_frame_position(ok(link, m.get_frame_position()))
    assert pos == m.FramePosition(7, 16)


def test_frame_position_out_of_range_stops_display(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_pattern_id(1))
    reply = send(link, m.set_frame_position(16))
    assert reply.text == "SET_FRAME_POSITION: index out of range"
    assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_frame_position_without_pattern(link: Transport) -> None:
    reply = send(link, m.set_frame_position(0))
    assert "no pattern selected" in reply.text


def test_open_loop_advances(link: Transport) -> None:
    ok(link, m.trial_params(2, 1, frame_rate=100))
    time.sleep(0.05)
    pos = m.decode_frame_position(ok(link, m.get_frame_position()))
    assert pos.index > 0


def test_trial_duration_auto_stops(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.trial_params(3, 1, duration=0.05))
    assert ctrl.state is ArenaState.SHOW_FRAME
    time.sleep(0.08)
    assert ctrl.state is ArenaState.ALL_OFF


def test_trial_with_missing_pattern(link: Transport, ctrl: FakeController) -> None:
    reply = send(link, m.trial_params(2, 9))
    assert reply.text == "TRIAL_PARAMS: load failed"
    assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_pattern_for_other_arena_is_rejected() -> None:
    ctrl = FakeController(patterns={"big.pat": make_test_pattern(4, 12, 2)})
    with Transport(FakePort(ctrl)) as t:
        assert send(t, m.set_pattern_id(1)).status == 1
    assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_corrupt_frame_crc_is_rejected() -> None:
    data = bytearray(make_test_pattern(2, 10, 2))
    data[18 + 10] ^= 0xFF  # flip a pixel byte in frame 0
    ctrl = FakeController(patterns={"bad.pat": bytes(data)})
    with Transport(FakePort(ctrl)) as t:
        assert send(t, m.set_pattern_id(1)).status == 1


@pytest.mark.parametrize("gray", [GrayLevel.GS2, GrayLevel.GS16])
def test_stream_frame(link: Transport, ctrl: FakeController, gray: GrayLevel) -> None:
    ok(link, m.stream_frame(bytes(stream_frame_size(20, gray))))
    assert ctrl.state is ArenaState.STREAMING_FRAME


RANGE_REFUSED = "range must be 0 to 6 (0 = full, each step half): not sent"


def test_all_on_range(link: Transport, ctrl: FakeController) -> None:
    assert ctrl.all_on_range == 2  # after the controller starts
    ok(link, m.all_on())
    assert ctrl.all_on_range == 2
    ok(link, m.all_on(5))
    assert ctrl.all_on_range == 5
    ok(link, m.all_off())
    ok(link, m.all_on())  # the range is kept
    assert (ctrl.state, ctrl.all_on_range) == (ArenaState.ALL_ON, 5)


def test_all_on_refuses_a_range_above_six(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.all_on(1))
    reply = raw(link, b"\xff\x07")
    assert (reply.status, reply.text) == (1, RANGE_REFUSED)
    # Nothing is sent: the display and the range stay, and no glyph shows.
    assert (ctrl.state, ctrl.all_on_range) == (ArenaState.ALL_ON, 1)
    reply = raw(link, b"\xff\x01\x01")
    assert (reply.status, reply.text) == (1, "Expected [01 FF] or [02 FF range]")
    assert ctrl.state is ArenaState.ALL_ON


def test_trial_range(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.trial_params(3, 1))
    assert ctrl.trial_range is None  # the ranges stored in the pattern
    ok(link, m.trial_params(3, 1, brightness_range=0))
    assert ctrl.trial_range == 0
    ok(link, m.trial_params(3, 1, brightness_range=6))
    assert ctrl.trial_range == 6
    ok(link, m.set_pattern_id(1))  # declares no range
    assert ctrl.trial_range is None


def test_trial_range_parameter_above_seven(
    link: Transport, ctrl: FakeController
) -> None:
    frame = bytes([0x08, 3, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 8])
    reply = raw(link, frame)
    assert reply.status == 1
    assert reply.text == "TRIAL_PARAMS: range must be 0 (stored) or 1-7 (range 0-6)"
    assert ctrl.state is ArenaState.ERROR_DISPLAY
    assert ctrl.last_error is ErrorCode.BAD_PARAM


def test_old_pattern_plays_only_with_a_range() -> None:
    old = make_test_pattern(2, 10, 4, brightness_range=128)  # stores a duty
    ctrl = FakeController(patterns={"old.pat": old})
    with Transport(FakePort(ctrl)) as link:
        info = m.decode_pattern_info(ok(link, m.get_pattern_info(1)))
        assert (info.stored_byte, info.old_file) == (128, True)
        reply = send(link, m.trial_params(3, 1))
        assert reply.status == 1
        assert reply.text == (
            "TRIAL_PARAMS: the pattern stores a duty, not a range (old file): "
            "rewrite it or name a range"
        )
        assert ctrl.last_error is ErrorCode.OLD_PATTERN
        assert send(link, m.set_pattern_id(1)).text == "SET_PATTERN_ID: load failed"
        ok(link, m.trial_params(3, 1, brightness_range=3))
        assert (ctrl.state, ctrl.trial_range) == (ArenaState.SHOW_FRAME, 3)
        ok(link, m.set_frame_position(2))


def test_load_error_of_an_old_pattern_does_not_stick() -> None:
    old = make_test_pattern(2, 10, 4, brightness_range=128)
    ctrl = FakeController(patterns={"old.pat": old})
    with Transport(FakePort(ctrl)) as link:
        assert "stores a duty" in send(link, m.trial_params(3, 1)).text
        reply = send(link, m.trial_params(3, 99))  # no such pattern
        assert reply.text == "TRIAL_PARAMS: load failed"
        assert ctrl.last_error is ErrorCode.BAD_PARAM


def test_another_display_ends_the_trial(link: Transport, ctrl: FakeController) -> None:
    # A trial owns its end time and its range; all-on is not that trial.
    ok(link, m.trial_params(2, 1, frame_rate=10, duration=0.05, brightness_range=5))
    assert ctrl.trial_range == 5
    ok(link, m.all_on())
    assert ctrl.trial_range is None
    time.sleep(0.08)  # past the old trial's end
    assert ctrl.state is ArenaState.ALL_ON
    ok(link, m.trial_params(3, 1, brightness_range=1))
    ok(link, m.stream_frame(bytes(stream_frame_size(20, GrayLevel.GS2))))
    assert ctrl.trial_range is None
    ok(link, m.trial_params(3, 1, brightness_range=1))
    ok(link, m.display_psram_index(0, 0))
    assert ctrl.trial_range is None


def test_firmware_without_the_range_reads_a_duty() -> None:
    old = make_test_pattern(2, 10, 4, brightness_range=128)
    ctrl = FakeController(patterns={"old.pat": old}, features=None)
    with Transport(FakePort(ctrl)) as link:
        info_payload = ok(link, m.get_pattern_info(1))
        assert len(info_payload) == 12  # no flags byte
        info = m.decode_pattern_info(info_payload)
        assert (info.stored_byte, info.old_file) == (128, True)
        ok(link, m.trial_params(3, 1))  # the duty plays
        assert ctrl.state is ArenaState.SHOW_FRAME
        frame = bytearray(stream_frame_size(20, GrayLevel.GS2))
        frame[-1] = 200
        ok(link, m.stream_frame(bytes(frame)))
        assert raw(link, b"\x3a\x04\x00").ok


def test_retired_psram_play_is_an_unknown_command(
    link: Transport, ctrl: FakeController
) -> None:
    # 0x3B: the firmware no longer has it; an old host that sends it gets the
    # unknown-command glyph, which ends the display.
    ok(link, m.all_on())
    reply = raw(link, bytes([0x3B, 0, 0, 5, 0, 30, 0]))
    assert (reply.status, reply.text) == (1, "Unknown command")
    assert ctrl.last_error is ErrorCode.UNKNOWN_CMD
    assert ctrl.state is ArenaState.ERROR_DISPLAY
    assert 0x3B not in {int(op) for op in Opcode}
    assert not hasattr(m, "psram_play")


def test_panel_memory_frame_takes_a_range(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.display_psram_index(4, 6))
    assert ctrl.state is ArenaState.PSRAM_PLAY
    ok(link, m.all_off())
    reply = raw(link, b"\x3a\x04\x00")  # the retired form
    assert reply.text == "DISPLAY_PSRAM needs index(2) range(1)"
    assert ctrl.last_error is ErrorCode.BAD_PAYLOAD_LEN
    reply = raw(link, b"\x3a\x04\x00\x07")
    assert reply.text == RANGE_REFUSED
    assert ctrl.last_error is ErrorCode.BAD_PARAM


@pytest.mark.parametrize("gray", [GrayLevel.GS2, GrayLevel.GS16])
def test_stream_frame_with_a_duty_is_not_taken(
    link: Transport, ctrl: FakeController, gray: GrayLevel
) -> None:
    ok(link, m.all_on())
    payload = bytearray(stream_frame_size(20, gray))
    payload[-1] = 7  # the last byte of the last panel block
    reply = send(link, m.stream_frame(bytes(payload)))
    assert (reply.status, reply.text) == (1, RANGE_REFUSED)
    assert ctrl.state is ArenaState.ALL_ON  # the display stays as it was
    payload[-1] = 6
    ok(link, m.stream_frame(bytes(payload)))
    assert ctrl.state is ArenaState.STREAMING_FRAME


def test_stream_frame_wrong_size(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.all_on())
    reply = send(link, m.stream_frame(bytes(100)))
    assert reply.text == "Bad stream-frame size"
    assert ctrl.state is ArenaState.ALL_OFF


def test_refresh_rate_defaults_and_override(link: Transport) -> None:
    # The operating mode's rate, for GS2 and GS16 alike.
    assert m.decode_u16(ok(link, m.get_refresh_rate())) == 400
    ok(link, m.set_pattern_id(2))  # a GS2 pattern
    assert m.decode_u16(ok(link, m.get_refresh_rate())) == 400
    ok(link, m.set_refresh_rate(500))
    ok(link, m.set_pattern_id(1))
    assert m.decode_u16(ok(link, m.get_refresh_rate())) == 500


@pytest.mark.parametrize(
    ("hz", "text"),
    [
        (0, "refresh rate must be 1 or more"),
        (300, "refresh rate must divide the metronome rate"),  # 8000 / 300
        (1000, "leave one tick per panel pair"),  # 8 ticks, 10 pairs
    ],
)
def test_refresh_rate_the_send_clock_cannot_make_is_refused(
    link: Transport, ctrl: FakeController, hz: int, text: str
) -> None:
    ok(link, m.all_on())
    reply = raw(link, bytes([Opcode.SET_REFRESH_RATE, hz & 0xFF, hz >> 8]))
    assert reply.status == 1 and text in reply.text
    # Refused before anything changes: the display runs on, at the old rate.
    assert ctrl.state is ArenaState.ALL_ON and ctrl.last_error is None
    assert m.decode_u16(ok(link, m.get_refresh_rate())) == 400


def test_refresh_rate_limit_follows_the_panel_count() -> None:
    # 40 panels are 20 pairs: 400 Hz (20 ticks) is the fastest.
    with Transport(FakePort(FakeController(rows=4))) as t:
        ok(t, m.set_refresh_rate(400))
        assert send(t, m.set_refresh_rate(500)).status == 1


# -- operating mode -----------------------------------------------------------


def _mode(link: Transport) -> m.OperatingModeStatus:
    return m.decode_operating_mode(ok(link, m.get_operating_mode()))


def test_operating_mode_after_a_start(link: Transport) -> None:
    reply = ok(link, m.get_operating_mode())
    # The record of a 20-panel 10-10 v2 build after a start, byte for byte
    # (the same bytes the simulated controller of the web tools sends).
    assert reply.hex(" ") == "02 00 00 00 90 01 00 00 40 1f 14 00 0a 02 06 02"
    mode = m.decode_operating_mode(reply)
    assert mode.mode is OperatingMode.STANDARD
    assert mode.selected is OperatingMode.STANDARD
    assert mode.panel_display_mode is PanelDisplayMode.ONESHOT
    assert (mode.refresh_rate, mode.metronome_hz, mode.ticks_per_frame) == (
        400,
        8000,
        20,
    )
    assert (mode.pairs_per_frame, mode.all_on_range, mode.range_max) == (10, 2, 6)
    assert (mode.running, mode.dark_on_error, mode.tick_source) == (False, False, 0)
    assert mode.board_id == 2


def test_set_operating_mode_replies_with_the_record(link: Transport) -> None:
    mode = m.decode_operating_mode(ok(link, m.set_operating_mode(1)))
    assert mode.mode is OperatingMode.TWO_PHOTON
    assert mode.panel_display_mode is PanelDisplayMode.TRIGGERED
    assert mode.dark_on_error and mode.refresh_rate == 400
    assert _mode(link) == mode


def test_operating_mode_only_while_stopped(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.all_on())
    reply = send(link, m.set_operating_mode(1))
    assert (reply.status, reply.text) == (1, "stop the display first")
    assert ctrl.state is ArenaState.ALL_ON and ctrl.last_error is None
    assert _mode(link).running and _mode(link).mode is OperatingMode.STANDARD
    ok(link, m.stop_display())
    ok(link, m.set_operating_mode(1))


@pytest.mark.parametrize("frame", [b"\x1d\x02", b"\x1d", b"\x1d\x00\x00"])
def test_operating_mode_bad_request(
    link: Transport, ctrl: FakeController, frame: bytes
) -> None:
    reply = raw(link, frame)
    assert reply.status == 1
    assert reply.text == "Expected [02 1D mode], mode 0 Standard, 1 2P imaging"
    assert ctrl.last_error is None  # refused in the reply, no glyph


def test_refresh_rate_makes_the_mode_custom(link: Transport) -> None:
    ok(link, m.set_refresh_rate(500))
    mode = _mode(link)
    assert mode.mode is None and mode.selected is OperatingMode.STANDARD
    assert (mode.refresh_rate, mode.ticks_per_frame) == (500, 16)
    # Setting a mode restores its settings, the refresh rate with them.
    assert m.decode_operating_mode(ok(link, m.set_operating_mode(0))).mode is (
        OperatingMode.STANDARD
    )
    assert m.decode_u16(ok(link, m.get_refresh_rate())) == 400


def test_low_level_panel_display_mode_makes_the_mode_custom(link: Transport) -> None:
    # The library does not offer 0x1B, but the controller still has it.
    assert raw(link, b"\x1b\x01").status == 0
    mode = _mode(link)
    assert mode.mode is None
    assert mode.panel_display_mode is PanelDisplayMode.PERSIST
    assert raw(link, b"\x1c").payload == b"\x01"


def test_two_photon_mode_goes_dark_on_an_error(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_telemetry(True))
    ok(link, m.set_operating_mode(OperatingMode.TWO_PHOTON))
    ok(link, m.all_on())
    reply = send(link, m.set_pattern_id(99))  # no such pattern
    assert reply.status == 1
    # No glyph light on the sample: dark at once. The error is in the reply
    # and in telemetry (arg 1 = dark, no glyph shown).
    assert ctrl.state is ArenaState.ALL_OFF
    assert ctrl.last_error is not None
    block = decode_telemetry_block(ok(link, m.get_telemetry_block()))
    glyphs = [r for r in block.records if isinstance(r, StateRecord) and r.kind == 3]
    assert [(r.code, r.arg) for r in glyphs] == [(int(ctrl.last_error), 1)]


def test_standard_mode_shows_the_error_glyph(
    link: Transport, ctrl: FakeController
) -> None:
    send(link, m.set_pattern_id(99))
    assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_operating_mode_needs_the_feature_bit() -> None:
    ctrl = FakeController(features=Feature.RANGE)
    with Transport(FakePort(ctrl)) as t:
        for frame in (b"\x1e", b"\x1d\x00"):
            reply = raw(t, frame)
            assert reply.status == 1
        assert ctrl.last_error is ErrorCode.UNKNOWN_CMD  # the glyph: never send it


def test_operating_mode_of_a_10_14_build() -> None:
    # The 10-14 board is a 4 x 10 build, like the 10-10: the board id tells
    # them apart, not the grid.
    with Transport(FakePort(FakeController(rows=4, board_id=3))) as t:
        mode = m.decode_operating_mode(ok(t, m.get_operating_mode()))
        assert (mode.board_id, mode.pairs_per_frame, mode.ticks_per_frame) == (
            3,
            20,
            20,
        )


def test_stop_turns_the_outputs_off(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.set_dio_role(1, DioRole.OUT_PROGRAMMABLE))
    ok(link, m.set_digital_out(1, True))
    ok(link, m.set_ao_voltage(2500))
    ok(link, m.all_on())
    # ALL_OFF blanks the display only.
    ok(link, m.all_off())
    assert m.decode_u16(ok(link, m.get_ao_voltage())) > 2400
    assert ok(link, m.get_digital_out())[0] == 1
    # Stop: dark, and every output off.
    ok(link, m.all_on())
    assert send(link, m.stop_display()).text == "Display has been stopped"
    assert ctrl.state is ArenaState.ALL_OFF
    assert m.decode_u16(ok(link, m.get_ao_voltage())) == 0
    assert ok(link, m.get_digital_out())[0] == 0


def test_stop_drops_the_analog_table(link: Transport) -> None:
    ok(link, m.set_ao_lut([1000, 2000, 3000]))
    ok(link, m.stop_display())
    ok(link, m.set_pattern_id(1))
    ok(link, m.set_frame_position(2))
    assert m.decode_u16(ok(link, m.get_ao_voltage())) == 0  # no table follows the frame


@pytest.mark.parametrize("features", [None, Feature(0), Feature.PSRAM_RANGE])
def test_stop_on_older_firmware_leaves_the_outputs(features: Feature | None) -> None:
    # Firmware before the brightness range blanks the display and no more.
    ctrl = FakeController(features=features)
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.set_dio_role(1, DioRole.OUT_PROGRAMMABLE))
        ok(link, m.set_digital_out(1, True))
        ok(link, m.set_ao_lut([1000, 2000, 3000]))
        ok(link, m.all_on())
        assert send(link, m.stop_display()).text == "Display has been stopped"
        assert ctrl.state is ArenaState.ALL_OFF
        assert ok(link, m.get_digital_out())[0] == 1
        ok(link, m.set_pattern_id(1))
        ok(link, m.set_frame_position(2))
        assert m.decode_u16(ok(link, m.get_ao_voltage())) > 2900  # the table lives


def test_stop_reports_an_analog_out_that_does_not_answer(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_dio_role(1, DioRole.OUT_PROGRAMMABLE))
    ok(link, m.set_digital_out(1, True))
    ok(link, m.set_ao_voltage(2500))
    ok(link, m.all_on())
    ctrl.analog_out_fault = True
    reply = send(link, m.stop_display())
    assert reply.status == 1
    assert reply.text == "Display stopped; Analog Out did not answer (I2C)"
    # Dark and the digital output low; the converter keeps its level.
    assert ctrl.state is ArenaState.ALL_OFF
    assert ok(link, m.get_digital_out())[0] == 0
    assert send(link, m.get_ao_voltage()).text.startswith("I2C read failed")
    assert send(link, m.set_ao_voltage(0)).text == "I2C write failed"
    ctrl.analog_out_fault = False
    assert m.decode_ao_status(ok(link, m.get_ao_voltage())).mv > 2400


def test_the_end_of_a_timed_trial_leaves_the_outputs(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_dio_role(1, DioRole.OUT_PROGRAMMABLE))
    ok(link, m.set_digital_out(1, True))
    ok(link, m.set_ao_voltage(2500))
    ok(link, m.trial_params(2, 1, frame_rate=100, duration=0.1))
    time.sleep(0.25)
    assert ctrl.state is ArenaState.ALL_OFF
    assert ok(link, m.get_digital_out())[0] == 1
    assert m.decode_u16(ok(link, m.get_ao_voltage())) > 2400


def test_spi_clock(link: Transport) -> None:
    assert m.decode_u16(ok(link, m.set_spi_clock(12))) == 12
    assert m.decode_u16(ok(link, m.get_spi_clock())) == 12


def test_frames_sent_counts_while_displaying(link: Transport) -> None:
    ok(link, m.all_on())
    time.sleep(0.05)
    assert m.decode_u32(ok(link, m.get_frames_sent())) > 0
    ok(link, m.reset_frames_sent())
    ok(link, m.all_off())
    assert m.decode_u32(ok(link, m.get_frames_sent())) < 5


# -- SD card ----------------------------------------------------------------


def test_list_and_info(link: Transport) -> None:
    assert m.decode_u16(ok(link, m.get_file_count())) == 2
    assert (
        m.decode_pattern_filename(ok(link, m.get_pattern_filename(1)))
        == "demo_gs16.pat"
    )
    info = m.decode_pattern_info(ok(link, m.get_pattern_info(2)))
    assert (info.frame_count, info.gray_level, info.rows, info.cols) == (
        2,
        GrayLevel.GS2,
        2,
        10,
    )
    assert (info.stored_byte, info.old_file, info.brightness_range) == (2, False, 2)


def test_download_requires_all_off(link: Transport) -> None:
    ok(link, m.all_on())
    assert send(link, m.get_pattern_block(1, 0)).status == ErrorCode.DISPLAY_ACTIVE


def test_upload_rename_download_delete(link: Transport, ctrl: FakeController) -> None:
    pattern = make_test_pattern(2, 10, 3)
    stored = upload(link, 0, pattern)  # to the staging file
    assert m.decode_u32(m.check(stored).payload) == crc32(pattern)
    new_idx = m.decode_u16(ok(link, m.set_pattern_filename(0, "aaa.pat")))
    assert new_idx == 1  # sorts before demo_*
    assert ctrl.pattern_names == ["aaa.pat", "demo_gs16.pat", "demo_gs2.pat"]
    assert download(link, 1) == pattern
    ok(link, m.delete_pattern_file(1))
    assert (
        m.decode_pattern_filename(ok(link, m.get_pattern_filename(1)))
        == "demo_gs16.pat"
    )


def test_rename_conflict_gets_prefix(link: Transport, ctrl: FakeController) -> None:
    m.check(upload(link, 0, make_test_pattern()))
    ok(link, m.set_pattern_filename(0, "demo_gs2.pat"))
    assert "X001_demo_gs2.pat" in ctrl.pattern_names


def test_upload_while_displaying_is_refused(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.all_on())
    assert upload(link, 1, bytes(5000)).status == ErrorCode.DISPLAY_ACTIVE
    for request in (m.upload_chunk(0, bytes(4)), m.upload_commit()):
        # The display is asked about first, then whether an upload is open.
        assert send(link, request).status == ErrorCode.DISPLAY_ACTIVE
    ok(link, m.stop_display())
    assert send(link, m.upload_commit()).status == ErrorCode.NO_UPLOAD  # none began
    # No display starts during an upload: the command is refused. The error
    # glyph can show: the chunk is refused, the upload stays open, and the
    # chunk is taken after a Stop.
    data = make_test_pattern(2, 10, 1)
    before = ctrl.files["demo_gs16.pat"]
    ok(link, m.upload_begin(1, len(data), crc32(data)))
    assert send(link, m.all_on()).status == ErrorCode.UPLOAD_OPEN
    assert ctrl.state is ArenaState.ALL_OFF
    ctrl._show_error(ErrorCode.SD_FILE_ERROR)
    assert send(link, m.upload_chunk(0, data)).status == ErrorCode.DISPLAY_ACTIVE
    assert send(link, m.upload_commit()).status == ErrorCode.DISPLAY_ACTIVE
    ok(link, m.stop_display())
    assert m.decode_u32(ok(link, m.upload_chunk(0, data))) == len(data)
    assert ctrl.files["demo_gs16.pat"] == before  # the target changes at the commit
    assert m.decode_u32(ok(link, m.upload_commit())) == crc32(data)
    assert ctrl.files["demo_gs16.pat"] == data


def test_upload_begin(link: Transport, ctrl: FakeController) -> None:
    assert m.decode_u16(ok(link, m.upload_begin(0, 5, 0))) == UPLOAD_CHUNK_MAX
    # A begin that is refused for its length or for the error glyph leaves
    # the open upload as it is; every other begin ends it.
    assert raw(link, bytes([0x87, 0, 0, 5, 0, 0, 0])).status == 1  # no CRC-32
    ctrl._show_error(ErrorCode.SD_FILE_ERROR)
    assert send(link, m.upload_begin(0, 5, 0)).status == ErrorCode.DISPLAY_ACTIVE
    ok(link, m.stop_display())
    assert m.decode_u32(ok(link, m.upload_chunk(0, b"hello"))) == 5
    empty = raw(link, bytes([0x87, 0, 0]) + bytes(8))
    assert (empty.status, empty.text) == (1, "Empty upload not supported")
    assert send(link, m.upload_chunk(5, b"x")).status == ErrorCode.NO_UPLOAD
    assert (
        send(link, m.upload_begin(3, 5, 0)).text == "Index out of range"
    )  # two patterns
    ctrl.sd_card = False
    assert send(link, m.upload_begin(0, 5, 0)).status == ErrorCode.SD_NOT_PRESENT


def test_upload_chunks_come_in_order(link: Transport, ctrl: FakeController) -> None:
    data = bytes(range(256)) * 40  # 10240 bytes: three chunks
    ok(link, m.upload_begin(0, len(data), crc32(data)))
    assert m.decode_u32(ok(link, m.upload_chunk(0, data[:4096]))) == 4096
    # Not the next place: status 2, and the offset the controller is at.
    ahead = send(link, m.upload_chunk(8192, data[8192:]))
    assert (ahead.status, m.decode_u32(ahead.payload)) == (2, 4096)
    assert m.decode_u32(ok(link, m.upload_chunk(4096, data[4096:8192]))) == 8192
    # The last chunk again (its reply was lost): taken, and not written twice.
    # Its bytes are not compared with the first ones.
    assert m.decode_u32(ok(link, m.upload_chunk(4096, bytes(4096)))) == 8192
    # An earlier one is not the last one.
    again = send(link, m.upload_chunk(0, data[:4096]))
    assert (again.status, m.decode_u32(again.payload)) == (2, 8192)
    # A read works between chunks.
    assert m.decode_u16(ok(link, m.get_file_count())) == 2
    # More bytes than the upload began with, a chunk without bytes, one too large.
    assert send(link, m.upload_chunk(8192, bytes(4096))).status == 1
    assert raw(link, bytes([0x89]) + (8192).to_bytes(4, "little")).status == 1
    assert (
        raw(link, bytes([0x89]) + (8192).to_bytes(4, "little") + bytes(4097)).status
        == 1
    )
    assert m.decode_u32(ok(link, m.upload_chunk(8192, data[8192:]))) == len(data)
    assert m.decode_u32(ok(link, m.upload_commit())) == crc32(data)
    assert ctrl.pattern_temp == data


def test_a_commit_may_be_sent_again(link: Transport, ctrl: FakeController) -> None:
    """With no upload open: the CRC-32 of the last commit that was done."""
    data = make_test_pattern(2, 10, 1)
    assert send(link, m.upload_commit()).status == ErrorCode.NO_UPLOAD  # none yet
    assert m.decode_u32(m.check(upload(link, 1, data)).payload) == crc32(data)
    sent = len(ctrl.received)
    for _ in range(3):  # as after a lost reply, and as often as asked
        assert m.decode_u32(ok(link, m.upload_commit())) == crc32(data)
    ok(link, m.all_on())  # other commands in between do not end that
    ok(link, m.stop_display())
    assert m.decode_u32(ok(link, m.upload_commit())) == crc32(data)
    assert len(ctrl.received) == sent + 6 and ctrl.files["demo_gs16.pat"] == data
    # Until the next begin: a commit that then fails leaves none to find.
    ok(link, m.upload_begin(1, len(data), crc32(data)))
    assert send(link, m.upload_commit()).status == 7  # no byte was sent
    assert send(link, m.upload_commit()).status == ErrorCode.NO_UPLOAD
    # Until a cancel.
    m.check(upload(link, 1, data))
    ok(link, m.upload_cancel())
    assert send(link, m.upload_commit()).status == ErrorCode.NO_UPLOAD
    # Until a restart.
    m.check(upload(link, 1, data))
    ctrl.power_cycle()
    with Transport(FakePort(ctrl)) as again:
        assert send(again, m.upload_commit()).status == ErrorCode.NO_UPLOAD


def test_a_card_that_does_not_take_a_chunk_ends_the_upload(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.upload_begin(0, 8, crc32(bytes(8))))
    ok(link, m.upload_chunk(0, bytes(4)))
    ctrl.sd_card = False
    refused = send(link, m.upload_chunk(4, bytes(4)))
    assert (refused.status, refused.text) == (1, "SD write error (card full?)")
    ctrl.sd_card = True
    assert send(link, m.upload_chunk(4, bytes(4))).status == ErrorCode.NO_UPLOAD
    ok(link, m.all_on())  # and other commands run again


def test_upload_commit_checks_the_bytes(link: Transport, ctrl: FakeController) -> None:
    data = make_test_pattern(2, 10, 1)
    before = dict(ctrl.files)
    ok(link, m.upload_begin(1, len(data), crc32(data) ^ 1))
    ok(link, m.upload_chunk(0, data))
    assert send(link, m.upload_commit()).status == 7  # the CRC-32 does not match
    ok(link, m.upload_begin(1, len(data), crc32(data)))
    ok(link, m.upload_chunk(0, data[:-1]))
    assert send(link, m.upload_commit()).status == 7  # a byte is missing
    assert send(link, m.upload_chunk(0, data)).status == ErrorCode.NO_UPLOAD
    assert ctrl.files == before and ctrl.pattern_temp is None


def test_only_stop_uploads_and_reads_run_while_an_upload_is_open(
    link: Transport, ctrl: FakeController
) -> None:
    """Any other command gets status 15, changes nothing and leaves it open."""
    data = make_test_pattern(2, 10, 1)
    before = dict(ctrl.files)
    ok(link, m.upload_begin(1, len(data), crc32(data)))
    ok(link, m.upload_chunk(0, data))
    records = len(ctrl._telemetry)
    refused = send(link, m.delete_pattern_file(2))  # the ids would name other files
    assert (refused.status, refused.text) == (
        ErrorCode.UPLOAD_OPEN,
        "An upload is open: commit or cancel it first",
    )
    others = sorted(set(range(256)) - DURING_UPLOAD)
    assert {0x00, 0x01, 0x16, 0x32, 0x71, 0x83, 0x86, 0x8F, 0xC8, 0xFF} <= set(others)
    for opcode in others:  # the restart, the purge and unknown ones among them
        reply = raw(link, bytes([opcode]))
        assert reply.status == ErrorCode.UPLOAD_OPEN, hex(opcode)
        assert reply.opcode == opcode
    assert ctrl.files == before and ctrl.state is ArenaState.ALL_OFF
    assert ctrl.last_error is None  # no error glyph for an opcode the build lacks
    assert len(ctrl._telemetry) == records
    # A command that is too long is refused for that, as always.
    long = raw(link, bytes([Opcode.ALL_ON]) + bytes(MAX_PLAIN_LENGTH))
    assert (long.status, long.text) == (1, "Command too long")
    # Stop and the reads run (a read may refuse its arguments). The LED
    # scan's read is on the list only in a build that has the scan.
    ok(link, m.stop_display())
    assert raw(link, bytes([0xDA])).status == ErrorCode.UPLOAD_OPEN
    assert ctrl.last_error is None
    runs = testing._DURING_UPLOAD
    assert runs == DURING_UPLOAD - {0xDA} and runs <= set(testing._HANDLERS)
    for opcode in sorted(runs - {0x30, 0x87, 0x89, 0x8B, 0x8D}):
        assert raw(link, bytes([opcode])).status != ErrorCode.UPLOAD_OPEN, hex(opcode)
    assert m.decode_pattern_filename(ok(link, m.get_pattern_filename(1))) == (
        "demo_gs16.pat"
    )
    # Counted as refused, not as run: all of them, and the long one.
    counters = m.decode_link_counters(ok(link, m.get_link_counters()))
    assert counters.refused == 1 + len(others) + 1 + 1
    # The two Qwiic reads are run, and this board has no code for them:
    # unknown command, the error glyph. The commit waits for a Stop (status
    # 10). The upload is still open.
    assert ctrl.last_error is ErrorCode.UNKNOWN_CMD
    assert ctrl.state is ArenaState.ERROR_DISPLAY
    assert send(link, m.upload_commit()).status == ErrorCode.DISPLAY_ACTIVE
    ok(link, m.stop_display())
    assert m.decode_u32(ok(link, m.upload_commit())) == crc32(data)
    assert ctrl.files["demo_gs16.pat"] == data
    ok(link, m.delete_pattern_file(2))


def test_the_reads_of_an_upload_are_the_get_commands() -> None:
    """Section 7 of the wire format: every command the firmware names GET_."""
    reads = {int(op) for op in Opcode if op.name.startswith("GET_")}
    assert reads <= DURING_UPLOAD
    # 0xDA is the LED scan's read, which this library does not have.
    assert DURING_UPLOAD - reads == {0x30, 0x87, 0x89, 0x8B, 0x8D, 0xDA}
    assert len(DURING_UPLOAD) == 46


def test_upload_ends_by_itself(link: Transport, ctrl: FakeController) -> None:
    wait = _own_clock(ctrl)
    ok(link, m.upload_begin(0, 8, crc32(bytes(8))))
    wait(29.0)
    ok(link, m.upload_chunk(0, bytes(4)))
    wait(29.0)  # counted from the last chunk
    ok(link, m.upload_chunk(4, bytes(4)))
    wait(31.0)
    ok(link, m.all_on())  # other commands run again
    ok(link, m.stop_display())
    assert send(link, m.upload_commit()).status == ErrorCode.NO_UPLOAD
    # A cancel, a new begin and a restart end it too; a cancel is always fine.
    ok(link, m.upload_begin(0, 8, 0))
    ok(link, m.upload_cancel())
    ok(link, m.upload_cancel())
    assert send(link, m.upload_chunk(0, bytes(4))).status == ErrorCode.NO_UPLOAD
    ok(link, m.upload_begin(0, 8, 0))
    ok(link, m.upload_chunk(0, bytes(4)))
    ok(link, m.upload_begin(0, 8, 0))
    mid = send(link, m.upload_chunk(4, bytes(4)))
    assert (mid.status, m.decode_u32(mid.payload)) == (2, 0)
    ctrl.power_cycle()
    with Transport(FakePort(ctrl)) as again:
        assert send(again, m.upload_chunk(0, bytes(4))).status == ErrorCode.NO_UPLOAD


def test_upload_needs_the_command_frame_feature() -> None:
    old = FakeController(features=Feature.RANGE)
    with Transport(FakePort(old)) as t:
        assert raw(t, bytes([0x8D])).status == ErrorCode.UNKNOWN_CMD
        assert raw(t, bytes([0x9C])).status == ErrorCode.UNKNOWN_CMD


@pytest.mark.parametrize("opcode", [0x84, 0x85, 0x8A, 0xE0])
def test_the_raw_transfers_are_retired(
    link: Transport, ctrl: FakeController, opcode: int
) -> None:
    reply = raw(link, bytes([opcode, 1, 0]))
    assert (reply.status, reply.text) == (1, "Unknown command")
    assert ctrl.last_error is ErrorCode.UNKNOWN_CMD
    assert opcode not in {int(op) for op in Opcode}


def test_delete_errors(link: Transport) -> None:
    assert send(link, m.delete_pattern_file(0)).status == ErrorCode.BAD_PARAM
    assert send(link, m.delete_pattern_file(9)).status == ErrorCode.BAD_PARAM


def test_no_sd_card() -> None:
    ctrl = FakeController(sd_card=False)
    with Transport(FakePort(ctrl)) as t:
        assert m.decode_u16(ok(t, m.get_file_count())) == 0
        reply = send(t, m.get_sd_info())
        assert reply.status == 1 and not m.decode_sd_info(reply.payload).mounted
        assert send(t, m.purge_memory()).status == ErrorCode.SD_NOT_PRESENT


def test_purge(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.purge_memory())
    assert ctrl.pattern_names == []


def test_format_and_panel_commands_refuse_extra_arguments(
    link: Transport, ctrl: FakeController
) -> None:
    """With the limit of 255 a longer command reaches them (firmware c4102ae)."""
    image = _panel_image(bytes(range(256)) * 10)
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, image, chunk=1000))
    names = list(ctrl.pattern_names)
    assert names
    for extra in (1, 67, MAX_PLAIN_LENGTH - 1):
        refused = raw(link, bytes([Opcode.PURGE_MEMORY]) + bytes(extra))
        assert (refused.status, refused.text) == (1, "Expected [01 8F]")
    for opcode in (Opcode.PROGRAM_PANEL, Opcode.VERIFY_PANEL):
        for body in (b"", bytes([3, 0]), bytes([3]) + bytes(66)):
            refused = raw(link, bytes([opcode]) + body)
            assert refused.status == 1 and refused.text.startswith("Expected [02")
        assert raw(link, bytes([opcode, 3])).status == 0
    assert ctrl.pattern_names == names and ctrl.firmware_image == image


def test_long_operations_turn_every_output_off_first(
    link: Transport, ctrl: FakeController
) -> None:
    """A format, a panel scan, panel programming and verifying (firmware b51c72e).

    A Stop sent while one of them runs is carried out only after it.
    """
    image = _panel_image(bytes(range(256)) * 10)
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, image, chunk=1000))
    ok(link, m.set_dio_role(1, DioRole.OUT_PROGRAMMABLE))
    commands = (
        m.panel_inventory_scan(),
        m.program_panel(3),
        m.verify_panel(3),  # after the program: the panel runs the image
        m.purge_memory(),
    )
    for request in commands:
        ok(link, m.set_ao_voltage(2000))
        ok(link, m.set_digital_out(1, True))
        # Refused for its arguments: the outputs are left alone.
        assert not raw(link, bytes([request.opcode, 0, 0, 0])).ok
        assert ctrl._ao_mv == 2000 and ctrl._dio_out[0]
        # Analog Out does not answer: the operation does not begin.
        ctrl.analog_out_fault = True
        refused = send(link, request)
        assert (refused.status, refused.text) == (
            1,
            "Not started: Analog Out did not answer (I2C)",
        )
        assert ctrl.firmware_image == image and ctrl._ao_mv == 2000
        ctrl.analog_out_fault = False
        ok(link, m.set_digital_out(1, True))
        ok(link, request)
        assert ctrl._ao_mv == 0 and not ctrl._dio_out[0]
    assert ctrl.firmware_image is None  # the format ran


def test_the_longest_table_and_the_longest_i2c_write() -> None:
    """What a command of 255 bytes holds: 124 points, 251 bytes written."""
    ctrl = FakeController(features=FakeController().features | Feature.QWIIC)
    ctrl.i2c_devices = [0x44]
    with Transport(FakePort(ctrl)) as link:
        for points, fits in ((124, True), (125, False)):
            table = struct.pack(f"<BHH{points}H", 0, 100, points, *range(points))
            reply = raw(link, bytes([Opcode.SET_AO_LUT]) + table)
            if fits:
                assert reply.status == 0 and m.decode_u16(reply.payload) == points
            else:
                assert (reply.status, reply.text) == (1, "Command too long")
        # The register, then bytes that are all sent as two.
        for size, fits in ((251, True), (252, False)):
            written = bytes([0x00]) + b"\xf5" * (size - 1)
            command = bytes([Opcode.I2C_TRANSFER, 0x44, size]) + written + b"\x00"
            assert len(command) == (MAX_PLAIN_LENGTH if fits else MAX_PLAIN_LENGTH + 1)
            reply = raw(link, command)
            if fits:
                assert reply.status == 0
                assert ctrl.i2c_memory[0x44][:250] == b"\xf5" * 250
            else:
                assert (reply.status, reply.text) == (1, "Command too long")


def test_sd_info_and_diag(link: Transport) -> None:
    assert m.decode_sd_diag(ok(link, m.set_sd_diag(no_same_index_skip=True))) == (
        False,
        True,
    )
    info = m.decode_sd_info(ok(link, m.get_sd_info()))
    assert info.mounted and info.no_same_index_skip


# -- analog / digital I/O ---------------------------------------------------


def test_analog_output_quantized_readback(link: Transport) -> None:
    ok(link, m.set_ao_voltage(1234))
    assert m.decode_u16(ok(link, m.get_ao_voltage())) == 1233  # 12-bit DAC


def test_ao_frame_number_mode_refuses_voltage(link: Transport) -> None:
    ok(link, m.set_ao_mode(AoMode.FRAME_NUMBER))
    reply = send(link, m.set_ao_voltage(100))
    assert "frame_number mode" in reply.text
    ok(link, m.set_pattern_id(1))
    ok(link, m.set_frame_position(15))
    assert m.decode_u16(ok(link, m.get_ao_voltage())) >= 4998


def test_ao_lut(link: Transport) -> None:
    assert m.decode_u16(ok(link, m.set_ao_lut([0, 2500, 5000]))) == 3


def test_analog_inputs(link: Transport, ctrl: FakeController) -> None:
    ctrl.analog_in = (-5000, 2500)
    got = m.decode_analog_in(ok(link, m.get_analog_in()))
    assert (got.ain1_mv, got.ain2_mv) == (-5000, 2500)
    # No calibration commands in this build: nominal readings, 12 bits.
    assert (got.calibrated1, got.calibrated2, got.bits12) == (False, False, True)
    assert not got.at_end1 and not got.at_end2
    ctrl.analog_in = (10000, -10000)
    got = m.decode_analog_in(ok(link, m.get_analog_in()))
    assert got.at_end1 and got.at_end2


def test_analog_loopback(link: Transport, ctrl: FakeController) -> None:
    ctrl.analog_loopback = (2.0, -100.0)
    ok(link, m.set_ao_voltage(1000))
    ain1 = m.decode_analog_in(ok(link, m.get_analog_in())).ain1_mv
    assert ain1 == round(2.0 * (1000 * 4095 // 5000) * 5000 / 4095 - 100)


def test_dio_roles_and_outputs(link: Transport, ctrl: FakeController) -> None:
    p1, p2 = m.decode_dio_role(ok(link, m.get_dio_role()))
    assert p1.role is DioRole.OUT_PROGRAMMABLE and p2.role is DioRole.IN_TRIGGER
    ok(link, m.set_digital_out(1, True))
    reply = send(link, m.set_digital_out(2, True))
    assert "in_trigger" in reply.text
    ctrl.dio_inputs[1] = True
    assert m.decode_digital_out(ok(link, m.get_digital_out())) == (True, True)
    ok(link, m.set_dio_role(2, DioRole.OFF))
    ok(link, m.set_digital_out(2, False))  # "off" auto-promotes
    _, p2 = m.decode_dio_role(ok(link, m.get_dio_role()))
    assert p2.role is DioRole.OUT_PROGRAMMABLE


# -- health, telemetry, diagnostics -----------------------------------------


def test_health(link: Transport) -> None:
    ok(link, m.set_pattern_id(1))
    ok(link, m.set_frame_position(3))
    health = m.decode_health(ok(link, m.get_health()))
    assert health.state is ArenaState.SHOW_FRAME
    assert health.current_frame == 3
    assert health.frame_position_commands == 1
    assert health.sd_mounted and health.pattern_open and health.display_active
    assert health.version == 6


def test_health_load_comes_with_the_first_completed_window(
    link: Transport, ctrl: FakeController
) -> None:
    load = m.decode_health(ok(link, m.get_health())).load
    assert load is not None
    # No window has completed in the first second: no estimate, all zero.
    assert (load.windows, load.busy_permille, load.loops_per_s) == (0, 0, 0)
    ctrl._boot_time -= 3.0  # three seconds later
    load = m.decode_health(ok(link, m.get_health())).load
    assert load is not None
    assert load.windows == 3 and load.window_ms == 1000
    assert 0 < load.busy_permille <= load.busy_permille_max <= 1000


def test_firmware_version_record(link: Transport) -> None:
    fw = m.decode_firmware_version(ok(link, m.get_firmware_version()))
    assert fw.version == 2 and (fw.rows, fw.cols) == (2, 10)


def test_active_rows(link: Transport) -> None:
    rows = m.decode_active_rows(ok(link, m.get_active_rows()))
    assert (rows.rows, rows.build_rows, rows.cols) == (2, 2, 10)
    assert rows.source is RowsSource.DEFAULT


def test_active_rows_of_a_build_set_to_fewer_rows() -> None:
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    with Transport(FakePort(ctrl)) as link:
        rows = m.decode_active_rows(ok(link, m.get_active_rows()))
        assert (rows.rows, rows.build_rows) == (2, 4) and rows.stored
        # The version record follows the setting.
        assert m.decode_firmware_version(ok(link, m.get_firmware_version())).rows == 2
    with pytest.raises(ValueError, match="cannot drive"):
        FakeController(rows=4, cols=10, build_rows=2)


def test_set_active_rows() -> None:
    ctrl = FakeController(rows=4, cols=10)
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
        scan_id = m.decode_panel_inventory(ok(link, m.get_panel_inventory())).scan_id
        rows = m.decode_active_rows(ok(link, m.set_active_rows(2)))
        assert (rows.rows, rows.build_rows, rows.cols) == (2, 4, 10) and rows.stored
        assert m.decode_firmware_version(ok(link, m.get_firmware_version())).rows == 2
        # Other panels: the inventory and the identity records are void.
        void = m.decode_panel_inventory(ok(link, m.get_panel_inventory()))
        assert void.panel_count == 20 and void.scan_id == scan_id + 1
        assert not void.flags & PanelInventoryFlag.PRESENCE_VALID
        assert {p.status for p in void.entries} == {PanelStatus.UNKNOWN}
        identity = m.decode_panel_identity_summary(ok(link, m.get_panel_identity()))
        assert not identity.completed and identity.panels_read == 0
        # The same rows again: what a new scan found stays.
        ok(link, m.panel_inventory_scan())
        ok(link, m.set_active_rows(2))
        kept = m.decode_panel_inventory(ok(link, m.get_panel_inventory()))
        assert kept.flags & PanelInventoryFlag.PRESENCE_VALID
        # Refused: more rows than the build has, a wrong length, a display.
        refused = raw(link, bytes([0xD3, 5]))
        assert (refused.status, refused.payload) == (
            1,
            b"rows out of range for this build",
        )
        assert raw(link, bytes([0xD3])).status == 1
        ok(link, m.all_on())
        assert send(link, m.set_active_rows(4)).status == ErrorCode.DISPLAY_ACTIVE
        ok(link, m.all_off())
        assert m.decode_active_rows(ok(link, m.get_active_rows())).rows == 2
        # 0 erases the setting: every row of the build.
        erased = m.decode_active_rows(ok(link, m.set_active_rows(0)))
        assert (erased.rows, erased.source) == (4, RowsSource.DEFAULT)
    # The setting is stored: a restart keeps it.
    ctrl = FakeController(rows=4, cols=10)
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.set_active_rows(2))
        ok(link, m.system_reset())
    with Transport(FakePort(ctrl)) as again:
        assert m.decode_active_rows(ok(again, m.get_active_rows())).stored


def test_set_active_rows_needs_the_newer_version_record() -> None:
    ctrl = FakeController(firmware_record=1)
    with Transport(FakePort(ctrl)) as link:
        assert raw(link, bytes([0xD3, 2])).status == ErrorCode.UNKNOWN_CMD


def test_set_power_input() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES | Feature.POWER_INPUT)
    with Transport(FakePort(ctrl)) as link:

        def refused(frame: bytes) -> bytes:
            reply = raw(link, frame)
            assert reply.status == 1
            return reply.payload

        # A session runs after a start: no new start, no stop without force.
        assert b"PD session" in refused(m.start_power_delivery().command)
        assert b"add A5 to force" in refused(m.stop_power_delivery().command)

        def status() -> m.PowerInputStatus:
            return m.decode_power_input(ok(link, m.get_power_input()))

        # Another current of the 5 V offer. The reply is the status of the
        # moment: asked for, the contract made before still in force. The
        # source has answered by the next read.
        power = m.decode_power_input(ok(link, m.request_power_source(1, 1505)))
        assert power.pd_state is PdState.REQUESTED and not power.contract
        assert (power.contract_mv, power.contract_ma) == (5000, 3000)
        assert refused(m.request_power_source(1, 500).command) == (
            b"negotiation in progress"
        )
        power = status()
        assert power.contract and (power.contract_mv, power.contract_ma) == (5000, 1500)
        # The source gives at most 3 A.
        ok(link, m.request_power_source(1, 5000))
        power = status()
        assert power.contract_ma == 3000 and power.requested_position == 1
        assert refused(m.request_power_source(2, 3000).command) == (
            b"object is not a fixed supply of 4.75 to 5.25 V"
        )
        assert (
            refused(m.request_power_source(5, 3000).command) == b"no such source object"
        )
        assert refused(bytes([0x9A, 2, 1, 50, 0])) == (
            b"current must be 100 to 5000 mA"
        )
        # Forced off: the source's default power, no contract.
        off = m.decode_power_input(ok(link, m.stop_power_delivery(force=True)))
        assert not off.pd_on and not off.contract
        assert off.pd_state is PdState.DEFAULT_POWER
        assert off.contract_mv == 0 and off.power_good
        assert refused(m.request_power_source(1, 500).command) == b"PD is off"
        assert refused(m.power_hard_reset().command) == b"PD is off"
        ok(link, m.stop_power_delivery())  # off already: nothing to refuse
        on = m.decode_power_input(ok(link, m.start_power_delivery(2000)))
        assert on.pd_on and not on.contract
        assert on.pd_state is PdState.WAITING_FOR_SOURCE and not on.sources
        assert refused(m.request_power_source(1, 500).command) == (
            b"negotiation in progress"
        )
        on = status()
        assert on.contract and on.contract_ma == 2000 and len(on.sources) == 4
        # A hard reset: the reply is the status before it; then the source
        # starts over, and the controller asks for the current of the start.
        assert m.decode_power_input(ok(link, m.power_hard_reset())).contract
        again = status()
        assert again.contract and again.contract_ma == 2000
        # Wrong requests: no action, an unknown one, a missing confirmation.
        for frame in (
            bytes([0x9A]),
            bytes([0x9A, 4]),
            bytes([0x9A, 0, 0x00]),
            bytes([0x9A, 3]),
            bytes([0x9A, 1, 0]),
        ):
            assert refused(frame).startswith(b"Expected [02 9A 00]")
        assert status().contract
        # A source that does not send its offers: no request can be made.
        ok(link, m.stop_power_delivery(force=True))
        ctrl.pd_source = "silent"
        ok(link, m.start_power_delivery())
        assert status().pd_state is PdState.NO_ANSWER
        assert refused(m.request_power_source(1, 500).command) == (
            b"no Source_Capabilities received yet"
        )


def test_set_power_input_on_a_board_without_one() -> None:
    plain = FakeController(
        features=Feature.RANGE | Feature.MODES | Feature.LARGER_PATTERN
    )
    with Transport(FakePort(plain)) as link:
        reply = raw(link, bytes([0x9A, 0]))
        assert (reply.status, reply.payload) == (
            1,
            b"No power-input hardware on this variant",
        )
    older = FakeController(features=Feature.RANGE | Feature.MODES)
    with Transport(FakePort(older)) as link:
        assert raw(link, bytes([0x9A, 0])).status == ErrorCode.UNKNOWN_CMD


def test_metronome_counts_frames(link: Transport, ctrl: FakeController) -> None:
    idle = m.decode_metronome(ok(link, m.get_metronome()))
    assert not idle.sending and idle.metronome_hz == 8000
    assert (idle.ticks_per_frame, idle.pairs_per_frame) == (20, 10)
    ok(link, m.set_refresh_rate(200))
    ok(link, m.all_on())
    time.sleep(0.05)
    busy = m.decode_metronome(ok(link, m.get_metronome()))
    assert busy.sending and busy.ticks_per_frame == 40
    assert busy.frames > idle.frames and busy.ticks > idle.ticks
    assert not busy.supply_sampled  # no power input on this board
    # Its own count: clearing the frames-sent counter leaves it.
    ok(link, m.reset_frames_sent())
    assert m.decode_u32(ok(link, m.get_frames_sent())) < busy.frames
    assert m.decode_metronome(ok(link, m.get_metronome())).frames >= busy.frames


def test_power_input() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES | Feature.POWER_INPUT)
    with Transport(FakePort(ctrl)) as link:
        power = m.decode_power_input(ok(link, m.get_power_input()))
        assert power.contract and power.pd_state is PdState.CONTRACT
        # The firmware asks for about 5 V, whatever else the source offers.
        assert (power.contract_mv, power.contract_ma) == (5000, 3000)
        assert [s.millivolts for s in power.sources] == [5000, 9000, 15000, 20000]
        assert power.requested_source is power.sources[0]
        assert m.decode_metronome(ok(link, m.get_metronome())).supply_sampled
        assert raw(link, bytes([0x9B, 0x01])).status == 1


@pytest.mark.parametrize(
    ("frame", "kwargs"),
    [
        (bytes([0xD2]), {"firmware_record": 1}),
        (bytes([0xD2]), {"capabilities": Capability.G6_MODE}),
        (bytes([0x95]), {"features": Feature.RANGE}),
        (bytes([0x9B]), {"features": Feature.RANGE | Feature.MODES}),
    ],
)
def test_commands_a_build_lacks_show_the_glyph(
    frame: bytes, kwargs: dict[str, object]
) -> None:
    # What the library's gates protect against: sent raw, the command is unknown.
    ctrl = FakeController(**kwargs)  # type: ignore[arg-type]
    with Transport(FakePort(ctrl)) as link:
        assert raw(link, frame).status == ErrorCode.UNKNOWN_CMD
        assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_power_input_on_a_board_without_one_is_refused_in_the_reply() -> None:
    # A build newer than the power input knows the command: no glyph, the
    # display runs on. (The library does not send it without the feature.)
    ctrl = FakeController(
        features=Feature.RANGE | Feature.MODES | Feature.LARGER_PATTERN
    )
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.all_on())
        reply = raw(link, bytes([0x9B]))
        assert reply.status == 1
        assert reply.text == "No power-input hardware on this variant"
        assert ctrl.state is ArenaState.ALL_ON


def test_rows_source_of_the_simulated_controller() -> None:
    stored = FakeController(rows=4, cols=10, rows_source=RowsSource.STORED)
    with Transport(FakePort(stored)) as link:
        rows = m.decode_active_rows(ok(link, m.get_active_rows()))
        assert (rows.rows, rows.build_rows, rows.stored) == (4, 4, True)
    damaged = FakeController(rows=4, cols=10, rows_source=RowsSource.DAMAGED)
    with Transport(FakePort(damaged)) as link:
        rows = m.decode_active_rows(ok(link, m.get_active_rows()))
        assert rows.source is RowsSource.DAMAGED
    with pytest.raises(ValueError, match="all its rows"):
        FakeController(rows=2, build_rows=4, rows_source=RowsSource.DEFAULT)


def test_crash_report_empty(link: Transport) -> None:
    assert not m.decode_crash_report(ok(link, m.get_crash_report())).present


def test_telemetry_drain_and_ack(link: Transport) -> None:
    ok(link, m.all_on())
    ok(link, m.all_off())
    records = []
    ack = None
    while True:
        block = decode_telemetry_block(ok(link, m.get_telemetry_block(ack)))
        records += block.records
        ack = block.last_seq if block.records else ack
        if not block.more:
            break
    cmds = [r.opcode for r in records if isinstance(r, CommandRecord)]
    assert cmds[-2:] == [Opcode.ALL_ON, Opcode.ALL_OFF]
    assert any(
        isinstance(r, StateRecord) and r.new_state is ArenaState.ALL_ON for r in records
    )
    # After acknowledging, the next block starts after the last record seen.
    block = decode_telemetry_block(ok(link, m.get_telemetry_block(ack)))
    assert all(r.seq > (ack or 0) for r in block.records)


def test_an_upload_chunk_writes_no_command_record(link: Transport) -> None:
    """As the firmware: the begin and the commit are logged, the chunks not."""
    data = make_test_pattern(2, 10, 30)
    assert len(data) > 4096
    assert upload(link, 0, data).ok
    block = decode_telemetry_block(ok(link, m.get_telemetry_block()))
    assert not block.more
    cmds = [r.opcode for r in block.records if isinstance(r, CommandRecord)]
    assert Opcode.UPLOAD_CHUNK not in cmds
    assert cmds[-2:] == [Opcode.UPLOAD_BEGIN, Opcode.UPLOAD_COMMIT]


def test_telemetry_block_respects_budget(link: Transport) -> None:
    for _ in range(20):
        ok(link, m.get_refresh_rate())
    block = decode_telemetry_block(ok(link, m.get_telemetry_block(max_bytes=40)))
    assert block.more
    assert (
        sum(len(r.params) + 13 for r in block.records if isinstance(r, CommandRecord))
        <= 40
    )


def test_diag_output_lines_on_debug_build(caplog: pytest.LogCaptureFixture) -> None:
    ctrl = FakeController(firmware_flags=FirmwareFlag.DEBUG_BUILD)
    with Transport(FakePort(ctrl)) as t:
        assert send(t, m.set_diag_output(True)).text == "diag on"
        with caplog.at_level(logging.INFO, logger="arena_interface.firmware"):
            ok(t, m.get_refresh_rate())
    assert "[cmd] reply status=0" in caplog.text


# -- panel firmware ---------------------------------------------------------


def test_firmware_upload_and_isp(link: Transport) -> None:
    app = bytes(range(256)) * 10
    image = _panel_image(app)
    stored = m.check(upload(link, UPLOAD_TARGET_FIRMWARE, image, chunk=1000))
    assert m.decode_u32(stored.payload) == crc32(image)
    info = m.decode_firmware_info(ok(link, m.get_firmware_info()))
    assert (info.magic, info.version) == ("G6PANFW", "sim")
    assert (info.crc32, info.size) == (crc32(app), len(app))
    assert ok(link, m.program_panel(3))
    for request in (m.program_panel(21), m.verify_panel(21)):  # 20 panels on 2x10
        refused = send(link, request)
        assert (refused.status, refused.text) == (1, "panel numbers are 1-based (1..N)")


def test_verify_compares_the_panel_with_the_stored_image(
    link: Transport, ctrl: FakeController
) -> None:
    """As the firmware: the CRC the panel runs against the CRC in the footer."""
    app = bytes(range(256)) * 10
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(app), chunk=1000))
    want = crc32(app)
    # No panel runs the image yet.
    before = send(link, m.verify_panel(3))
    assert before.status == 1
    assert before.text == (
        f"panel 3 running-app CRC=0x0A120004 expected=0x{want:08X} "
        "-> MISMATCH (a different firmware is running)"
    )
    ok(link, m.program_panel(3))
    after = send(link, m.verify_panel(3))
    assert after.status == 0
    assert after.text == (
        f"panel 3 running-app CRC=0x{want:08X} expected=0x{want:08X} "
        "-> MATCH (this firmware is installed)"
    )
    # Its neighbor was not programmed, and the inventory says the same.
    assert send(link, m.verify_panel(4)).status == 1
    ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
    entries = inventory(link).entries
    assert entries[2].status is PanelStatus.FW_MATCH
    assert entries[3].status is PanelStatus.FW_DIFFERS
    assert entries[2].crc32 == want and inventory(link).reference_crc32 == want
    # Another image: the panel that matched differs now.
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(app + b"\x01")))
    assert send(link, m.verify_panel(3)).status == 1


def test_verify_covers_the_length_the_footer_names(link: Transport) -> None:
    """The panel computes its CRC over the stored image's length, not its own."""
    app = bytes(range(256)) * 10
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(app)))
    ok(link, m.program_panel(3))
    # An image that is the first 2048 bytes of what the panel runs: a match.
    short = app[:2048]
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(short)))
    reply = send(link, m.verify_panel(3))
    assert reply.status == 0 and f"CRC=0x{crc32(short):08X}" in reply.text
    ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
    inv = inventory(link)
    assert inv.entries[2].status is PanelStatus.FW_MATCH
    assert (inv.entries[2].crc32, inv.fingerprint_length) == (crc32(short), 2048)
    # A longer image with the same beginning: the panel's flash ends before it.
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(app + bytes(16))))
    assert send(link, m.verify_panel(3)).status == 1
    # Without an image the fingerprint covers the first 65536 bytes.
    ok(link, m.purge_memory())
    ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
    inv = inventory(link)
    assert inv.entries[2].status is PanelStatus.FW_NO_REFERENCE
    assert inv.entries[2].crc32 == crc32(app.ljust(65536, b"\xff"))
    assert inv.entries[3].crc32 != inv.entries[2].crc32  # never programmed


def test_program_checks_the_image_against_its_footer(
    link: Transport, ctrl: FakeController
) -> None:
    """A file whose bytes are not what its footer says is not programmed."""
    app = bytes(range(256)) * 10
    good = _panel_image(app)
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, good))
    ok(link, m.program_panel(3))
    damaged = bytes([good[0] ^ 1]) + good[1:]  # the footer still names the old CRC
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, damaged))
    refused = send(link, m.program_panel(4))
    assert refused.status == 1
    assert refused.text == (
        f"staged CRC mismatch: panel=0x{crc32(damaged[:-32]):08X} "
        f"expected=0x{crc32(app):08X} (len={len(app)})"
    )
    assert set(ctrl._panel_flash) == {3}
    # Verify compares with the footer only: panel 3 still runs what it names.
    assert send(link, m.verify_panel(3)).status == 0
    assert send(link, m.verify_panel(4)).status == 1


def test_a_program_that_fails_voids_the_identity_record(
    link: Transport, ctrl: FakeController
) -> None:
    """As the firmware: the record is dropped before the image is read."""
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    assert m.decode_panel_identity(ok(link, m.get_panel_identity(3))).read
    assert send(link, m.program_panel(3)).text == "no firmware on SD"
    void = m.decode_panel_identity(ok(link, m.get_panel_identity(3)))
    assert void.stale and not void.read
    # A verify reads the panel only: the record of another panel stays.
    assert send(link, m.verify_panel(4)).text == "no firmware on SD"
    assert m.decode_panel_identity(ok(link, m.get_panel_identity(4))).read
    # Refused before the outputs are touched: nothing is dropped.
    assert not raw(link, bytes([Opcode.PROGRAM_PANEL, 5, 0])).ok
    assert m.decode_panel_identity(ok(link, m.get_panel_identity(5))).read


def test_program_and_verify_need_an_image_with_a_footer_and_a_panel(
    link: Transport, ctrl: FakeController
) -> None:
    app = bytes(range(256)) * 10
    good = _panel_image(app)
    requests = (m.program_panel(3), m.verify_panel(3))
    for request in requests:
        assert send(link, request).text == "no firmware on SD"
    files = {
        "firmware too small": good[-32:],
        "bad footer magic": app + b"G6PANEL\0" + good[-24:],
        "footer size mismatch": app + b"\0" + good[-32:],
    }
    for text, data in files.items():
        m.check(upload(link, UPLOAD_TARGET_FIRMWARE, data))
        for request in requests:
            refused = send(link, request)
            assert (refused.status, refused.text) == (1, text)
    assert ctrl._panel_flash == {}  # nothing was programmed
    # A panel that does not answer: neither programmed nor a match.
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, good))
    ctrl.absent_panels = {3}
    texts = [send(link, request) for request in requests]
    assert [reply.status for reply in texts] == [1, 1]
    assert texts[0].text == (
        "ISP_ENTER: no valid reply \u2014 is the panel at this index running this "
        "ISP firmware? (also check wiring/CIPO)"
    )
    assert texts[1].text == (
        "ISP_ENTER: no valid reply (is the panel running this ISP firmware?)"
    )
    assert ctrl._panel_flash == {}
    # The card is taken out: the image cannot be read.
    ctrl.absent_panels = set()
    ctrl.sd_card = False
    for request in requests:
        assert send(link, request).text == "no firmware on SD"
    assert send(link, m.get_firmware_info()).text == "No firmware image present"
    assert ctrl._panel_flash == {}
    ctrl.sd_card = True
    assert m.decode_firmware_info(ok(link, m.get_firmware_info())).size == len(app)
    done = send(link, m.program_panel(3))
    assert (done.status, done.text) == (
        0,
        f"panel 3 flashed via OTA ({len(app)} bytes) in 0.0 s "
        "(stream 0 + verify 0 + commit 0 + boot 0 ms, 10 pages)",
    )


def test_a_shorter_image_keeps_the_end_of_a_longer_one(link: Transport) -> None:
    """The panel's updater writes the 4096-byte sectors the image covers."""
    first, second = bytes([1]) * 4096, bytes([2]) * 4096
    stored = {
        name: _panel_image(app)
        for name, app in {
            "both": first + second,
            "first": first,
            "erased": first + b"\xff" * 4096,
            "part": first[:1000],
            "part and erased": first[:1000] + b"\xff" * 3096 + second,
        }.items()
    }

    def matches(name: str) -> bool:
        m.check(upload(link, UPLOAD_TARGET_FIRMWARE, stored[name]))
        return send(link, m.verify_panel(3)).status == 0

    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, stored["both"]))
    ok(link, m.program_panel(3))
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, stored["first"]))
    ok(link, m.program_panel(3))
    # The second sector was not written: the panel still holds the longer image.
    assert matches("first") and matches("both") and not matches("erased")
    # An image that ends inside a sector: the rest of that sector is written.
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, stored["part"]))
    ok(link, m.program_panel(3))
    assert matches("part") and matches("part and erased") and not matches("both")


def test_no_program_while_an_identity_sweep_runs(
    link: Transport, ctrl: FakeController
) -> None:
    """As the firmware: refused before the outputs are touched; a verify runs."""
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(bytes(100))))
    ctrl.sweep_reads = 3
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    ok(link, m.set_ao_voltage(1000))
    refused = send(link, m.program_panel(3))
    assert (refused.status, refused.text) == (1, "Panel identity sweep in progress")
    assert ctrl._ao_mv == 1000 and ctrl._panel_flash == {}
    assert send(link, m.verify_panel(3)).text.endswith(
        "MISMATCH (a different firmware is running)"
    )


def test_isp_requires_all_off(link: Transport) -> None:
    ok(link, m.all_on())
    assert send(link, m.program_panel(1)).status == ErrorCode.DISPLAY_ACTIVE


# -- faults -----------------------------------------------------------------


def test_unplug_raises_disconnected(link: Transport, ctrl: FakeController) -> None:
    ctrl.unplug()
    with pytest.raises(DeviceDisconnected):
        send(link, m.get_file_count())


def test_reconnect_keeps_controller_state(ctrl: FakeController) -> None:
    with Transport(FakePort(ctrl)) as t:
        ok(t, m.set_refresh_rate(800))
    ctrl.unplug()
    with Transport(FakePort(ctrl)) as t:
        assert m.decode_u16(ok(t, m.get_refresh_rate())) == 800


def test_system_reset_drops_link_and_resets_state(ctrl: FakeController) -> None:
    with Transport(FakePort(ctrl)) as t:
        ok(t, m.set_operating_mode(OperatingMode.TWO_PHOTON))
        ok(t, m.set_refresh_rate(800))  # after the mode, which sets its own rate
        assert send(t, m.system_reset()).text == "rebooting"
        with pytest.raises(DeviceDisconnected):
            send(t, m.get_file_count())
    with Transport(FakePort(ctrl)) as t:
        assert m.decode_u16(ok(t, m.get_refresh_rate())) == 400
        mode = m.decode_operating_mode(ok(t, m.get_operating_mode()))
        assert mode.mode is OperatingMode.STANDARD
        health = m.decode_health(ok(t, m.get_health()))
        assert health.breadcrumb_valid
        assert health.previous_op is m.HealthOp.COMMAND


def test_muted_controller_times_out(link: Transport, ctrl: FakeController) -> None:
    ctrl.muted = True
    with pytest.raises(DeviceTimeout):
        link.request(Opcode.ALL_OFF, timeout=0.05)


def test_response_delay(link: Transport, ctrl: FakeController) -> None:
    ctrl.response_delay = 0.1
    with pytest.raises(DeviceTimeout):
        link.request(Opcode.ALL_OFF, timeout=0.03)
    ctrl.response_delay = 0.02
    assert send(link, m.get_file_count()).ok


def test_injected_noise_is_skipped(link: Transport, ctrl: FakeController) -> None:
    ctrl.inject(bytes([0xC8]))  # no frame starts with this byte
    assert send(link, m.get_file_count()).ok
    assert link.discarded == 1


def test_bytes_that_are_no_frame_are_dropped(
    link: Transport, ctrl: FakeController
) -> None:
    assert ctrl.feed(bytes([0x55, 0x01, 0x02])) == b""
    assert send(link, m.get_file_count()).ok
    assert m.decode_link_counters(ok(link, m.get_link_counters())).bytes_dropped == 3


def test_received_log(link: Transport, ctrl: FakeController) -> None:
    send(link, m.all_off())
    assert ctrl.received[-1] == bytes([0x00]) == m.all_off().command
    send(link, m.set_refresh_rate(400))
    assert ctrl.received[-1] == bytes([0x16, 0x90, 0x01])


def test_make_test_pattern_layout() -> None:
    data = make_test_pattern(2, 10, 3, GrayLevel.GS2)
    assert data[:4] == b"G6PT"
    assert len(data) == 18 + 3 * (4 + 20 * 53 + 2)
    assert struct.unpack_from("<H", data, 6)[0] == 3


# -- the panels as a fleet ---------------------------------------------------


def _panel_image(app: bytes) -> bytes:
    """A panel firmware file: the image and its 32-byte footer."""
    footer = b"G6PANFW\x00" + b"sim".ljust(16, b"\x00")
    return app + footer + struct.pack("<II", crc32(app), len(app))


def inventory(link: Transport, first: int = 0) -> m.PanelInventory:
    return m.decode_panel_inventory(ok(link, m.get_panel_inventory(first)))


def test_inventory_after_a_start(link: Transport) -> None:
    inv = inventory(link)
    assert inv.complete and inv.settled and inv.panel_count == 20
    assert inv.present == tuple(range(1, 21)) and inv.absent == ()
    # No panel image on the controller: fingerprints of a prefix, no reference.
    assert PanelInventoryFlag.FP_PREFIX in inv.flags
    assert PanelInventoryFlag.REF_PRESENT not in inv.flags
    assert {e.status for e in inv.entries} == {PanelStatus.FW_NO_REFERENCE}
    assert len(set(inv.fingerprints.values())) == 1 and len(inv.fingerprints) == 20


def test_presence_scan_finds_a_missing_panel(
    link: Transport, ctrl: FakeController
) -> None:
    before = inventory(link)
    ctrl.absent_panels = {8}
    assert inventory(link).absent == ()  # not noticed without a scan
    after = m.decode_panel_inventory(ok(link, m.panel_inventory_scan()))
    assert after.absent == (8,) and len(after.present) == 19
    assert after.scan_id != before.scan_id
    assert after.entries[7].crc32 == 0 and 8 not in after.fingerprints
    assert after.fingerprints[7] == before.fingerprints[7]  # the others keep theirs
    # The panel comes back: present, not fingerprinted until the next sweep.
    ctrl.absent_panels = set()
    back = m.decode_panel_inventory(ok(link, m.panel_inventory_scan()))
    assert back.entries[7].status is PanelStatus.PRESENT and 8 not in back.fingerprints
    swept = m.decode_panel_inventory(
        ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
    )
    assert swept.entries[7].status is PanelStatus.FW_NO_REFERENCE


def test_fingerprints_compare_with_the_stored_panel_image(
    link: Transport, ctrl: FakeController
) -> None:
    app = bytes(range(256)) * 8
    image = _panel_image(app)
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, image))
    info = m.decode_firmware_info(ok(link, m.get_firmware_info()))
    before = inventory(link)
    ok(link, m.program_panel(3))
    # Programming changes the panel, not what the inventory holds.
    now = inventory(link)
    assert now == replace(before, age_ms=now.age_ms)
    inv = m.decode_panel_inventory(
        ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
    )
    assert PanelInventoryFlag.REF_PRESENT in inv.flags
    assert PanelInventoryFlag.FP_PREFIX not in inv.flags
    # The image without its footer, as GET_FIRMWARE_INFO names it.
    assert (inv.reference_crc32, inv.fingerprint_length) == (crc32(app), len(app))
    assert (inv.reference_crc32, inv.fingerprint_length) == (info.crc32, info.size)
    assert inv.entries[2].status is PanelStatus.FW_MATCH
    assert inv.entries[2].crc32 == crc32(app)
    assert inv.entries[0].status is PanelStatus.FW_DIFFERS
    assert inv.entries[0].crc32 != crc32(app)


def test_an_image_without_a_valid_footer_is_no_reference(link: Transport) -> None:
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, bytes(range(256)) * 8))
    inv = m.decode_panel_inventory(
        ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
    )
    assert PanelInventoryFlag.FP_PREFIX in inv.flags and inv.reference_crc32 == 0
    assert {e.status for e in inv.entries} == {PanelStatus.FW_NO_REFERENCE}


def test_a_fingerprint_sweep_takes_a_while(
    link: Transport, ctrl: FakeController
) -> None:
    ctrl.sweep_reads = 2
    started = m.decode_panel_inventory(
        ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
    )
    assert PanelInventoryFlag.FP_IN_PROGRESS in started.flags
    assert not started.settled and started.fingerprints == {}
    assert {e.status for e in started.entries} == {PanelStatus.PRESENT}
    assert not inventory(link).settled  # one read: still running
    ok(link, m.all_on())
    assert not inventory(link).settled  # a display holds the sweep
    assert not inventory(link).settled
    ok(link, m.all_off())
    done = inventory(link)
    assert done.settled and len(done.fingerprints) == 20
    assert done.scan_id == started.scan_id  # a sweep is not a new scan


def test_an_identity_sweep_takes_a_while(link: Transport, ctrl: FakeController) -> None:
    ctrl.sweep_reads = 2
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    summary = m.decode_panel_identity_summary(ok(link, m.get_panel_identity()))
    assert summary.running and not summary.completed
    assert (summary.sweep_id, summary.panels_read) == (1, 0)
    assert not m.decode_panel_identity(ok(link, m.get_panel_identity(1))).asked
    summary = m.decode_panel_identity_summary(ok(link, m.get_panel_identity()))
    assert summary.completed and not summary.running and summary.panels_read == 20


def test_programming_a_panel_voids_its_identity_record(link: Transport) -> None:
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(bytes(100))))
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    ok(link, m.program_panel(3))
    stale = m.decode_panel_identity(ok(link, m.get_panel_identity(3)))
    assert stale.stale and stale.asked and not stale.read and stale.label is None
    assert m.decode_panel_identity(ok(link, m.get_panel_identity(4))).read


VECTORS = json.loads(
    (Path(__file__).parent / "data" / "command_frame_vectors.json").read_text()
)


@pytest.mark.parametrize("sequence", VECTORS["sequences"], ids=lambda s: s["name"][:60])
def test_the_controller_runs_the_sequences_of_the_wire_format(sequence: dict) -> None:
    """What the host writes; which commands run, each when its last byte is read."""
    ctrl = FakeController()
    ran: list[tuple[int, int, str]] = []
    last_at = None
    for at, data in sequence["writes"]:
        for reply in frames(ctrl.feed(bytes.fromhex(data))):
            ran.append((reply.request, reply.opcode, ctrl.received[len(ran)][1:].hex()))
            last_at = at
    assert ran == [tuple(entry) for entry in sequence["expect"]]
    assert last_at is not None and last_at <= sequence["last_by_ms"]
    assert len(ctrl.received) == len(ran)


def test_a_frame_that_stays_incomplete_waits(ctrl: FakeController) -> None:
    """As long as it must: no time ends it, the next marker does."""
    whole = encode_frame(7, Opcode.GET_CONTROLLER_INFO)
    payload = bytes(stream_frame_size(20, GrayLevel.GS2))
    stream = encode_frame(6, Opcode.STREAM_FRAME, payload)
    wait = _own_clock(ctrl)
    assert ctrl.feed(stream[:500]) == b""
    wait(10.0)
    assert ctrl.feed(b"") == b"" and ctrl.received == []
    # A whole command behind it is run at once: its marker ends the frame.
    (reply,) = frames(ctrl.feed(whole))
    assert (reply.request, reply.opcode) == (7, Opcode.GET_CONTROLLER_INFO)
    assert ctrl.received == [bytes([Opcode.GET_CONTROLLER_INFO])]
    counters = m.decode_link_counters(ctrl._link_counters(b"").payload)
    assert (counters.unfinished_frames, counters.bad_frames) == (1, 0)
    assert (counters.commands_run, counters.replies_sent) == (1, 1)
    assert counters.bytes_dropped == 500
    # Two starts and then a command: two unfinished frames.
    two = FakeController()
    assert len(frames(two.feed(stream[:20] + stream[:20] + whole))) == 1
    counters = m.decode_link_counters(two._link_counters(b"").payload)
    assert (counters.unfinished_frames, counters.bytes_dropped) == (2, 40)
    # A frame that comes in two pieces a long time apart is whole.
    slow = FakeController()
    wait = _own_clock(slow)
    assert slow.feed(stream[:500]) == b""
    wait(2.0)
    (reply,) = frames(slow.feed(stream[500:]))
    assert (reply.request, reply.opcode, reply.body[0]) == (6, Opcode.STREAM_FRAME, 0)


def test_a_damaged_frame_is_not_run(ctrl: FakeController) -> None:
    damaged = bytearray(encode_frame(5, Opcode.ALL_ON, bytes([3])))
    damaged[5] ^= 0x01  # the range
    assert ctrl.feed(bytes(damaged)) == b""
    assert ctrl.state is ArenaState.ALL_OFF and ctrl.received == []
    (reply,) = frames(ctrl.feed(encode_frame(6, Opcode.GET_LINK_COUNTERS)))
    counters = m.decode_link_counters(reply.body[1:])
    assert (counters.bad_frames, counters.commands_run) == (1, 1)
    assert (counters.unfinished_frames, counters.replies_dropped) == (0, 0)
    assert counters.bytes_dropped == len(damaged)


def test_a_command_with_request_number_0_is_not_run(ctrl: FakeController) -> None:
    assert ctrl.feed(encode_frame(UNASKED, Opcode.ALL_ON)) == b""
    assert ctrl.state is ArenaState.ALL_OFF and ctrl.received == []
    counters = m.decode_link_counters(ctrl._link_counters(b"").payload)
    assert (counters.refused, counters.commands_run, counters.replies_sent) == (1, 0, 0)


def test_a_plain_command_that_is_too_long_is_refused(
    link: Transport, ctrl: FakeController
) -> None:
    longest = raw(link, bytes([Opcode.ALL_ON]) + bytes(MAX_PLAIN_LENGTH - 1))
    assert longest.text != "Command too long"  # run, and refused by its own check
    refused = raw(link, bytes([Opcode.ALL_ON]) + bytes(MAX_PLAIN_LENGTH))
    assert (refused.status, refused.text) == (1, "Command too long")
    assert ctrl.state is ArenaState.ALL_OFF and ctrl.last_error is None
    counters = m.decode_link_counters(ok(link, m.get_link_counters()))
    assert counters.refused == 1
    assert counters.version == 2 and len(counters.raw) == 29  # seven numbers


def test_replies_carry_the_request_number_and_the_opcode(ctrl: FakeController) -> None:
    out = ctrl.feed(
        encode_frame(200, Opcode.GET_REFRESH_RATE) + encode_frame(201, 0x71)
    )
    first, second = frames(out)
    assert (first.request, first.opcode, first.body[0]) == (
        200,
        Opcode.GET_REFRESH_RATE,
        0,
    )
    assert (second.request, second.opcode, second.body[0]) == (201, 0x71, 1)
    # The same number twice runs twice.
    assert len(frames(ctrl.feed(encode_frame(201, 0x17) * 2))) == 2


def test_debug_text_comes_in_frames_sent_unasked(ctrl: FakeController) -> None:
    ctrl.firmware_flags |= FirmwareFlag.DEBUG_BUILD
    ctrl.feed(encode_frame(1, Opcode.SET_DIAG_OUTPUT, bytes([1])))
    text, reply = frames(ctrl.feed(encode_frame(2, Opcode.GET_FILE_COUNT)))
    assert (text.request, text.opcode) == (UNASKED, UNASKED_TEXT)
    assert (
        text.body.decode().endswith("[cmd] reply status=0") and b"\n" not in text.body
    )
    assert (reply.request, reply.opcode) == (2, Opcode.GET_FILE_COUNT)


def _own_clock(ctrl: FakeController) -> Callable[[float], None]:
    """Give the controller's receive timing a clock that the test moves."""
    now = [time.monotonic()]
    ctrl._clock = lambda: now[0]

    def wait(seconds: float) -> None:
        now[0] += seconds

    return wait


def test_programming_a_panel_restarts_it(link: Transport) -> None:
    """The panel starts its new firmware: what was not stored is gone."""
    m.check(upload(link, UPLOAD_TARGET_FIRMWARE, _panel_image(bytes(100))))
    ok(link, m.set_panel_bank_windows(3, 4, 0, _OTHER))
    stored = m.set_panel_trig_windows(3, 4, _OTHER, rising_edge=True, store=True)
    ok(link, stored)
    ok(link, m.program_panel(3))
    three = _scan_of(link, 3)
    assert three.active_is_build_default and three.active_windows == _TABLE
    trigger = _trigger_of(link, 3)
    assert trigger.rising_edge and trigger.windows == _OTHER  # the stored one
    assert _label_of(link, 3).serial == 1003
    # The panel beside it runs on.
    assert _scan_of(link, 4).active_windows == _OTHER


def test_inventory_of_forty_panels_takes_two_pages() -> None:
    ctrl = FakeController(rows=4, cols=10)
    with Transport(FakePort(ctrl)) as link:
        first, second = inventory(link), inventory(link, 32)
        assert [e.panel for e in first.entries] == list(range(1, 33))
        assert [e.panel for e in second.entries] == list(range(33, 41))
        assert first.scan_id == second.scan_id and not first.complete
        assert inventory(link, 40).entries == ()  # past the end


def test_panel_scan_is_refused_during_a_display(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.all_on())
    reply = send(link, m.panel_inventory_scan())
    assert reply.status == ErrorCode.DISPLAY_ACTIVE
    assert reply.text == "Stop display before rescanning panels"
    assert ctrl.state is ArenaState.ALL_ON  # refused in the reply: no glyph
    assert inventory(link).complete  # reading is always allowed
    assert raw(link, bytes([0xD0, 0x03])).status == 1


def test_identity_sweep(link: Transport, ctrl: FakeController) -> None:
    summary = m.decode_panel_identity_summary(ok(link, m.get_panel_identity()))
    assert not summary.completed and summary.panels_read == 0
    assert not m.decode_panel_identity(ok(link, m.get_panel_identity(1))).asked
    ctrl.absent_panels = {8}
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    summary = m.decode_panel_identity_summary(ok(link, m.get_panel_identity()))
    assert summary.completed and not summary.running
    assert (summary.panel_count, summary.panels_read, summary.sweep_id) == (20, 19, 1)
    one = m.decode_panel_identity(ok(link, m.get_panel_identity(1)))
    assert one.asked and one.read and one.sweep_id == 1
    assert one.scan is not None and one.trigger is not None and one.label is not None
    assert one.scan.active_mode == 1  # bank windows
    assert one.scan.active_is_build_default and one.scan.stored_mode is None
    assert not one.trigger.table_set and not one.trigger.rising_edge
    assert one.label.has_label and one.label.serial == 1001
    other = m.decode_panel_identity(ok(link, m.get_panel_identity(2)))
    assert other.label is not None and other.label.chip_id != one.label.chip_id
    # A panel that did not answer the scan is not asked.
    missing = m.decode_panel_identity(ok(link, m.get_panel_identity(8)))
    assert not missing.asked and not missing.read
    assert raw(link, bytes([0xDE, 21])).status == 1
    assert raw(link, bytes([0xD1, 0, 0])).status == 1


def test_identity_sweep_needs_its_feature() -> None:
    ctrl = FakeController(features=Feature.PANEL_INVENTORY | Feature.RANGE)
    with Transport(FakePort(ctrl)) as link:
        assert raw(link, bytes([0xD0, 0x02])).status == 1  # an action it lacks
        assert ctrl.state is ArenaState.ALL_OFF
        assert raw(link, bytes([0xDE])).status == ErrorCode.UNKNOWN_CMD
        assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_reply_check_counts_frames(link: Transport, ctrl: FakeController) -> None:
    stats = m.decode_panel_reply_stats(ok(link, m.get_panel_reply_stats()))
    assert stats.check_on and (stats.panels, len(stats.bad_per_panel)) == (20, 20)
    assert stats.checked == 0 and stats.last_bad_panel is None
    ctrl.absent_panels = {8}
    ok(link, m.panel_inventory_scan())
    ok(link, m.all_on())
    time.sleep(0.05)
    stats = m.decode_panel_reply_stats(ok(link, m.get_panel_reply_stats()))
    # Every reply is judged: 19 match, and the empty position counts as absent.
    assert stats.checked > 0 and stats.bad == 0 and stats.psram_unsettled == 0
    assert stats.checked == stats.match + stats.absent
    assert stats.match == 19 * stats.absent and stats.shift == (stats.match, 0, 0)
    # A scan with the display stopped does not change what was counted.
    ok(link, m.all_off())
    stopped = m.decode_panel_reply_stats(ok(link, m.get_panel_reply_stats()))
    ctrl.absent_panels = set()
    ok(link, m.panel_inventory_scan())
    again = m.decode_panel_reply_stats(ok(link, m.get_panel_reply_stats()))
    assert (again.checked, again.match, again.absent) == (
        stopped.checked,
        stopped.match,
        stopped.absent,
    )
    ok(link, m.all_on())
    # Off: nothing more is counted. Clear: back to zero.
    off = m.decode_panel_reply_stats(ok(link, m.set_panel_reply_check(False)))
    assert not off.check_on
    time.sleep(0.03)
    later = m.decode_panel_reply_stats(ok(link, m.get_panel_reply_stats()))
    assert later.checked == off.checked
    cleared = m.decode_panel_reply_stats(
        ok(link, m.set_panel_reply_check(True, clear=True))
    )
    assert cleared.check_on and cleared.checked < off.checked
    assert ctrl.state is ArenaState.ALL_ON  # allowed while the display runs
    assert raw(link, bytes([0xD5, 0x04])).status == 1


def test_panel_tail(link: Transport, ctrl: FakeController) -> None:
    ctrl.absent_panels = {2}
    ok(link, m.panel_inventory_scan())
    table = m.decode_panel_tail(ok(link, m.get_panel_tail()))
    assert table.check_on and table.logging
    assert (table.temperature_period, table.panels, len(table.rows)) == (10, 20, 20)
    assert table.rows[0].temperature_c == 30.0 and table.rows[0].flags == 0
    assert table.rows[1].temperature_c is None and table.rows[1].flags is None
    ok(link, m.set_panel_reply_check(False, temperature_period=0))
    table = m.decode_panel_tail(ok(link, m.get_panel_tail()))
    assert not table.check_on and table.temperature_period == 0


def test_panel_diagnostics(link: Transport, ctrl: FakeController) -> None:
    ctrl.absent_panels = {2}
    ok(link, m.panel_inventory_scan())
    diag = m.decode_panel_diag(ok(link, m.get_panel_diag(1)))
    assert diag.panel_status == 0 and diag.temperature_c == 30.0
    assert diag.messages == 0 and diag.scan_faults == 0
    # A place with no panel: the reason, and the bytes that were read.
    silent = send(link, m.get_panel_diag(2))
    assert silent.status == 1
    assert silent.payload == b"no valid reply:" + b"00" * 24
    # Refused before any panel is asked: a wrong request, a panel outside the
    # active rows, a display that runs.
    asked = list(ctrl.panel_queries)
    assert asked == [1, 2]
    assert raw(link, bytes([0xD6])).status == 1
    assert raw(link, bytes([0xD6, 1, 0])).status == 1
    for number in (0, 21):
        refused = raw(link, bytes([0xD6, number]))
        assert (refused.status, refused.payload) == (1, b"Panel number out of range")
    ok(link, m.all_on())
    busy = send(link, m.get_panel_diag(1))
    assert busy.status == ErrorCode.DISPLAY_ACTIVE
    time.sleep(0.03)
    ok(link, m.all_off())
    assert ctrl.panel_queries == asked
    # The panel counted the frames it was sent: its own count, which no
    # command of the controller clears.
    counted = m.decode_panel_diag(ok(link, m.get_panel_diag(1))).messages
    assert counted > 0
    ok(link, m.reset_frames_sent())
    assert m.decode_panel_diag(ok(link, m.get_panel_diag(1))).messages == counted
    # A panel pulled since the scan does not answer, whatever the inventory
    # still says of it; one put back answers again.
    ctrl.absent_panels = {2, 3}
    assert send(link, m.get_panel_diag(3)).payload.startswith(b"no valid reply")
    ctrl.absent_panels = set()
    assert m.decode_panel_diag(ok(link, m.get_panel_diag(2))).panel_status == 0


def test_panel_diagnostics_wait_for_a_sweep() -> None:
    ctrl = FakeController()
    ctrl.sweep_reads = 2
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.panel_inventory_scan(PanelScan.FINGERPRINT))
        refused = send(link, m.get_panel_diag(1))
        assert refused.status == 1 and b"sweep in progress" in refused.payload
        assert ctrl.panel_queries == []
        while not m.decode_panel_inventory(ok(link, m.get_panel_inventory())).settled:
            pass
        assert m.decode_panel_diag(ok(link, m.get_panel_diag(1))).panel_status == 0


def test_panel_diagnostics_wait_for_an_identity_sweep() -> None:
    ctrl = FakeController()
    ctrl.sweep_reads = 2
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
        # The inventory is settled; the identity sweep still runs.
        assert m.decode_panel_inventory(ok(link, m.get_panel_inventory())).settled
        refused = send(link, m.get_panel_diag(1))
        assert refused.status == 1 and b"sweep in progress" in refused.payload
        assert ctrl.panel_queries == []
        while m.decode_panel_identity_summary(ok(link, m.get_panel_identity())).running:
            pass
        assert m.decode_panel_diag(ok(link, m.get_panel_diag(1))).panel_status == 0


def test_panel_diagnostics_need_the_feature() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.PANEL_INVENTORY)
    with Transport(FakePort(ctrl)) as link:
        assert raw(link, bytes([0xD6, 1])).status == ErrorCode.UNKNOWN_CMD
        assert ctrl.panel_queries == []


def test_one_panel_of_the_reply_check_and_the_tail(
    link: Transport, ctrl: FakeController
) -> None:
    ctrl.absent_panels = {2}
    ok(link, m.panel_inventory_scan())
    before = m.decode_panel_reply_counts(ok(link, m.get_panel_reply_stats(1)))
    assert before.addressed and not before.reply_known and before.match == 0
    assert m.decode_panel_tail_record(ok(link, m.get_panel_tail(1))).accepted == 2
    ok(link, m.all_on())
    time.sleep(0.03)
    ok(link, m.all_off())
    stats = m.decode_panel_reply_stats(ok(link, m.get_panel_reply_stats()))
    one = m.decode_panel_reply_counts(ok(link, m.get_panel_reply_stats(1)))
    two = m.decode_panel_reply_counts(ok(link, m.get_panel_reply_stats(2)))
    assert one.panel == 1 and one.reply_known and not one.absent_in_inventory
    assert one.match > 0 and one.bad == 0 and one.last_class is None
    assert two.absent_in_inventory and two.match == 0 and two.absent == one.match
    # The panels together are the summary.
    assert stats.match == 19 * one.match and stats.absent == two.absent
    record = m.decode_panel_tail_record(ok(link, m.get_panel_tail(1)))
    table = m.decode_panel_tail(ok(link, m.get_panel_tail()))
    assert record.temperature_c == table.rows[0].temperature_c == 30.0
    assert record.matched == one.match and record.last_error is None
    assert record.temperature_age_s == 0.5 and record.accepted == 2
    gone = m.decode_panel_tail_record(ok(link, m.get_panel_tail(2)))
    assert gone.absent and gone.temperature_c is None and gone.matched == 0
    # Clearing the counters clears each panel's too, and the tail's message
    # counts; the latest temperature stays, and what the panel received last.
    ok(link, m.set_panel_reply_check(clear=True))
    cleared = m.decode_panel_reply_counts(ok(link, m.get_panel_reply_stats(1)))
    assert cleared.match == 0 and cleared.reply_known
    kept = m.decode_panel_tail_record(ok(link, m.get_panel_tail(1)))
    assert (kept.accepted, kept.matched, kept.temperature_c) == (0, 0, 30.0)
    # Switching the check forgets what the panels received last.
    ok(link, m.set_panel_reply_check(False))
    off = m.decode_panel_reply_counts(ok(link, m.get_panel_reply_stats(1)))
    assert not off.reply_known
    ok(link, m.set_panel_reply_check(True))
    on = m.decode_panel_reply_counts(ok(link, m.get_panel_reply_stats(1)))
    assert not on.reply_known
    # Refused: a panel the build does not have, and a request that is too long.
    for opcode in (0xD4, 0xD8):
        assert raw(link, bytes([opcode, 0])).status == 1
        assert raw(link, bytes([opcode, 21])).status == 1
        assert raw(link, bytes([opcode, 1, 0])).status == 1


def test_a_build_set_to_fewer_rows_reports_every_panel_of_the_build() -> None:
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    with Transport(FakePort(ctrl)) as link:
        assert inventory(link).panel_count == 20
        stats = m.decode_panel_reply_stats(ok(link, m.get_panel_reply_stats()))
        assert stats.panels == 20 and len(stats.bad_per_panel) == 40
        table = m.decode_panel_tail(ok(link, m.get_panel_tail()))
        assert table.panels == 20 and len(table.rows) == 40
        assert table.rows[20].temperature_c is None  # a row that is not driven
        # One panel of such a row can be asked: it is not addressed.
        idle = m.decode_panel_reply_counts(ok(link, m.get_panel_reply_stats(40)))
        assert not idle.addressed and idle.match == 0
        assert not m.decode_panel_tail_record(ok(link, m.get_panel_tail(21))).addressed
        assert raw(link, bytes([0xD4, 41])).status == 1
        # The identity record of a panel in a row that is not driven: refused.
        assert raw(link, bytes([0xDE, 20])).ok
        assert raw(link, bytes([0xDE, 21])).status == 1


@pytest.mark.parametrize("opcode", [0xD0, 0xD1, 0xD4, 0xD5, 0xD8, 0xDE])
def test_panel_commands_are_unknown_to_older_firmware(opcode: int) -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES)
    with Transport(FakePort(ctrl)) as link:
        assert raw(link, bytes([opcode, 0x00])).status == ErrorCode.UNKNOWN_CMD
        assert ctrl.state is ArenaState.ERROR_DISPLAY


# -- reading a file of the card in blocks ------------------------------------


def block(
    link: Transport, index: int, offset: int, length: int = 184
) -> m.PatternBlock:
    return m.decode_pattern_block(ok(link, m.get_pattern_block(index, offset, length)))


def test_a_pattern_read_in_blocks_is_the_file(
    link: Transport, ctrl: FakeController
) -> None:
    name = ctrl.pattern_names[0]
    data = ctrl.files[name]
    got = bytearray()
    while True:
        piece = block(link, 1, len(got))
        assert (piece.file_size, piece.offset, piece.index) == (len(data), len(got), 1)
        assert piece.generation == 1  # counts from 1 at a start
        got += piece.data
        if not piece.data:
            break
        assert len(piece.data) == min(184, len(data) - piece.offset)
    assert bytes(got) == data
    assert block(link, 1, 16, 100).data == data[16:116]
    assert block(link, 1, 0, 0).data == b""  # the header alone
    assert block(link, 1, 8, PATTERN_BLOCK_MAX).data == data[8 : 8 + 4096]
    # A longer one is cut to the largest block.
    most = raw(link, bytes([0x8C]) + struct.pack("<HIH", 1, 0, 0xFFFF))
    assert m.decode_pattern_block(most.payload).data == data[:4096]
    assert block(link, 1, len(data)).data == b""


def test_pattern_block_refusals(link: Transport, ctrl: FakeController) -> None:
    size = len(ctrl.files[ctrl.pattern_names[0]])
    past = send(link, m.get_pattern_block(1, size + 1))
    assert (past.status, past.text) == (1, "Offset past the end of the file")
    count = len(ctrl.pattern_names)
    assert send(link, m.get_pattern_block(count + 1, 0)).text == "Index out of range"
    assert send(link, m.get_pattern_block(0xFF02, 0)).text == "Index out of range"
    assert raw(link, bytes([0x8C, 1, 0])).status == 1
    ok(link, m.all_on())
    busy = send(link, m.get_pattern_block(1, 0))
    assert (busy.status, busy.text) == (ErrorCode.DISPLAY_ACTIVE, "Stop display first")
    assert ctrl.state is ArenaState.ALL_ON  # refused in the reply: no glyph
    ok(link, m.all_off())
    ctrl.sd_card = False
    assert send(link, m.get_pattern_block(1, 0)).status == ErrorCode.SD_NOT_PRESENT
    assert (
        send(link, m.get_pattern_block(MANIFEST_BIN_INDEX, 0)).status
        == ErrorCode.SD_NOT_PRESENT  # "no card" never reads as "no manifest"
    )


def test_manifest_files_are_read_in_blocks(
    link: Transport, ctrl: FakeController
) -> None:
    missing = send(link, m.get_pattern_block(MANIFEST_BIN_INDEX, 0))
    assert (missing.status, missing.text) == (ErrorCode.SD_FILE_ERROR, "File not found")
    ctrl.files["MANIFEST.bin"] = bytes(range(200))
    ctrl.files["MANIFEST.txt"] = b"two patterns\n"
    assert block(link, MANIFEST_BIN_INDEX, 0).data == bytes(range(184))
    assert block(link, MANIFEST_BIN_INDEX, 184).data == bytes(range(184, 200))
    assert block(link, MANIFEST_TXT_INDEX, 0).data == b"two patterns\n"
    assert "MANIFEST.bin" not in ctrl.pattern_names  # not a pattern


def test_the_file_list_number_changes_with_the_files(
    link: Transport, ctrl: FakeController
) -> None:
    before = block(link, 1, 0).generation
    name = m.decode_pattern_filename(ok(link, m.get_pattern_filename(1)))
    ok(link, m.set_pattern_filename(1, "z_" + name))
    renamed = block(link, 1, 0).generation
    assert renamed != before
    ok(link, m.delete_pattern_file(1))
    assert block(link, 1, 0).generation not in (before, renamed)
    ok(link, m.system_reset())
    with Transport(FakePort(ctrl)) as again:
        assert block(again, 1, 0).generation == 1


def test_pattern_block_is_unknown_to_older_firmware() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES)
    with Transport(FakePort(ctrl)) as link:
        reply = send(link, m.get_pattern_block(1, 0))
        assert reply.status == ErrorCode.UNKNOWN_CMD
        assert ctrl.state is ArenaState.ERROR_DISPLAY


# -- a pattern with more rows than the controller drives ----------------------


def test_a_pattern_with_more_rows_is_played() -> None:
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    ctrl.files["tall.pat"] = make_test_pattern(4, 10, 3)
    ctrl.files["wide.pat"] = make_test_pattern(2, 12, 3)
    ctrl.files["short.pat"] = make_test_pattern(1, 10, 3)
    with Transport(FakePort(ctrl)) as link:
        ids = {name: i for i, name in enumerate(ctrl.pattern_names, start=1)}
        ok(link, m.trial_params(TrialMode.OPEN_LOOP, ids["tall.pat"], frame_rate=0))
        assert ctrl.state is ArenaState.OPEN_LOOP
        # The header is reported as the file has it.
        info = m.decode_pattern_info(ok(link, m.get_pattern_info(ids["tall.pat"])))
        assert (info.rows, info.cols) == (4, 10)
        ok(link, m.all_off())
        for name in ("wide.pat", "short.pat"):
            refused = send(
                link, m.trial_params(TrialMode.OPEN_LOOP, ids[name], frame_rate=0)
            )
            assert refused.status == 1 and ctrl.state is ArenaState.ERROR_DISPLAY
            assert ctrl._last_load_error == ErrorCode.ARENA_MISMATCH
            ctrl._enter_all_off()


def test_a_pattern_with_more_rows_is_refused_without_the_feature() -> None:
    ctrl = FakeController(
        rows=2, cols=10, build_rows=4, features=Feature.RANGE | Feature.MODES
    )
    ctrl.files["tall.pat"] = make_test_pattern(4, 10, 3)
    with Transport(FakePort(ctrl)) as link:
        tall = ctrl.pattern_names.index("tall.pat") + 1
        refused = send(link, m.trial_params(TrialMode.OPEN_LOOP, tall, frame_rate=0))
        assert refused.status == 1 and ctrl.state is ArenaState.ERROR_DISPLAY
        assert ctrl._last_load_error == ErrorCode.ARENA_MISMATCH


def test_an_old_byte_in_a_row_that_is_not_sent_does_not_stop_a_pattern() -> None:
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    data = bytearray(make_test_pattern(4, 10, 1))
    block_size = panel_block_size(GrayLevel.GS16)
    last_block_end = 18 + 4 + 40 * block_size
    data[last_block_end - 1] = 128  # a duty, in the last panel of row 4
    crc = crc16_ccitt_false(bytes(data[18:last_block_end]))
    data[last_block_end : last_block_end + 2] = struct.pack("<H", crc)
    ctrl.files["tall.pat"] = bytes(data)
    with Transport(FakePort(ctrl)) as link:
        tall = ctrl.pattern_names.index("tall.pat") + 1
        ok(link, m.trial_params(TrialMode.OPEN_LOOP, tall, frame_rate=0))
        assert ctrl.state is ArenaState.OPEN_LOOP


def test_frames_of_a_pattern_with_more_rows_are_found_and_checked() -> None:
    ctrl = FakeController(rows=2, cols=10, build_rows=4)
    data = bytearray(make_test_pattern(4, 10, 3))
    ctrl.files["tall.pat"] = bytes(data)
    frame_size = 4 + 40 * panel_block_size(GrayLevel.GS16) + 2
    with Transport(FakePort(ctrl)) as link:
        tall = ctrl.pattern_names.index("tall.pat") + 1
        ok(link, m.trial_params(TrialMode.OPEN_LOOP, tall, frame_rate=0))
        ok(link, m.set_frame_position(2))  # the third frame of the file
        assert ctrl._cur_frame == 2 and ctrl.state is ArenaState.SHOW_FRAME
        ok(link, m.all_off())
        # A wrong byte in a row that is not sent still fails the frame's CRC.
        data[18 + 2 * frame_size - 3] ^= 0x01  # last panel of frame 2, row 4
        ctrl.files["tall.pat"] = bytes(data)
        ok(link, m.trial_params(TrialMode.OPEN_LOOP, tall, frame_rate=0))
        refused = send(link, m.set_frame_position(1))
        assert refused.status != 0 and ctrl._last_load_error == ErrorCode.FRAME_CRC


def test_every_change_of_the_card_moves_the_file_list_number(
    link: Transport, ctrl: FakeController
) -> None:
    seen = [block(link, 1, 0, 0).generation]

    def moved() -> bool:
        seen.append(block(link, 1, 0, 0).generation)
        return seen[-1] != seen[-2]

    ctrl.files["zz.pat"] = make_test_pattern(2, 10, 1)  # set from a test
    assert moved()
    ctrl.files.update({"zy.pat": ctrl.files["zz.pat"]})
    assert moved()
    ctrl.files.pop("zy.pat")
    assert moved()
    del ctrl.files["zz.pat"]
    assert moved()
    ok(link, m.set_pattern_filename(1, "renamed.pat"))
    assert moved()
    assert not moved()  # a read changes nothing


# -- analog samples, calibration, Digital IO 3 and 4, I2C ----------------------


def test_analog_out_reply_has_the_converter_status(link: Transport) -> None:
    ok(link, m.set_ao_voltage(2500))
    status = m.decode_ao_status(ok(link, m.get_ao_voltage()))
    assert abs(status.mv - 2500) <= 2 and status.default_mv == 0
    assert not status.powered_down and not status.powered_down_at_start


def test_analog_samples(link: Transport, ctrl: FakeController) -> None:
    ctrl._boot_time -= 10.0  # ten seconds of samples
    ctrl.analog_in = (-250, 4000)
    time.sleep(0.04)  # the samples from here on have these values
    latest = m.decode_analog_samples(ok(link, m.get_analog_samples()))
    assert len(latest.samples) == 26 and latest.first == latest.next - 26
    assert latest.next >= 10_000 and latest.following == latest.next
    sample = latest.samples[0]
    assert (sample.ain1_mv, sample.ain2_mv) == (-250, 4000)
    # No supply-current input on this board: 0, and marked as held.
    assert not latest.supply_present and sample.supply_ma == 0 and sample.supply_held
    one = m.decode_analog_samples(ok(link, m.get_analog_samples(count=1)))
    assert len(one.samples) == 1
    # A sample that is no longer kept: the reply starts at the oldest one.
    old = m.decode_analog_samples(ok(link, m.get_analog_samples(5, 4)))
    assert old.first == old.next - 4096 and len(old.samples) == 4
    assert old.samples[0].ain1_mv == 0  # from before the inputs were set
    # A sample not yet taken: none, and the reply says where the controller is.
    ahead = m.decode_analog_samples(ok(link, m.get_analog_samples(old.next + 5000)))
    assert ahead.samples == () and ahead.first == ahead.next
    assert raw(link, bytes([0x97, 0])).text == "Expected [06 97 first u32 max u8]"


def test_a_stored_sample_keeps_its_value(link: Transport, ctrl: FakeController) -> None:
    ctrl._boot_time -= 1.0
    ctrl.analog_in = (100, 0)
    time.sleep(0.03)
    before = m.decode_analog_samples(ok(link, m.get_analog_samples(count=5)))
    ctrl.analog_in = (200, 0)
    time.sleep(0.03)
    again = m.decode_analog_samples(ok(link, m.get_analog_samples(before.first, 5)))
    assert again.samples == before.samples  # history, not the present input
    assert {s.ain1_mv for s in before.samples} == {100}
    newest = m.decode_analog_samples(ok(link, m.get_analog_samples(count=5)))
    assert {s.ain1_mv for s in newest.samples} == {200}


def test_analog_samples_are_read_page_after_page(
    link: Transport, ctrl: FakeController
) -> None:
    ctrl._boot_time -= 0.2  # about 200 samples wait: more than one reply
    numbers: list[int] = []
    page = m.decode_analog_samples(ok(link, m.get_analog_samples(0)))
    backlog = page.next
    while page.samples:
        numbers += range(page.first, page.following)
        assert page.next > page.following or len(page.samples) < 26
        page = m.decode_analog_samples(ok(link, m.get_analog_samples(page.following)))
    assert backlog >= 150 and numbers == list(range(len(numbers)))
    assert len(numbers) >= backlog  # every sample, none twice, none skipped


def test_a_read_of_the_samples_is_not_in_the_telemetry(link: Transport) -> None:
    ok(link, m.get_analog_samples())
    raw(link, bytes([0x97, 0]))  # refused: that one is recorded
    block = decode_telemetry_block(ok(link, m.get_telemetry_block()))
    seen = [(r.opcode, r.status) for r in block.records if isinstance(r, CommandRecord)]
    assert (0x97, 0) not in seen and (0x97, 1) in seen


def test_analog_samples_right_after_a_start(
    link: Transport, ctrl: FakeController
) -> None:
    ctrl._boot_time = time.monotonic() + 3600  # no sample taken yet
    got = m.decode_analog_samples(ok(link, m.get_analog_samples()))
    assert got.samples == () and got.first == 0


def test_analog_samples_with_a_supply_current_input() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.MODES | Feature.POWER_INPUT)
    ctrl._boot_time -= 1.0
    with Transport(FakePort(ctrl)) as link:
        got = m.decode_analog_samples(ok(link, m.get_analog_samples()))
        assert got.supply_present
        assert got.samples[0].supply_ma > 0 and not got.samples[0].supply_held


def test_analog_calibration_record() -> None:
    plain = FakeController()
    with Transport(FakePort(plain)) as link:  # a build without the commands
        assert raw(link, bytes([0xA7])).status == ErrorCode.UNKNOWN_CMD
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    ctrl.analog_calibrated = (True, False)
    with Transport(FakePort(ctrl)) as link:
        cal = m.decode_analog_cal(ok(link, m.get_analog_cal()))
        assert cal.channels[0].valid and not cal.channels[1].valid
        assert cal.source == 1 and cal.sd_copy_written  # stored in the EEPROM
        assert (cal.channels[0].mv_a, cal.channels[0].mv_b) == (0, 5000)
        ain = m.decode_analog_in(ok(link, m.get_analog_in()))
        assert (ain.calibrated1, ain.calibrated2) == (True, False)
        ctrl._boot_time -= 1.0
        samples = m.decode_analog_samples(ok(link, m.get_analog_samples()))
        assert (samples.calibrated1, samples.calibrated2) == (True, False)
        ctrl.analog_calibrated = (False, False)
        none = m.decode_analog_cal(ok(link, m.get_analog_cal()))
        assert none.source == 0 and not any(ch.valid for ch in none.channels)


def _calibration_controller() -> FakeController:
    plain = FakeController()
    return FakeController(
        capabilities=plain.capabilities | Capability.AI_CAL,
        features=plain.features | Feature.AI_CAL_SHORT_SPAN,
    )


def _sample(link: Transport, ctrl: FakeController, point: int, volts: int) -> bytes:
    """Put a voltage on Analog In 1 and take it as a calibration point."""
    ctrl.analog_in = (volts, 0)
    return ok(link, m.sample_analog_cal(1, point, volts))


def test_set_analog_calibration() -> None:
    ctrl = _calibration_controller()
    ctrl.analog_calibrated = (False, False)
    with Transport(FakePort(ctrl)) as link:
        a = m.decode_analog_cal_sample(_sample(link, ctrl, AnalogCalPoint.A, -4500))
        assert (a.channel, a.point, a.conversions) == (1, AnalogCalPoint.A, 1024)
        assert a.minimum <= a.mean <= a.maximum <= a.minimum + 1
        assert a.mean == pytest.approx(2068.2 - 4500 * 4095 / 19800, abs=0.1)
        # Held, not stored: nothing reads as calibrated yet.
        record = m.decode_analog_cal(ok(link, m.get_analog_cal()))
        assert record.source == 0 and not record.sd_copy_written
        first = record.channels[0]
        assert first.held_a and not first.held_b and not first.valid
        assert not m.decode_analog_in(ok(link, m.get_analog_in())).calibrated1
        refused = send(link, m.commit_analog_cal(1))
        assert (refused.status, refused.payload) == (
            1,
            b"commit needs both points sampled (A and B)",
        )
        b = m.decode_analog_cal_sample(_sample(link, ctrl, AnalogCalPoint.B, 4500))
        assert b.point is AnalogCalPoint.B and b.mean > a.mean
        cal = m.decode_analog_cal(
            ok(link, m.commit_analog_cal(1, unix_time=1798675200))
        )
        first, second = cal.channels
        assert first.method == AnalogCalMethod.DRIVEN
        assert (first.raw_a, first.mv_a) == (a.mean, -4500)
        assert (first.raw_b, first.mv_b) == (b.mean, 4500)
        assert first.unix_time == 1798675200
        assert not first.held_a and not first.held_b and not second.valid
        assert cal.source == 1 and cal.sd_copy_written
        ain = m.decode_analog_in(ok(link, m.get_analog_in()))
        assert (ain.calibrated1, ain.calibrated2) == (True, False)
        # The reply of a commit is the record GET_ANALOG_CAL gives.
        assert m.decode_analog_cal(ok(link, m.get_analog_cal())) == cal
        # The deadband is stored by itself, for an input without points too.
        band = m.decode_analog_cal(ok(link, m.set_analog_deadband(2, 150)))
        assert band.channels[1].deadband_mv == 150 and not band.channels[1].valid
        assert band.channels[0] == first
        # A held point is forgotten by a discard; the stored points stay.
        _sample(link, ctrl, AnalogCalPoint.A, -4000)
        assert m.decode_analog_cal(ok(link, m.get_analog_cal())).channels[0].held_a
        kept = m.decode_analog_cal(ok(link, m.discard_analog_cal(1)))
        assert kept.channels[0] == first
        # A restart forgets the held points and keeps the record.
        _sample(link, ctrl, AnalogCalPoint.B, 4000)
        ok(link, m.system_reset())
    with Transport(FakePort(ctrl)) as link:
        # The copy on the SD card is unknown until the next save.
        started = m.decode_analog_cal(ok(link, m.get_analog_cal()))
        assert band.sd_copy_written and not started.sd_copy_written
        assert replace(started, sd_copy_written=True) == band
        # Erasing the points leaves the deadband.
        ok(link, m.set_analog_deadband(1, 30))
        _sample(link, ctrl, AnalogCalPoint.A, 0)
        erased = m.decode_analog_cal(ok(link, m.clear_analog_cal(1))).channels[0]
        assert not erased.valid and not erased.held_a
        assert (erased.raw_a, erased.mv_b, erased.unix_time) == (0, 0, 0)
        assert erased.deadband_mv == 30
        assert not m.decode_analog_in(ok(link, m.get_analog_in())).calibrated1


def test_analog_calibration_without_a_card() -> None:
    """The record is stored in the controller; the card holds a copy only."""
    ctrl = _calibration_controller()
    ctrl.sd_card = False
    with Transport(FakePort(ctrl)) as link:
        band = m.decode_analog_cal(ok(link, m.set_analog_deadband(1, 40)))
        assert band.source == 1 and not band.sd_copy_written
        assert band.channels[0].deadband_mv == 40
        ctrl.sd_card = True
        saved = m.decode_analog_cal(ok(link, m.set_analog_deadband(1, 41)))
        assert saved.source == 1 and saved.sd_copy_written


def test_analog_calibration_pair_checks() -> None:
    ctrl = _calibration_controller()
    with Transport(FakePort(ctrl)) as link:
        stored = ok(link, m.get_analog_cal())

        def refused(request: m.Request) -> bytes:
            reply = send(link, request)
            assert reply.status == 1
            return reply.payload

        def held() -> tuple[bool, bool]:
            first = m.decode_analog_cal(ok(link, m.get_analog_cal())).channels[0]
            return first.held_a, first.held_b

        # 4 V apart: too close for a driven source, enough for Analog Out.
        _sample(link, ctrl, AnalogCalPoint.A, 500)
        _sample(link, ctrl, AnalogCalPoint.B, 4500)
        assert refused(m.commit_analog_cal(1)) == (
            b"points too close: need at least 8 V between them"
        )
        assert held() == (True, True)  # a refused commit keeps the points
        _sample(link, ctrl, AnalogCalPoint.B, 3400)
        for method in (AnalogCalMethod.AO_METER, AnalogCalMethod.AO_COMMANDED):
            assert refused(m.commit_analog_cal(1, unix_time=0, method=method)) == (
                b"points too close: need at least 3 V between them"
            )
        # A voltage typed 10 % wrong: the gain is off for every method.
        _sample(link, ctrl, AnalogCalPoint.A, -4500)
        ctrl.analog_in = (4500, 0)
        ok(link, m.sample_analog_cal(1, AnalogCalPoint.B, 5400))
        assert refused(m.commit_analog_cal(1)).startswith(
            b"gain off nominal by more than 3 %"
        )
        assert refused(
            m.commit_analog_cal(1, unix_time=0, method=AnalogCalMethod.AO_COMMANDED)
        ).startswith(b"gain off nominal by more than 5 %")
        # Within 5 % and not within 3 %: taken from Analog Out's set value only.
        ctrl.analog_in = (500, 0)
        ok(link, m.sample_analog_cal(1, AnalogCalPoint.A, 500))
        ctrl.analog_in = (4500, 0)
        ok(link, m.sample_analog_cal(1, AnalogCalPoint.B, 4660))
        assert refused(
            m.commit_analog_cal(1, unix_time=0, method=AnalogCalMethod.AO_METER)
        ).startswith(b"gain off nominal by more than 3 %")
        # Both voltages typed 0.5 V high: the zero is off.
        ctrl.analog_in = (-4500, 0)
        ok(link, m.sample_analog_cal(1, AnalogCalPoint.A, -4000))
        ctrl.analog_in = (4500, 0)
        ok(link, m.sample_analog_cal(1, AnalogCalPoint.B, 5000))
        assert refused(m.commit_analog_cal(1)) == (
            b"zero off nominal by more than 300 mV: voltage mistyped or board fault"
        )
        # The source was not changed between the points.
        ok(link, m.sample_analog_cal(1, AnalogCalPoint.A, -4500))
        assert refused(m.commit_analog_cal(1)) == b"both points read the same counts"
        # An input at an end of the converter's range: the point is dropped.
        assert held() == (True, True)
        ctrl.analog_in = (9800, 0)
        assert refused(m.sample_analog_cal(1, AnalogCalPoint.B, 9800)).startswith(
            b"input clipped (min 4094 max 4095 counts)"
        )
        assert held() == (True, False)
        ctrl.analog_in = (-10000, 0)
        assert b"input clipped (min 0 max 1 counts)" in refused(
            m.sample_analog_cal(1, AnalogCalPoint.A, -10000)
        )
        assert held() == (False, False)
        # Nothing was stored by any of this.
        assert ok(link, m.get_analog_cal()) == stored
        # The points of the simulation's own record pass with their method.
        _sample(link, ctrl, AnalogCalPoint.A, 0)
        _sample(link, ctrl, AnalogCalPoint.B, 5000)
        cal = m.decode_analog_cal(
            ok(
                link,
                m.commit_analog_cal(1, unix_time=7, method=AnalogCalMethod.AO_METER),
            )
        )
        assert cal.channels[0].method == AnalogCalMethod.AO_METER
        assert cal.channels[0].unix_time == 7 and cal.channels[1].method == 3


def test_analog_calibration_refusals() -> None:
    ctrl = _calibration_controller()
    ctrl.analog_calibrated = (True, True)
    with Transport(FakePort(ctrl)) as link:
        stored = ok(link, m.get_analog_cal())
        for frame, text in (
            (bytes([0xA6, 1]), b"Expected [len A6 ch action args]"),
            (bytes([0xA6, 3, 4]), b"ch must be 1 or 2"),
            (bytes([0xA6, 0, 4]), b"ch must be 1 or 2"),
            (
                bytes([0xA6, 1, 0]),
                b"sample needs the applied voltage [mv_lo mv_hi]",
            ),
            (bytes([0xA6, 1, 2, 20]), b"deadband needs [mv_lo mv_hi]"),
            (bytes([0xA6, 1, 2, 0xD1, 0x07]), b"deadband must be 0..2000 mV"),
            (
                bytes([0xA6, 1, 3, 0, 0]),
                b"commit takes nothing, [time u32] or [time u32, method]",
            ),
            (
                bytes([0xA6, 1, 3, 0, 0, 0, 0, 4]),
                b"method must be 1 (driven), 2 (Analog Out, meter) "
                b"or 3 (Analog Out, commanded)",
            ),
            (
                bytes([0xA6, 1, 9]),
                b"action: 0/1 sample A/B, 2 deadband, 3 commit, 4 discard, 0xFF clear",
            ),
        ):
            reply = raw(link, frame)
            assert (reply.status, reply.payload) == (1, text), frame.hex()
        # A commit without a time is taken (the library always sends one).
        _sample(link, ctrl, AnalogCalPoint.A, -4500)
        _sample(link, ctrl, AnalogCalPoint.B, 4500)
        undated = m.decode_analog_cal(raw(link, bytes([0xA6, 1, 3])).payload)
        assert undated.channels[0].method == 1 and undated.channels[0].unix_time == 0
        ctrl.analog_calibrated = (True, True)
        # Not while a display runs: the calibration reads the loop's input.
        ok(link, m.all_on())
        for request in (
            m.sample_analog_cal(1, AnalogCalPoint.A, 0),
            m.set_analog_deadband(1, 20),
            m.commit_analog_cal(1),
            m.discard_analog_cal(1),
            m.clear_analog_cal(1),
        ):
            reply = send(link, request)
            assert reply.status == ErrorCode.DISPLAY_ACTIVE
            assert reply.payload == b"Stop display before analog calibration"
        ok(link, m.all_off())
        assert ok(link, m.get_analog_cal()) == stored
    # A build without the method byte takes every commit as a driven one.
    plain = FakeController()
    old = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Transport(FakePort(old)) as link:
        _sample(link, old, AnalogCalPoint.A, 500)
        _sample(link, old, AnalogCalPoint.B, 4500)
        reply = raw(link, bytes([0xA6, 1, 3, 0, 0, 0, 0, 3]))
        assert reply.payload == b"points too close: need at least 8 V between them"
    with Transport(FakePort(plain)) as link:  # a build without the commands
        assert raw(link, bytes([0xA6, 1, 4])).status == ErrorCode.UNKNOWN_CMD


def test_analog_counts() -> None:
    plain = FakeController()
    with Transport(FakePort(plain)) as link:  # a build without the commands
        assert raw(link, bytes([0xA5])).status == ErrorCode.UNKNOWN_CMD
    ctrl = FakeController(capabilities=plain.capabilities | Capability.AI_CAL)
    with Transport(FakePort(ctrl)) as link:
        # The counts fit the calibration record: its points are 0 V and 5 V.
        cal = m.decode_analog_cal(ok(link, m.get_analog_cal())).channels[0]
        ctrl.analog_in = (0, 5000)
        counts = m.decode_analog_in_raw(ok(link, m.get_analog_in_raw()))
        assert (counts.raw1, counts.raw2) == (round(cal.raw_a), round(cal.raw_b))
        ctrl.analog_in = (-10000, 10000)  # the ends of the converter's range
        counts = m.decode_analog_in_raw(ok(link, m.get_analog_in_raw()))
        assert (counts.raw1, counts.raw2) == (0, 4095)


def test_dio34_direction_and_levels(link: Transport, ctrl: FakeController) -> None:
    status = m.decode_dio34(ok(link, m.get_dio34()))
    assert status.present and status.mode is Dio34Mode.INPUTS  # after a start
    ok(link, m.set_telemetry(events=False))
    assert not m.decode_dio34(ok(link, m.get_dio34())).recording
    ctrl.dio34_inputs = [True, False]
    status = m.decode_dio34(ok(link, m.get_dio34()))
    assert (status.high3, status.high4) == (True, False)
    # Inputs are not driven.
    refused = send(link, m.set_digital_out(3, True))
    assert refused.status == 1 and "SET_DIO34 (0xAE) mode 1 first" in refused.text
    ok(link, m.set_dio34(Dio34Mode.INPUTS, DioEdge.RISING, DioEdge.BOTH))
    ok(link, m.set_telemetry(events=True))
    status = m.decode_dio34(ok(link, m.get_dio34()))
    assert (status.edges3, status.edges4) == (DioEdge.RISING, DioEdge.BOTH)
    assert status.recording
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    status = m.decode_dio34(ok(link, m.get_dio34()))
    assert status.mode is Dio34Mode.OUTPUTS and status.edges3 is DioEdge.OFF
    assert (status.high3, status.high4) == (False, False)  # outputs start low
    ok(link, m.set_digital_out(4, True))
    status = m.decode_dio34(ok(link, m.get_dio34()))
    assert (status.high3, status.high4) == (False, True)
    # The levels of ports 1 and 2 are a separate reply.
    assert m.decode_digital_out(ok(link, m.get_digital_out())) == (False, False)


def test_dio34_refusals(link: Transport, ctrl: FakeController) -> None:
    assert raw(link, bytes([0xAE, 0])).text == "Expected [03 AE mode edges]"
    assert raw(link, bytes([0xAE, 2, 0])).text == "mode must be 0=inputs 1=outputs"
    assert "reserved" in raw(link, bytes([0xAE, 0, 0x10])).text
    assert raw(link, bytes([0xAE, 1, 1])).text == "edge logging needs mode 0 (inputs)"
    assert raw(link, bytes([0xAA, 5, 1])).text == "channel must be 1 to 4"
    ctrl.dio34_present = False  # a board without the two ports
    for frame in ([0xAE, 1, 0], [0xAA, 3, 1], [0x92, 3, 0, 0]):
        refused = raw(link, bytes(frame))
        assert refused.status == 1
        assert refused.text == "this board has no Digital IO 3/4"
    assert ok(link, m.get_dio34()) == bytes(7)
    assert not m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).present


def test_dio34_is_unknown_to_older_firmware() -> None:
    flags = FakeController().firmware_flags & ~FirmwareFlag.DIO34
    ctrl = FakeController(firmware_flags=flags)
    with Transport(FakePort(ctrl)) as link:
        assert raw(link, bytes([0xAA, 3, 1])).text == "channel must be 1 or 2"
        assert raw(link, bytes([0xAF])).status == ErrorCode.UNKNOWN_CMD
        assert ctrl.state is ArenaState.ERROR_DISPLAY


def test_pwm(link: Transport, ctrl: FakeController) -> None:
    pwm = m.decode_dio34_pwm(ok(link, m.get_dio34_pwm()))
    assert pwm.present and not pwm.outputs and not pwm.running
    assert (pwm.period_us, pwm.timeout_s) == (1000, 10)  # after a start
    refused = send(link, m.set_dio34_pwm(3, 250))
    assert refused.status == 1 and "mode 1 first" in refused.text
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    pwm = m.decode_dio34_pwm(ok(link, m.set_dio34_pwm(3, 250)))
    assert pwm.outputs and pwm.running and (pwm.duty3, pwm.duty4) == (250, 0)
    pwm = m.decode_dio34_pwm(ok(link, m.set_dio34_pwm(4, 1000, 100_000)))
    assert (pwm.duty4, pwm.period_us) == (1000, 100_000)
    assert m.decode_dio34(ok(link, m.get_dio34())).high4  # duty 1000 is high
    ctrl._pwm_since -= 1.0  # one second at 10 periods a second
    assert 10 <= m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).periods <= 11
    # A level set with SET_DIGITAL_OUT replaces the duty.
    ok(link, m.set_digital_out(3, True))
    pwm = m.decode_dio34_pwm(ok(link, m.get_dio34_pwm()))
    assert pwm.duty3 == 1000 and not pwm.running
    # Back to inputs: the PWM ends, the period stays.
    ok(link, m.set_dio34(Dio34Mode.INPUTS))
    pwm = m.decode_dio34_pwm(ok(link, m.get_dio34_pwm()))
    assert (pwm.duty3, pwm.duty4, pwm.period_us) == (0, 0, 100_000)
    assert not pwm.outputs and not pwm.running


def test_pwm_refusals(link: Transport) -> None:
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    assert raw(link, bytes([0x92, 2, 0, 0])).text == "channel must be 3 or 4"
    assert raw(link, bytes([0x92, 3, 0xE9, 3])).text == "duty must be 0 to 1000"
    period = raw(link, bytes([0x92]) + struct.pack("<I", 99))
    assert period.text == "period must be 100 to 1000000 us"
    assert raw(link, bytes([0x92, 3, 0])).text.startswith("Expected [02 92 timeout]")
    # Nothing of a refused command is applied: not the duty of a bad period.
    both = bytes([0x92, 3]) + struct.pack("<HI", 500, 50)
    assert raw(link, both).status == 1
    assert m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).duty3 == 0


def test_pwm_host_timeout(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    ok(link, m.set_dio34_pwm(3, 500))
    ok(link, m.set_digital_out(4, True))  # a static level: not watched
    ctrl._host_heard -= 9.0  # the host was quiet for less than the timeout
    assert m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).duty3 == 500
    ctrl._host_heard -= 11.0
    pwm = m.decode_dio34_pwm(ok(link, m.get_dio34_pwm()))
    assert (pwm.duty3, pwm.duty4) == (0, 1000)
    assert pwm.timed_out and pwm.timeouts == 1 and not pwm.running
    # The next duty clears the flag, not the count.
    pwm = m.decode_dio34_pwm(ok(link, m.set_dio34_pwm(3, 500)))
    assert not pwm.timed_out and pwm.timeouts == 1
    # The drop is in the telemetry: port 3, a timeout of 10 s.
    block = decode_telemetry_block(ok(link, m.get_telemetry_block()))
    drops = [
        (r.code, r.arg)
        for r in block.records
        if isinstance(r, StateRecord) and r.kind is StateKind.PWM_TIMEOUT
    ]
    assert drops == [(0x01, 10)]
    # Without a timeout the duty stays.
    assert m.decode_dio34_pwm(ok(link, m.set_dio34_pwm_timeout(0))).timeout_s == 0
    ctrl._host_heard -= 3600.0
    assert m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).duty3 == 500


def test_stop_turns_digital_io_3_and_4_off(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    ok(link, m.set_dio34_pwm(3, 500))
    ok(link, m.set_digital_out(4, True))
    ok(link, m.all_off())  # blanks the display only
    assert m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).duty3 == 500
    ok(link, m.stop_display())
    pwm = m.decode_dio34_pwm(ok(link, m.get_dio34_pwm()))
    assert (pwm.duty3, pwm.duty4) == (0, 0) and pwm.outputs  # still outputs
    status = m.decode_dio34(ok(link, m.get_dio34()))
    assert (status.high3, status.high4) == (False, False)


def test_analog_in_config(link: Transport, ctrl: FakeController) -> None:
    # After a start: nothing active, nothing logged; firmware with the
    # operating modes samples all the same.
    start = m.decode_analog_in_config(ok(link, m.get_analog_in_config()))
    assert (start.ain1, start.ain2, start.log_hz) == (False, False, 0)
    assert start.sampling and not start.recording and start.sample_hz == 1000
    on = m.decode_analog_in_config(ok(link, m.set_analog_in_config(True, False, 100)))
    assert (on.ain1, on.ain2, on.log_hz) == (True, False, 100)
    assert on.sampling and on.recording and on.samples < 50  # a new run
    time.sleep(0.03)
    later = m.decode_analog_in_config(ok(link, m.get_analog_in_config()))
    assert later.samples >= on.samples + 20 and later.missed == 0
    # Logged samples are recorded only while telemetry events are on.
    ok(link, m.set_telemetry(False))
    assert not m.decode_analog_in_config(ok(link, m.get_analog_in_config())).recording
    ok(link, m.set_telemetry(True))
    off = m.decode_analog_in_config(ok(link, m.set_analog_in_config(False, False)))
    assert not off.ain1 and off.log_hz == 0 and not off.recording
    # Refused: a wrong length, a wrong mask or rate, logging with no input.
    for frame in (
        bytes([0x90, 1, 0]),
        bytes([0x90, 4, 0, 0]),
        bytes([0x90, 1, 20, 0]),
        bytes([0x90, 0, 10, 0]),
    ):
        assert raw(link, frame).status == 1
    kept = m.decode_analog_in_config(ok(link, m.get_analog_in_config()))
    assert (kept.ain1, kept.ain2, kept.log_hz) == (False, False, 0)


def _logged(link: Transport) -> list[tuple[int, int, int]]:
    """The logged analog samples waiting in the telemetry: t_us, code, arg."""
    block = decode_telemetry_block(ok(link, m.get_telemetry_block()))
    return [
        (r.t_us, r.code, r.arg)
        for r in block.records
        if isinstance(r, StateRecord) and r.kind == StateKind.AIN_SAMPLE
    ]


def _command_time(link: Transport, opcode: int) -> int:
    """Controller time of the latest command of a kind, from the telemetry."""
    block = decode_telemetry_block(ok(link, m.get_telemetry_block()))
    times = [
        r.t_us
        for r in block.records
        if isinstance(r, CommandRecord) and r.opcode == opcode
    ]
    return times[-1]


def test_logged_analog_samples_go_to_the_telemetry(
    link: Transport, ctrl: FakeController
) -> None:
    ctrl.analog_in = (2500, -1000)
    ctrl.capabilities |= Capability.AI_CAL
    ctrl.analog_calibrated = (True, False)
    ok(link, m.set_analog_in_config(True, True, 500))
    time.sleep(0.02)
    started = _command_time(link, Opcode.SET_ANALOG_IN_CONFIG)
    samples = _logged(link)
    one = [s for s in samples if s[1] & 0x3F == 1]
    two = [s for s in samples if s[1] & 0x3F == 2]
    assert len(one) == len(two) >= 5
    assert {(code, arg) for _, code, arg in one} == {(0x81, 2500)}
    assert {(code, arg) for _, code, arg in two} == {(0x02, 64536)}  # -1000 mV
    # One sample of each input for each interval of 2 ms, with the time the
    # interval started: the first one when the command was handled.
    times = [t for t, _, _ in one]
    assert 0 <= times[0] - started < 2000
    assert [b - a for a, b in zip(times, times[1:], strict=False)] == [2000] * (
        len(times) - 1
    )
    # An input at the end of its range is marked; one input alone is logged.
    ctrl.analog_in = (10000, 0)
    ok(link, m.set_analog_in_config(True, False, 100))
    ok(link, m.get_telemetry_block(0xFFFFFFFE))  # all of the first run read
    time.sleep(0.03)
    assert {(code, arg) for _, code, arg in _logged(link)} == {(0xC1, 10000)}
    # Samples taken while telemetry events are off are dropped (at most the
    # one interval that ends after the events are on again is there).
    ok(link, m.set_telemetry(False))
    ok(link, m.get_telemetry_block(0xFFFFFFFE))
    time.sleep(0.05)
    ok(link, m.set_telemetry(True))
    assert len(_logged(link)) <= 1
    # No rate: nothing is written.
    ok(link, m.set_analog_in_config(True, False))
    ok(link, m.get_telemetry_block(0xFFFFFFFE))
    time.sleep(0.02)
    assert _logged(link) == []


def test_logged_analog_samples_that_wait_too_long_are_counted(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_analog_in_config(True, False, 500))
    ctrl._ain_log_start -= 5.0  # five seconds with no byte from the host
    config = m.decode_analog_in_config(ok(link, m.get_analog_in_config()))
    assert 490 <= config.log_lost <= 520  # 2500 intervals, 2000 kept
    again = m.decode_analog_in_config(
        ok(link, m.set_analog_in_config(True, False, 500))
    )
    assert again.log_lost == 0  # a new run


def test_analog_in_config_is_refused_in_a_closed_loop_trial(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.trial_params(TrialMode.CLOSED_LOOP, 1, gain=10))
    assert ctrl.state is ArenaState.CLOSED_LOOP
    refused = send(link, m.set_analog_in_config(True, True))
    assert refused.status == 1 and refused.text == "stop the closed-loop trial first"
    ok(link, m.get_analog_in_config())  # reading is allowed
    ok(link, m.all_off())


def test_analog_sampler_without_the_operating_modes() -> None:
    ctrl = FakeController(features=Feature.RANGE | Feature.AI_SAMPLER)
    with Transport(FakePort(ctrl)) as link:
        idle = m.decode_analog_in_config(ok(link, m.get_analog_in_config()))
        assert not idle.sampling
        on = m.decode_analog_in_config(ok(link, m.set_analog_in_config(False, True)))
        assert on.sampling and on.ain2 and not on.recording
        time.sleep(0.02)
        off = m.decode_analog_in_config(ok(link, m.set_analog_in_config(False, False)))
        assert not off.sampling and off.samples >= 15  # a stop keeps the counters
        time.sleep(0.02)
        again = m.decode_analog_in_config(ok(link, m.get_analog_in_config()))
        assert again.samples == off.samples
    plain = FakeController(features=Feature.RANGE)
    with Transport(FakePort(plain)) as link:  # a build without the sampler
        assert raw(link, bytes([0x91])).status == ErrorCode.UNKNOWN_CMD


def test_i2c_transfer() -> None:
    plain = FakeController()  # a board without the jack
    with Transport(FakePort(plain)) as link:
        refused = raw(link, bytes([0xB1, 0x44, 0, 0]))
        assert refused.status == 1
        assert refused.text == "No Qwiic jack on this hardware variant"
        assert plain.state is not ArenaState.ERROR_DISPLAY  # the command is known
    ctrl = FakeController(features=plain.features | Feature.QWIIC)
    ctrl.i2c_devices = [0x44]
    with Transport(FakePort(ctrl)) as link:
        assert ok(link, m.i2c_transfer(0x44)) == b""  # the address answers
        # Write three registers from 0x10, then read them back.
        assert ok(link, m.i2c_transfer(0x44, bytes([0x10, 1, 2, 3]))) == b""
        assert ok(link, m.i2c_transfer(0x44, bytes([0x10]), 3)) == bytes([1, 2, 3])
        assert ctrl.i2c_memory[0x44][0x10:0x13] == bytes([1, 2, 3])
        # A plain read goes on from where the last one ended.
        ctrl.i2c_memory[0x44][0x13] = 0xAB
        assert ok(link, m.i2c_transfer(0x44, read=1)) == b"\xab"
        nack = send(link, m.i2c_transfer(0x45, read=1))  # nothing there
        assert nack.status == 2 and nack.text == "I2C NACK"
        # Refused before the bus is used.
        for frame, reason in (
            (bytes([0xB1, 0x44, 0]), "Expected"),
            (bytes([0xB1, 0x44, 1, 0]), "wlen does not match"),
            (bytes([0xB1, 0x80, 0, 0]), "7-bit"),
            (bytes([0xB1, 0x44, 0, 65]), "rlen exceeds 64"),
        ):
            refused = raw(link, frame)
            assert refused.status == 1 and reason in refused.text
        ctrl.i2c_fault = True
        failed = send(link, m.i2c_transfer(0x44, read=1))
        assert failed.status == 4 and "bus error" in failed.text


def test_i2c_scan() -> None:
    plain = FakeController()  # a board without the jack
    with Transport(FakePort(plain)) as link:
        refused = raw(link, bytes([0xB0]))
        assert refused.status == 1
        assert refused.text == "No Qwiic jack on this hardware variant"
        assert plain.state is not ArenaState.ERROR_DISPLAY  # the command is known
    ctrl = FakeController(features=plain.features | Feature.QWIIC)
    with Transport(FakePort(ctrl)) as link:
        assert m.decode_i2c_scan(ok(link, m.get_i2c_scan())) == ()
        ctrl.i2c_devices = [0x6A, 0x44, 0x03, 0x78]  # two outside the range
        assert m.decode_i2c_scan(ok(link, m.get_i2c_scan())) == (0x44, 0x6A)
        ctrl.i2c_fault = True
        failed = send(link, m.get_i2c_scan())
        assert failed.status == 4 and "bus error" in failed.text


def test_metronome_counters_are_cleared(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.all_on(2))
    ctrl._boot_time -= 5.0
    time.sleep(0.02)
    before = m.decode_metronome(ok(link, m.get_metronome()))
    assert before.ticks >= 5 * 8000 and before.conversions > 0 and before.frames > 0
    kept = m.decode_metronome(ok(link, m.set_metronome(clear=False)))
    assert kept.conversions >= before.conversions
    cleared = m.decode_metronome(ok(link, m.set_metronome()))
    assert cleared.conversions < 8000 and cleared.frames < before.frames
    # The tick count and the sample count are not counters that clear.
    assert cleared.ticks >= before.ticks and cleared.samples >= before.samples
    assert m.decode_analog_samples(ok(link, m.get_analog_samples())).next >= 5000
    refused = raw(link, bytes([0x94, 2]))
    assert refused.text == "Expected [02 94 flags], flags bit0 = clear the counters"


def test_anything_from_the_host_renews_the_pwm_timeout(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    ok(link, m.set_dio34_pwm(3, 500))
    for _ in range(3):  # 27 s in all, never 10 s without a frame
        ctrl._host_heard -= 9.0
        ok(link, m.stream_frame(bytes(stream_frame_size(20, GrayLevel.GS2))))
    assert m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).duty3 == 500


def test_bytes_that_are_no_command_do_not_renew_the_pwm_timeout(
    link: Transport, ctrl: FakeController
) -> None:
    """As the firmware: the timeout is renewed where a command is dispatched."""
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    ok(link, m.set_dio34_pwm(3, 500))
    ctrl._host_heard -= 9.0
    assert ctrl.feed(b"\x00noise") == b""
    assert ctrl.feed(encode_frame(0, Opcode.STOP_DISPLAY)) == b""  # number 0: not run
    ctrl._host_heard -= 2.0  # 11 s since the last command
    pwm = m.decode_dio34_pwm(ok(link, m.get_dio34_pwm()))
    assert pwm.duty3 == 0 and pwm.timed_out
    # A command the controller refuses is one all the same.
    ok(link, m.set_dio34_pwm(3, 500))
    ctrl._host_heard -= 9.0
    long = bytes([Opcode.ALL_ON]) + bytes(MAX_PLAIN_LENGTH)
    assert raw(link, long).text == "Command too long"
    ctrl._host_heard -= 2.0
    assert m.decode_dio34_pwm(ok(link, m.get_dio34_pwm())).duty3 == 500


def test_reading_the_pwm_does_not_move_its_phase(
    link: Transport, ctrl: FakeController
) -> None:
    ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
    ok(link, m.set_dio34_pwm(3, 500, 1_000_000))  # high for the first half second
    assert m.decode_dio34(ok(link, m.get_dio34())).high3
    ctrl._pwm_phase0 -= 0.75  # three quarters into the period: low
    assert not m.decode_dio34(ok(link, m.get_dio34())).high3
    for _ in range(3):
        ok(link, m.get_dio34_pwm())
        assert not m.decode_dio34(ok(link, m.get_dio34())).high3
    # A new duty acts in the running period; a new period starts it again.
    ok(link, m.set_dio34_pwm(3, 900))
    assert m.decode_dio34(ok(link, m.get_dio34())).high3
    ok(link, m.set_dio34_pwm(3, 100))
    assert not m.decode_dio34(ok(link, m.get_dio34())).high3
    ok(link, m.set_dio34_pwm(period_us=1_000_000))
    assert m.decode_dio34(ok(link, m.get_dio34())).high3


def test_stop_leaves_the_outputs_on_firmware_without_the_range() -> None:
    ctrl = FakeController(features=Feature.MODES | Feature.DIO34_PWM)
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.set_dio34(Dio34Mode.OUTPUTS))
        ok(link, m.set_digital_out(3, True))
        ok(link, m.stop_display())
        assert m.decode_dio34(ok(link, m.get_dio34())).high3


# -- panel settings -----------------------------------------------------------

_TABLE = (7700, 9900, 16100, 11300)  # the table a panel's firmware starts with
_OTHER = (5000, 6000, 7000, 8000)


def _scan_of(link: Transport, panel: int) -> m.PanelScanSettings:
    return m.decode_panel_scan_settings(ok(link, m.get_panel_bank_windows(panel)))


def _trigger_of(link: Transport, panel: int) -> m.PanelTriggerSettings:
    return m.decode_panel_trigger_settings(ok(link, m.get_panel_bank_windows(panel, 1)))


def _label_of(link: Transport, panel: int) -> m.PanelLabel:
    return m.decode_panel_label(ok(link, m.get_panel_bank_windows(panel, 2)))


def test_panel_settings_pages(link: Transport, ctrl: FakeController) -> None:
    scan = _scan_of(link, 1)
    assert scan.applied and scan.active_is_build_default and not scan.store_failed
    assert (scan.active_mode, scan.active_windows) == (1, _TABLE)
    assert scan.stored_mode is None and scan.stored_windows is None
    trigger = _trigger_of(link, 1)
    assert not trigger.table_set and not trigger.rising_edge
    assert trigger.windows == (2567, 3300, 5367, 3767)  # a third of each window
    assert trigger.stored_windows is None
    label = _label_of(link, 1)
    assert label.has_label and (label.panel_type, label.serial) == (5, 1001)
    assert label.date == datetime.date(2026, 12, 19) and label.checksum == 0x5790
    assert label.applied and not label.store_failed
    assert _label_of(link, 2).chip_id != label.chip_id
    assert ctrl.panel_queries == [1, 1, 1, 2]
    # Refused before a panel is asked.
    for frame in (
        bytes([0xDC]),
        bytes([0xDC, 1, 3]),
        bytes([0xDC, 1, 0, 0]),
    ):
        refused = raw(link, frame)
        assert (refused.status, refused.payload) == (
            1,
            b"Expected [02 DC panel] or [03 DC panel page], page 0..2",
        )
    for number in (0, 21):
        refused = raw(link, bytes([0xDC, number]))
        assert (refused.status, refused.payload) == (1, b"Panel number out of range")
    ok(link, m.all_on())
    busy = send(link, m.get_panel_bank_windows(1))
    assert busy.status == ErrorCode.DISPLAY_ACTIVE
    assert busy.payload == b"Stop display before addressing a panel"
    ok(link, m.all_off())
    assert ctrl.panel_queries == [1, 1, 1, 2]


def test_panel_settings_wait_for_a_sweep() -> None:
    ctrl = FakeController()
    ctrl.sweep_reads = 2
    with Transport(FakePort(ctrl)) as link:
        ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
        for request in (
            m.get_panel_bank_windows(1),
            m.set_panel_bank_windows(1, 2, 1, _OTHER),
            m.set_panel_trig_windows(1, 2, _OTHER, rising_edge=False),
            m.erase_panel_info(1, 2),
        ):
            refused = send(link, request)
            assert refused.status == 1
            assert refused.payload == b"Panel identity sweep in progress"
        assert ctrl.panel_queries == []
        while m.decode_panel_identity_summary(ok(link, m.get_panel_identity())).running:
            pass
        assert _scan_of(link, 1).applied


def test_panel_firmware_without_the_settings(
    link: Transport, ctrl: FakeController
) -> None:
    ctrl.panels_without_settings = {2}
    ctrl.panels_without_pages = {3}
    silent = send(link, m.get_panel_bank_windows(2))
    assert (silent.status, silent.payload) == (1, b"no valid reply:" + b"00" * 24)
    # Panel firmware with the scan table only answers every page with page 0.
    assert _scan_of(link, 3).active_windows == _TABLE
    for decode, page in (
        (m.decode_panel_trigger_settings, 1),
        (m.decode_panel_label, 2),
    ):
        with pytest.raises(ProtocolError, match="does not have this page"):
            decode(ok(link, m.get_panel_bank_windows(3, page)))
    # The identity sweep finds the same.
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    two = m.decode_panel_identity(ok(link, m.get_panel_identity(2)))
    assert two.asked and not two.read and two.scan is None
    three = m.decode_panel_identity(ok(link, m.get_panel_identity(3)))
    assert three.asked and three.wrong_format
    assert three.scan is not None and three.trigger is None and three.label is None
    # A write to them: no valid reply, and page 0 where another was asked for.
    written = m.decode_panel_write(
        ok(link, m.set_panel_trig_windows(1, 3, _OTHER, rising_edge=False))
    )
    assert written.results == (
        PanelWriteResult.OK,
        PanelWriteResult.NO_REPLY,
        PanelWriteResult.PANEL_ERROR,
    )
    assert written.failed == {
        2: PanelWriteResult.NO_REPLY,
        3: PanelWriteResult.PANEL_ERROR,
    }
    # The scan table is what such firmware has.
    assert m.decode_panel_write(ok(link, m.set_panel_bank_windows(3, 3, 0, _OTHER))).ok


def test_set_panel_scan_table(link: Transport, ctrl: FakeController) -> None:
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    request = m.set_panel_bank_windows(1, 3, 1, _OTHER)
    packed = struct.pack("<4H", *_OTHER)
    assert request.command == bytes([0xDD, 1, 3, 0, 1]) + packed
    written = m.decode_panel_write(ok(link, request))
    assert written.ok and written.failed == {}
    assert (written.first, written.last, len(written.results)) == (1, 3, 3)
    scan = _scan_of(link, 2)
    assert scan.active_windows == _OTHER and not scan.active_is_build_default
    assert scan.stored_windows is None and not scan.active_equals_stored
    # A Triggered table that was never set follows the standard table.
    assert _trigger_of(link, 2).windows == (1667, 2000, 2333, 2667)
    # The identity records of the panels written to are void; the others stay.
    assert m.decode_panel_identity(ok(link, m.get_panel_identity(2))).stale
    assert m.decode_panel_identity(ok(link, m.get_panel_identity(4))).read
    # A stored table survives a restart of the panels; one that was only set
    # does not.
    stored = m.set_panel_bank_windows(1, 1, 0, _OTHER, store=True)
    assert stored.command[1:5] == bytes([1, 1, 1, 0])
    assert m.decode_panel_write(ok(link, stored)).ok
    ctrl.restart_panels()
    one = _scan_of(link, 1)
    assert (one.active_mode, one.active_windows) == (0, _OTHER)
    assert one.active_equals_stored
    assert (one.stored_mode, one.stored_windows) == (0, _OTHER)
    assert _scan_of(link, 2).active_is_build_default
    # Erased: the default of the panel's firmware again.
    erase = m.erase_panel_bank_windows(1, 1)
    assert erase.command == bytes([0xDD, 1, 1, 2]) + bytes(9)
    assert m.decode_panel_write(ok(link, erase)).ok
    one = _scan_of(link, 1)
    assert one.active_is_build_default and one.stored_mode is None


def test_set_panel_trigger_table(link: Transport, ctrl: FakeController) -> None:
    windows = (1000, 2000, 0, 0)
    request = m.set_panel_trig_windows(1, 2, windows, rising_edge=False)
    assert request.command == bytes([0xDF, 1, 2, 0]) + struct.pack("<4H", *windows)
    assert request.requires == Feature.PANEL_IDENTITY
    rising = m.set_panel_trig_windows(1, 2, windows, rising_edge=True, store=True)
    assert rising.command == (
        bytes([0xDF, 1, 2, 1]) + struct.pack("<4H", *windows) + b"\x01"
    )
    assert rising.requires == Feature.PANEL_IDENTITY | Feature.RANGE
    assert m.decode_panel_write(ok(link, rising)).ok
    trigger = _trigger_of(link, 1)
    assert trigger.table_set and trigger.rising_edge and trigger.windows == windows
    assert trigger.active_equals_stored and trigger.stored_rising_edge
    assert trigger.stored_windows == windows
    # Every command sets the edge with the table: without the byte, falling.
    assert m.decode_panel_write(ok(link, request)).ok
    trigger = _trigger_of(link, 1)
    assert not trigger.rising_edge and not trigger.active_equals_stored
    ctrl.restart_panels()
    assert _trigger_of(link, 1).rising_edge  # the stored one
    erase = m.erase_panel_trig_windows(1, 2)
    assert erase.command == bytes([0xDF, 1, 2, 2]) + bytes(8)
    assert m.decode_panel_write(ok(link, erase)).ok
    trigger = _trigger_of(link, 1)
    assert not trigger.table_set and not trigger.rising_edge
    assert trigger.windows == (2567, 3300, 5367, 3767)
    assert trigger.stored_windows is None


def test_set_panel_label(link: Transport, ctrl: FakeController) -> None:
    date = datetime.date(2027, 1, 5)
    request = m.set_panel_info(7, 6, 123456, date)
    days = (date - datetime.date(2000, 1, 1)).days
    assert request.command == (
        bytes([0xD9, 7, 7, 1]) + struct.pack("<HIH", 6, 123456, days)
    )
    written = m.decode_panel_write(ok(link, request))
    assert written.ok and (written.first, written.last) == (7, 7)
    label = _label_of(link, 7)
    assert (label.panel_type, label.serial, label.date) == (6, 123456, date)
    assert _label_of(link, 8).serial == 1008  # the others keep theirs
    ok(link, m.set_panel_info(7, 6, 5))  # without a date
    assert _label_of(link, 7).date is None
    erase = m.erase_panel_info(7, 8)
    assert erase.command == bytes([0xD9, 7, 8, 2]) + bytes(8)
    assert m.decode_panel_write(ok(link, erase)).ok
    for panel in (7, 8):
        label = _label_of(link, panel)
        assert not label.has_label and label.serial is None
    assert _label_of(link, 9).has_label
    # A label is for one panel; there is no label that is only set.
    refused = raw(link, bytes([0xD9, 7, 8, 1]) + bytes(8))
    assert refused.payload == b"A label is stored on one panel: first must equal last"
    refused = raw(link, bytes([0xD9, 7, 7, 0]) + bytes(8))
    assert refused.payload == b"Action must be 1 (store) or 2 (erase)"
    refused = raw(link, bytes([0xD9, 7, 7, 1]) + bytes(7))
    assert refused.payload == (
        b"Expected [0C D9 first last action type u16 serial u32 date u16]"
    )


def test_panel_that_cannot_store(link: Transport, ctrl: FakeController) -> None:
    ctrl.panel_store_fails = {4}
    written = m.decode_panel_write(
        ok(link, m.set_panel_bank_windows(3, 5, 1, _OTHER, store=True))
    )
    assert not written.ok and written.failed == {4: PanelWriteResult.STORE_FAILED}
    # As a panel does it: the table is in force first, then the flash.
    four = _scan_of(link, 4)
    assert four.store_failed and four.active_windows == _OTHER
    assert four.stored_windows is None and not four.active_equals_stored
    assert not _scan_of(link, 5).store_failed
    # The flag is that of the standard table's record alone.
    assert not _trigger_of(link, 4).store_failed
    assert not _label_of(link, 4).store_failed
    # Setting without storing needs no flash; the flag of the last store stays.
    assert m.decode_panel_write(ok(link, m.set_panel_bank_windows(4, 4, 1, _TABLE))).ok
    four = _scan_of(link, 4)
    assert four.store_failed and four.active_is_build_default
    # A label is only ever stored: the old one stays.
    written = m.decode_panel_write(ok(link, m.set_panel_info(4, 9, 9)))
    assert written.failed == {4: PanelWriteResult.STORE_FAILED}
    label = _label_of(link, 4)
    assert label.store_failed and (label.panel_type, label.serial) == (5, 1004)
    assert m.decode_panel_write(ok(link, m.erase_panel_info(4, 4))).failed == {
        4: PanelWriteResult.STORE_FAILED
    }
    assert _label_of(link, 4).has_label
    # A Triggered table whose erase failed: the derived one is in force.
    ctrl.panel_store_fails = set()
    stored = m.set_panel_trig_windows(4, 4, _OTHER, rising_edge=True, store=True)
    assert m.decode_panel_write(ok(link, stored)).ok
    ctrl.panel_store_fails = {4}
    assert m.decode_panel_write(ok(link, m.erase_panel_trig_windows(4, 4))).failed == {
        4: PanelWriteResult.STORE_FAILED
    }
    trigger = _trigger_of(link, 4)
    assert trigger.store_failed and not trigger.table_set
    assert trigger.stored_windows == _OTHER and trigger.stored_rising_edge
    # Storing what is stored already writes no flash, and cannot fail.
    assert m.decode_panel_write(ok(link, stored)).ok
    assert not _trigger_of(link, 4).store_failed
    # After a restart the panel has what its flash holds, and no flags.
    ctrl.restart_panels()
    four = _scan_of(link, 4)
    assert not four.store_failed and four.active_is_build_default
    assert _trigger_of(link, 4).windows == _OTHER
    assert not _label_of(link, 4).store_failed


def test_store_failed_is_the_flag_of_the_last_store(
    link: Transport, ctrl: FakeController
) -> None:
    """The controller looks at the flag first: the result says no more."""
    ctrl.panel_store_fails = {4}
    first = m.set_panel_bank_windows(4, 4, 1, _OTHER, store=True)
    assert m.decode_panel_write(ok(link, first)).failed == {
        4: PanelWriteResult.STORE_FAILED
    }
    # The flash works again, and the next table never reaches the panel:
    # the flag of the earlier store still stands, and is what is reported.
    ctrl.panel_store_fails = set()
    ctrl.panel_writes_lost = {4}
    other = (1000, 2000, 3000, 4000)
    second = m.set_panel_bank_windows(4, 4, 1, other, store=True)
    assert m.decode_panel_write(ok(link, second)).failed == {
        4: PanelWriteResult.STORE_FAILED
    }
    four = _scan_of(link, 4)
    assert four.active_windows == _OTHER and four.stored_windows is None
    # A table that is only set is not judged by the flag.
    assert m.decode_panel_write(
        ok(link, m.set_panel_bank_windows(4, 4, 1, other))
    ).failed == {4: PanelWriteResult.DIFFERENT}


def test_panel_write_read_back(link: Transport, ctrl: FakeController) -> None:
    """The results come from what the panel answers when it is read back."""
    ctrl.panel_writes_lost = {2}
    ctrl.panels_not_applying = {3}
    written = m.decode_panel_write(ok(link, m.set_panel_bank_windows(1, 3, 1, _OTHER)))
    assert written.results == (
        PanelWriteResult.OK,
        PanelWriteResult.DIFFERENT,
        PanelWriteResult.NOT_APPLIED,
    )
    assert _scan_of(link, 2).active_windows == _TABLE
    three = _scan_of(link, 3)
    assert not three.applied and three.active_windows == _OTHER
    assert not _label_of(link, 3).applied
    # A panel that holds what is asked for already is as asked.
    again = m.decode_panel_write(ok(link, m.set_panel_bank_windows(2, 2, 1, _TABLE)))
    assert again.ok
    # The other settings are judged the same way.
    trig = m.set_panel_trig_windows(1, 3, _OTHER, rising_edge=True, store=True)
    assert m.decode_panel_write(ok(link, trig)).failed == {
        2: PanelWriteResult.DIFFERENT,
        3: PanelWriteResult.NOT_APPLIED,
    }
    # A label is not part of the scan: only the panel that lost it differs.
    assert m.decode_panel_write(ok(link, m.erase_panel_info(1, 3))).failed == {
        2: PanelWriteResult.DIFFERENT
    }
    # The edge is part of what is compared.
    ctrl.panel_writes_lost = ctrl.panels_not_applying = set()
    assert m.decode_panel_write(ok(link, trig)).ok
    falling = m.set_panel_trig_windows(1, 1, _OTHER, rising_edge=False, store=True)
    assert m.decode_panel_write(ok(link, falling)).ok
    ctrl.panel_writes_lost = {2}
    falling = m.set_panel_trig_windows(2, 2, _OTHER, rising_edge=False)
    assert m.decode_panel_write(ok(link, falling)).failed == {
        2: PanelWriteResult.DIFFERENT
    }


def test_panel_checksum_and_derived_table(
    link: Transport, ctrl: FakeController
) -> None:
    def expected(mode: int, windows: tuple[int, ...], state: int, trig: tuple) -> int:
        return crc16_ccitt_false(struct.pack("<B4HB4H", mode, *windows, state, *trig))

    # A bank that is on never gets a Triggered window of 0, which means dark.
    tiny = (1, 4, 0, 30000)
    assert m.decode_panel_write(ok(link, m.set_panel_bank_windows(1, 1, 0, tiny))).ok
    assert _trigger_of(link, 1).windows == (1, 1, 0, 10000)
    assert _label_of(link, 1).checksum == expected(0, tiny, 0, (1, 1, 0, 10000))
    # The checksum is of the tables and the edge in force.
    table = m.set_panel_trig_windows(1, 1, _OTHER, rising_edge=True)
    assert m.decode_panel_write(ok(link, table)).ok
    assert _label_of(link, 1).checksum == expected(0, tiny, 3, _OTHER)
    assert _label_of(link, 2).checksum == 0x5790


def test_identity_sweep_counts_the_panels_read_in_full(
    link: Transport, ctrl: FakeController
) -> None:
    ctrl.panels_without_settings = {2}
    ctrl.panels_without_pages = {3}
    ok(link, m.panel_inventory_scan(PanelScan.IDENTITY))
    summary = m.decode_panel_identity_summary(ok(link, m.get_panel_identity()))
    assert summary.completed
    assert (summary.panel_count, summary.panels_read) == (20, 18)
    # A write voids the records of its panels: they are not counted.
    assert m.decode_panel_write(ok(link, m.erase_panel_info(5, 6))).ok
    summary = m.decode_panel_identity_summary(ok(link, m.get_panel_identity()))
    assert summary.panels_read == 16


def test_panel_write_refusals(link: Transport, ctrl: FakeController) -> None:
    def refused(frame: bytes) -> bytes:
        reply = raw(link, frame)
        assert reply.status == 1
        return reply.payload

    table = struct.pack("<4H", *_OTHER)
    long_one = struct.pack("<4H", 45001, 0, 0, 0)
    long_sum = struct.pack("<4H", 20000, 20000, 8000, 1)
    scan = bytes([0xDD])
    assert refused(bytes([0xDD, 1, 2, 0, 1]) + table[:7]) == (
        b"Expected [0D DD first last action mode 4 x u16 ns]"
    )
    for first, last in ((0, 2), (3, 2), (1, 21)):
        assert refused(scan + bytes([first, last, 0, 1]) + table) == (
            b"Panel range out of range"
        )
    assert refused(scan + bytes([1, 2, 3, 1]) + table) == (
        b"Action must be 0 (RAM), 1 (store) or 2 (erase)"
    )
    assert refused(scan + bytes([1, 2, 0, 2]) + table) == (
        b"Mode must be 0 (legacy) or 1 (bank windows)"
    )
    assert refused(scan + bytes([1, 2, 0, 1]) + long_one) == (
        b"A window is longer than 45000 ns"
    )
    assert refused(scan + bytes([1, 2, 1, 1]) + long_sum) == (
        b"The four windows total more than 48000 ns"
    )
    trig = bytes([0xDF])
    assert refused(bytes([0xDF, 1, 2, 0]) + table[:7]) == (
        b"Expected [0C DF first last action 4 x u16 ns] or [0D DF ... flags]"
    )
    assert refused(bytes([0xDF, 1, 2, 0]) + table + b"\x02") == (
        b"Trigger flags: bit0 = rising edge, every other bit must be 0"
    )
    assert refused(trig + bytes([1, 21, 0]) + table) == b"Panel range out of range"
    assert refused(trig + bytes([1, 2, 3]) + table) == (
        b"Action must be 0 (session), 1 (store) or 2 (erase)"
    )
    assert refused(trig + bytes([1, 2, 0]) + long_one) == (
        b"A window is longer than 45000 ns"
    )
    assert ctrl.panel_queries == []  # no panel was addressed
    ok(link, m.all_on())
    for request in (
        m.set_panel_bank_windows(1, 2, 1, _OTHER),
        m.set_panel_trig_windows(1, 2, _OTHER, rising_edge=False),
        m.set_panel_info(1, 5, 1),
    ):
        busy = send(link, request)
        assert busy.status == ErrorCode.DISPLAY_ACTIVE
        assert busy.payload == b"Stop display before addressing a panel"
    ok(link, m.all_off())
    assert ctrl.panel_queries == []
    assert _scan_of(link, 1).active_is_build_default


def test_panel_settings_need_their_features() -> None:
    base = Feature.RANGE | Feature.PANEL_INVENTORY
    with Transport(FakePort(FakeController(features=base))) as link:
        for frame in (
            m.get_panel_bank_windows(1).command,
            m.set_panel_bank_windows(1, 1, 1, _OTHER).command,
            m.set_panel_trig_windows(1, 1, _OTHER, rising_edge=False).command,
            m.erase_panel_info(1, 1).command,
        ):
            assert raw(link, frame).status == ErrorCode.UNKNOWN_CMD
    # The scan table without the identity pages.
    ctrl = FakeController(features=base | Feature.PANEL_WINDOWS)
    with Transport(FakePort(ctrl)) as link:
        assert _scan_of(link, 1).applied
        request = m.set_panel_bank_windows(1, 1, 1, _OTHER)
        assert m.decode_panel_write(ok(link, request)).ok
        paged = send(link, m.get_panel_bank_windows(1, 1))
        assert (paged.status, paged.payload) == (1, b"Expected [02 DC panel]")
        for frame in (
            m.set_panel_trig_windows(1, 1, _OTHER, rising_edge=False).command,
            m.erase_panel_info(1, 1).command,
        ):
            assert raw(link, frame).status == ErrorCode.UNKNOWN_CMD
    # The Triggered table without the trigger edge.
    old = Feature.PANEL_INVENTORY | Feature.PANEL_WINDOWS | Feature.PANEL_IDENTITY
    with Transport(FakePort(FakeController(features=old))) as link:
        assert m.decode_panel_write(
            ok(link, m.set_panel_trig_windows(1, 1, _OTHER, rising_edge=False))
        ).ok
        rising = m.set_panel_trig_windows(1, 1, _OTHER, rising_edge=True)
        flags = send(link, rising)
        assert (flags.status, flags.payload) == (
            1,
            b"Expected [0C DF first last action 4 x u16 ns]",
        )
