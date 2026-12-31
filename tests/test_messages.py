import dataclasses
import datetime
import inspect
import json
import random
import struct
from collections.abc import Callable
from pathlib import Path

import pytest

from arena_interface import CommandError, ProtocolError, telemetry, testing
from arena_interface import messages as m
from arena_interface.framing import MAX_BINARY_PARAMS, Response
from arena_interface.protocol import (
    I2C_WRITE_MAX,
    MANIFEST_BIN_INDEX,
    PATTERN_BLOCK_MAX,
    AnalogCalMethod,
    AnalogCalPoint,
    AoLutMode,
    AoMode,
    ArenaState,
    Capability,
    Dio34Mode,
    DioEdge,
    DioRole,
    Feature,
    FirmwareFlag,
    GrayLevel,
    Opcode,
    OperatingMode,
    PanelDisplayMode,
    PanelInventoryFlag,
    PanelScan,
    PanelScanMode,
    PanelStatus,
    PanelTailFlag,
    PanelWriteResult,
    PdState,
    RowsSource,
    TrialMode,
    stream_frame_size,
)

# -- request frames ---------------------------------------------------------
# Expected bytes are taken from docs/PROTOCOL.md and the firmware handlers.

FRAMES = [
    (m.all_off(), "01 00"),
    (m.all_on(), "01 ff"),
    (m.all_on(0), "02 ff 00"),
    (m.all_on(6), "02 ff 06"),
    (m.stop_display(), "01 30"),
    (m.system_reset(), "01 01"),
    (m.set_pattern_id(258), "03 03 02 01"),
    (m.set_frame_position(1), "03 70 01 00"),
    (m.get_frame_position(), "01 72"),
    (m.display_psram_index(7, 3), "04 3a 07 00 03"),
    (m.set_refresh_rate(500), "03 16 f4 01"),
    (m.get_refresh_rate(), "01 17"),
    (m.set_operating_mode(OperatingMode.TWO_PHOTON), "02 1d 01"),
    (m.get_operating_mode(), "01 1e"),
    (m.get_frames_sent(), "01 33"),
    (m.reset_frames_sent(), "01 34"),
    (m.get_file_count(), "01 80"),
    (m.get_pattern_filename(1), "03 82 01 00"),
    (m.get_pattern_info(3), "03 88 03 00"),
    (m.get_pattern_file(2), "03 84 02 00"),
    (m.delete_pattern_file(0), "03 86 00 00"),
    (m.purge_memory(), "01 8f"),
    (m.get_sd_archive(), "01 8a"),
    (m.set_ao_voltage(5000), "03 a0 88 13"),
    (m.get_ao_voltage(), "01 a1"),
    (m.set_ao_mode(AoMode.FRAME_NUMBER), "02 a3 01"),
    (m.get_analog_in(), "01 a4"),
    (m.get_analog_in_raw(), "01 a5"),
    (m.set_digital_out(2, True), "03 aa 02 01"),
    (m.set_digital_out(4, False), "03 aa 04 00"),
    (m.get_analog_samples(), "06 97 ff ff ff ff 1a"),
    (m.get_analog_samples(count=1), "06 97 ff ff ff ff 01"),
    (m.get_analog_samples(70000, 5), "06 97 70 11 01 00 05"),
    (m.get_analog_cal(), "01 a7"),
    (m.set_dio34(Dio34Mode.INPUTS), "03 ae 00 00"),
    (m.set_dio34(Dio34Mode.OUTPUTS), "03 ae 01 00"),
    (m.set_dio34(Dio34Mode.INPUTS, DioEdge.RISING, DioEdge.BOTH), "03 ae 00 0d"),
    (m.get_dio34(), "01 af"),
    (m.set_dio34_pwm(3, 250), "04 92 03 fa 00"),
    (m.set_dio34_pwm(period_us=1000), "05 92 e8 03 00 00"),
    (m.set_dio34_pwm(4, 500, 100_000), "08 92 04 f4 01 a0 86 01 00"),
    (m.set_dio34_pwm_timeout(0), "02 92 00"),
    (m.get_dio34_pwm(), "01 93"),
    (m.get_i2c_scan(), "01 b0"),
    (m.set_metronome(), "02 94 01"),
    (m.set_metronome(clear=False), "02 94 00"),
    (m.get_digital_out(), "01 ab"),
    (m.set_dio_role(1, DioRole.IN_TRIGGER), "03 ac 01 01"),
    (m.get_dio_role(), "01 ad"),
    (m.get_controller_info(), "01 c2"),
    (m.get_firmware_version(), "01 cb"),
    (m.get_health(), "01 ca"),
    (m.get_crash_report(), "01 cc"),
    (m.set_telemetry(True), "02 a8 01"),
    (m.set_telemetry(False, synthetic=True, synthetic_rate=1000), "04 a8 80 e8 03"),
    (m.get_telemetry_block(), "08 a9 ff ff ff ff b2 00 00"),
    (
        m.get_telemetry_block(ack_seq=0x01020304, max_bytes=64),
        "08 a9 04 03 02 01 40 00 00",
    ),
    (m.get_sd_info(), "01 cd"),
    (m.set_sd_diag(legacy_seek=True, no_same_index_skip=True), "02 ce 03"),
    (m.set_diag_output(False), "02 c3 00"),
    (m.get_diag_output(), "01 c4"),
    (m.set_spi_clock(30), "03 c5 1e 00"),
    (m.get_spi_clock(), "01 c6"),
    (m.get_ethernet_ip_address(), "01 c1"),
    (m.get_firmware_info(), "01 e3"),
    (m.program_panel(12), "02 c8 0c"),
    (m.verify_panel(1), "02 c9 01"),
]


@pytest.mark.parametrize(
    ("request_", "expected"), FRAMES, ids=lambda x: getattr(x, "opcode", x)
)
def test_request_frames(request_: m.Request, expected: str) -> None:
    assert request_.frame.hex(" ") == expected
    assert request_.opcode == request_.frame[1]


def test_trial_params_without_range() -> None:
    req = m.trial_params(
        TrialMode.OPEN_LOOP,
        pattern_id=4,
        frame_rate=-30,
        initial_frame=7,
        gain=-20,
        duration=2.5,
    )
    # [0C 08 mode pat rate init gain dur]; dur = 250 ticks of 10 ms
    assert req.frame.hex(" ") == "0c 08 02 04 00 e2 ff 07 00 ec ff fa 00"


def test_trial_params_with_range() -> None:
    # Parameter 11 is the range plus one: 0 stands for the pattern's own bytes.
    req = m.trial_params(3, 1, brightness_range=0)
    assert req.frame.hex(" ") == "0d 08 03 01 00 00 00 00 00 00 00 00 00 01"
    req = m.trial_params(3, 1, brightness_range=6)
    assert req.frame.hex(" ") == "0d 08 03 01 00 00 00 00 00 00 00 00 00 07"


def test_commands_with_a_range_need_the_range_feature() -> None:
    assert m.all_on().requires is None
    assert m.all_on(2).requires == Feature.RANGE
    assert m.trial_params(2, 1).requires is None
    assert m.trial_params(2, 1, brightness_range=2).requires == Feature.RANGE
    assert m.stream_frame(bytes(1064)).requires == Feature.RANGE
    psram = m.display_psram_index(0, 0).requires
    assert psram == Feature.PSRAM_RANGE | Feature.RANGE


def test_set_pattern_filename_is_opcode_first() -> None:
    name = "x" * 63
    req = m.set_pattern_filename(5, name)
    assert req.frame[:4] == bytes([0x83, 0x05, 0x00, 63])
    assert req.frame[4:] == name.encode()
    assert req.opcode is Opcode.SET_PATTERN_FILENAME


def test_set_pattern_file_is_bulk_write() -> None:
    data = bytes(1000)
    req = m.set_pattern_file(0, data)
    assert req.exchange is m.Exchange.BULK_WRITE
    assert req.frame == bytes([0x85, 0, 0]) + (1000).to_bytes(8, "little")
    assert req.data == data


def test_set_firmware_file_is_bulk_write() -> None:
    req = m.set_firmware_file(b"\x01\x02\x03")
    assert req.exchange is m.Exchange.BULK_WRITE
    assert req.frame == bytes([0xE0]) + (3).to_bytes(8, "little")


@pytest.mark.parametrize("req", [m.get_pattern_file(1), m.get_sd_archive()])
def test_bulk_reads(req: m.Request) -> None:
    assert req.exchange is m.Exchange.BULK_READ


def test_stream_frame() -> None:
    payload = bytes(stream_frame_size(20, GrayLevel.GS16))
    req = m.stream_frame(payload)
    assert req.opcode is Opcode.STREAM_FRAME
    assert req.frame[:3] == bytes([0x32]) + len(payload).to_bytes(2, "little")


def test_ao_lut_largest_fits_binary_framing() -> None:
    req = m.set_ao_lut([5000] * 21, AoLutMode.TIME_BASED, step_hz=1000)
    # firmware requires claimed_len == 6 + 2 * count
    assert req.frame[0] == 6 + 2 * 21
    assert req.frame[1:7] == bytes([0xA2, 1, 0xE8, 0x03, 21, 0])


def test_slow_commands_have_long_timeouts() -> None:
    assert m.purge_memory().timeout >= 120
    assert m.program_panel(1).timeout >= 30
    assert m.all_off().timeout == m.DEFAULT_TIMEOUT


@pytest.mark.parametrize(
    ("req", "requirement"),
    [
        (m.set_ao_mode(0), Capability.IO_EXT),
        (m.get_analog_in(), Capability.IO_EXT),
        (m.set_dio_role(1, 0), Capability.IO_EXT),
        (m.get_dio_role(), Capability.IO_EXT),
        (m.get_health(), Capability.HEALTH),
        (m.get_firmware_version(), Capability.HEALTH),
        (m.set_telemetry(), FirmwareFlag.TELEMETRY),
        (m.get_telemetry_block(), FirmwareFlag.TELEMETRY),
        (m.get_crash_report(), FirmwareFlag.CRASH_REPORT),
        (m.get_sd_info(), FirmwareFlag.SD_FAST_PATH),
        (m.get_analog_samples(), Feature.MODES),
        (m.set_metronome(), Feature.MODES),
        (m.get_analog_cal(), Capability.AI_CAL),
        (m.get_analog_in_raw(), Capability.AI_CAL),
        (m.set_digital_out(2, True), None),
        (m.set_digital_out(3, True), FirmwareFlag.DIO34),
        (m.set_dio34(1), FirmwareFlag.DIO34),
        (m.get_dio34(), FirmwareFlag.DIO34),
        (m.set_dio34_pwm(3, 0), Feature.DIO34_PWM | Feature.RANGE),
        (m.set_dio34_pwm_timeout(5), Feature.DIO34_PWM | Feature.RANGE),
        (m.get_dio34_pwm(), Feature.DIO34_PWM | Feature.RANGE),
        (m.get_i2c_scan(), Feature.QWIIC),
        (m.set_sd_diag(), FirmwareFlag.SD_DIAG),
        (m.all_off(), None),
        (m.get_controller_info(), None),
    ],
)
def test_requirements(req: m.Request, requirement: object) -> None:
    assert req.requires == requirement


# -- argument validation ----------------------------------------------------

BAD_ARGS = [
    (lambda: m.trial_params(5, 1), ValueError),  # mode 5 is streaming, not selectable
    (lambda: m.trial_params(2, 0), ValueError),  # patterns are 1-based
    (lambda: m.trial_params(2, 1, frame_rate=40000), ValueError),
    (lambda: m.trial_params(2, 1, brightness_range=7), ValueError),
    (lambda: m.trial_params(2, 1, brightness_range=-1), ValueError),
    (lambda: m.trial_params(2, 1, brightness_range=True), TypeError),
    (lambda: m.all_on(7), ValueError),
    (lambda: m.all_on(128), ValueError),
    (lambda: m.display_psram_index(0, 7), ValueError),
    (lambda: m.display_psram_index(-1, 0), ValueError),
    (lambda: m.trial_params(2, 1, duration=700), ValueError),
    (lambda: m.trial_params(2, 1, duration=-1), ValueError),
    (lambda: m.set_pattern_id(0), ValueError),
    (lambda: m.set_frame_position(-1), ValueError),
    (lambda: m.set_frame_position(1.5), TypeError),
    (lambda: m.set_refresh_rate(0), ValueError),
    (lambda: m.set_operating_mode(2), ValueError),
    (lambda: m.get_pattern_filename(0), ValueError),
    (lambda: m.set_pattern_filename(1, ""), ValueError),
    (lambda: m.set_pattern_filename(1, "x" * 64), ValueError),
    (lambda: m.set_pattern_filename(1, "café.pat"), ValueError),
    (lambda: m.set_pattern_filename(1, "a/b.pat"), ValueError),
    (lambda: m.set_pattern_file(1, b""), ValueError),
    (lambda: m.set_ao_voltage(5001), ValueError),
    (lambda: m.set_ao_lut([]), ValueError),
    (lambda: m.set_ao_lut([0] * 22), ValueError),
    (lambda: m.set_ao_lut([6000]), ValueError),
    (lambda: m.set_ao_lut([0], AoLutMode.TIME_BASED, step_hz=0), ValueError),
    (lambda: m.set_ao_lut([0], AoLutMode.TIME_BASED, step_hz=1001), ValueError),
    (lambda: m.set_ao_mode(2), ValueError),
    (lambda: m.set_digital_out(5, True), ValueError),
    (lambda: m.set_digital_out(0, True), ValueError),
    (lambda: m.set_digital_out(3, "False"), TypeError),
    (lambda: m.set_digital_out(3, 2), TypeError),
    (lambda: m.get_analog_samples(count=0), ValueError),
    (lambda: m.get_analog_samples(count=27), ValueError),
    (lambda: m.get_analog_samples(0xFFFFFFFF), ValueError),
    (lambda: m.get_analog_samples(-1), ValueError),
    (lambda: m.set_dio34(2), ValueError),
    (lambda: m.set_dio34(Dio34Mode.INPUTS, 4), ValueError),
    (lambda: m.set_dio34(Dio34Mode.OUTPUTS, DioEdge.RISING), ValueError),
    (lambda: m.set_dio34(DioEdge.RISING), ValueError),
    (lambda: m.set_dio34_pwm(), ValueError),
    (lambda: m.set_dio34_pwm(3), ValueError),
    (lambda: m.set_dio34_pwm(duty=10), ValueError),
    (lambda: m.set_dio34_pwm(2, 10), ValueError),
    (lambda: m.set_dio34_pwm(3, 1001), ValueError),
    (lambda: m.set_dio34_pwm(period_us=99), ValueError),
    (lambda: m.set_dio34_pwm(period_us=1_000_001), ValueError),
    (lambda: m.set_dio34_pwm_timeout(256), ValueError),
    (lambda: m.set_dio_role(0, 0), ValueError),
    (lambda: m.set_dio_role(1, 4), ValueError),
    (lambda: m.set_spi_clock(0), ValueError),
    (lambda: m.set_spi_clock(31), ValueError),
    (lambda: m.program_panel(0), ValueError),
    (lambda: m.get_telemetry_block(ack_seq=-1), ValueError),
]


@pytest.mark.parametrize(("make", "exc"), BAD_ARGS)
def test_invalid_arguments(make: object, exc: type[Exception]) -> None:
    with pytest.raises(exc):
        make()  # type: ignore[operator]


# -- check ------------------------------------------------------------------


def test_check_passes_ok_response() -> None:
    resp = Response(0, 0x30, b"Display has been stopped")
    assert m.check(resp) is resp


def test_check_raises_command_error() -> None:
    resp = Response(10, 0x84, b"Stop display first")
    with pytest.raises(CommandError) as excinfo:
        m.check(resp)
    err = excinfo.value
    assert (err.opcode, err.status, err.message) == (0x84, 10, "Stop display first")
    assert "0x84" in str(err) and "Stop display first" in str(err)


# -- decoders ---------------------------------------------------------------


def test_decode_scalars() -> None:
    assert m.decode_u16(b"\x2c\x01") == 300
    assert m.decode_u32(b"\x01\x00\x00\x01") == 0x01000001
    assert m.decode_u8(b"\x03") == 3
    assert m.decode_bulk_size((2**33 + 5).to_bytes(8, "little")) == 2**33 + 5


def test_short_payload_raises_protocol_error() -> None:
    with pytest.raises(ProtocolError, match="frame position"):
        m.decode_frame_position(b"\x01\x00")


def test_decode_pattern_filename() -> None:
    assert m.decode_pattern_filename(b"\x08grat.pat") == "grat.pat"


def test_decode_frame_position() -> None:
    assert m.decode_frame_position(b"\x05\x00\x60\x00") == m.FramePosition(5, 96)


def test_decode_pattern_info() -> None:
    payload = struct.pack("<HBBBBBIBB", 96, 2, 2, 10, 3, 7, 390_000, 4, 0)
    info = m.decode_pattern_info(payload)
    assert info == m.PatternInfo(96, GrayLevel.GS16, 2, 10, 3, 7, 390_000, 4, False)
    assert info.brightness_range == 4


def test_decode_pattern_info_old_file() -> None:
    # A file written before the brightness range stores a duty (here 128).
    payload = struct.pack("<HBBBBBIBB", 96, 2, 2, 10, 3, 7, 390_000, 128, 1)
    info = m.decode_pattern_info(payload)
    assert info.stored_byte == 128 and info.old_file
    assert info.brightness_range is None


def test_decode_pattern_info_without_flags_byte() -> None:
    old = m.decode_pattern_info(struct.pack("<HBBBBBIB", 1, 1, 2, 10, 0, 0, 100, 7))
    assert old.old_file and old.brightness_range is None
    new = m.decode_pattern_info(struct.pack("<HBBBBBIB", 1, 1, 2, 10, 0, 0, 100, 6))
    assert not new.old_file and new.brightness_range == 6
    with pytest.raises(ProtocolError):
        m.decode_pattern_info(struct.pack("<HBBBBBI", 1, 1, 2, 10, 0, 0, 100))


_MODE_RECORD = bytes.fromhex("02 01 01 02 90 01 00 03 40 1f 14 00 0e 02 06 03")


def test_decode_operating_mode() -> None:
    mode = m.decode_operating_mode(_MODE_RECORD)
    assert mode == m.OperatingModeStatus(
        mode=OperatingMode.TWO_PHOTON,
        selected=OperatingMode.TWO_PHOTON,
        panel_display_mode=PanelDisplayMode.TRIGGERED,
        refresh_rate=400,
        tick_source=0,
        running=True,
        dark_on_error=True,
        metronome_hz=8000,
        ticks_per_frame=20,
        pairs_per_frame=14,
        all_on_range=2,
        range_max=6,
        board_id=3,
    )


def test_decode_operating_mode_custom() -> None:
    # 0xFF: the settings no longer match the selected mode.
    record = bytearray(_MODE_RECORD)
    record[1] = 0xFF
    mode = m.decode_operating_mode(bytes(record))
    assert mode.mode is None and mode.selected is OperatingMode.TWO_PHOTON


def test_decode_operating_mode_takes_a_longer_record() -> None:
    # Bytes a later firmware adds at the end are ignored.
    assert m.decode_operating_mode(_MODE_RECORD + b"\x01\x02") == (
        m.decode_operating_mode(_MODE_RECORD)
    )


@pytest.mark.parametrize(
    ("record", "text"),
    [
        (_MODE_RECORD[:15], "operating mode"),  # cut
        (b"\x01" + _MODE_RECORD[1:], "version 1"),
        (b"\x03" + _MODE_RECORD[1:], "version 3"),
        (
            _MODE_RECORD[:1] + b"\x02" + _MODE_RECORD[2:],
            "2 is not a valid OperatingMode",
        ),
        (
            _MODE_RECORD[:2] + b"\x07" + _MODE_RECORD[3:],
            "7 is not a valid OperatingMode",
        ),
        (_MODE_RECORD[:3] + b"\x04" + _MODE_RECORD[4:], "PanelDisplayMode"),
    ],
)
def test_decode_operating_mode_refuses_what_it_does_not_know(
    record: bytes, text: str
) -> None:
    with pytest.raises(ProtocolError, match=text):
        m.decode_operating_mode(record)


def test_operating_mode_requests_need_the_feature() -> None:
    assert m.set_operating_mode(0).requires == Feature.MODES
    assert m.get_operating_mode().requires == Feature.MODES


def test_decode_analog_in_signed() -> None:
    payload = struct.pack("<hh", -9876, 1234) + b"\x17"
    assert m.decode_analog_in(payload) == m.AnalogInputs(
        -9876, 1234, calibrated1=True, calibrated2=True, bits12=True, at_end2=True
    )
    # Without the flags byte (older firmware, or a reply that was cut) nothing
    # says whether a reading is calibrated: not read.
    for length in range(5):
        with pytest.raises(ProtocolError, match="analog inputs"):
            m.decode_analog_in(payload[:length])


def test_analog_in_config_requests() -> None:
    assert m.set_analog_in_config(True, False).frame == bytes([4, 0x90, 1, 0, 0])
    assert m.set_analog_in_config(True, True, 500).frame == bytes(
        [4, 0x90, 3, 0xF4, 0x01]
    )
    assert m.set_analog_in_config(False, False).frame == bytes([4, 0x90, 0, 0, 0])
    assert m.get_analog_in_config().frame == bytes([1, 0x91])
    for request in (m.set_analog_in_config(False, True, 10), m.get_analog_in_config()):
        assert request.requires is Feature.AI_SAMPLER
    for log_hz in (1, 20, 1000, -10, True, 10.0, 10.5, "10"):
        with pytest.raises(ValueError, match="log_hz"):
            m.set_analog_in_config(True, True, log_hz)  # type: ignore[arg-type]
    with pytest.raises(ValueError, match="active input"):
        m.set_analog_in_config(False, False, 10)
    for wrong in ("False", 2, None):
        with pytest.raises(TypeError, match="ain1"):
            m.set_analog_in_config(wrong, True)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="ain2"):
            m.set_analog_in_config(True, wrong)  # type: ignore[arg-type]


def test_decode_analog_in_config() -> None:
    record = struct.pack("<BBHHBIIIH", 1, 0x02, 1000, 250, 0x03, 123_456, 1, 7, 40)
    assert len(record) == 21
    assert m.decode_analog_in_config(record) == m.AnalogInConfig(
        ain1=False,
        ain2=True,
        sample_hz=1000,
        log_hz=250,
        sampling=True,
        recording=True,
        samples=123_456,
        missed=1,
        log_lost=7,
        isr_max_us=40,
    )
    for bad in (record[:-1], record + b"\x00", b"\x02" + record[1:]):
        with pytest.raises(ProtocolError, match="analog input configuration"):
            m.decode_analog_in_config(bad)


def test_i2c_transfer_request() -> None:
    # Write a register number, read two bytes: [len B1 addr wlen w... rlen].
    request = m.i2c_transfer(0x44, b"\xfd", 2)
    assert request.frame == bytes([5, 0xB1, 0x44, 1, 0xFD, 2])
    assert request.requires is Feature.QWIIC
    assert m.i2c_transfer(0x6A).frame == bytes([4, 0xB1, 0x6A, 0, 0])  # a probe
    assert m.i2c_transfer(0x6A, read=64).frame == bytes([4, 0xB1, 0x6A, 0, 64])
    # The longest write: its length byte stays below 0x32, a stream frame's.
    longest = m.i2c_transfer(0x10, bytes(45))
    assert longest.frame[0] == 0x31 and len(longest.frame) == 0x32
    with pytest.raises(ValueError, match="at most 45"):
        m.i2c_transfer(0x10, bytes(46))
    for address in (-1, 128):
        with pytest.raises(ValueError):
            m.i2c_transfer(address)
    with pytest.raises(ValueError):
        m.i2c_transfer(0x10, read=65)
    # Bytes only: bytes(0x0F) would be 15 zero bytes written to the device.
    for wrong in (0x0F, True, "\x0f", [0x0F], None):
        with pytest.raises(TypeError, match="bytes"):
            m.i2c_transfer(0x6A, wrong, 1)  # type: ignore[arg-type]
    for same in (bytearray(b"\x0f"), memoryview(b"\x0f")):
        assert m.i2c_transfer(0x6A, same, 1).frame == bytes([5, 0xB1, 0x6A, 1, 0x0F, 1])
    with pytest.raises(ValueError, match="at most 45"):
        m.i2c_transfer(0x10, memoryview(bytes(46)))
    assert I2C_WRITE_MAX == MAX_BINARY_PARAMS - 3  # address, both counts
    assert request.timeout == m.I2C_TRANSFER_TIMEOUT > m.I2C_SCAN_TIMEOUT


def test_decode_analog_in_raw() -> None:
    # As read from a controller with both inputs near 0 V (2026-12-30).
    assert m.decode_analog_in_raw(bytes.fromhex("1a 08 1c 08")) == m.AnalogRaw(
        2074, 2076
    )
    assert m.decode_analog_in_raw(b"\xff\x0f\x00\x00") == m.AnalogRaw(4095, 0)
    for wrong in (b"\xff\x0f\x00", b"\xff\x0f\x00\x00\x00"):
        with pytest.raises(ProtocolError):
            m.decode_analog_in_raw(wrong)


def test_decode_digital_out() -> None:
    assert m.decode_digital_out(b"\x00\x01") == (False, True)


def test_decode_dio_role() -> None:
    p1, p2 = m.decode_dio_role(bytes([2, 0, 1, 1]))
    assert p1 == m.DioPort(DioRole.OUT_PROGRAMMABLE, False)
    assert p2 == m.DioPort(DioRole.IN_TRIGGER, True)


def test_decode_controller_info() -> None:
    info = m.decode_controller_info(
        bytes([1, 0xA3, 0x04, 0xE9, 0xE5, 0x12, 0x34, 0x56])
    )
    assert info.protocol_version == 1
    assert info.capabilities == (
        Capability.G6_MODE
        | Capability.V2_LOCAL_STORAGE
        | Capability.IO_EXT
        | Capability.HEALTH
    )
    assert info.mac == "04:E9:E5:12:34:56"


def test_decode_controller_info_without_mac() -> None:
    info = m.decode_controller_info(bytes([1, 0x01]))
    assert info.mac is None
    assert info.features == Feature(0) and info.feature_bytes is None


def test_decode_controller_info_without_feature_list() -> None:
    info = m.decode_controller_info(bytes([1, 0xA3, 4, 0xE9, 0xE5, 0x12, 0x34, 0x56]))
    assert info.features == Feature(0) and info.feature_bytes is None


def test_controller_info_tells_no_feature_list_from_an_empty_one() -> None:
    """Three replies with no feature: no list, a list of no bytes, zero bits."""
    head = bytes([1, 0xE3]) + bytes(6)
    none = m.decode_controller_info(head)
    empty = m.decode_controller_info(head + bytes([0]))
    zero = m.decode_controller_info(head + bytes([4, 0, 0, 0, 0]))
    assert none.features == empty.features == zero.features == Feature(0)
    assert (none.feature_bytes, empty.feature_bytes, zero.feature_bytes) == (
        None,
        0,
        4,
    )
    # Read from the payload, which is not compared: the three read the same.
    assert none == empty == zero
    for info in (none, empty, zero):
        assert not m.meets(Feature.RANGE, info)
    # A record made by hand, as before this property: the fifth value is the
    # payload, and without one nothing is said about a list.
    by_hand = m.ControllerInfo(1, Capability(0xE3), None, Feature(0), head + b"\x02")
    assert (by_hand.raw, by_hand.feature_bytes) == (head + b"\x02", 2)
    assert m.ControllerInfo(1, Capability(0xE3), None).feature_bytes is None


def test_decode_controller_info_features() -> None:
    # The reply of the arena-10-14 build: feature list 0x000AFFFF.
    mac = bytes([0x04, 0xE9, 0xE5, 0x12, 0x34, 0x56])
    info = m.decode_controller_info(
        bytes([1, 0xE3]) + mac + bytes([4, 0xFF, 0xFF, 0x0A, 0x00])
    )
    assert info.mac == "04:E9:E5:12:34:56"
    assert Capability.AI_CAL in info.capabilities
    assert Feature.RANGE in info.features and Feature.MODES in info.features
    assert Feature.LARGER_PATTERN in info.features
    assert Feature.PANEL_RAW in info.features
    assert Feature.POWER_INPUT not in info.features
    assert Feature.LED_SCAN not in info.features
    assert int(info.features) == 0x000AFFFF


def test_feature_bit_numbers() -> None:
    # constants.h, feature_bit_*: a bit is never reused or moved.
    numbers = {
        "PANEL_INVENTORY": 0,
        "QWIIC": 1,
        "AI_SAMPLER": 2,
        "PANEL_REPLY_CHECK": 3,
        "MODE4_INPUT": 4,
        "PSRAM_RANGE": 5,
        "PANEL_DIAG": 6,
        "AI_CAL_SHORT_SPAN": 7,
        "PANEL_TAIL": 8,
        "DIO34_PWM": 9,
        "PANEL_WINDOWS": 10,
        "PANEL_IDENTITY": 11,
        "BOOT_SCAN_FLAG": 12,
        "PATTERN_BLOCK_READ": 13,
        "RANGE": 14,
        "MODES": 15,
        "POWER_INPUT": 16,
        "LARGER_PATTERN": 17,
        "LED_SCAN": 18,
        "PANEL_RAW": 19,
    }
    assert {f.name: int(f).bit_length() - 1 for f in Feature} == numbers
    for name, bit in numbers.items():
        info = m.decode_controller_info(
            bytes([1, 0xE3]) + bytes(6) + bytes([4]) + (1 << bit).to_bytes(4, "little")
        )
        assert info.features == Feature[name]


def test_decode_controller_info_keeps_bits_it_does_not_name() -> None:
    mac = bytes(6)
    info = m.decode_controller_info(
        bytes([1, 0xE3]) + mac + bytes([5, 0, 0, 0, 0x80, 0x01])
    )
    assert int(info.features) == 0x01_8000_0000
    empty = m.decode_controller_info(bytes([1, 0xE3]) + mac + bytes([0]))
    assert empty.features == Feature(0)


@pytest.mark.parametrize("length", [3, 7, 10, 12])
def test_decode_controller_info_cut_short(length: int) -> None:
    whole = bytes([1, 0xE3]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0x0F, 0x00])
    with pytest.raises(ProtocolError):
        m.decode_controller_info(whole[:length])


def test_decode_firmware_version() -> None:
    payload = (
        bytes([1, 2, 10, 0x7D])
        + b"06a6f25 "
        + b"2026-09-12"
        + b"feat/controller-health".ljust(24)
    )
    assert len(payload) == 46
    v = m.decode_firmware_version(payload)
    assert (v.rows, v.cols, v.panel_count) == (2, 10, 20)
    assert v.git_sha == "06a6f25"
    assert v.branch == "feat/controller-health"
    assert FirmwareFlag.TELEMETRY in v.flags
    assert FirmwareFlag.DEBUG_BUILD not in v.flags
    assert str(v) == "06a6f25* 2x10 2026-09-12 feat/controller-health"
    assert v.version == 1
    assert FirmwareFlag.DIO34 not in v.flags
    v2 = m.decode_firmware_version(bytes([2, 2, 10, 0xA4]) + payload[4:])
    assert v2.version == 2 and FirmwareFlag.DIO34 in v2.flags


@pytest.mark.parametrize(
    ("field", "text"),
    [
        (b"main".ljust(24), "main"),
        (b"main".ljust(24, b"\0"), "main"),
        (b"main\0junk".ljust(24), "main"),  # a zero byte ends the text
        (b"ma\x07in\r\n\x1b[0m".ljust(24), "ma?in???[0m"),  # no control characters
        (b"ma\xffin\x7f\x80".ljust(24), "ma?in??"),  # nothing above 0x7E
        (b"  feat/a b ".ljust(24), "feat/a b"),
        (b"\0" * 24, ""),
        (b"\xff" * 24, "?" * 24),
    ],
)
def test_text_fields_are_printing_ascii(field: bytes, text: str) -> None:
    """Version texts go into reports and records: no control characters."""
    payload = bytes([2, 2, 10, 0]) + b"06a6f25 " + b"2026-09-12" + field
    version = m.decode_firmware_version(payload)
    assert version.branch == text
    assert (version.git_sha, version.build_date) == ("06a6f25", "2026-09-12")
    assert str(version).isprintable()
    # What was left out can still be seen: the record keeps the bytes.
    assert version.raw == payload and "raw" not in repr(version)


def test_firmware_image_texts_end_at_a_zero_byte() -> None:
    payload = b"G6PF\0\x01\x02\x03" + b"1.2.3\0\xffold-text\0" + bytes(8)
    image = m.decode_firmware_info(payload)
    assert (image.magic, image.version) == ("G6PF", "1.2.3")
    assert image.raw == payload
    assert image == m.FirmwareImageInfo("G6PF", "1.2.3", 0, 0)


def test_a_damaged_text_does_not_read_as_a_clean_one() -> None:
    """A byte that is no text leaves a mark: the text cannot pass for another."""
    rest = b"v1.4.2".ljust(16, b"\0") + bytes(8)
    clean = m.decode_firmware_info(b"G6PANFW\0" + rest)
    damaged = m.decode_firmware_info(b"G6P\xffANFW" + rest)
    assert (clean.magic, damaged.magic) == ("G6PANFW", "G6P?ANFW")
    assert clean != damaged
    head = bytes([2, 2, 10, 0])
    tail = b"2026-09-12" + b"main".ljust(24)
    good = m.decode_firmware_version(head + b"06a6f25 " + tail)
    bad = m.decode_firmware_version(head + b"06a\x006f25" + tail)
    worse = m.decode_firmware_version(head + b"06a\xff6f25" + tail)
    assert (good.git_sha, bad.git_sha, worse.git_sha) == ("06a6f25", "06a", "06a?6f25")
    assert len({good, bad, worse}) == 3


def test_new_identity_requests() -> None:
    assert m.get_active_rows().frame == bytes([0x01, 0xD2])
    assert m.get_active_rows().requires == m.FirmwareRecord(2)
    assert m.get_metronome().frame == bytes([0x01, 0x95])
    assert m.get_metronome().requires is Feature.MODES
    assert m.get_power_input().frame == bytes([0x01, 0x9B])
    assert m.get_power_input().requires is Feature.POWER_INPUT


def test_set_active_rows_request() -> None:
    assert m.set_active_rows(2).frame == bytes([0x02, 0xD3, 2])
    assert m.set_active_rows(0).frame == bytes([0x02, 0xD3, 0])  # erase
    assert m.set_active_rows(2).requires == m.FirmwareRecord(2)
    for rows in (-1, 256):
        with pytest.raises(ValueError, match="rows"):
            m.set_active_rows(rows)
    for rows in (2.0, "2", True):
        with pytest.raises(TypeError, match="rows"):
            m.set_active_rows(rows)  # type: ignore[arg-type]


def test_power_delivery_requests() -> None:
    assert m.start_power_delivery().frame == bytes([0x04, 0x9A, 1, 0x88, 0x13])
    assert m.start_power_delivery(1500).frame == bytes([0x04, 0x9A, 1, 0xDC, 0x05])
    assert m.stop_power_delivery().frame == bytes([0x02, 0x9A, 0])
    assert m.stop_power_delivery(force=True).frame == bytes([0x03, 0x9A, 0, 0xA5])
    assert m.request_power_source(1, 3000).frame == bytes(
        [0x05, 0x9A, 2, 1, 0xB8, 0x0B]
    )
    assert m.power_hard_reset().frame == bytes([0x03, 0x9A, 3, 0xA5])
    for request in (
        m.start_power_delivery(),
        m.stop_power_delivery(),
        m.request_power_source(1, 500),
        m.power_hard_reset(),
    ):
        assert request.requires is Feature.POWER_INPUT
    for ma in (99, 5001, 0, -1):
        with pytest.raises(ValueError, match="100..5000"):
            m.start_power_delivery(ma)
        with pytest.raises(ValueError, match="100..5000"):
            m.request_power_source(1, ma)
    for ma in (3000.0, True, "3000"):
        with pytest.raises(TypeError, match="ma must be an int"):
            m.start_power_delivery(ma)  # type: ignore[arg-type]
    for position in (0, 8):
        with pytest.raises(ValueError, match="position"):
            m.request_power_source(position, 500)
    # The confirmation of a forced stop is True itself, given by name.
    for force in ("yes", 1, 1.0, Opcode.ALL_ON):
        with pytest.raises(TypeError, match="force must be True or False"):
            m.stop_power_delivery(force=force)  # type: ignore[arg-type]
    with pytest.raises(TypeError, match="positional"):
        m.stop_power_delivery(True)  # type: ignore[misc]


def test_analog_calibration_requests() -> None:
    sample = m.sample_analog_cal(1, AnalogCalPoint.A, -5000)
    assert sample.frame == bytes([0x05, 0xA6, 1, 0, 0x78, 0xEC])
    assert m.sample_analog_cal(2, 1, 5000).frame == bytes(
        [0x05, 0xA6, 2, 1, 0x88, 0x13]
    )
    deadband = m.set_analog_deadband(1, 20)
    assert deadband.frame == bytes([0x05, 0xA6, 1, 2, 20, 0])
    # A commit sends its time, and the method only when it is not the default.
    undated = m.commit_analog_cal(1)
    assert undated.frame == bytes([0x07, 0xA6, 1, 3, 0, 0, 0, 0])
    driven = m.commit_analog_cal(1, unix_time=1798675200, method=AnalogCalMethod.DRIVEN)
    assert driven.frame == bytes([0x07, 0xA6, 1, 3]) + struct.pack("<I", 1798675200)
    commanded = m.commit_analog_cal(
        2, unix_time=1798675200, method=AnalogCalMethod.AO_COMMANDED
    )
    assert commanded.frame == bytes([0x08, 0xA6, 2, 3]) + struct.pack(
        "<IB", 1798675200, 3
    )
    discard, clear = m.discard_analog_cal(1), m.clear_analog_cal(2)
    assert discard.frame == bytes([0x03, 0xA6, 1, 4])
    assert clear.frame == bytes([0x03, 0xA6, 2, 0xFF])
    for request in (sample, deadband, undated, driven, discard, clear):
        assert request.requires is Capability.AI_CAL
    # The method byte is read by firmware with the feature bit only.
    assert commanded.requires is Feature.AI_CAL_SHORT_SPAN
    assert (
        m.commit_analog_cal(1, unix_time=0, method=2).requires
        is Feature.AI_CAL_SHORT_SPAN
    )
    # The requests that write the record wait for the SD card.
    assert sample.timeout == discard.timeout == m.DEFAULT_TIMEOUT
    assert deadband.timeout == undated.timeout == clear.timeout == m.SD_TIMEOUT
    for channel in (0, 3):
        for build in (
            lambda ch: m.sample_analog_cal(ch, 0, 0),
            lambda ch: m.set_analog_deadband(ch, 0),
            lambda ch: m.commit_analog_cal(ch),
            m.discard_analog_cal,
            m.clear_analog_cal,
        ):
            with pytest.raises(ValueError, match="channel must be 1..2"):
                build(channel)
    with pytest.raises(ValueError, match="point must be one of A=0, B=1"):
        m.sample_analog_cal(1, 2, 0)
    for mv in (-10001, 10001):
        with pytest.raises(ValueError, match="applied_mv must be -10000..10000"):
            m.sample_analog_cal(1, 0, mv)
    with pytest.raises(TypeError, match="applied_mv must be an int"):
        m.sample_analog_cal(1, 0, 2.5)  # type: ignore[arg-type]
    for band in (-1, 2001):
        with pytest.raises(ValueError, match="deadband_mv must be 0..2000"):
            m.set_analog_deadband(1, band)
    for method in (0, 4):
        with pytest.raises(ValueError, match="method must be one of DRIVEN=1"):
            m.commit_analog_cal(1, unix_time=0, method=method)
    # True is 1 and 1.0 is 1 for an enumeration: a mistake, not a choice.
    for wrong in (True, False, 1.0, "DRIVEN", None):
        with pytest.raises(TypeError, match="AnalogCalMethod or an int"):
            m.commit_analog_cal(1, unix_time=0, method=wrong)  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="AnalogCalPoint or an int"):
            m.sample_analog_cal(1, wrong, 0)  # type: ignore[arg-type]
    for when in (-1, 1 << 32):
        with pytest.raises(ValueError, match="unix_time"):
            m.commit_analog_cal(1, unix_time=when)


def test_decode_analog_cal_sample() -> None:
    payload = struct.pack("<BBHHHHH", 2, 1, 0xC1E4, 9, 3101, 3103, 1024)
    assert m.decode_analog_cal_sample(payload) == m.AnalogCalSample(
        channel=2,
        point=AnalogCalPoint.B,
        mean=0xC1E4 / 16,
        sd=9 / 16,
        minimum=3101,
        maximum=3103,
        conversions=1024,
    )
    # The calibration record (34 bytes) is the reply to the other actions.
    for other in (payload[:-1], payload + b"\x00", bytes(34), b""):
        with pytest.raises(ProtocolError, match="expected 12"):
            m.decode_analog_cal_sample(other)
    for head in (bytes([0, 0]), bytes([3, 0]), bytes([1, 2])):
        with pytest.raises(ProtocolError, match="channel"):
            m.decode_analog_cal_sample(head + payload[2:])


def test_decode_active_rows() -> None:
    rows = m.decode_active_rows(bytes([2, 4, 10, 1]))
    assert (rows.rows, rows.build_rows, rows.cols) == (2, 4, 10)
    assert rows.source is RowsSource.STORED and rows.stored
    assert not m.decode_active_rows(bytes([4, 4, 10, 0])).stored
    assert m.decode_active_rows(bytes([4, 4, 10, 2])).source is RowsSource.DAMAGED
    assert m.decode_active_rows(bytes([4, 4, 10, 9])).source == 9  # a later source
    for bad in ([0, 4, 10, 0], [5, 4, 10, 0], [2, 4, 0, 0]):
        with pytest.raises(ProtocolError, match="not an arena"):
            m.decode_active_rows(bytes(bad))
    with pytest.raises(ProtocolError):
        m.decode_active_rows(bytes([2, 4, 10]))


def _metronome_payload() -> bytes:
    return struct.pack(
        "<BBHHBB10IHH",
        *(1, 0x05, 8000, 20, 10, 3),
        *(65600, 3280, 7, 2, 1, 49200, 8200, 4, 8200, 5),
        *(38, 1100),
    )


def test_decode_metronome() -> None:
    payload = _metronome_payload()
    assert len(payload) == 52
    met = m.decode_metronome(payload)
    assert met.sending and not met.supply_sampled and met.analog_paused
    assert (met.metronome_hz, met.ticks_per_frame, met.pairs_per_frame) == (
        8000,
        20,
        10,
    )
    assert (met.lost_ticks, met.ticks, met.frames) == (3, 65600, 3280)
    assert (met.late_slots, met.skipped_slots, met.skipped_frames) == (7, 2, 1)
    assert (met.conversions, met.conversions_skipped, met.conversions_missed) == (
        49200,
        8200,
        4,
    )
    assert (met.samples, met.samples_held) == (8200, 5)
    assert (met.tick_isr_max_us, met.frame_send_us) == (38, 1100)
    # A longer record of the same version is read; another version is not.
    assert m.decode_metronome(payload + b"\x00\x00") == met
    with pytest.raises(ProtocolError, match="version 2"):
        m.decode_metronome(bytes([2]) + payload[1:])
    with pytest.raises(ProtocolError):
        m.decode_metronome(payload[:51])


def _power_payload(offers: list[int]) -> bytes:
    head = struct.pack(
        "<6B4H2BH2BH2B",
        *(1, 0x5B, 4, 2, 3, 0x91),
        *(2912, 182, 20000, 3000),
        *(4, len(offers)),
        12,
        *(1, 2),
        3,
        *(4, 0x81),
    )
    return head + struct.pack(f"<{len(offers)}I", *offers)


def test_decode_power_input() -> None:
    fixed_20v = (20000 // 50) << 10 | 300
    variable = 0x8000_0000 | 1234
    power = m.decode_power_input(_power_payload([102700, fixed_20v, variable]))
    assert power.chip and power.power_good and not power.current_fresh
    assert power.vbus_ok and power.contract and not power.pd_on
    assert power.sources_received
    assert power.pd_state is PdState.CONTRACT
    assert (power.cc_line, power.type_c_current) == (2, 3)
    assert (power.supply_ma, power.contract_mv, power.contract_ma) == (
        182,
        20000,
        3000,
    )
    assert power.requested_position == 4
    assert (power.messages_received, power.failed_transmissions) == (12, 1)
    assert (power.hard_resets, power.i2c_errors, power.power_good_drops) == (2, 3, 4)
    assert [(s.fixed, s.millivolts, s.milliamps) for s in power.sources] == [
        (True, 5000, 3000),
        (True, 20000, 3000),
        (False, None, None),
    ]
    assert len(power.raw) == 36
    assert power.requested_source is None  # position 4 of three offers
    assert m.decode_power_input(
        _power_payload([102700, fixed_20v, variable, fixed_20v])
    ).requested_source == m.PowerSource(fixed_20v)


def test_decode_power_input_refuses_what_it_cannot_read() -> None:
    payload = _power_payload([102700])
    assert m.decode_power_input(_power_payload([])).sources == ()
    with pytest.raises(ProtocolError, match="version 2"):
        m.decode_power_input(bytes([2]) + payload[1:])
    with pytest.raises(ProtocolError):
        m.decode_power_input(payload[:23])
    with pytest.raises(ProtocolError):  # the record names one offer more than it holds
        m.decode_power_input(payload[:-1])
    state = bytearray(payload)
    state[2] = 9  # a state a later firmware may add
    assert m.decode_power_input(bytes(state)).pd_state == 9


def _health_payload(version: int, length: int) -> bytes:
    """Build a GET_HEALTH payload field by field, following the firmware offsets."""
    p = bytearray(length)
    p[0] = version
    p[1] = 0b1011  # sd_mounted, pattern_open, breadcrumb_valid
    struct.pack_into("<I", p, 2, 123_456)  # uptime_ms
    struct.pack_into("<I", p, 22, 31_000)  # sd_read_max_us
    p[26] = 0x17  # sd_err
    struct.pack_into("<I", p, 31, 9999)  # frames_sent
    struct.pack_into("<I", p, 39, 42)  # cmd70_count
    p[43] = 4  # state SHOW_FRAME
    struct.pack_into("<H", p, 44, 77)  # cur_frame
    p[50] = 4  # prev breadcrumb = command
    struct.pack_into("<I", p, 51, 555)
    if length >= 66:
        p[55] = 0x01  # previous command was SYSTEM_RESET
        p[56] = 1  # prev slow op = SD read
        struct.pack_into("<I", p, 57, 88_000)
        p[61] = 5
        struct.pack_into("<I", p, 62, 1_500)
    if length >= 89:
        p[66] = 1  # prev isr = refresh
        struct.pack_into("<I", p, 71, 0x212F4)  # prev wdog pc
        p[79] = 0b111  # armed, prev reset = watchdog, pc captured
        struct.pack_into("<I", p, 85, 314)  # wdog kicks
    return bytes(p)


def test_decode_health_v5() -> None:
    h = m.decode_health(_health_payload(5, 114))
    assert h.version == 5
    assert (
        h.sd_mounted and h.pattern_open and not h.display_active and h.breadcrumb_valid
    )
    assert h.uptime_ms == 123_456
    assert h.sd_read_max_us == 31_000
    assert h.sd_error == 0x17
    assert h.frames_sent == 9999
    assert h.frame_position_commands == 42
    assert h.state is ArenaState.SHOW_FRAME
    assert h.current_frame == 77
    assert h.previous_op is m.HealthOp.COMMAND
    assert h.previous_op_us == 555
    assert h.previous_op_arg == 0x01
    assert h.previous_slow_op is m.HealthOp.SD_READ
    assert h.previous_slow_us == 88_000
    assert h.slow_op is m.HealthOp.SD_OPEN
    assert h.slow_us == 1_500
    assert h.watchdog is not None
    assert h.watchdog.prev_isr_last is m.IsrId.REFRESH
    assert h.watchdog.prev_pc == 0x212F4
    assert h.watchdog.armed and h.watchdog.previous_reset_was_watchdog
    assert h.watchdog.previous_pc_captured
    assert h.watchdog.kicks == 314
    assert len(h.raw) == 114
    assert h.load is None


def test_decode_health_v6_load() -> None:
    payload = bytearray(_health_payload(6, 140))
    struct.pack_into(
        "<8HI3H", payload, 114, 65, 520, 30, 10, 20, 5, 20, 10, 52000, 1000, 7, 1
    )
    load = m.decode_health(bytes(payload)).load
    assert load is not None
    assert (load.busy_permille, load.busy_permille_max, load.isr_permille) == (
        65,
        520,
        30,
    )
    assert (
        load.input_permille,
        load.commands_permille,
        load.display_permille,
        load.background_permille,
        load.output_permille,
    ) == (10, 20, 5, 20, 10)
    assert load.loops_per_s == 52000
    assert (load.window_ms, load.windows, load.windows_dropped) == (1000, 7, 1)
    # Version 6 cut short is not a health record.
    with pytest.raises(ProtocolError, match="too short for its load"):
        m.decode_health(bytes(payload[:139]))
    # Version 5 has no estimate, whatever bytes follow.
    payload[0] = 5
    assert m.decode_health(bytes(payload)).load is None


def test_health_keeps_the_order_of_its_fields() -> None:
    # `load` and then `watchdog_timer` were added after `raw`: code that passes
    # `raw` by position still works.
    names = [f.name for f in dataclasses.fields(m.Health)]
    assert names[-3:] == ["raw", "load", "watchdog_timer"]


#: A health record as a controller sent it (firmware 4e66698, 2026-12-30).
_REAL_HEALTH = bytes.fromhex(
    "06 09 74 e4 0b 00 7b a2 cd 13 a5 cf 12 00 b2 00 00 00 9e 02 00 00 58 03"
    " 00 00 00 01 00 00 00 c8 04 00 00 e1 08 00 00 64 02 00 00 00 63 00 02 00"
    " 00 00 00 04 fb f7 48 00 04 42 5a 01 00 04 85 5a 01 00 07 6e a1 2b 01 00"
    " 00 00 00 00 00 00 00 09 00 0d 25 bf 00 5f a4 cd 13 20 25 00 00 e0 35 00"
    " 00 7f 00 00 00 bc 01 00 00 01 be 00 00 00 00 00 00 00 43 00 e7 03 11 00"
    " 35 00 01 00 02 00 0a 00 01 00 34 9e 06 00 e8 03 04 03 00 00"
)


def test_decode_health_of_a_controller() -> None:
    h = m.decode_health(_REAL_HEALTH)
    assert (h.version, len(h.raw)) == (6, 140)
    assert h.sd_mounted and h.breadcrumb_valid and not h.display_active
    assert h.uptime_ms == 779_380 and h.state is ArenaState.ALL_OFF
    assert h.watchdog is not None
    assert h.watchdog.armed and h.watchdog.present
    assert not h.watchdog.previous_reset_was_watchdog
    assert not (
        h.watchdog.long_window or h.watchdog.starving or h.watchdog.setup_failed
    )
    timer = h.watchdog_timer
    assert timer == m.WatchdogTimer(
        cs_at_boot=0x2520,
        cs_now=0x35E0,
        tick_hz=127,
        timeout_ticks=444,
        verify=0x01,
        count_before_max=190,
        count_after_min=0,
        count_after_max=0,
        count_now=0,
    )
    assert timer.set_as_asked and timer.rate_measured
    assert timer.timeout_s == 2.0  # 444 ticks less the firmware's 190, at 127 Hz
    assert h.load is not None and h.load.loops_per_s == 433_716


def test_decode_health_watchdog_timer_by_version() -> None:
    def cut(version: int, length: int) -> m.Health:
        return m.decode_health(bytes([version]) + _REAL_HEALTH[1:length])

    assert cut(2, 89).watchdog_timer is None
    assert cut(3, 97).watchdog_timer == m.WatchdogTimer(0x2520, 0x35E0)
    v4 = cut(4, 106).watchdog_timer
    assert v4 is not None
    assert (v4.tick_hz, v4.timeout_ticks, v4.verify) == (127, 444, 1)
    assert v4.count_now is None and v4.count_before_max is None
    assert v4.timeout_s == 2.0
    v5 = cut(5, 114)
    assert v5.watchdog_timer == m.decode_health(_REAL_HEALTH).watchdog_timer
    assert v5.load is None
    # A version that names a section the payload does not hold: no health record.
    for version, length in ((3, 96), (4, 105), (5, 113)):
        with pytest.raises(ProtocolError, match="watchdog timer"):
            cut(version, length)
    # The long timeout of a slow operation: 30 s.
    assert m.WatchdogTimer(0, 0, tick_hz=127, timeout_ticks=4000).timeout_s == 30.0
    # A clock rate that could not be measured: the firmware's default of 127 Hz
    # with check bit 3; the time is then an estimate.
    default = m.WatchdogTimer(0, 0, tick_hz=127, timeout_ticks=444, verify=0x08)
    assert default.rate_measured is False and default.set_as_asked
    assert default.timeout_s == 2.0
    # No time before version 4, or from a register below the allowance.
    assert m.WatchdogTimer(0, 0).timeout_s is None
    assert m.WatchdogTimer(0, 0, tick_hz=127, timeout_ticks=100).timeout_s is None
    assert m.WatchdogTimer(0, 0, verify=0x04).set_as_asked is False
    assert m.WatchdogTimer(0, 0).set_as_asked is None
    assert m.WatchdogTimer(0, 0).rate_measured is None


def test_decode_health_v1_base_only() -> None:
    h = m.decode_health(_health_payload(1, 55))
    assert h.current_frame == 77
    assert h.previous_slow_op is None
    assert h.watchdog is None


def test_decode_health_too_short() -> None:
    with pytest.raises(ProtocolError):
        m.decode_health(bytes(54))


def test_decode_crash_report() -> None:
    words = struct.pack(
        "<8IfII",
        11,
        3,
        0x8200,
        0x40000000,
        0,
        0x2000,
        0x60001234,
        0x21000003,
        41.5,
        1_700_000_000,
        0xABCD,
    )
    assert len(words) == 44 and m.CRASH_REPORT_SIZE == 128
    report = m.decode_crash_report(words + bytes(128 - len(words)))
    assert report.present
    assert report.fault_name == "HardFault"
    assert report.return_address == 0x60001234
    assert report.temperature_c == pytest.approx(41.5)
    assert (report.time, report.crc) == (1_700_000_000, 0xABCD)
    assert len(report.raw) == 128
    # The firmware sends 128 bytes; less is a reply that was cut, also when
    # the fault record at its head is whole.
    for length in (0, 40, 43, 44, 127):
        with pytest.raises(ProtocolError, match="crash report"):
            m.decode_crash_report(report.raw[:length])
    assert m.decode_crash_report(report.raw + b"\x01") == dataclasses.replace(
        report, raw=report.raw + b"\x01"
    )


def test_decode_crash_report_empty() -> None:
    report = m.decode_crash_report(bytes(128))
    assert not report.present
    assert report.fault_name is None


def test_crash_fault_names() -> None:
    assert [m.crash_fault_name(n) for n in range(8)] == [
        None,
        "exception_1",
        "exception_2",
        "HardFault",
        "MemManage",
        "BusFault",
        "UsageFault",
        "exception_7",
    ]
    # The record names its fault only when one is recorded; the number can be
    # named whatever the record's length word says.
    record = struct.pack("<8IfII", 0, 7, 0, 0, 0, 0, 0, 0, 0.0, 0, 0) + bytes(84)
    report = m.decode_crash_report(record)
    assert not report.present and report.fault_name is None
    assert m.crash_fault_name(report.ipsr) == "exception_7"
    whole = m.decode_crash_report(struct.pack("<I", 11) + record[4:])
    assert whole.present and whole.fault_name == "exception_7"
    # A record made by hand, as before the check word was a field.
    by_hand = m.CrashReport(bytes(128), 11, 3, 0, 0, 0, 0, 0, 0, 0.0, 0)
    assert by_hand.crc is None and by_hand.fault_name == "HardFault"
    decoded = m.decode_crash_report(struct.pack("<II", 11, 3) + bytes(120))
    assert decoded.crc == 0 and dataclasses.replace(by_hand, raw=decoded.raw) == decoded


def test_decode_sd_info() -> None:
    cid = (
        bytes([0x03, 0x53, 0x44])
        + b"SC64G"
        + bytes([0x80, 0x12, 0x34, 0x56, 0x78, 0x01, 0x5A, 0x00])
    )
    payload = (
        bytes([1, 0x07, 3, 64])
        + struct.pack("<II", 124_735_488, 131_072)
        + cid
        + bytes([0xFF, 0x05])
    )
    assert len(payload) == 30
    info = m.decode_sd_info(payload)
    assert info.mounted and info.cid_valid and info.csd_valid
    assert info.fat_type == 64
    assert info.capacity_bytes == 124_735_488 * 512
    assert info.manufacturer_id == 0x03
    assert info.product_name == "SC64G"
    assert info.serial_number == 0x12345678
    assert info.legacy_seek and not info.no_same_index_skip and info.legacy_seek_applied


def test_decode_sd_diag() -> None:
    assert m.decode_sd_diag(b"\x02") == (False, True)


def test_decode_firmware_info() -> None:
    payload = (
        b"G6PANEL\0"
        + b"v1.4.2".ljust(16, b"\0")
        + struct.pack("<II", 0xDEADBEEF, 65536)
    )
    info = m.decode_firmware_info(payload)
    assert info == m.FirmwareImageInfo("G6PANEL", "v1.4.2", 0xDEADBEEF, 65536)


# -- the panels as a fleet ---------------------------------------------------


def test_panel_fleet_requests() -> None:
    assert m.panel_inventory_scan().frame == bytes([0x02, 0xD0, 0x00])
    assert m.panel_inventory_scan(PanelScan.FINGERPRINT).frame == bytes([2, 0xD0, 1])
    sweep = m.panel_inventory_scan(PanelScan.IDENTITY)
    assert sweep.frame == bytes([0x02, 0xD0, 0x02])
    assert sweep.requires == Feature.PANEL_INVENTORY | Feature.PANEL_IDENTITY
    assert m.panel_inventory_scan().requires is Feature.PANEL_INVENTORY
    assert m.panel_inventory_scan().timeout == m.PANEL_SCAN_TIMEOUT
    with pytest.raises(ValueError):
        m.panel_inventory_scan(3)
    assert m.get_panel_inventory().frame == bytes([0x01, 0xD1])
    assert m.get_panel_inventory(32).frame == bytes([0x02, 0xD1, 0x20])
    assert m.get_panel_identity().frame == bytes([0x01, 0xDE])
    assert m.get_panel_identity(5).frame == bytes([0x02, 0xDE, 0x05])
    with pytest.raises(ValueError):
        m.get_panel_identity(0)
    assert m.get_panel_reply_stats().frame == bytes([0x01, 0xD4])
    assert m.set_panel_reply_check().frame == bytes([0x02, 0xD5, 0x01])
    assert m.set_panel_reply_check(False, clear=True).frame == bytes([2, 0xD5, 2])
    period = m.set_panel_reply_check(temperature_period=0)
    assert period.frame == bytes([0x03, 0xD5, 0x01, 0x00])
    assert period.requires == Feature.PANEL_REPLY_CHECK | Feature.PANEL_TAIL
    assert m.set_panel_reply_check().requires is Feature.PANEL_REPLY_CHECK
    assert m.get_panel_tail().frame == bytes([0x01, 0xD8])
    assert m.get_panel_tail().requires is Feature.PANEL_TAIL
    assert m.get_panel_diag(7).frame == bytes([0x02, 0xD6, 0x07])
    assert m.get_panel_diag(7).requires is Feature.PANEL_DIAG
    assert m.get_panel_diag(7).timeout == m.PANEL_READ_TIMEOUT
    for wrong in (0, 256):
        with pytest.raises(ValueError):
            m.get_panel_diag(wrong)
    # One panel: the number follows; the same feature bits.
    assert m.get_panel_reply_stats(7).frame == bytes([0x02, 0xD4, 0x07])
    assert m.get_panel_reply_stats(7).requires is Feature.PANEL_REPLY_CHECK
    assert m.get_panel_tail(40).frame == bytes([0x02, 0xD8, 40])
    assert m.get_panel_tail(40).requires is Feature.PANEL_TAIL
    for build in (m.get_panel_reply_stats, m.get_panel_tail):
        with pytest.raises(ValueError):
            build(0)
        with pytest.raises(ValueError):
            build(256)


def test_decode_panel_diag() -> None:
    record = struct.pack(
        "<BBhhHIHHHBH", 0, 1, 412, 415, 65535, 1_000_000, 2, 1, 30, 4, 0
    )
    assert len(record) == 21
    assert m.decode_panel_diag(record) == m.PanelDiag(
        panel_status=0,
        temperature_c=41.2,
        temperature_last_c=41.5,
        samples=65535,
        messages=1_000_000,
        queue_drops=2,
        errors_shown=1,
        frames_skipped=30,
        sample_us_max=4,
        scan_faults=0,
    )
    cold = struct.pack("<BBhhHIHHHBH", 0, 1, -32768, -55, 0, 0, 0, 0, 0, 0, 0)
    fresh = m.decode_panel_diag(cold)
    assert fresh.temperature_c is None and fresh.temperature_last_c == -5.5
    # Another length, or a record format this library does not read.
    for bad in (record[:-1], record + b"\x00", record[:1] + b"\x02" + record[2:]):
        with pytest.raises(ProtocolError, match="panel diagnostics"):
            m.decode_panel_diag(bad)


def test_decode_panel_reply_counts() -> None:
    payload = struct.pack(
        "<4B8I4s3s",
        1,
        7,
        0x03,  # addressed, expected reply known
        3,  # last bad reply: a mismatch
        *(5000, 1, 2, 3, 4, 5, 6, 0),
        bytes.fromhex("8101ff00"),
        bytes.fromhex("8101fe"),
    )
    assert len(payload) == 43
    counts = m.decode_panel_reply_counts(payload)
    assert counts == m.PanelReplyCounts(
        panel=7,
        addressed=True,
        reply_known=True,
        absent_in_inventory=False,
        last_class=3,
        match=5000,
        empty=1,
        no_reply=2,
        mismatch=3,
        psram_empty=4,
        psram_no_reply=5,
        psram_mismatch=6,
        absent=0,
        last_received=bytes.fromhex("8101ff00"),
        last_expected=bytes.fromhex("8101fe"),
    )
    assert counts.bad == 6 and counts.psram_unsettled == 15
    quiet = bytearray(payload)
    quiet[2:4] = 0x04, 0xFF  # no panel here, no bad reply
    none = m.decode_panel_reply_counts(bytes(quiet))
    assert none.absent_in_inventory and not none.addressed and none.last_class is None
    for bad in (payload[:-1], payload + b"\x00", b"\x02" + payload[1:]):
        with pytest.raises(ProtocolError):
            m.decode_panel_reply_counts(bad)


def test_decode_one_panel_records_of_a_controller() -> None:
    # Read from the bench controller (firmware 4e66698, 4 rows of 10 with the
    # lower two rows fitted): panel 21 is in a driven row with no panel there.
    counts = m.decode_panel_reply_counts(
        bytes.fromhex(
            "01 15 07 02 00000000 00000000 08000000 00000000 00000000 00000000"
            "00000000 a2090000 00000000 0111fd"
        )
    )
    assert counts.panel == 21 and counts.addressed and counts.absent_in_inventory
    assert (counts.match, counts.no_reply, counts.absent, counts.bad) == (0, 8, 2466, 8)
    assert counts.last_class == 2 and counts.last_expected == bytes.fromhex("0111fd")
    record = m.decode_panel_tail_record(
        bytes.fromhex(
            "01 0b 01 4c01 00 ff 86dc0700 88dc0700 ffffffff 64000000 00000000"
            "01000000 00000000 0000 aa090000"
        )
    )
    assert record.panel == 11 and record.temperature_c == 33.2
    assert record.flags == PanelTailFlag(0) and record.last_error is None
    assert (record.temperature_age_s, record.status_age_s) == (515.206, 515.208)
    assert record.error_age_s is None
    assert (record.accepted, record.stale, record.matched) == (100, 1, 2474)


def test_decode_panel_tail_record() -> None:
    payload = struct.pack(
        "<3BH2B7IHI",
        1,
        12,
        0x01,  # addressed
        314,  # 31.4 degrees
        0x05,  # restarted, error event
        4,  # PE04
        *(250, 1200, 60_000),  # ages in ms
        *(900, 2, 1, 0),  # accepted, rejected, stale, unknown
        3,
        123_456,
    )
    assert len(payload) == 41
    record = m.decode_panel_tail_record(payload)
    assert record == m.PanelTailRecord(
        panel=12,
        addressed=True,
        absent=False,
        temperature_c=31.4,
        flags=PanelTailFlag.RESTARTED | PanelTailFlag.ERROR_EVENT,
        last_error=4,
        temperature_age_s=0.25,
        status_age_s=1.2,
        error_age_s=60.0,
        accepted=900,
        rejected=2,
        stale=1,
        unknown=0,
        error_events=3,
        matched=123_456,
    )
    # A panel that never sent anything: no values and no ages.
    silent = struct.pack(
        "<3BH2B7IHI", 1, 2, 0x03, 0xFFFF, 0xFF, 0xFF, *(0xFFFFFFFF,) * 3, *(0,) * 6
    )
    quiet = m.decode_panel_tail_record(silent)
    assert quiet.absent and quiet.temperature_c is None and quiet.flags is None
    assert quiet.last_error is None
    assert (quiet.temperature_age_s, quiet.status_age_s, quiet.error_age_s) == (
        None,
        None,
        None,
    )
    # An age without a value is not a record.
    for offset in (7, 11, 15):
        broken = bytearray(silent)
        broken[offset : offset + 4] = bytes(4)
        with pytest.raises(ProtocolError, match="an age without"):
            m.decode_panel_tail_record(bytes(broken))
    # The value decides: ages count modulo 2**32 ms, so beside a value
    # 0xFFFFFFFF is an age.
    old = bytearray(silent)
    old[3:5] = b"\x2c\x01"
    assert m.decode_panel_tail_record(bytes(old)).temperature_age_s == 4294967.295
    for bad in (payload[:-1], payload + b"\x00", b"\x02" + payload[1:]):
        with pytest.raises(ProtocolError):
            m.decode_panel_tail_record(bad)


def _inventory_page(first: int, statuses: list[int], flags: int = 0x0B) -> bytes:
    head = struct.pack(
        "<5BIIIB", 1, 40, flags, first, len(statuses), 0xB0B0005, 81920, 6200, 7
    )
    body = b"".join(
        struct.pack("<BI", s, 0xB0B0005 if s == 3 else 0xA120004 if s in (4, 5) else 0)
        for s in statuses
    )
    return head + body


def test_decode_panel_inventory() -> None:
    page = m.decode_panel_inventory(_inventory_page(0, [3, 1, 4, 2, 6, 0]))
    assert page.panel_count == 40 and page.first == 0 and not page.complete
    assert page.flags == (
        PanelInventoryFlag.PRESENCE_VALID
        | PanelInventoryFlag.FP_VALID
        | PanelInventoryFlag.REF_PRESENT
    )
    assert page.settled
    assert (page.reference_crc32, page.fingerprint_length) == (0xB0B0005, 81920)
    assert (page.age_ms, page.scan_id) == (6200, 7)
    assert [e.panel for e in page.entries] == [1, 2, 3, 4, 5, 6]
    assert [e.status for e in page.entries] == [
        PanelStatus.FW_MATCH,
        PanelStatus.ABSENT,
        PanelStatus.FW_DIFFERS,
        PanelStatus.PRESENT,
        PanelStatus.FW_FAILED,
        PanelStatus.UNKNOWN,
    ]
    assert page.present == (1, 3, 4, 5) and page.absent == (2,)
    # A failed fingerprint reads 0 and is not a value.
    assert page.fingerprints == {1: 0xB0B0005, 3: 0xA120004}
    second = m.decode_panel_inventory(_inventory_page(32, [3] * 8))
    assert [e.panel for e in second.entries] == list(range(33, 41))


def test_decode_panel_inventory_flags_and_bad_pages() -> None:
    pending = m.decode_panel_inventory(_inventory_page(0, [2, 2], flags=0x21))
    assert PanelInventoryFlag.BOOT_SCAN_PENDING in pending.flags
    assert not pending.settled and pending.fingerprints == {}
    sweeping = m.decode_panel_inventory(_inventory_page(0, [3, 2], flags=0x05))
    assert not sweeping.settled and sweeping.fingerprints == {}
    # A status the library does not know: kept as a number, not "present".
    unknown = m.decode_panel_inventory(_inventory_page(0, [9, 3])).entries
    assert unknown[0].status == 9 and not unknown[0].present
    assert (unknown[0].status_name, unknown[1].status_name) == ("status 9", "fw_match")
    assert [
        e.present
        for e in m.decode_panel_inventory(_inventory_page(0, [0, 1, 2, 6])).entries
    ] == [False, False, True, True]
    page = _inventory_page(0, [3, 3])
    for bad in (page[:-1], page + b"\x00", bytes([2]) + page[1:], page[:17]):
        with pytest.raises(ProtocolError):
            m.decode_panel_inventory(bad)
    # Pages that name panels the arena does not have, or more than a page holds.
    past_end = bytearray(_inventory_page(32, [3] * 8))
    past_end[1] = 39  # 40 panels named, 39 in the arena
    too_long = bytearray(_inventory_page(0, [3] * 33))
    too_long[1] = 40
    for bad in (bytes(past_end), bytes(too_long)):
        with pytest.raises(ProtocolError, match="does not fit"):
            m.decode_panel_inventory(bad)


def test_decode_panel_identity_summary() -> None:
    done = m.decode_panel_identity_summary(
        bytes.fromhex("01 01 14 13 01 00 10 27 00 00")
    )
    assert done.completed and not done.running
    assert (done.panel_count, done.panels_read, done.sweep_id) == (20, 19, 1)
    assert (done.panel_in_progress, done.age_ms) == (0, 10000)
    running = m.decode_panel_identity_summary(
        bytes.fromhex("01 02 14 03 02 04 00 00 00 00")
    )
    assert running.running and running.panel_in_progress == 4
    with pytest.raises(ProtocolError):
        m.decode_panel_identity_summary(bytes(9))
    with pytest.raises(ProtocolError, match="version 2"):
        m.decode_panel_identity_summary(bytes([2]) + bytes(9))


def _identity_record(state: int = 0x0F) -> bytes:
    scan = struct.pack("<3B4HB4H", 1, 0x07, 2, 7700, 9900, 16100, 11300, 1, 1, 2, 3, 4)
    trig = struct.pack("<3B4HB4H", 2, 0x03, 1, 2567, 3300, 5367, 3767, 0, 5, 6, 7, 8)
    chip = bytes.fromhex("7082F8A93607FEEE")
    label = struct.pack("<2B8sHIHH", 3, 0x03, chip, 5, 305419896, 9849, 0x5790)
    return bytes([state, 4]) + scan + trig + label


def test_decode_panel_identity() -> None:
    record = _identity_record()
    assert len(record) == 62
    ident = m.decode_panel_identity(record)
    assert ident.asked and ident.read and ident.sweep_id == 4
    assert not (ident.wrong_format or ident.panel_status or ident.stale)
    scan, trig, label = ident.scan, ident.trigger, ident.label
    assert scan is not None and trig is not None and label is not None
    assert scan.applied and scan.active_equals_stored
    assert not scan.active_is_build_default and not scan.store_failed
    assert scan.active_mode == 2 and scan.stored_mode == 1
    assert scan.active_windows == (7700, 9900, 16100, 11300)
    assert scan.stored_windows == (1, 2, 3, 4)
    assert trig.applied and trig.table_set and trig.rising_edge
    assert trig.windows == (2567, 3300, 5367, 3767)
    assert trig.stored_rising_edge is False and trig.stored_windows == (5, 6, 7, 8)
    assert label.chip_id == "7082F8A93607FEEE" and label.has_label
    assert (label.panel_type, label.serial) == (5, 305419896)
    assert label.date == datetime.date(2026, 12, 19)
    assert label.checksum == 0x5790


def test_decode_panel_identity_without_stored_settings_or_label() -> None:
    record = bytearray(_identity_record())
    record[2 + 1] = 0x09  # page 0: applied, the build's default, nothing stored
    record[2 + 11] = 0xFF
    record[22 + 1] = 0x09  # page 1: no table set
    record[42 + 1] = 0x01  # page 2: no label
    ident = m.decode_panel_identity(bytes(record))
    assert ident.scan is not None and ident.trigger is not None
    assert ident.scan.active_is_build_default
    assert ident.scan.stored_mode is None and ident.scan.stored_windows is None
    assert not ident.trigger.table_set and ident.trigger.stored_windows is None
    assert ident.label is not None and not ident.label.has_label
    assert ident.label.panel_type is None and ident.label.date is None


def test_decode_panel_identity_states() -> None:
    not_asked = m.decode_panel_identity(bytes(62))
    assert not not_asked.asked and not not_asked.read
    assert (not_asked.scan, not_asked.trigger, not_asked.label) == (None, None, None)
    # An older panel answers every page with page 0: only that page is kept.
    old = m.decode_panel_identity(_identity_record(0x19))
    assert old.asked and old.wrong_format and not old.read
    assert old.scan is not None and old.trigger is None and old.label is None
    stale = m.decode_panel_identity(bytes([0x48, 1]) + bytes(60))
    assert stale.stale and stale.asked and not stale.read
    # A page marked valid whose format byte is another one is not read.
    wrong = bytearray(_identity_record())
    wrong[22] = 1
    assert m.decode_panel_identity(bytes(wrong)).trigger is None
    for bad in (_identity_record()[:61], _identity_record() + b"\x00"):
        with pytest.raises(ProtocolError):  # the record carries no version
            m.decode_panel_identity(bad)


def _reply_stats_payload(panels_max: int = 4) -> bytes:
    head = struct.pack(
        "<4B13I2B4s3sI",
        *(1, 1, 3, panels_max),
        *(1000, 990, 1, 2, 3, 4, 5, 6, 7, 8),
        *(9, 10, 11),
        *(2, 7),
        bytes.fromhex("0102030a"),
        bytes.fromhex("0b0c0d"),
        123456,
    )
    return head + struct.pack(f"<{panels_max}H", *range(1, panels_max + 1))


def test_decode_panel_reply_stats() -> None:
    payload = _reply_stats_payload()
    assert len(payload) == 69 + 8
    stats = m.decode_panel_reply_stats(payload)
    assert stats.check_on and stats.panels == 3
    assert (stats.checked, stats.match) == (1000, 990)
    assert (stats.empty, stats.no_reply, stats.mismatch) == (1, 2, 3)
    assert (stats.psram_empty, stats.psram_no_reply, stats.psram_mismatch) == (4, 5, 6)
    assert (stats.absent, stats.unchecked) == (7, 8)
    # Bad as the firmware counts it; replies after a stored-frame block apart.
    assert (stats.bad, stats.psram_unsettled) == (6, 15)
    assert stats.shift == (9, 10, 11)
    assert (stats.last_bad_panel, stats.last_bad_class) == (3, 7)  # panel index 2
    assert stats.last_bad_received == bytes.fromhex("0102030a")
    assert stats.last_bad_expected == bytes.fromhex("0b0c0d")
    assert stats.last_bad_ms == 123456
    assert stats.bad_per_panel == (1, 2, 3, 4)
    none = bytearray(payload)
    none[56] = none[57] = 0xFF
    clean = m.decode_panel_reply_stats(bytes(none))
    assert clean.last_bad_panel is None and clean.last_bad_class is None
    more_than_the_build = bytearray(payload)
    more_than_the_build[2] = 5  # 5 panels driven, 4 in the build
    for bad in (
        payload[:-1],
        payload + b"\x00",
        bytes([2]) + payload[1:],
        payload[:68],
        bytes(more_than_the_build),
    ):
        with pytest.raises(ProtocolError):
            m.decode_panel_reply_stats(bad)


def test_replies_after_a_stored_frame_block_are_not_bad_replies() -> None:
    head = struct.pack(
        "<4B13I2B4s3sI",
        *(1, 1, 2, 2),
        *(100, 94, 0, 0, 0, 1, 2, 3, 0, 0),
        *(94, 0, 0),
        *(0xFF, 0xFF),
        bytes(4),
        bytes(3),
        0,
    )
    stats = m.decode_panel_reply_stats(head + bytes(4))
    assert (stats.bad, stats.psram_unsettled) == (0, 6)
    assert stats.last_bad_panel is None and stats.bad_per_panel == (0, 0)


def test_decode_panel_tail() -> None:
    payload = bytes([1, 0x03, 10, 3]) + struct.pack(
        "<HBBHBBHBBHBB", 316, 0, 5, 0xFFFF, 0xFF, 0xFF, 250, 0x21, 254, 300, 0xFF, 0
    )
    table = m.decode_panel_tail(payload)
    assert table.check_on and table.logging
    assert (table.temperature_period, table.panels) == (10, 3)
    assert [r.panel for r in table.rows] == [1, 2, 3, 4]  # every panel of the build
    assert table.rows[0].temperature_c == pytest.approx(31.6)
    assert table.rows[0].flags == PanelTailFlag(0)
    assert table.rows[0].temperature_age_s == pytest.approx(0.5)
    silent = table.rows[1]
    assert (silent.temperature_c, silent.flags, silent.temperature_age_s) == (
        None,
        None,
        None,
    )
    assert table.rows[2].flags == PanelTailFlag.RESTARTED | PanelTailFlag.PSRAM_MISSING
    assert table.rows[2].temperature_age_s == pytest.approx(25.4)
    assert table.rows[3].flags is None and table.rows[3].temperature_c == 30.0


def test_decode_panel_tail_refuses_what_cannot_be_a_table() -> None:
    row = struct.pack("<HBB", 316, 0, 5)
    good = bytes([1, 0, 10, 1]) + row
    assert len(m.decode_panel_tail(good).rows) == 1
    for bad in (
        good[:-1],  # not whole rows
        bytes([1, 0, 10, 2]) + row,  # more panels than rows
        bytes([2, 0, 10, 1]) + row,  # another version
        bytes([1, 0, 10, 1]) + struct.pack("<HBB", 0xFFFF, 0, 5),  # age, no value
        bytes([1, 0, 10, 1]) + struct.pack("<HBB", 316, 0, 0xFF),  # value, no age
        bytes([1, 0, 10]),
    ):
        with pytest.raises(ProtocolError):
            m.decode_panel_tail(bad)


# -- reading a file of the card in blocks ------------------------------------


def test_pattern_block_requests() -> None:
    assert m.get_pattern_block(3, 70000, 100).frame == bytes.fromhex(
        "08 8c 03 00 70 11 01 00 64"
    )
    assert m.get_pattern_block(3, 0).frame == bytes.fromhex(
        "08 8c 03 00 00 00 00 00 b8"
    )
    manifest = m.get_pattern_block(MANIFEST_BIN_INDEX, 0, 0)
    assert manifest.frame == bytes.fromhex("08 8c 00 ff 00 00 00 00 00")
    assert manifest.requires == Feature.PATTERN_BLOCK_READ
    assert manifest.opcode == Opcode.GET_PATTERN_BLOCK
    for bad in (
        lambda: m.get_pattern_block(0, 0),
        lambda: m.get_pattern_block(1, -1),
        lambda: m.get_pattern_block(1, 1 << 32),
        lambda: m.get_pattern_block(1, 0, PATTERN_BLOCK_MAX + 1),
    ):
        with pytest.raises(ValueError):
            bad()


def test_decode_pattern_block() -> None:
    payload = struct.pack("<IIHH", 1000, 184, 7, 3) + bytes(range(184))
    block = m.decode_pattern_block(payload)
    assert (block.file_size, block.offset) == (1000, 184)
    assert (block.generation, block.index) == (7, 3)
    assert block.data == bytes(range(184))
    end = m.decode_pattern_block(struct.pack("<IIHH", 1000, 1000, 7, 3))
    assert end.data == b""
    for bad in (
        payload[:11],  # short header
        payload + b"\x00",  # more than a block holds
        struct.pack("<IIHH", 1000, 990, 7, 3) + bytes(11),  # past the end
    ):
        with pytest.raises(ProtocolError):
            m.decode_pattern_block(bad)


# -- analog samples, calibration, Digital IO 3 and 4, I2C ----------------------


def test_decode_ao_status() -> None:
    status = m.decode_ao_status(struct.pack("<HBHB", 1234, 0x05, 2500, 0x21))
    assert (status.mv, status.boot_status, status.default_mv) == (1234, 5, 2500)
    assert status.powered_down and status.powered_down_at_start
    on = m.decode_ao_status(struct.pack("<HBHB", 0, 0, 0, 0))
    assert not on.powered_down and not on.powered_down_at_start
    with pytest.raises(ProtocolError):
        m.decode_ao_status(b"\xd2\x04")  # the old 2-byte reply


def test_decode_analog_samples() -> None:
    header = struct.pack("<BBIIB", 1, 0x05, 11400, 11398, 2)
    samples = struct.pack("<hhHB", -3, 3725, 174, 0) + struct.pack(
        "<hhHB", 10000, -10000, 0, 0x1F
    )
    got = m.decode_analog_samples(header + samples)
    assert (got.calibrated1, got.calibrated2, got.supply_present) == (True, False, True)
    assert (got.next, got.first, len(got.samples)) == (11400, 11398, 2)
    assert got.following == 11400
    assert got.samples[0] == m.AnalogSample(
        -3, 3725, 174, False, False, False, False, False
    )
    assert got.samples[1] == m.AnalogSample(
        10000, -10000, 0, True, True, True, True, True
    )
    assert m.decode_analog_samples(header[:-1] + b"\x00").samples == ()
    with pytest.raises(ProtocolError, match="do not fit"):
        m.decode_analog_samples(header + samples[:-1])
    with pytest.raises(ProtocolError, match="do not fit"):
        m.decode_analog_samples(header + samples + b"\x00")
    with pytest.raises(ProtocolError, match="version 2"):
        m.decode_analog_samples(b"\x02" + header[1:] + samples)


def test_decode_analog_cal() -> None:
    one = struct.pack("<BHhHhHI", 3, 0x8143, 0, 0xC1E4, 5000, 20, 1798675200)
    record = bytes([2, 12, 1, 0x01 | 0x08 | 0x10 | 0x20 | 0x40]) + one + bytes(15)
    cal = m.decode_analog_cal(record)
    assert cal.raw == record and "raw=" not in repr(cal)
    assert (cal.adc_bits, cal.source) == (12, 1)  # read from the EEPROM
    assert cal.sd_copy_written and cal.one_good_copy and cal.ch2_repeat
    first, second = cal.channels
    assert first.valid and first.method == 3
    assert (first.raw_a, first.mv_a) == (2068.1875, 0)
    assert (first.raw_b, first.mv_b) == (3102.25, 5000)
    assert (first.deadband_mv, first.unix_time) == (20, 1798675200)
    assert (first.held_a, first.held_b) == (False, False)
    # Flags bits 3 and 4: points A and B of Analog In 2 are taken, not stored.
    assert not second.valid and (second.held_a, second.held_b) == (True, True)
    with pytest.raises(ProtocolError, match="version 1"):
        m.decode_analog_cal(b"\x01" + record[1:])
    with pytest.raises(ProtocolError):
        m.decode_analog_cal(record[:-1])
    with pytest.raises(ProtocolError, match="35 bytes"):
        m.decode_analog_cal(record + b"\x00")


def test_decode_dio34() -> None:
    got = m.decode_dio34(bytes([0x03, 0, 0x0D, 1, 0]) + struct.pack("<H", 7))
    assert got == m.Dio34Status(
        present=True,
        recording=True,
        mode=Dio34Mode.INPUTS,
        edges3=DioEdge.RISING,
        edges4=DioEdge.BOTH,
        high3=True,
        high4=False,
        overflow_episodes=7,
    )
    absent = m.decode_dio34(bytes(7))  # a board without the ports
    assert not absent.present
    with pytest.raises(ProtocolError, match="unknown mode"):
        m.decode_dio34(bytes([1, 2, 0, 0, 0, 0, 0]))
    with pytest.raises(ProtocolError, match="edges"):
        m.decode_dio34(bytes([1, 0, 0x10, 0, 0, 0, 0]))
    with pytest.raises(ProtocolError):
        m.decode_dio34(bytes(6))


def test_decode_dio34_pwm() -> None:
    record = struct.pack("<BBHHIIBB", 1, 0x0F, 250, 1000, 100_000, 42, 10, 3)
    assert m.decode_dio34_pwm(record) == m.Dio34Pwm(
        present=True,
        outputs=True,
        running=True,
        timed_out=True,
        duty3=250,
        duty4=1000,
        period_us=100_000,
        periods=42,
        timeout_s=10,
        timeouts=3,
    )
    with pytest.raises(ProtocolError, match="version 2"):
        m.decode_dio34_pwm(b"\x02" + record[1:])
    with pytest.raises(ProtocolError):
        m.decode_dio34_pwm(record[:14])  # without the timeout bytes


def test_decode_i2c_scan() -> None:
    assert m.decode_i2c_scan(b"\x00") == ()
    assert m.decode_i2c_scan(bytes([2, 0x44, 0x6A])) == (0x44, 0x6A)
    with pytest.raises(ProtocolError, match="do not fit"):
        m.decode_i2c_scan(bytes([2, 0x44]))
    with pytest.raises(ProtocolError, match="do not fit"):
        m.decode_i2c_scan(bytes([1, 0x44, 0x6A]))


def test_panel_settings_requests() -> None:
    assert m.get_panel_bank_windows(3).frame == bytes([0x02, 0xDC, 3])
    assert m.get_panel_bank_windows(3).requires == Feature.PANEL_WINDOWS
    assert m.get_panel_bank_windows(3, 2).frame == bytes([0x03, 0xDC, 3, 2])
    # The pages came later than the command: a build must have both.
    for page in (1, 2):
        assert m.get_panel_bank_windows(3, page).requires == (
            Feature.PANEL_WINDOWS | Feature.PANEL_IDENTITY
        )
    assert m.get_panel_bank_windows(3).timeout == m.PANEL_READ_TIMEOUT
    table = (5000, 6000, 7000, 8000)
    packed = struct.pack("<4H", *table)
    request = m.set_panel_bank_windows(1, 20, 1, table, store=True)
    assert request.frame == bytes([0x0D, 0xDD, 1, 20, 1, 1]) + packed
    assert request.timeout == m.PANEL_WRITE_TIMEOUT
    assert request.requires == Feature.PANEL_WINDOWS
    named = m.set_panel_bank_windows(
        1, 20, PanelScanMode.BANK_WINDOWS, table, store=True
    )
    assert named.frame == request.frame
    with pytest.raises(ValueError, match="mode must be one of ONE_TYPE=0"):
        # Another enumeration's 0 is not a scan mode.
        m.set_panel_bank_windows(1, 20, PanelDisplayMode.ONESHOT, table)
    erase = m.erase_panel_bank_windows(2, 3)
    assert erase.frame == bytes([0x0D, 0xDD, 2, 3, 2]) + bytes(9)
    assert m.set_panel_trig_windows(1, 2, table, rising_edge=False).frame == (
        bytes([0x0C, 0xDF, 1, 2, 0]) + packed
    )
    edge = m.set_panel_trig_windows(1, 2, table, rising_edge=True)
    assert edge.frame == bytes([0x0D, 0xDF, 1, 2, 0]) + packed + b"\x01"
    # The command came with the identity pages, the edge with the range.
    assert edge.requires == Feature.PANEL_IDENTITY | Feature.RANGE
    with pytest.raises(TypeError, match="rising_edge"):
        # Every command sets the edge: there is no default to forget.
        m.set_panel_trig_windows(1, 2, table)  # type: ignore[call-arg]
    erase = m.erase_panel_trig_windows(1, 2)
    assert erase.frame == bytes([0x0C, 0xDF, 1, 2, 2]) + bytes(8)
    day = datetime.date(2000, 1, 2)
    assert m.set_panel_info(9, 0xFFFF, 0xFFFFFFFF, day).frame == (
        bytes([0x0C, 0xD9, 9, 9, 1]) + b"\xff\xff" + b"\xff\xff\xff\xff" + b"\x01\x00"
    )
    assert m.set_panel_info(9, 1, 2).frame[-2:] == b"\x00\x00"  # no date
    stamp = datetime.datetime(2027, 1, 5, 12, 30)
    assert m.set_panel_info(9, 1, 2, stamp) == m.set_panel_info(9, 1, 2, stamp.date())
    assert m.erase_panel_info(1, 20).frame == bytes([0x0C, 0xD9, 1, 20, 2]) + bytes(8)


@pytest.mark.parametrize(
    "build",
    [
        lambda: m.get_panel_bank_windows(0),
        lambda: m.get_panel_bank_windows(1, 3),
        lambda: m.get_panel_bank_windows(1, True),
        lambda: m.set_panel_bank_windows(0, 1, 1, (1, 2, 3, 4)),
        lambda: m.set_panel_bank_windows(2, 1, 1, (1, 2, 3, 4)),
        lambda: m.set_panel_bank_windows(1, 256, 1, (1, 2, 3, 4)),
        lambda: m.set_panel_bank_windows(1, 2, 2, (1, 2, 3, 4)),
        lambda: m.set_panel_bank_windows(1, 2, 1, (1, 2, 3)),
        lambda: m.set_panel_bank_windows(1, 2, 1, (1, 2, 3, 4, 5)),
        lambda: m.set_panel_bank_windows(1, 2, 1, (45001, 0, 0, 0)),
        lambda: m.set_panel_bank_windows(1, 2, 1, (-1, 0, 0, 0)),
        lambda: m.set_panel_bank_windows(1, 2, 1, (12000, 12000, 12000, 12001)),
        lambda: m.set_panel_bank_windows(1, 2, 1, (1.0, 2, 3, 4)),
        lambda: m.set_panel_bank_windows(1, 2, 1, b"\x01\x02\x03\x04"),
        lambda: m.set_panel_bank_windows(1, 2, 1, (1, 2, 3, 4), store=1),
        # A dict would give its keys, and a set has no order.
        lambda: m.set_panel_bank_windows(1, 2, 1, {0: 9, 1: 9, 2: 9, 3: 9}),
        lambda: m.set_panel_bank_windows(1, 2, 1, {1, 2, 3, 4}),
        lambda: m.set_panel_trig_windows(
            1, 2, {0: 9, 1: 9, 2: 9, 3: 9}, rising_edge=False
        ),
        lambda: m.set_panel_trig_windows(1, 2, iter((1, 2, 3, 4)), rising_edge=False),
        lambda: m.set_panel_trig_windows(1, 2, (1, 2, 3, 4), rising_edge=1),
        lambda: m.set_panel_trig_windows(
            1, 2, (1, 2, 3, 4), rising_edge=False, store="yes"
        ),
        lambda: m.erase_panel_trig_windows(3, 2),
        lambda: m.set_panel_info(0, 1, 1),
        lambda: m.set_panel_info(1, 65536, 1),
        lambda: m.set_panel_info(1, 1, -1),
        lambda: m.set_panel_info(1, 1, 1, datetime.date(2000, 1, 1)),
        lambda: m.set_panel_info(1, 1, 1, datetime.date(2180, 1, 1)),
        lambda: m.set_panel_info(1, 1, 1, "2027-01-05"),
        lambda: m.erase_panel_info(1, 0),
    ],
)
def test_panel_settings_requests_refuse_bad_values(build: Callable[[], object]) -> None:
    with pytest.raises((TypeError, ValueError)):
        build()


def test_decode_panel_settings_pages() -> None:
    scan = b"\x00" + struct.pack("<3B4HB4H", 1, 0x07, 1, 1, 2, 3, 4, 1, 1, 2, 3, 4)
    settings = m.decode_panel_scan_settings(scan)
    assert settings.applied and settings.active_equals_stored
    assert not settings.active_is_build_default and not settings.store_failed
    assert settings.active_windows == settings.stored_windows == (1, 2, 3, 4)
    trigger = m.decode_panel_trigger_settings(
        b"\x00" + struct.pack("<3B4HB4H", 2, 0x09, 0, 5, 6, 7, 8, 0xFF, 0, 0, 0, 0)
    )
    assert not trigger.table_set and trigger.windows == (5, 6, 7, 8)
    assert trigger.stored_rising_edge is None and trigger.stored_windows is None
    chip = bytes(range(8))
    label = m.decode_panel_label(
        b"\x00" + struct.pack("<2B8sHIHH", 3, 0x03, chip, 5, 77, 1, 0xBEEF)
    )
    assert label.chip_id == chip.hex() and label.has_label
    assert (label.panel_type, label.serial, label.checksum) == (5, 77, 0xBEEF)
    assert label.date == datetime.date(2000, 1, 2)
    # The checks: the length, the panel's status, the page's format.
    with pytest.raises(ProtocolError, match="20 bytes, expected 21"):
        m.decode_panel_scan_settings(scan[:-1])
    with pytest.raises(ProtocolError, match="status 2"):
        m.decode_panel_scan_settings(b"\x02" + scan[1:])
    for decode in (m.decode_panel_trigger_settings, m.decode_panel_label):
        with pytest.raises(ProtocolError, match="does not have this page"):
            decode(scan)  # page 0, as panel firmware without pages sends


def test_decode_panel_write() -> None:
    written = m.decode_panel_write(bytes([3, 6, 2, 0, 1, 0, 9]))
    assert (written.first, written.last) == (3, 6) and not written.ok
    assert written.results == (PanelWriteResult.OK, PanelWriteResult.NO_REPLY, 0, 9)
    assert written.failed == {4: PanelWriteResult.NO_REPLY, 6: 9}
    assert m.decode_panel_write(bytes([5, 5, 1, 0])).ok
    for bad in (
        bytes([1, 2, 2]),  # no results
        bytes([1, 2, 1, 0]),  # one result for two panels
        bytes([2, 1, 0, 1]),  # the range the wrong way round
        bytes([0, 0, 1, 0]),  # no panel 0
        bytes([1, 2, 1, 0, 0]),  # the count does not fit
    ):
        with pytest.raises(ProtocolError):
            m.decode_panel_write(bad)


# -- what a request requires ---------------------------------------------------

_SAMPLE_ARGUMENTS: dict[str, object] = {
    "pattern_id": 1,
    "index": 0,
    "offset": 0,
    "brightness_range": 3,
    "hz": 400,
    "name": "a.pat",
    "mv": 0,
    "values_mv": [0, 1000],
    "ain1": True,
    "ain2": False,
    "channel": 1,
    "point": 0,
    "applied_mv": 0,
    "deadband_mv": 10,
    "high": False,
    "port": 1,
    "role": 0,
    "seconds": 1,
    "address": 0x39,
    "rows": 2,
    "position": 1,
    "ma": 1000,
    "on": True,
    "mhz": 10,
    "panel_number": 1,
    "panel": 1,
    "first": 1,
    "last": 1,
    "windows": (1000, 1000, 1000, 1000),
    "rising_edge": True,
    "panel_type": 1,
    "serial": 1,
    "mode": 0,
}
_SAMPLE_OVERRIDES: dict[str, dict[str, object]] = {
    "trial_params": {"mode": 2},
    "stream_frame": {"payload": b"FR\x00\x00" + bytes(8)},
    "set_pattern_file": {"data": bytes(64)},
    "set_firmware_file": {"data": bytes(64)},
    "set_panel_bank_windows": {"mode": 1},
    "get_pattern_block": {"index": 1},
    "set_dio34_pwm": {"period_us": 1000},
}


def _builders() -> list[str]:
    import inspect

    return [
        name
        for name, fn in vars(m).items()
        if inspect.isfunction(fn)
        and fn.__module__ == m.__name__
        and not name.startswith("_")
        and inspect.signature(fn).return_annotation == "Request"
    ]


def _plain(name: str) -> m.Request:
    """The request of a builder with only the arguments it must have."""
    import inspect

    values = {**_SAMPLE_ARGUMENTS, **_SAMPLE_OVERRIDES.get(name, {})}
    arguments = {
        p.name: values[p.name]
        for p in inspect.signature(getattr(m, name)).parameters.values()
        if p.default is p.empty or p.name in _SAMPLE_OVERRIDES.get(name, {})
    }
    request = getattr(m, name)(**arguments)
    assert isinstance(request, m.Request)
    return request


def _implies(more: m.Requirement | None, less: m.Requirement) -> bool:
    """True if a controller that meets ``more`` meets ``less`` too."""
    if more is None or type(more) is not type(less):
        return False
    if isinstance(less, m.FirmwareRecord):
        assert isinstance(more, m.FirmwareRecord)
        return more.version >= less.version
    return less in more  # type: ignore[operator]


def test_there_are_builders_to_check() -> None:
    assert len(_builders()) > 80 and "get_panel_tail" in _builders()


#: The three commands in the table that no function here builds.
_NO_FUNCTION = {0xD7: Feature.PANEL_RAW, 0xDA: Feature.LED_SCAN, 0xDB: Feature.LED_SCAN}


def test_opcode_requires_is_what_the_plainest_request_requires() -> None:
    """Exactly: no bit more (a request by hand would be refused where the
    command is there) and no bit less (it would be sent where it is not)."""
    plainest: dict[Opcode, set[m.Requirement | None]] = {}
    for name in _builders():
        request = _plain(name)
        plainest.setdefault(request.opcode, set()).add(request.requires)
    expected: dict[int, m.Requirement] = dict(_NO_FUNCTION)
    for opcode, required in plainest.items():
        if None in required:
            continue
        # Two functions for one opcode: the one that requires least.
        least = [
            r
            for r in required
            if all(_implies(other, r) for other in required)  # type: ignore[arg-type]
        ]
        assert len(least) == 1, (opcode.name, required)
        expected[opcode] = least[0]
    assert dict(m.OPCODE_REQUIRES) == expected
    for opcode, requirement in expected.items():
        assert type(m.OPCODE_REQUIRES[opcode]) is type(requirement), hex(opcode)


def test_the_pwm_commands_require_both_bits() -> None:
    both = Feature.DIO34_PWM | Feature.RANGE
    assert m.OPCODE_REQUIRES[Opcode.SET_DIO34_PWM] == both
    assert m.OPCODE_REQUIRES[Opcode.GET_DIO34_PWM] == both
    assert m.get_dio34_pwm().requires == both
    only_pwm = _info(
        bytes([1, 0])
        + bytes(6)
        + bytes([4])
        + int(Feature.DIO34_PWM).to_bytes(4, "little")
    )
    assert m.lacking(bytes([0x01, int(Opcode.GET_DIO34_PWM)]), only_pwm) == both


def test_opcode_requires_covers_the_simulated_gates() -> None:
    for opcode, gate in testing._GATES.items():
        assert _implies(m.OPCODE_REQUIRES.get(opcode), gate), Opcode(opcode)


@pytest.mark.parametrize("name", _builders())
def test_a_built_request_begins_with_its_own_opcode(name: str) -> None:
    request = _plain(name)
    opcode, body = int(request.opcode), request.body
    # The envelope, written out here a second time.
    if opcode == 0x32:
        frame = bytes([0x32]) + len(body).to_bytes(2, "little") + body
    elif opcode in (0x83, 0x85, 0xE0):
        frame = bytes([opcode]) + body
    else:
        frame = bytes([len(body) + 1, opcode]) + body
        assert m._whole_frame_opcode(frame) == opcode
    assert request.frame == frame
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    assert m.lacking(request, everything, _firmware(9, 0xFF)) is None


def _info(payload: bytes) -> m.ControllerInfo:
    return m.decode_controller_info(payload)


def _firmware(version: int, flags: int = 0) -> m.FirmwareVersion:
    ctrl = testing.FakeController()
    record = m.decode_firmware_version(ctrl.feed(m.get_firmware_version().frame)[3:])
    return dataclasses.replace(record, version=version, flags=FirmwareFlag(flags))


def test_meets_follows_the_kind_of_requirement() -> None:
    old = _info(bytes([1, int(Capability.G6_MODE)]))
    new = _info(
        bytes([1, int(Capability.G6_MODE | Capability.HEALTH)])
        + bytes(6)
        + bytes([4])
        + int(Feature.MODES | Feature.RANGE).to_bytes(4, "little")
    )
    assert m.meets(None, old)
    assert not m.meets(Capability.HEALTH, old) and m.meets(Capability.HEALTH, new)
    assert not m.meets(Feature.MODES, old) and m.meets(Feature.MODES, new)
    assert m.meets(Feature.MODES | Feature.RANGE, new)
    assert not m.meets(Feature.MODES | Feature.QWIIC, new)  # both bits, or not met
    # A firmware flag and a record version need the firmware version record.
    assert not m.meets(FirmwareFlag.TELEMETRY, new)
    assert not m.meets(m.FirmwareRecord(2), new)
    assert m.meets(FirmwareFlag.TELEMETRY, new, _firmware(2, FirmwareFlag.TELEMETRY))
    assert not m.meets(FirmwareFlag.DIO34, new, _firmware(2, FirmwareFlag.TELEMETRY))
    assert m.meets(m.FirmwareRecord(2), new, _firmware(2))
    assert not m.meets(m.FirmwareRecord(2), new, _firmware(1))


def test_lacking_checks_a_request_made_by_hand_by_its_opcode() -> None:
    old = _info(bytes([1, int(Capability.G6_MODE)]))
    new = _info(
        bytes([1, int(Capability.G6_MODE)])
        + bytes(6)
        + bytes([4])
        + int(Feature.MODES).to_bytes(4, "little")
    )
    by_hand = m.Request(Opcode.GET_OPERATING_MODE)
    assert by_hand.requires is None and by_hand.frame == bytes([0x01, 0x1E])
    assert m.lacking(by_hand, old) is Feature.MODES and m.lacking(by_hand, new) is None
    assert m.lacking(bytes([0x01, 0x1E]), old) is Feature.MODES
    assert m.lacking(bytes([0x01, 0x1E]), new) is None
    # Nothing is required of these, by hand or built.
    assert m.lacking(bytes([0x01, 0x30]), old) is None
    assert m.lacking(m.all_on(), old) is None
    # The request's own requirement counts where the opcode's is less.
    assert m.lacking(m.all_on(2), old) is Feature.RANGE
    assert m.lacking(bytes([0x02, 0xFF, 2]), old) is None  # by hand: the opcode's only
    scan = m.panel_inventory_scan(PanelScan.IDENTITY)
    inventory_only = _info(
        bytes([1, 0])
        + bytes(6)
        + bytes([4])
        + int(Feature.PANEL_INVENTORY).to_bytes(4, "little")
    )
    assert m.lacking(scan, inventory_only) == scan.requires
    assert m.lacking(m.panel_inventory_scan(), inventory_only) is None
    with pytest.raises(ValueError):
        m.lacking(bytes([0x03, 0x17]), old)


def test_lacking_knows_three_commands_that_have_no_function() -> None:
    old = _info(bytes([1, int(Capability.G6_MODE)]))
    scan = _info(
        bytes([1, 0])
        + bytes(6)
        + bytes([4])
        + int(Feature.LED_SCAN).to_bytes(4, "little")
    )
    assert m.lacking(bytes([0x01, 0xDA]), old) is Feature.LED_SCAN
    assert m.lacking(bytes([0x02, 0xDB, 0]), old) is Feature.LED_SCAN
    assert m.lacking(bytes([0x01, 0xDA]), scan) is None
    assert m.lacking(bytes([0x03, 0xD7, 1, 0]), scan) is Feature.PANEL_RAW
    by_hand = m.Request(0xDA)  # type: ignore[arg-type]
    assert m.lacking(by_hand, old) is Feature.LED_SCAN


@pytest.mark.parametrize("opcode", [0x06, 0x71, 0xC0, 0xC7, 0xFE])
def test_lacking_does_not_pass_an_opcode_it_does_not_know(opcode: int) -> None:
    """None would read as "send it": an unknown command ends a display."""
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    with pytest.raises(ValueError, match="not a command this library knows"):
        m.lacking(bytes([0x01, opcode]), everything)
    with pytest.raises(ValueError, match="not a command this library knows"):
        m.lacking(m.Request(opcode), everything)  # type: ignore[arg-type]


def test_a_request_holds_its_opcode_and_arguments_not_the_envelope() -> None:
    """The envelope is made from the two, in ``framing.encode_request``."""
    rate = m.Request(Opcode.SET_REFRESH_RATE, body=bytearray([5, 0]))
    assert rate.body == bytes([5, 0]) and isinstance(rate.body, bytes)
    assert rate.frame == bytes([0x03, 0x16, 5, 0])
    stream = m.Request(Opcode.STREAM_FRAME, body=b"FR\0\0")
    assert stream.frame == bytes([0x32, 4, 0]) + b"FR\0\0"
    rename = m.Request(Opcode.SET_PATTERN_FILENAME, body=bytes([1, 0, 2, 97, 98]))
    assert rename.frame == bytes([0x83, 1, 0, 2, 97, 98])
    assert m.get_refresh_rate() == m.Request(Opcode.GET_REFRESH_RATE)


def test_a_frame_is_not_taken_for_the_arguments() -> None:
    """The second value of a request used to be the whole frame.

    Taken as the arguments it would be sent behind a second length and
    opcode: ``02 c3 00`` (diagnostics off) as ``04 c3 02 c3 00``, which a
    controller reads as diagnostics on.
    """
    with pytest.raises(TypeError):
        m.Request(Opcode.SET_DIAG_OUTPUT, bytes.fromhex("02 c3 00"))  # type: ignore[misc]
    with pytest.raises(TypeError):
        m.Request(Opcode.GET_REFRESH_RATE, b"")  # type: ignore[misc]


def test_a_request_keeps_the_bytes_it_was_made_with() -> None:
    data = bytearray(b"ab")
    header = bytes([1, 0]) + (2).to_bytes(8, "little")
    upload = m.Request(
        Opcode.SET_PATTERN_FILE, body=header, exchange=m.Exchange.BULK_WRITE, data=data
    )
    data += b"\x01\xff"  # an all-on, were it sent behind the file
    assert upload.data == b"ab"
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    assert m.lacking(upload, everything) is None


@pytest.mark.parametrize(
    ("opcode", "body"),
    [
        (Opcode.GET_REFRESH_RATE, bytes(49)),  # more than a length byte counts
        (Opcode.STREAM_FRAME, b""),
        (Opcode.STREAM_FRAME, bytes(0x10000)),
        # Opcode first: a rename whose name is shorter or longer than it says
        # (the controller would take the next command as the rest of the
        # name, or read the rest as a command: here an all-on).
        (Opcode.SET_PATTERN_FILENAME, bytes([1, 0, 3, 97, 98])),
        (Opcode.SET_PATTERN_FILENAME, bytes([1, 0, 1, 97, 1, 0xFF])),
        (Opcode.SET_PATTERN_FILENAME, bytes([1, 0, 0])),
        (Opcode.SET_PATTERN_FILENAME, b""),
        # A name of 64 characters: the controller drops the rename unanswered.
        (Opcode.SET_PATTERN_FILENAME, bytes([1, 0, 64]) + b"a" * 64),
        # The header of an upload that is cut, or too long.
        (Opcode.SET_FIRMWARE_FILE, bytes([8, 0, 0, 0])),
        (Opcode.SET_FIRMWARE_FILE, b""),
        (Opcode.SET_FIRMWARE_FILE, bytes(9)),
        (Opcode.SET_PATTERN_FILE, bytes(8)),
        (Opcode.SET_PATTERN_FILE, bytes(11)),
    ],
)
def test_a_request_no_frame_can_carry_is_not_made(opcode: Opcode, body: bytes) -> None:
    with pytest.raises(ValueError):
        m.Request(opcode, body=body)


@pytest.mark.parametrize(
    "request_",
    [
        # An upload header that is not followed by the data it names.
        m.Request(
            Opcode.SET_PATTERN_FILE,
            body=bytes([1, 0, 9, 0, 0, 0, 0, 0, 0, 0]),
            exchange=m.Exchange.BULK_WRITE,
            data=bytes(8),
        ),
        m.Request(
            Opcode.SET_PATTERN_FILE,
            body=bytes([1, 0, 8, 0, 0, 0, 0, 0, 0, 0]),
            data=bytes(8),  # carried as a command: the data would not be sent
        ),
        # The request of a download carried as a command, and the other way.
        m.Request(Opcode.GET_SD_ARCHIVE),
        m.Request(Opcode.GET_REFRESH_RATE, exchange=m.Exchange.BULK_READ),
        m.Request(
            Opcode.SET_PATTERN_FILENAME,
            body=bytes([1, 0, 1, 97]),
            exchange=m.Exchange.BULK_READ,
        ),
        # An upload of nothing.
        m.Request(
            Opcode.SET_FIRMWARE_FILE, body=bytes(8), exchange=m.Exchange.BULK_WRITE
        ),
    ],
)
def test_lacking_refuses_a_request_that_is_not_carried_as_its_command_is(
    request_: m.Request,
) -> None:
    """A program with its own link has no other check of a request by hand."""
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    with pytest.raises(ValueError):
        m.lacking(request_, everything, _firmware(9, 0xFF))


@pytest.mark.parametrize(
    "frame",
    [
        b"",
        bytes([0x01]),  # cut
        # A length of 0: the controller reads the all-on that follows.
        bytes([0x00, 0x01, 0xFF]),
        # Two commands: a read, then an all-on.
        bytes([0x01, 0x17, 0x01, 0xFF]),
        bytes([0x02, 0x17]),  # too short
        bytes([0x32, 4, 0, 1, 2, 3]),
        bytes([0xFF, 0x01, 0xFF]),  # 0xFF first
    ],
)
def test_lacking_refuses_bytes_that_are_not_one_whole_request(frame: bytes) -> None:
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    with pytest.raises(ValueError):
        m.lacking(frame, everything, _firmware(9, 0xFF))


@pytest.mark.parametrize("opcode", [0x32, 0x85, 0xE0])
def test_bytes_with_a_length_byte_cannot_carry_these_three(opcode: int) -> None:
    """The controller answers "unknown command" and shows the error glyph."""
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    with pytest.raises(ValueError, match="has its own framing"):
        m.raw_request_opcode(bytes([0x01, opcode]))
    with pytest.raises(ValueError, match="has its own framing"):
        m.lacking(bytes([0x01, opcode]), everything)


def test_lacking_takes_a_rename_in_both_framings() -> None:
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    longest = m.set_pattern_filename(1, "a" * 59 + ".pat")  # 63 characters
    assert longest.frame[3] == 63 and m.lacking(longest, everything) is None
    behind_a_length = bytes([0x06, 0x83, 1, 0, 2, 97, 98])
    assert m.lacking(behind_a_length, everything) is None
    by_hand = m.Request(Opcode.SET_PATTERN_FILENAME, body=behind_a_length[2:])
    assert m.lacking(by_hand, everything) is None
    assert by_hand.frame == behind_a_length[1:]  # sent with the opcode first


def test_lacking_takes_a_download_as_a_request_only() -> None:
    """Bytes are what a link with one reply per request carries."""
    everything = _info(bytes([1, 0xFF]) + bytes(6) + bytes([4, 0xFF, 0xFF, 0xFF, 0xFF]))
    for request in (m.get_sd_archive(), m.get_pattern_file(1)):
        assert m.lacking(request, everything) is None
        with pytest.raises(ValueError, match="file download"):
            m.lacking(request.frame, everything)
    rename = m.set_pattern_filename(1, "a.pat")
    assert m.lacking(rename, everything) is None
    with pytest.raises(ValueError, match="not a length"):
        m.lacking(rename.frame, everything)


def test_lacking_names_both_kinds_a_short_span_calibration_needs() -> None:
    """The opcode needs the calibration capability, this form a feature too."""
    commit = m.commit_analog_cal(1, method=AnalogCalMethod.AO_METER)
    assert commit.requires is Feature.AI_CAL_SHORT_SPAN
    short = int(Feature.AI_CAL_SHORT_SPAN).to_bytes(4, "little")

    def info(capabilities: Capability, features: bytes) -> m.ControllerInfo:
        return _info(bytes([1, int(capabilities)]) + bytes(6) + bytes([4]) + features)

    assert m.lacking(commit, info(Capability.G6_MODE, short)) is Capability.AI_CAL
    assert (
        m.lacking(commit, info(Capability.AI_CAL, bytes(4)))
        is Feature.AI_CAL_SHORT_SPAN
    )
    assert m.lacking(commit, info(Capability.AI_CAL, short)) is None
    assert m.lacking(m.commit_analog_cal(1), info(Capability.AI_CAL, bytes(4))) is None


# -- records: versions, codes and the bytes as they came ----------------------


def test_decode_sd_info_refuses_another_version() -> None:
    payload = bytearray(30)
    payload[0] = m.SD_INFO_VERSION
    assert m.decode_sd_info(bytes(payload)).raw == bytes(payload)
    payload[0] = 2
    with pytest.raises(ProtocolError, match="SD info record version 2"):
        m.decode_sd_info(bytes(payload))


@pytest.mark.parametrize("code", [0, 3, 16])
def test_decode_pattern_info_refuses_an_unknown_levels_code(code: int) -> None:
    payload = struct.pack("<HBBBBBIBB", 6, code, 2, 10, 0, 0, 100, 4, 0)
    with pytest.raises(ProtocolError, match=f"levels code {code}"):
        m.decode_pattern_info(payload)


@pytest.mark.parametrize(("code", "gray"), [(1, GrayLevel.GS2), (2, GrayLevel.GS16)])
def test_decode_pattern_info_levels(code: int, gray: GrayLevel) -> None:
    payload = struct.pack("<HBBBBBIBB", 6, code, 2, 10, 0, 0, 100, 4, 0)
    info = m.decode_pattern_info(payload)
    assert info.gray_level is gray and info.raw == payload


def test_records_keep_their_bytes_and_do_not_compare_them() -> None:
    """A tool can show a version byte or a flag byte the record has no field for."""
    ctrl = testing.FakeController()

    def payload(request: m.Request) -> bytes:
        return ctrl.feed(request.frame)[3:]

    for request, decode in [
        (m.get_controller_info(), m.decode_controller_info),
        (m.get_analog_in(), m.decode_analog_in),
        (m.get_dio34(), m.decode_dio34),
        (m.get_sd_info(), m.decode_sd_info),
        (m.get_health(), m.decode_health),
        (m.get_firmware_version(), m.decode_firmware_version),
    ]:
        data = payload(request)
        record = decode(data)
        assert record.raw == data and data, request.opcode.name
    # The bytes are not compared: two replies that read the same are equal.
    short = m.decode_controller_info(bytes([1, 0xE3]) + bytes(6) + bytes([1, 3]))
    long = m.decode_controller_info(bytes([1, 0xE3]) + bytes(6) + bytes([1, 3, 9]))
    assert short == long and short.raw != long.raw
    assert "raw" not in repr(short)


def test_operating_modes_table_is_what_the_simulated_controller_sets() -> None:
    ctrl = testing.FakeController()
    assert set(m.OPERATING_MODES) == set(OperatingMode)
    for mode, row in m.OPERATING_MODES.items():
        reply = ctrl.feed(m.set_operating_mode(mode).frame)
        status = m.decode_operating_mode(reply[3:])
        assert status.mode is mode
        assert row == m.OperatingModeSettings(
            status.panel_display_mode,
            status.refresh_rate,
            status.tick_source,
            status.dark_on_error,
        )


# -- every decoder, any reply -------------------------------------------------


def _decoders() -> list[Callable[[bytes], object]]:
    found = [
        fn
        for name, fn in sorted(vars(m).items())
        if name.startswith("decode_") and inspect.isfunction(fn)
    ]
    return [*found, telemetry.decode_telemetry_block]


def _simulated_replies(ctrl: testing.FakeController) -> dict[str, bytes]:
    """The payload of every read without arguments that ``ctrl`` answers."""
    replies = {}
    for name, build in sorted(vars(m).items()):
        if not name.startswith("get_") or not inspect.isfunction(build):
            continue
        parameters = inspect.signature(build).parameters.values()
        if any(p.default is p.empty for p in parameters):
            continue
        request = build()
        if request.exchange is not m.Exchange.COMMAND:
            continue
        reply = ctrl.feed(request.frame)
        if len(reply) >= 3 and reply[1] == 0 and reply[0] == len(reply) - 1:
            replies[name] = bytes(reply[3:])
    return replies


def _shared_replies() -> list[bytes]:
    """The reply payloads of the vectors shared with the JavaScript tools."""
    path = Path(__file__).parent / "data" / "wire_vectors.json"
    vectors = json.loads(path.read_text())
    return [
        bytes.fromhex(exchange["reply"])[3:]
        for group in vectors["groups"]
        for exchange in group["exchanges"]
    ]


def test_a_decoder_raises_protocol_error_and_nothing_else() -> None:
    """Whatever bytes a decoder is given, it reads them or raises ProtocolError.

    A program that reads replies with these decoders (the lab's bring-up test)
    relies on it: any other exception would be a fault of the library, not of
    the reply. The bytes are replies of two simulated controllers (the default
    one, and one with every capability, flag and feature) and of the vectors
    shared with the JavaScript tools, cut at every length, with a byte changed
    and with bytes added, given to every decoder (also to the ones they are
    not for), and runs of zeros, of 0xFF and of random bytes.

    This is about the kind of exception only: what a decoder reads from a
    reply is checked by the tests of each decoder.
    """
    everything = testing.FakeController(
        capabilities=~Capability(0),
        firmware_flags=~FirmwareFlag(0),
        features=~Feature(0),
    )
    simulated = _simulated_replies(everything)
    # The reads this test is known to cover; one that stops being answered
    # (a gate that moved, a renamed request) must not go unnoticed.
    assert set(simulated) >= {
        "get_active_rows",
        "get_analog_cal",
        "get_analog_in",
        "get_analog_in_config",
        "get_analog_in_raw",
        "get_analog_samples",
        "get_ao_voltage",
        "get_controller_info",
        "get_crash_report",
        "get_digital_out",
        "get_dio34",
        "get_dio34_pwm",
        "get_dio_role",
        "get_firmware_version",
        "get_frame_position",
        "get_health",
        "get_i2c_scan",
        "get_metronome",
        "get_operating_mode",
        "get_panel_identity",
        "get_panel_inventory",
        "get_panel_reply_stats",
        "get_panel_tail",
        "get_power_input",
        "get_sd_info",
        "get_telemetry_block",
    }
    shared = _shared_replies()
    assert len(shared) >= 30
    replies = [
        *simulated.values(),
        *_simulated_replies(testing.FakeController()).values(),
        *shared,
        # No simulated controller answers this one without an upload.
        b"G6PANEL\0" + b"v1.4.2".ljust(16, b"\0") + bytes(8),
    ]
    rng = random.Random(391)
    cases = set()
    for payload in replies:
        cases.update(payload[:n] for n in range(len(payload) + 1))
        cases.update({payload + b"\0", payload + b"\xff" * 7})
        for _ in range(40 if payload else 0):
            changed = bytearray(payload)
            changed[rng.randrange(len(changed))] = rng.choice(
                [0, 1, 2, 3, 0x7F, 0x80, 0xFF, rng.randrange(256)]
            )
            cases.add(bytes(changed))
    for n in range(140):
        cases.update({bytes(n), b"\xff" * n, rng.randbytes(n)})
    decoders = _decoders()
    assert len(decoders) >= 44
    # Some simulated replies hold a time, so the cases differ a little from
    # run to run: a failure names its bytes.
    ordered = sorted(cases)
    failed = {}
    for decode in decoders:
        for case in ordered:
            try:
                decode(case)
            except ProtocolError:
                pass
            except Exception as exc:
                failed.setdefault(decode.__name__, f"{exc!r} for {case.hex()}")
    assert not failed
