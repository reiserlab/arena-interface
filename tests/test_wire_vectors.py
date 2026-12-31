"""The library against the command and reply bytes of the lab's JavaScript tools.

``tests/data/wire_vectors.json`` holds requests as the JavaScript wire modules
of webDisplayTools encode them, and replies of its simulated controllers with
what the JavaScript decoders read from them (see ``tests/data/README.md``).
The Python library must build the same request bytes and read the same values
from the same reply bytes: the two are the lab's interfaces to one firmware.

The file was made before the command frame: its requests and replies are in
the envelope the JavaScript tools still send (a length byte first). What the
envelope carries is the same in a frame (the opcode and the arguments; the
status and the payload), and that is what is compared here. One command has
other arguments in the frame: the block read, whose length is two bytes.

Every request and every decoder of the file is either checked here or named
in ``REQUESTS_NOT_COVERED`` / ``DECODERS_NOT_COVERED`` with the reason, so a
vector added to the file cannot go unnoticed.
"""

from __future__ import annotations

import json
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest

from arena_interface import CommandError
from arena_interface import messages as m
from arena_interface.frame import Response
from arena_interface.protocol import (
    RANGE_MAX,
    AoMode,
    ArenaState,
    Capability,
    Dio34Mode,
    DioRole,
    Feature,
    FirmwareFlag,
    GrayLevel,
    OperatingMode,
    PanelDisplayMode,
    PanelInventoryFlag,
    PanelScan,
    PanelStatus,
    PdState,
    RowsSource,
    TrialMode,
    panel_block_size,
    stream_frame_size,
)

VECTORS = json.loads((Path(__file__).parent / "data" / "wire_vectors.json").read_text())

Js = Any  # what the JavaScript decoder returned, as JSON


def _bytes(text: str) -> bytes:
    return bytes.fromhex(text)


def _command(text: str) -> bytes:
    """The opcode and the arguments of a request of the file.

    The file has a length byte first; a stream frame is ``32``, a length of
    two bytes, then the frame.
    """
    data = _bytes(text)
    if data[0] == 0x32:
        assert int.from_bytes(data[1:3], "little") == len(data) - 3
        return data[:1] + data[3:]
    assert data[0] == len(data) - 1
    return data[1:]


def _response(exchange: dict[str, Any]) -> Response:
    """The reply of an exchange: the file has length, status, opcode, payload."""
    reply = _bytes(exchange["reply"])
    assert reply[0] == len(reply) - 1  # one whole reply, no more
    assert reply[2] == _command(exchange["request"])[0]  # the echo
    return Response(reply[1], reply[2], reply[3:], 1)


# -- requests -----------------------------------------------------------------

REQUESTS: dict[str, Callable[[], m.Request]] = {
    "controller_info": m.get_controller_info,
    "firmware_version": m.get_firmware_version,
    "health": m.get_health,
    "operating_mode": m.get_operating_mode,
    "set_operating_mode_0": lambda: m.set_operating_mode(OperatingMode.STANDARD),
    "set_operating_mode_1": lambda: m.set_operating_mode(OperatingMode.TWO_PHOTON),
    "set_refresh_rate_200": lambda: m.set_refresh_rate(200),
    "file_count": m.get_file_count,
    "pattern_filename_3": lambda: m.get_pattern_filename(3),
    "pattern_info_3": lambda: m.get_pattern_info(3),
    "all_on_2": lambda: m.all_on(2),
    "all_off": m.all_off,
    "stop": m.stop_display,
    "trial_play": lambda: m.trial_params(
        TrialMode.OPEN_LOOP, 8, frame_rate=20, duration=4.0
    ),
    "trial_back": lambda: m.trial_params(
        TrialMode.OPEN_LOOP,
        300,
        frame_rate=-100,
        initial_frame=7,
        gain=-3,
        duration=2.5,
    ),
    "frame_position": m.get_frame_position,
    # One GS16 frame for 20 panels, byte i = i mod 256, as the helper makes it.
    "stream_frame": lambda: m.stream_frame(
        bytes(i & 0xFF for i in range(stream_frame_size(20, GrayLevel.GS16)))
    ),
    "set_ao_0": lambda: m.set_ao_voltage(0),
    "set_ao_5000": lambda: m.set_ao_voltage(5000),
    "get_ao": m.get_ao_voltage,
    "set_ao_mode_0": lambda: m.set_ao_mode(AoMode.PROGRAMMABLE),
    "set_ao_mode_1": lambda: m.set_ao_mode(AoMode.FRAME_NUMBER),
    "get_analog_in": m.get_analog_in,
    "i2c_scan": m.get_i2c_scan,
    "analog_samples_latest": m.get_analog_samples,
    "analog_samples_1": lambda: m.get_analog_samples(count=1),
    "analog_samples_at": lambda: m.get_analog_samples(70000, 5),
    "get_analog_cal": m.get_analog_cal,
    "digital_out_4_low": lambda: m.set_digital_out(4, False),
    "dio34_inputs": lambda: m.set_dio34(Dio34Mode.INPUTS),
    "dio34_outputs": lambda: m.set_dio34(Dio34Mode.OUTPUTS),
    "get_dio34": m.get_dio34,
    "get_dio34_pwm": m.get_dio34_pwm,
    "pwm_duty_3_250": lambda: m.set_dio34_pwm(3, 250),
    "pwm_4_500_100ms": lambda: m.set_dio34_pwm(4, 500, 100_000),
    "digital_out_1_high": lambda: m.set_digital_out(1, True),
    "dio_role_1_in": lambda: m.set_dio_role(1, DioRole.IN_TRIGGER),
    "dio_role_2_out": lambda: m.set_dio_role(2, DioRole.OUT_PROGRAMMABLE),
    "get_dio_role": m.get_dio_role,
    "get_crash_report": m.get_crash_report,
    "get_sd_info": m.get_sd_info,
    "active_rows": m.get_active_rows,
    "metronome": m.get_metronome,
    "power_input": m.get_power_input,
    "panel_inventory": m.get_panel_inventory,
    "panel_inventory_32": lambda: m.get_panel_inventory(32),
    "panel_reply_stats": m.get_panel_reply_stats,
    "panel_tail": m.get_panel_tail,
    "identity_sweep": lambda: m.panel_inventory_scan(PanelScan.IDENTITY),
    "identity_summary": m.get_panel_identity,
    "identity_5": lambda: m.get_panel_identity(5),
}

#: Requests of the file the library does not build as the file has them, with
#: the reason.
REQUESTS_NOT_COVERED: dict[str, str] = {
    "pattern_block": "the length of a block is two bytes in the command frame",
    "pattern_block_whole": "the length of a block is two bytes in the command frame",
}


@pytest.mark.parametrize("name", sorted(REQUESTS))
def test_request_bytes_match_the_javascript_encoder(name: str) -> None:
    assert REQUESTS[name]().command == _command(VECTORS["requests"][name])


def test_every_request_of_the_file_is_accounted_for() -> None:
    assert set(REQUESTS) | set(REQUESTS_NOT_COVERED) == set(VECTORS["requests"])
    assert not set(REQUESTS) & set(REQUESTS_NOT_COVERED)


# -- replies ------------------------------------------------------------------


def _controller_info(payload: bytes, js: Js) -> None:
    info = m.decode_controller_info(payload)
    assert info.protocol_version == js["version"]
    assert int(info.capabilities) == js["capability"]
    assert Capability.HEALTH in info.capabilities
    assert info.mac == js["mac"]
    assert int(info.features) == js["featureBits"]
    assert Feature.MODES in info.features and Feature.RANGE in info.features


def _firmware_version(payload: bytes, js: Js) -> None:
    fw = m.decode_firmware_version(payload)
    assert (fw.rows, fw.cols) == (js["rows"], js["cols"])
    assert int(fw.flags) == js["flags"]
    assert (FirmwareFlag.TELEMETRY in fw.flags) == js["telemetry"]
    assert (FirmwareFlag.SD_FAST_PATH in fw.flags) == js["sdFastPath"]
    assert (FirmwareFlag.CRASH_REPORT in fw.flags) == js["crashReport"]
    assert (FirmwareFlag.DIO34 in fw.flags) == js["dio34"]
    assert fw.version == js["ver"]
    assert (fw.version >= 2) == js["rowsSetting"]
    assert (fw.git_sha, fw.build_date, fw.branch) == (
        js["sha"],
        js["date"],
        js["branch"],
    )


def _health(payload: bytes, js: Js) -> None:
    h = m.decode_health(payload)
    assert h.version == js["ver"]
    assert (h.sd_mounted, h.pattern_open, h.display_active, h.breadcrumb_valid) == (
        js["sdMounted"],
        js["patternOpen"],
        js["displayActive"],
        js["breadcrumbValid"],
    )
    assert h.uptime_ms == js["uptimeMs"]
    assert (h.loop_count, h.frames_sent) == (js["loopCount"], js["framesSent"])
    assert h.state == ArenaState(js["state"])
    assert h.reset_cause == js["resetCause"]
    load, js_load = h.load, js["load"]
    assert load is not None
    assert (load.busy_permille, load.busy_permille_max, load.isr_permille) == (
        js_load["busyPermille"],
        js_load["busyPermilleMax"],
        js_load["isrPermille"],
    )
    assert {
        "input": load.input_permille,
        "commands": load.commands_permille,
        "display": load.display_permille,
        "background": load.background_permille,
        "output": load.output_permille,
    } == js_load["sectionPermille"]
    assert load.loops_per_s == js_load["loopsPerS"]
    assert (load.window_ms, load.windows, load.windows_dropped) == (
        js_load["windowMs"],
        js_load["windows"],
        js_load["windowsDropped"],
    )


def _active_rows(payload: bytes, js: Js) -> None:
    rows = m.decode_active_rows(payload)
    assert (rows.rows, rows.build_rows, rows.cols) == (
        js["rows"],
        js["buildRows"],
        js["cols"],
    )
    assert (int(rows.source), rows.stored) == (js["source"], js["stored"])
    assert RowsSource(rows.source).name.lower() == js["sourceName"]


def _analog_samples(payload: bytes, js: Js) -> None:
    got = m.decode_analog_samples(payload)
    assert js["version"] == m.ANALOG_SAMPLES_VERSION
    assert (got.calibrated1, got.calibrated2, got.supply_present) == (
        js["ai1Calibrated"],
        js["ai2Calibrated"],
        js["supplyPresent"],
    )
    assert (got.next, got.first, len(got.samples)) == (
        js["next"],
        js["first"],
        js["count"],
    )
    for mine, theirs in zip(got.samples, js["samples"], strict=True):
        assert (mine.ain1_mv, mine.ain2_mv, mine.supply_ma) == (
            theirs["ai1Mv"],
            theirs["ai2Mv"],
            theirs["supplyMa"],
        )
        assert (mine.ain1_held, mine.ain2_held, mine.supply_held) == (
            theirs["ai1Held"],
            theirs["ai2Held"],
            theirs["supplyHeld"],
        )
        assert (mine.ain1_at_end, mine.ain2_at_end) == (
            theirs["ai1AtEnd"],
            theirs["ai2AtEnd"],
        )


def _i2c_scan(payload: bytes, js: Js) -> None:
    assert js["ok"] and not js["noJack"]
    assert list(m.decode_i2c_scan(payload)) == js["addresses"]


def _analog_cal(payload: bytes, js: Js) -> None:
    cal = m.decode_analog_cal(payload)
    assert js["version"] == m.ANALOG_CAL_VERSION
    assert (cal.adc_bits, cal.source) == (js["adcBits"], js["source"])
    assert (cal.sd_copy_written, cal.one_good_copy) == (
        js["sdCopyWritten"],
        js["oneGoodCopy"],
    )
    # The JavaScript decoder does not name flags bit 6 (repeat channel 2).
    assert cal.ch2_repeat == bool(js["flags"] & 0x40)
    for mine, theirs in zip(cal.channels, js["channels"], strict=True):
        assert (mine.valid, mine.method) == (theirs["valid"], theirs["method"])
        assert (mine.raw_a, mine.mv_a) == (theirs["rawA"], theirs["mvA"])
        assert (mine.raw_b, mine.mv_b) == (theirs["rawB"], theirs["mvB"])
        assert (mine.deadband_mv, mine.unix_time) == (
            theirs["deadbandMv"],
            theirs["unixTime"],
        )
        assert (mine.held_a, mine.held_b) == (theirs["heldA"], theirs["heldB"])


def _dio34(payload: bytes, js: Js) -> None:
    got = m.decode_dio34(payload)
    assert (got.present, got.recording) == (js["present"], js["recording"])
    assert (int(got.mode), got.mode.name.lower()) == (js["modeCode"], js["mode"])
    assert int(got.edges3) | int(got.edges4) << 2 == js["edges"]
    assert (got.edges3.name.lower(), got.edges4.name.lower()) == (
        js["edge3"],
        js["edge4"],
    )
    assert (got.high3, got.high4) == (bool(js["level3"]), bool(js["level4"]))
    assert got.overflow_episodes == js["overflowEpisodes"]


def _dio34_pwm(payload: bytes, js: Js) -> None:
    got = m.decode_dio34_pwm(payload)
    assert js["ver"] == m.DIO34_PWM_VERSION
    assert (got.present, got.outputs, got.running, got.timed_out) == (
        js["present"],
        js["outputs"],
        js["running"],
        js["timedOut"],
    )
    assert (got.duty3, got.duty4, got.period_us, got.periods) == (
        js["duty3"],
        js["duty4"],
        js["periodUs"],
        js["periods"],
    )
    assert (got.timeout_s, got.timeouts) == (js["timeoutS"], js["timeouts"])


def _metronome(payload: bytes, js: Js) -> None:
    met = m.decode_metronome(payload)
    assert js["version"] == m.METRONOME_RECORD_VERSION
    assert (met.sending, met.supply_sampled, met.analog_paused) == (
        js["sending"],
        js["supplySampled"],
        js["analogPaused"],
    )
    assert (met.metronome_hz, met.ticks_per_frame, met.pairs_per_frame) == (
        js["metronomeHz"],
        js["ticksPerFrame"],
        js["pairsPerFrame"],
    )
    assert (met.lost_ticks, met.ticks, met.frames) == (
        js["lostTicks"],
        js["ticks"],
        js["frames"],
    )
    assert (met.late_slots, met.skipped_slots, met.skipped_frames) == (
        js["lateSlots"],
        js["skippedSlots"],
        js["skippedFrames"],
    )
    assert (met.conversions, met.conversions_skipped, met.conversions_missed) == (
        js["conversions"],
        js["conversionsSkipped"],
        js["conversionsMissed"],
    )
    assert (met.samples, met.samples_held) == (js["samples"], js["samplesHeld"])
    assert (met.tick_isr_max_us, met.frame_send_us) == (
        js["tickIsrMaxUs"],
        js["frameSendUs"],
    )


def _power_input(payload: bytes, js: Js) -> None:
    power = m.decode_power_input(payload)
    assert js["version"] == m.POWER_INPUT_RECORD_VERSION
    assert (power.chip, power.power_good, power.current_fresh) == (
        js["chip"],
        js["powerGood"],
        js["currentFresh"],
    )
    assert (power.vbus_ok, power.contract, power.pd_on) == (
        js["vbusOk"],
        js["contract"],
        js["pdOn"],
    )
    assert int(power.pd_state) == js["pdState"]
    assert (power.supply_ma, power.contract_mv, power.contract_ma) == (
        js["supplyMa"],
        js["contractMv"],
        js["contractMa"],
    )
    assert (power.hard_resets, power.power_good_drops) == (
        js["hardResets"],
        js["powerGoodDrops"],
    )
    assert [s.raw for s in power.sources] == js["sources"]


def _operating_mode(payload: bytes, js: Js) -> None:
    mode = m.decode_operating_mode(payload)
    assert mode.mode == (None if js["custom"] else OperatingMode(js["mode"]))
    assert mode.selected == OperatingMode(js["selected"])
    assert mode.panel_display_mode == PanelDisplayMode(js["panelDisplay"])
    assert (mode.refresh_rate, mode.tick_source) == (js["refreshHz"], js["tickSource"])
    assert (mode.running, mode.dark_on_error) == (js["running"], js["darkOnError"])
    assert (mode.metronome_hz, mode.ticks_per_frame, mode.pairs_per_frame) == (
        js["metronomeHz"],
        js["ticksPerFrame"],
        js["pairsPerFrame"],
    )
    assert (mode.all_on_range, mode.range_max, mode.board_id) == (
        js["allOnRange"],
        js["rangeMax"],
        js["boardId"],
    )


def _frame_position(payload: bytes, js: Js) -> None:
    pos = m.decode_frame_position(payload)
    assert (pos.index, pos.frame_count) == (js["index"], js["frameCount"])


def _file_count(payload: bytes, js: Js) -> None:
    assert m.decode_u16(payload) == js


def _pattern_filename(payload: bytes, js: Js) -> None:
    assert m.decode_pattern_filename(payload) == js


def _pattern_info(payload: bytes, js: Js) -> None:
    info = m.decode_pattern_info(payload)
    assert info.frame_count == js["frameCount"]
    assert info.gray_level == (GrayLevel.GS16 if js["gsVal"] == 2 else GrayLevel.GS2)
    assert (info.rows, info.cols) == (js["rows"], js["cols"])
    assert (info.arena_id, info.observer_id) == (js["arenaId"], js["observerId"])
    assert info.file_size == js["fileSize"]
    # The JavaScript decoder still calls the stored byte "dutyCycle".
    assert info.stored_byte == js["dutyCycle"]


def _pattern_info_flags(payload: bytes, js: Js) -> None:
    info = m.decode_pattern_info(payload)
    assert (info.stored_byte, info.old_file) == (js["storedByte"], js["oldFile"])


def _ao_voltage(payload: bytes, js: Js) -> None:
    assert m.decode_u16(payload) == js
    status = m.decode_ao_status(payload)
    assert status.mv == js and not status.powered_down


def _analog_in(payload: bytes, js: Js) -> None:
    ain = m.decode_analog_in(payload)
    assert (ain.ain1_mv, ain.ain2_mv) == (js["ain1Mv"], js["ain2Mv"])
    assert (ain.calibrated1, ain.calibrated2, ain.bits12) == (
        js["cal1"],
        js["cal2"],
        js["bits12"],
    )
    assert (ain.at_end1, ain.at_end2) == (js["over1"], js["over2"])


def _dio_role(payload: bytes, js: Js) -> None:
    ports = m.decode_dio_role(payload)
    assert [(int(p.role), int(p.high)) for p in ports] == [
        (port["roleCode"], port["level"]) for port in js
    ]


def _crash_report(payload: bytes, js: Js) -> None:
    report = m.decode_crash_report(payload)
    assert report.length == js["len"]
    assert (report.ipsr, report.cfsr, report.hfsr) == (
        js["ipsr"],
        js["cfsr"],
        js["hfsr"],
    )
    assert (report.mmfar, report.bfar) == (js["mmfar"], js["bfar"])
    assert (report.crc, report.present) == (js["crc"], js["present"])
    # The JavaScript names the number whatever the record's length word says.
    assert m.crash_fault_name(report.ipsr) == js["faultName"]
    assert (report.return_address, report.xpsr) == (js["retAddr"], js["xpsr"])
    assert report.raw.hex() == js["rawHex"]


def _sd_info(payload: bytes, js: Js) -> None:
    sd = m.decode_sd_info(payload)
    assert (sd.mounted, sd.cid_valid, sd.csd_valid) == (
        js["mounted"],
        js["cidValid"],
        js["csdValid"],
    )
    assert (sd.card_type, sd.fat_type) == (js["cardType"], js["fatType"])
    assert (sd.sectors, sd.bytes_per_cluster) == (js["sectors"], js["bytesPerCluster"])
    assert sd.cid.hex() == js["cidHex"]
    assert (sd.manufacturer_id, sd.product_name) == (js["mid"], js["pnm"])
    assert sd.serial_number == js["psn"]
    assert (sd.legacy_seek, sd.no_same_index_skip, sd.legacy_seek_applied) == (
        js["legacySeek"],
        js["noSameIndexSkip"],
        js["legacySeekApplied"],
    )


def _panel_inventory(payload: bytes, js: Js) -> None:
    inv = m.decode_panel_inventory(payload)
    assert (inv.panel_count, int(inv.flags), inv.first) == (
        js["panelCount"],
        js["flags"],
        js["first"],
    )
    assert [f.name for f in PanelInventoryFlag if f in inv.flags] == js["flagNames"]
    assert (inv.reference_crc32, inv.fingerprint_length) == (
        js["refCrc32"],
        js["fpLen"],
    )
    assert (inv.age_ms, inv.scan_id) == (js["ageMs"], js["scanId"])
    assert [(e.panel, int(e.status), e.crc32) for e in inv.entries] == [
        (e["panel"], e["status"], e["crc32"]) for e in js["entries"]
    ]
    assert [PanelStatus(e.status).name.lower() for e in inv.entries] == [
        e["statusName"] for e in js["entries"]
    ]
    assert inv.absent == tuple(e["panel"] for e in js["entries"] if e["status"] == 1)


def _panel_reply_stats(payload: bytes, js: Js) -> None:
    st = m.decode_panel_reply_stats(payload)
    assert (st.check_on, st.panels) == (js["checkOn"], js["panels"])
    assert (st.checked, st.match, st.empty, st.no_reply, st.mismatch) == (
        js["checked"],
        js["match"],
        js["empty"],
        js["none"],
        js["mismatch"],
    )
    assert (st.psram_empty, st.psram_no_reply, st.psram_mismatch) == (
        js["psramEmpty"],
        js["psramNone"],
        js["psramMismatch"],
    )
    assert (st.absent, st.unchecked) == (js["absent"], js["unchecked"])
    assert list(st.shift) == js["shift"]
    assert (st.last_bad_panel, st.last_bad_class) == (
        js["lastBadPanel"],
        js["lastBadClass"],
    )
    assert st.last_bad_received.hex(" ") == js["lastBadRawHex"]
    assert st.last_bad_expected.hex(" ") == js["lastBadExpHex"]
    assert st.last_bad_ms == js["lastBadMs"]
    # The library keeps a count for every panel of the build; the page keeps
    # those of the active rows.
    assert len(st.bad_per_panel) == js["panelsMax"]
    assert list(st.bad_per_panel[: js["panels"]]) == js["badPerPanel"]


def _panel_tail(payload: bytes, js: Js) -> None:
    table = m.decode_panel_tail(payload)
    assert (table.check_on, table.logging) == (js["checkOn"], js["logging"])
    assert (table.temperature_period, table.panels) == (js["tempPeriod"], js["panels"])
    assert len(table.rows) == js["panelsMax"]
    assert [
        (
            r.panel,
            r.temperature_c,
            None if r.flags is None else int(r.flags),
            r.temperature_age_s,
        )
        for r in table.rows
    ] == [(r["panel"], r["tempC"], r["flags"], r["tempAgeS"]) for r in js["rows"]]


def _identity_summary(payload: bytes, js: Js) -> None:
    s = m.decode_panel_identity_summary(payload)
    assert (s.completed, s.running) == (js["completed"], js["running"])
    assert (s.panel_count, s.panels_read) == (js["panelCount"], js["panelsRead"])
    assert (s.sweep_id, s.panel_in_progress, s.age_ms) == (
        js["sweepId"],
        js["panelInProgress"],
        js["ageMs"],
    )


def _panel_identity(payload: bytes, js: Js) -> None:
    ident = m.decode_panel_identity(payload)
    assert (ident.asked, ident.wrong_format, ident.panel_status, ident.stale) == (
        js["asked"],
        js["wrongFormat"],
        js["panelStatus"],
        js["stale"],
    )
    assert ident.sweep_id == js["sweepId"]
    assert ident.read == (js["state"] & 7 == 7)
    scan, js_scan = ident.scan, js["scan"]
    assert (scan is None) == (js_scan is None)
    if scan is not None:
        assert (scan.applied, scan.active_equals_stored, scan.store_failed) == (
            js_scan["applied"],
            js_scan["activeEqualsStored"],
            js_scan["storeFailed"],
        )
        assert scan.active_is_build_default == js_scan["activeIsBuildDefault"]
        assert scan.active_mode == js_scan["activeMode"]
        assert list(scan.active_windows) == js_scan["activeWindows"]
        assert scan.stored_mode == js_scan["storedMode"]
        assert _list(scan.stored_windows) == js_scan["storedWindows"]
    trig, js_trig = ident.trigger, js["trig"]
    assert (trig is None) == (js_trig is None)
    if trig is not None:
        assert (trig.applied, trig.table_set, trig.rising_edge) == (
            js_trig["applied"],
            js_trig["tableSet"],
            js_trig["risingEdge"],
        )
        assert (trig.active_equals_stored, trig.store_failed) == (
            js_trig["activeEqualsStored"],
            js_trig["storeFailed"],
        )
        assert list(trig.windows) == js_trig["windows"]
        assert trig.stored_rising_edge == js_trig["storedRisingEdge"]
        assert _list(trig.stored_windows) == js_trig["storedWindows"]
    label, js_id = ident.label, js["id"]
    assert (label is None) == (js_id is None)
    if label is not None:
        assert (label.chip_id, label.has_label) == (js_id["chipId"], js_id["hasLabel"])
        assert (label.panel_type, label.serial) == (js_id["type"], js_id["serial"])
        assert (None if label.date is None else label.date.isoformat()) == js_id[
            "dateIso"
        ]
        assert label.checksum == js_id["checksum"]


def _pattern_block(payload: bytes, js: Js) -> None:
    block = m.decode_pattern_block(payload)
    assert (block.file_size, block.offset) == (js["fileSize"], js["offset"])
    assert (block.generation, block.index) == (js["generation"], js["index"])
    assert list(block.data) == js["data"]


def _list(windows: tuple[int, ...] | None) -> list[int] | None:
    return None if windows is None else list(windows)


DECODERS: dict[str, Callable[[bytes, Js], None]] = {
    "ArenaWireG6.decodeControllerInfo": _controller_info,
    "ArenaWireG6.decodeFirmwareVersion": _firmware_version,
    "ArenaWireG6.decodeHealth": _health,
    "G6StudioWire.decodeOperatingMode": _operating_mode,
    "ArenaWireG6.decodeFramePosition": _frame_position,
    "ArenaWireG6.decodeFileCount": _file_count,
    "ArenaWireG6.decodePatternFilename": _pattern_filename,
    "ArenaWireG6.decodePatternInfo": _pattern_info,
    "G6StudioWire.decodePatternInfoFlags": _pattern_info_flags,
    "ArenaWireG6.decodeAoVoltage": _ao_voltage,
    "ArenaWireG6.decodeAnalogIn": _analog_in,
    "G6StudioWire.decodeAnalogSamples": _analog_samples,
    "ArenaWireG6.decodeI2cScan": _i2c_scan,
    "ArenaWireG6.decodeAnalogCal": _analog_cal,
    "ArenaWireG6.decodeDio34": _dio34,
    "ArenaWireG6.decodeDio34Pwm": _dio34_pwm,
    "ArenaWireG6.decodeDioRole": _dio_role,
    "ArenaWireG6.decodeCrashReport": _crash_report,
    "ArenaWireG6.decodeSdInfo": _sd_info,
    "ArenaWireG6.decodeActiveRows": _active_rows,
    "G6StudioWire.decodeMetronome": _metronome,
    "G6StudioWire.decodePowerInput": _power_input,
    "ArenaWireG6.decodePanelInventory": _panel_inventory,
    "ArenaWireG6.decodePanelReplySummary": _panel_reply_stats,
    "ArenaWireG6.decodePanelTailTable": _panel_tail,
    "G6StudioWire.decodeIdentitySummary": _identity_summary,
    "G6StudioWire.decodePanelIdentity": _panel_identity,
    "ArenaWireG6.decodePatternBlock": _pattern_block,
}

#: Decoders of the file the library does not have yet, with the reason.
DECODERS_NOT_COVERED: dict[str, str] = {}

EXCHANGES = [
    pytest.param(e, id=f"{g}.{i} {e['js_decoder'].split('.')[1]} [{e['request']}]")
    for g, group in enumerate(VECTORS["groups"])
    for i, e in enumerate(group["exchanges"])
    if e["js_decoder"] in DECODERS
]


@pytest.mark.parametrize("exchange", EXCHANGES)
def test_reply_decodes_as_the_javascript_decoder_reads_it(
    exchange: dict[str, Any],
) -> None:
    response = _response(exchange)
    js = exchange["js_decoded"]
    assert response.ok == exchange["ok"]  # the file says which replies refuse
    if not response.ok:
        # A refusal: the JavaScript decoder gives null, the library raises.
        assert js is None
        with pytest.raises(CommandError):
            m.check(response)
        return
    assert js is not None
    DECODERS[exchange["js_decoder"]](m.check(response).payload, js)


def test_the_file_holds_the_expected_refusals() -> None:
    refused = [
        e["request"] for g in VECTORS["groups"] for e in g["exchanges"] if not e["ok"]
    ]
    # Pattern 99 does not exist on the simulated card: name and info.
    assert refused == ["03 82 63 00", "03 88 63 00"]


def test_every_reply_of_the_file_is_one_frame_with_the_request_echo() -> None:
    for group in VECTORS["groups"]:
        for exchange in [*group.get("setup", []), *group["exchanges"]]:
            _response(exchange)
        for step in group.get("setup", []):
            assert _response(step).ok  # the state the readings rest on


def test_every_decoder_of_the_file_is_accounted_for() -> None:
    used = {e["js_decoder"] for g in VECTORS["groups"] for e in g["exchanges"]}
    assert set(DECODERS) | set(DECODERS_NOT_COVERED) == used
    assert not set(DECODERS) & set(DECODERS_NOT_COVERED)


def test_constants_match_the_javascript_modules() -> None:
    const = VECTORS["constants"]
    assert const["rangeMax"] == RANGE_MAX
    assert const["modeVersion"] == m.OPERATING_MODE_RECORD_VERSION
    assert [mode["value"] for mode in const["modes"]] == [int(x) for x in OperatingMode]
    assert const["panelDisplayNames"] == [
        "one-shot",
        "persistent",
        "triggered",
        "gated",
    ]
    assert [int(x) for x in PanelDisplayMode] == [0, 1, 2, 3]
    assert [x.name for x in PanelDisplayMode] == [
        "ONESHOT",
        "PERSIST",
        "TRIGGERED",
        "GATED",
    ]
    for name, bit in const["feature"].items():
        assert Feature[name] == Feature(1 << bit)
    assert const["dioRoleNames"] == [
        "off",
        "in_trigger",
        "out_programmable",
        "out_debug_framescan",
    ]
    assert [x.name.lower() for x in DioRole] == const["dioRoleNames"]
    assert [int(x) for x in DioRole] == [0, 1, 2, 3]
    assert const["streamBlockBytes"] == {
        level.name: panel_block_size(level) for level in GrayLevel
    }
    assert const["modeOpenLoop"] == TrialMode.OPEN_LOOP
    assert [x.name.lower() for x in RowsSource] == const["activeRowsSourceNames"]
    assert len(PdState) == len(const["pdStateNames"])
    assert const["pdStateNames"][PdState.CONTRACT] == "contract"
    assert const["pdStateNames"][PdState.BUS_ERROR] == "bus error"
