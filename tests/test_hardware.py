"""Tests against a real G6 arena controller.

Skipped by default; run with ``pixi run hardware-test``. Environment:

* ``ARENA_PORT``: serial port (default: auto-detect).
* ``ARENA_NO_DAC=1``: skip analog-output tests (unit without a working DAC).
* ``ARENA_LOOPBACK=1``: a BNC cable connects Analog Out to Analog In 1.
* ``ARENA_ALLOW_RESET=1``: allow the test that reboots the controller.
* ``ARENA_RANGE=n``: brightness range (0 to 6, 6 is dimmest), for a run with
  nobody at the arena: no display the tests ask for is brighter. All-on,
  one trial and streamed images use it. The patterns the tests upload are
  at range 4, or at ``n`` if that is dimmer, with or without the option.
  Without it all-on uses the range the controller remembers, the trial the
  range of its pattern, and streamed images the library's default.

The tests leave the arena dark, do not change the refresh rate (it stays in
force until a reboot) or the Digital IO roles, and remove the temporary
pattern they upload (``zz_hwtest.pat``, briefly renamed ``00_hwtest.pat``)
even if a test fails. If the card holds a file of one of these two names
when a run begins, or has no room in its list for one more pattern, the run
ends before it shows, writes or removes anything, and it does not stop a
display that runs: such a file is not the tests' own (it can be brighter
than the run may show, and it would be removed). Connecting and reading the
list are requests like any other: the first ends an LED scan. The card is
looked at once, so run one program at a time on a card. An upload goes
through the card's staging file ``pattern.temp``, as every upload does.

With ``ARENA_RANGE`` the controller's remembered all-on range is ``n``
afterwards, until it restarts or another all-on names a range: a later
all-on without a range uses it. The tests do not put the earlier range
back: that takes an all-on at that range, which can be brighter than the
run may show. ``dev.operating_mode_status().all_on_range`` reads it.

``ARENA_RANGE`` bounds what the tests ask for. The glyph the controller
shows after an error has the firmware's own range (1, for 0.75 s, in
Standard mode); no test asks for something that is answered with it, and
the tests play only patterns they uploaded themselves, which fit the arena.
"""

from __future__ import annotations

import os
import statistics
import time
from collections.abc import Iterator

import numpy as np
import pytest

from arena_interface import (
    AoMode,
    ArenaState,
    Capability,
    CommandError,
    CommandRecord,
    Device,
    ErrorCode,
    Feature,
    FirmwareFlag,
    GrayLevel,
    Pattern,
    PlaybackReport,
    StateRecord,
    TrialMode,
)
from arena_interface import messages as m
from arena_interface.protocol import Opcode

pytestmark = pytest.mark.hardware

TEMP_NAME = "zz_hwtest.pat"
TEMP_FIRST = "00_hwtest.pat"  # sorts before TEMP_NAME, shifting ids between


def _flag(name: str) -> bool:
    return os.environ.get(name, "") not in ("", "0")


def _range() -> int | None:
    """``ARENA_RANGE``, or None when it is not set. Read each time, so that a
    second run in one process does not play at the range of the first."""
    text = os.environ.get("ARENA_RANGE", "")
    if not text:
        return None
    if text not in ("0", "1", "2", "3", "4", "5", "6"):
        raise ValueError(f"ARENA_RANGE must be one of 0 to 6, not {text!r}")
    return int(text)


def _range_option() -> dict[str, int]:
    """The brightness argument of a display whose range the option sets."""
    value = _range()
    return {} if value is None else {"brightness_range": value}


def _pattern_range() -> int:
    """The range of the patterns the tests upload: 4, or the option's if dimmer."""
    return max(4, _range() or 0)


@pytest.fixture(scope="module")
def dev() -> Iterator[Device]:
    yield from _device_of_a_run()


def _device_of_a_run() -> Iterator[Device]:
    """The connection of one run: checked first, cleaned up and closed last."""
    _range()  # a wrong ARENA_RANGE ends the run before the port is opened
    # Until the card is checked, closing must not blank a display that runs.
    dev = Device.open(os.environ.get("ARENA_PORT") or None, all_off_on_close=False)
    try:
        try:
            _refuse_card_in_use(dev)
        except RuntimeError as exc:
            pytest.exit(str(exc), returncode=3)
        dev.all_off_on_close = True
        try:
            yield dev
        finally:
            if dev.is_open:
                _remove_temp_patterns(dev)
    finally:
        dev.close()


#: Patterns the controller can list (firmware constants.h pattern_max_count).
CARD_LIST_SIZE = 256


def _refuse_card_in_use(dev: Device) -> None:
    """Raise if the card holds a file of one of the tests' two names, or
    cannot list one more pattern (an upload would then be on the card
    without an id, and the tests could not remove it). Reads only."""
    dev.patterns.cache = False
    names = [entry.name.lower() for entry in dev.patterns]
    found = [n for n in (TEMP_NAME, TEMP_FIRST) if n in names]
    if found:
        raise RuntimeError(
            f"the card holds {' and '.join(found)}: the hardware tests use "
            "these names for their own patterns and would play and remove "
            "the files. Nothing was shown, written or removed. Remove or "
            "rename them (for example dev.patterns.delete(name)) and run again."
        )
    if len(names) >= CARD_LIST_SIZE:
        raise RuntimeError(
            f"the card lists {len(names)} patterns, as many as the controller "
            "can list: a pattern of the hardware tests would get no id. "
            "Nothing was shown, written or removed."
        )


def _remove_temp_patterns(dev: Device) -> None:
    dev.patterns.cache = False
    for name in (TEMP_NAME, TEMP_FIRST):
        stale = dev.patterns.find(name)
        if stale is not None:
            dev.stop()
            dev.patterns.delete(stale)


@pytest.fixture(autouse=True)
def dark_afterwards(dev: Device) -> Iterator[None]:
    yield
    if dev.is_open:
        dev.all_off()


def _state(dev: Device) -> ArenaState:
    return dev.diagnostics.health().state  # type: ignore[return-value]


def _blank_image(dev: Device) -> list[list[int]]:
    height, width = dev.arena.pixel_shape
    return [[0] * width for _ in range(height)]


# -- identity ---------------------------------------------------------------


def test_identity(dev: Device) -> None:
    assert Capability.G6_MODE in dev.capabilities
    assert dev.info.mac is not None and len(dev.info.mac) == 17
    assert dev.firmware is not None
    rows, cols = dev.arena_shape  # type: ignore[misc]
    assert rows * cols in (10, 20, 30, 40)  # the active rows of a 10-column build
    assert len(dev.firmware.build_date) == 10


def test_health_counters_advance(dev: Device) -> None:
    first = dev.diagnostics.health()
    time.sleep(0.2)
    second = dev.diagnostics.health()
    assert second.uptime_ms >= first.uptime_ms + 150
    assert second.loop_count > first.loop_count
    assert second.sd_mounted


def test_diagnostics_read(dev: Device) -> None:
    if dev.supports(FirmwareFlag.CRASH_REPORT):
        assert len(dev.diagnostics.crash_report().raw) == 128
    if dev.supports(FirmwareFlag.SD_FAST_PATH):
        assert dev.diagnostics.sd_info().mounted
    assert 1 <= dev.diagnostics.spi_clock_mhz <= 30


# -- display ----------------------------------------------------------------


def test_settings_read(dev: Device) -> None:
    assert dev.refresh_rate > 0
    if dev.supports(Feature.MODES):
        status = dev.operating_mode_status()
        assert status.refresh_rate == dev.refresh_rate
        assert status.metronome_hz % status.refresh_rate == 0
        # Set it to what it is, which changes nothing; only while dark.
        if status.mode is not None and not status.running:
            dev.operating_mode = status.mode
            assert dev.operating_mode is status.mode


def test_all_on_sends_frames(dev: Device) -> None:
    dev.reset_frames_sent()
    dev.all_on(_range())
    assert _state(dev) is ArenaState.ALL_ON
    time.sleep(0.3)
    assert dev.frames_sent > 10
    dev.stop()
    assert _state(dev) is ArenaState.ALL_OFF


@pytest.mark.parametrize("gray", [GrayLevel.GS2, GrayLevel.GS16])
def test_stream_image(dev: Device, gray: GrayLevel) -> None:
    dev.stream_image(_blank_image(dev), gray_level=gray, **_range_option())
    assert _state(dev) is ArenaState.STREAMING_FRAME


def test_open_loop_trial_with_duration(dev: Device) -> None:
    pid = _long_pattern(dev)  # the tests' own: it fits the arena
    dev.start_trial(
        pid, TrialMode.OPEN_LOOP, frame_rate=50, duration=0.5, **_range_option()
    )
    first = dev.frame_position.index
    time.sleep(0.2)
    assert dev.frame_position.index != first
    time.sleep(0.5)
    assert _state(dev) is ArenaState.ALL_OFF  # the controller stopped it


# -- SD card ----------------------------------------------------------------


def test_pattern_round_trip(dev: Device) -> None:
    rows, cols = dev.arena_shape  # type: ignore[misc]
    h, w = dev.arena.pixel_shape
    frames = [
        [[(x // 20 + f) % 16 for x in range(w)] for _ in range(h)] for f in range(6)
    ]
    assert dev.supports(Feature.RANGE)  # else the stored byte would be a duty
    pattern = Pattern.from_frames(frames, brightness_range=_pattern_range())
    dev.stop()
    pid = dev.patterns.upload(TEMP_NAME, pattern, overwrite=True)
    try:
        info = dev.patterns.info(pid)
        assert (info.frame_count, info.rows, info.cols) == (6, rows, cols)
        assert (info.brightness_range, info.old_file) == (_pattern_range(), False)
        assert Pattern.from_bytes(dev.patterns.download(pid)) == pattern
        dev.show_pattern(pid)
        for i in range(6):
            dev.show_frame(i)
            assert dev.frame_position.index == i
        with pytest.raises(ValueError):
            dev.show_frame(6)  # refused locally; the display keeps running
        assert _state(dev) is ArenaState.SHOW_FRAME
    finally:
        dev.stop()
        dev.patterns.delete(dev.patterns.find(TEMP_NAME))  # type: ignore[arg-type]
    assert dev.patterns.find(TEMP_NAME) is None


def test_patterns_by_name_and_name_cache(dev: Device) -> None:
    h, w = dev.arena.pixel_shape
    pattern = Pattern.from_frames(  # 7 dark frames
        np.zeros((7, h, w), dtype=np.uint8), brightness_range=_pattern_range()
    )
    dev.stop()
    dev.patterns.cache = False
    try:
        pid = dev.patterns.upload(TEMP_NAME, pattern, overwrite=True)
        # Cache off: names are looked up on the card (case and .pat optional).
        assert dev.patterns.find("ZZ_HWTEST") == pid
        dev.show_pattern("zz_hwtest")
        assert dev.frame_position.frame_count == 7
        dev.stop()

        # Cache on: same answers, from one request per lookup.
        dev.patterns.cache = True
        assert dev.patterns.find(TEMP_NAME) == pid
        dev.start_trial("ZZ_hwtest.PAT", frame_rate=10)
        assert dev.frame_position.frame_count == 7
        dev.stop()

        # Changed behind the library's back (as another program would): the
        # pattern moves earlier, and the ids of the patterns it passes shift.
        renamed = dev._send(m.set_pattern_filename(pid, TEMP_FIRST))
        assert dev.patterns.find(TEMP_NAME) is None
        on_card = {e.name: e.pattern_id for e in dev.patterns}
        # The controller gives a name that is taken a prefix: the file of
        # that name is then not the one that was renamed.
        # On a card with no other pattern the id stays what it was.
        assert on_card[TEMP_FIRST] == m.decode_u16(renamed.payload) <= pid
        for name, expected in on_card.items():
            assert dev.patterns.find(name) == expected, name
        dev.show_pattern("00_HWTEST")
        assert dev.frame_position.frame_count == 7
        dev.stop()

        # Changed through the library: the cache follows.
        assert dev.patterns.name(on_card[TEMP_FIRST]) == TEMP_FIRST  # be sure
        dev.patterns.delete(on_card[TEMP_FIRST])
        assert dev.patterns.find(TEMP_FIRST) is None
        on_card = {e.name: e.pattern_id for e in dev.patterns}
        for name, expected in on_card.items():
            assert dev.patterns.find(name) == expected, name
    finally:
        _remove_temp_patterns(dev)
    assert dev.patterns.find(TEMP_NAME) is None
    assert dev.patterns.find(TEMP_FIRST) is None


def test_transfer_refused_while_displaying(dev: Device) -> None:
    dev.all_on(_range())
    with pytest.raises(CommandError) as excinfo:
        dev.patterns.download(1)
    assert excinfo.value.status == ErrorCode.DISPLAY_ACTIVE


# -- telemetry and sampling --------------------------------------------------


def test_telemetry_records_commands_with_host_times(dev: Device) -> None:
    dev.telemetry.drain()
    t0 = time.time()
    dev.all_on(_range())
    dev.all_off()
    t1 = time.time()
    events = dev.telemetry.drain()
    cmds = [e for e in events if isinstance(e.record, CommandRecord)]
    assert [e.record.opcode for e in cmds][:2] == [Opcode.ALL_ON, Opcode.ALL_OFF]
    for e in cmds[:2]:
        assert e.time is not None and t0 - 0.05 <= e.time <= t1 + 0.05
    states = [e.record.new_state for e in events if isinstance(e.record, StateRecord)]
    assert ArenaState.ALL_ON in states


def test_sampling_rate(dev: Device) -> None:
    samples = list(dev.sample(dev.io.read_digital, rate_hz=100, count=100))
    span = samples[-1].time - samples[0].time
    assert 99 / span >= 90


# -- analog I/O --------------------------------------------------------------

needs_dac = pytest.mark.skipif(_flag("ARENA_NO_DAC"), reason="ARENA_NO_DAC set")


def test_analog_counts(dev: Device) -> None:
    if not dev.supports(Capability.AI_CAL):
        pytest.skip("firmware without the analog calibration commands")
    counts = dev.io.read_analog_in_raw()
    assert dev.io.read_analog_in().bits12
    assert 0 <= counts.raw1 <= 4095 and 0 <= counts.raw2 <= 4095


@needs_dac
def test_analog_out_readback(dev: Device) -> None:
    dev.io.set_analog_out_mode(AoMode.PROGRAMMABLE)
    try:
        for mv in (0, 1234, 5000):
            dev.io.analog_out = mv
            assert abs(dev.io.analog_out - mv) <= 2  # 12-bit DAC
    finally:
        dev.io.analog_out = 0


@needs_dac
@pytest.mark.skipif(not _flag("ARENA_LOOPBACK"), reason="needs ARENA_LOOPBACK=1")
def test_analog_loopback_is_linear(dev: Device) -> None:
    dev.io.set_analog_out_mode(AoMode.PROGRAMMABLE)
    points = []
    try:
        for mv in range(0, 5001, 1000):
            dev.io.analog_out = mv
            time.sleep(0.02)
            reads = [dev.io.read_analog_in().ain1_mv for _ in range(5)]
            points.append((dev.io.analog_out, statistics.mean(reads)))
    finally:
        dev.io.analog_out = 0
    xs, ys = zip(*points, strict=True)
    gain, offset = statistics.linear_regression(xs, ys)
    assert 0.9 < gain < 1.1
    assert abs(offset) < 500
    assert max(abs(y - (gain * x + offset)) for x, y in points) < 100


@needs_dac
@pytest.mark.skipif(not _flag("ARENA_LOOPBACK"), reason="needs ARENA_LOOPBACK=1")
def test_analog_counts_fit_the_reading(dev: Device) -> None:
    if not dev.supports(Capability.AI_CAL):
        pytest.skip("firmware without the analog calibration commands")
    dev.io.set_analog_out_mode(AoMode.PROGRAMMABLE)
    try:
        dev.io.analog_out = 2000  # a steady input: the two are separate readings
        time.sleep(0.05)
        counts = dev.io.read_analog_in_raw()
        reading = dev.io.read_analog_in()
    finally:
        dev.io.analog_out = 0
    # 12 bits over -10 V to +10 V, nominally: 4.88 mV a count, 0 V at 2048.
    # A calibration moves the reading by less than this allows.
    assert abs((counts.raw1 - 2048) * 20000 / 4096 - reading.ain1_mv) < 500
    assert 1000 < reading.ain1_mv < 3000


# -- reset ------------------------------------------------------------------


@pytest.mark.skipif(not _flag("ARENA_ALLOW_RESET"), reason="needs ARENA_ALLOW_RESET=1")
def test_reset_and_reconnect(dev: Device) -> None:
    mac = dev.info.mac
    dev.reset()
    assert not dev.is_open
    dev.reconnect(timeout=20)
    assert dev.info.mac == mac
    assert dev.diagnostics.health().uptime_ms < 30_000


# -- host-paced playback -----------------------------------------------------

PLAYBACK_FPS = 200  # below the operating mode's 400 Hz refresh rate


def _assert_timing(report: PlaybackReport, lateness: list[float] | None = None) -> None:
    """On schedule apart from rare outliers (OS or VM scheduling, SD stalls)."""
    assert report.skipped == 0
    assert report.median_late_s < 0.0005
    assert report.max_late_s < 0.010
    if lateness is not None:
        assert sum(v < 0.002 for v in lateness) >= 0.95 * len(lateness)


LONG_FRAMES = 100


def _long_pattern(dev: Device) -> int:
    """The id of a temporary pattern of 100 frames, uploaded each time.

    The same pattern on every rig: what the card happens to hold (old files,
    other arena shapes, other gray levels) does not enter the timing. A file
    of that name that is on the card is never played, whatever its length:
    its frames can be brighter than this run may show, and the card tells
    the range of its first frame only. It has the name of the other
    temporary patterns and is removed with them when the tests end.
    """
    dev.patterns.cache = False
    h, w = dev.arena.pixel_shape
    frames = np.zeros((LONG_FRAMES, h, w), dtype=np.uint8)
    for f in range(LONG_FRAMES):
        frames[f, :, f % w] = 15  # one bright column that moves
    dev.all_off()
    return dev.patterns.upload(
        TEMP_NAME,
        Pattern.from_frames(frames, brightness_range=_pattern_range()),
        overwrite=True,
    )


def _play_frames(dev: Device) -> PlaybackReport:
    pid = _long_pattern(dev)
    return dev.play_frames(range(100), fps=PLAYBACK_FPS, pattern=pid, verify=True)


def _play_images(dev: Device) -> PlaybackReport:
    h, w = dev.arena.pixel_shape
    images = [
        [[((x + 4 * f) // 20) % 2 * 15 for x in range(w)] for _ in range(h)]
        for f in range(100)
    ]
    return dev.play_images(images, fps=PLAYBACK_FPS, **_range_option())


def _pace_frames(dev: Device) -> tuple[PlaybackReport, list[float]]:
    pid = _long_pattern(dev)
    dev.show_pattern(pid)
    pacer = dev.pace(PLAYBACK_FPS, count=200)
    lateness = []
    for tick in pacer:
        lateness.append(tick.late_by)
        dev.show_frame(tick.index % 100)
    return pacer.report, lateness


def test_play_frames_timing_and_display(dev: Device) -> None:
    report = _play_frames(dev)
    print(report)
    _assert_timing(report)
    # The controller's own accounting is exact; an SD read stall can still make
    # a frame miss its refresh slot now and then at fps close to the refresh.
    assert report.displayed + report.superseded == report.changes
    assert report.superseded <= 0.02 * report.changes


def test_play_images_timing(dev: Device) -> None:
    report = _play_images(dev)
    print(report)
    assert report.sent == 100
    _assert_timing(report)


def test_pace_live_frames(dev: Device) -> None:
    report, lateness = _pace_frames(dev)
    print(report)
    _assert_timing(report, lateness)
