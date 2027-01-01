"""The options and the safeguards of the hardware tests, without a controller.

The hardware tests themselves are run here on the simulated controller where
that says something about what they send: the brightness of every display
they ask for, and what they do to a card.
"""

import inspect
from collections.abc import Callable, Iterator
from typing import Any

import numpy as np
import pytest
import test_hardware as hw

from arena_interface import ArenaState, Device, GrayLevel, Pattern, ProtocolError
from arena_interface import messages as m
from arena_interface.frame import FRAME_MARKER, MAX_COMMAND_LENGTH, FrameReader
from arena_interface.protocol import Opcode
from arena_interface.testing import FakeController

# -- ARENA_RANGE ----------------------------------------------------------------


def test_without_the_option_nothing_is_passed(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("ARENA_RANGE", raising=False)
    assert hw._range() is None
    assert hw._range_option() == {}
    assert hw._pattern_range() == 4
    monkeypatch.setenv("ARENA_RANGE", "")
    assert hw._range() is None


@pytest.mark.parametrize(("text", "uploaded"), [("0", 4), ("3", 4), ("4", 4), ("6", 6)])
def test_the_option_sets_the_range(
    monkeypatch: pytest.MonkeyPatch, text: str, uploaded: int
) -> None:
    monkeypatch.setenv("ARENA_RANGE", text)
    assert hw._range() == int(text)
    assert hw._range_option() == {"brightness_range": int(text)}
    assert hw._pattern_range() == uploaded  # never brighter than range 4


@pytest.mark.parametrize("text", ["7", "-1", "dim", "3.0", " 3", "03"])
def test_a_wrong_option_is_refused(monkeypatch: pytest.MonkeyPatch, text: str) -> None:
    monkeypatch.setenv("ARENA_RANGE", text)
    with pytest.raises(ValueError, match="ARENA_RANGE must be one of 0 to 6"):
        hw._range()


def _command(frame: bytes) -> bytes:
    """The opcode and the arguments in a frame as it was written."""
    assert frame[0] == FRAME_MARKER
    reader = FrameReader(max_length=MAX_COMMAND_LENGTH)
    reader.feed(frame)
    command = reader.next()
    assert command is not None and len(reader) == 0  # one whole frame
    return bytes([command.opcode]) + command.body


def _stream_ranges(command: bytes, panels: int) -> set[int]:
    """The last byte of every panel block of a stream frame."""
    blocks = command[1 + 4 :]  # after 0x32 and "FR", index
    size, rest = divmod(len(blocks), panels)
    assert rest == 0 and size in (53, 203)
    return {blocks[i * size + size - 1] for i in range(panels)}


#: The hardware tests that start a display: the test, what is run of it on
#: the simulated controller, and the arguments. Of the three playback tests
#: only the part that plays is run: whether the frames were on time is a
#: question for the bench, and here a slow moment would fail the run.
_DISPLAY_TESTS: list[tuple[Callable[..., None], Callable[..., Any], tuple[Any, ...]]]
_DISPLAY_TESTS = [
    (hw.test_all_on_sends_frames, hw.test_all_on_sends_frames, ()),
    (hw.test_stream_image, hw.test_stream_image, (GrayLevel.GS2,)),
    (hw.test_stream_image, hw.test_stream_image, (GrayLevel.GS16,)),
    (
        hw.test_open_loop_trial_with_duration,
        hw.test_open_loop_trial_with_duration,
        (),
    ),
    (hw.test_pattern_round_trip, hw.test_pattern_round_trip, ()),
    (
        hw.test_patterns_by_name_and_name_cache,
        hw.test_patterns_by_name_and_name_cache,
        (),
    ),
    (
        hw.test_transfer_refused_while_displaying,
        hw.test_transfer_refused_while_displaying,
        (),
    ),
    (
        hw.test_telemetry_records_commands_with_host_times,
        hw.test_telemetry_records_commands_with_host_times,
        (),
    ),
    (hw.test_play_frames_timing_and_display, hw._play_frames, ()),
    (hw.test_play_images_timing, hw._play_images, ()),
    (hw.test_pace_live_frames, hw._pace_frames, ()),
]


def test_no_test_that_starts_a_display_is_left_out() -> None:
    """A new hardware test that lights the arena must be added to the list.
    The search is of the tests' text: a display started under another name
    is not found."""
    starters = (
        "dev.all_on",
        "dev.stream_image",
        "dev.start_trial",
        "dev.show_pattern",
        "dev.play_",
        "_long_pattern(",
        "_play_frames(",
        "_play_images(",
        "_pace_frames(",
    )
    listed = {test for test, _, _ in _DISPLAY_TESTS}
    for name, function in vars(hw).items():
        if name.startswith("test_") and callable(function):
            source = inspect.getsource(function)
            if any(starter in source for starter in starters):
                assert function in listed, name


@pytest.mark.parametrize("option", [5, 6])
def test_no_display_is_asked_for_brighter_than_the_option(
    monkeypatch: pytest.MonkeyPatch, option: int
) -> None:
    """Every test that starts a display, run on the simulated controller: the
    range in every all-on, trial and streamed image, and of every upload."""
    monkeypatch.setenv("ARENA_RANGE", str(option))
    written: list[bytes] = []
    uploaded: list[Pattern] = []

    def trace(kind: str, data: bytes) -> None:
        if kind == "tx":
            written.append(data)

    with Device.open(simulate=True, trace=trace) as dev:
        upload = dev.patterns.upload

        def recording_upload(name: str, data: Pattern, **options: bool) -> int:
            uploaded.append(data)
            return upload(name, data, **options)

        monkeypatch.setattr(dev.patterns, "upload", recording_upload)
        hw._refuse_card_in_use(dev)
        before = [entry.name for entry in dev.patterns]
        for _, run, arguments in _DISPLAY_TESTS:
            run(dev, *arguments)
            dev.all_off()
        panels = dev.arena.rows * dev.arena.cols
        hw._remove_temp_patterns(dev)
        assert [entry.name for entry in dev.patterns] == before

    sent = [_command(frame) for frame in written]
    all_on = [f for f in sent if f[0] == Opcode.ALL_ON]
    assert len(all_on) == 3 and set(all_on) == {m.all_on(option).command}
    streamed = [f for f in sent if f[0] == Opcode.STREAM_FRAME]
    assert len(streamed) > 2  # the two dark images, and those of play_images
    for frame in streamed:
        assert _stream_ranges(frame, panels) == {option}
    trials = [f for f in sent if f[0] == Opcode.TRIAL_PARAMS]
    with_range = [f for f in trials if len(f) == 13]
    # The trial that names a range, and the one of the tests' own pattern
    # that plays at the range the pattern stores.
    assert len(trials) == 2 and len(with_range) == 1
    assert with_range[0][-1] == option + 1
    # The patterns that were shown are the tests' own: the trial, the round
    # trip, the names, and the two timing tests each uploaded one.
    assert len(uploaded) == 5
    for pattern in uploaded:
        assert set(pattern.brightness_ranges) == {max(4, option)}


def test_the_card_tests_pass_on_a_card_with_no_other_pattern(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The trial takes no pattern of the card, and a rename that cannot move
    the pattern earlier (its id stays 1) is no failure."""
    monkeypatch.setenv("ARENA_RANGE", "6")
    with Device.open(simulate=FakeController(patterns={})) as dev:
        assert list(dev.patterns) == []
        hw._refuse_card_in_use(dev)
        hw.test_open_loop_trial_with_duration(dev)
        dev.all_off()
        hw.test_pattern_round_trip(dev)
        hw.test_patterns_by_name_and_name_cache(dev)
        hw._remove_temp_patterns(dev)
        assert list(dev.patterns) == []


# -- the card -------------------------------------------------------------------


def test_a_pattern_left_on_the_card_is_not_played(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A file of the tests' name and length whose first frame is dim and
    whose other frames are at full brightness: the card reports the first."""
    monkeypatch.setenv("ARENA_RANGE", "6")
    with Device.open(simulate=True) as dev:
        h, w = dev.arena.pixel_shape
        frames = np.full((hw.LONG_FRAMES, h, w), 15, dtype=np.uint8)
        left = Pattern.from_frames(
            frames, brightness_range=[6] + [0] * (hw.LONG_FRAMES - 1)
        )
        stale = dev.patterns.upload(hw.TEMP_NAME, left)
        info = dev.patterns.info(stale)
        assert (info.frame_count, info.brightness_range) == (hw.LONG_FRAMES, 6)

        for _ in range(2):  # each call uploads: the file is put back between
            pid = hw._long_pattern(dev)
            now = Pattern.from_bytes(dev.patterns.download(pid))
            assert now != left
            assert now.brightness_ranges == (6,) * hw.LONG_FRAMES
            assert dev.patterns.upload(hw.TEMP_NAME, left, overwrite=True) == pid


def _bright(dev: Device) -> Pattern:
    h, w = dev.arena.pixel_shape
    return Pattern.from_frames(
        np.full((7, h, w), 15, dtype=np.uint8), brightness_range=0
    )


def _run(
    monkeypatch: pytest.MonkeyPatch, prepare: Callable[[Device], None]
) -> tuple[Iterator[Device], list[Device], list[bytes]]:
    """The connection of a hardware run, on a simulated controller that
    ``prepare`` sets up when the run opens it. Returns the run (not started),
    the list the device is put in, and what is sent after ``prepare``."""
    sent: list[bytes] = []
    devices: list[Device] = []
    real_open = Device.open

    def trace(kind: str, data: bytes) -> None:
        if devices and kind == "tx":
            sent.append(_command(data))

    def open_simulated(port: str | None = None, **options: Any) -> Device:
        # Until the card is checked, closing must not blank a display.
        assert port is None and options == {"all_off_on_close": False}
        dev = real_open(simulate=True, trace=trace, **options)
        prepare(dev)
        devices.append(dev)
        return dev

    monkeypatch.setattr(hw.Device, "open", open_simulated)
    monkeypatch.delenv("ARENA_PORT", raising=False)
    monkeypatch.delenv("ARENA_RANGE", raising=False)
    return hw._device_of_a_run(), devices, sent


@pytest.mark.parametrize("name", [hw.TEMP_NAME, hw.TEMP_FIRST])
def test_a_run_on_a_card_that_holds_one_of_the_names_changes_nothing(
    monkeypatch: pytest.MonkeyPatch, name: str
) -> None:
    """Such a file would be played (a rename onto a name that is taken gets
    a prefix, and the name then finds the old file) and removed. The run
    ends, and a display that runs is not blanked on the way out."""

    def prepare(dev: Device) -> None:
        dev.patterns.upload(name, _bright(dev))
        dev.all_on(6)

    run, devices, sent = _run(monkeypatch, prepare)
    with pytest.raises(pytest.exit.Exception, match=f"the card holds {name}"):
        next(run)
    (dev,) = devices
    assert not dev.is_open
    simulator = dev._simulator
    assert simulator is not None and simulator.state is ArenaState.ALL_ON
    stops = (Opcode.ALL_OFF, Opcode.STOP_DISPLAY)
    assert [f for f in sent if f[0] in stops] == []
    with real_device(simulator) as again:
        assert name in [entry.name for entry in again.patterns]  # still there


def real_device(simulator: FakeController) -> Device:
    """Another connection to the same simulated controller, that changes nothing."""
    from arena_interface.testing import FakePort
    from arena_interface.transport import Transport

    return Device(Transport(FakePort(simulator)), all_off_on_close=False)


def test_a_card_with_a_full_list_is_refused(monkeypatch: pytest.MonkeyPatch) -> None:
    with Device.open(simulate=True) as dev:
        count = len(list(dev.patterns))
        assert count > 0
        monkeypatch.setattr(hw, "CARD_LIST_SIZE", count)
        with pytest.raises(RuntimeError, match="as many as the controller can list"):
            hw._refuse_card_in_use(dev)
        monkeypatch.setattr(hw, "CARD_LIST_SIZE", count + 1)
        hw._refuse_card_in_use(dev)


def test_a_run_whose_card_cannot_be_read_closes_the_connection(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def refuse(dev: Device) -> None:
        raise ProtocolError("the list did not come")

    run, devices, _ = _run(monkeypatch, lambda dev: None)
    monkeypatch.setattr(hw, "_refuse_card_in_use", refuse)
    with pytest.raises(ProtocolError, match="the list did not come"):
        next(run)
    assert not devices[0].is_open


def test_a_run_cleans_up_and_blanks_when_it_ends(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    run, devices, _ = _run(monkeypatch, lambda dev: None)
    dev = next(run)
    assert dev is devices[0] and dev.all_off_on_close
    dev.patterns.upload(hw.TEMP_NAME, _bright(dev))
    dev.all_on(6)
    with pytest.raises(StopIteration):
        next(run)
    assert not dev.is_open
    simulator = dev._simulator
    assert simulator is not None and simulator.state is ArenaState.ALL_OFF
    with real_device(simulator) as again:
        assert hw.TEMP_NAME not in [entry.name for entry in again.patterns]


def test_a_second_run_in_one_process_reads_the_option_again(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A range kept from an earlier run would light the arena at that range."""
    sent: list[bytes] = []
    for text, command in [("0", m.all_on(0).command), ("6", m.all_on(6).command)]:
        monkeypatch.setenv("ARENA_RANGE", text)
        with Device.open(
            simulate=True,
            trace=lambda kind, data: (
                sent.append(_command(data)) if kind == "tx" else None
            ),
        ) as dev:
            hw.test_all_on_sends_frames(dev)
        assert [f for f in sent if f[0] == Opcode.ALL_ON] == [command]
        sent.clear()
    monkeypatch.setenv("ARENA_RANGE", "9")
    run, devices, _ = _run(monkeypatch, lambda dev: None)
    monkeypatch.setenv("ARENA_RANGE", "9")  # _run removes the option
    with pytest.raises(ValueError, match="ARENA_RANGE must be one of 0 to 6"):
        next(run)
    assert devices == []  # refused before the port was opened
