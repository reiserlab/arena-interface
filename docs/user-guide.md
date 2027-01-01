# User guide

This guide explains how the controller works and how each part of the library
maps onto it. Every name used here is importable from `arena_interface`.

## How the controller works

The controller drives a grid of 20 × 20-pixel LED panels from a Teensy 4.1.
Each firmware build is compiled for one grid (2 × 10, 4 × 10 or 4 × 12 panels);
the library reads it when connecting: `dev.arena` is that grid as an
[`Arena`](api.md#arena_interface.arena.Arena) (e.g. the `G6_2x10` preset), and
`dev.arena.pixel_shape` is the image size for patterns.

The controller is always in one state (`ArenaState`):

| State | Started by | What the arena shows |
|---|---|---|
| `ALL_OFF` | `all_off()`, `stop()`, end of a timed trial, after an error | Dark. `stop()` also turns the outputs off (Analog Out 0 V, digital outputs low); `all_off()`, the end of a trial and closing the device leave them. |
| `ALL_ON` | `all_on()` | Every pixel lit, at the all-on brightness range |
| `OPEN_LOOP` | `start_trial(..., TrialMode.OPEN_LOOP)` | A pattern advancing at a frame rate |
| `SHOW_FRAME` | `show_pattern()`, `show_frame()`, `start_trial(..., TrialMode.SHOW_FRAME)` | The frame you choose |
| `CLOSED_LOOP` | `start_trial(..., TrialMode.CLOSED_LOOP)` | A pattern whose speed follows Analog In 1 |
| `STREAMING_FRAME` | `stream_frame()`, `stream_image()` | A frame sent from the computer |
| `PSRAM_PLAY` | `show_panel_frame()` | A frame stored in the panels themselves |
| `ERROR_DISPLAY` | A rejected command | A "CE NN" error code for 0.75 s, then dark |

The controller only ever answers commands; it never sends anything on its
own. Everything "live" in this library (event streams, sampling) is the
computer asking repeatedly.

## Connecting

```python
from arena_interface import Device

dev = Device.open()                  # auto-detect
dev = Device.open("/dev/ttyACM0")    # a specific port; no detection
dev = Device.open(simulate=True)     # the simulated controller
```

Auto-detection looks for USB serial ports with the Teensy's ids (16C0:0483).
Any Teensy has these ids, so when several match, the library asks each one
for its controller information and keeps the one that answers as a G6
controller (`probe=False` turns that off and makes several matches an error).
`find_ports()` lists candidates without sending anything.

When connecting, the library reads the controller's identity:

```python
dev.info.mac                # unique per controller
dev.firmware                # FirmwareVersion: git SHA, build date, grid, flags
dev.capabilities            # Capability flags
dev.supports(Capability.IO_EXT)
```

Connecting to a port sends three read commands: for the controller
information (once) and, where the firmware has them, for the version record
and the health record. Before the first, the port is read until 20 ms bring
nothing: replies to a program that had the port before may still come.
`cache_patterns=True` adds the reads of the file names. Nothing else is sent.

The port is opened for this program alone: the link carries one command at a
time, and a second program's commands and replies would mix with this one's.
A port that another program holds in this way (a second script with this
library, a page in the browser) is refused with `DeviceNotFound`, and the
text says that another program may be using it. While this program has the
port, the system refuses others (macOS and Linux; Windows always does).
Auto-detection passes over a port that is in use.

This has limits. A program that had the port open before this one, without
that lock (a terminal program, a page in the browser), is not noticed and
not shut out: close it yourself. If the system does not take the request to
refuse others, a warning is logged (and `Transport.exclusive` is `False`);
then only programs that ask for the same lock are kept out. A program that
runs as root gets in on macOS and Linux.

### A port object of your own

`Device.open` opens a serial port by name. To talk through something else (a
link to another simulated controller, a wrapper that records), wrap your port
object in a `Transport` and hand that to `Device`:

```python
from arena_interface import Device
from arena_interface.transport import Transport

link = Transport(my_port, name="simulated")
dev = Device(link, all_off_on_close=False)
```

The object needs what
[`SerialPortLike`](api.md#arena_interface.transport.SerialPortLike) lists:
`timeout`, `in_waiting`, `read`, `write`, `reset_input_buffer` and `close`.
`read` must return after at most `timeout` seconds, bytes must come in the
order they were sent, and a failed link must raise `OSError`. The transport
closes the object when the device is closed. `reconnect()` opens a serial
port by its name, so it does not work with such a device: make a new one.

### Closing

Close with a `with` block or `dev.close()`. Closing sends ALL_OFF first so
the arena goes dark: the controller otherwise keeps displaying after the
computer disconnects. Pass `all_off_on_close=False` (or set the attribute) to
leave a stimulus running. Closing never raises, even if the device has
already gone.

### Reset and reconnect

`dev.reset()` reboots the controller; the USB connection drops and the
device object is closed. `dev.reconnect()` waits (10 s by default) for the
same controller to come back, checked by its MAC address, so a different
controller on the same port is not picked up by mistake. `reconnect()` also
recovers after a `DeviceDisconnected` error (cable unplugged).

## Displaying patterns from the SD card

Choose a pattern by its **file name** or its **id**: its number in the
alphabetical list of patterns on the card, starting at 1 (the first pattern
is 1). Names are forgiving: the `.pat` extension is optional and case is ignored, so
`"grating"` finds `grating.pat`.

```python
dev.start_trial("grating", TrialMode.OPEN_LOOP, frame_rate=60)   # forwards
dev.start_trial("grating", TrialMode.OPEN_LOOP, frame_rate=-60)  # backwards
dev.start_trial("grating", TrialMode.CLOSED_LOOP, gain=20)       # 2 fps per volt
dev.start_trial("grating", frame_rate=60, duration=5.0)          # stops by itself
dev.start_trial("grating", frame_rate=60, brightness_range=4)    # dimmer, this trial only
dev.start_trial(3, frame_rate=60)                                # by id
```

Ids are positions in the alphabetical list of file names, so they **change**
when patterns are uploaded, renamed or deleted; a name keeps meaning the same
file. The firmware loads patterns by id only, so a name costs one request per
pattern on the card to look up (about 0.25 ms each: 11 ms for a card with 41
patterns). That is fine before a trial. For faster lookups, turn on the
**name cache**:

```python
dev = Device.open(cache_patterns=True)   # reads the names when connecting
dev.patterns.cache = True                # or later: reads them now
dev.patterns.cache = False               # back to reading the card every time
```

With the cache on, a lookup takes one request (about 0.3 ms) whatever the
number of patterns. That request checks the card's name at the cached id, so
even if the card was changed by another program, the wrong pattern is never
chosen: a failed check, or a name the cache does not know, re-reads the names
first. Uploading, renaming and deleting through `dev.patterns`, formatting the
card and `dev.reconnect()` re-read them as well. Listing the patterns
(`for entry in dev.patterns`) always reads the card.

An unknown name raises `KeyError`, listing the patterns on the card.

`duration` is timed by the controller (10 ms resolution, up to 655 s), so the
trial ends on time even if the computer is busy. `brightness_range` replaces
the ranges stored in the pattern for this trial only.

To choose each frame yourself:

```python
dev.show_pattern("grating")         # load, show frame 0, don't advance
for i in range(dev.frame_position.frame_count):
    dev.show_frame(i)
```

`show_frame` checks the index locally, because an out-of-range index would
make the controller show an error code and stop the display.

## Patterns from pixel arrays

A [`Pattern`](api.md#arena_interface.pattern.Pattern) is one image per frame
covering the whole arena: `rows * 20` pixels high, `cols * 20` wide, which
is `dev.arena.pixel_shape` for the connected controller.

```python
from arena_interface import Pattern, GrayLevel

h, w = dev.arena.pixel_shape                      # e.g. (40, 200) for 2x10
frames = [[[15 if (x + f) % 40 < 20 else 0 for x in range(w)] for _ in range(h)]
          for f in range(40)]
pattern = Pattern.from_frames(frames, gray_level=GrayLevel.GS16, arena=dev.arena)

pattern_id = dev.patterns.upload("stripes.pat", pattern)
dev.start_trial(pattern_id, frame_rate=40)
```

- **Gray levels**: `GrayLevel.GS2` takes 0/1 (or booleans), `GrayLevel.GS16`
  takes 0-15.
- **Orientation**: row 0 is the **top** of the arena (`origin="upper"`, as in
  numpy and matplotlib). Data whose row 0 is the bottom, as in the MATLAB and
  JavaScript tools, needs `origin="lower"`. Columns run left to right.
- **Brightness**: `brightness_range` (0-6, default 2) for all frames or one
  per frame. See [Brightness](#brightness).
- **Arrays**: frames can be 2-D numpy arrays, nested lists, or one 3-D array
  `(frames, height, width)`, with any integer or boolean dtype.
  `pattern.frame(i)` returns one frame as a `(height, width)` uint8 array and
  `pattern.to_numpy()` all of them as `(frames, height, width)`.
- **Files**: `pattern.to_bytes()` gives the `.pat` file; `Pattern.from_bytes()`
  reads one (checking every checksum).

### Arenas, partial arenas and fitting

[`Arena`](api.md#arena_interface.arena.Arena) describes a rig. The arenas in the
maDisplayTools registry are built in:

```python
from arena_interface import Arena, PRESETS

Arena.preset("G6_2x8of10")    # 2x10 grid, columns 1-8 installed
list(PRESETS)                 # all preset names
```

Partial-arena presets such as `G6_3x12of18` describe arenas **built** with a
permanent cut-out, for example for access when used with a 2-photon
microscope. Draw a partial arena's images on its full grid; columns without
panels are ignored.

!!! tip "Temporarily removed panels"
    Panels or whole columns taken out for a while, to make room for other
    instruments, do not make an arena partial. Keep using the full arena (or
    no `arena=` at all): the library always sends data for every panel
    position, so the remaining panels display correctly and a replaced panel
    works again with no change on the computer.

A rig can also be smaller than the grid its controller firmware was
built for (a 3 × 10 rig on 4 × 10 firmware, or `G6_3x12of18` on 4 × 12). The
library then fits the image to the firmware's grid: grid column *c* goes to
firmware column *c*, and the rig's rows are repeated up the frame so the
panels light whichever row connector they are on.

```python
rig = Arena.preset("G6_3x10")
pattern = Pattern.from_frames(frames, arena=rig)
dev.patterns.upload("rig.pat", pattern)          # fitted automatically
fitted = pattern.fit_to(4, 10)                     # or explicitly
```

The controller refuses to play a `.pat` file that does not fit its grid (see
"The SD-card pattern library" for the one exception, a pattern with more
rows); the library checks this before uploading.

## The SD-card pattern library

```python
len(dev.patterns)                          # how many
for entry in dev.patterns:                 # PatternEntry(pattern_id, name)
    print(entry.pattern_id, entry.name)
dev.patterns.find("grating")               # id of grating.pat, or None
dev.patterns.info("grating")               # frames, gray level, grid, size
data = dev.patterns.download("grating")    # the .pat file
new_id = dev.patterns.upload("x.pat", data_or_pattern, overwrite=True)
new_id = dev.patterns.rename("x", "y.pat")
dev.patterns.delete("y")
zip_bytes = dev.patterns.archive()         # the whole card as a ZIP
manifest = dev.patterns.manifest()         # MANIFEST.bin (text=True: MANIFEST.txt)
dev.patterns.format_card()                 # erases everything
```

A file goes to the controller in pieces and is put in place when all of it
is there and its check sum fits. Until then the card is as it was, also with
`overwrite=True`: an upload that is cut off before its end leaves the old
file. The replacement itself (the old file moved aside, the new one put in
its place) has not been tried with the power cut or the card pulled in the
middle: keep a copy of a pattern you cannot make again.

!!! note
    Ids are positions in alphabetical order, so uploading, renaming and
    deleting can change the ids of other patterns. Every method that takes a
    pattern (`name`, `info`, `download`, `rename`, `delete`, as well as
    `start_trial` and the others) accepts its file name too, which keeps
    pointing at the same file; prefer names to stored ids, especially for
    `delete`.

Downloading, uploading, archiving and formatting need the display to be off:
call `dev.stop()` first, otherwise the controller refuses with a
`CommandError`.

`download`, `manifest()` and `archive()` read the card in blocks of up to
4096 bytes, one reply each. `archive()` builds its ZIP here, from the
manifest files and every pattern. If the card's files change while they are
read, the read starts again.
Give the pattern by name: if the card's files change during the read, the
library looks the name up again and reads again. An id is a position in the
list of names, so a read by id fails with `ProtocolError` instead.

Each block has 30 s for its reply. If no whole reply comes, the read ends
with `DeviceTimeout`; the library does not ask for the block again. One
possible cause is a reply the controller dropped because USB did not take
it within a second (this program read nothing for a while and the buffers
were full). The connection can be used again: start the read again, and
give a pattern by its name, because its id may have changed meanwhile. If
it happens again, look at the link counters (`dev.diagnostics.link_counters()`,
`replies_dropped`) and at the connection.

A pattern must have the controller's columns. Firmware with
`Feature.LARGER_PATTERN` also plays a pattern with more rows than the
controller drives (a 4-row pattern on an arena set to 2 rows): it sends the
first rows. `upload` refuses a file the controller would not play, and it
stores a taller `Pattern` as it is, without fitting it.

## Streaming frames from the computer

`stream_image()` displays one image immediately, without the SD card:

```python
dev.stream_image(image, gray_level=GrayLevel.GS2)
dev.stream_image(rig_image, arena=Arena.preset("G6_3x10"))   # fitted
```

`stream_frame(payload)` sends a frame payload you encoded yourself
(`pattern.stream_payload(i)`). Each frame is one USB transfer of 1-10 KB,
depending on the arena size and gray level. To send frames at a fixed rate,
use host-paced playback (next section).

Frames can also live in the panels' own memory: `show_panel_frame(i)` shows
one. (The controller command that played a run of them by itself, 0x3B, is
retired.)

## Host-paced playback

Here the computer decides when each frame is shown, either from a sequence
prepared in advance or chosen live, for example from a tracking system.

```python
dev.show_pattern(4)
report = dev.play_frames(range(200), fps=200)              # frames of an SD pattern
report = dev.play_images(images, fps=120)                  # streamed images
print(report)    # e.g. "200/200 frames at 200/s in 1.00 s; skipped 0, late 0; ..."
```

**In the background.** `start_frames()` and `start_images()` take the same
arguments and return a [`Playback`](api.md#arena_interface.playback.Playback)
while the frames play in a separate thread:

```python
with dev.start_frames(range(200), fps=200) as player:
    while player.running:
        print(player.progress, "of", player.total)   # your script keeps working
        time.sleep(0.1)
report = player.report       # or player.wait() / player.stop()
```

Your script may keep using the device meanwhile; each of its commands delays
the next frame slightly, and the report shows the effect. `wait()` re-raises
any error the playback hit (for example `DeviceDisconnected`).

**Live (closed loop).** `pace()` is a fixed-rate clock; send whatever frame
you choose on each tick:

```python
pacer = dev.pace(200, duration=10)
for tick in pacer:
    dev.show_frame(frame_from_tracker())     # or dev.stream_image(...)
print(pacer.report)
```

Each [`Tick`](api.md#arena_interface.playback.Tick) has its slot number, due
time and lateness; `tick.skipped` says how many slots were skipped just
before it, so you can catch up.

### Timing and late frames

Frames are scheduled against a fixed clock, so errors do not accumulate. The
scheduler sleeps until just before each slot and then waits the last fraction
of a millisecond actively, which gives sub-millisecond timing on Linux, macOS
and Windows (Python 3.11+).

When a frame cannot be sent on time (the computer or the controller was
busy), `late="skip"` (the default) drops frames whose slot has passed, so the
sequence keeps its schedule and length; `late="send"` sends every frame,
possibly late, so the sequence runs long. Either way:

- the [`PlaybackReport`](api.md#arena_interface.playback.PlaybackReport) gives
  frames sent, skipped and late (more than half a frame period after their
  slot), and median, 99th-percentile and worst lateness;
- falling behind is logged on `arena_interface.playback` (at most one line
  per second);
- `play_frames(..., verify=True)` reads the controller's log afterwards and
  reports how many frame changes actually reached the panels (`displayed`,
  to compare with `changes`) and how many were replaced unseen. A frame
  is shown at the next refresh after its command, and its record is written
  then. So after the last frame the check waits for that frame's own
  record: three refresh periods and 10 ms at most. Only records that fit
  the run are counted, in its order; the record of a frame asked for just
  before the run (the first frame of a pattern given with `pattern=`) is
  not one of them. A record that comes later than the wait is not counted:
  `displayed` is then below `changes` although the frame was shown.
  Records that the controller's log lost (a warning is logged) are missing
  in the same way. The check says what the controller recorded; it cannot
  show more than that.

### How fast?

A frame is displayed only if it stays in place for at least one refresh of
the controller (`dev.refresh_rate`), so keep `fps` below the refresh rate; a
`PerformanceWarning` is issued if it is too close. The refresh rate is the
operating mode's: 400 Hz, for GS2 and GS16 content alike. Pass
`refresh_rate=` to the playback functions to change it first, but note that a
refresh rate set from the computer stays in force (for all content) until the
controller restarts or an operating mode is set, and that the controller
takes only some rates (see [Display settings](#display-settings)).

Frames of an SD pattern also wait for the controller to read them from the
card. That usually takes under 2 ms but occasionally stalls, so close to the
refresh rate a frame can now and then be replaced unseen; `verify=True` shows
it. Measured limits are in the
[protocol reference](PROTOCOL.md#refresh-rate-and-measured-performance).

## Brightness

Brightness is a **range** from 0 to 6. Range 0 is full brightness and each
step halves it: range 1 is 1/2, range 2 is 1/4, and range 6 (the dimmest) is
1/64.

| What | How |
|---|---|
| All pixels on | `dev.all_on(3)`. The controller keeps the range for later `dev.all_on()` calls; after it starts, the range is 2. |
| A pattern you build | `Pattern.from_frames(frames, brightness_range=1)`: one range for all frames, or one per frame. The default is 2. |
| A trial from the SD card | The ranges stored in the pattern, or `dev.start_trial(..., brightness_range=4)` for this trial only. |
| Streamed images | `dev.stream_image(image, brightness_range=0)`, `dev.play_images(...)`. |
| Frames in the panels' memory | `dev.show_panel_frame(index, brightness_range=2)`. |

```python
dev.all_on(6)                                   # the dimmest
dev.start_trial("grating", frame_rate=60)       # at the pattern's own ranges
dev.start_trial("grating", frame_rate=60, brightness_range=0)   # full brightness
```

The steps are nominal. What a panel emits at a range depends on the panel
firmware and the panel display mode (the dimmest ranges need panel firmware
that supports them); measure it if the light level matters.

**Old pattern files.** Files written before the range store a duty (1-255) in
its place. The controller refuses to play one (error `CE 12`) unless the trial
names a range, and `dev.patterns.upload()` refuses to put one on the card. To
convert a file, read it with a range and save the result under a **new name**,
so that the original stays:

```python
old_bytes = Path("grating.pat").read_bytes()
pattern = Pattern.from_bytes(old_bytes, brightness_range=2)
Path("grating_range2.pat").write_bytes(pattern.to_bytes())
dev.patterns.upload("grating_range2.pat", pattern)
```

Reading with `brightness_range=` gives every frame that one range; the bytes
the file stored are not kept. Limits of what can be detected:

- A duty of 6 or less looks like a range. Such an old file is not refused by
  anything: it plays, at the range its duty happens to name.
- `dev.patterns.info(name).old_file` looks at one byte (frame 0, panel 0). A
  duty elsewhere in the file shows only when that frame is loaded.
  `Pattern.from_bytes()` and `dev.patterns.upload()` look at every panel of
  every frame.
- A file whose panels differ in range within a frame is valid for the
  controller, but `Pattern` keeps one range per frame: `Pattern.from_bytes()`
  refuses it unless you name a range.

**Firmware.** The range needs firmware that advertises `Feature.RANGE`
(`dev.supports(Feature.RANGE)`). On older firmware, which reads the same byte
as a duty, the display commands that carry a range and `patterns.upload()`
raise `UnsupportedCommand` and nothing is sent.

## Display settings

### Operating mode

The operating mode says how the arena runs. One mode sets how the panels
present a frame, the refresh rate and what an error does, together.

| Mode | Panels | Refresh rate | On an error |
|---|---|---|---|
| `OperatingMode.STANDARD` (after a start) | show each frame once | 400 Hz | error glyph, then dark |
| `OperatingMode.TWO_PHOTON` (2P imaging) | light on a trigger | 400 Hz | dark, no glyph |

```python
dev.operating_mode                           # OperatingMode.STANDARD
dev.stop()                                   # a mode is set while the display is stopped
dev.operating_mode = OperatingMode.TWO_PHOTON
status = dev.operating_mode_status()         # OperatingModeStatus
status.refresh_rate, status.dark_on_error    # (400, True)
```

- The controller takes a mode only while the display is stopped (after
  `stop()` or `all_off()`). During a display it refuses, with `CommandError`
  "stop the display first", and the display runs on. So the mode never
  changes under a run. (The refresh rate can still be set during a display.)
- The mode stays in force until the controller restarts, which selects
  `STANDARD`.
- In `TWO_PHOTON` an error that would show the error glyph (an unknown
  command, a pattern that cannot be loaded, a frame that does not exist)
  makes the arena dark instead, so no glyph light reaches the sample. The
  error is still raised here (`CommandError`) and is in the telemetry. A
  command the controller only refuses (a refresh rate it cannot make, a
  brightness range above 6) changes nothing in either mode: the display runs
  on.
- `OperatingMode.STANDARD` has the value 0. Test `dev.operating_mode is None`
  for custom settings, not its truth.
- `dev.panel_display_mode` of earlier versions was removed. Reading or
  setting it raises `AttributeError`.
- `operating_mode_status()` also reports the controller's send clock
  (`metronome_hz`), the panel pairs sent per frame, the brightness range of
  `all_on()` and the board the firmware was built for.
- The firmware must advertise `Feature.MODES` (`dev.supports(Feature.MODES)`);
  otherwise these raise `UnsupportedCommand` and nothing is sent.

### Refresh rate

```python
dev.refresh_rate                 # Hz at which the frame is re-sent to the panels
dev.refresh_rate = 500           # until the controller restarts or a mode is set
dev.frames_sent                  # frames pushed to the panels; reset_frames_sent()
```

The operating mode sets the refresh rate, and most work needs no other. The
controller sends the panels of a frame on the ticks of an 8000 Hz clock, so it
takes only a rate that divides 8000 and leaves one tick for each pair of
panels: on a 20-panel arena 400, 500 or 800 Hz, but not 300 (does not divide)
or 1000 (8 ticks for 10 pairs). It refuses any other rate with `CommandError`
and changes nothing; the playback functions check their `refresh_rate=`
before they show anything and raise `ValueError`. After another rate than the
mode's is set, `dev.operating_mode` reads `None` (the settings are no longer
the mode's); setting a mode restores its rate.

The library has no command for the panels' own display mode (one-shot,
persistent, triggered, gated): the operating mode chooses it, and
`operating_mode_status().panel_display_mode` reports it.

## Analog and digital I/O

```python
io = dev.io
io.analog_out = 2500                         # mV, 0-5000; reads back from the DAC
io.load_analog_table([0, 2500, 5000])        # follows the frame index (1-21 levels)
io.set_analog_out_mode(AoMode.FRAME_NUMBER)  # 0 V first frame .. 5 V last frame
io.read_analog_in()                          # AnalogInputs(ain1_mv, ain2_mv, ...)
io.analog_out_status()                       # the converter: level, power-on default

io.dio_roles()                               # roles and levels of ports 1 and 2
io.set_dio_role(1, DioRole.OUT_PROGRAMMABLE)
io.set_digital_out(1, True)
io.read_digital()
```

Port 2 starts as the external-trigger input for the triggered and gated
panel modes; the controller refuses to drive it until its role is changed.

Four commands turn every output off before they begin, as `stop()` does:
a panel scan (`panels.scan`), a format of the card (`patterns.format_card`),
and programming or verifying a panel (`panel_firmware.program`, `.verify`).
A program that sets Analog Out or a digital output and then runs one of them
must set the output again afterwards. If Analog Out does not answer, the
command does not begin (status 1). This is firmware with wire format 2
(`b51c72e` and later).

`read_analog_in()` says whether each reading is calibrated (a calibration is
stored in the controller) and whether an input is at an end of its range.
`io.analog_calibration()` reads the stored calibration and
`io.read_analog_in_raw()` the converter's counts before calibration (firmware
with `Capability.AI_CAL`). Example 23 shows a loopback check.

### Calibrating an analog input

A calibration is two points, A and B. For each point, put a steady voltage
that you know on the input and give it to the controller, which reads the
input for 200 ms and holds the point. The commit checks the two points and
stores them in the controller, where they stay over a restart. Stop the
display first: the controller refuses every step while one runs.

A commit replaces the stored points, and the controller keeps no history.
Read the record first and keep it as a note: there is no command that writes
points back, so the way back to an earlier calibration is to calibrate
again. The held points belong to the controller, not to a program:
calibrate with one program connected, from one thread, and keep every other
program off the controller meanwhile. The library commits only points that
it sampled itself on this connection; points left from an earlier connection,
or changed with `send_raw`, are refused with `DeviceError` before anything
is sent (sample both again). It cannot see a point that another program
replaced in the controller: it then finds out from the record after the
commit, and raises `ProtocolError` when the points are already stored.

```python
import time

from arena_interface import AnalogCalMethod, AnalogCalPoint, AoMode

io = dev.io
print(io.analog_calibration().channels[0])    # what is stored now: keep it
io.discard_analog_calibration(1)              # no point left from an earlier try
# A BNC cable from Analog Out to Analog In 1: the output's set value is the voltage.
io.set_analog_out_mode(AoMode.PROGRAMMABLE)   # the output follows analog_out
try:
    io.analog_out = 500
    time.sleep(0.1)                           # let the output settle
    a = io.sample_analog_calibration(1, AnalogCalPoint.A, 500)
    io.analog_out = 4500
    time.sleep(0.1)
    b = io.sample_analog_calibration(1, AnalogCalPoint.B, 4500)
    print(a.mean, a.sd, b.mean, b.sd)         # counts; a large sd: not steady
    cal = io.commit_analog_calibration(1, method=AnalogCalMethod.AO_COMMANDED)
    print(cal.channels[0])
finally:
    io.analog_out = 0                         # do not leave 4.5 V on the cable
```

The method says how the points were taken, and with it what the controller
accepts. It is stored with the points:

| Method | The voltage is | Points apart | Gain within |
|---|---|---|---|
| `DRIVEN` (the default) | a source on the input, read with a meter | 8 V or more | 3 % of nominal |
| `AO_METER` | Analog Out, read with a meter | 3 V or more | 3 % |
| `AO_COMMANDED` | Analog Out, its set value | 3 V or more | 5 % |

For each method the zero must be within 300 mV of nominal. A pair outside
these limits is a mistyped voltage, the wrong cable or a board fault: the
commit raises `CommandError`, and the stored calibration and the held points
stay as they were, so take the wrong point again and commit. A sample is
refused when the input is at an end of the converter's range (an open input,
or more than about 9.5 V); a new sample first drops the point it replaces, so
no point is then held for it. The two Analog Out methods need firmware with
`Feature.AI_CAL_SHORT_SPAN`.

The Analog Out methods are less exact than a driven source (`AO_COMMANDED`
is about 2 % off in gain). `commit_analog_calibration` therefore refuses,
with `DeviceError`, to replace a stored `DRIVEN` calibration with one of
them; pass `replace_driven=True` when that is what you want.

Readings in millivolts follow the calibration in force when they are read.
This also holds for the samples the controller took before a commit: read
what you need before you change the calibration.

`io.discard_analog_calibration(channel)` forgets the held points, and a
restart of the controller does too. `io.clear_analog_calibration(channel)`
erases the stored points: the input then reads with the nominal values of
the circuit and reports itself as not calibrated.
`io.set_analog_deadband(channel, mv)` sets the band around 0 V that
closed-loop control reads as 0 (0 to 2000 mV); it is stored at once, with or
without points. Closed-loop control uses the deadband of Analog In 1; the
one of Analog In 2 is stored and not used. Each of these returns the
calibration record, and each checks that the record shows what was asked for
(`ProtocolError` if it does not).

### Samples the controller takes by itself

The controller samples both analog inputs, and on boards that measure it the
supply current, once a millisecond, also while a display runs. It keeps the
last 4096 samples (about 4 s). Read them in runs of up to 26:

```python
run = dev.io.analog_samples()                  # the latest 26
for s in run.samples:
    print(s.ain1_mv, s.ain2_mv, s.supply_ma)
more = dev.io.analog_samples(run.following)    # read on from there
if more.first > run.following:
    ...                                        # samples between are lost
```

With `Feature.AI_SAMPLER` the controller can also write the inputs to its
telemetry log, as the mean of each interval:

```python
dev.telemetry.drain()                                  # what is in the log is not of this run
config = dev.io.set_analog_in_config(True, False, log_hz=100)   # Analog In 1, 100 a second
assert config.recording                                # telemetry events are on
try:
    for event in dev.telemetry.events(duration=10):
        sample = getattr(event.record, "analog_sample", None)
        if sample is not None:                         # a StateKind.AIN_SAMPLE record
            print(event.record.t_us, sample.channel, sample.millivolts, sample.clipped)
finally:
    config = dev.io.set_analog_in_config(False, False)  # stop the logging
rest = dev.telemetry.drain()                           # the last samples of the run
print(config.log_lost, dev.telemetry.lost)             # both 0: no sample is missing
```

The samples come with the other telemetry records (see below), each with
the controller's time of the start of its interval. The log may hold
samples of an earlier run, also one of another program: empty it before you
start. Two inputs at 500 a second fill the telemetry log in a few seconds,
so read the log all the time while you record. Samples can be lost in two
places, counted apart: `log_lost` of the configuration counts samples the
controller could not write to its log in time, and `telemetry.lost` counts
records the log dropped because it was full before they were read.

The controller does not store this configuration, and it goes on logging
after your program has ended, until it restarts: send the configuration
after each connection and switch the logging off when you are done. Each
call with an active input starts a new run, also one that changes nothing:
samples the controller has not written yet are dropped and the counters
start at 0. To leave a running log alone, read `analog_in_config()` first.
A playback with `verify=True` reads the telemetry log for itself and would
drop the samples: it is refused while samples are logged. Play with
`verify=False` then, and count the frame records in the telemetry you read.

Always read on from `following`, the number after the last sample you have.
`next` is where the controller is, which can be far ahead. A full second of
samples takes 39 requests, so a reader that wants every sample must ask that
often and must check `first` of each reply: a long SD transfer or a panel
scan can hold the link for longer than the 4 s the controller keeps. A
sample that is "held" repeats the one before: the converter gave no value in
that millisecond.

### Digital IO 3 and 4

Boards with Digital IO 3 and 4 drive the two ports with one direction: both
are inputs (after a start) or both are outputs. `dev.io.dio34().present` says
that the firmware build drives them; a build that runs on two board
revisions cannot tell whether the connectors are there.

```python
io.set_dio34(Dio34Mode.INPUTS, edges3=DioEdge.RISING)   # record rising edges
io.dio34()                                   # direction, levels

io.set_dio34(Dio34Mode.OUTPUTS)              # both low
try:
    io.set_digital_out(3, True)
    io.set_pwm(4, 250, period_us=100_000)    # 25 % at 10 Hz, e.g. a heater
    io.pwm()                                 # duties, period, host timeout
    ...
finally:
    dev.stop()                               # dark, and every output off
```

Recorded edges come with the telemetry (`StateKind.DIO_EDGE`). The PWM is
for slow loads, and both ports share one period, one direction and one host
timeout: let one part of your program own the pair.

**Turn outputs off yourself.** An output stays as it is when the device is
closed, when a trial ends and when your program ends. `dev.stop()` sets every
output low (firmware with the brightness range; the PWM commands need that
firmware). The controller's host timeout is only a last line of defense: it
sets a PWM duty to 0 when the controller has received nothing from any
computer for the host timeout: 10 s after a start, `io.pwm().timeout_s`
gives the value in force, and `io.set_pwm_timeout(0)` turns the watch off.
Any command renews it, also one from a sampling thread and a streamed frame,
so it catches a computer that is gone, not a program that hangs while one of
its threads keeps talking. A level set with `set_digital_out` is not
watched at all. A load that can overheat needs its own cutoff.

After a `DeviceTimeout` on a command that sets an output, the output's state
is not known: read it (`io.pwm()`, `io.dio34()`) before you go on.

### I2C jack

`io.i2c_scan()` gives the addresses of the devices that answer on the
board's I2C jack (firmware with `Feature.QWIIC`). `io.i2c_transfer()`
writes to one of them and reads from it:

```python
if dev.supports(Feature.QWIIC) and 0x6A in dev.io.i2c_scan():
    # Read one register: write its number, then read, in one call.
    who = dev.io.i2c_transfer(0x6A, bytes([0x0F]), read=1)
    print(who.hex())      # "6c" for an LSM6DSOX motion sensor at this address
```

After a transfer that got no reply (`DeviceTimeout`), whether its bytes were
written is not known. The next transfer is sent at once; while the earlier
one is not over the controller refuses it (`CommandError`, "I2C bus busy").

Give the bytes to write as `bytes`, not as a number. A device that needs
time between a command and its answer (many temperature sensors) takes two
calls: `i2c_transfer(address, command)`, a wait as its data sheet says,
then `i2c_transfer(address, read=n)`. At most 45 bytes are written and 64
read in one call. The bytes go to whatever is plugged in: the library does
not know the device, and a write can change its settings.

## Telemetry: what the arena actually displayed

The controller logs every command it receives, every change of the displayed
frame and every state change, with microsecond timestamps, in a ring buffer
that survives software resets.

```python
from arena_interface import FrameRecord

dev.telemetry.drain()                              # discard older events
dev.start_trial(1, frame_rate=60, duration=2)
for event in dev.telemetry.events(duration=2.2):
    if isinstance(event.record, FrameRecord):
        print(event.time, event.record.index)
```

- `event.time` is wall-clock time (`time.time()`) of the controller's own
  timestamp, so it is more accurate than timing on the computer.
  `event.record.t_us` is the raw controller time.
- Records are only removed from the controller after they have been
  returned to you. Breaking out of a loop and starting another neither loses
  nor repeats events.
- Records written before the controller's last reset have `time=None`.
- Events lost because the ring overflowed are counted (`stream.lost`,
  `dev.telemetry.lost`) and logged.
- Times stay correct for records hours old: each record is dated from the
  next newer one. The controller's microsecond clock wraps every 71.6 minutes,
  so if it logged nothing for longer than that, the gap is ambiguous. The
  library resolves it from the controller's uptime when the boot record is
  among the records read; otherwise records before such a gap can be dated
  71.6 minutes (or a multiple) too late.

## Sampling at a fixed rate

`dev.sample()` calls any reading at a fixed rate:

```python
for s in dev.sample(dev.io.read_analog_in, rate_hz=100, duration=10):
    print(s.time, s.value.ain1_mv)
```

The schedule does not drift; readings that cannot keep up are skipped and
counted (`sampler.skipped`). Each reading is one USB round trip of about
1 ms, so a few hundred readings per second is the practical limit.

## Diagnostics and panel firmware

`dev.diagnostics` has the controller's health counters (uptime, loop and SD
timing, an estimate of the processor load, and what the previous boot was
doing when it last reset), the last CPU fault, SD card identity, debug-text
output and the panel SPI clock.

```python
if dev.supports(Feature.MODES):
    met = dev.diagnostics.metronome()  # the clock that sends frames
    print(met.frames, met.late_slots, met.skipped_frames)

if dev.supports(Feature.POWER_INPUT):  # boards with the USB-C power input
    power = dev.diagnostics.power_input()
    if power.contract:
        print(power.contract_mv, "mV")
    if power.current_fresh:            # otherwise the number is an old one
        print(power.supply_ma, "mA")

if dev.supports(FirmwareRecord(2)):
    rows = dev.active_rows()           # e.g. 2 of the 4 rows of the build
    print(rows.rows, rows.build_rows, rows.stored)
```

One firmware build drives an arena with fewer rows of panels than it was
built for. `dev.set_active_rows(2)` stores the number of rows in the
controller, where it stays over a restart: set it once for an arena, with
the display stopped. `dev.arena_shape` follows at once, and what the
controller knew of the panels is void: scan again with `dev.panels.scan()`.
`dev.clear_active_rows()` erases the setting (every row of the build).

On a board with the USB-C power input the controller starts Power Delivery
by itself and asks the source for its 5 V supply. `dev.diagnostics` can
change that: `request_power_source(position, ma)` asks for another current,
`stop_power_delivery()` and `start_power_delivery()` switch Power Delivery
off and on, `power_hard_reset()` has the source switch its power off and
on. An arena that runs on this input restarts on a hard reset, and can lose
its power when Power Delivery is stopped during a session (the controller
refuses that unless you pass `force=True`). Each call returns the status of
the moment. The negotiation with the source runs on after it: read
`power_input()` until `contract` is true or `pd_state` says why not, and
make no further request before that (the controller refuses it).

A controller that lost its power (a hard reset, a cable pulled) starts its
event log anew. After `dev.reconnect()`, call `dev.telemetry.restart()`
before you read the log again; without it the new records are taken for
ones already read. The two calls are not one step: a thread that reads the
log must be stopped before the reconnect and started after the restart.

Each of these calls is one request on the same link as the display commands,
and the controller records every command in its telemetry ring. Read them
before and after a trial, not at a high rate during one.

### The panels

`dev.panels` asks about the panels as a fleet: which ones answer, which
firmware they run, what they say about themselves, whether they received the
frames, and how warm they are. Panel numbers start at 1.

```python
if dev.supports(Feature.PANEL_INVENTORY):
    inv = dev.panels.inventory()        # what the controller found; no panel is asked
    print(inv.absent)                   # e.g. (8,) when panel 8 does not answer
    for entry in inv.entries:
        print(entry.panel, entry.status_name, f"{entry.crc32:08X}")

    dev.stop()                          # a scan needs the display off
    inv = dev.panels.scan()             # look again, e.g. after reseating a panel

if dev.supports(Feature.PANEL_IDENTITY):  # and panels with current firmware, see below
    dev.panels.scan(PanelScan.IDENTITY) # then read every panel, in the background
    deadline = time.monotonic() + 60    # the sweep waits while a display runs
    while not (summary := dev.panels.identity_summary()).completed:
        if time.monotonic() > deadline:
            raise TimeoutError("the identity sweep did not finish")
        time.sleep(0.2)
    record = dev.panels.identity(3)
    if record.sweep_id == summary.sweep_id and record.label is not None:
        print(record.label.chip_id, record.label.serial)

if dev.supports(Feature.PANEL_REPLY_CHECK):
    before = dev.panels.reply_stats()
    ...                                 # run a trial
    after = dev.panels.reply_stats()
    print(after.checked - before.checked, after.bad - before.bad)
    print(after.bad_per_panel)
    for number, bad in enumerate(after.bad_per_panel, start=1):
        if bad:                         # one panel: its counters, its last bad reply
            print(dev.panels.reply_counts(number))

if dev.supports(Feature.PANEL_TAIL):
    for row in dev.panels.tail().rows:
        print(row.panel, row.temperature_c)
    print(dev.panels.tail_record(1))    # one panel: ages, last error, message counts
```

`dev.panels.diagnostics(n)` asks one panel for its own record: its
temperature, and counters of messages, dropped frames, error displays and
scan faults since the panel started. The controller asks the panel then, so
the display must be stopped and the controller's own work on the panels done
(`inventory().settled` true and `identity_summary().running` false). Only a
panel with current firmware may be asked: older panel firmware shows its
error display (PE04) on the question. A panel whose identity the controller
could read (`dev.panels.identity(n)`) has it. A panel that gives no valid
reply raises `CommandError`; the library has then sent the panels dark
frames, so that the panel does not lose your next message.

A panel keeps three settings of its own, which an identity sweep reads and
which you can also read from one panel at once: `dev.panels.scan_settings(n)`
(the scan mode and the on-times of the four LED banks),
`dev.panels.trigger_settings(n)` (the on-times for Triggered patterns and
the trigger edge) and `dev.panels.label(n)` (chip id, type, serial number,
date). The rules of `diagnostics` apply to them.

```python
if dev.supports(Feature.PANEL_WINDOWS):   # and panels with current firmware
    dev.stop()
    before = [dev.panels.scan_settings(n) for n in range(1, 21)]   # keep these
    print(before[2].active_windows)     # ns, one per LED bank
    done = dev.panels.set_scan_table(
        1, 20, PanelScanMode.BANK_WINDOWS, (7700, 9900, 16100, 11300)
    )
    if not done.ok:
        print(done.failed)              # {panel: PanelWriteResult.NO_REPLY, ...}
```

`set_scan_table`, `set_trigger_table` and `set_label` write to a range of
panels (a label to one panel); `erase_scan_table`, `erase_trigger_table`
and `erase_label` take the stored setting away. A table is in force until
the panel restarts unless you pass `store=True`. The controller reads every
panel back and reports one result a panel: the call returns also when panels
did not take the setting, so check `ok` or `failed`. One window is at most
45000 ns and the four together at most 48000. After a write, what an
identity sweep read of these panels is void: sweep again.

The scan mode says how the table is used. With
`PanelScanMode.BANK_WINDOWS`, for panels with four types of LED, each bank
is lit in its own window. With `PanelScanMode.ONE_TYPE` all columns are lit
in every window, so an LED is on for the sum of the four.

`set_trigger_table` sets the trigger edge with the table, every time, so
you say which: `rising_edge=True` or `rising_edge=False`. Whether the table
fits your microscope is yours to check: the row a trigger starts takes the
sum of the four windows plus 0.2 µs for each lit bank, 0.7 µs for each dark
one and 0.07 µs, and starts about 1 µs after the edge; all of it must fit
the turnaround gap. Set the table while no Triggered pattern is displayed.
A panel that restarted without a stored table, or whose stored table
cannot be read, goes back to the derived table and the falling edge and
lights as if nothing were wrong, so read the panels before every Triggered
display:

```python
want = (1000, 2000, 0, 0)
for n in range(1, 21):  # the 20 panels of a 2 x 10 arena: every panel of yours
    now = dev.panels.trigger_settings(n)
    if not (now.applied and now.table_set and now.rising_edge
            and now.windows == want):
        raise RuntimeError(f"panel {n} is not set up for this rig: {now}")
```

Nothing brings back what a panel held. Read the panels and keep what you
read (the tables, and above all the labels) before you change or erase a
setting; a write to twenty panels that goes wrong halfway is put right
from that record, panel by panel. A panel whose result is not `OK` is not
known to be as before: `STORE_FAILED` is the panel's report that its last
store or erase failed (the table is then usually in force, and its flash
may hold the old record, the new one or neither), and after `NO_REPLY`
nothing is known. The same holds for every panel of the range when the call
ends with `DeviceTimeout` or `ProtocolError`. Read such panels before you
write again. And let one program at a time
write to the panels: the controller does not tell two writers apart, and
the reply to a write names its range and nothing else.

The controller looks for the panels by itself after a start, and reads their
firmware fingerprints one panel at a time while nothing is displayed:
`inv.settled` is False until both are done. That work waits while a display
runs, so wait for it with a time limit. While it runs, the reply to any
command can take a few seconds (one step on a panel that does not answer
takes about 3.4 s), longer than the one second most commands wait: poll
`inventory()` until it is settled before you start other work on an arena
that was just connected. A fingerprint is compared with the panel image
stored on the controller (see `dev.panel_firmware`); without a stored image
the status is `FW_NO_REFERENCE` and only equal or different fingerprints can
be told apart. Programming a panel does not change the inventory: scan with
`PanelScan.FINGERPRINT` afterwards.

`PanelScan.IDENTITY` asks every panel that answers for three pages about
itself. Only panels with firmware that knows these queries answer them: a
panel with older firmware shows its error display (PE04) instead. The
controller's feature list says what the controller can do, not what the
panels run, so use this on arenas whose panels you know.

The reply check counts, for every block sent, whether the panel confirmed the
block before. `stats.bad` counts the replies the firmware treats as errors:
the panel took no block, nothing came back, or it confirmed something else.
A bad reply says the exchange with that panel failed once; it does not say
what the panel showed. Replies after the short blocks that play a frame from
the panels' own memory are counted apart (`stats.psram_unsettled`): the
firmware does not treat them as errors yet. The counters cannot be brought
back after `set_reply_check(clear=True)`, so compare two readings instead.
Temperatures and status flags arrive with the replies, so `tail()` is
current only while frames are sent.

`dev.panel_firmware` stores a panel firmware image on the SD card, then
programs and verifies panels one at a time, by panel number (the first panel
is 1, as on the panel map). The display must be off. The file to upload is
the image followed by a footer of 32 bytes: the magic `G6PANFW`, a version
text of 16 bytes, and the CRC-32 and the size of the image. The controller
programs and verifies with such a file only ("bad footer magic" or "footer
size mismatch" otherwise). `verify(n)` asks the panel for the CRC-32 of the
firmware it runs, over the length in the stored file's footer, and compares
it with the CRC in that footer; the bytes of the stored file are not read for
it. `matches` is False also when nothing could be compared (no image, a file
without the footer, a panel that does not answer), and `message` holds the
controller's text. `program(n)` sends the image to the panel, which takes it
only when its CRC is the footer's ("staged CRC mismatch" otherwise). So
check a file before you upload it (the CRC-32 of the image against its
footer, as `examples/16_panel_firmware.py` does). A match says that the
panel's firmware has the footer's CRC over the length the footer names: a
panel that runs a longer image with the same beginning matches too. By the
source of the panel's updater (read, not measured) it writes only the
sectors of its firmware that differ from the image, so programming a panel
with the image it already runs writes none of them.

## Errors

All exceptions derive from `DeviceError`.

| Exception | Meaning | What to do |
|---|---|---|
| `CommandError` | The controller refused a command. `.status` and `.message` say why. | Check the message; `ErrorCode.DISPLAY_ACTIVE` means stop the display first. |
| `UnsupportedCommand` | The firmware does not advertise this feature. Nothing was sent. | Check `dev.supports(...)` first, or update the firmware. |
| `DeviceTimeout` | No answer in time. Also a `TimeoutError`. | Retry; if it persists, reset or replug. |
| `TransferStopped` | `stop()` in another thread ended this upload or read of the card. The Stop was sent (`stop_error`: what it failed with, else `None`). An upload was canceled (`cancel_error`). `unanswered` is the opcode of a command that had got no reply and may have run: after a commit (`0x8B`) the file may be in place. | Start the transfer again. |
| `DeviceDisconnected` | The connection was lost; the device is now closed. | `dev.reconnect()`. |
| `NoFreeRequestNumber` | No reply was taken for 254 commands in a row, so the connection is ended and this command was not sent. The device stays open for a Stop; the display and the outputs stay as they are. | `dev.stop()` (always sent), then find out why the controller does not answer and `dev.reconnect()`. |
| `DeviceNotFound` | No controller found, or the port could not be opened. | See [troubleshooting](getting-started.md#troubleshooting). |
| `ProtocolError` | The device sent malformed data. | Report it; usually a firmware mismatch. |

Invalid arguments (a frame index out of range, a pattern with the wrong
size) raise `ValueError` or `TypeError` before anything is sent. The library
checks the cases that would otherwise make the controller show an error code
and stop the display.

## Timeouts

Ordinary commands wait 1 s for an answer. Slower commands get longer limits:
SD-card operations 30 s, a piece of an upload 5 s and its commit 10 s,
programming or verifying a panel 60 s, and formatting the card 180 s.

A `DeviceTimeout` does not say whether the controller carried out the
command: the request or the reply may be the one that was lost. Read the
state back before you repeat a command that changes something.

Nothing else is needed after a timeout. Every command carries a request
number, which the controller copies into its reply. A reply that comes
after its time limit carries the number of a request that no longer waits:
the library drops it and counts it. The next command is sent at once.
`dev.stop()` after a timeout is sent at once too, and is confirmed by its
own reply only.

There is one limit to this. A time limit alone does not free a request
number: the reply can still come. There are 255 numbers. When no reply was
taken for 254 commands in a row, the connection is ended: every further
command raises `NoFreeRequestNumber` and is not sent, until you close the
connection and open it again (`dev.reconnect()`). Two commands are sent all
the same, always: the Stop of `dev.stop()`, which turns every output off,
and the ALL_OFF of `dev.all_off()` and `dev.close()`, which blanks the
arena. The first of them is confirmed by its reply as always. After it
every request number may be owed a reply, and no reply can be taken for a
further one: it is sent, and after its time limit it raises `DeviceTimeout`,
sent and not confirmed.

So do not go on through one timeout after another. When commands time out,
send `dev.stop()`: a Stop that times out was sent all the same, and only
not confirmed. Then `dev.reconnect()` and stop again, to have it confirmed.
A reconnect first would not help: it needs the controller's replies before
it returns. The library's own repeats are few (an upload sends a piece or
its commit a second time); a loop of your own that catches 254 timeouts in
a row gets to the limit, after more than four minutes at the usual time
limit of 1 s, and sooner with a shorter one. A reply that comes after its
time limit is dropped and does not count as taken, so time limits that are
all too short get there as well; the error then says how many replies were
dropped.

The same holds after a write that did not end (`DeviceTimeout`, "write to
... timed out"). How much of the command went out is then not known: the
port may have taken all of it, and the controller may have run it. A
command that was cut is not run: the first byte of the next command ends
it, and that command is run. The connection stays open. Read back what the
command would have changed.

An upload repeats what is safe to repeat by itself: a piece whose reply did
not come is sent again (the controller does not write it twice), and so is
the commit (the controller answers with the check sum of the commit it
did). When the commit gets no reply twice, the `DeviceTimeout` says that
whether the file is in place is not known: upload again. While an upload is open the controller runs only Stop, the upload
commands and reads; it refuses anything else with
`ErrorCode.UPLOAD_OPEN` and changes nothing. When the library meets that
refusal with no upload of its own (another program left one open), it
cancels that upload, logs a warning and sends its command again. An upload
you begin yourself with `send_raw` is such an upload to the library: the
next ordinary command that the controller refuses for it ends it.

Closing sends ALL_OFF. If the controller does not answer, a warning is
logged that ALL_OFF was not confirmed. It is sent on a connection that
is ended too.

Two counters say what the link dropped since the port was opened:
`dev.stale_replies`, replies to an earlier request, and
`dev.discarded_bytes`, bytes that were no frame. The controller's own counts
are `dev.diagnostics.link_counters()` (commands run, bad frames, unfinished
frames, commands refused, bytes outside frames, replies sent, replies
dropped because the program did not read them for 1 s).

## Threads

A `Device` may be shared between threads. Each method is atomic: the wire
protocol allows one request at a time, and the device serialises them, so a
thread just waits while another's request is in progress. Multi-step methods
(such as `patterns.upload`) hold the lock for their whole sequence. A sequence
of calls in your own code is not atomic; use your own lock if another thread
must not interleave. Event streams and samplers release the lock between
polls, so other threads can send commands while they run.

A file transfer (`patterns.upload`, `download`, `archive`, `manifest`, a
panel firmware image) holds the lock from its first command to its last,
which can be minutes. `stop()` does not wait that long: called in another
thread, its Stop goes out before the transfer's next command, sent by the
thread of the transfer, and the transfer ends there with `TransferStopped`.
An upload is canceled after the Stop, and the card is as it was, with one
exception: a commit that was sent and got no reply may have run, and the
file is then in place (`unanswered` on the error is the commit's opcode,
`0x8B`). An upload whose commit is done still gives a new file its name;
the Stop goes out right after it, before the names of the card are read
again, and a Stop that comes while they are read ends that reading (they
are read at the next look-up). The one command that is on the wire is waited for: milliseconds as a
rule, its whole reply time when the controller does not answer (up to 30 s
for a block of a file). `stop()` returns when the other thread lets go of
the device, which a transfer does right after its Stop (and the cancel of
an upload). A `close()` in another thread sends the Stop of a `stop()` that
waits before it closes, also of one that comes while it blanks the arena; a
`stop()` that comes after the port is closed raises `DeviceDisconnected`.
Other operations (a panel scan, panel programming, a format of the card)
are waited for as before.

After a `TransferStopped` with `unanswered == 0x8B`, read the file back
(`patterns.download`) and compare it before you upload again: the
controller no longer remembers what the commit did.

## Logging

The library logs through the standard `logging` module:

| Logger | Level | Content |
|---|---|---|
| `arena_interface.transport` | DEBUG | Every byte sent and received |
| `arena_interface.transport` | WARNING | Late replies to earlier requests, skipped |
| `arena_interface.transport` | WARNING | Bytes from the device that were no frame, skipped |
| `arena_interface.firmware` | INFO | Debug text printed by debug firmware builds |
| `arena_interface.streaming` | WARNING | Lost telemetry records |

```python
import logging
logging.basicConfig(level=logging.WARNING)
logging.getLogger("arena_interface.transport").setLevel(logging.DEBUG)
```

For a record of the traffic as bytes, give a function to `Device.open` (or to
`Transport`). It is called with every request, every reply, every frame the
controller sent unasked (text of a debug build) and everything that was
dropped:

```python
import json, time

def trace(kind: str, data: bytes) -> None:      # kind: "tx", "rx", "unasked", "drop"
    log.write(json.dumps({"t": time.time(), "kind": kind, "hex": data.hex()}) + "\n")

dev = Device.open(trace=trace)
```

The kinds are listed under
[`TraceHook`](api.md#arena_interface.transport.TraceHook). The function runs
inside the exchange: do not call the device from it, and keep it short,
because the time it takes delays the command (a display paced by the
computer writes about 8 kB per frame). Text that a debug build prints between
two commands is reported with the next command. Ports that are only probed
during auto-detection are not reported.

## Testing your own code

`Device.open(simulate=True)` connects to a
[`FakeController`](api.md#arena_interface.testing.FakeController), which
emulates the firmware: the same replies, error codes and side effects, an
in-memory SD card, the telemetry log and the I/O state. Pass your own
controller to configure it or to inject faults:

```python
from arena_interface.testing import FakeController, make_test_pattern

ctrl = FakeController(rows=4, cols=10, patterns={"a.pat": make_test_pattern(4, 10)})
with Device.open(simulate=ctrl) as dev:
    ctrl.analog_in = (1500, -200)          # what the inputs read
    ctrl.unplug()                          # the next command raises DeviceDisconnected
```

`dev.simulator` gives access to the controller of a simulated device. The
simulator does not render pixels.

## Testing the controller itself

A test of the firmware must send what the library refuses to build: a command
with a wrong length, a value out of range, a command the controller has to
refuse in its present state. `dev.send_raw(opcode, body)` sends the command
as it is and returns the reply as it is, whatever its status:

```python
reply = dev.send_raw(0x16, bytes([0x00]))    # SET_REFRESH_RATE, one byte short
reply.status, reply.text                     # 1, "Expected [03 16 hz_lo hz_hi]"
reply.frame                                  # the reply's bytes
```

Nothing about the command is checked. In particular the library does not
look whether the firmware has it, and an opcode a build does not know lights
the error pattern on the panels and ends a display. Use the ordinary methods
for everything else: they refuse such a command before it is sent.

The command goes out in a frame like every other, so the commands after it
stay in step whatever it holds. The command does what it says: a raw command
can also format the card or restart the controller.

### A strict exchange

Earlier versions had a second link for test programs (`StrictLink`), which
made a fault of every reply it could not place. It is gone on this branch:
its rules stood in for a request number, and the command frame carries one
in every reply. A test program reads `dev.stale_replies`,
`dev.discarded_bytes` and `dev.diagnostics.link_counters()` to see whether
anything was dropped on the way.
