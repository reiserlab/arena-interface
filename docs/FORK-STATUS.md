# Fork status

State of `reiserlab/arena-interface` (branch `fw-1.0-update`) against Will Dickson's
`arena-interface` at `2f0f248`, written 2026-12-30. The goal of the branch: bring the
library up to the G6 controller firmware that is about to become 1.0 (firmware branch
`claude/fw-modes-range-54bd3d`, commit `27107ae`), so that it can be the lab's one Python
interface. Nothing here has run against hardware. The code is at commit `6e29257`; this
note is the commit after it. It is kept out of the built documentation site (`exclude_docs`).

## What changed against upstream `2f0f248`

One commit per subject, oldest first, so that pieces can be offered upstream:

| Commit | Subject |
|---|---|
| `b18ae9b` | The feature list of GET_CONTROLLER_INFO (0xC2) is decoded; `Feature` flags; requests are gated on them (`UnsupportedCommand` before anything is sent) |
| `ad5d9e2` | The duty byte is gone: brightness is a range, 0 to 6 (ALL_ON, stream frames, pattern files) |
| `5066cf2` | PSRAM_PLAY (0x3B) removed (the firmware retired it) |
| `ec588fe` | `reconnect` checks the controller before it takes it over; gating happens with the lock held |
| `e5e3dcd` | Operating mode (0x1D, 0x1E); the refresh rate follows the firmware's rule |
| `ea37ff5` | `stop()` turns the outputs off, as the firmware's Stop does |
| `f833e31` | Command and reply bytes shared with the JavaScript tools (`tests/test_wire_vectors.py`) |
| `c3e506e` | Version record, active rows (0xD2), metronome (0x95), power input (0x9B), load |
| `f2c2fd8` | The panels as a fleet: inventory (0xD0, 0xD1), identity (0xDE), reply check (0xD4, 0xD5), tail (0xD8) |
| `36f263f` | A file of the card read in blocks (0x8C), the two manifests |
| `1012227` | A pattern with more rows than the controller drives is accepted |
| `c5bec7d` | Analog samples (0x97), calibration record (0xA7), Digital IO 3/4 (0xAE, 0xAF, 0xAA), PWM (0x92, 0x93), I2C scan (0xB0), metronome clear (0x94) |
| `b957c85` | A trace function is given all traffic as bytes; a port object of the caller is supported |
| `b99610a` | Staying in step after a failed exchange: a wait for a quiet line after a timeout, `resync()`, and a closed port where the next bytes cannot be understood |
| `6e29257` | `Device.send_raw`: a command as bytes, the reply as it is (for tests of the controller) |

Decisions that differ from upstream on purpose:

- **Older firmware is not a target.** A command that needs a feature bit raises
  `UnsupportedCommand` on a controller without it; there is no fallback to the duty byte.
  This is a policy, not a promise that nothing works there: an older controller still
  connects, and commands that need no feature bit are sent. On firmware without the range
  feature `stop()` only blanks the display; the outputs stay on. Two older reply layouts
  are still read: a 4-byte GET_ANALOG_IN reply and a GET_PATTERN_INFO reply without flags.
- **Nothing new is sent that a build may lack.** An opcode a build does not know lights
  the error pattern and ends a display, so every command added here names the feature bit,
  capability or flag it needs. This is about the controller: an identity sweep can still
  make panels with older panel firmware show their error display. `Device.send_raw` is the
  one way around the check, for tests of the controller.
- American spelling.

## Firmware commands

Covered: 77 commands, which is every command of the firmware's `commands.h` except those
below. "Covered" means: a function that builds the request, a decoder where the reply is a
record, a `Device` method, a reply from the simulated controller, and tests against it. It
does not mean tried on a controller. The 42 commands the bring-up test uses (list of
2026-12-30) are all covered.

Not covered:

| Opcode | Command | Why |
|---|---|---|
| 0xD9 | SET_PANEL_INFO | not yet done (writes panel labels) |
| 0xDC, 0xDD, 0xDF | panel bank and trigger windows | not yet done (0xDC reads; 0xDD and 0xDF write panel settings) |
| 0xD7 | PANEL_RAW | left out: bench builds only |
| 0xDA, 0xDB | LED scan | left out: provisional, bench only |
| 0x1B, 0x1C | SET/GET_PANEL_DISPLAY_MODE | names kept, never sent: the operating mode replaced them |
| 0x06, 0x71, 0x73, 0xC0, 0xC7 | dropped or reserved in the firmware | nothing to cover |

## What was not tested

- **Everything on hardware.** No serial port was opened; the tests marked `hardware` did
  not run. The tests use the simulated controller of `arena_interface.testing`, which was
  extended by hand from the firmware source, or scripted ports and bytes written by hand. Where the simulated controller and the
  firmware differ, the tests do not show it.
- The shared command and reply bytes (`tests/test_wire_vectors.py`) come from the
  JavaScript tools and their simulated controller, not from a controller.
- The measured timing tables in `docs/PROTOCOL.md` are from older firmware.

Checks at the head of the branch: `uv run pytest` (843 passed, 1 skipped, 19 hardware
tests deselected), `uv run ruff check .`,
`uv run mypy src` and `uv run mkdocs build --strict` pass.

## Open questions (for Michael)

1. **uv or pixi.** The library uses uv; the lab's other repositories use pixi.
2. **Two simulated controllers.** Python here (`arena_interface.testing`), JavaScript in
   webDisplayTools. Keep both, or make one the reference and drive it from both sides
   (the bring-up already talks to the JavaScript one through a Node process).
3. **Name.** Package `arena_interface`, repository `arena-interface`: keep, or rename for
   G6.
4. **What to offer upstream**, and when to tell Will about the fork.
5. **Places where firmware and JavaScript disagree** (the library follows the firmware;
   read in webDisplayTools at `b8a3c5a`, branch `claude/bringup-lab391`):
    - `pat-encoder.js` writes duty 128 into new patterns, and `decodePatternInfo` calls
      the stored byte `dutyCycle`. The firmware reads it as a range and refuses a pattern
      whose byte is above 6 (error 12, old pattern) unless the trial gives a range.
    - The JavaScript feature-name table stops at bit 17, and JavaScript and `wire.py` read
      at most 4 feature bytes.
    - `wire.py` `frame()` allows 253 parameter bytes; the firmware takes 48 (its largest
      length byte is 0x31, which counts the opcode).
    - The JavaScript simulated controller marks an absent panel as "asked" and reports 20
      panels before any identity sweep (firmware: not asked, count 0); it reports Analog
      Out 1234 mV where the DAC step gives 1233.
    - The JavaScript analog-calibration example has `source` 0 with valid channels, and
      its decoder does not name flags bit 6 (channel 2 repeat).
    - Seen when the library ran against `rig/bringup/sim_server.js`: the JavaScript
      simulated controller does not know GET_REFRESH_RATE (0x17), has no manifest files
      for 0x8C, and answers `[02 16 00]` (SET_REFRESH_RATE, one byte short) with "refresh
      rate must not be 0" where the firmware answers "Expected [03 16 hz_lo hz_hi]".
6. **Library choices to confirm:** range 2 as the default for patterns made by the library;
   a stored value 1 to 6 cannot be told from an old duty value; `PanelDisplayMode` stays
   as the type of the panel display mode in the operating-mode record, and can no longer
   be set by itself; PWM needs both the PWM and the range feature bit (older builds had
   the two PWM opcodes the other way round).

## Known limits and follow-ups

Transport and device:

- The protocol has no request number, so a reply that comes after its time limit could be
  taken for the reply to a later request with the same opcode. After a timeout the library
  now waits for a quiet line and then for the answer to a request of its own, the marker
  (up to 5 s): the controller answers in order, so that answer proves the earlier replies
  have come. A `Device` has two markers, GET_FIRMWARE_VERSION and GET_HEALTH (both leave
  an LED scan running), and sends the one whose command did not time out itself, so the
  answer cannot be the late reply. If a marker is not answered, the next command sends
  the other one (a controller that was away for a moment never saw the first). What
  remains: with both markers unanswered every command fails until one is answered or
  until `reconnect()` (`stop()` is sent all the same, and so is ALL_OFF at closing; a
  marker sent before such a command proves nothing about it, so another follows); when
  part of a reply came and the rest does not follow, the connection is closed, because
  that rest could later be read as replies; firmware that does not report
  its version has one marker only (GET_CONTROLLER_INFO), and so has a `Transport` given
  one `marker=`: when no marker can serve, the quiet line is all the library goes by, as
  before (and that marker stays out of use from then on, since a late reply of its
  command would pass for its answer), and so it is for a `Transport` without any; a recovery takes 0.3 s and more, in
  which other threads wait; any command, the marker too, renews the PWM host timeout and
  ends a block read. The write commands for active rows and the analog calibration also
  check their own reply against what was asked. A request number in the firmware would
  still be the better fix.
- The analog calibration has no owner in the controller: it holds one pair of points for
  each input, and a commit stores what is held. The library commits only points it
  sampled on its own connection, but a second connection or program can replace a point
  between the sample and the commit; the library then sees
  it only in the record after the commit, when the points are stored. Calibrate with one
  program connected. A commit that carries the counts it expects would close this in the
  firmware. A stored calibration cannot be put back (no command writes points).
- A controller that lost its power starts its event log anew, and the library cannot tell
  that from a reset: the program must call `telemetry.restart()` after the reconnect and
  before any read of the log. A boot number in the telemetry reply would let the library
  do it by itself.
- A timeout on a set command leaves the outcome unknown.
- A write that times out, and a file transfer that breaks off after it was started (not
  one the controller refuses), close the connection: the next bytes could not be
  understood. Connecting again completes a short command that was cut off, not a stream
  frame or an upload.
- `reconnect()` opens a serial port by name; it does not work for a `Device` built on a
  port object of the caller.
- The trace function runs inside the exchange, so a slow one delays a display paced by the
  computer; text between two commands is reported with the next command; ports that are
  only probed are not traced.
- `Transport.close()` does not wait for an exchange in another thread (as upstream).
- `Device.send_raw` sends what it is given: nothing checks whether the build has the
  command.
- `reconnect(timeout)` is not a strict deadline.
- The telemetry cursor is kept across a power cycle: records of the new run whose numbers
  are below the old cursor are then skipped as already read.
- Background playback is not stopped by `Device.stop()`: the player's next frame turns the
  display on again. Stop the player first.
- `stop()` raises if Analog Out does not answer; the output then keeps its voltage.
- A block download holds the device lock for the whole file and has no overall deadline:
  another thread cannot send Stop until it ends.

Commands:

- No reader that follows the analog samples continuously (the caller pages with
  `AnalogSamples.following`); no helper that waits for a panel sweep to finish.
- Tail and reply records do not page (48 and 63 panels at most).
- Direction, period and host timeout of Digital IO 3/4 are shared by both ports; the
  library documents one owner and does not enforce it. The PWM host timeout is not a
  watchdog for a program that hangs while another program still talks to the controller.
- Upload checks the range byte of every row, which is stricter than playback.
- GET_ACTIVE_ROWS (0xD2) is not in the firmware's list of commands that leave an LED scan
  running; the library does not know about LED scans.

Reviews: every commit of this branch had a Codex review of the working tree before it was
made (standard and adversarial pass); what they found was fixed or is listed here. The
reports are local files (`.codex-review/`, not committed), so a fresh clone cannot check
this; the tests are what a clone can run.

Simulated controller: no edge records (kind 15); loopback samples use the present output
level; the PWM host timeout is evaluated at the next byte from the host; an SD transfer does
not refuse 0xD0 and 0x8C; QWIIC is off by default (a board without the jack), and the
analog calibration capability is too (a test turns it on); the simulated readings in
millivolts do not follow a stored calibration (they are the voltages a test sets), and a
simulated calibration sample has no noise; a logged analog sample is
the input at the start of its interval, not a mean, and samples are counted as lost only
after 2000 intervals with no byte from the host; a simulated I2C device is a file of 256
registers (an invention: it answers at once and never stretches a transfer); the simulated panel diagnostics record is built with the layout
the decoder reads (no record captured from a panel yet); the simulated USB-C negotiation
follows the firmware's states (the reply is the status of the moment, a further request is
refused while one runs), but the source has always answered by the next read of the power
input (`pd_source`: accepts, rejects, silent), and a hard reset does not restart the
simulated arena (`power_cycle()` does); SET_ACTIVE_ROWS and SET_ANALOG_CAL are not refused
during an SD transfer.

Commits: the I/O commit (`c5bec7d`) covers five command families and could be split before
it is offered upstream.
