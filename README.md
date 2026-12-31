# arena-interface

Python host library for the **G6 arena controller** (Teensy 4.1) over USB
serial. It replaces the JavaScript host library with a blocking, fully
type-hinted Python API for scripts and notebooks.

**Documentation:** https://willdickson.github.io/arena-interface/

```python
from arena_interface import Device, TrialMode

with Device.open() as dev:                       # finds the controller by USB id
    print(dev.firmware_version)                  # e.g. "12bba7e9 2x10 2026-11-02 main"
    dev.start_trial(1, TrialMode.OPEN_LOOP, frame_rate=60, duration=5)
```

## Features

- Every firmware command: display control, trials from the SD card,
  host-chosen frames, streamed frames, the SD pattern library, analog and
  digital I/O, diagnostics, the telemetry log and panel firmware updates.
- Patterns from pixel arrays (numpy arrays or nested lists): `.pat` files and stream
  frames for any arena preset or custom grid, byte-identical to the
  JavaScript tools.
- Host-paced playback of frame sequences (SD frames or streamed images),
  blocking, in the background, or live with a fixed-rate clock, with a
  timing report.
- An event stream of what the arena actually displayed, timed by the
  controller, and fixed-rate sampling of any reading.
- Closing a connection blanks the arena; commands the firmware does not
  support, or that would stop the display, are refused before sending.
- A simulated controller that behaves like the firmware, so everything runs
  without hardware.

Requires Python 3.11+ on Linux, macOS or Windows. Dependencies:
pyserial and numpy, installed automatically.

## Install

From a copy of this repository:

```bash
pixi install               # development environment (.pixi/); needs pixi, https://pixi.sh
```

or, into another environment:

```bash
pip install /path/to/arena-interface
```

On Linux, install PJRC's Teensy udev rules so your user can open the port;
see [Getting started](https://willdickson.github.io/arena-interface/getting-started/).

## Examples

`examples/` has 25 runnable scripts, a live matplotlib plot, webcam and
movie streaming with OpenCV, and a Jupyter notebook. Each accepts `--port` (default: auto-detect) and `--simulate`:

```bash
pixi run python examples/01_connect.py --simulate    # no hardware needed
pixi run python examples/06_trials.py                # the real controller
```

See [examples/README.md](examples/README.md) for the full list.

## Documentation

The documentation is published at
**https://willdickson.github.io/arena-interface/**: getting started, user
guide, examples, protocol reference and API reference.

Its source is in `docs/` and builds with MkDocs:

```bash
pixi run docs-serve                  # local preview at http://127.0.0.1:8000
pixi run mkdocs gh-deploy --strict   # publish to GitHub Pages
```

The wire protocol, including where the firmware and the JavaScript host
differ, is described in the
[protocol reference](https://willdickson.github.io/arena-interface/PROTOCOL/).

## Tests

```bash
pixi run test              # everything except hardware tests; no device needed
```

The tests use the simulated controller (`arena_interface.testing`) and also
run every example with `--simulate`.

Tests against a real controller are marked `hardware` and skipped by
default:

```bash
pixi run hardware-test
ARENA_LOOPBACK=1 pixi run hardware-test         # with an Analog Out -> In 1 cable
```

| Variable | Effect |
|---|---|
| `ARENA_PORT` | Serial port to use (default: auto-detect) |
| `ARENA_NO_DAC=1` | Skip analog-output tests (unit without a working DAC) |
| `ARENA_LOOPBACK=1` | Run the loopback linearity test (needs the cable) |
| `ARENA_ALLOW_RESET=1` | Run the test that reboots the controller |
| `ARENA_RANGE=n` | Brightness range 0 to 6 (6 is dimmest): no display the tests start is brighter, for a run with nobody at the arena |

**Analog Out is driven by the default run.** One test sets Analog Out to
programmable mode and to 0, 1.234 and 5 V, with or without `ARENA_LOOPBACK`,
and leaves it at 0 V in programmable mode: a lookup table that was loaded is
dropped and the mode that was set is not put back. Take equipment that must
not see 5 V off the Analog Out connector first, or run with `ARENA_NO_DAC=1`.

Three tests are skipped unless asked for:

- `ARENA_LOOPBACK=1` runs two tests that need one BNC cable from Analog Out to
  Analog In 1. They set Analog Out to levels from 0 to 5 V in programmable
  mode, read Analog In 1 and leave Analog Out at 0 V, as the test above does.
  Without the cable they fail.
- `ARENA_ALLOW_RESET=1` runs the test that restarts the controller and connects
  again (up to 20 s). This is the one test after which the refresh rate is
  not as it was: it and everything else that is not stored go back to their
  values after a start.

The hardware tests leave the arena dark (as long as the link holds), do not
change the refresh rate or Digital IO roles, and delete the temporary pattern
they upload (`zz_hwtest.pat`, which one test briefly renames
`00_hwtest.pat`), even if a test fails. They play only that pattern. If the
card already holds a file of one of these two names, or lists as many
patterns as the controller can, the run ends before it shows, writes or
removes anything, and it does not stop a display that runs. With
`ARENA_RANGE` the controller's remembered
all-on range is that range afterwards, until it restarts or another all-on
names one. The option bounds what the tests ask for: the glyph the controller
shows after an error has the firmware's own brightness, and no test asks for
something that is answered with it.

## Development

```bash
pixi run check && pixi run format      # lint and format (ruff)
pixi run typecheck                     # type check (mypy, strict)
pixi run docs                          # docs must build cleanly
pixi run ci                            # all of the above and the tests
pixi run build                         # wheel and sdist in dist/
```

Layout: `src/arena_interface/` (the library), `tests/`, `examples/`, `docs/`.
`reference/` holds the controller firmware, panel firmware and JavaScript
host sources the library was derived from (read-only). Project conventions
are in `CLAUDE.md`; progress is tracked in `docs/PLAN.md`.

## License

MIT, see [LICENSE](LICENSE). Copyright (c) 2026 Will Dickson.
