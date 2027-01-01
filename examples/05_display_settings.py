"""Read and change the display settings.

Shows: operating_mode, operating_mode_status(), refresh_rate, all_on(),
stop(), frames_sent and reset_frames_sent().
Requires: a connected controller (or use --simulate).
Note: an operating mode and a refresh rate stay in force until the controller
restarts. This example puts the mode back as it was, and does not change it
when custom settings are in force (setting a mode would replace them).
"""

import argparse
import time

from arena_interface import Device, Feature, OperatingMode


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial port (default: auto-detect)")
    parser.add_argument("--simulate", action="store_true", help="use fake device")
    args = parser.parse_args()

    with Device.open(args.port, simulate=args.simulate) as dev:
        print(f"Refresh rate: {dev.refresh_rate} Hz")

        if dev.supports(Feature.MODES):
            status = dev.operating_mode_status()
            # STANDARD has the value 0, so compare with None, not by truth.
            name = "custom" if status.mode is None else status.mode.name
            print(f"Operating mode: {name}")
            print(f"  panels show a frame: {status.panel_display_mode.name}")
            print(f"  an error makes the arena dark: {status.dark_on_error}")

            if status.mode is None:
                # Settings changed since the mode was set (a refresh rate):
                # setting a mode would replace them, so leave them alone.
                print("  custom settings in force: the mode is left as it is")
            else:
                # A mode is set while the display is stopped. 2P imaging lights
                # the panels on a trigger and shows no error glyph.
                dev.stop()
                try:
                    dev.operating_mode = OperatingMode.TWO_PHOTON
                    now = dev.operating_mode_status()
                    print(f"Operating mode now: {now.selected.name}")
                finally:
                    dev.operating_mode = status.mode  # back as it was

        dev.reset_frames_sent()
        dev.all_on()
        time.sleep(0.5)
        print(f"Frames sent in 0.5 s of ALL_ON: {dev.frames_sent}")

        dev.stop()  # dark, and the outputs off
        print("Arena dark")


if __name__ == "__main__":
    main()
