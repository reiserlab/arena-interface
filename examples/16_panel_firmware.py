"""Update the panels' own firmware through the controller.

Shows: panel_firmware.info(), upload() (with CRC check), verify() and
program(). Programming is only done when you ask for it with --program.
Requires: a controller with an SD card and a panel image file (--image), or
--simulate, which uses a dummy image. The display is stopped first.
"""

import argparse
import struct
import zlib
from pathlib import Path

from arena_interface import Device, DeviceError


def dummy_image() -> bytes:
    """A stand-in image with the 32-byte footer the controller reads.

    The footer: the magic ``G6PANFW``, a version text of 16 bytes, then the
    CRC-32 and the size of the image before it. The controller does not
    program or verify a panel with a file that has no valid footer.
    """
    app = bytes(8192)
    footer = b"G6PANFW\0" + b"sim-1.0".ljust(16, b"\0")
    return app + footer + struct.pack("<II", zlib.crc32(app), len(app))


def check_image(data: bytes) -> None:
    """Stop unless the file is an image with a footer that fits its bytes.

    The controller stores any file. It reads the footer when it programs or
    verifies, and only the panel checks the bytes, when it is programmed.
    """
    app, footer = data[:-32], data[-32:]
    if len(data) <= 32 or footer[:7] != b"G6PANFW":
        raise SystemExit("Not a panel image: the footer (magic G6PANFW) is missing.")
    crc, size = struct.unpack("<II", footer[24:])
    if size != len(app) or crc != zlib.crc32(app):
        raise SystemExit("The image does not fit its footer (size or CRC-32).")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial port (default: auto-detect)")
    parser.add_argument("--simulate", action="store_true", help="use fake device")
    parser.add_argument("--image", type=Path, help="panel firmware image to upload")
    parser.add_argument("--program", type=int, metavar="PANEL", help="flash this panel")
    args = parser.parse_args()

    with Device.open(args.port, simulate=args.simulate) as dev:
        dev.stop()
        fw = dev.panel_firmware
        print(f"Stored image: {fw.info() or 'none'}")

        image = (
            args.image.read_bytes()
            if args.image
            else (dummy_image() if args.simulate else None)
        )
        if image is None:
            print("Pass --image FILE to upload a panel image.")
            return
        check_image(image)
        crc = fw.upload(image)
        print(f"Uploaded {len(image)} bytes, CRC-32 0x{crc:08x}: {fw.info()}")

        panel = args.program or (1 if args.simulate else None)
        if panel is None:
            print("Pass --program N to flash panel N (the first panel is 1).")
            return
        print(f"Before: {fw.verify(panel)}")
        try:
            print(f"Programming panel {panel}: {fw.program(panel)}")
        except DeviceError as exc:
            # The flash may have taken all the same: look before another try.
            print(f"Programming panel {panel} failed: {exc}")
        after = fw.verify(panel)
        print(f"After:  {after}")
        if not after.matches:
            # Also when nothing could be compared: the message says which.
            raise SystemExit(
                f"Could not confirm that panel {panel} runs the image: {after.message}"
            )


if __name__ == "__main__":
    main()
