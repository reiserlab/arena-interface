"""Capture the JavaScript/Python cross-check of webDisplayTools as test vectors.

Runs the real JavaScript wire modules and the simulated controllers of the
webDisplayTools bring-up (tests/rig-bringup-wire-helper.js, rig/bringup/sim_server.js)
on the requests of tests/test-rig-bringup.py, and writes what they encode and
decode to a JSON file. Read-only for webDisplayTools.

The file records the commit of the checkout, the files that differ from it
and the SHA-256 of every source file the capture runs, so a later run can
tell whether it has the same sources. The capture stops if one of them
changes while it runs.

usage: python -B make_wire_vectors.py <webDisplayTools checkout> <out.json> [date]
"""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

#: The files of webDisplayTools the capture runs.
SOURCE_FILES = (
    "js/arena-wire-g6.js",
    "js/g6-studio-wire.js",
    "js/g6-studio-sim.js",
    "js/pat-encoder.js",
    "rig/bringup/link.py",
    "rig/bringup/sim_server.js",
    "rig/bringup/wire.py",
    "tests/rig-bringup-wire-helper.js",
)


def _hashes(root: Path) -> dict[str, str]:
    return {
        name: hashlib.sha256((root / name).read_bytes()).hexdigest()
        for name in SOURCE_FILES
    }


def _exchange(request: bytes, reply: str, decoder: str, decoded: object) -> dict:
    """One exchange of the file. ``ok`` is the reply's status byte, said twice."""
    return {
        "request": request.hex(" "),
        "reply": reply,
        "ok": bytes.fromhex(reply)[1] == 0,
        "js_decoder": decoder,
        "js_decoded": decoded,
    }


def main() -> int:
    root, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2])
    hashes = _hashes(root)
    node = shutil.which("node")
    if not node:
        print("Node.js is needed")
        return 1
    sys.path.insert(0, str(root / "rig" / "bringup"))
    import wire  # noqa: PLC0415
    from link import SimLink  # noqa: PLC0415

    helper = root / "tests" / "rig-bringup-wire-helper.js"

    def run(job: dict) -> dict:
        proc = subprocess.run(
            [node, str(helper)],
            input=json.dumps(job),
            capture_output=True,
            text=True,
            timeout=60,
        )
        if proc.returncode != 0:
            raise RuntimeError(proc.stderr)
        return json.loads(proc.stdout)

    groups = []

    # 1. the page's simulated controller, panel 8 absent, 400 ms between requests
    steps = [
        (wire.encode_get_controller_info(), "ArenaWireG6.decodeControllerInfo"),
        (wire.encode_get_firmware_version(), "ArenaWireG6.decodeFirmwareVersion"),
        (wire.encode_get_panel_inventory(), "ArenaWireG6.decodePanelInventory"),
        (wire.encode_get_health(), "ArenaWireG6.decodeHealth"),
        (wire.encode_get_panel_reply_stats(), "ArenaWireG6.decodePanelReplySummary"),
        (wire.encode_get_panel_tail(), "ArenaWireG6.decodePanelTailTable"),
        (wire.encode_get_operating_mode(), "G6StudioWire.decodeOperatingMode"),
        (wire.encode_get_metronome(), "G6StudioWire.decodeMetronome"),
        (wire.encode_get_power_input(), "G6StudioWire.decodePowerInput"),
        (wire.encode_get_panel_identity(), "G6StudioWire.decodeIdentitySummary"),
        (wire.encode_start_identity_sweep(), "ArenaWireG6.decodePanelInventory"),
        (wire.encode_get_panel_identity(), "G6StudioWire.decodeIdentitySummary"),
        (wire.encode_get_panel_identity(1), "G6StudioWire.decodePanelIdentity"),
        (wire.encode_get_panel_identity(8), "G6StudioWire.decodePanelIdentity"),
        (wire.encode_get_panel_identity(20), "G6StudioWire.decodePanelIdentity"),
        (wire.encode_get_analog_samples(count=5), "G6StudioWire.decodeAnalogSamples"),
        (wire.encode_get_analog_samples(5100, 26), "G6StudioWire.decodeAnalogSamples"),
        (wire.encode_get_frame_position(), "ArenaWireG6.decodeFramePosition"),
    ]
    res = run(
        {
            "simOptions": {"absent": [8]},
            "steps": [
                {"hex": f.hex(" "), "decoder": d, "advanceMs": 400} for f, d in steps
            ],
        }
    )
    groups.append(
        {
            "name": "page simulated controller, panel 8 absent",
            "source": "js/g6-studio-sim.js",
            "exchanges": [
                _exchange(f, r["hex"], d, r["decoded"])
                for (f, d), r in zip(steps, res["replies"], strict=True)
            ],
        }
    )
    encoders, constants = res["encoders"], res["constants"]

    # 2. the row setting, the card and the Qwiic jack
    more = [
        (wire.encode_get_active_rows(), "ArenaWireG6.decodeActiveRows"),
        (wire.encode_get_file_count(), "ArenaWireG6.decodeFileCount"),
        (wire.encode_get_pattern_filename(2), "ArenaWireG6.decodePatternFilename"),
        (wire.encode_get_pattern_info(2), "ArenaWireG6.decodePatternInfo"),
        (wire.encode_get_pattern_info(2), "G6StudioWire.decodePatternInfoFlags"),
        (wire.encode_get_pattern_block(2, 16, 100), "ArenaWireG6.decodePatternBlock"),
        (wire.encode_get_i2c_scan(), "ArenaWireG6.decodeI2cScan"),
        (wire.encode_get_pattern_filename(99), "ArenaWireG6.decodePatternFilename"),
        (wire.encode_get_pattern_info(99), "ArenaWireG6.decodePatternInfo"),
    ]
    res = run(
        {
            "simOptions": {"rows": 2, "buildRows": 4},
            "defaultPatterns": True,
            "steps": [{"hex": f.hex(" "), "decoder": d} for f, d in more],
        }
    )
    groups.append(
        {
            "name": "page simulated controller, 2 of 4 rows active, default card",
            "source": "js/g6-studio-sim.js",
            "exchanges": [
                _exchange(f, r["hex"], d, r["decoded"])
                for (f, d), r in zip(more, res["replies"], strict=True)
            ],
        }
    )

    # 3. outputs and inputs: the bring-up's simulated controller with the test kit
    kit = SimLink(
        {
            "uniform": True,
            "kit": "plain",
            "tee": True,
            "cal": "ch2-repeat",
            "crash": "fault",
            "upMs": 1000,
        }
    )
    try:
        setup = [
            wire.encode_set_dio34(wire.DIO34_INPUTS),
            wire.encode_set_dio_role(2, wire.ROLE_IN),
            wire.encode_set_dio_role(1, wire.ROLE_OUT),
            wire.encode_set_digital_out(1, 1),
            wire.encode_set_ao_voltage(1234),
        ]
        setup_replies = [kit.request(f) for f in setup]
        for f, r in zip(setup, setup_replies, strict=True):
            if r is None or bytes(r)[1] != 0:
                raise RuntimeError(f"setup request {f.hex(' ')} was refused: {r!r}")
        kit_steps = [
            (wire.encode_get_ao_voltage(), "ArenaWireG6.decodeAoVoltage"),
            (wire.encode_get_analog_in(), "ArenaWireG6.decodeAnalogIn"),
            (wire.encode_get_analog_cal(), "ArenaWireG6.decodeAnalogCal"),
            (wire.encode_get_dio_role(), "ArenaWireG6.decodeDioRole"),
            (wire.encode_get_dio34(), "ArenaWireG6.decodeDio34"),
            (wire.encode_get_dio34_pwm(), "ArenaWireG6.decodeDio34Pwm"),
            (wire.encode_get_crash_report(), "ArenaWireG6.decodeCrashReport"),
            (wire.encode_get_sd_info(), "ArenaWireG6.decodeSdInfo"),
        ]
        kit_replies = [kit.request(f) for f, _ in kit_steps]
    finally:
        kit.close()
    res = run(
        {
            "simOptions": {},
            "steps": [
                {"raw": bytes(r).hex(" "), "decoder": d}
                for r, (_, d) in zip(kit_replies, kit_steps, strict=True)
            ],
        }
    )
    groups.append(
        {
            "name": "bring-up simulated controller with the test kit",
            "source": "rig/bringup/sim_server.js",
            "setup": [
                {"request": f.hex(" "), "reply": bytes(r).hex(" ")}
                for f, r in zip(setup, setup_replies, strict=True)
            ],
            "exchanges": [
                _exchange(f, bytes(raw).hex(" "), d, r["decoded"])
                for (f, d), raw, r in zip(
                    kit_steps, kit_replies, res["replies"], strict=True
                )
            ],
        }
    )

    def git(*args: str) -> str:
        # rstrip only: the first column of `git status --short` can be a space
        return subprocess.run(
            ["git", "-C", str(root), *args],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.rstrip()

    if _hashes(root) != hashes:
        raise RuntimeError("a source file changed during the capture: run it again")

    doc = {
        "about": (
            "Command and reply bytes of the G6 arena controller, as the "
            "JavaScript wire modules of webDisplayTools encode and decode them. "
            "Captured from the JavaScript/Python cross-check of the bring-up "
            "(tests/test-rig-bringup.py with tests/rig-bringup-wire-helper.js). "
            "Hex strings are bytes separated by spaces. A request is "
            "[len, opcode, args...]; a reply is [len, status, echo, payload...]."
        ),
        "source": {
            "repository": "reiserlab/webDisplayTools",
            "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
            "commit": git("rev-parse", "--short", "HEAD"),
            "uncommitted_files": [
                ln[3:]
                for ln in git("status", "--short").splitlines()
                if not ln.startswith("??")
            ],
            "captured": sys.argv[3] if len(sys.argv) > 3 else "",
            "sha256": hashes,
        },
        "requests": encoders,
        "constants": constants,
        "groups": groups,
    }
    part = out.with_name(out.name + ".part")
    part.write_text(json.dumps(doc, indent=1) + "\n")
    os.replace(part, out)
    exchanges = sum(len(g["exchanges"]) for g in groups)
    print(f"{len(encoders)} requests, {exchanges} exchanges -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
