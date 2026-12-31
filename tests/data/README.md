# Test data

`js_*.pat` are reference pattern files written by the JavaScript encoder
`js/pat-encoder.js` of webDisplayTools (a copy is expected in
`reference/js/`, or give its path as a second argument). Each frame stores a
brightness range (0-6) as the last byte of every panel block. `tests/test_pattern.py` checks that the Python
encoder produces byte-identical files from the same pixel values.

Regenerate (needs Node.js) from the repository root:

```bash
node tests/data/make_js_reference.js "$PWD" [path/to/pat-encoder.js]
```

## command_frame_vectors.json

The test vectors of the controller link's wire format, version 1a (the
command frame: marker, length, request number, opcode, body, check sum), as
the firmware session wrote them on 2026-12-31 with a Python model of the
controller's rules. `frames` are whole frames in both directions; `sequences`
are writes with their times in milliseconds and the commands a controller
runs for them. `tests/test_frame.py` checks the library's encoder and its
reader of replies against the frames and against the sequences that need no
clock, and that the file is this copy (SHA-256
`41e2872f85c918b572fe9d4d97a385ef0b3afc862dad1bc1d05b4dcc7ddd3a4d`).
`tests/test_fake_port.py` runs all the sequences, with their times, on the
simulated controller, which reads commands by the controller's rules.

Source: `command-frame-vectors-2026-12-31.json` of 2026-12-31 10:23, written
by `make_vectors.py` of the firmware session's design folder next to
`command-frame-spec-2026-12-31.md` (wire format version 1a; neither file is
in a repository yet). The vectors come from a model of the rules, not from
firmware on a board. A change of the wire format comes with a new file.

## wire_vectors.json

Command and reply bytes shared with the lab's JavaScript tools: the requests
the JavaScript wire modules of webDisplayTools encode (`js/arena-wire-g6.js`,
`js/g6-studio-wire.js`), and replies of its two simulated controllers with
the values the JavaScript decoders read from them. `tests/test_wire_vectors.py`
checks that this library builds the same request bytes and reads the same
values from the same reply bytes.

The file's `source` block names the webDisplayTools branch and commit it was
captured from, the files that differed from that commit at the time (none for
the file here) and the SHA-256 of each file the capture ran. Each exchange
says in `ok` whether its reply is a success or a refusal.

What the file shows and what it does not: the two interfaces agree on bytes.
The replies come from simulated controllers, not from firmware on a board.

The file was captured before the command frame: its requests and replies are
in the envelope the JavaScript tools sent then (a length byte first). The
test compares what the envelope carries, which is the same in a frame: the
opcode and the arguments of a request, the status and the payload of a
reply. The block read is the one command whose arguments differ (its length
is two bytes in a frame), so its two requests are not compared. Capture the
file again when the JavaScript tools speak the frame.

Regenerate (needs Node.js and a webDisplayTools checkout that has
`rig/bringup/` and `tests/rig-bringup-wire-helper.js`; nothing is written
there):

```bash
python -B tests/data/make_wire_vectors.py path/to/webDisplayTools tests/data/wire_vectors.json YYYY-MM-DD
```
