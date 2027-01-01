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

The test vectors of the controller link's wire format, version 2 (the
command frame: marker, length, request number, opcode, body, check sum,
with the marker's value and the escape byte sent as two bytes behind the
marker), as the firmware session wrote them on 2026-12-31. `frames` are
whole frames in both directions (`body` before escaping, `frame` as on the
wire); `sequences` are writes with their times in milliseconds and the
commands a controller runs for them; `replies` are byte streams and the
frames a host's reader finds in them. `tests/test_frame.py` checks the
library's encoder and its reader against all three lists, and that the file
is this copy (SHA-256
`1bb0d197bc81b4e974a2215f5a3dc86b30c8c73cd188f6f15ffb48e75c0af893`).
`tests/test_fake_port.py` runs the sequences on the simulated controller.
The times of the writes do not matter: no rule of version 2 has a time in
it.

Source: `command-frame-vectors-v2-2026-12-31.json` of 2026-12-31 12:07,
written by `make_vectors.py` of the firmware session's design folder
(`command-frame-v2-2026-12-31`), next to `command-frame-spec-v2-2026-12-31.md`
(neither file is in a repository yet). The encoder and the reader in that
script are written from the spec's text and share no code with the firmware
or with this library. A change of the wire format comes with a new file.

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
