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

Regenerate (needs Node.js and a webDisplayTools checkout that has
`rig/bringup/` and `tests/rig-bringup-wire-helper.js`; nothing is written
there):

```bash
python -B tests/data/make_wire_vectors.py path/to/webDisplayTools tests/data/wire_vectors.json YYYY-MM-DD
```
