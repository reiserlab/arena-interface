# Fork status

State of `reiserlab/arena-interface` (branch `fw-1.0-update`) against Will Dickson's
`arena-interface` at `2f0f248`, written 2026-12-31. The goal of the branch: bring the
library up to the G6 controller firmware that is about to become 1.0 (firmware branch
`claude/fw-modes-range-54bd3d`, commit `27107ae`; the bench controller ran `4e66698`,
whose source is the same), so that it can be the lab's one Python interface. This note is
kept out of the built documentation site (`exclude_docs`).

## Branch `frame-v2`: the command frame (2026-12-31)

`frame-v2` starts at `fw-1.0-update` (`0c4e2fb`) and speaks the controller link's wire
format version 2 only (see `PROTOCOL.md`, "Message framing"): every command and every
reply is a frame with a marker, a length, a request number, the opcode, the body and a
CRC-16; behind the marker its value is sent as two bytes, so the marker stands on the
wire at the start of a frame and nowhere else. It follows the firmware work's
`command-frame-spec-v2-2026-12-31.md` and its test vectors
(`tests/data/command_frame_vectors.json`: 24 frames, 19 sequences for a controller's
reader, 6 byte streams for a host's). The rest of this note describes `fw-1.0-update`,
which stays as it is: it is the library for firmware that speaks the earlier form.

The branch's first state (`08b8880`) spoke version 1a, the form of the morning of
2026-12-31 without the two-byte forms and with three timing rules. No controller ran
it. Version 2 replaced it the same day.

**Run on a controller once** (2026-12-31 14:10, bench arena 10-10 v2, firmware
`5f83de0` of `claude/fw-command-frame`, library at `79599b3`, range 3): the hardware
tests, 18 passed and 3 skipped (two need the cable from Analog Out to Analog In 1, one
needs a reset); a second open of the port while the library holds it, refused by the
system for a raw open too (`TIOCEXCL` on macOS); `stop()` in another thread during an
upload of a new pattern of 150 frames, which ended 0.03 s after the call and left the
card as it was. The controller's link counters afterwards: 7648 commands, no bad
frame, no unfinished frame, no reply dropped. The same tests pass on the firmware's
own simulator (`arena-sim-c4102ae`).

**A second run** (2026-12-31 17:20, the same controller and firmware, library at
`043b6af`, no display, no output): the whole card in block reads (375,992 bytes as a
zip of 11 files, 0.08 s); `stop()` in another thread during that read, which ended it
with `TransferStopped` in 5 of 5 tries (the stop answered in 8 to 9 ms, and a read
after it worked); an upload left open by a begin sent by hand: `ALL_OFF` got status
15, the library canceled the upload and sent the command again, status 0; a commit
sent again: status 0 with the CRC-32 of the file; a cancel with no upload open:
status 0; a commit after the cancel: status 13. The test pattern was removed (9
patterns before and after). Link counters at the end: 13,415 commands, no bad frame,
no unfinished frame, no reply dropped, 6 refused (the status 15 and status 13 asked
for here among them).

**A third run** (2026-12-31 18:15, the same controller, firmware `9884f90` of
`claude/fw-command-frame`, library at `98b389d`, range 3): the hardware tests, 18
passed and 3 skipped as before. The verified playback, which since `98b389d` matches
frame records to the changes of the run, reported 99 of 99 changes displayed and none
replaced unseen.

**A fourth run** (2026-12-31 19:36, the same controller and firmware `9884f90`, range
3, the cable from Analog Out to both Analog In fitted, nobody at the arena): the
hardware tests with `ARENA_LOOPBACK=1`, 20 passed and 1 skipped (the reset). The two
loopback tests, which read Analog In 1, passed on a controller for the first time on
this branch; the verified playback again reported 99 of 99 changes. A presence scan
was also tried with Analog Out at 1 V (Analog In read 1182 and 1183 mV): the scan
(`D0`) took 1.22 s and found 20 of 40 panels as before, and Analog Out then read 0 mV
(Analog In 150 and 153 mV). When during the scan the output went off was not measured,
and no digital output was driven. The panels' reply counters showed no new bad reply
over the run. This run is of a working tree that is no commit: `b0bbd47` with a change
to the transport that is not part of this branch (an early form of a guard for the
request number, not the rule named under "Limits and open points"; it adds
book-keeping to every request and changes nothing else before 255 requests in a row
stay without a reply). The hardware tests
were repeated at 20:04 with the library as committed (`b0bbd47`): 20 passed and 1
skipped again, 99 of 99 changes; the presence scan was not repeated.

**A fifth run** (2026-12-31 23:04, the same controller and firmware `9884f90`, library
`7a99d7f`, range 3, the cable fitted, nobody at the arena): a panel firmware upload,
once, on one panel (panel 3, hardware v0.5), with the image that panel already ran.
`panel_firmware.upload` stored the image with its footer (144824 bytes) in 0.09 s and
the controller's CRC was the local one; `panel_firmware.info` read the footer back.
`panel_firmware.verify` before programming said that the panel ran this image (the
CRC over the image's 144792 bytes, 0xACB495AB), so the flash was to write the bytes
the panel already held.
`panel_firmware.program` took 3.5 s ("panel 3 flashed via OTA (144792 bytes) in 3.5 s
(stream 674 + verify 55 + commit 2024 + boot 753 ms, 566 pages)") and `verify` said
the same again. With one image before and after, the two verifies cannot show that
the flash was written anew; that the panel took the update shows in its restart (its
own count of messages went from 1160429 to 24). By the source of the panel's updater
(Arduino-Pico `ota.c`, read afterwards, not measured) it writes only the sectors that
differ from the image, so in this run it most likely wrote nothing to the panel's
flash: the run shows the path to the panel and back, not a changed image. Analog Out
was set to 1 V before the
first verify and before the program (Analog In read 1180 to 1189 mV) and read 0 mV
after each (148 to 156 mV), each time before the next command went to a panel. After
`panels.scan(PanelScan.FINGERPRINT)`, once the inventory was settled, it named the ten
v0.5 panels `fw_match` and the ten v0.4 panels, which run another image, `fw_differs`.
The panel's label, scan table and trigger table, asked from the panel before and
after the flash, were equal. The controller counted one bad reply of the panel (no
reply) in the first all-on after the panel's restart, and none in the 2004 blocks of
a second all-on of 5 s; the one bad reply is not explained. Not tried: a panel of
hardware v0.4, an image other than the one the panel ran, a flash that fails or is
cut off, and the digital outputs. The image stays on the controller's card: no
command deletes it alone, another upload replaces it, and a format of the card takes
it with everything else. Not on a controller yet: a reset, and a format with an
output on.

**A sixth run** (2027-01-01 01:47, the same controller and firmware `9884f90`, library
`107c76f`, range 3, the cable fitted, nobody at the arena): panel 3 was programmed with
a different image and then with its own image again. The other image is
`bankon-v05-range2.bin` (144784 bytes, CRC-32 0xB971EA36), an earlier build of the
panel firmware for hardware v0.5 (panel repository commit `21124ca`) that had run on
this arena before. Compared sector by sector (4096 bytes, the last one partial), it
differs from the panel's own image (`bankon-v05-floor2.bin`, 144792 bytes, 0xACB495AB,
commit `6dd9294`) in 33 of 36 sectors. Each way the steps were the same: `panel_firmware.upload`
(0.08 s, the controller's CRC was the local one), `panel_firmware.info` read the new
footer, `panel_firmware.verify` said MISMATCH ("a different firmware is running"),
`panel_firmware.program` ran at the first attempt (4.5 s there, 4.8 s back), and
`verify` said MATCH. A verify compares the CRC of what the panel runs, over the length
in the stored file's footer, with the CRC in that footer; the library does not read
the panel's flash back. After each program a new fingerprint scan was run and the
inventory read once it was settled (scan ids 31 and 33, with the stored image's CRC as
the reference). After the first it named panel 3 alone `fw_match` and the other
nineteen panels `fw_differs`. After the second the table was equal to the one read at
Connect (the ten v0.5 panels `fw_match`, the ten v0.4 panels `fw_differs`). The panel's label, scan table and trigger table, asked from the panel,
were equal before the run, on the other image and at the end. Analog Out was set to
1 V before each program (Analog In read 1183 to 1193 mV) and read 0 mV after it (146
to 152 mV). So this run shows a changed image written to a panel and confirmed by the
CRC the panel reports, in both directions, without a fault. It does not show a way
back after a flash that fails. In the one all-on of the run, 3 s long and after both
programs, the controller counted one bad reply of panel 3 (no reply) among the 1206
replies of that panel that it checked (48104 across the arena; no other panel had
one). The first all-on of the fifth run showed the same. The cause is not known, and
one display after two programs cannot say which restart it belongs to. Not tried: a
panel of hardware v0.4, a flash that fails or is cut off, and more than one panel in a
row.

The hardware tests were then repeated (01:54, library `e3c8027`, `ARENA_LOOPBACK=1
ARENA_RANGE=3`): 20 passed and 1 skipped (the reset), the verified playback reported
99 of 99 changes, and the panels' reply counters showed no new bad reply in 49440
checked. It is their first run with the rule for the request numbers in the transport
(`107c76f`). No test comes near the rule's limit, so the run shows that the rule does
not disturb ordinary use; the rule itself is shown on simulated ports only.

Everything else below was shown on the library's simulated controller. It was written
from the spec's text and then compared, by reading, with the firmware's version 2
(branch `claude/fw-command-frame`, `a67f2ce` and `84402ff`): the reader's counters,
the order of the checks on a command, status 15 and its text, the commit that may be
sent again, the chunk that the card does not take. What the simulated controller
still does differently is listed under "Limits and open points".

What a caller notices:

- A controller with earlier firmware does not answer: `Device.open` fails with
  `DeviceTimeout` and a text that names the two likely causes. The earlier form is not
  tried. The frame's bytes are no command for such a controller, but they can end a
  command that another program left unfinished there.
- `Device.send_raw(opcode, body)` takes the opcode and the arguments (it took the bytes
  of a whole command). It checks only that a frame can carry them, and that the
  opcode is an int and the arguments are bytes (`True` is not opcode 1).
- `messages.Request` holds `opcode` and `body`; `Request.command` is the two as bytes.
  `Request.frame`, `Request.exchange`, `Request.data` and `messages.Exchange` are gone:
  the frame is made by the transport, with the request number of the moment.
  `messages.lacking` takes a request or an opcode, no bytes.
- `Response` has a fourth field, `request`.
- Files go in frames. `patterns.upload` and `panel_firmware.upload` send begin, chunks
  of up to 4096 bytes and a commit; the target is as it was until the commit, also with
  `overwrite=True`. `patterns.download`, `manifest` and `archive` read blocks of up to
  4096 bytes; the archive's ZIP is built by the library. `download` has no `blocks`
  option. Gone from `messages`: `set_pattern_file`, `get_pattern_file`,
  `set_firmware_file`, `get_sd_archive`, `decode_bulk_size`. New: `upload_begin`,
  `upload_chunk`, `upload_commit`, `upload_cancel`, `get_link_counters`,
  `decode_link_counters`, `LinkCounters`.
- New: `Device.stale_replies`, `Device.discarded_bytes`,
  `diagnostics.link_counters()`.
- Gone: the modules `arena_interface.framing` and `arena_interface.strict`
  (`StrictLink`), the exceptions `LinkFault`, `NotSent` and `LinkTimeout`,
  `Device.resync`, `Transport.resync` and the `marker` options, `DiagnosticLine`. A
  write that timed out no longer closes the connection; how much of the command went
  out is then not known.
- `Opcode`: `GET_PATTERN_FILE` (0x84), `SET_PATTERN_FILE` (0x85), `GET_SD_ARCHIVE`
  (0x8A) and `SET_FIRMWARE_FILE` (0xE0) are gone; `UPLOAD_BEGIN` (0x87), `UPLOAD_CHUNK`
  (0x89), `UPLOAD_COMMIT` (0x8B), `UPLOAD_CANCEL` (0x8D) and `GET_LINK_COUNTERS` (0x9C)
  are new, behind `Feature.FRAMED_LINK` (bit 20). `ErrorCode.NO_UPLOAD` (13) and
  `ErrorCode.UPLOAD_OPEN` (15) are new; the name of 15 is the library's.
- While an upload is open the controller runs only Stop, the upload commands and reads
  (`protocol.DURING_UPLOAD`). The library sends nothing else during its own upload. When
  it gets status 15 with no upload of its own, it cancels the upload that was left
  open, logs a warning and sends its command again.
- A chunk and a commit whose reply did not come are sent a second time.
- A trace function gets the kinds `tx`, `rx`, `unasked` and `drop`, each with a whole
  frame (or the bytes that were no frame).

What went with the request number, against `0c4e2fb` (lines of `src/arena_interface`):

| | Before | After |
|---|---|---|
| `transport.py` | 1016 | 432 |
| `framing.py` (earlier forms) | 415 | gone |
| `frame.py` (the frame) | 0 | 511 |
| `device.py` | 3750 | 3717 |
| `messages.py` | 4795 | 4757 |
| `strict.py` | 1005 | gone |
| `testing.py` (simulated controller) | 3595 | 3634 |

Gone from the host: the wait for a quiet line after a timeout, the library's own marker
requests and their bookkeeping, the repeated first request at connect and its 0.3 s
wait, the held-back stop, the closing of the port after a cut write or a part of a
reply, the stream-of-bytes file transfers and their failure handling. New in the host:
the stamp and the comparison of the request number, the upload in chunks, the archive
built from block reads, and one read at connect: before its first command a connection
reads until 20 ms bring nothing (1 s at most), because replies to the program that had
the port before can still come (macOS held about 1 MB of them outside the port's
buffer, firmware session's measurement of 2026-12-31) and one in 255 of them carries
the number of the first command. Not after a time-out: a late reply carries another
number, and a Stop is sent at once.

Limits and open points of the branch:

- The frame's boundary is in one module (`frame.py`): the marker, the two-byte forms,
  the check sum and the reader's three rules.
- Points the spec's text leaves open, as the firmware has them and the simulated
  controller follows: the escape byte followed by a marker counts as an unfinished
  frame, not a bad one; a command that is too long gets status 1 before status 15 is
  looked at; a command refused with status 15 counts as refused, not as run (the
  spec's section 8 names only number 0 and too long); a begin that is refused for its
  length or for the display leaves an open upload as it is, every other begin ends it;
  the text of status 15 is "An upload is open: commit or cancel it first".
- Where the simulated controller differs from the firmware: no reply is ever dropped
  (the seventh counter stays 0), so what the firmware does when USB takes no bytes is
  not shown by these tests. The simulated controller is a build without the LED scan:
  the scan's read (`DA`) gets status 15 during an upload, as in such a firmware build.
- The simulated controller reads commands with the library's own `FrameReader`. What
  keeps the two from agreeing on one mistake is the vectors file, which the firmware
  session wrote and the firmware's own parser passes.
- With many `F5` or `F6` in the data a frame is up to twice as long on the wire (a
  stream frame of 8131 bytes up to 16261). The frame rates in `PROTOCOL.md` were
  measured with the earlier form: measure again on a controller, also with such data.
- A commit that is sent again carries nothing that names its upload. With one program
  on the port (the rule of this link) the answer is that program's own commit. Two
  programs that upload through one controller could take each other's answer. The
  library opens the port for itself alone (`Transport.open`: pyserial's lock and
  `TIOCEXCL` on macOS and Linux), so a second program is refused; two `Device` objects
  on one `Transport` in one program are not kept apart. The unit test uses a pseudo
  terminal, where only pyserial's lock acts. On the bench controller's port (macOS,
  2026-12-31) a raw open by another program was refused as well ("Resource busy").
  Not tried: a browser page (Web Serial) while the library holds the port, Linux,
  Windows.
- A reply that the controller drops ends a read of the card. The controller drops a
  reply that USB has not taken 1 s after it was made. The library then has the start
  of the reply at most, waits for the rest for the block read's whole reply time and
  raises `DeviceTimeout` after 30 s; the time-out does not say that this was the
  cause. It does not send the block read again (decided 2026-12-31: left as it is; a
  second try would cost up to 30 s more and help little while the cause lasts). A
  read of many files, an archive above all, is lost as a whole. Seen on the
  firmware's simulator only (`arena-sim-7b4ba96`, the host taking nothing for 1.5 s,
  one block of 4096 bytes full of `F5` and `F6`, 8 KB on the wire; there about 6 KB
  of replies fit the buffers, a figure not checked on a controller): the controller
  counted one reply dropped, the next command was answered (what waits is read and
  dropped before a command is written), and a second download was whole. While USB
  still takes nothing the controller drops each new reply at once, so the next
  command is not sure to be answered. A second read by id can return another file
  if the card's files changed meanwhile: read by name.
- A command that gets status 15 outside this library's own upload ends that upload: the
  library sends a cancel and the command once more. It cannot tell whose upload it was;
  an upload sent by hand with `send_raw` is ended in the same way.
- The reader undoes the two-byte forms one byte at a time: about 4 ms for a block of
  4096 bytes that are all `F5`, against well under 1 ms for other data.
- The reply timeouts are the library's earlier ones where they are longer than the
  spec suggests (30 s for a begin, a rename and a delete, where the spec suggests 5 s).
  The commit waits 10 s, as suggested, and is sent twice.
- The controller takes commands of up to 255 bytes (firmware `c4102ae`; 67 from
  `a67f2ce` to `7652309`, which no board runs): an Analog Out table of 124 points, an
  I2C write of 251 bytes. This library still sends at most 21 entries in one SET_AO_LUT
  and writes at most 45 bytes in one I2C_TRANSFER, the limits of the earlier form.
- A format of the card, a panel scan and programming or verifying a panel turn every
  output off before they begin (firmware `b51c72e`: a Stop sent meanwhile runs only
  after them), and do not begin when Analog Out does not answer. The simulated
  controller does the same; the user guide says that an output set before must be set
  again. On a controller: Analog Out at 1 V read 0 V once after a presence scan (the
  fourth run above), once after verifying a panel (the fifth run) and three times
  after programming one (once in the fifth run, twice in the sixth). Not seen: when it
  goes off, the digital outputs, a format, and a command that does not begin.
- The simulated controller's `panel_firmware.verify` compares, as the firmware does,
  the CRC of what a panel runs over the length in the stored file's footer with the
  CRC in that footer (since the commit after `51370b3`; before, it said "OK" whenever
  a file was stored). It keeps the flash of every panel it programmed, written in
  sectors of 4096 bytes as the panel's updater does (a shorter image keeps the end of
  a longer one behind it), so its inventory and its verify agree for any stored
  file; a panel it never programmed has one fixed fingerprint for every length. It
  programs only a file whose bytes have the footer's CRC ("staged CRC mismatch"),
  programs and verifies only with a valid footer, a card and a panel that answers,
  with the firmware's texts, refuses a program while an identity sweep runs, and
  drops a panel's identity record when a program begins, as the firmware does. Not
  modeled: what a panel held before it was programmed here (it reads 0xFF, as does
  the rest of an image's last sector), the time a flash takes, a flash that fails
  halfway (no receipt, no restart), a panel that stops answering during a
  fingerprint sweep, and the panel's limit of 2 MiB on an image. `verify` gives
  `matches=False` for a difference and for a check that could not be made alike: the
  firmware answers both with status 1, and only the text tells them apart.
- A reply's text is read as UTF-8 (one of the firmware's messages holds a dash that
  is not ASCII); bytes that are not valid UTF-8 read as the replacement character.
- `tests/data/wire_vectors.json` (shared with the JavaScript tools) is still in the
  earlier form; the test compares what the envelope carries. Capture it again when the
  JavaScript tools speak the frame.
- The reply checks that told a late reply from the right one by its content (the same
  panel, the echoed rows, the calibration action) are kept as checks of the controller's
  answer. They are no longer needed against late replies.
- After a commit whose reply did not come twice, whether the file is in place is not
  known. The library sends a cancel, as after every upload that failed, so that none
  is left open; the controller then no longer remembers a commit it did. The way on is
  to upload again (a new pattern's bytes may be in the staging file, which has no
  name). A commit must not be sent to learn the outcome: if the first two never
  arrived, it is the commit.
- What came before a command is read for at most 0.25 s, but all of it is then gone
  through: a megabyte of bytes that are no frame holds the next command (a Stop too)
  for about half a second.
- A read that the controller refuses for its arguments lights the error glyph, also
  during an upload; chunks and the commit then get status 10 until a Stop.
- An upload and a read of the card hold the device's lock from the first frame to the
  last. Another thread's `stop()` does not wait for them: the thread of the transfer
  sends the Stop before its next command, and the transfer ends with
  `TransferStopped`; an upload is canceled after the Stop. A `close()` sends the Stop
  of a `stop()` that waits before it closes. What is still waited for is the one
  command on the wire: its reply time when the controller does not answer (30 s for
  a begin or a block, 10 s for a commit). After the commit of an upload the transfer
  is not ended any more (a new file still gets its name). A read by id or of a
  manifest whose last block was on the wire is returned whole; a read by name and an
  archive look at the names once more after the last block, and end there. A
  transfer that begins while a `stop()` waits ends at its first command. If the Stop
  itself fails, `TransferStopped` says so and `stop()` raises the failure. Outside a
  transfer `stop()` waits for the lock
  as any command does (a panel scan, panel programming and a format take seconds):
  sent between two commands of one operation, the rest of the operation would undo
  it.
- `TransferStopped` after a commit that had got no reply says so in a note and in
  `unanswered` (the commit's opcode): the file may be in place. A cancel that fails
  after any failed upload is a note too (`cancel_error` on `TransferStopped`); a Stop
  that failed is `stop_error`.
- A `close()` also sends the Stop of a `stop()` that comes during its `ALL_OFF`, and
  of those that come during that Stop, three times at most; one that comes after
  the port is closed raises `DeviceDisconnected`. A `stop()` whose entry was taken by
  a thread that was then interrupted sends the Stop itself. `stop()` returns when it
  has the device's lock, so after the other thread let go of it: a third thread that
  takes the lock first delays the return of `stop()`, not the Stop.
- A verified playback (`verify=True`) counts a frame record only when it is of a
  change of the run that no earlier record was of, in the run's order (changes
  between two records count as replaced unseen), and it leaves out a record of the
  frame that was on show when the run began, while no record of the run has come:
  that is the frame asked for just before the run, shown at the next refresh. At its
  end it waits for the record of the last change, three refresh periods and 10 ms at
  most. A record that comes later than that, or one the log lost, is missing from
  `displayed`. It does not use the pattern id or the times of the records. One read
  of the log can take longer than the wait when the controller answers slowly: the
  wait is not a bound on the time. If the analog inputs' logging is switched on by
  another thread while a verified playback runs, the playback reads those samples
  and drops them (it checks only at its start). With frames skipped (`late="skip"`)
  every frame record is counted, as before. A playback stopped before its first
  frame reports 0 changes (it raised `ValueError`).
- After the commit of a new file the names of the card are read again inside the
  upload when the cache of names is on; a `stop()` in another thread ends that
  reading, and the names are read at the next look-up.
- `panel_firmware.verify` raises `CommandError` when the check did not begin (Analog
  Out did not answer when the outputs were turned off); before, that read as a panel
  that differs.
- The port: `Transport.exclusive` says whether the system refuses later opens. A
  program that had the port open before, without pyserial's lock, is not noticed. The
  refusal is given back (`TIOCNXCL`) before the port is closed.
- The request number has 255 values and says nothing about the connection. The
  controller sends at most one reply to a command, and the replies in the order of the
  commands (firmware `a72a323`, wire format section 5). So a number is free again when
  the reply to it or to a later command has come, and a time limit alone does not free
  it: after 255 requests in a row without a reply, the late reply to the first could be
  taken for the reply to the next one with the same opcode (a Stop that failed would
  read as confirmed). The rule against it (owner, 2027-01-01: "build the guard in"): the
  transport counts the requests sent since a reply was last taken
  (`Transport.unanswered`). After 254 of them (`MAX_UNANSWERED`) the connection is
  ended, for good (`Transport.ended`): a command raises `NoFreeRequestNumber` and is not
  sent. The port stays open, because two commands are sent all the same, always: a Stop
  and an ALL_OFF (the one `close()` sends, and the one the library sends after a panel
  read without a reply). The first of them has the one number that no request still
  owed a reply can have, and is confirmed by its reply as always. Once all 255 numbers
  are owed a reply, a Stop or an ALL_OFF is still written, no reply is taken for it, and
  after its time limit it raises `DeviceTimeout`: sent, not confirmed. A reply that
  came late and was dropped does not lower the count (its number is not trusted), so a
  program whose time limits are all too short gets there too; the error then says how
  many replies were dropped.
  The G6 Studio page's link ends at the same count (webDisplayTools `ad154b5`) and
  writes nothing after it; the library still writes a Stop. The library's own repeats
  are few (a chunk or a commit is sent twice); a caller's loop that catches
  `DeviceTimeout` 254 times in a row gets there, after more than four minutes at the
  usual time limit of 1 s.
  What the rule costs: after 254 requests without a reply the connection must be
  opened again, also when the controller answers again (an answered Stop does not
  bring it back). What a command that was refused had already changed in the library's
  own records stays changed (a pattern is taken as closed, say), as after a time-out.
  Shown on simulated ports only: a controller that answers nothing for 254 requests
  was not at hand. Two Codex rounds each asked for changes: the first form sent no Stop
  at the limit, the second kept one number for a Stop or an ALL_OFF, which the
  library's own ALL_OFF could use up. This form was checked by tests and the full check
  only. The hardware tests passed with it in ordinary use (after the sixth run above);
  what it does at the limit is shown on simulated ports only.
  Not used: another form, built on 2026-12-31 and kept on the local branch
  `request-number-guard` (every request is sent; a reply is taken only when it is the
  waiting request's for certain). It puts book-keeping into the path of every reply and
  its last fix was never reviewed.
  A reply to a request of an earlier connection has 1 chance in 255 of carrying the
  number that waits (the first number of a connection is drawn at random).
- A `messages.Request` pickled by an earlier version does not load as the same request.
- The simulated controller does not model the full list of 256 patterns, nor a USB
  buffer that fills (the 1 s after which a reply is dropped).
- `overwrite=True` looks the pattern's id up by name and checks the name again when the
  upload is open; the list cannot change after that. A change in between gives
  `ProtocolError`, and nothing is replaced.
- A file name on the card that is not ASCII is read with a replacement character. When
  two such names come out the same, `archive()` refuses (`ProtocolError`): download the
  patterns by id.
- The controller lists 256 patterns. An upload to a full list leaves the file on the card
  without an id; `patterns.upload` says so (`ProtocolError`).
- The archive is built in memory: the card's files and the ZIP, twice the card's size.
- The start of a reply that was cut is dropped before the next command is written
  (`discarded_bytes`). Its rest, when it still comes, has no marker and is dropped too.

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
| `254b8a4` | This note |
| `e65e34b` | Host-paced playback stays on time when a wait lasts longer than asked |
| `7c93b65` | Hardware tests: the playback tests bring their own 100-frame pattern |
| `13423e2`, `8b26f92` | Build with hatchling; the development environment moves from uv to pixi (`pixi run ci`) |
| `8e4b9d5` | Raw counts of the analog inputs (0xA5) |
| `222667c` | Health: the watchdog timer sections (record versions 3 to 5) |
| `97090d4` | One panel's reply counters and tail record (0xD4, 0xD8 with a panel number) |
| `2308e2c` | One panel's diagnostics record (0xD6) |
| `260dff8` | What the analog inputs sample and log (0x90, 0x91) |
| `1256eef` | Telemetry: a catch-up reads for at most a second |
| `7a9699f` | I2C jack: write to and read from a device (0xB1) |
| `0bf9610` | Simulator: analog log stamps evenly spaced |
| `8430d12` | Request builders: an enumeration value must be a member or an int |
| `66e3e39` | Recovery from a timeout with a marker request (see "Known limits") |
| `c92c216` | Active panel rows: set and erase (0xD3) |
| `13a4fbf` | USB-C power: start, stop and choose the supply (0x9A) |
| `de89e18` | Analog inputs: take and store the two-point calibration (0xA6) |
| `346aa9c` | Transport: every command that timed out is remembered when only the quiet line was known |
| `eeb9c15` | Panel settings: read a page (0xDC), set and erase the scan table (0xDD), the Triggered table (0xDF) and the label (0xD9) |
| `9698c2a` | Connecting waits 0.3 s before its first request, which lowers the risk that the request completes a command that was cut off |
| `d8aa8c6` | Test: when a panel write and the marker after it both time out, no ALL_OFF is sent and the error says so |
| `3614ed8` | `FrameReader`: a line that is no text is marked (`is_text`, `no_text`), and a line can be given a bound (`max_line`, `lost`) |
| `c0215eb` | `messages.raw_request_opcode`: the check that bytes are one whole request with one reply, moved out of `Device.send_raw` |
| `aa9f516`, `e01d7cc` | `StrictLink` (`arena_interface.strict`): a strict exchange for a program that tests a controller. Experimental (see "Known limits"). The second commit: opening passes over no byte that is no reply and no text line; a line that does not end is not a quiet line; a reply that starts a file breaks the link |
| `634e5f0` | Hardware tests: with `ARENA_RANGE` no display they ask for is brighter than the range given (for a run with nobody at the arena). They play only patterns they uploaded in that run (the trial no longer takes a pattern of the card, the timing tests no longer a file of their name that is there), and a run ends at once (nothing shown, written or removed, a running display not stopped; connecting itself is a request and ends an LED scan) when the card holds a file of one of their two names or lists as many patterns as the controller can |
| `ba2e117` | `messages.lacking`, `messages.meets`, `messages.OPCODE_REQUIRES`: whether a controller has what a request needs, for a program with its own link (asked for by the bring-up). `lacking` refuses an opcode the library does not know, and a request whose bytes are not one whole request or are another command than its opcode says. For bytes and for a request made by hand it checks the opcode only, not the form |
| `ab73e86` | Records keep their payload (`raw`); `decode_sd_info` refuses another record version, `decode_pattern_info` an unknown levels code; `OPERATING_MODES`, what each mode sets (asked for by the bring-up) |
| `d66e7d9` | Decoders: a GET_ANALOG_IN reply needs its flags byte and a GET_CRASHREPORT reply its 128 bytes; a text field ends at a zero byte and marks a byte that is not printing ASCII with `?`; `ControllerInfo.feature_bytes`; `crash_fault_name`; a test that every decoder either reads or raises `ProtocolError`, and raises nothing else, for the cut and altered replies it is given: it is about the kind of exception, not about telling a damaged reply (asked for by the bring-up) |

Decisions that differ from upstream on purpose:

- **Older firmware is not a target.** A command that needs a feature bit raises
  `UnsupportedCommand` on a controller without it; there is no fallback to the duty byte.
  This is a policy, not a promise that nothing works there: an older controller still
  connects, and commands that need no feature bit are sent. On firmware without the range
  feature `stop()` only blanks the display; the outputs stay on. Older reply layouts that
  are still read: a GET_PATTERN_INFO reply without flags, and a GET_CONTROLLER_INFO reply
  without the MAC address or without the feature list (how an older controller is known).
- **Nothing new is sent that a build may lack.** An opcode a build does not know lights
  the error pattern and ends a display, so every command added here names the feature bit,
  capability or flag it needs. This is about the controller: an identity sweep, a panel
  query and a panel write can still make panels with older panel firmware show their error
  display (PE04), because the controller cannot tell which firmware a panel runs.
  `Device.send_raw` is the one way around the check in a `Device`, for tests of the
  controller; a `StrictLink` checks no feature bits at all.
- **pixi** in place of uv, as in the lab's other repositories (decided 2026-12-30).
- American spelling.

Changes a caller of the upstream library will notice:

- A value that is no member and no int where an enumeration is expected raises `TypeError`
  (a bool or a float used to be sent as a choice; other values raised `ValueError`).
- `show_frame()` without a loaded pattern raises `ValueError` and sends no frame command
  (the controller's refusal used to come back as `CommandError`). For a pattern that was
  not opened through this object the library first asks the controller whether one is
  open (GET_HEALTH, GET_FRAME_POSITION).
- `resync()` can raise `DeviceTimeout`, and a part of a reply that is never completed
  closes the connection.
- `stop()` raises `DeviceTimeout` when it could not be confirmed, also when it was sent.
- Connecting, and each port that is probed, takes 0.3 s longer.
- A text line is decoded as UTF-8 (was ASCII), and `DiagnosticLine.is_text` says whether
  what came between the `0xFF` and the newline is text (UTF-8, no control bytes but tab
  and carriage return). Nothing else changes for a caller: `FrameReader` can be given a
  bound for a line (`max_line`) and tells when held bytes cannot be a text line
  (`no_text`, `lost`), for a program that judges the link; the transport uses neither.
- `decode_sd_info` raises `ProtocolError` for a record version other than 1, and
  `decode_pattern_info` for a levels code other than 1 and 2 (both used to read on; an
  unknown levels code was taken for 2 levels).
- `decode_analog_in` raises `ProtocolError` for a reply without the flags byte (the
  4-byte reply of older firmware used to be read with no flag set), and
  `decode_crash_report` for a reply shorter than the 128 bytes the firmware sends (40
  bytes used to be enough).
- The texts of `FirmwareVersion` (`git_sha`, `build_date`, `branch`) and of
  `FirmwareImageInfo` (`magic`, `version`) hold printing ASCII only: a zero byte ends
  the text, and any other byte that is not printing ASCII reads `?`. Control characters
  and what followed a zero byte used to be kept, a byte above 0x7E became U+FFFD, and
  leading spaces stayed. The record's `raw` has the bytes.
- `CrashReport.fault_name` spells an exception without a name `exception_7` (was
  `exception 7`), as the lab's JavaScript tools do. `CrashReport` has a new last field
  `crc`, and `crash_fault_name` names an exception number by itself.
- `ControllerInfo.feature_bytes` (a property, read from `raw`): None for a reply without
  a feature list, else the list's length byte. `features` is still empty, not None, where
  no list came, so `Feature.X in info.features` works on every reply.
- `Device.send_raw` and `messages.raw_request_opcode` refuse `[length, opcode]` bytes
  whose opcode is a stream frame (0x32) or an upload (0x85, 0xE0): behind a length byte
  the controller does not know these and shows the error glyph.
- Eight records have a new last field `raw`, the payload as bytes (`ControllerInfo`,
  `SdInfo`, `Dio34Status`, `AnalogCal`, `AnalogInputs`, `PatternInfo`, `FirmwareVersion`,
  `FirmwareImageInfo`; `PowerInputStatus` and `Health` had one; `Device.firmware.raw` is
  empty once the device has followed a change of the active rows). It is not compared
  and not in the `repr`, but
  `dataclasses.asdict` gives it, and `json.dumps` of that fails on bytes (as it did
  before for `SdInfo`, whose `cid` is bytes): turn bytes fields into text (`.hex()`).
- With the strict link commits, new names only, and nothing changed for a `Device` but
  the wording of two `ValueError` texts of `send_raw`: the module `arena_interface.strict`
  with `StrictLink`; the exceptions `LinkFault`, `NotSent` and `LinkTimeout` (a
  `LinkTimeout` is also a `DeviceTimeout`); `messages.raw_request_opcode`.

## Firmware commands

Covered: 81 of the 91 commands of the firmware's `commands.h`, which is every one except
those below (counted again on 2026-12-31 against the firmware at `a3edfcb`, by the
opcodes the library's request functions build: none is still to do). "Covered" means: a function that builds the request, a decoder where the reply is a
record, a `Device` method, a reply from the simulated controller, and tests against it. It
does not mean tried on a controller (see the next section). The 42 commands the bring-up
test uses (list of 2026-12-30) are all covered.

Not covered, all on purpose:

| Opcode | Command | Why |
|---|---|---|
| 0xD7 | PANEL_RAW | left out: bench builds only |
| 0xDA, 0xDB | LED scan | left out: provisional, bench only |
| 0x1B, 0x1C | SET/GET_PANEL_DISPLAY_MODE | names kept, never sent: the operating mode replaced them |
| 0x06, 0x71, 0x73, 0xC0, 0xC7 | dropped or reserved in the firmware | nothing to cover |

## What was tested, and what was not

On the bench controller (2026-12-30, firmware `4e66698`, 2 x 10 arena, USB serial; logs
with the session notes, not in the repository):

- The hardware tests of `tests/test_hardware.py`: 18 passed, 1 skipped (`pixi run` with
  the port given), on the working tree that was committed a minute later as `8b26f92`;
  with the analog loopback cable, the 4 analog tests, on the tree that became `8e4b9d5`.
  The library and the tests changed after both runs; they were not run again that day.
- Reads only, by hand: the health record (version 6), the raw analog counts (0xA5), one
  panel's reply counters and tail record (0xD4, 0xD8).

On the same controller and build on 2026-12-31, about 03:30, with nobody at the arena
(every display at range 4; logs with the session notes,
`arena-interface-bench-2026-12-31/`):

- The hardware tests at `14a1bbb` with a first form of the `ARENA_RANGE` option in the
  working tree: 18 passed, 3 skipped (the two loopback tests and the restart test were
  not asked for). After the review of that option the tests changed (they play only
  their own patterns, and a run checks the card first); in the form of `634e5f0`
  they ran twice at about 04:20 with `ARENA_RANGE=4`. First run: 17 passed, 1 failed, 3
  skipped; `test_pace_live_frames` failed because 1 of 200 host-paced frames was
  skipped (the host missed one 5 ms slot; the test allows none; of the frames that were
  sent the latest was 4.0 ms late). Second run: 18 passed, 3 skipped. The three
  playback tests alone, 8 more times: all passed, and their 24 printed reports show no
  frame skipped and none late. So a
  skipped frame came once in 10 runs of that test; the pacing code is not part of this
  change, and four runs earlier in the night had none. A run leaves the controller's
  all-on range at 4; it was put back to 3 by hand (one all-on at range 3, then Stop).
- `StrictLink`, one run of read requests and a Stop: opened (no stray byte on the
  port), a resync with GET_CONTROLLER_INFO, 26 reads each answered with its own echo
  (a round trip took 0.1 to 0.3 ms; the I2C scan 13 ms), one request that was left
  unanswered on purpose (a time limit of 0) and so was owed, a resync with GET_HEALTH
  that dropped its reply and cleared it, Stop confirmed, nothing left over. That is
  the recovery from one reply that was owed, with a controller that answered in time.
  Nothing else was provoked: a late or missing reply of the controller, bytes that are
  no reply, a cut write and a recovery that fails are tried on scripted ports only.
- Through `Device`, each once: the analog input configuration read (0x91), the I2C
  scan and one I2C register read from the device on the jack (0xB1), and for panels 1
  and 11 the settings pages (0xDC pages 0 to 2) and the diagnostics record (0xD6).
  The decoders read what the panels sent; the pages agree with the controller's
  identity records.
- SET_ACTIVE_ROWS (0xD3) once, with the value that was stored already (4): the reply
  and the read-back are as before, and the inventory and identity records were kept.
  A change of the rows was not tried.

On the same controller after the firmware session flashed it with the build of `eea938a`
(2026-12-31, about 06:00; against `4e66698` its source changes one thing: the start of an
LED scan is refused with a text while the panel scan of a start-up is still due), at
06:28, with nobody at the arena:

- The hardware tests at `3ae7dd0` with `ARENA_RANGE=4`, once: 18 passed, 3 skipped (the
  two loopback tests and the restart test were not asked for), the same result for each
  test as in the second run of about 04:20 on `4e66698` (logs 15 and 19). One run does
  not say whether the skipped frame of the first of those runs can still come. The
  build was read when connecting (`eea938a9`). This is the one
  run on a controller of the decoders in the form of `d66e7d9`: the tests read the
  controller info, the firmware version, the analog inputs and the crash report through
  them. Nothing else of the list above was repeated on this build (the strict link, the
  reads through `Device`, SET_ACTIVE_ROWS), and the library has no test of the LED scan
  on a controller, so the one change of the build was not met. The run left the
  all-on range at 4; it was put back to 3 as before, and the state was read back (Stop
  acknowledged, no display, Analog Out 0 V, the card as found). Logs
  `18-state-before-eea938a.log`, `19-hardware-tests-eea938a.log` and
  `20-state-after-eea938a.log`.

Not tried on a controller:

- What `d66e7d9` refuses or marks (a cut analog reply, a cut crash report, a text with a
  byte that is no text): tried with replies made by hand only. The run on the
  controller shows that its replies were read without a refusal; it does not show that
  their content was right (the crash record's check word is not verified).
- Setting the analog input configuration (0x90), an I2C write, a change of the active
  rows (0xD3), the USB-C power commands (0x9A), the analog calibration (0xA6), and the
  panel writes (0xDD, 0xDF, 0xD9). A change of something that the controller or a
  panel stores was held back on purpose.
- The recovery after a timeout (the marker) of `Transport`, and the wait before the
  first request of a connection as a cure for a cut command. Their tests use scripted
  ports and the simulated controller with late or missing replies and with commands
  that were cut off.
- The fault paths of `StrictLink` other than one owed reply (see above).
- Python 3.11 (the environment runs one Python version).

The other tests use the simulated controller of `arena_interface.testing`, which was
extended by hand from the firmware source, or scripted ports and bytes written by hand.
Where the simulated controller and the firmware differ, the tests do not show it. The
shared command and reply bytes (`tests/test_wire_vectors.py`) come from the JavaScript
tools and their simulated controller, not from a controller. The measured timing tables in
`docs/PROTOCOL.md` are from older firmware.

Checks at the head of the branch: `pixi run ci` (lint, format, types, the tests with the
hardware tests left out: 1512 passed, 1 skipped; the documentation build and the wheel)
passes.

## Decisions and open questions (for Michael)

Decided on 2026-12-30: this fork is to be the lab's one Python interface; pixi; two
simulated controllers for now (Python here, JavaScript in webDisplayTools), with one for
both wanted later.

Open:

1. **One simulated controller.** Make one the reference and drive it from both sides (the
   bring-up already talks to the JavaScript one through a Node process), or keep two and
   compare them with shared byte vectors as now.
2. **Home and name.** Package `arena_interface`, repository `arena-interface`: keep, or
   move into pyDisplayTools under a G6 name. `[project.urls]` and the README still point
   at the upstream repository.
3. **What to offer upstream**, and when (Will has not been told of the fork by this work).
4. **Places where firmware and JavaScript disagree** (the library follows the firmware;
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
5. **A checked way to configure panels.** The library has the single steps (read a page,
   write a table or a label, one result a panel). A procedure on top of them is not
   written: read and keep every panel's settings with its chip id, write, read back,
   report the panels that differ, and put a panel back from the record. The Triggered
   table needs the read-back before every Triggered display (the user guide has the
   loop). Worth having before labels and tables are written on real panels.
6. **Library choices to confirm:** range 2 as the default for patterns made by the
   library; a stored value 1 to 6 cannot be told from an old duty value; scan mode 0 is
   named `PanelScanMode.ONE_TYPE` after the panel firmware (the controller's text says
   "legacy"); the trigger edge has no default in `set_trigger_table`; `PanelDisplayMode`
   stays as the type of the panel display mode in the operating-mode record, and can no
   longer be set by itself; PWM needs both the PWM and the range feature bit (older builds
   had the two PWM opcodes the other way round).

7. **numpy as an optional dependency** (asked for by the bring-up, not done). numpy is
   used in `pattern.py` only, but the package and `device.py` import `Pattern`, so a
   plain `import arena_interface` needs it. Making it optional means importing it late,
   an extra (`arena-interface[patterns]`), and an error that names the extra; it changes
   what an install gives. Upstream made numpy required on purpose (`566c9fb`), so this
   would be a difference from upstream to carry.
   The bring-up also asks that `arena_interface.messages` and `framing` can be imported
   without pyserial and numpy (a tool that only builds or lists commands). They do not
   use either, but importing them runs the package's `__init__`, which imports `Device`
   and `Pattern`. That needs the package to import its names late; same decision.
8. **Two classes that do serial I/O.** `StrictLink` reads and writes a port by itself,
   beside `Transport`. The fork's `CLAUDE.md` (Will's convention) says all serial I/O
   goes through one transport class. Both review passes asked for a shared core (open,
   read, write, trace) under two policies. Not done: it means taking `transport.py`
   apart. The strict link is one commit on top of a small one (`c0215eb`) and can be
   left out of what is offered upstream, or the bring-up can keep its own link.
9. **A rule in the transport for a line that is no text.** The reader can now tell one;
   the transport does not act on it (see "Known limits"). A first rule was tried and
   dropped because it stopped the last Stop. What a rule needs: "may I write" kept
   apart from "may I trust a reply", as the strict link does.

## Firmware follow-ups this work turned up

None of these is fixed here; each would remove a limit listed below.

- A request number in every reply would replace the marker recovery, and would close
  most of what the strict link cannot give (a reply from before, a reply to another
  program), if the numbers differ from one connection to the next. An echo command with
  a nonce would only make the marker safe. Neither finds where a reply starts after
  bytes were lost: that needs a check byte.
- A request held in part is dropped after 250 ms (`SerialManager`), and within that
  time the next bytes complete it, also into a command that stores something. The library
  now keeps away for 0.3 s when it connects. That is no proof: `serviceUsb` reads new
  bytes, and starts its clock anew, before it looks at the time, so a controller that was
  busy for longer (a step of a panel sweep, 3.4 s) completes the old request with the new
  bytes. Checking the time before reading would close that; a way for a host to reset the
  parser, or a check byte over a request, would close the rest.
- An upload that was cut off takes whatever comes next as the rest of the file (the old
  file is removed before the new one is written).
- A text line of a debug build can lose bytes, its newline among them (the boot lines
  drop a byte when the USB buffer is full, `BootDiag.h`). A host then reads the reply
  after the line as part of it. A line that is sent whole or not at all would close that.
- The reply to a panel query (0xDC, 0xD6) does not name its panel, and the reply to a
  panel write names only its range.
- GET_FRAME_POSITION gives the frame count of a pattern that was closed.
- The analog calibration has no owner and cannot be restored: a commit that carries the
  counts it expects, and a command that writes points.
- A boot number in the telemetry reply, so that a host can tell a new log from the old.
- A failed store of the active rows can leave the new rows for the next start.
- A panel write (0xDD, 0xDF, 0xD9) and a panel query go to panels whose firmware may lack
  them; the controller has no record of what a panel's firmware can do.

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
  remains:
    - With both markers unanswered every command fails until the marker sent last is
      answered (an answer to the earlier one is not enough) or until `reconnect()`.
      `stop()` is sent all the same, and so is ALL_OFF at closing; a marker sent before
      such a command proves nothing about it, so another follows.
    - A stop has no time limit it is sure to keep. After a timeout it waits like any
      command: up to 3 s for a quiet line, up to 5 s for the marker, and for the lock if
      another thread holds it. Only when a marker is unanswered is it sent without those
      waits (0.5 s for its reply). It is not sent when the line never goes quiet or when
      the connection was closed. A load that must go off needs its own cutoff.
    - Single bytes that cannot start a reply, and replies too short to be one, are
      dropped and reading goes on. Everything from a `0xFF` to the next newline is taken
      as one text line, text or not, and none of it is read as replies. The connection is
      closed when part of a reply came and the rest does not follow during a recovery,
      or when more than 1024 bytes are held while the transport waits (a `0xFF` and no
      newline), because what follows could be read as replies. The protocol has no check
      byte: after bytes were dropped, a reply is found where the next length byte seems
      to be.
    - Text lines of a debug build are the weak place of that. These were found in review
      of the frame reader, are as they were before this branch, and are not changed:
        - A newline that is lost from a line takes the reply after it along, the size
          header of a file transfer too (its first byte is a newline), and file bytes
          can then pass for replies.
        - The start of a line that does not end is dropped at a quiet point of a
          recovery; its rest, if it comes later, is read as replies.
        - A `0xFF` without a newline is noticed only while the transport waits: the
          reply before it is given back, and the next command is written before the
          connection is closed (whether more than 1024 bytes are held at that moment
          depends on how the bytes were read).
        - A line that is no text is logged as text and does not count as input in a
          recovery. `resync()` returns False also when the connection was closed.
      `FrameReader` can now tell a line that is no text (`is_text`, `no_text`) and,
      given a bound, a line without an end (`max_line`, `lost`). It cannot tell a line
      that lost its newline and is followed by a reply: the line ends at the next
      newline byte, the first byte of a size header for one, and reads as text (a
      test in `tests/test_framing.py` states that). The transport uses none of this
      yet. A rule for it must keep the last Stop going out: a guard that closed the
      connection before any further command was tried and dropped, because `stop()`
      and `close()` then sent nothing.
    - Firmware that does not report its version has one marker only
      (GET_CONTROLLER_INFO), and so has a `Transport` given one `marker=`. When no marker
      can serve, the quiet line is all the library goes by, as before; that marker then
      stays out of use, since a late reply of its command would pass for its answer. So
      it is for a `Transport` without any marker.
    - A recovery takes 0.3 s and more, in which other threads wait; a `finally` that
      sends a command waits for it too. Any command, the marker too, renews the PWM host
      timeout and ends a block read.
    - Raw file bytes still on their way are not covered. A request the controller holds
      in part is covered in the usual case only: it drops such a request after 250 ms,
      and the library sends nothing for 0.3 s before a marker and before the first
      request of a connection. A controller that is busy for longer than that still takes
      the next bytes as the rest (see the firmware follow-ups). A reply to a command the
      library did not send is logged ("skipping stale response"), not raised.
  The write commands for active rows, the analog calibration and the panel settings also
  check their own reply against what was asked.
- The analog calibration has no owner in the controller: it holds one pair of points for
  each input, and a commit stores what is held. The library commits only points it
  sampled on its own connection, but a second connection or program can replace a point
  between the sample and the commit; the library then sees it only in the record after the
  commit, when the points are stored. Calibrate with one program connected. A stored
  calibration cannot be put back (no command writes points).
- A controller that lost its power starts its event log anew, and the library cannot tell
  that from a reset: the program must call `telemetry.restart()` after the reconnect and
  before any read of the log, and no other thread may read the log in between (the two
  calls are not one step). Records of the new run whose numbers are below the old cursor
  are otherwise skipped as already read.
- The pattern counts as open or closed as this connection knows it. Another connection
  that sets the row count the controller already has closes the pattern without this
  object noticing; `show_frame` is then refused by the controller.
- `arena_shape` of a closed device is the shape last known. A background player
  (`start_frames`, `start_images`) is not stopped by `stop()` or by a row change: stop the
  player first.
- A panel write (`set_scan_table` and the others) returns also when panels did not take
  the setting: the result says so for each panel, and a panel that is not `OK` is not
  known to be as before. Nothing brings back what a panel held: the caller reads and
  keeps the tables and labels first. After a timeout of the write the library tries to
  send dark frames (ALL_OFF, after the recovery); when that fails too, the error carries
  a note and the panels may still show the last frame. What they hold is not known in
  either case. The reply to a write names its range and
  nothing else, so when only the quiet line was known after such a timeout (no marker
  could serve), further writes of that command are refused until the connection is made
  anew. A write holds the device lock for up to 10 s, and the recovery after it for
  about 5 s more: a stop from another thread waits. The reply has room for the results
  of the arenas of today, not for more than about 190 panels. Whether a Triggered table
  fits a line period is checked nowhere. One program at a time should write to the
  panels.
- A panel query and a panel write are sent to whatever panel is there: nothing checks
  that the panel's firmware has them. `panels.identity(n)` does not check the panel it
  gets against a sweep.
- A timeout on a set command leaves the outcome unknown.
- A write that times out, and a file transfer that breaks off after it was started (not
  one the controller refuses), close the connection: the next bytes could not be
  understood. Connecting again waits 0.3 s first, at every connection and for every port
  that is probed, so that a controller that is not busy has dropped a command or stream
  frame that was cut off; an upload that was cut off is not covered. A failed upload can
  leave `pattern.temp` on the card.
- `reconnect()` opens a serial port by name; it does not work for a `Device` built on a
  port object of the caller. `reconnect(timeout)` is not a strict deadline.
- The trace function runs inside the exchange, so a slow one delays a display paced by the
  computer; text between two commands is reported with the next command; ports that are
  only probed are not traced.
- `Transport.close()` does not wait for an exchange in another thread (as upstream).
- `Device.send_raw` sends what it is given: nothing checks whether the build has the
  command.
- `stop()` raises if Analog Out does not answer; the output then keeps its voltage.
- A block download holds the device lock for the whole file and has no overall deadline:
  another thread cannot send Stop until it ends. A telemetry stream holds the lock for
  each block.
- Host-paced playback: a stall longer than one period during the pacing wait is made up
  by the frames that follow; the pacing wait spins for its last part (CPU); verified
  playback does not say whether every frame was checked.

Requirement check (`messages.lacking`, `meets`, `OPCODE_REQUIRES`):

- For bytes, and for a request made by hand (beyond a `requires` it was given), only
  the opcode is checked, not the form:
  `02 FF 06` (all-on with a range) passes on a build without the range feature, where
  `all_on(6)` does not. None is the same answer in both cases; the caller knows which
  it gave. Review asked for a result that tells them apart; not done.
- The table is a second statement of what the functions' requests carry, and the
  simulated controller has a third. A test holds the table to exactly what the plainest
  request of each function requires; nothing holds any of the three to the firmware but
  the bench runs. Review asked for one registry that the functions, `Device` and the
  table share; not done (it means touching all 92 functions).
- `Device` itself still gates on a request's own `requires` only. A request made by
  hand and sent through a `Device` passes its gate as before; `lacking` is for the
  program that makes one.
- The size of a stream frame is not held against the controller's buffer, and the
  parameters of a command are not looked at.
- A calibration write needs more than a capability bit (the layout of the calibration
  record); `Device` checks that, `lacking` cannot.

Strict link (`arena_interface.strict`, experimental):

- Tried on a controller once: read requests, one owed reply recovered, a Stop (see
  "What was tested"). Its
  rules came from the bring-up's link and were changed in
  review, so it does not behave like that link: a resync needs a marker request (a quiet
  line alone proves nothing), a request that may have been written and was not answered
  stays *owed* until a resync succeeds, and a link is *broken* for good once bytes were
  thrown away that were no whole reply or text line, a read failed or was interrupted,
  or a write did not end. A broken link still writes with `request_last` (Stop), and
  never confirms.
- A reply the link does not owe passes for the reply to a request with the same opcode
  when it comes after the write: a late reply to a program that used the port before,
  or to another program on the same controller. That holds for the marker of a resync
  too. Only a request number in the protocol closes it.
- After a write that did not end, `request_last` waits 0.4 s and writes. A controller
  that is busy for longer takes the Stop for the missing bytes of the cut command:
  `02 D3`, then `01 30`, stores one active row (a test in `tests/test_strict.py` shows
  it on the simulated controller, with the wait set to 0). The link says that the Stop
  is not confirmed; it cannot prevent this, and what the controller stored must be
  read back.
- A marker has side effects: GET_CONTROLLER_INFO ends a running LED scan; any marker
  renews the PWM host timeout and ends a block read. The caller chooses the marker
  (there is no default), and the link checks no feature bits: GET_FIRMWARE_VERSION and
  GET_HEALTH need a build that has them. Of the marker's reply the echo and the status
  are checked, not the payload. A marker that is not answered is owed itself and cannot
  be the next marker: on a build that has GET_CONTROLLER_INFO only, one resync that
  fails leaves none. A new link forgets what was owed; that brings back the exchange,
  not the knowledge of what the controller did with a request that was not confirmed
  (read the setting back).
- `leftover()` is one look at the line. A second reply that comes in a later read is
  found by the next look or the next request, not when it comes.
- The look at the line before a write has a bound in reads (64) and in time (0.5 s),
  looked at between two reads: a trace function that is slow in one read overruns it.
  The reading before a marker is written has the bound in reads only (64 reads of up to
  4096 bytes). The reader logs each dropped byte.
- Faults are told as text (`broken`, `resync_fault`, `leftover()`), not as codes.
- `StrictLink.open` asks for the port exclusively, which is advisory and POSIX only: it
  holds against a program that asks for the same, not against a `Device` of this
  library, which does not ask. A second program on the port can write between the
  link's look at the line and its write.
- At opening, any byte that is no whole reply and no whole text line makes `open` fail,
  the start of a reply and a text line that does not end too; whole replies and text
  lines are dropped. (A first version passed over single bytes that can start no reply.
  Review showed twice that such a byte can hide the start of a reply, depending on how
  the bytes were read.) What it does not give:
    - It sees only what comes after the port was opened: pyserial empties the input
      when it opens a port, which can cut a reply in two. The tests use a port that
      keeps those bytes.
    - A caller that opens again gets a link, and no more knowledge. The tail of a reply
      whose start was lost can read as a whole reply, at opening as later: `04 06 00 72
      0A` is dropped as a reply, and `02 00 30` after it passes for the reply to a Stop
      (`02 00 C2` for a marker's).
    - A link that did not open sends nothing, a Stop neither. A link made on a port
      object of the caller reads and sends nothing by itself, and can.
- A request goes out while the start of a text line is held, since a line in work ends
  before the reply. A line that lost its newline then takes the reply along: the fault
  comes after the command was carried out, the request is owed and the link broken.
  A resync and `open` wait for the line to end, and fail when it does not.
- A reply that starts a file (0x84, 0x8A with status 0) breaks the link wherever it
  comes: the file's bytes are no replies. A block read (0x8C) is not looked for.
- No file transfers, one thread, a stream frame with a payload of at most `stream_max`
  bytes (4064 by default, a frame of 20 panels with 16 levels; the firmware reads a
  frame that is larger than its buffer as commands).

Commands:

- No reader that follows the analog samples continuously (the caller pages with
  `AnalogSamples.following`); no helper that waits for a panel sweep to finish.
- Tail and reply records do not page (48 and 63 panels at most). A summary and a one-panel
  record are two readings, taken at different times.
- Direction, period and host timeout of Digital IO 3/4 are shared by both ports; the
  library documents one owner and does not enforce it. The PWM host timeout is not a
  watchdog for a program that hangs while another program still talks to the controller:
  any read renews it.
- Upload checks the range byte of every row, which is stricter than playback.
- GET_ACTIVE_ROWS (0xD2) is not in the firmware's list of commands that leave an LED scan
  running; the library does not know about LED scans.
- Replies to I2C scans and transfers that come late are dropped by the recovery like any
  other; a scan that is still running holds the next command's reply.
- Telemetry state kinds 16, 17 and 19 to 22 have no names yet.

Tests and packaging:

- The hardware tests write and delete `zz_hwtest.pat` and `00_hwtest.pat` on the card. A
  run ends at once when the card holds a file of one of those names; the card is not
  looked at again during the run, so one program at a time may use a card. The clean-up
  at the end stops at its first failure: when Stop fails (an Analog Out fault), the
  temporary pattern stays, and the next run refuses the card until it is removed. A
  controller without a card passes the first look (its list is empty); the tests that
  need the card then fail. Another program that writes a file of one of the two names
  during a run loses it at the clean-up.
- The source distribution holds `docs/`, this note included (the site leaves it out).
  Decide before a release whether it should.
- numpy and pyserial are listed in both the project and the pixi dependencies.
- The tests connect without the 0.3 s wait (`conftest.py` at the root sets it to 0,
  except for tests marked `connect_wait` or `hardware`).
- The decoder, the simulated controller and the tests share one layout of the panel
  diagnostics record and of the panel settings pages; no record captured from a panel
  checks it yet.

Reviews: every commit of this branch up to `eb63023` had a Codex review of the working
tree before it was made (standard and adversarial pass); what they found was fixed or is
listed here. The five commits after it (`a923efb`, `5060bfe`, `685e5f5`, `79599b3`,
`e7e6f5e`) had none when they were made: Codex reviews were on hold from 2026-12-31
13:10. In its place each had a written analysis by its author, and the stop change
(`a923efb`) one independent read with a stress script, whose findings (all minor) were
taken; an earlier Codex pass had reviewed the first design of that change only. One
Codex round over the five together followed at 17:22 the same day, after they were
pushed. Both passes asked for changes, and the commit after them makes them: a
`stop()` that came during the `ALL_OFF` of a `close()` was lost; a `stop()` could
return without a Stop when the thread that took its entry was interrupted; a record
from before a verified playback could be counted as its last frame; a Stop waited
while the rows were read, and while the names were read after a commit; a panel check
that did not begin read as a panel that differs; the pseudo terminal test would fail
on Linux; the notes on a stopped upload and on the port promised more than the code
does. Raised and not changed: the 20 ms of quiet at connecting is a likelihood, not a
boundary (a reply of an earlier connection that comes later, with the number and
opcode that wait, is taken; the firmware has no way to mark a connection); a verified
playback does not match each record to a frame; the simulated controller turns the
outputs off before a long operation whenever it has the brightness range, not from
one firmware commit on; the stop is built into `_send` and `_exchange` rather than a
transfer object of its own. The fixes went through one more round (17:34), which
again asked for changes: the playback check could still count a record of another
frame when its wait ran out, and a verified playback stopped before its first frame
raised (both from the wait this branch had put before the first frame, which is gone
again: records are now matched to the run's changes); `stop()` took the lock in a way
an interrupt could leave held (it takes it with `with` again and no longer returns
before the lock is free); a Stop waited while the names were read after a rename; a
failed Stop that an interrupt cut short stayed with its call; a `close()` could send
Stops without end; `Transport.exclusive` could be set from outside. Those are
changed; the changes were checked by tests and the full check run, not by a third
round. Raised in that round and not changed: a panel check refused with status 1 for
another reason (no image stored, no such panel) still reads as "differs"; "Not
started" is found by its English text; the analog logging race above; `exclusive`
says what the system was asked, not what a second program meets. The
recovery change went through six passes; the fixes of the sixth were checked by tests and
the full check run, not by a seventh pass. The panel settings change went through two (the
second found that a late settings page could be taken for another panel's); the fixes of
the second were checked by tests and the full check run. The frame reader change
(`3614ed8`) went through seven: a rule that closed the connection on a bad line was tried
and dropped,
and the last adversarial pass asked to leave the new reader properties out, which was not
followed. The strict link went through five, each of which still asked for changes; the
fixes of the fifth (an interrupt during a read, a stretch of bytes thrown away at opening,
the count of replies nobody asked for, a time limit of 0, claims in the documentation)
were checked by tests and the full check run, not by a sixth pass; it is in the branch
as experimental, with what it cannot give listed above. The two reviews of this note
then each found a way to a false confirmation at opening (a stray byte in front of a bad
line; a stray `01`, which the reader drops together with the byte after it). Opening now
passes over nothing, which removes the rule both came from. A pass on that change found
no fault in it and three more gaps beside it (a line that does not end at opening, bytes
still unread at the quiet point, a reply that starts a file); those fixes were checked by
tests and the full check run, not by a further pass. Every pass on this class has found
something, and there is no reason to think the last one found the last. The three
commits of 2026-12-31 (`634e5f0`, `ba2e117`, `ab73e86`) went through four passes as one
working tree, and each pass found faults that tests now cover: a pattern left on the
card was played whatever its brightness, and a rename onto a name that was taken showed
the old file; `lacking` passed an unknown opcode, a request whose bytes were another
command, bytes that were two commands, and a stream or upload opcode behind a length
byte; the refusal of a card blanked a running display; the brightness option was kept
from an earlier run in the same process. The fixes of the fourth pass were checked by
tests, the full check run and the bench, not by a fifth pass. Not followed: one registry
of requirements, a result of `lacking` that tells an opcode-only check apart, file names
that differ from run to run (see the limits above). The decoder commit `d66e7d9` went
through two passes. The first found that a new field ahead of `raw` moved a positional
argument, and that leaving bytes out of a text let a damaged one read as a clean one;
the second that a `Device` kept the bytes of a version record it had changed, and that a
crash report cut after its fault record was read. The fixes of the second pass (the `?`
mark, 128 bytes, the emptied `raw`) were checked by tests and the full check run, not by
a third pass. Not followed: refusing a damaged text outright (a branch name that is not
ASCII would make the whole version unreadable), a check of the crash record's check
word, a clock for the simulated controller in the decoder-wide test (its replies hold
times, so the cases differ from run to run; a failure names its bytes), and examples
that cope with a reading that fails. They were so before this commit, for any error of a
read, and a refused analog reply is one more such error: `examples/13_sample_to_csv.py`
has replaced the old file by then and leaves the samples up to the failure;
`examples/20_threads.py` loses its sampling thread while the trials go on and end
normally with fewer samples; `examples/23_ao_calibration.py` skips its last step, so
Analog Out keeps the voltage of the step that failed (closing a `Device` leaves the
outputs as they are). The wait at connecting went
through one, and so did this note (it found statements here that promised more than the
code does: the stop, the markers, the dark frames). What the reviews raised and this
branch did not change is in this list. The
reports are local files (`.codex-review/`, not committed), so a fresh clone cannot check
this; the tests are what a clone can run.

Simulated controller: it is never busy, so it drops a command that was cut off on time,
which a controller does only while its main loop runs; no edge records (kind 15); loopback
samples use the present output level; the PWM host timeout is evaluated at the next byte
from the host; an SD transfer does not refuse 0xD0 and 0x8C; QWIIC is off by default (a
board without the jack), and the analog calibration capability is too (a test turns it
on); the simulated readings in millivolts do not follow a stored calibration (they are the
voltages a test sets), and a simulated calibration sample has no noise; a logged analog
sample is the input at the start of its interval, not a mean, and samples are counted as
lost only after 2000 intervals with no byte from the host; a simulated I2C device is a
file of 256 registers (an invention: it answers at once and never stretches a transfer);
the simulated panel diagnostics record and settings pages are built with the layout the
decoder reads, and a simulated panel's store, read-back results and configuration checksum
follow the panel firmware source at `21124ca` (a table is in force before it is stored;
one failure flag for each record), not a panel; a simulated panel that cannot write its
flash fails every erase, also with nothing stored; `restart_panels()` also drops the
controller's identity records, which a controller would not do by itself; a simulated
panel write takes no time; the simulated USB-C negotiation follows the firmware's states
(the reply is the status of the moment, a further request is refused while one runs), but
the source has always answered by the next read of the power input (`pd_source`: accepts,
rejects, silent), and a hard reset does not restart the simulated arena (`power_cycle()`
does); SET_ACTIVE_ROWS and SET_ANALOG_CAL are not refused during an SD transfer; summary
counters and per-panel counters of the reply check are kept apart.

Commits: the I/O commit (`c5bec7d`) covers five command families and could be split before
it is offered upstream.
