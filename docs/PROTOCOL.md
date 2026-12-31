# Wire Protocol

This page describes the USB-serial protocol spoken by the G6 arena controller
firmware (Teensy 4.1). It was derived from `reference/firmware/` (the source of
truth) and cross-checked against the JavaScript host in `reference/js/`.
The panel firmware in `reference/panel/` is the authority on how pixel bytes
inside a panel block are displayed. Source locations are given as `File:line` where useful.

All multi-byte integers are **little-endian**. "u8/u16/u32/i16" are unsigned /
signed integer widths. Opcodes are written in hex.

## Serial settings

| Setting | Value |
|---|---|
| Transport | USB CDC-ACM (Teensy 4.1 native USB, `Serial`) |
| Baud rate | Ignored by USB CDC. Firmware calls `Serial.begin(115200)`; the host may open at any rate (use 115200 by convention). |
| Data bits / parity / stop | Irrelevant on USB CDC (8N1 by convention). |
| Flow control | None. |
| USB VID/PID | `16C0:0483` (PJRC "Teensyduino Serial", the stock Teensy USB-serial IDs; confirmed with `lsusb` on a real controller). These identify *any* Teensy in serial mode, not specifically this controller. |
| Ethernet | The firmware also has a TCP path (port 62222) with identical framing, but `net.begin()`/`serviceTcp()` are commented out in `main.cpp`. Out of scope for this library. |

Only one process can hold the port at a time.

## Arena variants

One firmware image targets exactly one arena board, chosen at build time
(`constants.h`). The host learns the panel grid from `GET_FIRMWARE_VERSION`
(rows, cols) and the board from `GET_OPERATING_MODE` (board id).

| Build flag | Board id | Rows × cols | Panels | Stream frame GS2 / GS16 (bytes) |
|---|---|---|---|---|
| `ARENA_HW_10_10` | 1 (v1.1.7), 2 (v2) | 4 × 10 | 40 | 2124 / 8124 |
| `ARENA_HW_10_14` | 3 | 4 × 10 | 40 | 2124 / 8124 |
| `ARENA_HW_2_10` | 5 | 2 × 10 | 20 | 1064 / 4064 |

The refresh rate is the operating mode's, 400 Hz, on every build. The
`ARENA_HW_12_18` build (4 × 12, board id 4) is retired (10-column arenas
only since 2026-12); its 24 panel pairs would also not fit the 20 clock ticks
of a 400 Hz frame. A build can drive fewer rows
than it was made for (the active rows, a stored setting); the stream frame
then has that many rows.

Stream frame size = 4 + panels × block, with block = 53 B (GS2) or 203 B (GS16).

## Message framing

The link is a raw byte stream; there are no delimiters or checksums at the
USB level. Framing is decided by the **first byte** of each host message
(`SerialManager.cpp:parseIncoming`).

### Host → device

| First byte | Form | Layout |
|---|---|---|
| `0x00`–`0x31` | **Binary command** | `[len, cmd, params…]` — `len` = number of bytes after it (1 + params). Max `len` is `0x31`, i.e. at most 48 parameter bytes. |
| `0x32` | **Stream frame** | `[0x32, len_lo, len_hi, payload…]` — `len` = payload byte count (u16). |
| `0x83` | **Rename (opcode-first)** | `[0x83, idx u16, name_len u8, name…]` — `name_len` 1–63. |
| `0x85` | **Pattern upload (bulk)** | `[0x85, idx u16, size u64, data…]` — 11-byte header then `size` raw bytes. |
| `0xE0` | **Firmware upload (bulk)** | `[0xE0, size u64, data…]` — 9-byte header then `size` raw bytes. |
| anything else | — | The device **discards its whole receive buffer** to resync. No reply. |

Notes:

- The binary length byte doubles as the discriminator, which is why
  commands that may exceed 48 parameter bytes use opcode-first framing.
- Only the low 32 bits of the u64 `size` fields are used (`SerialManager.cpp:105,133`).
- `SET_PATTERN_FILENAME` (0x83) is accepted in **both** binary framing (when it
  fits) and opcode-first framing. The library should always use opcode-first.
- A stream frame whose claimed length exceeds the receive buffer, or a 0x83
  frame with `name_len` 0 or ≥ 64, makes the device silently discard its
  receive buffer. **No reply is sent**; the host sees a timeout.

### Device → host: response frame

Every dispatched command produces exactly one response frame:

```
[len, status, echo_cmd, payload…]
```

- `len` = bytes after it (2 + payload). Response buffer is 200 bytes, so the
  payload is at most 196 bytes and `len` ≤ 198. If a handler's payload would not
  fit, the payload is **silently dropped** and only `[2, status, echo]` is sent
  (`SerialManager.cpp:sendResponse`). No current handler hits this.
- `status` = 0 on success, non-zero on failure (see [Error handling](#error-handling)).
- `echo_cmd` = the request opcode (0x32 for stream frames).
- `payload` = either raw binary fields (GET-style commands) or an **ASCII
  message without a NUL terminator** (`MessageSource.h:sendResponse(const char*)`
  uses `strlen`). An empty message (`""`) produces no payload.

There is no request id. Correlation is by `echo_cmd`, so the host must keep
**one request in flight at a time** (see [Concurrency](#concurrency)).

### Device → host: bulk data

`GET_PATTERN_FILE` (0x84) and `GET_SD_ARCHIVE` (0x8A) send a normal response
frame whose payload is a u64 `size` (status 0), **followed immediately by
`size` raw bytes** with no framing. If the transfer aborts (host stalls > 2 s,
SD read error, 60 s idle) the device just stops sending; there is no trailer
or error frame. The host detects failure by receiving fewer than `size` bytes.

### Device → host: diagnostic text (DEBUG_SERIAL builds only)

Debug builds can interleave text lines on the same pipe. Each line starts with
the sentinel byte **`0xFF`** and ends with `\n` (`constants.h:diag_line_sentinel`,
`main.cpp:SentinelPrint`). `0xFF` can never be a response length byte (max 198),
so the host can demultiplex: a frame that begins with `0xFF` is a diagnostic
line to be read up to `\n`. The text is UTF-8 (a dash and a plus-minus sign
occur). The library reads everything from a `0xFF` to the next newline as one
line and none of it as replies; the frame reader marks a line whose bytes
are not text (UTF-8 without control bytes other than tab and carriage
return). The firmware reckons with 110 bytes a line
(`diag_line_byte_count_max`) and does not enforce it, and a line it cannot
send whole can lose bytes, the newline among them: the reply after such a
line is then read as part of it. Diagnostics are off at boot and controlled by
`SET_DIAG_OUTPUT` (0xC3); boot-time banner lines are printed unconditionally
in debug builds. Release builds never emit them. The flag bit
`GET_FIRMWARE_VERSION.flags bit1` tells the host whether it is a debug build.

## Device state

The controller is always in one of these states (`CommandProcessor.h:ArenaState`;
reported as `GET_HEALTH.state`):

| Value | State | Entered by |
|---|---|---|
| 0 | `ALL_OFF` | boot, 0x00, 0x30, trial duration expiry, end of error glyph, bad stream size |
| 1 | `ALL_ON` | 0xFF |
| 2 | `STREAMING_FRAME` | 0x32 |
| 3 | `OPEN_LOOP` (mode 2) | 0x08 mode 2 |
| 4 | `SHOW_FRAME` (mode 3) | 0x08 mode 3, 0x03, 0x70 |
| 5 | `CLOSED_LOOP` (mode 4) | 0x08 mode 4 |
| 6 | `PSRAM_PLAY` | 0x3A |
| 7 | `ERROR_DISPLAY` | many errors (see below); auto-returns to `ALL_OFF` after 750 ms |

Entering `ALL_OFF` sends a dark frame three times so the panels actually blank
(panels hold their last frame otherwise).

Several commands are refused unless the state is `ALL_OFF` (status 10,
`CE_DISPLAY_ACTIVE`), and several are refused while an SD transfer
(0x84 / 0x85 / 0x8A) is running (status 1, "SD transfer in progress").

## Commands

Request bytes are shown for binary framing (`[len, cmd, …]`). "Reply" lists the
success payload; on failure the payload is an ASCII message unless noted.

### Display control

| Op | Name | Request | Reply payload | Notes |
|---|---|---|---|---|
| 00 | ALL_OFF | `01 00` | "All-Off Received" | Always accepted. Clears the per-trial range. |
| FF | ALL_ON | `01 FF` or `02 FF range:u8` | "All-On Received" | Refused during SD transfer. GS16, all pixels max, at the all-on range (2 after a start). `range` 0–6 sets that range first (feature bit 14); above 6 → status 1 "range must be 0 to 6 (0 = full, each step half): not sent", nothing is sent, the display stays, no glyph. Another length → status 1 "Expected [01 FF] or [02 FF range]". |
| 30 | STOP_DISPLAY | `01 30` | "Display has been stopped" | Stop: the display goes dark (as ALL_OFF) **and every output goes off** (feature bit 14; older firmware blanks the display only): Analog Out to 0 V and its lookup table dropped, Digital IO ports in role out_programmable low, Digital IO 3/4 off. ALL_OFF and the end of a timed trial blank the display only. Status 1 "Display stopped; Analog Out did not answer (I2C)" if the converter fails: the display is dark and the other outputs are off, Analog Out may hold its level. |
| 08 | TRIAL_PARAMS | `0C 08 mode pat:u16 rate:i16 init:u16 gain:i16 dur:u16` (+ `range:u8` → `0D`) | empty | Start mode 2/3/4 with 1-based SD pattern. `rate` Hz (mode 2; negative = reverse). `init` 0-based start frame (taken modulo frame count). `gain` = 10× fps/V (mode 4). `dur` in 10 ms ticks, 0 = run until stopped. `range` (parameter 11, feature bit 14) 0 or absent = the ranges stored in the pattern, 1–7 = range 0–6 for this trial; above 7 → glyph CE 03 + status 1 "TRIAL_PARAMS: range must be 0 (stored) or 1-7 (range 0-6)". A pattern that stores a duty (an old file, a block byte above 6) plays only with a range: otherwise glyph CE 12 + status 1 "TRIAL_PARAMS: the pattern stores a duty, not a range (old file): rewrite it or name a range". Errors: < 11 params, mode ∉ {2,3,4}, or pattern load failure → **error glyph** + status 1. Refused during SD transfer. |
| 03 | SET_PATTERN_ID | `03 03 id:u16` | `id:u16` (echo) | Open pattern in SHOW_FRAME at frame 0, no auto-advance, stored ranges (an old file that stores a duty fails to load, CE 12). Load failure → error glyph + status 1. |
| 70 | SET_FRAME_POSITION | `03 70 index:u16` | empty | Show 0-based frame of the open pattern; switches state to SHOW_FRAME. Errors (no pattern open, index ≥ frame count, SD read failure) → **error glyph** + status 1. |
| 72 | GET_FRAME_POSITION | `01 72` | `index:u16, frame_count:u16` | 0/0 when no pattern is open. |
| 32 | STREAM_FRAME | `32 len:u16 payload` | empty (echo 0x32) | Payload = 4-byte prefix (`'F','R', frame_index:u16`) + one block per panel, row-major. Size must be exactly the GS2 or GS16 stream size for this arena; otherwise device goes to ALL_OFF and replies status 1 "Bad stream-frame size". The last byte of every block must be a range 0–6: otherwise status 1 with the range text of ALL_ON, the frame is not taken and the display stays as it is. Enters STREAMING_FRAME. |
| 3A | DISPLAY_PSRAM_INDEX | `04 3A index:u16 range:u8` | empty | Panels show their locally stored PSRAM frame `index` at `range` 0–6 (feature bits 5 and 14). Another length → glyph CE 02 + status 1 "DISPLAY_PSRAM needs index(2) range(1)"; `range` above 6 → glyph CE 03 + the range text of ALL_ON. |
| 3B | (retired) | | | PSRAM_PLAY until 2026-12. The firmware no longer has it and keeps the number unused; it is answered as an unknown command (glyph CE 01). The library does not send it. |
| 16 | SET_REFRESH_RATE | `03 16 hz:u16` | empty | Frames sent to the panels per second. A frame period must be a whole number of ticks of the 8000 Hz send clock, with one tick or more per panel pair: otherwise status 1 "refresh rate must divide the metronome rate and leave one tick per panel pair", and `hz` 0 → status 1 "refresh rate must be 1 or more". Refused before anything changes (no glyph, a display runs on). Once set, it overrides the operating mode's rate until reboot or SET_OPERATING_MODE, and the mode reads back as custom. |
| 17 | GET_REFRESH_RATE | `01 17` | `hz:u16` | |
| 1B | SET_PANEL_DISPLAY_MODE | `02 1B mode` | `mode:u8` (echo) | Low-level; **the library does not send it** (the operating mode chooses the panel display mode). 0 one-shot, 1 persistent, 2 triggered, 3 gated. After it the mode reads back as custom. |
| 1C | GET_PANEL_DISPLAY_MODE | `01 1C` | `mode:u8` | Low-level; not sent by the library (GET_OPERATING_MODE reports it). |
| 1D | SET_OPERATING_MODE | `02 1D mode` | the GET_OPERATING_MODE record | Feature bit 15. `mode` 0 Standard, 1 2P imaging: sets the panel display mode, the refresh rate and the tick source together (table below). Only while the display is stopped (state ALL_OFF): otherwise status 1 "stop the display first". Another length or mode → status 1 "Expected [02 1D mode], mode 0 Standard, 1 2P imaging". No glyph in either case. |
| 1E | GET_OPERATING_MODE | `01 1E` | 16 bytes, below | Feature bit 15. |
| 33 | GET_FRAMES_SENT | `01 33` | `count:u32` | Frames pushed to panels since boot or reset. |
| 34 | RESET_FRAMES_SENT | `01 34` | empty | |
| C5 | SET_SPI_CLOCK | `03 C5 mhz:u16` | `applied_mhz:u16` | Firmware clamps to 1–30 MHz and echoes the applied value. |
| C6 | GET_SPI_CLOCK | `01 C6` | `mhz:u16` | |

**Operating modes** (`OperatingMode.h`). One mode is one row:

| Mode | Panel display mode | Refresh rate | Tick source | On an error |
|---|---|---|---|---|
| 0 Standard (after boot) | 0 one-shot | 400 Hz | 0 controller clock | error glyph |
| 1 2P imaging | 2 triggered | 400 Hz | 0 controller clock | dark, no glyph |

**GET_OPERATING_MODE record** (16 bytes, little-endian; also the reply of
SET_OPERATING_MODE):

| Offset | Field | Meaning |
|---|---|---|
| 0 | `version:u8` | 2. The library refuses another version. |
| 1 | `mode_now:u8` | The mode in force: 0, 1, or `0xFF` custom (the panel display mode or the refresh rate is not the selected mode's, after SET_REFRESH_RATE or SET_PANEL_DISPLAY_MODE). |
| 2 | `mode_selected:u8` | The mode chosen last. |
| 3 | `panel_display_mode:u8` | 0 one-shot, 1 persistent, 2 triggered, 3 gated. |
| 4 | `refresh_hz:u16` | |
| 6 | `tick_source:u8` | 0 = the controller's own clock. |
| 7 | `flags:u8` | bit 0: a display is running (state is not ALL_OFF); bit 1: dark on error. |
| 8 | `metronome_hz:u16` | The send clock, 8000. |
| 10 | `ticks_per_frame:u16` | `metronome_hz / refresh_hz`. |
| 12 | `pairs_per_frame:u8` | Panel pairs sent in one frame. |
| 13 | `all_on_range:u8` | The range ALL_ON uses when none is named. |
| 14 | `range_max:u8` | 6. |
| 15 | `board_id:u8` | The board the build is for: 1 = 10-10 v1.1.7, 2 = 10-10 v2, 3 = 10-14. Never 0. |

After a start of a 20-panel 10-10 v2 build:
`02 00 00 00 90 01 00 00 40 1F 14 00 0A 02 06 02`.

### SD card / pattern library

Patterns are `/patterns/*.pat`, sorted alphabetically, addressed by a
**1-based index** (max 256 listed). Index 0 means the staging file
`/patterns/pattern.temp` where noted. Renames and deletes **re-sort / compact the
index space**.

| Op | Name | Request | Reply payload | Notes |
|---|---|---|---|---|
| 80 | GET_FILE_COUNT | `01 80` | `count:u16` | |
| 82 | GET_PATTERN_FILENAME | `03 82 idx:u16` | `name_len:u8, name` | Status 1 "Index out of range". |
| 88 | GET_PATTERN_INFO | `03 88 idx:u16` | `frame_count:u16, gs:u8, rows:u8, cols:u8, arena_id:u8, observer_id:u8, file_size:u32, stored:u8, flags:u8` (13 B) | `gs` 1 = GS2, 2 = GS16. `stored` = last byte of frame 0 / panel 0: the brightness range of the file. `flags` bit 0 = old file (`stored` is above 6, a duty). Firmware without feature bit 14 sends 12 bytes (no `flags`). Allowed while displaying. Failure status = CE code. |
| 83 | SET_PATTERN_FILENAME | `83 idx:u16 name_len:u8 name` | `new_idx:u16` | Rename; idx 0 promotes `pattern.temp`. `name_len` 1–63. Refused during SD transfer. Failure status = CE code. |
| 8C | GET_PATTERN_BLOCK | `08 8C idx:u16 offset:u32 len:u8` | `file_size:u32, offset:u32, generation:u16, idx:u16`, then up to `len` bytes (184 at most) | A piece of a file: a whole file is read as a series of these, one small reply each, for hosts whose serial layer loses bytes of a long stream (0x84). `offset` and `idx` are the request's, echoed; `offset` = `file_size` gives the header alone. `generation` numbers the card's file list: it changes when a file is added, deleted, renamed or rewritten and counts from 1 at every start, so pieces with different numbers are not of one file. `idx` 0xFF00 = `/MANIFEST.bin`, 0xFF01 = `/MANIFEST.txt` (status 5 "File not found" when not on the card; status 4 without a card). Requires ALL_OFF (status 10 "Stop display first") and no SD transfer. The controller keeps the file open between blocks; any other command, or 2 s without a block, closes it. Feature bit 13. |
| 84 | GET_PATTERN_FILE | `03 84 idx:u16` | `size:u64`, then `size` raw bytes | Requires ALL_OFF. See [bulk data](#device-host-bulk-data). |
| 85 | SET_PATTERN_FILE | `85 idx:u16 size:u64 data` | empty, sent **after** all data is received | idx 0 writes `pattern.temp`, idx ≥ 1 overwrites that pattern. Requires ALL_OFF. `size` 0 → immediate status 1. On any other rejection the device still **reads and discards all `size` bytes** before replying. Idle timeout 30 s. |
| 86 | DELETE_PATTERN_FILE | `03 86 idx:u16` | empty | idx 0 deletes `pattern.temp`. Failure status = CE code. |
| 8F | PURGE_MEMORY | `01 8F` | empty | **Formats the whole SD card** (patterns, panel firmware, manifests). Requires ALL_OFF and no transfer. Slow (scales with card size). |
| 8A | GET_SD_ARCHIVE | `01 8A` | `size:u64`, then a ZIP (store mode) | Requires ALL_OFF. Contains `MANIFEST.bin`, `MANIFEST.txt` and `patterns/*.pat`. |
| CD | GET_SD_INFO | `01 CD` | 30 B: `ver, flags, card_type, fat_type, sectors:u32, bytes_per_cluster:u32, cid[16], sd_status_maint, sd_diag` | **Status 1 still carries the payload** (no card mounted). |
| CE | SET_SD_DIAG | `02 CE flags` | `flags:u8` | Bench switches: bit0 legacy seek, bit1 no same-index skip. Bits 2–7 must be 0. |

### Analog / digital I/O

| Op | Name | Request | Reply payload | Notes |
|---|---|---|---|---|
| A0 | SET_AO_VOLTAGE | `03 A0 mv:u16` | `mv:u16` | 0–5000 mV on the analog-out BNC. Stops LUT playback. Refused in AO mode 1. |
| A1 | GET_AO_VOLTAGE | `01 A1` | 6 B: `mv:u16, boot_status, default_mv:u16, power_down` | **Read back from the DAC** (12-bit quantized), not the commanded value. `boot_status`: the converter's status at the controller's start. `default_mv`: the level it starts with at power-on. `power_down`: bits 1:0 now, bits 5:4 as stored for the next power-on; 0 = the output is on. A converter that does not answer: status 1 "I2C read failed (boot status 0x..)". |
| A2 | SET_AO_LUT | `len A2 mode step_hz:u16 count:u16 mv:u16×count` | `count:u16` | mode 0 = frame-locked, 1 = time-based at `step_hz` (≤ 1000). Each mv 0–5000. **`count` ≤ 21** (binary framing limit, see [Quirks](#quirks)). Refused in AO mode 1. |
| A3 | SET_AO_MODE | `02 A3 mode` | empty | 0 programmable, 1 frame_number (DAC tracks frame index, 0–5 V across the pattern). |
| A4 | GET_ANALOG_IN | `01 A4` | `ain1_mv:i16, ain2_mv:i16, flags` | ±10 V inputs. `flags`: bit 0 Analog In 1 is calibrated, bit 1 Analog In 2 is calibrated (else nominal values), bit 2 12-bit conversion, bit 3 Analog In 1 at an end of the converter's range, bit 4 the same for Analog In 2. |
| A5 | GET_ANALOG_IN_RAW | `01 A5` | `raw1:u16, raw2:u16` | Converter counts of Analog In 1 and 2 before calibration (0-4095 at 12 bits): the latest 1 ms mean where the controller samples by itself, else one conversion. Status 1 just after a start, while there is no reading yet. Capability bit 6. |
| A6 | SET_ANALOG_CAL | `len A6 ch action args`. Sample point A or B: `05 A6 ch 00 mv:i16`, `05 A6 ch 01 mv:i16`. Deadband: `05 A6 ch 02 mv:u16`. Commit: `03 A6 ch 03`, `07 A6 ch 03 time:u32` or `08 A6 ch 03 time:u32 method`. Discard: `03 A6 ch 04`. Clear: `03 A6 ch FF` | A sample: 12 B `ch`, `point` (0 = A, 1 = B), `mean:u16` and `sd:u16` (counts × 16), `min:u16`, `max:u16`, `n:u16`. The other actions: as 0xA7 | Takes the two-point calibration of Analog In `ch` (1 or 2). Display stopped (else status 10). A sample reads the input for 200 ms (1024 conversions) and holds the mean together with `mv`, the voltage on the input as the host knows it; the point is held in memory only, and a restart forgets it. A new sample replaces the held point. A sample with a reading within 64 counts of an end of the converter's range is refused ("input clipped ...") and leaves no point held. Commit checks the held pair and stores it with the time (0 = none) and the method: 1 a driven source read with a meter (the default: points at least 8 V apart, gain within 3 % of nominal), 2 Analog Out read with a meter (3 V, 3 %), 3 Analog Out and its set value (3 V, 5 %); for each the zero within 300 mV of nominal. Nominal: 19800/4095 mV per count, 0 V at 2068.2 counts. A refused commit changes nothing: the stored points and the held points stay. Discard forgets the held points. Deadband (0-2000 mV: the band around 0 V that closed-loop control reads as 0) is stored at once. Clear erases the stored points of the input and forgets the held ones; the deadband stays. Status 1 with a text for a wrong request, a refused sample or pair, "SD transfer in progress" and "EEPROM write failed". Capability bit 6; the method byte needs feature bit 7 (a build without it does not read the byte). |
| A7 | GET_ANALOG_CAL | `01 A7` | 34 B: `ver` = 2, `adc_bits`, `source` (0 = nothing stored, 1 = EEPROM), `flags`, then for each input 15 B: `method` (0 = none stored), `raw_a:u16` (counts × 16), `mv_a:i16`, `raw_b:u16`, `mv_b:i16`, `deadband_mv:u16`, `unix_time:u32` | The stored two-point calibration of the analog inputs. `flags`: bit 0 the SD copy is written, bits 2:1 points A and B of Analog In 1 taken and not stored, bits 4:3 the same for Analog In 2, bit 5 only one stored copy is good, bit 6 repeat the calibration of Analog In 2. Also the reply to every accepted action of 0xA6 except a sample. Capability bit 6. |
| 97 | GET_ANALOG_SAMPLES | `06 97 first:u32 max` | 11 B + `7 × count`: `ver` = 1, `flags`, `next:u32`, `first:u32`, `count`, then `count` × (`ain1_mv:i16`, `ain2_mv:i16`, `supply_ma:u16`, `flags`) | The stored 1 ms samples, as calibrated millivolts and milliamperes. The controller keeps the last 4096. `first` = 0xFFFFFFFF asks for the latest `max` (1–26; 0 or more = 26); a `first` that is no longer kept is moved up to the oldest, one that is not yet taken down to `next` (no samples). `next`: the number the next sample gets. A successful read gets no CMD record in the telemetry. The numbers wrap after 49.7 days, which the firmware does not handle. Reply `flags`: bit 0/1 Analog In 1/2 calibrated, bit 2 the board measures its supply current. Sample `flags`: bit 0/1 Analog In 1/2 held (repeats the sample before), bit 2 supply held, bit 3/4 Analog In 1/2 at an end of the range. Feature bit 15. |
| AA | SET_DIGITAL_OUT | `03 AA channel state` | empty | channel 1–4; state 0/non-zero. Channel 1/2: a port in role `off` is auto-promoted to `out_programmable`; a port in `in_trigger` or `out_debug_framescan` is refused (status 1). Channel 3/4 (firmware flags bit 7): only while the pair is in output mode (0xAE mode 1), else refused; the level is the same as a PWM duty of 0 or 1000 and is not subject to the PWM host timeout. |
| AB | GET_DIGITAL_OUT | `01 AB` | `level1:u8, level2:u8` | Live pin reads. |
| AC | SET_DIO_ROLE | `03 AC port role` | empty | port 1/2; role 0 off, 1 in_trigger, 2 out_programmable, 3 out_debug_framescan. Boot defaults: port 1 = out_programmable (LOW), port 2 = in_trigger. |
| AD | GET_DIO_ROLE | `01 AD` | `role1, level1, role2, level2` | |
| AE | SET_DIO34 | `03 AE mode edges` | empty | Digital IO 3 and 4 share one direction: mode 0 = both inputs (after a start), 1 = both outputs (they start low). `edges` (mode 0 only): which edges go to the telemetry, bits 1:0 port 3, bits 3:2 port 4 (0 off, 1 rising, 2 falling, 3 both); bits 7:4 must be 0. Status 1 "this board has no Digital IO 3/4" on a board without them. Firmware flags bit 7. |
| AF | GET_DIO34 | `01 AF` | 7 B: `flags, mode, edges, level3, level4, overflow_episodes:u16` | `flags`: bit 0 the build drives the ports (a build for two board revisions cannot tell whether the connectors exist), bit 1 edges are being recorded (telemetry events are on; STATE kind 15). All 0 in a build without the ports. Firmware flags bit 7. |
| 92 | SET_DIO34_PWM | `04 92 channel duty:u16`, `05 92 period_us:u32`, `08 92 channel duty:u16 period_us:u32` or `02 92 timeout_s` | as 0x93 | PWM on Digital IO 3/4 in output mode. `duty` in thousandths, 0–1000 (0 = low, 1000 = high); one `period_us` for both ports, 100–1000000 (1000 after a start). Everything is checked, then applied in one step. `timeout_s` (10 after a start, 0 = off): a duty above 0 set with this command drops to 0 when no command arrived from any host for that long. Any command, streamed frame or moving transfer from any host renews the timeout; a drop writes STATE kind 23. Stop (0x30) and mode 0 set both duties to 0. Feature bit 9; the library also asks for bit 14, because firmware before the brightness range had the two opcodes the other way round under the same bit and left the outputs on at Stop. |
| 90 | SET_ANALOG_IN_CONFIG | `04 90 mask log_hz:u16` | as 0x91 | `mask`: bit 0 Analog In 1, bit 1 Analog In 2 active; `log_hz` 0 (off), 10, 50, 100, 250 or 500: the mean of each active input goes to the telemetry log that often. An active input is sampled at 1 kHz; firmware with the operating modes samples both from its start, and the mask then chooses what is logged. Not stored. A command with a mask other than 0 starts a new run, also one that changes nothing: counters at 0, and log samples not yet written are dropped. Status 1 during a closed-loop trial, for a wrong mask or rate, and for a rate with no active input. Feature bit 2. |
| 91 | GET_ANALOG_IN_CONFIG | `01 91` | 21 B: `ver` = 1, `mask`, `sample_hz:u16`, `log_hz:u16`, `flags`, `samples:u32`, `missed:u32`, `log_lost:u32`, `isr_max_us:u16` | `flags`: bit 0 sampling, bit 1 log samples are being recorded (logging on and telemetry events on). Feature bit 2. |
| 93 | GET_DIO34_PWM | `01 93` | 16 B: `ver` = 1, `flags`, `duty3:u16`, `duty4:u16`, `period_us:u32`, `periods:u32`, `timeout_s`, `timeouts` | `flags`: bit 0 the build drives the ports, bit 1 output mode, bit 2 the timer runs, bit 3 a duty was dropped by the host timeout and none was set since. `timeouts` stops at 255. Feature bit 9. |
| B0 | GET_I2C_SCAN | `01 B0` | `count, address × count` | The 7-bit addresses (0x08–0x77) that answer on the board's I2C jack. The reply comes when the scan ends (about 12 ms on an empty bus, at most 0.5 s). Status 1 "No Qwiic jack on this hardware variant"; status 4 "I2C bus busy" or "I2C bus error/timeout during scan". Feature bit 1. |
| B1 | I2C_TRANSFER | `len B1 addr wlen w… rlen` (`len` = 4 + `wlen`) | the `rlen` bytes read | Writes `wlen` bytes to the 7-bit address, then reads `rlen` bytes under a repeated start (no stop between). `wlen` = 0 is a plain read, `rlen` = 0 a plain write, both 0 ask whether the address answers. `rlen` at most 64; the library writes at most 45 bytes, so that the first byte of the command stays below 0x32 (a stream frame). The reply comes when the transfer ends (within 50 ms, when the controller is not busy). The reply does not say which transfer it answers: the library refuses one of another length than it asked for, and after a transfer without a reply it sends a scan (0xB0) before the next transfer, because the controller starts a scan only when the earlier transfer is over and its reply sent (else status 4 "I2C bus busy"). Status 1 a wrong request or "No Qwiic jack on this hardware variant"; 2 "I2C NACK"; 4 the bus is busy or does not work; 5 "I2C short read". Feature bit 1. |

### Identity, health and diagnostics

| Op | Name | Request | Reply payload | Notes |
|---|---|---|---|---|
| C2 | GET_CONTROLLER_INFO | `01 C2` | `version:u8, capability:u8, mac[6], n:u8, features[n]` | `version` = 1. This firmware reports capability `0xE3` and `n` = 4. The MAC and the feature list are additive: older firmware sends 2 or 8 bytes. See [capability bits](#capability-and-feature-flags). |
| CB | GET_FIRMWARE_VERSION | `01 CB` | 46 B: `ver, rows, cols, flags, sha[8], date[10], branch[24]` | ASCII fields right-padded with spaces. `rows` is the number of rows the controller drives (see 0xD2). `ver` 2 and later: 0xD2 and 0xD3 exist. Gated by capability bit 7. |
| CA | GET_HEALTH | `01 CA` | 140 B (`ver` = 6) | Cumulative counters, previous-boot breadcrumb, watchdog state and, from `ver` 6, a processor load estimate at offset 114 (u16 permille: busy, busy max, interrupts, then input, commands, display, background, output; `loops_per_s:u32`; u16 `window_ms`, `windows`, `windows_dropped`). From `ver` 3 the watchdog timer at offset 89: `cs_at_boot:u32, cs_now:u32`; from `ver` 4 `tick_hz:u32, timeout_ticks:u32, verify:u8` (the register holds the timeout plus the firmware's allowance of 190 ticks: 444 at 127 Hz is 2 s); from `ver` 5 the counter as u16 before a refresh (maximum), after one (minimum, maximum) and now. Offsets never move between versions; the library reads all of these and keeps the whole payload in `Health.raw`. Gated by capability bit 7. |
| D2 | GET_ACTIVE_ROWS | `01 D2` | `rows, build_rows, cols, source` | Panel rows the controller drives, rows the build can drive, columns, and where the number comes from (0 = default: all rows, 1 = stored setting, 2 = damaged record: all rows). Gate: 0xCB `ver` ≥ 2. |
| D3 | SET_ACTIVE_ROWS | `02 D3 rows` | as 0xD2 | Stores how many panel rows the controller drives (1 up to the rows of the build; 0 erases the setting: every row). Stored in the controller: it stays over a restart. Display stopped (else status 10); status 1 "rows out of range for this build", "SD transfer in progress", or the setting could not be stored. The controller closes the open pattern, drops a refresh rate set with 0x16 that the new number of panels cannot send, and forgets what the panels received last; when the number of panels changed, the panel inventory and the identity records are void until the host scans again (0xD0). The version record (0xCB) follows. Gate: 0xCB `ver` ≥ 2. |
| 94 | SET_METRONOME | `02 94 flags` | as 0x95 | `flags` bit 0: clear the counters (all but `ticks` and `samples`). Other bits are refused. Feature bit 15. |
| 95 | GET_METRONOME | `01 95` | 52 B: `ver` = 1, `flags`, `hz:u16`, `ticks_per_frame:u16`, `pairs`, `lost_ticks:u8`, then u32 `ticks`, `frames`, `late_slots`, `skipped_slots`, `skipped_frames`, `conversions`, `conv_skipped`, `conv_missed`, `samples`, `samples_held`, then u16 `tick_isr_max_us`, `frame_send_us` | Counters of the send clock. `flags`: bit 0 sending, bit 1 supply current sampled, bit 2 analog sampling paused. Feature bit 15. |
| 9A | SET_POWER_INPUT | `02 9A 00` or `03 9A 00 A5`; `02 9A 01` or `04 9A 01 ma:u16`; `05 9A 02 position ma:u16`; `03 9A 03 A5` | as 0x9B | Power Delivery on the USB-C power input. Action 0: PD off, back to the source's default power; refused during a session (the source has sent its offers) unless `A5` follows, because a source that gets no answers may cut the power. Action 1: PD on, ask for the 5 V supply with up to `ma` (100 to 5000; without `ma` 5000; the library always sends it); refused during a session. Action 2: ask for the offer at `position` (1-based) with `ma`; only a fixed supply of 4.75 to 5.25 V is taken. Action 3 with `A5`: hard reset; the source switches its power off and on, and an arena on this input restarts. The reply is the status of the moment: the negotiation runs on after it (state 1 waiting for the source's offers, 2 requested, then 4 contract, 6 rejected or 5 no answer), and the contract voltage and current in the record are those of the contract made last until a new one is made. Action 2 is refused while a negotiation runs ("negotiation in progress"), when PD is off, and before the source has sent its offers. Status 1 with the reason, or "No power-input hardware on this variant". Feature bit 16. |
| 9B | GET_POWER_INPUT | `01 9B` | 24 B + `4 × n`: `ver` = 1, `flags`, `pd_state`, `cc`, `type_c_current`, `chip_id`, u16 `imon_x16`, `supply_ma`, `contract_mv`, `contract_ma`, `requested_position`, `n`, `rx_messages:u16`, `tx_failed`, `hard_resets`, `i2c_errors:u16`, `pg_drops`, `last_rx`, then `n` × u32 source power data objects | USB-C power input. `flags`: bit 0 chip answered, 1 power good, 2 current fresh, 3 VBUS present, 4 contract, 5 PD on, 6 source offers received. `pd_state` 0 default power, 1 waiting for the source, 2 requested, 3 accepted, 4 contract, 5 no answer, 6 rejected, 7 bus error. `02 9B 01..03` are bench queries the library does not send. A build that has the command on a board without the input answers status 1 "No power-input hardware on this variant". Feature bit 16. |
| CC | GET_CRASHREPORT | `01 CC` | 128 B raw | PJRC `arm_fault_info_struct` (44 B) + PJRC breadcrumbs. Not cleared by reading. Gated by firmware flags bit 3. |
| A8 | SET_TELEMETRY | `02 A8 flags` or `04 A8 flags rate:u16` | empty | bit0 record events (on at boot); bit7 synthetic producer at `rate`/s; bit4 = watchdog bits present, then bit6 watchdog off, bit5 starve watchdog (**resets the controller after 2 s**). Gated by firmware flags bit 2. |
| A9 | GET_TELEMETRY_BLOCK | `08 A9 ack_seq:u32 max_bytes:u16 flags` | 18-byte header + whole records | Frees records with `seq ≤ ack_seq` (0xFFFFFFFF = no ack), then returns up to min(max_bytes, 178) bytes of records **without** freeing them. Record format below. |
| C1 | GET_ETHERNET_IP_ADDRESS | `01 C1` | ASCII dotted quad | Ethernet is not started in this build, so the value is not meaningful. |
| C3 | SET_DIAG_OUTPUT | `02 C3 on` (or `01 C3` = on) | "diag on" / "diag off" | Only has an effect on DEBUG_SERIAL builds. |
| C4 | GET_DIAG_OUTPUT | `01 C4` | `on:u8` | |
| 01 | SYSTEM_RESET | `01 01` | "rebooting" | Replies, then resets ~10 ms later. USB drops and re-enumerates. |

### The panels as a fleet

Panel numbers are 1-based, as on the panel map. Commands that read "what the
controller holds" address no panel and are allowed while the display runs.

| Op | Name | Request | Reply payload | Notes |
|---|---|---|---|---|
| D0 | PANEL_INVENTORY_SCAN | `02 D0 action` | page 0 of 0xD1 | Looks for the panels again. `action` 0 = presence only (panels still present keep their fingerprints), 1 = then a fresh fingerprint sweep, 2 = then an identity sweep for 0xDE (feature bit 11; only for panel firmware with the identity queries: older panel firmware shows its PE04 error display when asked). The presence scan is done when the reply comes; the sweeps run in the background, one step per loop pass, and wait while a display runs or an SD transfer is under way. One step on a panel that does not answer can hold the reply to any command for about 3.4 s. Requires ALL_OFF (else status 10 "Stop display before rescanning panels") and no SD transfer. Feature bit 0. |
| D1 | GET_PANEL_INVENTORY | `01 D1` or `02 D1 first` | 18 B header + `n` × 5 B: `ver` = 1, `panel_count`, `flags`, `first`, `n` (≤ 32), `ref_crc32:u32`, `fp_len:u32`, `age_ms:u32`, `scan_id:u8`, then `status:u8, crc32:u32` per panel | One page of the inventory, from 0-based panel index `first`. `flags`: bit 0 presence valid, 1 fingerprints valid, 2 fingerprint sweep running, 3 a panel image is stored on the controller (`ref_crc32` is its CRC), 4 fingerprints cover a prefix of `fp_len` bytes only, 5 the scan after a start is still due (feature bit 12). `status`: 0 unknown, 1 absent, 2 present, 3 firmware matches the stored image, 4 differs, 5 fingerprinted but no stored image, 6 fingerprint failed. `scan_id` changes with every scan and wraps: pages with different ids are not of one inventory. With a stored panel image, `ref_crc32` and `fp_len` are the image CRC and size of its footer (0xE3), not of the whole file. While the scan after a start runs, a reply can take about 2.4 s. Feature bit 0. |
| DE | GET_PANEL_IDENTITY | `01 DE` or `02 DE panel` | summary 10 B: `ver` = 1, `flags`, `panel_count`, `panels_read`, `sweep_id`, `panel_in_progress`, `age_ms:u32`; one panel 62 B: `state`, `sweep_id`, 3 × 20 B pages | What the last identity sweep (0xD0 action 2) read; `panel` up to the number of panels of the active rows. Summary `flags`: bit 0 a sweep completed, bit 1 one runs. `state`: bits 0-2 pages 0-2 valid, 3 the panel was asked, 4 a page had an unknown format, 5 the panel answered with a status, 6 the panel was written to after the sweep (tables, label, firmware) and its pages were dropped. Page 0 (format 1): scan mode and its four window lengths, active and stored. Page 1 (format 2): the Triggered window table and trigger edge. Page 2 (format 3): chip id, label (type, serial, date) and a checksum of the configuration. A panel that did not answer the presence scan is not asked. Feature bit 11. |
| DC | GET_PANEL_BANK_WINDOWS | `02 DC panel` or `03 DC panel page` | 21 B: `panel_status`, then one page (20 B, the pages of 0xDE) | Asks one panel now for a page of its settings: 0 the scan mode and standard window table, 1 the Triggered window table and trigger edge, 2 chip id, label and checksum. Display stopped (else status 10); status 1 while a fingerprint or identity sweep runs, for a panel outside the active rows, and with "no valid reply:" and the bytes that came for a panel that does not answer (panel firmware without the query shows PE04). Panel firmware without pages answers every page with page 0: check the format byte. Feature bit 10 for page 0 (the request without a page byte), bits 10 and 11 for the page byte. |
| DD | SET_PANEL_BANK_WINDOWS | `0D DD first last action mode 4 × ns:u16` | `first`, `last`, `good`, then one `result` per panel of the range | Sets the scan mode and the four windows for panels `first` to `last`: mode 1 (bank windows) lights each of the four LED banks in its own window, mode 0 (one LED type) lights all columns in every window, so an LED is on for the sum of the four. `action`: 0 in force until the panel restarts, 1 also stored in the panel, 2 erase the stored table (the other bytes 0): the panel goes back to the default of its firmware. One window at most 45000 ns, the four together at most 48000. The controller sends the table, keeps away while the panels write (0.4 s after a store or erase, 1.5 s more for a panel that does not answer at first), reads every panel back and compares. `result`: 0 as asked, 1 no valid reply, 2 the panel holds something else, 3 the panel could not store or erase, 4 the panel answered with an error status or another page format, 5 the panel holds the table and its scan does not run it yet. `good` counts the results 0. Status 0 says the exchange ran, not that every panel took the table. No result but 0 says what the panel holds: 3 is the panel's flag that its last store or erase failed, which the controller looks at before it compares anything (a table that was sent is usually in force then, and the flash may hold the old record, the new one or neither); after 1 nothing is known. The reply names its range and nothing else: a host that timed out on a write cannot tell that write's late reply from the reply to its next write to the same panels. The identity records (0xDE) of the panels are dropped. Display stopped (else status 10); status 1 for a wrong request and during a sweep. Feature bit 10. |
| DF | SET_PANEL_TRIG_WINDOWS | `0C DF first last action 4 × ns:u16` or `0D DF ... flags` | as 0xDD | The window table a panel uses for Triggered patterns, and with `flags` bit 0 the trigger edge (1 = rising; without the byte, falling). Every command sets the edge with the table. Actions, limits, results and refusals as 0xDD; erase goes back to a table derived from the standard one (a third of each window) and to the falling edge. The controller does not check the windows against a line period: the row a trigger starts is the sum of the four plus 0.2 µs per lit bank, 0.7 µs per dark bank and 0.07 µs, about 1 µs after the edge. A panel that restarted without a stored table runs the derived table and the falling edge: read page 1 of every panel before a Triggered display. Panel firmware from before the edge byte shows PE05 on a set flag. Feature bit 11; the flags byte needs feature bits 11 and 14. |
| D9 | SET_PANEL_INFO | `0C D9 first last action type:u16 serial:u32 date:u16` | as 0xDD | The label of a panel: its type, serial number and date (days since 2000-01-01, 0 = none). `action` 1 stores it, on one panel (`first` = `last`); 2 erases the label of the range (the other bytes 0). Results and refusals as 0xDD. Feature bit 11. |
| D4 | GET_PANEL_REPLY_STATS | `01 D4` | 69 B + 2 B per panel of the build: `ver` = 1, `check_on`, `panels`, `panels_max`, u32 `checked`, `match`, `empty`, `none`, `mismatch`, `psram_empty`, `psram_none`, `psram_mismatch`, `absent`, `unchecked`, `shift[3]:u32`, `last_bad_panel` (0xFF = none, else number), `class`, `raw[4]`, `expected[3]`, `ms:u32`, then `bad:u16` per panel | The panel reply check: every panel answers each block with three bytes that confirm the block before, and the controller compares (also with the reply shifted by 1 and 2 bits, which the return path does at high SPI clocks). Each judged reply is one of: `match`; `empty` (`81 00 00`: the panel took no block); `none` (all 00 or all FF: nothing drove the line); `mismatch`. `empty`, `none` and `mismatch` are the bad replies, counted per panel too. After one of the short blocks that play a frame from the panels' memory the same three go to the `psram_` counters, which the firmware does not count as errors. `none` from a position the presence scan found empty counts as `absent`. `checked` is the sum of all of these; `shift[i]` counts the matches at a shift of i bits. The counters wrap. `02 D4 panel` (the first panel is 1; any panel of the build) gives one panel's counters, 43 B: `ver` = 1, `panel`, `flags` (bit 0 in a driven row, bit 1 its expected reply is known, bit 2 the inventory found it absent), `last_class` (of its last reply that was not a match: 1 empty, 2 none, 3 mismatch, 5-7 the same after a stored-frame block; 0xFF = none), u32 `match`, `empty`, `none`, `mismatch`, `psram_empty`, `psram_none`, `psram_mismatch`, `absent`, then `raw[4]` and `expected[3]` of that reply. Feature bit 3. |
| D5 | SET_PANEL_REPLY_CHECK | `02 D5 flags` or `03 D5 flags period` | as 0xD4 | `flags`: bit 0 check on (on after a start), bit 1 clear the counters. `period`: how often each panel's temperature goes to the telemetry log, in 100 ms (10 after a start, 0 = on change; feature bit 8; at 1, 20 panels write about 2.8 kB a second to the 64 kB ring). Allowed while the display runs. Feature bit 3. |
| D6 | GET_PANEL_DIAG | `02 D6 panel` | 21 B: `panel_status`, then the panel's record: `format` = 1, `temp_avg:i16`, `temp_last:i16` (0.1 °C, -32768 = no sample yet), `samples:u16`, `messages:u32`, `queue_drops:u16`, `errors_shown:u16`, `frames_skipped:u16`, `sample_us_max:u8`, `scan_faults:u16` | The controller asks ONE panel (the first is 1, within the active rows) for its diagnostics record and reads the answer in the next transaction; the record is the panel firmware's and the controller does not read it. Display stopped (else status 10); refused with status 1 while a fingerprint or identity sweep runs, and for "no valid reply" (the reason, a colon, and the 24 bytes read, in hex). After "no valid reply" the panel may still wait for its read and would lose the next message: send ALL_OFF (three dark frames; the library does). Only for panel firmware with the query: older firmware shows PE04. Feature bit 6. |
| D8 | GET_PANEL_TAIL | `01 D8` | 4 B + 4 B per panel of the build: `ver` = 1, `flags`, `temp_period`, `panels`, then `temp:u16` (0.1 °C, 0xFFFF = none), `status` (0xFF = none), `age` (0.1 s, 254 = 25.4 s or more, 0xFF = none) | The latest temperature and status flags each panel sent with its replies. `flags`: bit 0 reply check on, bit 1 temperatures are logged. `02 D8 panel` (the first panel is 1; any panel of the build) gives one panel's full record, 41 B: `ver` = 1, `panel`, `flags` (bit 0 in a driven row, bit 1 the inventory found it absent), `temp:u16`, `status`, `last_error` (0 = ERR, 1-99 = PE01-PE99, 100-127 = CE; 0xFF = none), u32 ages in ms of the temperature, the status and the error event (0xFFFFFFFF = none), u32 `accepted`, `rejected`, `stale`, `unknown`, `error_events:u16`, `matched:u32` (the reply check's count for this panel). The four counts and `error_events` are cleared with the reply check's counters. Feature bit 8. |

### Panel firmware (in-system programming)

| Op | Name | Request | Reply payload | Notes |
|---|---|---|---|---|
| E0 | SET_FIRMWARE_FILE | `E0 size:u64 data` | `crc32:u32` (CRC-32/ISO-HDLC of stored bytes) | Writes `/firmware/panel.bin`. Requires ALL_OFF and no transfer. Blocking; idle timeout 30 s. |
| E3 | GET_FIRMWARE_INFO | `01 E3` | 32 B footer: `magic[8], version[16], crc32:u32, size:u32` | Status 1 if no image. |
| C8 | G6_PROGRAM_PANEL | `02 C8 panel_number` | ASCII result message | 1-based panel number. Requires ALL_OFF. Blocks for several seconds. |
| C9 | G6_VERIFY_PANEL | `02 C9 panel_number` | ASCII result message | Status 0 = CRC match. Requires ALL_OFF. |

### Reserved / rejected opcodes

`06` SWITCH_GRAYSCALE replies status 1 with an explanation (dropped for G6).
`C0`, `C7`, `71`, `73` are defined in `commands.h` but not implemented. They,
and **every other unknown opcode**, are handled as an unknown command:
**the arena shows a "CE 01" error glyph** for 750 ms (which stops any running
display) and the reply is status 1 "Unknown command". Hosts must therefore
**not probe** for optional commands; they must gate on the capability/feature
flags below.

## Capability and feature flags

`GET_CONTROLLER_INFO.capability` (`constants.h:187`):

| Bit | Name | Meaning |
|---|---|---|
| 0 | g6_mode | Always 1 on G6 |
| 1 | v2_local_storage | |
| 2 | mode_1_tsi | |
| 3 | v3_triggered | |
| 4 | v3_gated | |
| 5 | io_ext | 0xA3, 0xA4, 0xAC, 0xAD present |
| 6 | ai_cal | 0xA5, 0xA6, 0xA7 present |
| 7 | health | 0xCA and 0xCB present |

The capability byte is full. Newer command families are advertised in the
**feature list** that follows the MAC address in the same reply
(`constants.h`, `feature_bit_*`): `n` bytes, little-endian, bit *k* = feature
*k*. A bit is never reused. The library decodes all `n` bytes and keeps bits
it does not name (`Feature` in `protocol.py`).

| Bit | Name | Meaning / gates |
|---|---|---|
| 0 | panel_inventory | 0xD0, 0xD1 |
| 1 | qwiic | 0xB0, 0xB1 (boards with the Qwiic jack) |
| 2 | ai_sampler | 0x90, 0x91 |
| 3 | panel_reply_check | 0xD4, 0xD5 |
| 4 | mode4_input | 0x08 parameter 12 (input of a closed-loop trial) |
| 5 | psram_range | 0x3A takes `index:u16` and a last byte (a range when bit 14 is set) |
| 6 | panel_diag | 0xD6 |
| 7 | ai_cal_short_span | 0xA6 commit takes a method byte |
| 8 | panel_tail | 0xD8; temperature log period in 0xD5 |
| 9 | dio34_pwm | 0x92, 0x93 |
| 10 | panel_windows | 0xDC, 0xDD |
| 11 | panel_identity | 0xDE, 0xD0 action 2, 0xDC pages 1 and 2, 0xD9, 0xDF |
| 12 | boot_scan_flag | 0xD0 / 0xD1 flags bit 0x20 (start-up scan pending) |
| 13 | pattern_block_read | 0x8C |
| 14 | range | Brightness is a range 0-6 (0 = full, each step half), not a duty: the last byte of each panel block of a stream frame and of 0x3A, the optional byte of 0xFF, and (plus one, 0 = the pattern's stored byte) parameter 11 of 0x08. Also: 0x30 turns the outputs off; 0xDF takes a trigger-edge byte |
| 15 | modes | 0x1D, 0x1E, 0x94, 0x95, 0x97 (builds with the metronome) |
| 16 | power_input | 0x9A, 0x9B (arena_10-10 v2) |
| 17 | larger_pattern | A pattern with the build's columns and more rows than the active rows is played: rows 1 to the active rows are sent, the blocks of the other rows are read (the frame CRC covers them) and not sent. Fewer rows or other columns are refused. 0x88 reports the file's rows |
| 18 | led_scan | 0xDA, 0xDB (arena_10-10 v2) |
| 19 | panel_raw | 0xD7 |

Feature lists of the three builds (2026-12-30): `arena-10-10-v2` `0x000FFFFF`,
`arena-10-14` `0x000AFFFF`, `arena-10-10-v1` `0x0002FFFD`.

`GET_FIRMWARE_VERSION.flags` (`Version.h`):

| Bit | Meaning | Gates |
|---|---|---|
| 0 | Dirty working tree at build | — |
| 1 | DEBUG_SERIAL build (diagnostic text may appear) | — |
| 2 | Telemetry ring present | 0xA8, 0xA9 |
| 3 | Crash report + health v2 present | 0xCC |
| 4 | Free-running refresh timer | — |
| 5 | SD fast path | 0xCD |
| 6 | SD diagnostics | 0xCE |
| 7 | The build knows Digital IO 3 and 4 | 0xAE, 0xAF |

## Pattern file format (.pat)

Patterns on the SD card (and uploaded with 0x85) use the G6 v2 format. The
layout below is what the firmware validates (`SdManager.cpp:validateHeader`,
`readFrame`) and what `reference/js/pat-encoder.js` / `pat-parser.js` write and
read. The firmware passes panel blocks to the panels unchanged, apart from the
display-mode bits and an optional per-trial range.

### Header (18 bytes)

| Offset | Field |
|---|---|
| 0–3 | Magic `"G6PT"` |
| 4 | bits 7–4: format version (**must be 2**); bits 3–0: arena_id bits 5–2 |
| 5 | bits 7–6: arena_id bits 1–0; bits 5–0: observer_id |
| 6–7 | `frame_count:u16` (must be > 0) |
| 8 | panel rows |
| 9 | panel cols |
| 10 | `gs`: 1 = GS2 (on/off), 2 = GS16 (16 levels) |
| 11–16 | panel mask, 48 bits, bit *i* = panel *i* (byte 11 bit 0 = panel 0) |
| 17 | CRC-8/AUTOSAR over bytes 0–16 (poly 0x2F, init 0xFF, xorout 0xFF, not reflected; check "123456789" → 0xDF) |

The firmware rejects a file unless its rows and columns are those the
controller drives, or, with feature bit 17, the same columns and more rows
(`CE_ARENA_MISMATCH` otherwise), the mask has at most rows × cols bits set
(48 panels at most), and the
magic, version, CRC-8, frame count and `gs` are valid (`CE_HEADER_CRC`).
arena_id and observer_id are host metadata only. The JS parser also reads an
older 17-byte v1 header; the firmware does not accept v1.

### Frames

`frame_count` frames follow the header back to back. Each frame is:

| Part | Size | Content |
|---|---|---|
| Prefix | 4 | `'F','R', frame_index:u16` |
| Panel blocks | panels × 53 (GS2) or × 203 (GS16) | One block per panel, row-major, panel row 0 = **bottom** of the arena |
| Trailer | 2 | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no xorout; check → 0x29B1) over prefix + blocks, little-endian |

The firmware checks the `"FR"` magic and the CRC-16 of every frame it
displays (`CE_FRAME_CRC`). It does not check `frame_index`.

A **stream frame** payload (0x32) is exactly one frame without its trailer.

### Panel block

| Offset | GS2 (53 B) | GS16 (203 B) |
|---|---|---|
| 0 | header: bits 6–0 = protocol version 1, bit 7 = even parity | same |
| 1 | display opcode `0x10` (written as oneshot) | `0x30` |
| 2… | 50 bytes, 1 bit/pixel, MSB first | 200 bytes, 4 bits/pixel, even pixel in high nibble |
| last | brightness range 0–6 (0 = full, each step halves it) | same |

- **Parity:** bit 7 of byte 0 is chosen so the number of 1 bits in
  {byte 0 bits 6–0, all following bytes} is even (`G6PanelProtocol.h:stamp_header_parity`).
- **Opcode:** the low 2 bits (display mode) are rewritten by the firmware at
  display time from the panel display mode in force (the operating mode's),
  so the file value does not matter.
- **Range:** the last byte is a brightness range, 0 (full) to 6 (1/64); the
  controller never sends a larger value to a panel. A trial's `range`
  parameter (0x08) replaces it at display time. Files written before the
  range store a duty (1–255) there; the controller refuses them (CE 12)
  unless the trial names a range. The JS encoder in
  `webDisplayTools` (`js/pat-encoder.js`, branch `claude/bringup-lab391`,
  2026-12-30) still writes 128 by default, which makes an old file.
- **Pixel order:** row-major, **starting at the top row of the panel**:
  `pixel = row_from_top × 20 + col`, col 0 = left. This is what the panel
  firmware does (`reference/panel/message.cpp:to_pattern_gray_2/16` unpacks
  pixel *n* into matrix row *n* / 20; `isp_logic.h:74` states "Row 0 = top"
  for the matrix, and its built-in ERR and smiley glyphs read upright with
  that convention). The `.pat` encoder in `pat-encoder.js` follows it too.
  **Confirmed on hardware:** the controller's error glyph, which is packed
  bottom row first, shows on the panels upside down with the digits above "CE".
  Across the arena, panel blocks are in row-major order starting from the
  **bottom** row of panels, columns left to right, so block *k* is panel
  number *k* + 1 (as used by PROGRAM_PANEL / VERIFY_PANEL). A host image with
  row 0 at the bottom must therefore flip rows *within* each panel when
  packing. **Confirmed on hardware** (2×10 build, panels 4 and 5 fitted,
  2026-11-04): the image's bottom panel row, column 3 lit panel 4; the top
  panel row lit nothing; the top-left 6×6 pixels of each panel lit the
  top-left corner of panels 4 and 5; panel 4 is left of panel 5.

## Telemetry records

`GET_TELEMETRY_BLOCK` reply header (18 B): `t_now_us:u32, first_seq:u32,
n_records:u16, dropped:u32, more:u8, flags:u8, boot_count:u16`. Header flags:
bit0 events enabled, bit1 ring survived a reboot, bit2 ring disabled (heap
collision), bit3 synthetic producer on.

Records follow back to back (`Telemetry.h`):

| Offset | Field |
|---|---|
| 0 | `len:u8` (whole record) |
| 1 | `type:u8` — 1 CMD, 2 FRAME, 3 STATE (0 PAD is never returned) |
| 2 | `seq:u32` |
| 6 | `t_us:u32` (raw `micros()`; wraps every ~71.6 min) |
| 10 | type-specific payload |

- **CMD** (13–21 B): `cmd:u8, status:u8, plen:u8, request_bytes[plen ≤ 8]`.
- **FRAME** (26 B): `idx:u16, pattern:u16, sd_load_us:u32, spi_us:u16,
  req_age_us:u32, superseded:u8, flags:u8`.
- **STATE** (14 B): `kind:u8, code:u8, arg:u16`; kinds as listed in
  `Telemetry.h`. The library names kinds 1–14, 15 (an edge on Digital IO 3
  or 4: `t_us` is the time of the edge, `code` bits 2:0 the port, bit 7 the
  level after it, bit 6 an overflow marker, `arg` the port's count of
  recorded edges), 18 (a logged sample of an analog input, see 0x90: `t_us`
  is the start of the log interval, `code` bits 5:0 the input (1 or 2), bit 7
  calibrated, bit 6 the input was at an end of its range, `arg` the mean of
  the interval in millivolts as an int16) and 23 (the host timeout dropped a
  PWM duty: `code` bit 0 port 3, bit 1 port 4, `arg` the timeout in
  seconds); other kinds come as their number.

The intended drain loop: send `ack_seq = 0xFFFFFFFF` first, then
`ack_seq = first_seq + n_records - 1` of the last block received, repeating
while `more` is 1. A lost reply is recovered by resending the same ack.

## Asynchronous messages

**None.** The firmware never sends unsolicited frames. Every frame is a reply
to a command, except:

- raw bulk bytes after a 0x84 / 0x8A header (solicited), and
- `0xFF`-prefixed diagnostic text lines on DEBUG_SERIAL builds.

Anything "streamed" from the device (frame position, analog inputs, health,
telemetry events) must be **polled** by the host. The telemetry ring is the
designed mechanism for a complete event log (commands, frame changes, state
changes) with no gaps.

## Error handling

### Status codes

| Status | Name | Typical source |
|---|---|---|
| 0 | OK | |
| 1 | generic error / `CE_UNKNOWN_CMD` | Most validation failures (message in payload); unknown opcode |
| 2 | `CE_BAD_PAYLOAD_LEN` | (used as glyph code; replies use 1) |
| 3 | `CE_BAD_PARAM` | Index out of range (SD manager) |
| 4 | `CE_SD_NOT_PRESENT` | No SD card |
| 5 | `CE_SD_FILE_ERROR` | File missing / unreadable / rename or delete failed |
| 6 | `CE_HEADER_CRC` | Bad pattern header (magic, version, CRC-8) |
| 7 | `CE_FRAME_CRC` | Bad frame CRC-16 |
| 8 | `CE_ARENA_MISMATCH` | Pattern geometry does not fit this arena |
| 9 | `CE_MANIFEST_WRITE_ERROR` | Manifest update failed |
| 10 | `CE_DISPLAY_ACTIVE` | Command needs ALL_OFF |
| 11 | `CE_SD_FORMAT_ERROR` | Purge (format) failed |
| 12 | `CE_OLD_PATTERN` | (glyph code; the reply is status 1) A frame of a pattern file holds a duty, not a brightness range |

Codes 2–11 appear as reply statuses from the SD handlers (0x83, 0x86,
0x88, 0x8F) and from `CE_DISPLAY_ACTIVE` guards. The I2C transfer (0xB1)
uses statuses 2, 4 and 5 with its own meanings (no answer, bus fault, short
read), which are not these codes. Display-start failures
(0x08, 0x03, 0x70) always reply status 1, but show the precise CE code as a
glyph on the arena. The ASCII payload is the only way to tell status-1
errors apart.

### Error glyph side effect

These failures put the arena into `ERROR_DISPLAY` ("CE NN" on every panel)
for 750 ms, then `ALL_OFF`, **stopping whatever was being displayed**:
unknown opcodes; TRIAL_PARAMS too short / bad mode / load failure;
SET_PATTERN_ID load failure; SET_FRAME_POSITION with no pattern, index out of
range, or read failure. With
the range (feature bit 14) also: TRIAL_PARAMS parameter 11 above 7 (CE 03); a
frame of an old pattern file loaded without a per-trial range (CE 12, see
below); DISPLAY_PSRAM_INDEX with another length (CE 02) or a range above 6
(CE 03). A range above 6 in ALL_ON or STREAM_FRAME is refused with status 1
and **no** glyph: the display stays as it is. The library should validate
arguments locally so that these are not triggered by host bugs.

In an operating mode with **dark on error** (2P imaging), none of these shows
a glyph: the arena goes to `ALL_OFF` at once, so no glyph light reaches the
sample. The reply carries the same status and text, and the telemetry record
of the error has argument 1 (dark, no glyph shown) instead of 0.

`CE 12` (`CE_OLD_PATTERN`): a frame holds a block whose last byte is above the
largest range, so the file was written for the retired duty byte. The check
is made on each frame as it is loaded, so a duty in a later frame ends a
running trial at that frame.

### Malformed input

| Input | Device behaviour |
|---|---|
| Unknown first byte | Receive buffer discarded, no reply → host timeout |
| Stream frame too large for buffer | Receive buffer discarded, no reply |
| Stream frame of wrong (but bufferable) size | ALL_OFF, status 1 |
| 0x83 with `name_len` 0 or ≥ 64 (opcode-first) | Receive buffer discarded, no reply |
| Binary command with wrong parameter count | Status 1 with "Expected […]" message (per handler) |
| Command or stream frame still incomplete 250 ms after its last byte | Dropped, no reply → host timeout |

After input it discards or drops, the device ignores what arrives until 20 ms
have passed without a byte, so the rest of a broken command is not read as
commands.

### Recovery

After a timeout, the reply may still arrive, whole or in part. A host can
drop whole late replies before it sends the next request. It must not drop
part of a reply (a plain discard of the receive buffer does, and the JS host
does that): the rest would then be read as replies of its own. A late reply
is skipped if it echoes another opcode, but it
cannot be told from the reply to a new request with the same opcode. This
library therefore waits, before the first request after a timeout, until
nothing but text lines has arrived for 0.3 s, and drops what arrives
meanwhile (`Transport.resync`); if bytes still arrive after 3 s it does not
send. A reply can be later than that: one step of a panel sweep on a panel
that does not answer holds any reply for about 3.4 s. So the library then
sends one request of its own, the marker, and waits up to 5 s for the
answer. The device answers in the order it receives, also the I2C commands
(the next command of a host stays queued until the I2C reply is sent), so
that answer proves that every earlier reply has come.

The answer to the marker must not be a late reply itself. The library has
two markers, GET_FIRMWARE_VERSION and GET_HEALTH (GET_CONTROLLER_INFO alone
for firmware that does not report its version), and sends one whose command
did not time out and has no marker still unanswered. If a marker is not
answered, the next request is preceded by the other marker: a device that
was not listening never saw the first, and the answer to the second, which
was sent later, proves as much. With every marker unanswered the library
sends nothing more and waits, at each request, for the answer to the marker
it sent last. When no marker can serve at the start of a recovery (the only
one's own command timed out), the quiet line is all it goes by; that marker
then stays out of use until the answer to another marker has come or the
port is opened anew, because a late reply of its command would pass for
its answer. The answer
to a marker says nothing about a request sent after it (STOP_DISPLAY and
ALL_OFF are sent without that answer when it does not come): after such a
request another marker follows. The reply to such a request counts as its
own only when no earlier request of the command is still without a reply.
While part of a reply is held, no marker is sent: its answer would be read
as the rest of that reply. A request number in the reply would make
all of this unnecessary.

A request the device received only in part stays with it for 250 ms after
its last byte; until then it takes the next bytes as the rest. The quiet
time above is longer, so a marker is not taken for the rest of a request
that was cut short. Waiting does not help when raw bytes of a file are
still on their way (they can look like replies). The same holds for a
reply of which only a part has come: the library keeps that part and reads
the rest with it when it comes, but when nothing follows within the quiet
time, the rest could later be read as replies of its own. After a write
that timed out, a bulk transfer that failed, or such a part of a reply,
this library closes the port and sends nothing more. Connecting again
sends nothing for 0.3 s first. A device whose main loop runs has by then
dropped a command or stream frame that was cut short, so the first request,
GET_CONTROLLER_INFO, is not taken for its last bytes, which for a command
that stores something are values. The request is repeated until it is
answered (a device that is starting, or one that holds stray bytes it
received in the meantime). The wait lowers the risk and is no proof: a
device that is busy for longer than that (one step of a panel sweep can take
3.4 s) reads the new bytes before it looks at the time, and bytes of the
old request that reach it late start the time anew. A reply to a command
the library did not send is logged as a stale response; after a connection
that logs one, read back what the command that was cut short would have
stored. An upload that was cut short is not covered at all: the next bytes
become the rest of the file, until the device gives up on the upload.

## Timing

| Item | Value | Source |
|---|---|---|
| Normal command reply | well under 1 ms of device time; JS uses a 500 ms timeout | `arena-link.js:70` |
| PURGE_MEMORY (0x8F) | tens of seconds to minutes (SD format); JS uses 120 s | `arena-wire-g6.js:583` |
| G6_PROGRAM_PANEL / VERIFY (0xC8/0xC9) | several seconds | `CommandProcessor.cpp:2729` |
| GET_SD_ARCHIVE (0x8A) header | proportional to file count (stat of up to 258 files) | |
| Bulk download (0x84/0x8A) | device aborts after 2 s with no host read progress, or 60 s idle | `SerialManager.cpp:sendRaw` |
| Bulk upload (0x85) | 30 s idle → abort and drain (≤ 5 s more), then status 1 | `CommandProcessor.h:259` |
| Rejected bulk upload | device drains: 5 s idle / 15 s absolute | `CommandProcessor.cpp:drainBulkData` |
| Firmware upload (0xE0) | 30 s idle | |
| SYSTEM_RESET | reply then reset after ~10 ms; USB re-enumerates (~1–3 s) | |
| Boot | panels blanked at boot and again 3.5 s after reset | `constants.h:panel_late_boot_blank_ms` |
| Error glyph hold | 750 ms, then ALL_OFF | `constants.h:error_display_hold_ms` |
| Trial duration tick | 10 ms | `constants.h:duration_tick_ms` |
| Mode 4 AIN sampling | 500 Hz | |
| Hardware watchdog | 2 s (30 s during long ops) — a wedged controller resets itself | `Health.h` |

### Refresh rate and measured performance

The **refresh rate** is how often the controller re-sends the current frame
to all panels over SPI. A new frame reaches the panels at the next frame
start. The rate is the operating mode's (400 Hz in both modes, for GS2 and
GS16 content alike) until the host sets one with SET_REFRESH_RATE: that rate
then applies to all content until the controller reboots or an operating mode
is set. The controller sends the panel pairs of a frame on the ticks of an
8000 Hz clock (the metronome), spread evenly over the frame period, so a rate
must divide 8000 and leave one tick or more per pair; the largest rate is
800 Hz with 20 panels and 400 Hz with 40.

**The measurements below are of an earlier firmware** (`12bba7e9`, 2026-11-05,
before the metronome: per-grayscale default rates of 300 / 1000 Hz, rates up
to 3000 Hz accepted). They are kept for the host-side numbers (commands per
second, USB round trips) and have not been repeated on current firmware.
Debug build, 2x10 controller, 25 MHz SPI, Linux host in a VM. No panel errors
were seen at any rate.

| Refresh (set) | GS16 transfers achieved | GS2 transfers achieved |
|---|---|---|
| 300-1250 Hz | as set | as set |
| 1500 Hz | 1282/s (SPI saturated) | as set |
| up to 3000 Hz | — | as set |

Host-paced frames, sent as fast as possible ("shown" = distinct frames that
reached the panels; for streamed frames, at most min(sends, transfers)):

| Method | Refresh | Commands/s | Frames shown/s |
|---|---|---|---|
| SET_FRAME_POSITION (SD, GS16) | 300 Hz | 571 | 298 |
| | 500 Hz | 478 | 473 |
| | 1000 Hz | 353 | 352 |
| STREAM_FRAME GS16 (4064 B) | 300 Hz | 1107 | ≤ 300 |
| | 1000 Hz | 951 | ≤ 951 |
| | 1250 Hz | 415 | ≤ 415 |
| STREAM_FRAME GS2 (1064 B) | 1000 Hz | 2340 | ≤ 1000 |

Each refresh transfer blocks the controller's main loop (about 0.7 ms for a
2x10 GS16 frame), so higher refresh rates leave less time for commands; at
1250 Hz and above, GS16 transfers saturate SPI and command handling drops
sharply. A streamed frame takes effect when it arrives, so it is displayed
if the host sends frames no faster than the refresh rate (each frame then
stays in place for at least one refresh period). An SD frame
(SET_FRAME_POSITION) takes effect only after the controller has read it from
the card, which usually takes about 1.7 ms but occasionally stalls; at fps
close to the refresh rate a delayed frame can then be replaced before it is
shown (seen once: 1 of 99 frames at 200 fps with a 300 Hz refresh). For SD
playback that must show every frame, keep fps well below the refresh rate or
raise the refresh rate, and check with `play_frames(..., verify=True)`.

### Concurrency

- The device parses one command at a time and has **one response buffer**. A
  response that the host has not drained yet can be **overwritten** by the next
  command's response. The host must wait for each reply before sending the next
  command (single flight).
- During a bulk transfer the device does not process other commands on the
  serial link. The host must not send anything until the transfer completes.

## Quirks

1. **Binary command length limit.** Length byte must be ≤ `0x31`, so a binary
   command carries at most 48 parameter bytes. SET_AO_LUT therefore accepts at
   most 21 entries per command, although the firmware buffer holds 4096
   (`CommandProcessor.cpp:938` checks only `needed ≤ 255`).
2. **Display keeps running after the host disconnects.** USB CDC disconnect
   does not change the device state. A "safe" close must send ALL_OFF (see
   [Host-side decisions](#host-side-decisions)).
3. **GET_SD_INFO** returns its full payload with status 1 when no card is
   mounted.
4. **SET_REFRESH_RATE is sticky** for the rest of the boot: after one explicit
   rate, the per-grayscale defaults are no longer applied.
5. **Index shifting.** DELETE and RENAME re-sort the 1-based pattern indices;
   cached index → name maps must be refreshed afterwards.
6. **Patterns must match the arena.** A pattern with other columns or fewer
   rows than the controller drives is rejected (`CE_ARENA_MISMATCH`); with
   feature bit 17 a pattern with more rows is played (the first rows).
7. **Status 1 is overloaded.** It means both "generic error" and
   `CE_UNKNOWN_CMD`; only the ASCII message distinguishes them.
8. Bulk download failures are silent: the only signal is a short byte count.

## Discrepancies

Firmware and JS disagree in the places below. The library follows the firmware.

| Topic | Firmware | JS | Decision |
|---|---|---|---|
| SET_AO_LUT (0xA2), SET_PATTERN_ID (0x03), PSRAM (0x3A) | Implemented | Not encoded | Implement. |
| GET_AO_VOLTAGE meaning | DAC hardware readback (quantized) | "last commanded level" | Document as readback. |
| GET_ANALOG_IN length | 5 bytes (4 before the flags byte) | Optional 5th flags byte | Decode the flags; a 4-byte reply is not read (`ProtocolError`). |
| GET_PATTERN_INFO byte 11 | The stored brightness range (a duty in an old file) | `stretch` / `dutyCycle` | Name it `stored_byte`; `brightness_range` is None for an old file. |
| GET_HEALTH size/version | ver 5, 114 bytes (code); header comment still says ver 1 / 66 B | Decodes 55 B base + tails up to v5 | Decode by length like the JS, documenting v5. |
| GET_CRASHREPORT gate | flags bit 3 | One comment says bit 2, another bit 3 | Bit 3. |
| GET_CONTROLLER_INFO without a feature list, or with a list of no bytes | Sends 4 feature bytes | `featureBits` null | `features` empty and `feature_bytes` None or 0: `Feature.X in info.features` needs no check for None. |
| SET_SD_DIAG gate | flags bit 6 | Comment says bit 5 | Bit 6. |
| GET_TELEMETRY_BLOCK max_bytes | Capped at 178 | Default 180 | Default 178. |
| SET_SPI_CLOCK range | Clamps to 1–30, echoes applied | Throws outside 1–30 | Validate 1–30 locally (clearer errors); return the applied value. |
| Comments on 0xC1/0xC2 encoders | — | Say `01 C0` / `01 C1` | JS comment typos; opcodes are 0xC1 / 0xC2. |
| Stream frame sizes | Depend on build (20/40/48 panels) | Default 20 panels | Derive from GET_FIRMWARE_VERSION rows × cols. |
| Pixel row order inside a panel block | Controller passes blocks through. **Panel firmware** (`reference/panel/`): first 20 pixels = **top** row. But the controller's own error glyph (`ErrorGlyph.cpp:72-82`) packs the **bottom** row first, citing the g6_04 spec ("origin bottom-left, pixel_num = row_from_bottom × 20 + col"). | `pat-encoder.js`/`pat-parser.js`: top row first. `g6-encoding.js` ("matches MATLAB `g6_encode_panel.m`"): bottom row first. | **Top row first**, as the panel firmware does (matches `pat-encoder.js`). Confirmed on hardware: the controller's "CE NN" glyph appears vertically flipped (upside-down digits above "CE"). This is a controller-firmware bug in `ErrorGlyph.cpp`, and the g6_04 spec text and `g6-encoding.js` are out of step with the panel firmware. |
| Partial arenas (panel mask with gaps) | Mask popcount checked only | Encoder assumes full grid | Full grid only for now. |

## Host-side decisions

Behaviour the library adds on top of the wire protocol, as agreed in review.

- **Connecting clears stray input held by the controller** (2026-11-11). The
  USB parser has no inter-byte timeout and is not reset when a host
  connects, so bytes received before the host connects can leave it holding
  the start of a command (at most 50 bytes for a binary frame) that swallows
  the host's first request. Seen on hardware: with a debug build powered on
  with USB connected, the start-up text waiting in the Teensy is echoed back
  by the Linux tty (echo is on until pyserial configures the port), and
  `" G6 arena…"` reads as a 32-byte command with opcode 0x47. If the first
  GET_CONTROLLER_INFO goes unanswered, the host resends it up to 26 more
  times (0.1 s each), which completes any such command; the stray command's
  reply and late answers are discarded. A stray stream-frame header (0x32)
  claiming more than 50 bytes is not covered. Text junk claims at least
  0x2020 = 8224 bytes, which a 2x10 build's receive buffer (about 4 KB)
  cannot hold, so the firmware discards it; builds with more panels have a
  larger buffer and could wait for it.
- **Close sends ALL_OFF by default.** Closing the connection (explicitly or by
  leaving a `with` block, including on an exception) sends ALL_OFF before
  releasing the port, so the arena goes dark. This can be turned off per
  connection with `Device.open(..., all_off_on_close=False)` (or the
  `all_off_on_close` attribute), for example to leave a stimulus running after a script exits.
  The ALL_OFF is best-effort: if the device has already disappeared, close
  still releases the port and does not raise.
- **Patterns are built from pixel arrays.** The library builds and parses
  `.pat` files and stream-frame payloads from whole-arena pixel arrays
  (GS2: 0/1, GS16: 0–15), handling panel splitting, row order within panels,
  packing, parity and CRCs. numpy is a required dependency (decided
  2026-11-06; it was an optional extra before): images may be numpy arrays
  or nested lists, and frames are returned as uint8 numpy arrays.
- **Pixel array orientation is selectable, top-origin by default.** Every
  function that takes or returns a pixel array has an `origin` argument named
  after matplotlib's `imshow`: `"upper"` (default) means row 0 is the top of
  the arena; `"lower"` means row 0 is the bottom (the `pat-encoder.js` /
  MATLAB / G4 convention). Columns run left to right in both. The library
  converts to the on-wire order (top row first within each panel) internally.
- **Auto-detect is optional, and probes by default.** VID/PID `16C0:0483`
  matches any Teensy running USB serial, so:
    - An explicit port skips detection entirely; no other port is touched.
    - `find_ports()` lists VID/PID matches and sends nothing.
    - With no port given, a single match is opened directly. With several
      matches, each is confirmed with `GET_CONTROLLER_INFO` (`01 C2`); this
      probing is on by default and can be turned off with `probe=False`.
      If the choice is still ambiguous, an error lists the candidates and
      asks for an explicit port.
- **Unsupported commands are refused locally.** On connect the library reads
  `GET_CONTROLLER_INFO` (0xC2) and, when capability bit 7 is set,
  `GET_FIRMWARE_VERSION` (0xCB). A method whose command is gated by a
  capability bit, feature bit or firmware flag that the device does not advertise (see
  [Capability and feature flags](#capability-and-feature-flags)) raises
  `UnsupportedCommand` without sending anything, so it can never trigger the
  CE 01 glyph. Ungated commands are always sent. Opcodes this firmware does
  not implement at all (the reserved ones and the newer-firmware commands
  listed under [Discrepancies](#discrepancies)) are not exposed.
- **Diagnostic and bench commands live in a `diagnostics` namespace.** All
  firmware commands are supported, but the ones meant for bench work and
  post-mortems are grouped under `device.diagnostics` so the main API stays
  focused on running experiments: GET_HEALTH (0xCA), GET_CRASHREPORT (0xCC),
  GET_SD_INFO / SET_SD_DIAG (0xCD / 0xCE), GET/SET_DIAG_OUTPUT (0xC3 / 0xC4)
  and GET/SET_SPI_CLOCK (0xC5 / 0xC6). The telemetry ring (0xA8 / 0xA9) has
  its own `device.telemetry` group (changed in M6: frame and state events are
  useful for ordinary experiment logs, not just debugging). The telemetry
  **watchdog bits**
  (SET_TELEMETRY bits 4–6: disable or starve the watchdog, which resets the
  controller) are **not exposed**; the library always sends them as 0. Panel
  firmware update (0xE0, 0xE3, 0xC8, 0xC9) is maintenance rather than bench
  debugging and gets its own group, `device.panel_firmware`.

- **Arenas are described by geometry, with built-in presets.** An `Arena`
  has a full panel grid (rows × cols), the installed columns, and optionally a
  name and an arena id (written to the `.pat` header `arena_id` field; the
  controller ignores it). The eight G6 arenas from the JS registry are built in
  as presets: 1 `G6_2x10`, 2 `G6_2x8of10`, 3 `G6_3x12of18`, 4 `G6_3x16_full`,
  5 `G6_3x10`, 6 `G6_4x10`, 7 `G6_1x12of18`, 8 `G6_3x10of14`. Other arenas
  are described directly (`Arena(rows, cols, installed_columns=..., arena_id=...)`).
  Loading the maDisplayTools YAML arena registry was planned as an option but
  dropped (2026-11-09); new arenas are added to the built-in list instead.
- **SD patterns can be chosen by file name.** `start_trial`, `show_pattern`,
  the playback methods and the pattern-library methods (`name`, `info`,
  `download`, `rename`, `delete`) take `pattern`: a 1-based id or a file name
  (decided 2026-11-09; library methods added 2026-11-11). Names match case-insensitively with `.pat` optional,
  as FAT file names do; an unknown name raises `KeyError`. The firmware only
  loads by id, so a name is resolved by listing the card
  (GET_PATTERN_FILENAME per pattern). Ids shift when files are added, renamed
  or deleted, so names are the stable choice.
- **Optional pattern-name cache** (decided 2026-11-09, off by default):
  `Device.open(cache_patterns=True)` or `dev.patterns.cache = True` reads the
  names once. Each lookup then checks the card's name at the cached id with
  one GET_PATTERN_FILENAME, re-reading the list if the check fails or the name
  is not cached, so changes made outside the library cannot select the wrong
  pattern. Library changes (upload, rename, delete, format) and reconnects
  re-read the list rather than predicting the firmware's sort order. Listings
  always read the card.
- **Patterns are full-grid.** The panel mask is always "all panels"; columns
  that are not installed are left blank. This matches the JS tools
  (`pattern-set.js`: the controller cannot play partial-arena patterns).
- **Rig geometry is mapped onto the firmware build.** The rig (physical arena)
  may be smaller than the grid the controller firmware is built for (e.g. a
  3×10 rig on 4×10 firmware; panels that are not present are ignored). Stream
  frames and patterns encoded for upload use the firmware's grid, following
  `studio-stream-geometry.js`: grid column *c* → firmware column *c* (installed
  columns must fit); rig rows are repeated up the frame to fill the firmware's
  rows. Firmware that does not report its geometry (no capability bit 7) can
  only stream 20-panel arenas unless the user states the geometry. **Row
  repetition vs. blank padding is not yet verified on hardware.**
- **Streaming means polling, exposed as blocking iterators.** The firmware
  sends nothing unsolicited, so:
    - `device.telemetry.events()` drains the telemetry ring continuously and
      yields frame, state and command events. A record is acknowledged only
      after it has been yielded (by the next poll), and the library remembers
      the last sequence number, so stopping and restarting the loop neither
      loses nor repeats events. Sequence gaps (ring overflow) are logged and
      counted.
    - `device.sample(read, rate_hz=...)` calls any read method at a fixed
      rate (drift-free schedule; late samples are skipped and counted).
    - Timestamps are **wall-clock** (`time.time()`). Telemetry times are
      derived from the controller's microsecond clock relative to the
      `t_now_us` in each reply, so the 71.6-minute wrap needs no unwrapping.
      Records written before the controller's last reset (the ring survives
      resets) have no host time. The raw controller time is always kept.
    - Host-paced frame playback (M6b, scope agreed 2026-11-05): both
      pre-computed sequences and live (closed-loop) frame choice; both SD
      frame positions (SET_FRAME_POSITION) and streamed images (STREAM_FRAME);
      late frames are either skipped (keep the schedule) or all sent, chosen
      by the caller; feedback on missed timing is always available; blocking
      and background (thread) playback. No FicTrac bridge for now.
      Implemented as `dev.play_frames()` / `dev.play_images()` (blocking),
      `dev.start_frames()` / `dev.start_images()` (background, returning a
      `Playback`), and `dev.pace()` (live), with `late="skip"|"send"`, an
      optional `refresh_rate=`, a `PlaybackReport` and `verify=True` for SD
      frames; configuration problems raise a `PerformanceWarning`. Measured
      on a 2x10 controller: about 575 frame positions/s (SD-limited) and
      1000-2600 streamed frames/s, but only one frame per panel refresh
      (300 Hz there) is displayed.

## Open questions

None at present. All questions raised during the M1 review have been
answered and recorded under [Host-side decisions](#host-side-decisions).
