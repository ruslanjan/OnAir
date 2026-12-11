<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-cw: amateur text modes

Port of the C++ rows CW, PSK31, JS8Call, SITOR, FSQ, ROS (HF), MT63, ARDOP and CP16 (group "Amateur - Text Modes").
Every receiver runs on the complex baseband of an SSB receiver; running text goes to `TextOut` (one channel per
signal or mode), messages to `Decode`. Input rates: `cw` 48 kHz (both sides of the dial), all others 12 kHz with the
upper sideband audio at positive frequencies (CP16 and SITOR also read the lower side). No `unsafe`; memory bounded
(rings and history caps); NaN / Inf input is zeroed; every receiver's output is independent of the block size
(work is done at fixed sample counts).

| id | what it does |
|---|---|
| `cw` | CW skimmer: spectrum peaks in the window (+-7 kHz) or across the whole input span (12 kHz slices), each signal a channel with adaptive speed (2-means clustering of marks and spaces, Farnsworth gaps, replay of the backlog); callsign spots as `Decode`; a "CW signals" table. `single` / `focus` read one frequency. |
| `psk31` | Every BPSK31/63/125/250 and QPSK31/63/125 signal in the upper sideband (or both sidebands): matched filter, Gardner clock, AFC, DCD (a quick one and a slow one for weak signals, see docs/PSK_SENSITIVITY.md), varicode; QPSK through a K=5 Viterbi. A `Decode` per finished line. |
| `js8call` | JS8 normal / fast / turbo: 8-FSK with Costas arrays, LDPC (174,87) with CRC-12 (written here), message layer (heartbeat, CQ, directed, relays, Huffman data); no UTC slot clock needed (every window start is searched). Grid squares go through `Decode::at`. |
| `sitor` | SITOR-B / NAVTEX (FEC, both polarities, phasing, the two copies combined) and a SITOR-A (ARQ) monitor (selective call, repeats dropped, change-over). NAVTEX messages and ARQ link events as `Decode`. |
| `fsq` | FSQ, 33 tones, the step between tones is the data, speeds 1.5 .. 6 baud found automatically, AFC and symbol timing. A line `CALL:crc ...` goes out as a `Decode` only when the sender's CRC-8 is right (sender, addressee, command). |
| `ros_hf` | ROS detector: one tone at a time on a ~15.6 Hz grid, ~2.25 kHz wide; names the sub-mode (4 / 8 / 16 baud). Text is not decoded (no public spec, as in the C++). |
| `mt63` | MT63-500/1000/2000, short and long interleave found automatically; 64-carrier DBPSK, Walsh-Hadamard, AFC and timing loops; characters only over the Walsh peak ratio; a `Decode` per line. |
| `ardop` | ARDOP monitor: leader, 4FSK frame type (with its parity), ID / ConReq / Ping (Reed-Solomon), ConAck / PingAck (2 of 3), ACK / NAK quality, 4FSK data at 50 and 100 baud (RS + CRC-16); PSK / QAM frames by header. Locator of ID frames through `Decode::at`; a station table. |
| `cp16` | CP16 picture text: finds the 16-carrier comb (either sideband) and the rows, outputs the picture as `ImageOut` and reads characters against the built-in Latin glyphs. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-cw`: 49 tests, about 12 s)

Deterministic SplitMix64 noise. SNRs as stated in each test:

* cw: the C++ test band (four stations, 14 .. 20 dB in 500 Hz, Farnsworth, QSB) all decoded; one station at +3 dB in
  500 Hz; 12 then 40 WPM with 30 Hz/min drift; single frequency; whole span at 48 kHz (-15 kHz) and 192 kHz (+61 kHz).
* psk31: test band (4 stations); BPSK31 at 10 dB in 31 Hz (-9 dB in 2.5 kHz) with 80 ppm clock error and drift;
  QPSK31/63/125 at 16 dB, BPSK63/125/250 at 10 .. 12 dB in the baud bandwidth; lower sideband window.
* js8call: the C++ test stations; a normal frame at -18 dB in 2.5 kHz, 1.3 s late, off-bin and drifting.
* sitor: NAVTEX at 12 dB / 500 Hz (normal and inverted, -420 Hz) and 6 dB / 500 Hz; ARQ link at 20 dB / 500 Hz.
* fsq: 3 dB in the 290 Hz band (limit about 0 dB); 6 and 2 baud at 10 dB with 100 ppm clock error, 2 Hz/min drift.
* ros_hf: 16 / 8 / 4 baud at 0 dB in 2.5 kHz, 37 Hz off, drifting; noise, RTTY and a carrier are not detected.
* mt63: MT63-1000 at 3 dB in 1 kHz (limit about 0 dB); MT63-2000 short and MT63-500 long at 6 dB, 100 ppm, 3 Hz/min.
* ardop: all C++ test frames at 6 dB (tone in 2.5 kHz); at 10 dB with 31 Hz tuning error and 150 ppm clock error.
* cp16: 2 s a character, each carrier at -6 dB in 2.5 kHz (limit about -10 dB); lower sideband, 19 Hz, 300 ppm.
* every mode: random, NaN, Inf, huge and empty input; blocks of 1, 37 and 4096 samples give the same output.

## Not ported

* CW: the adaptive FistDecoder (beam search with the language model) - only the clustering `Timing` decoder; sidetone
  / Listen; PSK Reporter spots; saving results. The whole span covers only what the input rate holds (a variable
  `ModeInfo` sample rate would let it cover a whole SDR span).
* PSK31: 8PSK modes, automatic mode detection, the C++ whole-span form (replaced by a "both sidebands" window), Listen.
* JS8Call: JSC compressed text frames (shown as raw data), the UTC slot clock (replaced by the clockless search).
* SITOR: the C++ marine front end was rewritten (tone-pair search, clock by tone power difference). ARQ change-over is
  weak: the second station's first block after the change can be split or lose a character.
* FSQ: My Call / toMe marking, Listen, the IFKP sibling (another crate's row).
* ROS (HF): text decoding (impossible without a public spec), the waterfall picture.
* MT63: Listen; only the character stream (no FEC beyond the Walsh code, as the mode).
* ARDOP: PSK / QAM / 600 baud data bodies (header only, as the C++), the frame tap for the Winlink link, the level history.
* CP16: the GB2312 fonts (HZK16 files, TrueType / OpenType, the bundled Noto Sans CJK subset) and so Chinese
  recognition - only the built-in Latin glyphs (Feld font) are read; manual base / spacing / speed settings; save and
  load of results. Speeds faster than about 1.5 s a character are not reliably timed with the doubled-row Latin glyphs.

## Changed from the C++ (bugs and fixes)

* FSQ, MT63, ARDOP, CP16: the C++ ran its search per `feed()` call, so results depended on the block size; here the
  work happens at fixed sample counts.
* ARDOP: a complex band-pass (one sideband only); a header is accepted only when its hard symbols match the type and
  both parity symbols (the C++ used the soft distance alone).
* CP16: the comb spacing is refined by a straight-line fit through the lit carriers (accurate when few columns are
  keyed); the row period must be a whole multiple of the best-concentrating line (the C++ could take a multiple of the
  character rate); the arrangement test is mirrored for the lower sideband.
* SITOR-A: the bit clock is weighted by the tone power difference, so the silence between ARQ bursts does not move it.

## Credits

Varicode / FSQ varicode, CRC and parameters, the MT63 pulse table and interleaver, and the Feld Hell font come from
fldigi (W1HKJ and contributors; MT63 by Pawel Jalocha SP9VRC), GPL-3.0-or-later. JS8 parity tables from JS8Call
(KN4CRD) / WSJT-X, GPL-3.0. ARDOP from the ARDOP specification (KN6KB). See the repository's THIRD_PARTY.md.
Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
