# rusty-air-sdr-mode-cubesat

CubeSat telemetry from amateur satellites on 2 m / 70 cm, ported from `core/src/cubesat/` (receiver `cubesat_rx.cpp`, framings
`cubesat_proto.cpp` / `cubesat_more.cpp`, test signal `cubesat_gen.cpp`, text beacon and GOMX-1 fields of `cubesat_telem.cpp`) and the
packet front end it uses (`core/src/packet/packet_demod.*`).

## Modes

| id | C++ row | What it reports |
|---|---|---|
| `cubesat_telemetry` | CubeSat telemetry | every framing below |
| `ax100_mode_5` | AX100 Mode 5 | GOMspace AX100 ASM + Golay + RS frames, CSP header |
| `ax100_mode_6` | AX100 Mode 6 | RS block inside a G3RUH HDLC frame, CSP header |
| `usp` | USP | SPUTNIX USP (PLS, Viterbi, RS), the AX.25 frame inside |
| `ngham` | NGHam | NGHam (size tag, RS, CRC-16) |
| `u482c` | U482C | GOMspace U482C (Golay, optional Viterbi, scrambler, RS), CSP header |
| `beesat_mobitex` | BEESAT / Mobitex | Mobitex / Mobitex-NX / BEESAT-1 / BEESAT-9 blocks, callsign |

One receiver (`rx.rs`), input 96 kHz complex. The views are that receiver with a framing mask (as the C++ views) and a test signal of
their framing only.

* Front end (`demod.rs`): channel filter +-12 kHz, FM discriminator in Hz (clicks clipped at 10 kHz), a +-4.5 kHz channel for the Bell 202
  tones, power blocks of 20 ms for carrier, noise floor and SNR, and the **AFC** that follows the Doppler shift of a pass (up to +-15 kHz,
  fast while far off, only errors over 1.5 kHz mixed out).
* Demodulators: AFSK 1200 (two tone-correlator slicers, NRZI HDLC), FSK / GMSK slicers at 9600 and 4800 baud (G3RUH descrambled HDLC and
  a plain slicer for the sync word framings), the GOMspace audio FSK path (4800 baud on 3600 Hz), and optionally one more FSK path at
  1200 / 2400 / 19200 baud (`extra_baud`, G3RUH and plain NRZI AX.25 plus the sync word framings).
* Framings (`framing.rs`, `hunter.rs`, codes in `fec.rs`): AX.25 (via `rust/rusty_air_sdr_ax25`), AX100 Mode 5 / 6, CCSDS RS (255,223) dual basis,
  U482C, CCSDS concatenated (K = 7 Viterbi + RS, code / basis / interleave / NRZ-M / scrambler settable), USP, NGHam, Mobitex.
  Reed-Solomon GF(2^8) 0x187 first root 112 step 11 (16 / 32 parity), Golay (24,12), CCSDS randomiser, CRC-16, Mobitex (12,8) Hamming.
* A frame found by several demodulators is reported once (Mobitex: the copy with most blocks, AX100 Mode 6: fewest RS corrections),
  50 ms after it ends. Decode fields: framing, baud, satellite / NORAD (callsign or tuned frequency + framing from the `satellites`
  table), AX.25 addresses / path / type / PID, CSP header, RS errors, what validated it, SNR, CFO, bytes, hex, ASCII, a text beacon, the
  GOMX-1 beacon A fields when the satellite is NORAD 39430. A `cubesat_frames` table counts frames per framing; the status line gives
  carrier, CFO, counts, failed frames and RS corrections.

## Tests

`cargo test --release -p rusty-air-sdr-mode-cubesat` (20 tests, about 6 s):

* every framing's round trip with errors (RS, Golay, Viterbi, Hamming, CRC), the gr-satellites qa vectors (`tests/data/usp`: both USP
  frames; `tests/data/mobitex`: the real BEESAT-9 packet, callsign DP0BEM) through the stream hunter, both polarities with bit errors;
* the full test cycle (11 frames, 10 framings) clean and at 20 dB C/N (in 25 kHz): every frame, no wrong ones;
* offsets at 16 dB: carrier +6 kHz and -9 kHz, a Doppler ramp of +400 Hz/s from -6 kHz, -150 Hz/s, clock errors of +-150 ppm;
* blocks of 1, 37 and 4096 samples give the same decodes; NaN / infinite / huge / noise input and random-data FSK give no decode and no
  panic; each view reports only its framing; parameters and satellite naming.

Sensitivity sweep (`cargo test --release -p rusty-air-sdr-mode-cubesat -- --ignored sweep --nocapture`, 3 seeds, frames found, C/N in 25 kHz):

| Framing | 6 dB | 8 dB | 10 dB | 12 dB |
|---|---|---|---|---|
| AX.25 AFSK 1200 | 3/3 | 3/3 | 3/3 | 3/3 |
| AX.25 G3RUH 9600 | 0/3 | 0/3 | 1/3 | 3/3 |
| AX100 Mode 5 (9600 + 4800) | 1/6 | 6/6 | 6/6 | 6/6 |
| AX100 Mode 6 | 0/3 | 0/3 | 3/3 | 3/3 |
| CCSDS RS | 0/3 | 0/3 | 3/3 | 3/3 |
| U482C | 0/3 | 0/3 | 0/3 | 3/3 |
| CCSDS concatenated | 3/3 | 3/3 | 3/3 | 3/3 |
| USP | 3/3 | 3/3 | 3/3 | 3/3 |
| NGHam | 0/3 | 3/3 | 3/3 | 3/3 |
| Mobitex | 0/3 | 1/3 | 3/3 | 3/3 |

No wrong frame in any of these runs.

## Changes from the C++ (bugs fixed)

* The Reed-Solomon decoder writes the block only when the decode succeeded (the C++ could leave a partly "corrected" block).
* Mode 6 / Mobitex duplicates: the C++ replaced a frame already in its list; here frames wait 50 ms and the better copy is reported once.
* `parseGomx1` skipped 32 bits of CSP header on the payload that had none; here it reads the whole CSP packet.
* A CCSDS concatenated setting that is not a valid code (frame size not a multiple of the interleave, over 223 bytes per codeword) is
  refused instead of silently dropping every frame.

## Not ported

* The narrow-channel and differential-detector paths of 4.0 / 4.1 (`narrow9600`, `narrow4800`, `narrowU482c`, `diff9600`, `diff4800`):
  they gave the C++ about 1-3 dB at the threshold. The thresholds above are without them.
* The pass planner / gr-satellites satellite table (`cubesat_grsat*`, `cubesat_db*`, TLEs, SGP4): no automatic setup for the tracked
  satellite. Its effect is available by hand: `extra_baud`, the `concat_*` settings, `mobitex_variant`, `ccsds_len`, `satellites`.
* KISS output to the data feeds, wall-clock stamps, saving / loading the frame list (results files): engine features outside the receiver.
* The Smart CubeSat decoder (`cubesat_smart*`, `cubesat_chain`, `cubesat_blind`, BPSK / AO-40 FEC / FUNcube telemetry, CW): a different
  C++ row, not in this crate's list.
* AX100 Mode 5 with the convolutional code flag (the C++ refuses it as well).
