# onair-mode-modebuilder

Port of the C++ Mode Builder (`core/src/modebuilder`, row **Mode Builder** of `app/ui/mode_table.cpp`, group Custom Modes).

| Rust id | C++ row | What it does |
|---|---|---|
| `mode_builder` | Mode Builder | decodes a digital protocol described by a user definition (JSON, the format of `docs/MODE-BUILDER.md`) |

A **mode definition** describes the modulation (OOK, ASK, FSK, GFSK, GMSK, PSK; 2, 4 or 8 levels; rates; deviation; Gray /
symbol map; differential PSK), the channel filter and pulse shape (none, RRC, RC, Gaussian), the line code (NRZ, NRZI,
Differential, Manchester, Manchester-Thomas, Differential-Manchester, Miller, 4b5b, 8b10b), polarity, bit order, preamble and
sync word (with allowed errors), the scrambler (additive, multiplicative), the frame length (fixed, length field, end flag with
HDLC bit stuffing), FEC (repetition, Hamming 7,4 / 15,11 / 31,26 / 8,4 / 16,11, convolutional K 3..9 rate 1/2 or 1/3 with Viterbi,
Reed-Solomon over any GF(2^m)), a block interleaver, Walsh coding, cyclic framing with a flywheel, a typed payload, the check value
(20 CRC presets, any custom CRC up to 32 bits, SUM8, XOR8, with range, position and byte order), typed fields (uint, int, bool,
enum, bitflags, ascii, bcd, float32, lat, lon, hex with scale, offset, units, format) and a display template (with
`when` rules). The same JSON files the C++ program reads load here unchanged.

* `def.rs`: the parser with a message for every problem (JSON line, key path, unknown keys as warnings) and the checks of meaning.
* `stage.rs`, `fec.rs`, `frames.rs`: the bit stages, FEC, frame decoding, CRC, fields and display.
* `signal.rs`: the generator (frames -> chips -> symbols -> IQ with noise at an SNR in the channel bandwidth, a carrier offset and a
  symbol clock error).
* `rx.rs`: the streaming receiver (mixer, decimating channel filter, discriminator / envelope / carrier, matched filter, Gardner
  clock with cubic interpolation, burst acquisition (Oerder & Meyr timing, level fit, PSK M-th power frequency), adaptive slicer or
  decision-directed PSK loop, then the frame engine that tries every polarity, PSK rotation and line-code phase for the sync word).
* `lib.rs`: the mode. Settings: `example` (the six built-in examples of `data/modes`), `definition` (a user's JSON; empty uses
  the example; a definition with errors is refused with the error list), `offset_hz` (the signal's offset from the tuned
  frequency). Output: one `Decode` per good frame (display line as summary; each field, crc, sync errors, FEC corrections, SNR,
  hex; a position when the definition has numeric `lat` and `lon` fields), the table `frames` (newest first, 200 rows, one column per
  field), status (frames, sync hits, squelch). The generator plays random frames of the default example (`ook-433-sensor`).
  The receiver input is 250 kHz; a definition whose bandwidth or symbol rate does not fit is reported in the status.

## Tests

`cargo test --release -p onair-mode-modebuilder` (about 1 s). Generator -> white noise (deterministic xorshift PRNG; SNR is in the
channel filter bandwidth) -> receiver; a test passes when the frames sent are decoded and nothing else.

* The six examples, noise free: all frames. With noise, a frequency and a clock offset (at least 7 of 8 frames): `ook-433-sensor`
  14 dB, +1.5 kHz, 2000 ppm; `fsk4-telemetry` 18 dB, 200 Hz, 500 ppm; `pocsag-like` 12 dB, 300 Hz, 1000 ppm; `gmsk-conv-beacon` 12 dB;
  `bpsk-rs-telemetry` 12 dB, 30 Hz; `hdlc-fsk-packet` 18 dB.
* Eight user specs written in the test, each noise free and at the stated SNR with +- offsets: 4-ASK + Hamming(7,4) + 8x7
  interleaver + CRC-16/XMODEM (22 dB); 8-FSK + multiplicative scrambler + repetition 3 + CRC-32 (14 dB); QPSK RRC + K=7
  convolutional + CRC-16/CCITT-FALSE (12 dB); GFSK + Miller + LSB first + length field with multiplier + XOR8 (14 dB); OOK +
  Manchester-Thomas + text payload + SUM8 (14 dB, +2 kHz, 1000 ppm); 2-FSK + 8b10b + Walsh k=3 + CRC-8/MAXIM (14 dB); DQPSK +
  RS(15,9) over GF(16) + custom CRC-16 (14 dB); 2-FSK + differential Manchester + cyclic framing + CRC at byte 0 (14 dB).
* Parser errors and warnings, fields / display template / position, the mode's settings and a 20 kHz offset at 250 kHz, the same
  frames for blocks of 1, 37 and 4096 samples, NaN / infinite / huge / random / empty input (the receiver decodes afterwards).
* `snr_sweep` (ignored; `-- --ignored --nocapture`) prints frames decoded of 40 per SNR. With the offsets above:

| definition | 8 dB | 10 dB | 12 dB | 14 dB | 18 dB |
|---|---|---|---|---|---|
| ook-433-sensor | 24 | 40 | 40 | 40 | 40 |
| fsk4-telemetry | 2 | 16 | 35 | 40 | 40 |
| pocsag-like | 32 | 40 | 40 | 40 | 40 |
| gmsk-conv-beacon | 39 | 40 | 40 | 40 | 40 |
| bpsk-rs-telemetry | 38 | 40 | 40 | 40 | 40 |
| hdlc-fsk-packet | 27 | 37 | 39 | 38 | 40 |
| 4-ask-hamming | 0 | 0 | 0 | 2 | 34 (20 dB: 39) |
| 8-fsk-repetition | 20 | 39 | 40 | 40 | 40 |
| qpsk-convolutional | 24 | 38 | 40 | 40 | 40 |
| gfsk-miller-xor | 15 | 40 | 40 | 40 | 40 |
| ook-text-payload | 10 | 40 | 40 | 40 | 40 |
| fsk-8b10b-walsh | 25 | 39 | 40 | 40 | 40 |
| dqpsk-rs-15-9 | 20 | 39 | 40 | 40 | 40 |
| fsk-cycle | 10 | 31 | 40 | 40 | 40 |

## Bugs of the C++ fixed

* ASK burst acquisition took the first rising-edge sample of a burst as the lowest level, so the first frame after silence was
  often lost (4-ASK lost it every time without noise). Values below 0.15 of the top are now ignored for ASK.
* Non-finite or huge input poisoned the running sums (matched filter, noise floor) for good; such samples are now read as silence,
  and the matched filter's running sum is recomputed every period (no drift).
* The frame list and the symbol store had no hard bound when frames never completed; now at most 2000 frames between reads and
  2^20 symbols are kept.

## Not ported

* OFDM definitions (`modulation.type` "OFDM": `ofdm.cpp`, `ofdm_rx.h`) parse but are refused with a message.
* The Signal view (`SignalView`: level histogram, constellation, eye SNR, measured deviation) and the plots of the Mode Builder window.
* The editor window itself (Form / JSON tabs, Save / Load into the data folder, Register as mode, which adds a row per saved
  definition), test-on-recording, CSV / JSON export of the frames (`framesCsv`, `framesJson`), `toJson` (writing a definition back).
  In this port one mode takes a definition as a setting.
* The live receiver runs at a fixed 250 kHz input: definitions wider than about 225 kHz or faster than 62.5 kBd do not run live.
