# rusty-air-sdr-mode-fy3

FY-3 (Fengyun-3) AHRPT and MPT, and the generic HRPT / AHRPT row (MetOp AHRPT, NOAA HRPT). Port of
the C++ `core/src/fy3` and `core/src/hrpt` (and the CCSDS pieces of `core/src/meteor` they use).
Formats and parameters follow SatDump (GPL-3.0, Aang23 and contributors: the fengyun3 plug-in for
the two-rail coding, the virtual channels and the VIRR / MERSI / MWRI layouts), as the C++ does; see
THIRD_PARTY.md. The CCSDS layer, the demodulator and the picture helpers are copies of the ones in
`modes/wxsat` (the crates do not depend on each other).

## Modes

| id | what | input rate | output |
|---|---|---|---|
| `fy_3_ahrpt` | FY-3 AHRPT: QPSK, one K = 7 code per rail, differential coding, CADUs (RS 255,223 x4) | 6 M | VIRR (FY-3A/B/C), MERSI / MERSI-II / -LL / -3 / -RM and MWRI / MWRI-2 pictures (colour or one channel), partial while receiving; tables `fy3_link`, `fy3_vcid`, `fy3_instruments`; a decode when an instrument's picture starts |
| `fy_3_mpt` | FY-3 MPT (18.7 Msym/s, X-band): the same chain | 28 M | MERSI pictures, the same tables |
| `hrpt_ahrpt` | MetOp AHRPT (QPSK 2.33 Msym/s, CCSDS) and NOAA HRPT (BPSK Manchester), automatic or chosen | 6 M | AVHRR picture (colour 2-2-1 or a channel), tables `hrpt_link`, `hrpt_frames`; a decode when the picture starts |

FY-3 chain: symbol rate measured from the line in the spectrum of |x|^2 (2.6 or 2.8 Msym/s at 6 Msps;
or set by the `satellite` preset / `symbol_rate`), QPSK demodulator (interpolation by two below 2.8
samples a symbol, fourth-power carrier acquisition, Costas, Gardner), the code pairing and polarity of
each rail from the Viterbi path metrics, the rail arrangement from the sync word (all eight
arrangements keep watching, so a quarter-turn slip costs a few frames), Reed-Solomon, virtual
channels, instruments (VIRR by its 60-bit sync, MERSI head / scan frames with 250 m channels averaged
onto the 1 km grid, MWRI frames; MWHS / MWTS / ERM packets of virtual channel 12 counted). Rows are
placed by the on-board time, so lost frames leave gaps. Pictures keep at most 4000 rows.

Every mode has a generator.

## Tests (`cargo test --release -p rusty-air-sdr-mode-fy3`, about 20 s)

Generator + white noise (xorshift PRNG); SNR is Es/N0 in the symbol rate (chip rate for NOAA).

* FY-3 AHRPT, FY-3C VIRR: 6 dB, +25 kHz, 30 ppm: picture rows exactly the test picture; rate measured
  2.6 Msym/s, satellite FY-3C, one decode, images and tables published.
* FY-3B at 2.8 Msym/s, 8 dB, -40 kHz, inverted spectrum and exchanged rails: rate measured, frames, VIRR rows.
* 4 dB, +10 kHz: frames decode (all of them with the test's length; the C++ sensitivity table gives ~2 dB).
* FY-3D MERSI-II at 10 dB: the 250 m average of the first row exactly right, partial picture published.
* FY-3 MPT (28 Msps), FY-3G MERSI-RM at 8 dB, +60 kHz, -20 ppm: >= 10 exact rows.
* MetOp AHRPT 5 dB, +30 kHz, 30 ppm: exact AVHRR rows, MetOp-B, one decode.
* NOAA HRPT 10 dB, -20 kHz (chosen), and in the automatic setting (found after two MetOp turns).
* Blocks of 1, 37 and 4096 samples give the same frame counts (FY-3, MetOp); NaN, infinite, random,
  constant and empty input never panic; a symbol rate the input rate cannot hold is refused quietly.
* Protocol round trips: VIRR, MWRI / MWRI-2, all five MERSI layouts, CADU / RS, AVHRR packets, NOAA
  frames, the differential coder under a half turn.

## Not ported

* FY-3 X-band AHRPT rates (FY-3D 30, FY-3E/F/H 38.4, FY-3G 6 Msym/s): the presets exist but the mode's
  input rate is fixed at 6 Msps, so they are reported as "sample rate too low". A mode with a 40+ Msps
  input would be needed.
* The C++ wide carrier search over the whole capture, blind IQ-imbalance correction, DC block, the
  soft-decision (tanh) Costas detector with the narrowing loop, the slow-level soft scaling and the
  no-signal idle skipping: the shared demodulator (fourth-power acquisition, fixed loop) is used.
* HRPT / AHRPT's "FY-3 AHRPT" variant (frame counts with the single-code chain): FY-3 uses the two-rail
  code, so that variant could not decode real FY-3; FY-3 is in `fy_3_ahrpt`.
* NOAA HRPT is received as BPSK (as the C++); TIP / HIRS of the NOAA frames are not decoded here
  (`noaa_hrpt` in modes/wxsat does that).
* Constellation plot, next-pass prediction, PNG saving, results files, logs.

## Fixes and differences

* MERSI reader: no sync search inside a frame of known length (12-bit pixel data holds the 28-bit
  scan sync now and then, and the C++ cut the frame there); rows are published as each scan line
  arrives (the C++ published a scan when the next one began).
* MERSI / MWRI placement: the first time stamp anchors the time grid at the row already placed (the
  C++ anchored it at row 0 even when rows without time came before).
* MPT input rate 28 Msps (the C++ default 20 Msps cuts the 28 MHz wide signal).
* `hrpt_ahrpt` automatic sequence: MetOp, MetOp, NOAA (3 s / 4 s each).
