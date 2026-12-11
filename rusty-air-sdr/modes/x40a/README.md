<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-x40a

Nineteen modes ported from `core/src/x40/x40_*.cpp`. The C++ decoder frame (a `Decoder` plus a `Sink` of rows, good and bad
frames and energy, and telemetry made of a headline and facts) lives in `src/common.rs` as `X40Rx`:

- Decoder modes turn each row into a `Decode` with the fields kind, id, text, level_db and time_s.
- Measurement modes write each row to the text channel "events".
- Every mode publishes `TableOut` "<id>-facts" (status and facts), "<id>-events" (the newest 200 rows) and "<id>-plot<n>"
  every 0.25 s.

Input is cleaned before use: NaN becomes 0, values are clamped to ±1e6, and blocks are cut to 64 k samples. All buffers
are bounded. The crate depends only on rusty-air-sdr-core, rusty-air-sdr-dsp and log. The NXDN channel coding that DCR needs is copied
from `rust/rusty_air_sdr_nxdn` into `src/nxdn.rs`.

`PORTED.tsv` maps each C++ row name to its Rust id.

## Modes

| id | Kind | What it does |
|---|---|---|
| fmmon | measure | FM broadcast monitor: peak and RMS deviation, offset, pilot, RDS injection, SCA, L+R level, MPX power; logs over-deviation and pilot/RDS/SCA changes |
| stl | measure | Analogue STL link. Has its own FM composite receiver: channel filter that follows Carson's rule, discriminator, pilot PLL, stereo matrix, de-emphasis, 48 kHz stereo audio. Says composite / mono / digital-unknown / nothing, and gives deviation, offset, audio SNR, pilot, RDS and SCA presence, and sound levels. Settings: 100 % deviation, automatic or manual width, de-emphasis, stereo/mono |
| darc | decoder | DARC on 76 kHz (L-MSK 16 kbit/s): block sync, descrambler, (272,190) error correction, CRC-14, L3 packets |
| ammon | measure | AM broadcast monitor: carrier, modulation depth (positive and negative peaks), audio tone, over-modulation |
| ils_marker | decoder | 75 MHz marker beacons: outer, middle and inner by tone and keying |
| graves | measure | GRAVES meteor echoes: Doppler, duration, strength, echoes per hour |
| radar_pulse | measure | Pulse width, PRI/PRF, stagger, scan period, carrier offset |
| ssr_int | measure | 1030 MHz interrogations: Mode 1/2/3A/C/S (P1–P6, SLS), rates per mode |
| gnss_jam | measure | Interference class (CW, narrow band, chirp/sweep, wide band, pulsed), J/N, sweep rate |
| rtk | decoder | RTCM 3 over GMSK / 2-FSK 9600 and 19200, and 4-FSK 19200. Tries every coding at once; base position, antenna, MSM satellites, message counts |
| doppler_log | measure | Doppler curve of a pass: time of closest approach, maximum slope, range rate |
| jove_bursts | measure | Jupiter / solar bursts: L and S bursts, duration, level over the floor |
| beacon_prop | measure | Beacon propagation: line level, SNR, offset, QSB depth, keying class |
| fading | measure | Fading statistics: depth, Rice K, S4, rate, fade durations |
| dcr | decoder | DCR (ARIB STD-T98): RICH, SACCH (user code, manufacturer, call type), PICH call sign, TCH data, calls. Scans the 351 MHz plan channels in the span (≥ 100 ksps) |
| gsc | decoder | Golay Sequential Code pagers: preamble, start code, address (four functions), tone / numeric / alphanumeric / voice pages, batch mode |
| em4100 | decoder | EM4100 125 kHz tags: 40-bit ID at RF/64 and RF/32, both polarities |
| uhf_rfid | decoder | EPC Gen2 reader commands (PIE): Query, QueryRep, QueryAdjust, ACK, NAK, Select, Req_RN, Read, Write, Kill, Lock, Access with CRC-5/16; Tari, RTcal, TRcal |
| qi | decoder | Qi receiver-to-transmitter packets (2 kbit/s bi-phase): the named baseline messages and their contents |

## Tests

There are 56 tests and they all pass. The whole crate takes about 45 s in release on 4 cores. Every mode has:

- a generator test with stated noise,
- the same results for block sizes 1, 37 and 4096 (rows compared without times),
- false-alarm runs on noise or a carrier,
- random, NaN and empty input (`robustness`).

The SNR in each row is the level at which the test still passes; it is not a measured threshold.

| id | Signal, noise and offsets tested |
|---|---|
| fmmon | stereo with RDS and SCA at 40 dB CNR in 200 kHz; mono; over-deviation; pilot and RDS switching on and off |
| stl | composite at 60/75 kHz deviation, offsets 0, +25 and −40 kHz, 45 dB C/N in 200 kHz: SINAD > 30 dB and the tone at its level. Mono at ±40 kHz. Stereo separation > 20 dB. Still names the link at 20 dB C/N. Noise at three levels gives nothing. A digital signal 10 and 20 dB over the floor is named digital-unknown |
| darc | the specification vector; both polarities at about 30 dB CNR in 200 kHz; bit errors; rates |
| ammon | CNR 40 dB in 12 kHz; depths; over-modulation |
| ils_marker | all three markers; carrier 23 dB over the noise of a 12 kHz channel; wrong keying reads as tone only |
| graves | echoes at 20 dB with Doppler offsets; echoes-per-hour count; noise only |
| radar_pulse | constant and staggered PRI with a 120 kHz offset; scan period at 30 dB |
| ssr_int | each mode at about 30 dB; P2 sidelobe suppression (Mode 2) |
| gnss_jam | CW, narrow band, chirp, wide band and pulsed at J/N 30 and 8 dB; start and stop events |
| rtk | six link types, including ±1.5 kHz and −1 kHz offsets, at about 51 dB SNR in 100 kHz; all 12 frames at 15 dB SNR in the 13 kHz channel with a +700 Hz offset; 4 s of noise gives no frames |
| doppler_log | pass fit at C/N0 25 dB-Hz; a short pass |
| jove_bursts | bursts 6 and 4 dB over the noise |
| beacon_prop | classes at 30 dB; a gap |
| fading | Rayleigh (K < 0, S4 about 1) and Rice; C/N 40 dB in 1 kHz |
| dcr | the standard's chapter 7 test frames at 48 and 250 ksps. 8 calls with ±2 kHz offset, ±150 ppm clock, reversed polarity and deviation ×0.85 and ×1.15. Noisy calls: 18 dB in 6.25 kHz finds at least 7 of 8 and 20 dB finds 8 of 8, both with no wrong calls. Manufacturer messages of 1, 2 and 4 units, data blocks. Noise, a carrier and an FM tone give nothing. A scan of three plan channels at 250 ksps |
| gsc | the protocol's own vectors. Every page type at 18 dB in 12.5 kHz with ±2.5 kHz offset and 150 Hz/s drift, ±800 ppm clock drifting 120 ppm/s, inverted spectrum, and 3 kHz deviation (at 48 ksps). Batch mode and no preamble at 16 dB. The whole mix at 10 dB. Noise, a carrier, and random FSK at 300 and 600 bit/s give no pages |
| em4100 | four IDs, RF/64 and RF/32, both polarities; ±4 % clock; carrier 2.5 kHz off with CNR 45 dB in 10 kHz; 30 s of carrier plus noise gives no read |
| uhf_rfid | all commands with Tari 6.25 to 25 µs, data-1 1.5 and 2 Tari, at 1 and 2.4 Msps; ±1 % clock; ±80 kHz offset with drift; bad CRCs not listed; CNR 20 dB in 600 kHz; carrier plus noise and noise alone give nothing |
| qi | all named messages; ±4 % clock; depth 3 % and 10 %; ±3 kHz offset; amplitude wander; bad checksum and parity not listed; CNR 55 dB in 10 kHz (5 % load modulation); 4 min of noise gives no packets |

## Not ported

- **STL**
  - RDS is detected (57 kHz injection), not decoded: no PS name, no "TESTFM" check. The C++ used the broadcast
    `FmReceiver` with its RDS decoder. The Rust one is in `rusty-air-sdr-modes` (analog/wfm.rs, rds.rs), which this crate cannot
    depend on.
  - There is no SCA audio listening and no RDS region setting.
  - The audio SNR fact is my own estimate: audio band power against the 15.5–18 kHz gap. It is not FmReceiver's figure.
  - Volume and mute are left to the engine.
- **DCR:** voice frames are counted, not played, as in the C++ (no AMBE+2 here).
- **GSC:** at 24 ksps with 3 kHz deviation, the tail after a voice page can give one false tone page. The test runs that
  case at 48 ksps, as the C++ test did.
- **Off-centre tuning tests** (the C++ "rxOff" cases) are not repeated for GSC and EM4100: `X40Rx` hands the decoders a
  centred channel.

## Bugs fixed against the C++

- **Unbounded buffers are now bounded:** GRAVES plots, Doppler readings, radar pulses, SSR points, the RTK candidate list
  (64), STL audio and multiplex buffers.
- **GNSS sweep:** the autocorrelation is exact (FFT). The C++ summed only every second product past lag 64.
- **Radio Jove:** one quiet 5 ms block inside a burst no longer splits the burst in two.
- **EM4100:** RF/32 was advertised but unreadable. It had 2 samples per half-bit at the 16 kHz work rate; the work rate is
  now 32 kHz with a 10 kHz cut, and RF/32 is tested.
- **Times come from the decoder's own sample count**, not the block start time (GSC voice timeout and preamble memory, DCR
  call timing, EM4100 repeat suppression). Results are now the same for every block size.
- **DARC:** keeps the recent C++ fixes: block-marker runs are counted per position, and the 15 kHz subcarrier filter is
  applied.

## Changes wanted outside this crate

- Move `analog/wfm.rs` and `analog/rds.rs` out of `rusty-air-sdr-modes` into a shared crate, so the STL can use the real
  broadcast receiver and decode RDS.
- `rust/rusty_air_sdr_nxdn` could be published as a workspace crate of `rusty-air-sdr`, so DCR does not need its copy in `src/nxdn.rs`.
