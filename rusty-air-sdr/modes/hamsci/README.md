<!--
SPDX-License-Identifier: GPL-3.0-or-later
Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
-->
# rusty-air-sdr-mode-hamsci

Ham radio science monitors and weak-signal / meteor-scatter digital modes, ported from `core/src/hamsci`. Every mode
has a test-signal generator (`src/signal.rs`, `src/evt_gen.rs` and the `*Signal` types), and the tests feed its output,
with noise from a seeded xorshift generator (the same sequence as the C++), into the receiver.

The digital modes take complex samples at 12 kHz, run them through an upper-sideband demodulator
(`rusty_air_sdr_dsp::SsbDemod`, 100-3300 Hz), and decode the audio. The decoded text goes out as `Decode`s or as `TextOut`.
The measurement modes produce spectrograms and plots (`ImageOut`) and tables (`TableOut`), and give one `Decode` per
event. Pictures and tables are sent once per second of signal.

| id | C++ row | input rate | what it does |
|---|---|---|---|
| `schumann_resonance_monitor` | Schumann resonance monitor | 2 kHz | Decimates to about 200 Hz and makes 0.1 Hz spectra averaged over 5 minutes. It looks for the five lowest resonances (7.83, 14.1, 20.3, 26.3, 32.5 Hz) and reports their frequency, level and Q. It also flags ELF transients in the 5-40 Hz band. Outputs: average-spectrum plot, spectrogram, summary table. |
| `whistler_and_tweek_detector` | Whistler and tweek detector | 24 kHz | Finds sferics, then whistlers (a falling tone that fits a dispersion `D`, reported with `D` and the nose frequency) and tweeks (a ringing near the waveguide cutoff, about 1.7-2 kHz). Counts per minute. |
| `radio_jove` | Radio Jove | 2 MHz | 64 bins of 31 kHz, 0.1 s rows, an adaptive background. Bursts (Jupiter / solar) that cover half the band give an event with length and bandwidth. Also tracks the background level over the day. |
| `e_callisto_solar_bursts` | e-CALLISTO solar bursts | 2 MHz | 62.5 kHz bins and 0.25 s rows, like CALLISTO. A burst gives an event with its bandwidth and drift rate (the slope of the ridge, MHz/s), labelled "drifting burst" when the drift is resolved. |
| `supersid_vlf` | SuperSID (VLF) | 48 kHz | Measures the level of 11 VLF transmitters (NAA, NLK, NPM, DHO38, GQD, ...) relative to the dial. Shows a station table with a heard flag and the transmitter location (decodes carry `.at(lat, lon)`). Flags sudden ionospheric disturbances: a rise of `rise_db` against the recent trend gives one decode per flare. Also plots the station levels. |
| `riometer` | Riometer | 48 kHz | Measures received noise power once a minute after rejecting bursts. Learns a quiet-day curve on sidereal time; the curve can be exported and imported through the `qdc` setting. Absorption is the curve minus the power. Shows power and absorption plots and gives a decode when absorption goes over `threshold_db`. |
| `pulsar_folding` | Pulsar folding | 2.4 MHz | A 64-channel filterbank and incoherent dedispersion. Searches period and DM around the selected target (9 built in, or a custom period / DM) and folds the result. The search runs on a worker thread every 20 s of signal. Outputs: one decode on detection (S/N, period, DM), a profile plot and a table. |
| `qrss_grabber` | QRSS grabber | 12 kHz | A slow-CW grabber: a spectrogram of a few Hz per pixel, a lock on the carrier (automatic or `centre_hz`), and on/off keying read as Morse at the `dot_s` dot length. Outputs: a table and a text stream. |
| `dfcw_grabber` | DFCW grabber | 12 kHz | The same as QRSS, for dual-frequency CW (dot and dash on two tones; `reverse` swaps them). |
| `fsk441` | FSK441 | 12 kHz | A ping detector, then the 4-tone FSK441 decoder (441 baud, the MSHV tables). It searches the tone offset (±300 Hz), the dit timing and the triple phase. One decode per ping, with its frequency offset. |
| `jt6m` | JT6M | 12 kHz | 44 tones and a 21.5 ms symbol. Finds pings, then sync on the every-third-symbol tone, frequency (±150 Hz) and drift. Decodes each ping and also folds the pings into an average (`folded` text). |
| `moon_echo_eme_test` | Moon echo (EME) test | 8 kHz | Finds your own transmissions (carrier pulses), then looks for the echo 2.4-2.8 s later. Gives echo level, delay, Doppler and spread. Shows a spectrogram and a trend. |
| `aurora_es_tep_beacons` | Aurora / Es / TEP beacons | 8 kHz | Watches a beacon band with sliding windows of 5-155 bins for the most significant excess over the median noise. A band opening gives an event, classed as a steady carrier (Es / TEP), Doppler-spread (aurora) or fluttering. |
| `iscat` | ISCAT | 12 kHz | ISCAT-A and ISCAT-B (or both): a tone-energy grid, a Costas sync search, the message length, then the per-character energy, averaged over the whole 30 s. |
| `pi4` | PI4 | 12 kHz | PI4 beacons: 4-FSK, 146 symbols, a K=32 convolutional code with a Fano decoder and a sync vector. Decodes every 6 s once 30 s are buffered, between `f_lo` and `f_hi`. |
| `throb` | Throb | 12 kHz | Throb 1/2/4 and ThrobX 1/2/4 (`variant`, or automatic). Finds the tone comb, then refines its centre and matches the symbol tone pairs. Outputs a text stream. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-hamsci`, 40 tests, about 28 s)

SNRs for the digital modes are the key-down signal power against noise in 2500 Hz.

* **FSK441**: round trip with tone offsets from -200 to +250 Hz. At 10 dB: 5/5 pings decoded; at 4 dB: at least 4/5. Through the receiver: at least 3 pings read
  "W9XYZ" at 20 dB, and at 4 dB with a 100 Hz offset. Noise alone and a steady carrier give nothing.
* **JT6M**: round trip with offsets of ±150 Hz and a frequency drift. 4 dB: at least 4/4 pings; 0 dB: at least 3/4. Through
  the receiver: decodes at 20 dB, and at 0 dB with a -60 Hz offset. Pings are found in a stream, and noise or a carrier
  gives nothing.
* **ISCAT**: A and B at offsets of ±80 Hz. At -3 dB at least 2 of 3 seeds decode. Through the receiver: "CQ DX K1JT FN20"
  is read at 10 dB (A), and at -3 dB with a 40 Hz offset (B). Streaming works, and noise gives nothing.
* **PI4**: decodes at -20 dB; through the receiver at -15 dB with a 30 Hz offset. Noise gives nothing.
* **Throb**: all six variants round trip at centres of 900, 1500 and 2700 Hz. Through the receiver: Throb1 at 15 dB and
  ThrobX4 at 10 dB, both 20 Hz off, read "W1AW". Noise and a carrier give no text.
* **QRSS / DFCW**: QRSS3 and DFCW6 read "CQ", locked within 1 Hz of the tone. The receiver also reads them at 10 dB
  (7 Hz off for QRSS), and noise alone does not lock.
* **SuperSID**: NAA, NLK and NPM are heard. One simulated flare gives exactly one event.
* **Riometer**: the quiet-day curve is learned, and a 1 dB absorption event is found. Bursts are rejected from the power
  estimate. The receiver's power is within 1 dB of the generator.
* **Pulsar**: B0329+54 (0.7145 s, DM 26.76) is found in folded rows with DM within ±2.5 and period within 4e-5 s, and
  noise is not detected. It is also found from IQ (S/N 0.3 per sample before folding) through the whole receiver,
  with period within 2e-4 s.
* **Schumann**: the five peaks are found, including with 6 dB more noise, and at least 4 of 5 transients. Through the
  receiver, mode 1 is reported within 0.8 Hz of 7.83 Hz.
* **Whistler**: 2/2 whistlers and at least 3/4 tweeks are found, in the module test and through the receiver.
* **EME**: echoes at 12 dB, with delay within 0.08 s and Doppler within 12 Hz.
* **Radio Jove / CALLISTO**: two Jove bursts are found, also with a gain drift and with a pulsed carrier in the band;
  an empty band gives none. A CALLISTO burst drifting at 40 kHz/s is reported as drifting, with the right sign.
* **Beacons**: steady, Doppler-spread and fluttering openings are each classed correctly, and noise alone gives none.
* **All modes**:
  * Empty, NaN/inf, huge random and constant input: no panic.
  * Every setting accepts its own value, and bad values are refused.
  * NaN tuning is ignored.
  * FSK441 and EME give identical decodes in blocks of 1, 37 and 4096 samples.
  * 40 s of noise gives no decodes or text in FSK441, JT6M, ISCAT, Throb, EME and beacons.

The `rusty-air-sdr-modes` registry tests also pass (`cargo test --release -p rusty-air-sdr-modes registry`).

## Changes from the C++

* **Throb**: the tone-comb centre gets a finer search after the coarse one. Before this, ThrobX4 could land 4 Hz off and fail.
* **Pulsar**: the filterbank channel frequency is `k * bw / C`, with no half-bin shift, which matches how the channels are
  formed. The period / DM search runs on a worker thread, so `process` never blocks.
* **Burst generator** (Jove / CALLISTO): the test signal is made by block inverse FFTs of shaped noise instead of a
  per-sample filter bank, which is many times faster at 2 MHz.
* **Generators**: the registry generators loop a precomputed signal, or stream one, so they never block or grow memory.

## Not ported

* Every mode: CSV export of events and tables, and the C++ telemetry / summary strings.
* QRSS / DFCW: PNG export of the grab with its labels.
* Event monitors: hourly event counts.
* EME: `setBeaconOffsetHz` and the automatic line.
* SuperSID: the "last event ago" readout.
* Pulsar: the radiometer "needed collecting area" display. `required_area_m2` exists but is not shown.
* The `HS_DEBUG` output.
* CALLISTO: frequency sweeping over the whole band, and FITS output (the C++ does neither).
* Testing is on simulated signals only; nothing has been checked against real recordings.
