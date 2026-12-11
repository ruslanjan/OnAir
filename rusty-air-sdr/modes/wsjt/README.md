<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-wsjt

The WSJT-X family of weak-signal modes. This is a port of the C++ app's `core/src/hfdig` (`hfdig_ftx*.cpp`, `hfdig_wspr.cpp`,
`hfdig_jt65.cpp`, `hfdig_jt9.cpp`, `hfdig_jt4.cpp`, `hfdig_q65*.cpp`, `hfdig_fst4.cpp`, `hfdig_msk144.cpp`, `hfdig_wsjt*.cpp`).
Those files are themselves re-implementations of WSJT-X (Joe Taylor K1JT and the WSJT Development Group, GPL-3.0) and, for
FT2, of WSJT-X Improved. The LDPC and QRA tables in `src/tables.rs` are copied from WSJT-X.

| id | Mode | What it does |
|---|---|---|
| `ft8` | FT8 | 8-GFSK, 15 s slots, LDPC (174,91) + CRC-14, 77-bit messages |
| `ft4` | FT4 | 4-GFSK, 7.5 s slots, the same code, scrambled |
| `ft2` | FT2 | FT4 at twice the speed, 3.75 s slots |
| `wspr` | WSPR | 4-FSK beacons in 2 min slots, K=32 r=1/2 convolutional code (Fano decoder), 50-bit call/grid/power messages |
| `jt65` | JT65 A/B/C | 65-FSK, 60 s, RS(63,12) over GF(64) with errors and erasures, 72-bit messages |
| `jt9` | JT9 | 9-FSK, 60 s, K=32 convolutional code, 72-bit messages |
| `q65` | Q65 A–E, 15–300 s | 65-FSK, QRA (63,13) code over GF(64) with belief propagation, CRC-12 |
| `fst4` | FST4 / FST4W, 15–1800 s | 4-GFSK, LDPC (240,101) + CRC-24 (FST4) or (240,74) (FST4W beacons) |
| `msk144` | MSK144 15 / 30 s | meteor-scatter pings: 72 ms MSK frames repeated, LDPC (128,90) + CRC-13 |
| `jt4` | JT4 A–G | 4-FSK, 60 s, K=32 convolutional code, for EME |

## Receiver

Input: complex baseband at 12 kHz (the engine resamples a 48 kHz or radio source to it), the dial frequency at DC. An SSB
demodulator (`rusty_air_sdr_dsp::SsbDemod`, 100–4000 Hz) makes the USB audio; each slot decoder resamples it to its own rate.

* **Slot clock** (`SlotClock`): the computer's UTC clock by default, followed as the audio comes in (a jump of more than 2 s
  moves the anchor at once, a smaller error is followed slowly). `StreamStart(t)` puts sample 0 at UTC `t` (recordings, tests;
  setting `clock = stream` puts it at a slot start); `Func` injects any clock function (tests run on generated slots without waiting).
* **Scheduler**: a slot is cut out once the audio has passed its window (start offsets searched + transmission + two symbols of
  guard). It queues at most 6 slots per block of audio and skips straight to the newest slots when the clock jumps (a day ahead,
  a year back, NaN, 1e12 s are tested); the worker queue holds at most 6 slots (the oldest dropped, counted in the status); the
  audio buffer holds at most max(5 min, period + 1 min). Decodes waiting for collection: at most 1000; stations table: 300 rows.
* **Decoding** runs on a worker thread (started on the first slot; `process` never waits for it). A panic in a decoder loses
  that slot only. `WsjtRx::inline()` decodes inside `process` (tests).
* **Output**: one `Decode` per message (fields `mode`, `message`, `snr_db`, `dt_s`, `audio_hz`, `rf_hz` once tuned, `slot_utc`,
  `call`, `grid`, `dbm`, `cq`, `mirrored`), positioned with `Decode::at` from the Maidenhead locator when the message has one;
  a `TableOut` `<id>-stations` of the stations heard (call, grid, SNR, frequency, last slot, count, last message); a `TextOut`
  channel `decodes` with one WSJT-X style line per message; status with the next slot, queue and dropped slots.
* **Settings**: `clock` (system / stream), `mirrored` (FT8/FT4/FT2: also LSB signals, default on), `submode` (JT65 A–C,
  JT4 A–G, Q65 A–E), `period` (Q65, FST4/FST4W, MSK144), `variant` (FST4 / FST4W).

Frequencies are those of the lowest tone (WSJT-X convention; MSK144: fc − 500 Hz). MSK144 `dt` is the time of the ping in the slot.

## Tests (`cargo test --release -p rusty-air-sdr-mode-wsjt`, 34 tests, about 15 s)

SNR is in 2500 Hz, white Gaussian noise from a fixed xorshift seed. Each test slot carries the generator's 3–8 stations at
0 to −14 dB relative to the first; the test asserts every station decoded and nothing else.

| Mode | Noise for the 0 dB station | Weakest station decoded |
|---|---|---|
| FT8 | −5 dB / −15 dB | −19 dB / −18 dB (the −21 dB one is not required) |
| FT4 | −5 dB, and +20 dB (strong) | −15 dB (≈ 70 % at −15 dB in a 36-run sweep, 100 % at −10 dB) |
| FT2 | −5 dB | −12 dB |
| WSPR | −5 dB | −15 dB (including a hashed `<K1ABC>` call resolved in the same slot) |
| JT65 A, C | −5 dB | −15 dB |
| JT9 | −5 dB | −15 dB |
| JT4 A | −5 dB | −13 dB |
| Q65-60A, Q65-15B | −5 dB | −13 dB |
| FST4-60, FST4W-120 | −5 dB | −13 dB |
| MSK144 | 0 dB (one continuous ping) | 0 dB |

Also: frequency offsets (+137.3 Hz FT8, −73.1 Hz JT9); the sender's clock 300 ppm fast (FT8, WSPR); FT8 generator → receiver
end to end over two slots (every station twice, `rf_hz`, position of FN42, the stations table); blocks of 1, 37 and 4096 samples
give identical decodes (FT2, three slots); an injected clock starting mid-slot (the partial slot skipped, the next ones decoded
with their UTC start); clock jumps keep the queue bounded; the worker thread; settings; the registry generator with a clock aligned
to it; NaN / ±inf / 1e30 / random / empty input through every receiver and every slot decoder (no panic, no false decode).

## Bugs of the C++ fixed here

* FT4/FT2 sync search: a start where only some Costas groups fall on the signal scored as well as the real one, so **strong**
  FT4 signals (noise far below them) were found seconds off and lost; the score now counts the groups that carry power.
* FT4/FT2/FT8: the plain ±2-bin peak test let a side lobe at another start hide the real signal next to it (a chain of
  suppressions); now greedy suppression by bin *and* start. And the fine time search spans ±1 symbol, since the two-symbol
  spectrogram window leaves the coarse start a whole symbol off (half a symbol lost ~1 FT4 decode in 10 at −10 dB).
* 77-bit unpacking: the grid value 32400 (beyond RR99) was accepted; plain-text length checks added to the type-4 packer.
* The scheduler computes the slot skip after a clock jump directly instead of stepping up to 400 slots.

## Not ported

* Early (partial-slot) decodes of FT8/FT4, a-priori decoding from the QSO in progress (AP-QSO; AP for "CQ" is ported), soft
  combining of a message over several slots, Q65 AP decoding.
* The automatic slot search and clock trim (`ClockComp`, wide slot search when nothing decodes): the slot clock is followed but
  not corrected from the measured DT.
* "Auto" sub-mode / period (one child decoder per candidate setting): choose them in the settings.
* JT65 Koetter-Vardy / deep-search (hinted) decoding; only the errors-and-erasures RS decoder is ported.
* MSK40 (short messages); FST4 multi-pass subtraction.
* Several modes decoded by one receiver at once (the C++ runs all FT modes on one audio stream): one receiver per mode here.
* Spotting (PSK Reporter, WSPRnet), the WSJT-X UDP protocol, logging and transmitting.
* Noise-free input: JT65 needs some noise for its noise-floor estimate (real audio always has it).
