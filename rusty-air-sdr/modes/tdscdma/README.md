# rusty-air-sdr-mode-tdscdma

Cell search and broadcast-information receivers, and Chinese railway signalling, ported from the C++ app
(`core/src/tdscdma`, `core/src/cdma`, `core/src/railway`). Receive only: nothing is decrypted and no user traffic is
decoded.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

### KLW (`klw`) and TDCS (`tdcs`)

Chinese railway CIR messages on an FM channel: 1200 bit/s FFSK (1200 / 1800 Hz), 160 bit preamble, sync word
0x0DD4259F, BCH(26,16) words (up to two bit errors per word corrected, every candidate carried, only a unique frame that
passes the CRC-16 and the header checks is published), the frame layouts of railair-terminal. KLW: end-of-train
messages (locomotive and tail IDs, action, brake pipe pressure, clock calibration). TDCS: train dispatch (train number,
locomotive, speed, kilometre post, weight, length, cars, station, track, driver).

Input 48 kHz complex. The modem has the C++ two paths: a wide (+-14 kHz) discriminator and a narrow (+-5.5 kHz) one
whose carrier follows the signal; each feeds a 300 - 4000 Hz band-pass, sliding tone detectors and nine frame finders
(eight fixed bit phases and one with clock recovery). Output: one decode per frame, a table of the last 100 messages.

Tests (`src/railway/tests.rs`): the generator (the C++ demo frames) through the receiver with white noise (SNR in
25 kHz): every burst at 15 dB with carrier offsets of -6, +1.5 and +3 kHz, bit clock +-300 ppm and inverted polarity;
every burst at 5 dB (KLW still about 70 % at 2 dB, TDCS 30 %); the other protocol's frames are not shown; blocks of 1,
37 and 4096 samples give the same decodes; random / NaN / empty input.

### CDMA2000 cells (`cdma2000_cells`)

Input 2.4576 MHz (two samples per 1.2288 Mchip/s chip). A block of 0.98 s (36 PN periods) is searched every two
seconds: the pilots by a segmented FFT correlation against the complex pilot PN (32 coherent segments of 1024 chips
summed in power, carrier hypotheses every 506 Hz to +-5 kHz by shifting the spectrum); each pilot is tracked over the
block (timing and sample clock from one correlation per PN period, the carrier from the pilot's phase), the Sync
Channel (Walsh 32) is demodulated against the pilot, de-interleaved, the repeats combined, K = 9 Viterbi decoded, the
capsules reassembled and checked with CRC-30, and the Sync Channel Message parsed (SID, NID, PILOT_PN, P_REV,
MIN_P_REV, system time, leap seconds, local offset and daylight saving, paging rate, CDMA_FREQ / EXT_CDMA_FREQ with the
frequency when the tuned frequency gives the band class 0, 1 or 4; the long code state is only shown). Output: one
decode per base station heard (or when its message changes, the time aside), the table of base stations; a pilot
heard without its message is listed by its offset from the strongest pilot.

The test signal is the C++ one (PN 168 and PN 12, SID 4139, NID 1, the second 4.4 dB weaker and 150 Hz further off,
pilot / sync / paging / 8 traffic Walsh channels, 2 s = 75 whole PN periods looped). Tests: PN sequences, CRC-30 and
the capsule, the interleaver, the code and the Viterbi decoder, system time text; both base stations identified at 10,
3 and 0 dB SNR over the whole band with offsets of +2.2 and -3.7 kHz and a 3 ppm clock error, the carrier within 20 Hz;
at -12 dB the stronger one identified and the weaker pilot at offset 356 (the sweep: both identified to -9 dB, the
stronger to -15 dB); blocks of 1, 37 and 4096 samples; random / NaN / empty input.

### TD-SCDMA cells (`td_scdma_cells`)

Input 2.56 MHz (two samples per 1.28 Mcps chip). About twice a second an 80 ms block (16 sub-frames) is searched: the
32 SYNC-DL codes by FFT correlation folded over the sub-frames, then for each code heard the carrier (from the two
halves of every SYNC-DL), the four basic midambles of its code group in time slot 0 (the parameter pair and the frame
alignment from their alternation with the SFN, TS 25.223 Table 7F), the SYNC-DL phase quadruples against m(1) (S1 / S2,
which give the even SFN frame and the initial parameter; a common angle from a residual carrier error is searched too),
level and SNR (SYNC-DL against the DwPTS guard). A found SYNC-DL is subtracted before the next, weaker one is measured.
Output: one decode when a cell is first heard or its cell parameter becomes known, and the table of cells.

The test signal is the C++ one (cell parameters 37 and 90, the second 6 dB weaker and 90 Hz further off, 80 ms looped,
the second cell now sends S2 in every second quadruple), with fresh noise and an optional clock error. Tests: both
cells and their parameters at 10, 3 and 0 dB SNR over the whole band with +2.5 kHz and -1.2 kHz offsets and a 2 ppm
clock error; the strong cell alone at -5 dB (the sweep: strong cell to -6 dB, the weak one to -2 dB); the carrier
offset within 100 Hz (the quadruple angle search has 5 degree steps, about 36 Hz); blocks of 1, 37 and 4096 samples;
random / NaN / empty input.

## Not ported

* The C++ receivers run the searches on a worker thread and drop blocks while it is busy; here the search runs inside
  `process` (measured in release: about 0.2 s for TD-SCDMA, 0.7 s for CDMA2000) and the receiver skips a fixed span between
  blocks (0.42 s and 1 s).
* Saving and loading the KLW / TDCS message log (`cir1` text format) and the brake pressure trend plot of the KLW screen.
* Wall-clock "last seen" times of the cell tables, the log callback and "clear results" (the engine's reset covers it).
* The KLW / TDCS receivers take 48 kHz from the engine; the C++ resampler and its 50 kHz tuning offset are not needed.

## Fixed or changed from the C++

* The CDMA2000 built-in test signal lost its leap seconds, local offset, long code state and MIN_P_REV to a line
  comment that swallowed them; they are set again (18 s, +2 h, 0x123456789, 6).
* System time text: hundredths that round to 100 now carry into the seconds instead of showing ".00" a second early.
* The test generators are looped clean signals with fresh noise per sample and a continuous carrier offset (the C++
  looped its noise and restarted the carrier phase); an optional clock error was added for the tests. The second
  TD-SCDMA test cell sends S2 in every second quadruple, so both quadruple types are exercised.
* CDMA2000 tracking drops a pilot whose fitted clock is more than 1000 ppm off (the C++ went on with any fit).
