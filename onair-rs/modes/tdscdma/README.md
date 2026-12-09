# onair-mode-tdscdma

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
