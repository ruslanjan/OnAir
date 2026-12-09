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
