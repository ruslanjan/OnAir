<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dtmb

DTMB (GB 20600-2006, also called DMB-T/H) digital terrestrial television, as used in China, Hong Kong, Macau, Cuba and
Pakistan. It is ported from `core/src/dtmb` and `app/dtmb`.

| C++ row | id | What it does |
|---|---|---|
| DTMB | `dtmb` | Receives a DTMB channel of 8 MHz (7.56 Msym/s) or 6 MHz (5.67 Msym/s) and hands the transport stream to the TV front end of `rusty-air-sdr-mode-tvcore`. |

The input rate is 10 Msps. A 6 MHz channel also works at lower rates; an 8 MHz channel needs at least 7.95 Msps.

## Receiver

- **Front end** (`front.rs`): a square-root raised cosine matched filter (roll-off 0.05) and the resampler to the
  symbol rate are one polyphase filter (512 phases, Kaiser window). Its sampling instants can be moved and its spacing
  trimmed, which is how the timing loop works. The DC offset is removed.
- **Search** (`sync.rs`): FFT correlation of 65536-symbol blocks with the cores of PN420, PN595 and PN945. Hypotheses
  (an anchor peak, PN phase rotating or not, super-frame number) are scored over the frames of the block. The carrier
  offset is found by a matched filter in frequency over the known headers. Offsets out to ±40 kHz are tried, 8 kHz apart.
- **Tracking** (`rx.rs`, `demod.rs`):
  - A least-squares channel estimate from each PN header. A window that fits the channel is followed by a wide estimate
    every 32 frames.
  - The timing follows a reference path. With two paths of similar strength it sticks to its path, and another path
    takes over only after 16 frames.
  - The carrier loop uses the phase of the channel from header to header.
  - Lost input samples are handled: the header is looked for again across up to 200 frames, and the lost frames are
    erased in the decoder. Zero-filled gaps are coasted across.
  - Mirrored spectra are handled: I and Q are swapped when the system information or the LDPC never decodes.
- **Body**:
  - The leakage of both headers into the body is removed.
  - C=3780: the body is folded and goes through a 3780-point FFT, a one-tap equaliser, and the carrier de-interleaver.
  - C=1: a 4096-point MMSE frequency-domain equaliser.
  - The noise of each symbol comes from the header fit, plus the change of the channel between the headers. A frame whose
    decisions are worse than that gets the larger variance.
- **System information**: the 36 symbols are correlated with the 22 words, under both carrier hypotheses at once. A word
  is taken after it leads clearly in three frames.
- **Channel decoder** (`chain.rs`, `ldpc.rs`):
  - Convolutional symbol de-interleaver (52 branches, M = 240 or 720), or the bit de-interleaver and the soft
    Nordstrom-Robinson decoder for 4QAM-NR.
  - Max-log demapping.
  - Codeword alignment, which is searched for 4QAM-NR and 32QAM.
  - Layered normalised min-sum LDPC (rates 0.4 / 0.6 / 0.8, 127×127 circulants, the encoder plan for the test signal).
  - BCH(762,752), the descrambler, and a 0x47 check of every packet.
  - Codewords are decoded in parallel with rayon, in batches of 16 frames. Results come out in order and do not depend on
    the block size of the input.
- **Outputs**:
  - A `Decode` when the signal parameters are found: header, modulation, rate, interleaver, carriers, C/N, carrier offset
    and bit rate.
  - Table `dtmb`: the full signal state (C/N from the PN fit, MER, clock ppm, echo span, frame loss, LDPC and BCH counts).
  - Images `constellation` and `cir` (the channel impulse response), every 0.5 s.
  - Text channel `dtmb`: the log events.
  - Everything from `TvFrontEnd` (services, guide, sound, captions...). Its text encoding is set to GB 2312.
- **Settings**: `bandwidth` is `8 MHz`, `6 MHz` or `auto`. With `auto`, the width is measured from the spectrum while
  nothing is locked. The front-end settings are also listed.

The test signal (`signal.rs`, `tx.rs`) is the transmitter model:

- Packets go through the scrambler, BCH, LDPC, mapping, interleaver, system information and carrier interleaver, the
  3780-point IFFT and the PN header.
- Then SRRC pulse shaping at any rate, echoes, carrier and clock offsets, and white noise at a stated C/N (in the
  symbol-rate bandwidth, deterministic PRNG).
- The mode's generator sends PN945, 64QAM, rate 0.6, mode 1, C=3780 at 30 dB, carrying the tvcore test multiplex at the
  net bit rate.

## Tests

All tests are run with `cargo test --release -p rusty-air-sdr-mode-dtmb`: 14 tests in 15–25 s. Three more are ignored: `speed`, `speed_parts` and `profile_core`.

Speed on a 4-core machine: the demodulator needs about 0.8–1.0 s of CPU time per second of a 64QAM 0.6 signal, with LDPC on all cores. The generator needs about 0.75–0.9 s. Numbered test packets are
checked bit for bit.

- **Profiles at threshold**, each at the C/N where the C++ receiver is still clean (1 dB above its cliff):
  - 4QAM 0.4 PN945 at 2 dB
  - 4QAM-NR 0.8 PN420 at 2 dB
  - 16QAM 0.6 PN420, interleaver mode 2, at 10 dB
  - 32QAM 0.8 PN945 at 16 dB
  - 64QAM 0.4 PN595 at 12 dB
  - 64QAM 0.8 PN945 at 18 dB

  Each must have no wrong and no missing packet.
- 64QAM 0.6 PN945 at 22 dB.
- C=1 PN595 16QAM 0.8 with a −10 dB, 3 µs echo at 20 dB.
- PN420 16QAM 0.6 with +25 kHz, +40 ppm and a −6 dB echo at 18 dB.
- PN945 64QAM 0.6 with −7.3 kHz and −25 ppm at 22 dB.
- A 6 MHz channel (+3 kHz, 22 dB) decodes. The same signal gives nothing with the receiver at 8 MHz.
- Below threshold (64QAM 0.8 at 16.8 dB, 4QAM 0.8 at 3 dB): no wrong packet.
- 1234 samples lost, then a 5000-sample zero gap: the grid is found again, with no wrong packet.
- Blocks of 1, 37 and 4096 samples give the same packets.
- The mode's generator through `DtmbReceiver`: the signal decode, both services, the `dtmb` and `services` tables, and
  lock.
- Unit tests: PN tables, the system-information code distances, the NR code distance, constellations, LDPC
  encode/decode for all rates, BCH, the interleaver round trip, and the NR soft decoder.
- Noise, NaN, ±1e30, constant input, empty and 7-sample blocks, and a rate too low cause no panic.

## C++ bugs fixed

- The system-information tracker capped its run counter at 3, but a change of the signalled mode under lock needed a
  run of 40. A changed profile was therefore only taken after "system information lost" (400 frames). The cap is now
  40.

## Not ported

- **GPU LDPC** decoding and the CPU/GPU choice. The decoder thread count and lossless settings: rayon is used instead,
  synchronously inside `process()`.
- **ChannelLocator / mixer**: finding a channel recorded beside the centre of a wide capture. The engine tunes instead.
- **Tools**: `dtmbtool` (file decoding, sweeps), the `DTMB_PROFILE` timing report, and the real-recording tests
  (`tests/data/dtmb`).
- **Not in the C++ either**: DTMB-A (APSK modulations and the extra LDPC rates). The row's blurb names it, but neither
  receiver decodes it.
- **Test-signal option** "looping test-card programme": the tvcore test multiplex is used.
