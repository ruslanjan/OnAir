# onair-mode-kaws

KAWS and KAPP, the narrow-channel modes of the KAAL family (the owner's own modes, "Kris custom modes").

## KAWS (`kaws`)

HF weak-signal chat and beacons, 2.4 kHz wide, upper sideband: the receiver takes 12 kHz complex IQ with the dial frequency at 0 Hz
(the signal is at 300 .. 2700 Hz). Port of `core/src/kaws/` (framing, reassembly, the receive loop, the test signal); the physical
layer (chirp and OFDM modems, woven-lattice preamble and detector, closing weave, LDPC, interleaver) is the safe Rust crate
`rust/onair_kaws`, used as is.

* Profiles P0..P5 are received (chirp SF10 x3, SF10, SF9, SF8, SF6 + guard, OFDM BPSK). Each message (chat, short beacon, full
  beacon, data frame) is reassembled from its blocks (CRC-16 each, CRC-24 for data) and reported once; a repeat of the same message
  within 20 minutes is dropped, as in the C++. Beacons carry a position (full beacon: latitude / longitude; short beacon: the centre
  of the grid square).
* Output: one decode per message (from, to, text / call, grid, EIRP; profile, SNR, frequency offset, message id), a status line with
  the last burst's profile, SNR and offset, and a table of good blocks per profile.
* Test signal: ONAIR, KO24RM: a chat to CQ, a short beacon and a full beacon in turn, profile P3, 2 s of silence between bursts.

Differences from the C++ (`kaws_live.cpp`):

* The C++ cuts the stream into UTC slot windows from the computer clock (which must be NTP accurate) and searches each window once
  per profile. This port searches continuously: the lattice detector runs over 2 s windows for the single-unit profiles P2..P5 and
  over 5 s windows for P1 (two units) and P0 (ten units); a hit is decoded with each profile that fits once its samples have arrived,
  with a +-1300 sample timing search, so a misaligned detection (a side peak of the unit) is corrected. No clock is needed and
  recordings and test signals decode at any time of day.
* The C++ takes the real part of the IQ for audio (the lower sideband folds onto the upper); here the complex input is mixed down
  and filtered, so only the upper sideband is received.
* The decoder needs 1500 samples after the burst for the closing weave (the frequency drift estimate); the C++ windows end 3 s after
  the slot, which also gives them.

Tests (`cargo test --release -p onair-mode-kaws`, about 11 s; SNR in 2.4 kHz, white Gaussian noise from a fixed seed):

| case | result |
|---|---|
| P3, all three messages, +20 dB | 3 decodes |
| P3 chat, -11 dB, +40 Hz, sender clock +10 ppm | decoded |
| P5 chat (two blocks), -3 dB, fed in blocks of 1, 37 and 4096 samples | the same decodes |
| P4 -8 dB, P2 -15 dB, P1 -20 dB, -25 Hz | decoded |
| P0 short beacon, -23 dB, +30 Hz | decoded |
| random, NaN, huge, empty input | no panic |

Measured limits (this chain, AWGN): P3 decodes to about -12 dB (the spec's estimate is -17.1 dB; the baseband alone, without the
12 kHz conversion, reaches -14 dB); P0 detects to about -25 dB. A sender clock error above about 15 ppm breaks P3 at high SNR (a
timing drift of more than half a chip over the 13.6 s block; the detector and the closing weave correct frequency, not the sample
rate).

## Not ported

* Voice (P6, P7): the C++ does not receive it either (it needs a speech codec that the user installs).
* Transmit (the C++ sends chat and beacons to a radio or an IQ file) and the ARQ sender / acknowledgements; this receiver only
  listens, as the C++ receiver does.
* The audio spectrum strip and the per-profile "lattice seen" indicators of the C++ screen (the status line and table carry the
  rest). The UTC slot clock-error display (there are no slots here).
