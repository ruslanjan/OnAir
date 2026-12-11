# rusty-air-sdr-mode-kaal

KAAL, KAFT, KAVB and KAIT, the wide-channel modes of the KAAL family ("Kris custom modes"). The `kris` module holds the code the family
shares (QAM mapping and soft demapping, LDPC for n = 1920 / 2304 / 7680, convolutional codes and Viterbi, CRCs, Zadoff-Chu, RRC, packet
erasure code). It is a copy of the safe crate `rust/rusty_air_sdr_kris`, because that crate installs a global allocator that returns null for
alignments above 16 (see "Wanted outside this crate").

All tests: `cargo test --release -p rusty-air-sdr-mode-kaal`, about 13 s. SNRs are against white Gaussian noise from a fixed seed. Every receiver is
fed random, NaN, huge and empty input without a panic, and gives the same decodes for blocks of 1, 37 and 4096 samples (decisions are taken
at fixed absolute sample counts, never per call).

## KAAL (`kaal`): the beacon only

Port of `core/src/kaal/kaal_beacon.cpp`: the station identity frame of the KAAL voice link. That is the callsign (9 characters base 40),
latitude / longitude (24 / 25 bits), Maidenhead grid, power, link quality and an optional text of up to 100 characters. The header has a
CRC-16 and the text a CRC-32. The frame is sent as BPSK at 1000 sym/s, RRC 0.35, 4.5 kHz above the voice channel, after a 64-symbol sync
word (one for header-only frames, one for full frames), with a K = 7, rate 1/4 code. The receiver takes 48 kHz IQ with the voice channel
at 0 Hz.

* Each frame that passes its CRCs gives one decode: "KAAL de CALL GRID P dBm: text", with the position set by `Decode::at`, plus fields
  for callsign, grid, lat, lon, power, link quality and frame type.
* The C++ slice receiver depends on the voice receiver's carrier lock. Here there is none, so seven slice receivers run at -75 .. +75 Hz
  in 25 Hz steps, and a frame decoded by several of them is reported once. Each receiver keeps the C++ sync search, the carrier
  candidates and the header-based refinement for full frames. It adds one candidate: a carrier estimate from the squared symbols over
  the frame. Without it, header-only frames fail whenever the residual is a few hertz.
* Test signal: ONAIR, KO24pq, 54.687 N 25.279 E, 20 dBm. Every 10 s it sends a full frame with a text at 0 s and header-only frames at
  4, 6 and 8 s (the beacon part of `kaal_txgen.cpp`).

| test (SNR in 1350 Hz; Es/N0 is 1.3 dB higher) | result |
|---|---|
| full + header frame, 4 dB, +60 Hz, clock +30 ppm | both decoded, position within 1e-4 deg |
| 6 dB, -40 Hz, -20 ppm, blocks 1 / 37 / 4096 | the same 2 decodes |
| 1 dB, +25 Hz, 3 seeds | both frames every time |
| measured over 10 seeds (+30 Hz, 10 ppm), full / header | 0 dB: 9 / 9, -1 dB: 7 / 8, -3 dB: 6 / 7 |
| 120 s of noise | no decodes |
| generator, one 10 s cycle | 4 decodes |

## KAFT (`kaft`): file transfer

Port of `core/src/kaft` (frame, session, receiver, live receiver, test signal). Ten profiles run from BPSK 1/4 to 1024-QAM 9/10, with
LDPC blocks carrying a CRC-32, OPEN / FINISH session frames and a hash check of the whole file. The channel is 200 kHz, 500 kHz or 1 MHz
wide ("width" parameter). The input is 3.2 Msps, decimated by 5, 2 or 1. A verified file is reported as a decode and, when the "folder"
parameter is set, saved there (at most 64 MiB). Sessions are joined across repeats: a second pass fills the blocks the first one missed.

* Changes from the C++: the timing search is +-48 samples (the C++ uses +-12, which misses frames at low SNR). The Zadoff-Chu preamble's
  time / frequency alias is resolved by trying shifts of 0 and +-1 alias, and the header decides; without that, offsets beyond about
  2.2 kHz fail. A preamble not yet fully buffered is waited for instead of rejected.
* Thresholds at 200 kHz (Es/N0, all blocks good): P0 0.5, P1 0.5, P2 2.5, P3 4.5, P4 10.5, P5 16, P6 21, P7 23, P8 28.5, P9 30.5 dB.
  Carrier capture is +-Rs/32 (+-5 kHz at 200 kHz).
* Tests: the demo file at 4 dB, +3.5 kHz, 20 ppm. Blocks 1 / 37 / 4096 at 8 dB, -2 kHz. Width 1 MHz with P4 at 14 dB, and width 500 kHz
  with P5 at 20 dB. A second pass fills the gaps (1.5 dB then 6 dB; a repeat is ignored). Noise and garbage. An ignored test prints the
  thresholds.

## KAVB (`kavb`): video link

Port of `core/src/kavb`: the physical layer (single carrier at 700 / 1400 ksym/s, 16-QAM and 64-QAM with LDPC, sweep signature, the
residual sweep cancellation, the 7-tap decision-directed equaliser) and the container (packets in FEC groups with erasure recovery,
packetiser / depacketiser, the synthetic AV test stream). The input is 2.8 Msps. The "listen" parameter picks the profile (A, B, or C/D).
A carrier search steps by 0.04 Rs.

* Output: "KAVB de CALL" (again when the callsign changes or after 60 s), text packets as decodes, a table of link numbers (frames,
  packets, FEC recoveries, bytes per stream) and a constellation image.
* Thresholds (all frames good): profile A 11.5 dB, profile D 17 dB.
* Tests: a file through profile A at 13 dB, +12 kHz, 20 ppm. Profile D at 21 dB, -20 kHz. FEC 12+4 at 11 dB with losses recovered. The
  live receiver at 15 dB with a +40 kHz carrier (found by the search) and 10 ppm, in blocks 1 / 37 / 4096. Noise and garbage.

## KAIT (`kait`): pictures

Port of `core/src/kait`: bursts of about 10 s, 190 kHz wide (158 ksym/s), framed by start and end chirp sweeps. Layers run from BPSK with
repetition to 64-QAM, with LDPC. The picture code (CDF 9/7 lifting wavelet with an embedded bit-plane range coder, up to 4096 x 2304)
puts a coarse picture in the robust layers and detail in the rest. The input is 632 ksps.

* Output: a decode (callsign, size, profile, layers, bytes, SNR, carrier and clock offset) and the picture as an image.
* Changes from the C++: the header is read as soon as it is in, so the receiver waits for the burst length it gives rather than a fixed
  10.45 s. The start-sweep search allows bursts shorter than 2 s. The end-sweep window is corrected for the carrier offset (the chirp
  moves in time with frequency).
* Layers decoded on a 2 s burst, by SNR in 190 kHz: -14 dB header, -10 dB 2, -8 dB 3, -4 dB 4, 0 dB 5, 4 dB 6, 8 dB 7, 12 dB all 8.
* Tests: 12 dB, +4 kHz, 25 ppm gives all layers and PSNR > 35 dB. The live receiver at 8 dB, -3 kHz in blocks 1 / 37 / 4096. At -6 dB
  only the robust layers come through. Garbage.

## Not ported

* KAAL: the voice link itself (`kaal_rx`, `kaal_phy`, `kaal_fec`, the voice codecs `kaal_codec` / `kaal_codec3`, `kaal_synth`), the
  version 4 frames (`kaal_v4*`), the sweep signature and its callsign ID (`kaal_sweepid`), and the voice part of the test signal.
  The receiver reports beacons only, with no audio.
* KAVB: no AV1 / Opus decoding (as in the C++ build), and the payload is not saved to a file.
* KAIT: the test picture is 640 x 360 (the C++ sends 1920 x 1080); pictures of any size up to 4096 x 2304 are received.
* KAFT: the receiver takes 3.2 Msps, where the C++ takes 2.4 Msps and resamples. It only listens, as in the C++; there is no transmit-side
  session handling beyond the test signal.
* Transmit from files, microphones or pictures (the C++ transmit dialogs); only the built-in test signals are generated.

## Wanted outside this crate

* `rust/rusty_air_sdr_kris` sets a global allocator (libc `malloc`) that returns null for alignments above 16, which aborts any program that links
  it and uses rustfft or 32-byte aligned types. Until it is removed there, this crate keeps its own copy of the code in `src/kris`.
