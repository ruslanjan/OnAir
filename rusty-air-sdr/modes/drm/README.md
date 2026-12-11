<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-drm: Digital Radio Mondiale (DRM30 and DRM+)

Port of the C++ row DRM (`core/src/drm`, group "Broadcast Radio"), mode id `drm`. One receiver handles both DRM30
(robustness modes A-D, 4.5-20 kHz) and DRM+ (mode E, 100 kHz). Input is complex baseband at 192 kHz with the DRM
signal centred at 0 Hz; the DRM30 lane is decimated by 4 to 48 kHz, the DRM+ lane runs at 192 kHz.

## What it does

* **Acquisition**: guard-interval correlation for every robustness mode (A-D on the 48 kHz lane, E on the 192 kHz
  lane), whole-carrier frequency offset from the frequency reference tones (A-D) or the gain-reference power
  pattern (E), frame sync from the time-reference cells. Searches run on a fixed absolute sample grid and input is
  processed in fixed 4800-sample chunks, so the decodes do not depend on the caller's block size.
* **Tracking and channel estimation**: gain references with linear time interpolation and windowed-sinc frequency
  interpolation, timing tracking from the pilots, fine frequency loop.
* **FAC** (CRC-8): mode, occupancy, interleaving, MSC/SDC modes, services and service ids, confirmed before a
  configuration change is accepted.
* **SDC** (CRC-16, with combining of repeated SDC blocks): multiplex description, labels, language and country,
  audio and application info, time.
* **MSC**: multilevel coding (4/16/64-QAM, all protection levels, rates from tables 27/28 with tail puncturing),
  own soft Viterbi for the K=7 rate-1/6 mother code with iterative MLC decoding, bit and cell interleaving, short
  and long time interleaving, energy dispersal.
* **Audio super frames**: AAC (border header) and xHE-AAC (frame directory, CRC per access unit) are split into
  audio frames; their metadata (size, CRC state) is reported. Sound is not decoded (see below).
* **Text messages** -> `TextOut` channel `text` and a `Decode`.
* **Packet mode data** (CRC-16, continuity) -> MOT (header and directory mode, via `rusty_air_sdr_dab::mot`) -> MOT
  slideshow PNG/JPEG -> `ImageOut` (`slide{n}`); Journaline and TPEG are identified and counted.
* Services table (`drm-services`) and multiplex table (`drm-multiplex`), a status line and a `service` parameter.

Generator (`txgen.rs`, the C++ has one): builds FAC, SDC (label, language, country, time, app info), MSC with AAC
or xHE-AAC pattern frames, text messages and a two-slide PNG MOT slideshow, OFDM for modes A-E, with noise, carrier
offset and sample-rate offset.

## Tests (`cargo test --release -p rusty-air-sdr-mode-drm`, about 12 s)

Generator -> noise (deterministic PRNG) -> receiver; every test checks the label, the text message, the slides
(exact pixels) and that each audio frame matches the transmitted pattern exactly.

* Mode B 64-QAM clean and at 20 dB with long interleaving; modes A (two occupancies), C and D at 25 dB; mode E at 20 dB.
* 16-QAM MSC with 4-QAM SDC at 15 dB; xHE-AAC frames pass their CRC (modes B and E).
* Offsets: +37 Hz, -1234.5 Hz, +250 Hz with +40 ppm, -60 ppm (mode B); 3 kHz with 30 ppm (mode E).
* Block sizes 1, 37 and 4096 give the same decodes; random, NaN, empty input and wrong mode parameters do not panic.
* Thresholds (no frame lost, SNR in the nominal bandwidth): B 64-QAM 18 dB, B 16-QAM with 4-QAM SDC 10 dB,
  E 16-QAM 10 dB, E 4-QAM 6 dB. Sweep (`snr_sweep`, ignored): B 64-QAM fails at 14 dB, 16 dB loses 10/150 frames;
  B SDC in 16-QAM fails at 8 dB; E 16-QAM at 8 dB loses 5 frames.
* MLC round trip at every rate, text and super-frame builders, xHE packer/parser round trip.

## Differences from the C++

* Acquisition searches run on a fixed sample grid and input is processed in fixed chunks, so decodes are the same
  for any block size.
* The generator refuses xHE-AAC configurations whose super frame would overflow the 12-bit frame directory.

## Not ported

* **Audio sound**: AAC, HE-AAC (SBR, PS) and xHE-AAC (USAC) are not decoded. `symphonia` only decodes 1024-sample
  AAC-LC, DRM uses 960-sample ER-AAC; no pure-Rust USAC/SBR decoder exists. Only frame metadata is delivered, and
  AAC frame CRCs are not checked (the ER-AAC side-info parse needed for it is not ported), so a damaged AAC super
  frame can still be counted as parsed. `ModeInfo.audio` is false.
* Journaline object decoding (only identified by application id), TPEG decoding (only counted), stream-mode data.
* Receiver refinements of the C++: Wiener time filtering, common phase error correction, fade hold, separate SRO
  corrector, mirrored-spectrum search, background resync, channel impulse response plots, AFS.
* SDC entities 2, 3, 4, 6, 7, 14 (alternative frequencies, schedules, region) are skipped; hierarchical modulation.
* Generator: Annex B fading channel simulation, data services in mode E, a real AAC encoder (pattern frames only).
* `rusty_air_sdr_fec`'s Viterbi is rate 1/2 only, so the crate has its own rate-1/6 decoder.
