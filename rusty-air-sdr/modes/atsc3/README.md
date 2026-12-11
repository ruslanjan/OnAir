<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-atsc3

ATSC 3.0 (NextGen TV) terrestrial television. Ported from `core/src/atsc3` (bootstrap, OFDM, BICM, L1, time
interleavers, frame, baseband packets, ALP, IP, LLS, ROUTE, sync, receiver, synth).

| C++ row | id | What it does |
|---|---|---|
| ATSC 3.0 | `atsc_3_0` | Receives one 6 MHz channel at 6.912 Msps (the post-bootstrap rate of US stations, bsr coefficient 2; the bootstrap is found after resampling to 6.144 Msps). Decodes every PLP, reads the LLS (service list, emergency alerts), follows the ROUTE signalling of the chosen service and remuxes its fragmented MP4 media to an MPEG-2 transport stream for the TV front end of `rusty-air-sdr-mode-tvcore` (service list, player, recording, UDP output). A station that sends MPEG-2 TS in ALP goes to the front end directly. |

## Receiver

1. **Sync** (`sync.rs`): autocorrelation of the bootstrap's C-A-B structure, up to five peaks, carrier offset from
   its phase plus whole 3 kHz steps (±20 kHz, ±2.5 kHz once locked), then the correlation with the eight seeds
   (`bootstrap.rs`), offset refined over the first four symbols and again from the Preamble's guard interval. A
   spectrum edge search gives the channel centre before the first lock. The sample clock is measured from where
   each bootstrap is found against where the frame before said it would be, and corrected in the resampling. An
   exact windowed-sinc resampler (512 phases, Kaiser β 8) cuts each frame at its own rate.
2. **Frame** (`preamble.rs`, `l1.rs`, `subframe.rs`, `frame.rs`): L1-Basic and L1-Detail (shortened and punctured
   16K LDPC + BCH, all seven protection modes), preamble and subframe symbols (8K/16K/32K, all guard intervals,
   scattered/continual/edge pilots, subframe boundary symbols, carrier reduction, frequency de-interleaver), channel
   estimation with time interpolation and CIR denoising, per-cell channel state weights.
3. **BICM** (`bicm.rs`, `ldpc.rs`, `rusty_air_sdr_fec::bch`): all modulations (QPSK, uniform and non-uniform 16..4096QAM), 16K and
   64K codes of every rate (Type A and B), BCH / CRC / no outer code, bit interleavers; one layered normalised
   min-sum decoder (α 0.8, up to 50 iterations, early stop, checks taken in the quasi-cyclic order for cache locality).
4. **Time interleaving** (`ti.rs`, `receiver.rs`): none (FEC blocks that straddle two frames are joined), the
   convolutional interleaver (cells and their weights through two de-interleavers, FEC block start from
   L1D_plp_CTI_fec_block_start), the intra-subframe hybrid interleaver. LDM: the Core layer with the Enhanced layer
   counted as noise.
5. **Link layer up** (`bb.rs`, `alp.rs`, `ip.rs`, `route.rs`, `remux.rs`): baseband packets (descrambled, header
   and extensions), ALP (single, segmented, concatenated, signalling with the LMT, TS with header deletion), IPv4 with
   fragment reassembly, UDP, LLS (gzip, SignedMultiTable), SLT, AEAT, ROUTE/LCT with EXT_TOL and EXT_TIME, object
   reassembly (also for senders that signal no length), the SLS MIME package (gzip, multipart/signed), S-TSID,
   MPD, USBD; fMP4 (MPEG audio, AAC → ADTS, H.264 and HEVC → Annex B with parameter sets) to TS with PAT, PMT, SDT.

Output: decodes per SLT service, per S-TSID learnt and per alert (plus the TV front end's), tables
`atsc3_services` (SLT), `atsc3_components` (ROUTE components of the service played), `atsc3_frame` (FFT, guard,
pilots, symbols, per PLP modulation / rate / FEC blocks decoded) and the front end's tables; sound and pictures
through the front end's player. Settings: `atsc3_service` (service id, 0 automatic: the first visible linear A/V,
then audio-only ROUTE service) and the front end's.

## Generator

`generator.rs`: one station at 6.912 Msps, preamble structure 10, 8K FFT, guard 1024, SP6_2, 72 symbols (frames
of about 99 ms), one PLP QPSK 8/15 64K without time interleaving. Content: the SLT (service 1001, "RustyAirSDR 3",
5.1, audio only), the SLS package (USBD, S-TSID, MPD, gzip) on TSI 0, and an MPEG-1 layer II tone (tvcore's
encoder) in fMP4, init segment and 0.24 s media segments on TSI 100. Channel: white noise at a stated SNR
(deterministic PRNG), carrier offset, sample clock offset, lead-in silence.

## Tests (`cargo test --release -p rusty-air-sdr-mode-atsc3`: 37 tests, about 10 s)

SNR is noise over the whole 6.912 MHz band against the mean power of the signal.

* Round trips of every layer: bootstrap, all 24 LDPC codes, BICM for every modulation, preamble, L1 (modes 1–5 /
  1–7 with noise), subframe symbols, CTI/HTI, baseband packets, a whole frame, ALP across baseband packets, IP
  fragments, SLT/AEAT, ROUTE objects, MIME/S-TSID, fMP4 → TS, resampler, bootstrap search with offset.
* End to end, objects compared bit for bit with what the generator sent, SLT XML exact, service selected, S-TSID
  components learnt, remuxed service with audio in the TV front end:
  * clean signal;
  * **2.5 dB, +3.21 kHz, +15 ppm** (CFO measured within 20 Hz, clock within 2 ppm, no bad FEC block);
  * 10 dB, −11.73 kHz, −40 ppm;
  * −1 dB: no output that was not sent;
  * blocks of 1, 37 and 4096 samples give the same objects;
  * noise, NaN, ±inf, empty blocks: no panic, no output, and a real signal decodes afterwards.
* Threshold (3 seeds each, +3.21 kHz, +15 ppm, 1.5 s): every FEC block decodes at 2 dB, none at 1 dB (QPSK 8/15).
  The bootstrap and L1 still lock at −1 dB.

## C++ bugs fixed or hardened

* A USBD whose root is `BundleDescriptionROUTE` (the A/331 name) was not taken as a USBD; it is now.
* Bounded: the ROUTE receivers per (address, port, TSI) and the IP fragments being reassembled (64 each, C++
  unbounded), the ALP reassembly buffer, the per-PLP state, the sample buffer of the sync (8 s); concatenated ALP
  component lengths are checked against the payload.

## Not ported

* **MMTP** service delivery (`atsc3_mmtp.cpp`): MMTP services are listed but not played.
* The **ESG** service guide (`atsc3_esg.cpp`).
* PLP selection and back-off (decode plan, probe blocks): every PLP is decoded in every frame.
* Multi-threaded frame decoding, the SIMD / fixed-point (`atsc3_ldpc_q16.c`) LDPC; the receiver runs on one thread
  (about real time on the 4-core test machine, slower when the clock correction resamples every frame, and far
  slower when many FEC blocks fail at 50 iterations each).
* Inter-subframe HTI, the LDM Enhanced layer, channel bonding / MIMO, ROHC compressed IP (ALP type 2).
* The remux's real-time pacing and start-up wait (`atsc3_remux.cpp` with libav); AC-4 / E-AC-3 audio (dropped,
  as in C++, which could not decode them either).
* The sync's `skip()` (lost samples announced by the source).
* The generator's HEVC video and AAC (the C++ used libav); this one sends MPEG audio only, one PLP, one subframe.
