<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-cmmb

CMMB (China Mobile Multimedia Broadcasting, GY/T 220.1-2006): the 8 MHz broadcast channel (STiMi). Ported from
`core/src/cmmb` and `app/cmmb` of the C++ app (originally a patch by xxj737, issue #625; see `THIRD_PARTY.md`).

| C++ row | id | What it does |
|---|---|---|
| CMMB | `cmmb` | Receives the 8 MHz channel at 10 Msps and hands the transport stream to the TV front end. |

## Receiver

- **Beacon** (4.3.2): a delay-and-multiply search for the two sync copies. Then the joint position and coarse
  carrier offset (±312 kHz) on the short reference, the fine offset, and the sharp position.
- **OFDM** (5.7): the 4096-point transform and the descrambling (5.6, all 8 options of Table 8). The sync comb
  tooth (and the scrambler option, when it is on auto) is resolved from the scattered-pilot coherence of two
  symbols. The carrier offset is refined from the pilots in up to three passes.
- **Clock offset**: new here. The timing drift inside a slot is measured from the phase slope of the pilot ratios
  across the band (pairs 256 carriers apart) and taken off every symbol. The FFT window sits 32 samples inside
  the cyclic prefix.
- **Channel estimate**: the scattered pilots averaged over the slot, with magnitude and unwrapped phase
  interpolated between them. Each carrier gets its own noise variance (receiver noise from the pilot spread,
  plus the interpolation error).
- **Transmission indication information** (Table 6/7): slot number, byte-interleaver sync, configuration change.
- **Soft demapping** (5.4): max-log, with BPSK, QPSK and 16QAM per-carrier reliabilities. Then the bit
  de-interleaver (5.3).
- **LDPC** (5.2, Annexes C and D): rate 1/2 and 3/4. Layered normalised min-sum (0.75), at most 30 iterations.
  Codewords are decoded in parallel with rayon.
- **Byte de-interleaver and RS(240,K)** (5.1, Annex B). Any block with a bad RS codeword is dropped. For
  RS(240,240) a block is dropped when one of its LDPC codewords failed.
- **Payload**: MPEG-TS packets, or GY/T 220.2 multiplex frames (CRC-checked headers). Frames other than 0 are
  remuxed to TS:
  - H.264 from RFC 3984 payloads in mode-2 multiplex blocks;
  - HE-AAC/AAC as ADTS;
  - DRA as stream type 0x14;
  - PAT/PMT/SDT per frame ID.

  Frame 0 carries the control tables NIT, CMCT and CSCT, which are read. Everything goes into
  `rusty-air-sdr-mode-tvcore`'s `TvFrontEnd` (services, guide, player, recording).
- **Configuration detection** (new; the C++ app had none):
  - Constellation and LDPC rate: the first two codewords are tried for every candidate.
  - Scrambler option: from the pilot coherence.
  - RS code: tried from the strongest (176, 192, 224) to RS(240,240). The generators share their roots, so a
    stronger code's codeword also passes a weaker code; the order matters.
  - Each of these can be fixed with a setting.

Settings: `modulation` (auto/BPSK/QPSK/16QAM), `ldpc_rate` (auto/1/2/3/4), `rs` (auto/240/224/192/176),
`scrambler` (auto/0–7), plus all the TV front-end settings.

Outputs:
- Decodes: one for the signal configuration (once payload decodes), one when the frame-0 control tables are read,
  plus the TV front end's service decodes.
- Tables:
  - `cmmb_multiplex`: per multiplex frame ID, the frames, kB, video/audio algorithm, service IDs and the CMCT
    configuration.
  - `cmmb_signal`: lock, configuration, net rate, slot, MER, carrier and clock offset, LDPC/RS counters, TS packets.
  - The TV front end's `services`, `epg` and `pids`.
- Image: `constellation` (the equalised data carriers).
- Audio and video: through the TV front end.
- Status: MER as the SNR.

Generator (mode): QPSK 1/2 RS(240,224), scrambler 0, the TV test multiplex (`TsGen`) at the Annex E net rate,
C/N 30 dB. The test signal (`signal::Signal`) is a port of the C++ one:
- any configuration;
- a root-raised-cosine interpolator for other rates and the clock offset;
- echoes and carrier offset;
- noise at a stated C/N in 8 MHz;
- numbered test packets (`test_packet_source`) or multiplex frames (`mfs::MfsGen`: frame 0 with NIT/CMCT/CSCT,
  frame 1 with H.264 units).

## Tests (`cargo test --release -p rusty-air-sdr-mode-cmmb`, about 10 s)

Every run checks that all numbered packets are valid and consecutive (no wrong, none missing after the first) and
that there are at least the stated fraction of the Annex E rate:

| Signal | C/N (8 MHz) | Offsets | Settings | Result |
|---|---|---|---|---|
| QPSK 1/2 RS(240,224) | 3 dB | +3 kHz, +20 ppm clock | all auto | bit exact, ≥80 % |
| 16QAM 3/4 RS(240,192), scrambler 5 | 12 dB | −40 kHz, −15 ppm | all auto (found) | bit exact, ≥60 % (auto search costs the first blocks) |
| BPSK 1/2 RS(240,176) | 4 dB | echo −6 dB at +6 µs | fixed | bit exact, ≥80 % |
| QPSK 1/2 RS(240,240) multiplex frames | 15 dB | +1 kHz | auto | NIT/CMCT/CSCT read exactly, `cmmb_multiplex` table, H.264 service in the TV front end |
| mode generator (TV multiplex) | 30 dB | – | auto | services "RustyAirSDR One"/"RustyAirSDR Two" found, audio plays |

Other tests:
- Blocks of 1, 37 and 4096 samples give the same packets.
- Empty, NaN/Inf, huge, random and all-zero input cause no panic and give no lock.
- A signal at −20 dB gives no packets.
- Unit tests:
  - RS against the Annex B generators, with correction and refusal;
  - the interleavers;
  - LDPC encode, H·c = 0 and decode with errors, for both rates;
  - the geometry, pilot counts and Annex E rates;
  - the multiplex frame and table round trips and junk.

Speed (4 cores, release): the receiver needs about 0.6 s per second of signal at high C/N and about 2 s at 4 dB
(LDPC iterations). The generator needs about 0.5 s.

## C++ bugs fixed / changes

- The C++ dropped whole slots when its LDPC worker threads fell behind. Here decoding is synchronous and
  deterministic, with rayon inside the slot.
- The per-carrier noise was passed from the front end to the demapper through a thread-local variable, which
  only worked when both ran on the same thread. It is now passed explicitly.
- The pilot ratio estimators (comb tooth, carrier offset) divided by the noisy pilot power. That gave heavy-tailed
  errors below about 6 dB. They are now power-weighted.
- There was no clock-offset correction inside a slot. Here the timing drift is estimated and removed, and the FFT
  window moved into the cyclic prefix.
- The carriers beyond the outermost scattered pilot had no channel estimate and were erased. Here they hold the
  nearest estimate.
- RS(240,240) blocks were passed on even when LDPC failed.
- The diagnostic environment variables and file dumps (`CMMB_*`, `/Volumes/...`) were dropped.
- The flooding min-sum was replaced by a layered schedule (same rule and factor), which takes about half the
  iterations.

## Not ported

- The 2 MHz channel (the C++ app did not have it either).
- System information beyond the NIT/CMCT/CSCT basics: SMCT/SSCT, ESG, emergency broadcast, encryption (CAS) and
  data services. The NIT/CMCT/CSCT layouts are this port's reading of GY/T 220.2 and were checked only against
  this crate's generator. Captured CMMB IQ was not available.
- The `CMMB_MF` multiplex-frame filter (the remux takes every frame ID) and the LDPC thread-count setting.
- `cmmbtool` (file generation, file reception, SNR sweep). The tests cover the in-memory paths.
- The 8-bit quantisation, IQ imbalance, DC, tone and dropout impairments of the C++ test kit.
- The transmitter identification is generated (Annex A), but the receiver does not identify the transmitter.
