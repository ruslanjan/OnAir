# rusty-air-sdr-mode-hdr

Port of `core/src/hdr`, `core/src/cdr` and `core/src/cquam`: HD Radio, CDR and AM stereo. GPL-3.0-or-later. The HD Radio files
adapt code from [nrsc5](https://github.com/theori-io/nrsc5) (GPL-3.0, Theori, Clayton Smith and contributors); their headers say so
(see `THIRD_PARTY.md` and `REUSE.toml` at the top of the repository).

| C++ row | id | input rate |
|---|---|---|
| HD Radio | `hd_radio` | 744187.5 Hz |
| CDR | `cdr` | 816 kHz |
| AM stereo (C-QUAM) | `cquam` | see `src/cquam.rs` |

## HD Radio (`src/hd`)

NRSC-5 receiver for hybrid and all-digital FM (MP1, MP3: primary and extended partitions) and AM (MA1 hybrid, MA3 all-digital).

* **Layer 1** (`phy.rs`, `fec.rs`): band search (FM or AM, decided by itself), cyclic prefix acquisition, reference sub-carrier
  sync, integer offset, block sync, channel estimate, mirrored (conjugated) spectrum detection, AM sample clock tracking
  (Catmull-Rom interpolator); deinterleavers, Viterbi of the punctured codes, PIDS CRC-12.
* **Layer 2** (`l2.rs`): transfer frames found by the PCI code words, audio PDU headers (RS), audio frames counted per programme,
  HDLC / AAS packets, PSD (ID3: title, artist, album), SIG (services and components), LOT files (station logos, album art; PNG and
  JPEG are decoded to images), CCC / BBM fixed data, SIS (call sign, short and long name, slogan, message, location, facility id,
  emergency alerts).
* **Receiver** (`rx.rs`): fixed 7442-sample pieces, so the caller's block size does not matter. Decodes: the station (call sign,
  names, position through `Decode::at`), slogan, message, `HDn: title / artist`, received files (with an image keyed
  `hdr_lot_<port>_<lot>`), emergency alerts. Tables of statistics, programmes, data services and files; a constellation image; a log
  on the `log` text channel; the **analog** host as mono audio at 48 kHz (setting `analog`).
* **Generator** (`txgen.rs`): MP1, MP3, MA1, MA3 with a test station (SIS, PSD, SIG, a PNG logo by LOT), noise, a carrier
  offset, the analog host level, an optional emergency alert.

## CDR (`src/cdr`)

China Digital Radio, GY/T 268.1-2013 (physical layer) and GY/T 268.2-2013 (multiplex).

* **Physical layer** (`phy.rs`, `ldpc.rs`): transmission modes 1, 2 and 3; spectrum modes 1, 2 (all-digital) and 9, 10, 22, 23
  (beside an analog FM programme); beacon, scattered pilots, system information (CRC-6, 1/4 convolutional code), sub-frame
  allocations 1 to 3, QPSK / 16-QAM / 64-QAM, the service description channel (convolutional code, PRBS), the service data (LDPC
  rates 1/4, 1/3, 1/2, 3/4, layered min-sum decoder; the encoder inverts the parity part in the circulant ring).
* **Multiplex** (`mux.rs`): control frames with the SMCT and NIT tables, service multiplex frames and sub-frames (audio units,
  stream descriptions, data units), CRC-8 and CRC-32.
* **Receiver** (`rx.rs`): beacon search by autocorrelation in the inner and outer bands, spectrum mode and whole carrier offset
  from the sync sequence, timing from its phase slope; beacon tracking of timing (with step following) and carrier; the mirrored
  spectrum is tried when nothing fits. Decodes: the network (name, country, frequencies), one per service (audio streams with
  sample rate, channels, bit rate, language; data types) and the text of data units of type 160. Tables `cdr_services` and
  `cdr_signal`. In the hybrid spectrum modes the analog FM programme is the audio (setting `analog`). Fixed 8160-sample pieces.
* **Generator** (`txgen.rs`): any transmission mode, spectrum mode, constellation, LDPC rate and allocation; two audio services
  (filler units, not DRA+), a text service, the analog FM host in the hybrid modes, noise and a carrier offset.

## AM stereo, C-QUAM (`src/cquam.rs`)

C-QUAM receiver: carrier recovery, the 25 Hz pilot detected, L and R from the envelope and the phase, stereo / mono indicator and
decode, stereo audio at 48 kHz; plain AM plays as mono. Generator with stereo or mono programme, noise, offset and fading.

## Tests

`cargo test --release -p rusty-air-sdr-mode-hdr`: 36 tests, about 55 s wall time (most of it HD Radio AM, which needs 15 s of signal).
SNR is in the bandwidth of the digital carriers.

| Test | Signal | Result |
|---|---|---|
| HD `fm_mp1_decodes_everything` | MP1, 10 dB, +1234 Hz | station, position, PSD, logo, slogan, message |
| HD `fm_mp3_extended_partitions` | MP3, 10 dB, -3 kHz | as above, P3 packets |
| HD `am_ma1_decodes_everything` | MA1, 15 dB, +40 Hz | all decodes in 15 s |
| HD `am_ma3_all_digital` | MA3, 16 dB, -25 Hz | all decodes |
| HD `fm_low_snr_threshold` / `am_low_snr_threshold` | FM 3 dB / AM 11 dB | station decoded (thresholds about 2 to 3 dB FM, 11 dB AM) |
| HD `clock_offset_fm` / `clock_offset_am` | +40 ppm 12 dB / -30 ppm 20 dB | all decodes; AM clock tracked |
| HD `mirrored_am_spectrum`, `emergency_alert` | | decoded |
| CDR `qpsk_rate_3_4_decodes_everything` | mode 1 / spectrum 1, QPSK 3/4, 7 dB, +1234 Hz | network, 3 services, text, no bad code words |
| CDR `rate_1_4_at_1_db` | QPSK 1/4, 1 dB, -800 Hz | all decodes |
| CDR `below_threshold_gives_nothing_wrong` | QPSK 3/4, 3 dB | no multiplex frame, nothing false |
| CDR `transmission_modes_2_and_3` | 12 dB, -5 kHz / +700 Hz | all decodes |
| CDR `hybrid_modes_beside_an_fm_programme` | spectrum 9, 10, 22, 23 with the FM host, 15 dB | all decodes and the analog audio |
| CDR `qam_and_allocations` | 16-QAM 1/2 15 dB, 64-QAM 3/4 22 dB, allocations 2 and 3 | all decodes |
| CDR `clock_offsets` | +40 and -60 ppm, 12 dB | all decodes, drift measured within 5 ppm |
| CDR `mirrored_spectrum` | spectrum 10, conjugated | all decodes |
| C-QUAM | 25 dB with +120 Hz; 12 dB with fading; plain AM; noise only | stereo found and separated; mono; nothing |
| all modes | blocks of 1, 37 and 4096 samples | the same decodes |
| all modes | empty, NaN, infinite, huge, random input; settings; reset | no panic |

Measured CDR thresholds (spectrum mode 1): QPSK 3/4 about 5.5 dB, QPSK 1/4 about 0 dB (acquisition fails below that within the
6 s tested). The carrier offset pull-in is +-24 beacon carriers (about +-19 kHz in mode 1), as in the C++.

## Fixes over the C++

* HD Radio LOT reassembly memory is capped (about 1 MB in all plus 4 KB per file); the C++ had no cap.
* HD Radio generator: an emergency alert in the SIS can be sent (the C++ generator had none), so the alert decode is tested.
* HD Radio station decode waits until the name, long name and location are in (or 30 s after the call sign), so one station gives
  one decode; slogan and message are their own decodes.
* CDR receiver: the input buffer is hard-bounded to 2 s and the service list to 64 entries.

## Not ported

* **HDC audio codec** (HD Radio digital sound): not decoded. Audio frames are found, checked and counted per programme; the
  sound is the analog host. Also not ported: the C++ HDC playback path (`hdr_audio`, `hdr_hdc`) and the station span finder
  `hdr_find` (the receiver searches the band by itself instead).
* **FM stereo of the HD Radio analog host**: the analog audio is mono.
* **DRA+ (CDR sound)**: the C++ only loads it as an external plugin at run time, with no implementation in the tree, so it is not
  ported (the units are counted and their streams described). `modes/cmmb` DRA is not reused.
* CDR: hierarchical modulation and unequal protection of the service data (reported in the `cdr_signal` table, not decoded, as
  in the C++); multi-frequency cooperation is shown but not followed; the ESG and emergency broadcasting payloads are not parsed.
* The plots of the C++ screens (CDR constellation and channel plots, HD Radio spectrum overlay); HD Radio has a constellation
  image.
