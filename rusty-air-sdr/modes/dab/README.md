<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-dab: DAB / DAB+

Port of the C++ row "DAB / DAB+" (`core/src/dab/`, group "Broadcast Radio"): one mode, id `dab`, input 2.048 MS/s (transmission mode I,
1.536 MHz). No `unsafe`; memory bounded (sample buffer about two frames, 16 CIFs of the selected sub-channel, 8 MOT objects of at most 1 MB);
NaN / Inf / huge input is zeroed; the decodes do not depend on the block size.

| part | what it does | C++ source |
|---|---|---|
| `ofdm` | null symbol from the power, phase reference correlation over +-80 integer carrier offsets (the best three by a cheap measure, then peak / median >= 25) and both spectrum orientations (I / Q swapped), fine carrier offset from the cyclic prefixes (first frame checks the neighbouring integer offsets), timing from the phase reference impulse response every frame (earliest path within 10 dB when the echoes fit the guard), sample clock error tracked and turned out per carrier, common phase error per symbol, differential soft bits scaled by a slow magnitude average (a fade gives weak soft bits) | `dab_rx.cpp` |
| `fec` | frequency interleaver, phase reference, energy dispersal, rate 1/4 K=7 code and its soft Viterbi decoder, FIC / EEP (A and B) / UEP (table 6) puncturing, Fire code, RS(120,110) (`rusty_air_sdr_fec`) | `dab_fec.cpp` |
| `fic` | FIC Viterbi, FIB CRC, ensemble tables: FIG 0/0, 0/1, 0/2, 0/10, 0/17, FIG 1 labels (ensemble, programme and data services), FIG 2 extended labels; parsers from `rusty_air_sdr_dab::fig`, charsets from `rusty_air_sdr_dvbsi::charset` | `dab_rx.cpp` |
| `msc` | time de-interleaver over 16 CIFs (lost frames go in as erasures), depuncturing, Viterbi, energy dispersal; DAB+ starts after 10 CIFs | `SubDec` in `dab_rx.cpp` |
| `audio` | DAB+ superframes (5 logical frames, RS over the interleaved code words, Fire code, access unit table, AU CRC), AAC through `rusty_aac` (AAC-LC with the 960 transform, HE-AAC v1 SBR and v2 PS from the AudioSpecificConfig built from the header); DAB MP2 (48 and 24 kHz, the 24 kHz frames spanning two logical frames) through `symphonia`; 48 kHz stereo out | `dab_audio.cpp` (FFmpeg / faad2 there) |
| `pad` | X-PAD of AUs and MP2 frames (`rusty_air_sdr_dab::pad`), dynamic label segments, data group length indicator, MSC data groups, MOT header mode reassembly (`rusty_air_sdr_dab::mot`), PNG (`png`) and JPEG (`zune-jpeg`) slides | `dab_pad.cpp`, `dab_mot.cpp` |
| `txgen` | test transmitter: ensemble "OnAir Test" with "OnAir DAB+" (96 kbit/s EEP 3-A, AAC-LC 48 kHz stereo, 1 kHz left / 2 kHz right, DLS and a 48x32 PNG slide in the PAD) and "OnAir MP2" (128 kbit/s EEP 3-A, mono 500 Hz tone). AAC encoder: port of the C++ one (long blocks, one scale factor), Huffman code words from `rusty_aac::encode`; MP2: a tone in sub-band 0 (the C++ used FFmpeg) | `dab_gen*.cpp` |

Outputs: `Decode` per ensemble, per service (SId, type, sub-channel, bit rate, protection), per new dynamic label and per slide; audio 48 kHz
stereo; `ImageOut` "slide"; `TextOut` "dls"; `TableOut` "services". Setting `service`: a label or a SId in hex (empty = the first audio service).

## Tests (`cargo test --release -p rusty-air-sdr-mode-dab`: 12 tests and an ignored SNR scan, about 8 s)

Deterministic xorshift Gaussian noise, SNR = signal power over noise power in the 1.536 MHz band:

* clean signal: ensemble, both services, DLS text, the slide pixel for pixel, at least 3 superframes / 18 AUs, 1 kHz left and 2 kHz right
  in the audio (10x over the other tone), the services table;
* the same at 7 dB SNR with a 3.3 kHz carrier offset (threshold found by a scan: everything still decodes at 5 dB, audio fails at 4 dB);
* 15 dB, -37.4 kHz offset and I / Q swapped (mirrored spectrum); 15 dB, +1 kHz and a +40 ppm sample clock (tracked to +-10 ppm);
* MP2 service selected by label: the 500 Hz tone; selection by SId;
* blocks of 4096, 37 and 1 samples give the same decodes and the same amount of audio;
* empty, Gaussian noise, NaN, 1e30, pulsed noise that looks like null symbols: no panic, no decode, then a real signal decodes;
  random bytes into both audio decoders and the PAD decoder; every DAB+ header opens a `rusty_aac` decoder at the right output rate;
* FEC unit tests (tables, punctured Viterbi with errors, the energy dispersal PRBS).

## Not ported

* The coherent soft bits from a channel estimate (`channelSoft`, about 3 dB better than differential detection); max-log / log-MAP
  details; the impulse blanker; the quick re-acquisition near the known offset and the CIF count (FIG 0/0) based gap detection: lost
  frames are counted from the sample distance, a loss of sync searches the full range again.
* The channel centring for ensembles far from the middle of the band; resampling inside the receiver (the engine resamples to 2.048 MS/s).
* TII (transmitter identification) from the null symbols, SFN analysis, the transmitter list.
* FIC analyser (every FIG counted, etisnoop-style text), FIG 0/3, 0/13, 0/14, 0/18, 0/19, 0/27, 0/28, 0/31 (packet mode, user applications,
  announcements, FM links, FIC re-direction), conditional access flags, component labels (FIG 1/4).
* Packet mode data: Journaline, SPI / EPG, packet FEC; DMB video; MOT directory mode; DL Plus tags; station logos.
* Recording (WAV / M4A / MP2), the play-out buffer with concealment and gap filling, volume.
* HE-AAC (SBR, PS) is decoded by `rusty_aac` but not tested against a real stream here: the test transmitter sends AAC-LC only; 32 kHz DAB+
  is not generated either (the 960 band table of 32 kHz is not in the encoder).

## Fixed against the C++

* The superframe check compares the lengths of all five logical frames before joining them; DLS and data group collectors are bounded.
