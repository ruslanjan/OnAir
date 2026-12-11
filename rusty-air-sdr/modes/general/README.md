# rusty-air-sdr-mode-general

Amateur voice and packet modes, ported from the C++ app (`core/src/general`, `core/src/m17`, `core/src/dstar`, `core/src/fusion`,
`core/src/cats`). Each mode has a receiver and a test-signal generator; the tests run the generator, with white noise at a stated
SNR (deterministic PRNG), through the receiver.

| C++ row | id | rate | what it does |
|---|---|---|---|
| Simplex FM | `simplex_fm` | 48 kHz | The general receiver as the Simplex FM entry opens it: narrow FM, 12.5 / 25 kHz filter, 3 kHz speech low-pass, DC block, optional 750 us de-emphasis, squelch (automatic: channel power against the noise beside the channel, opens 6 dB over it, closes under 4 dB, 150 ms hang; or a fixed dBFS level), the CTCSS sub-tone read (50 tones) and an optional tone gate. Audio out; one decode per transmission (length, sub-tone, peak SNR). |
| M17 | `m17` | 48 kHz | 4FSK, RRC; LSF, stream, packet and BERT frames (Golay LICH, K=5 punctured code, QPP interleaver, randomizer); the LSF rebuilt from the LICH (late entry); META text blocks, GNSS (position on the map), extended callsigns; SMS packets with CRC; encryption type shown; **Codec 2 voice (3200 and 1600) decoded** with the pure-Rust `codec2` crate, played at 48 kHz; a channel access number filter for the voice. One decode per transmission / packet. |
| D-STAR | `d_star` | 48 kHz | GMSK; the header by bit sync + frame sync (FEC and CRC from `rust/rusty_air_sdr_dstar`), a damaged header repaired from callsigns heard on the channel (unique, at most 2 characters per field, never invented); late entry by two data syncs 420 ms apart; slow data: text message, GPS NMEA / D-PRS lines (position, altitude, speed, D-PRS call and comment), the header resent, squelch code, other block types as hex; end pattern. Voice frames counted (AMBE not decoded). One decode per call. |
| Yaesu Fusion | `yaesu_fusion` | 48 kHz | C4FM; frame sync either polarity, soft FICH and DCH decoding (Golay, K=5 Viterbi, CRC, PN9); CSD1..3 callsigns of V/D mode 1, V/D mode 2, data FR and voice FR; call mode, routing, squelch code; slow data text and the GPS block (YSFGateway layout, radio model). Voice sub-frames counted (AMBE+2 not decoded). One decode per transmission. |
| CATS | `cats` | 76.8 kHz | 2-FSK 9600 bd; the last 1.5 s searched every 0.5 s, hard decision first, then soft LDPC (TC128 .. TM8192, normalized min-sum); identification, time, GPS (position, altitude, speed, heading), comment whiskers. One decode per packet. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-general`, about 13 s)

SNR is carrier power over noise in the bandwidth named (Simplex FM 12.5 kHz, M17 9 kHz, D-STAR 6.25 kHz, Fusion 12.5 kHz, CATS 9.6 kHz).

* Simplex FM: two 3 s transmissions with CTCSS 88.5 Hz found, each once, with their length, at 30 and 12 dB; 1.5 kHz offset; tone gate
  shuts with the wrong tone; the demodulated 1 kHz tone level; silence while the squelch is shut.
* M17: the whole schedule (voice stream with text, SMS packet, voice + data stream with GNSS, AES stream) at 30 and 8 dB (fails at
  5 dB); +600 Hz, -300 Hz with +100 ppm clock, -100 ppm; inverted spectrum; Codec 2 audio produced; random frames into Codec 2.
* D-STAR: two calls (header, text, RMC + GGA; D-PRS, squelch code, header resent) at 30 and 12 dB with every field; header and
  voice at 9 dB (the slow data has no error coding: text and GPS need about 11 dB; text characters are voted over the repeats);
  +500 Hz, -400 Hz with +100 ppm, -100 ppm; inverted spectrum; header repair; late entry.
* Fusion: V/D mode 1 (with GPS block and remarks), V/D mode 2 (squelch code), voice FR at 30 and 10 dB with exact voice sub-frame
  counts (fails at 7 dB); +800 Hz, -500 Hz with +100 ppm, -100 ppm; inverted spectrum.
* CATS: six packets (balloon with position; a long comment through a TM2048 chunk), each once, at 30 and 11 dB (losses from
  9 dB); +1.5 kHz, -1 kHz with +100 ppm.
* Every mode: blocks of 1, 37 and 4096 samples give the same decodes; empty, NaN / infinite and random input never panic or decode.

## Changes from the C++ app (bugs fixed, behaviour changed)

* One receiver per input rate: the C++ front ends (mixer, CIC, polyphase resampler, two mirrored paths for an inverted spectrum)
  are replaced by the engine's resampler and a polarity found from the sync fit (inverted spectra decode, tested).
* Simplex FM: the noise reference uses the quieter side of the channel (an adjacent station on one side does not hold the squelch
  open); transmission length taken from the last block that wanted the squelch open (not including the hang).
* M17: the polarity is forgotten at the end of each transmission (the C++ path kept it for ever and relied on the mirrored path).
* D-STAR: text message characters voted over the repeated blocks (the C++ took the last copy, so one bit error showed).
* CATS: a channel filter before the discriminator (the C++ had none); packets de-duplicated by their position in the stream, so an
  identical packet sent again within 1.6 s is no longer dropped; hard decoding tried even when the sync word had 1 - 2 bit errors.

## Not ported

* Simplex FM: the rest of the general receiver (WFM, AM, SSB, CW modes, PLL FM detector, noise blanker, audio EQ and notch,
  recording to WAV, VFO A/B, scanning, band and channel presets of the IARU region, DCS codes in the tone gate). The C++ row is only
  the narrow FM entry; those belong to other rows.
* M17: the BERT bit-error count against the PRBS (frames are counted), the voice monitor / call list and audio tap, save / load of
  the result lists, the transmission log and message / position tables (decodes carry the same fields).
* D-STAR: AMBE voice (out of scope; frames counted), the MeanAfc frequency capture (offsets up to about +-1.5 kHz are handled by the
  level fit), the voice tap, result lists save / load.
* Fusion: voice (AMBE+2 / IMBE; out of scope; sub-frames counted), the spectral AFC and the narrow filter that follows it, speech
  codec plug-ins, the wide-band multi-carrier bank.
* CATS: FELiNET upload of the raw packets, the one-second level history graph, the event list (decodes carry it).
* All: the C++ screens (tables of calls, messages, positions): the generic decodes, status and positions carry the data.

## Third-party notices

* `src/cats/tables.rs`: LDPC generator matrices from libCATS (Cam K. VE3KCN, BSD-2-Clause), from labrador-ldpc (Adam Greig).
* `src/cats/ldpc.rs`: parity-check prototypes from labrador-ldpc (Adam Greig, MIT). Both notices are kept in the file headers.
* `codec2` crate (crates.io, pure Rust, LGPL-2.1-only AND MIT) for M17 voice, as the fldigi crate uses it.
* Fusion GPS block layout: as in Jonathan Naylor's YSFGateway (facts of the format; no code taken).

Licence: GPL-3.0-or-later. Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
