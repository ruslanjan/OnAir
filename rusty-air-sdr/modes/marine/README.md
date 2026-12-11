<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# rusty-air-sdr-mode-marine: maritime modes

Port of the C++ rows NAVTEX, DSC, Weather fax, Marine VHF, VDES and ATIS (inland waterways) (group "Maritime"),
from core/src/marine, core/src/marinevhf, core/src/vdes and core/src/atis. No `unsafe`; memory bounded (rings, list
caps); NaN / Inf input is zeroed; every receiver gives the same decodes whatever the block size (work is done at
fixed sample counts). Reused by path dependency (read only): the SITOR-B decoder and the 100 Bd FSK front end of
`rusty-air-sdr-mode-cw`, the HDLC / NRZI / AIS message code of `rust/rusty_air_sdr_proto`, `rusty-air-sdr-dsp`.

| id | input | what it does |
|---|---|---|
| `navtex` | 48 kHz | NAVTEX (518 / 490 / 4209.5 kHz): SITOR-B FEC (both polarities, time diversity), messages ZCZC B1B2B3B4 .. NNNN as `Decode` with station, subject, number, errors and text; repeats of a message merged (counted in the message table); positions written in the text ("50-52.3N 001-24.8E" and three other forms) and named sea areas; the first position through `Decode::at`. Running text as `TextOut`. |
| `dsc` | 48 kHz | DSC (M.493): MF/HF 100 Bd FSK and VHF channel 70 1200 Bd AFSK, all call formats (distress, relays, acknowledgements, all ships, group, individual, geographic area, telecommands, frequencies / channels, position and time); check symbol and time diversity; country of the MMSI. `band` = auto (by the tuned frequency) / MF/HF / VHF. |
| `weather_fax` | 48 kHz, USB dial | HF radiofax: start tones (IOC 576 / 288), phasing lines (line start, line rate 60 .. 240 lpm, slant by least squares), the chart line by line (narrow or wide discriminator by SNR, row noise filter), stop tone; a picture joined without phasing is found by its line structure and rolled to its frame. The chart as `ImageOut` (every 2 s while it comes in, and finished), a `Decode` per chart with the station of the dial frequency (28 stations of the C++ directory). Settings: lpm, IOC, slant trim, automatic slant, noise filter, start / stop now. |
| `marine_vhf` | 1.2 MHz | Marine VHF voice: a carrier finder on the 25 kHz raster, one narrow-FM receiver (quieting squelch, 750 us de-emphasis, 30 ms look-ahead) per carrier, up to 24 at once; channel number, name and use from the regional plans (INT, EUR, BAL, USA, CAN; data/marine_vhf_channels.csv); a `Decode` per transmission (channel, length, level), a channel activity table; audio of the channel picked, of the scan (hold and hang), or of the strongest open one; priority watch on 16. |
| `vdes` | 480 kHz | VDES: ASM on 161.950 / 162.000 MHz through the AIS physical layer (GMSK, NRZI, HDLC, CRC-16), AIS-like ASM with `!AIVDM` sentences and position; VDE-TER bursts on 161.8 (and 157.2 MHz when tuned there): bandwidth from the occupied 25 kHz sub-channels, level, SNR, carrier offset, and the modulation class (pi/4-QPSK / 8PSK / 16QAM from the matched-filter symbols). |
| `atis_inland_waterways` | 48 kHz | ATIS: the voice as narrow FM audio; the ten digit identity sent after the voice (DSC code, format 121, 1200 Bd 1300 / 2100 Hz, phase modulated) decoded on seven carrier-offset branches, check symbol required; country and call sign spelled from the digits (or the MMSI form), how long the voice lasted, a station table. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-marine`: 49 tests, about 8 s)

Deterministic noise (SplitMix64); SNRs as stated:

* navtex: three messages at 3 dB SNR in 3 kHz, 900 Hz off, 150 ppm clock; Rayleigh fading (2 paths, 0.5 Hz) at 15 dB;
  repeats merged; header numbers; geo positions and areas.
* dsc: the four demo calls on MF/HF at 8 dB in 3 kHz, 230 Hz off, 100 ppm; on VHF at 12 dB in 12.5 kHz, 1.5 kHz off,
  200 ppm; call building / parsing round trips; garbage bits.
* weather_fax: IOC 576 / 120 lpm chart at 15 dB in 3 kHz, 40 Hz mistuned (mean picture error < 25 of 255, black level
  measured); IOC 288 / 240 lpm at 8 dB with a 150 ppm clock error (slant measured within 60 ppm); joined without tone
  and phasing at 20 dB; settings; the station directory.
* marine_vhf: four transmissions on channels 13, 6, 16 and 72 (15 dB CNR in 12.5 kHz, channel 6 at 9 dB), 1.5 kHz
  off: four calls with the right channels and lengths (+-0.35 s), the use of channel 16; what plays (strongest,
  priority 16, a picked channel); squelch opens on voice at 10 dB and stays shut on noise; the channel plan.
* vdes: six ASM frames and seven VDE-TER bursts at 14 dB in 25 kHz, 1.5 kHz off, 50 ppm clock: every frame and the
  bandwidth and modulation class of every burst; the AIS-like frame's position and NMEA; ASM at 8 dB in 25 kHz
  (2 of 3); the symbol classifier; a GMSK burst round trip.
* atis: the five test identities after voice (phase modulation, 12 dB CNR in 12.5 kHz, 700 Hz off, 200 ppm); flat FM
  without voice 1600 Hz off at 15 dB; the standard's example (9244038075, check symbol 110).
* Every mode: the generator decodes, blocks of 1, 37 and 4096 samples give the same decodes, random / NaN / huge /
  empty input does not panic.

## Fixed from the C++

* ATIS: the second DSC decoder of each branch was built non-inverted as well, so the inverted polarity was never
  read; it is inverted now.
* VDES test signal: the random ASM payloads cleared only three bits of the message type, so a payload could pass
  for an AIS message type 1 .. 7; all six bits are cleared.
* Marine VHF squelch: the thresholds follow the +-6 kHz channel filter used here (noise reads -3 .. -1.5 dB, a voice
  at 10 dB CNR about +2 dB; open at -5 + 0.1 x squelch, keep open 1 dB lower); the C++ figures (-8 / +5 dB) were for
  a wider channel.
* Only DSC calls and ATIS identities that pass the check are reported (the C++ listed failed ones marked); they are
  counted in the status.

## Not ported

* Marine VHF: WAV recording per transmission, the single-tuner scan (the span receiver sees every channel at once),
  more than the 1.2 MHz span (the C++ took up to 8 MHz: the whole band).
* DSC: the parallel MF/HF DSC channels of one capture (`setParallelDsc`), the audio-input path (FM-demodulated sound
  card audio), DSC tracks export (KML / GPX, marine_dsc_geo), the sea distress incident board (marine_incident: joins
  DSC, AIS and NAVTEX), automation events.
* NAVTEX: the "warnings in force" list (marine_navtex_force.h: cancellations, lifetimes), saving messages to files.
* Weather fax: the picture archive (wefax_archive), quarter turns and hand phasing of the view (UI), the broadcast
  schedule lookup by clock (the table is ported; only the station by frequency is used), audio listen.
* ATIS: the ship name table lookup (no ship database in the port); audio is always the gated channel audio.
* VDES: forwarding NMEA over UDP (the sentences are in the decode), save / load of results; VDE-TER content is not
  decoded (as in the C++).

## Wanted outside this crate

* The AIS physical layer (`crates/rusty-air-sdr-modes/src/ais/phy.rs` and the GMSK modulator of `ais/tx.rs`) in a crate of its
  own: this crate cannot depend on `rusty-air-sdr-modes` (it lists this crate), so `src/vdes/gmsk.rs` is a copy.
