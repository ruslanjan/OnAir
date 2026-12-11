<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-sarsat

Rescue and tracking beacons, data collection platforms and the W1A voiceband modes. All of them are receive only. Each mode has a
test signal generator with made-up beacons, platforms and stations.

| Mode | id | Rate | Port of |
|---|---|---|---|
| COSPAS-SARSAT 406 MHz | `cospas_sarsat_406_mhz` | 153.6 kHz | `core/src/sarsat` |
| Argos | `argos` | 128 kHz | `core/src/argos` |
| GOES DCS | `goes_dcs` | 480 kHz | `core/src/goesdcs` (goesdcs_*) |
| Meteosat HRDCP | `meteosat_hrdcp` | 240 kHz | `core/src/goesdcs` (hrdcp_*) |
| ELT 121.5 MHz | `elt_121_5_mhz` | 12 kHz | `core/src/w1a/w1a_elt.cpp` |
| Voice inversion scrambler | `voice_inversion_scrambler` | 12 kHz | `core/src/w1a/w1a_voice.cpp` |
| HF packet 300 Bd | `hf_packet_300_bd` | 12 kHz | `core/src/w1a/w1a_dsp.cpp` |

## What each mode does

* **COSPAS-SARSAT 406 MHz.** Bursts are found anywhere in the band with 4096-point spectra, plus a slower 4-block search for weak
  bursts. First-generation beacons have 400 bit/s Manchester ±1.1 rad. They are demodulated against the residual carrier (coherent or
  differential), with Chase soft decoding (7 least reliable bits) of both BCH codes. Repeats of a beacon are combined, and a weak
  decode must be confirmed by its repeat. Decoded: the 15-hex ID, protocol, country (MID table), MMSI, serial or aircraft address,
  position through `Decode::at`, homing flag and ELT-DT fields. Second-generation beacons are DSSS O-QPSK at 38.4 kchip/s. They are
  found with a differential matched filter (262144-point FFT), and their BCH(250,202) is decoded with Berlekamp-Massey. Outputs the
  `sarsat_beacons` table.
* **Argos.** The link is chosen from the dial (downlink above 430 MHz) or with the `link` setting.
  * Uplink: PTT-A2 burst finder (strong line, or a weak line in 3 blocks in a row), the A2 demodulator, and the platform ID, length
    field and data. The `argos_platforms` table holds each platform's burst frequencies and its Doppler drift (Hz/min). Bursts of
    other modulations are counted, not decoded.
  * Downlink: carrier acquisition on the squared signal, a squaring loop through the Doppler, 400 bit/s Manchester bits, and HDLC
    frames read three ways (NRZ, inverted, NRZI) with the FCS checked.
* **GOES DCS.** Carrier lines in the whole 480 kHz band are followed in up to 8 slots. Each slot has a CIC down to 9.6 kHz, a
  decision-directed carrier loop, and 5 bit rate/coding hypotheses × 8 bit phases searching for the alternating preamble and the
  15-bit sync. The BCH(31,21) address with up to 2 bits corrected chooses the winner. Then come the characters with odd parity up to
  EOT, shown as ASCII "label value" fields or pseudo-binary groups. The GOES or Meteosat channel number comes from the dial. Outputs
  the `dcs_platforms` table.
* **Meteosat HRDCP.** Carrier lines are followed in up to 6 slots. The carrier frequency is taken from the 2 s carrier, followed by
  an RRC matched filter and a preamble+marker correlation in 6 pieces. Then come O-QPSK with carrier and Gardner loops, soft
  Viterbi K=7, RS(255,223) interleave 3 in the dual basis with the randomiser, and CRC-32. A message is output only with every frame
  decoded and the CRC good. Shown: address, sequence, type, health bits, compression and data (ASCII, pseudo-binary or hex). Outputs
  the `hrdcp_platforms` table.
* **ELT 121.5 MHz.** Envelope, then a 65-bin tone search every 10 ms and downward sweep runs. One decode is made once three regular
  sweep periods confirm it, giving sweep rate, range and AM depth. This is detection only: the signal carries no data.
* **Voice inversion scrambler.** NFM discriminator, then the long-term spectrum of the voiced frames, fitted to the long-term average
  speech spectrum as heard and flipped about fc = 2.7 to 3.7 kHz. One decode is made when inverted speech is found. Descrambled audio
  goes out at 48 kHz. The `carrier_hz` setting forces the carrier.
* **HF packet 300 Bd.** The crate's own AFSK receiver: a mixer to 1700 Hz, a low-pass, an FM discriminator, a mark/space level
  tracker that follows tuning errors (reported as `tone_offset_hz`), and integrate-and-dump with a bit clock loop. These feed the
  `rusty_air_sdr_ax25` HDLC receiver (NRZI, FCS) and frame parser. One decode is made per frame with a good FCS, as from>to,path:info.

## Tests (`cargo test --release -p rusty-air-sdr-mode-sarsat`)

The suite has 30 tests and takes about 3 s of test time in release, about 17 s with the build. Every mode has a generator → noise →
receiver test with a deterministic PRNG, a frequency offset and a clock rate offset case, random/NaN/±1e30/empty input that must
give no decode, and block sizes 1, 37 and 4096 that must give the same decodes. The last check is on 37 and 4096 only for the
Argos downlink and the inversion scrambler.

Measured sensitivity (ignored `*_sweep` tests):

| Mode | Works at | Test uses |
|---|---|---|
| SARSAT first generation, single burst | 0 dB C/N in 2.4 kHz (14/15), 15/15 from 2 dB | 12 dB, −7 kHz, +0.6 % bit rate |
| SARSAT first generation, repeats combined | −5 dB | −5 dB, 3 s repeat period |
| SARSAT second generation | 10 dB (6/6), 8 dB 5/6, 6 dB 3/6 (the detector limits it; the demodulator alone works at 0 dB) | 15 dB |
| Argos uplink | 5 dB C/N in 2.4 kHz with no wrong IDs (3 dB gives bit errors) | 10 dB, −2.5 kHz, +0.5 % bit rate; 5 dB weak test |
| Argos downlink | 6 dB with no Doppler; 12 dB with 3 kHz Doppler moving 50 Hz/s | 12 dB with Doppler; 9 dB BPSK/NRZI |
| GOES DCS | 100 and 300 bit/s from 14–17 dB, 1200 bit/s from 23 dB (carrier/noise in 100 Hz, the C++ definition) | 25 dB; 23 dB with +150 Hz, 200 ppm, NRZ |
| Meteosat HRDCP | Eb/N0 2 dB (4/4); 1 dB fails | 4 dB; 5 dB with +250 Hz, 0.5 Hz/s drift, 100 ppm |
| ELT | 8 dB in 3 kHz (5/5), 6 dB 4/5 | 10 dB, +40 Hz, 300 ppm |
| Voice inversion | 10 dB in 3 kHz | 20 dB, +150 Hz; 25 dB at fc 3300 Hz |
| HF packet 300 Bd | 8 dB in 3 kHz (20/20 frames), 6 dB 19/20 | 12 dB, +40 / −60 Hz, ±500 ppm |

## C++ bugs fixed here

* SARSAT: a weak burst was lost when one noisy block made the finder active with fewer than 4 detections. The 4-block weak search
  now also runs then.
* Argos uplink: a burst cut short by the power gate had its last bits padded with zeros. The demodulator now reads them past the
  gate. The burst is also taken from 128 ms (not 64 ms) before its first detection, so a burst caught during warm-up still has its
  whole carrier.
* Argos downlink:
  * The acquisition used the average line of 0.5 s, so the squaring loop did not pull in once the Doppler moved by more than about
    20 Hz/s. The rate is now taken from the two halves and the frequency carried forward to now.
  * The lock threshold was lowered from 40× to 20× the median.
  * The loss-of-lock coherence was lowered from 0.15 to 0.06. The old value dropped the lock below about 10 dB.
* GOES DCS: a track half a bit off reads a Manchester stream's runs right, can pass the BCH check, and then slipped a bit into the
  report (1200 bit/s reports came out cut or garbled). The winner is now chosen among candidates within 70 % of the strongest address
  metric. Candidates also keep up to 31+12·31+64 bits while slower hypotheses collect their addresses (31+64 in the C++).
* Voice inversion: a dead stretch (no input or a steady carrier) lowered the noise floor. FM noise after it then fitted inverted
  speech and gave a false detection. Dead frames now count as quiet but leave the floor alone.

## Not ported

* SARSAT:
  * the wide-search bank of finders;
  * burst WAV export;
  * wall-clock CPU accounting, replaced by a deterministic per-search charge.
* Argos:
  * the downlink's comparison with a predicted Doppler curve (needs satellite elements);
  * PTT-A3, ZE and Argos-4 decoding (not public in the C++ either);
  * the A2 24-bit sync is shown, not checked (not public), and A2 has no CRC, so a bit error in a weak burst gives wrong data or a
    wrong ID. Uplink output is therefore not error-checked; below about 5 dB wrong IDs appear.
* GOES DCS / HRDCP:
  * the CSV log file;
  * the platform name table (`dcs_names.h`, a CSV of station names);
  * the band waterfall / spectrum telemetry;
  * Himawari channel numbers (no plan in the C++ either);
  * UTC times of reports (the engine stamps decodes);
  * the front-end CIC, not needed at the mode's rate.
* W1A:
  * the WAV file writer of the descrambled audio (the audio goes to the engine instead);
  * the 24 kHz → 12 kHz front (the engine delivers 12 kHz);
  * split-band and rolling-code scramblers (not in the C++ either);
  * the C++ packet decoder's AFSK receiver from the APRS code, replaced by the crate's own.
* The GOES DCS 1200 bit/s sensitivity (about 23 dB in 100 Hz) is as poor as the C++. The SGB detector (6–8 dB) is a faithful port
  and has not been improved.

## Notes

`src/goesdcs/ccsds.rs` is a trimmed copy of `modes/wxsat/src/ccsds.rs` (randomiser, RS dual basis, K=7 encoder and soft Viterbi),
because one mode crate should not depend on another. A shared CCSDS crate would remove the copy.
