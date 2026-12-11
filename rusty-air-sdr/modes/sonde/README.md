<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-sonde

The "Weather & Sondes" modes: radiosondes, time signal stations and Horus high-altitude balloons. Ported from the C++
`core/src/sonde`, `core/src/time` and `core/src/horus`. Each mode has a generator, and the tests check that the receiver
decodes what the generator sends.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## Modes

| id | Input | What it does |
|---|---|---|
| `radiosonde` | 192 kHz | Radiosondes: RS41, RS92, DFM-06/09/17, M10, M20, LMS6-403/1680, iMet-1/4, iMet-54, MRZ-N1, Meisei iMS-100, GTH / CF-06 |
| `time_signals` | 8 kHz | DCF77, MSF, WWVB, JJY 40 / 60 kHz, BPC, WWV / WWVH and HLA: the time and date of each minute frame |
| `horus_balloons` | 12 kHz | Horus Binary v1 / v2 (4FSK, 100 baud) and UKHAS RTTY (50 / 100 / 300 baud, 7 or 8 bits) |

### `radiosonde`

- **Search:** a 256-point FFT, averaged over 32 frames every 0.5 s, finds the strongest carrier within about ±80 kHz. The
  carrier must stand clear of the median noise floor. One channel follows it, with AFC.
- **Symbols:** one symbol chain per type:
  - timing recovery on the smoothed discriminator;
  - tone-energy decisions at ±deviation for the 4800 / 2500 baud (2400 Hz) and 9600 baud (4800 Hz) types, which the `tones`
    setting can turn off;
  - a midpoint slicer for MRZ, iMet-54 and GTH;
  - AFSK 1200 / 2200 Hz for iMet.
  
  With `type` set to auto, every decoder listens. The first one that frames locks the channel.
- **Frames:** every type checks its own code and drops a frame that fails it:
  - RS41: Reed-Solomon (24 errors), CRC per block, calibration subframes;
  - RS92: RS and CRC;
  - DFM: Hamming (8,4) and the configuration frames;
  - M10 / M20: checksum;
  - LMS6: CRC (XMODEM);
  - iMet: UART frames with CRC;
  - iMet-54: soft-decision chase decoding with CRC;
  - MRZ: CRC;
  - Meisei: BCH;
  - GTH: checksum.
- **Data:** each fix gives the serial, GPS position (`Decode::at`), altitude, velocity, satellites, time, temperature,
  humidity, pressure, battery and burst-kill timer, as far as the type sends them.
  - MRZ-N1: when the T word is empty, the temperature comes from the calibrated ADC reading.
  - RS41: temperature and humidity come from the calibration subframes.
- **Table:** `sondes` has one row per serial: last position, max altitude, ascent rate (m/s), speed, heading, weather data,
  frames good and bad, when last heard, and frequency.

### `time_signals`

- **Carrier:** a 1 s FFT finds the carrier within ±500 Hz. A mixer brings it to 0 Hz, and a phase difference then tracks it.
- **Envelopes:** a 20 ms box filter gives the carrier envelope at 1 kHz. For WWV and HLA it gives the 100 Hz subcarrier of the
  AM audio instead. That audio is demodulated coherently against the carrier phase, and the subcarrier is read in phase with a
  running reference, so noise does not raise the low level.
- **Seconds:** a 1000-bin profile of the second gives the phase of the seconds and the high and low levels. The edge used is
  the carrier drop, JJY's rise, or the start of the subcarrier pulse. A small loop follows clock drift.
- **Symbols:** each second is read to a symbol from the levels in its tenths:
  - DCF77: 100 / 200 ms, none in second 59;
  - MSF: bits A and B, and the 500 ms marker;
  - WWVB: 200 / 500 / 800 ms;
  - JJY: high for 800 / 500 / 200 ms;
  - BPC: 100–400 ms, two bits a second;
  - WWV / HLA: pulse widths.
- **Frames:** the last 60 symbols (20 for BPC) are tried as a frame every second. Every fixed bit, marker, parity, BCD digit,
  date and weekday must check before the frame is taken.
- **Output:** one decode per new minute (per frame for BPC), with:
  - UTC and local time;
  - day of year and weekday;
  - summer time, and the WWVB / WWV DST code;
  - announced summer-time change and leap second;
  - DUT1 and the DCF77 call bit;
  - the symbols and the SNR.
  
  The decode is placed at the transmitter site. The status line shows the running UTC time once a frame has decoded.
- **Station:** the `station` setting picks the station, or picks it from the tuned frequency (at 60 kHz, MSF).

### `horus_balloons`

- **Tones:** every half second, an averaged spectrum (Hann, 50 % overlap, about 3 s memory, smoothed over 90 Hz) gives two
  things:
  - the four 4FSK tones, as four peaks evenly spaced;
  - the RTTY pair, as the two strongest peaks within 1.3 kHz.
- **4FSK:** four sliding correlators, one symbol long. The symbol clock sits where the strongest tone stands out most.
- **Binary deframer:** it watches four bit mappings (a mirrored spectrum and the bit order) for the preamble byte and unique
  word `0x1B2424`, allowing 3 bit errors. It then decodes layer 2: descramble, de-interleave, Golay (23,12) with up to 3
  corrections per word, and the CRC16 of the v1 / v2 packet.
- **RTTY:** two-tone correlators and asynchronous framers for 50 / 100 / 300 baud, 7 or 8 data bits and both polarities. A
  sentence is taken only when its `$$...*CRC` checks.
- **Packets:**
  - v2 packets with ID 256 (`4FSKTEST-V2`) get the RS41ng custom fields: ascent rate, external temperature, humidity and
    pressure. Other IDs show the custom bytes as hex.
  - The `ids` setting takes a payload ID list ("id, callsign" lines).
- **Output:** each packet gives a decode with position (`Decode::at`), altitude, speed, satellites, temperature, battery,
  Golay corrections and SNR in 3 kHz. The `payloads` table keeps the last position, max altitude and ascent rate of each
  callsign. Repeats are dropped.

## Tests

`cargo test --release -p rusty-air-sdr-mode-sonde` runs 30 tests in about 4 s. The generators use a deterministic xorshift / Box-Muller
noise.

**Radiosonde.** SNR is in 10 kHz.

- **Clean signals:** all 11 types decode through the radio path.
- **In noise:**
  - RS41 at 12 dB: at least 5 frames in 8 s. At 8 dB: at least 6 frames in 10 s, with an ascent rate of 5.0 m/s in the table
    and the temperature present.
  - DFM at 12 dB: at least 3 frames in 10 s.
  - M10 at 15 dB: at least 5 frames in 8 s.
- **Offset and clock:** these cases are also run at +25 kHz offset and with a +300 ppm clock.
- **MRZ:** with an empty T word through the radio, the temperature comes from the ADC.
- **Block sizes:** blocks of 4096, 37 and 1 give the same decodes (M10 at 25 dB).
- **Junk:** random, NaN, infinite and empty input do not panic.
- **Round trips:** frames survive with errors for every type.

**Time signals.** SNR is carrier to noise in 1 kHz. Each case runs 140 s from 12:34:50 UTC.

- **Every station:** clean, and in noise (LF stations at 0 dB, WWV and HLA at 8 dB). Each gives exactly the two expected
  minutes; BPC gives at least 5 frames.
- **Offset and clock:** DCF77, WWVB and WWV each run 4 cases (+140 Hz, -75 Hz, +300 ppm, -250 ppm) and give 2 minutes each.
- **Block sizes:** blocks of 4096, 37 and 1 give the same minute (MSF at 20 dB).
- **Junk:** random input and NaN do not panic, and the station follows the tuning.
- **Frames:** encode and decode round trips for every station across years, a DST change and a leap year.
- **Sensitivity sweep** (`sweep`, ignored; 3 seeds × 2 minutes):
  - LF stations decode every minute down to -3 dB.
  - WWV and HLA decode every minute at 6 dB and stop working near 3 dB.

**Horus.** SNR is in 3 kHz.

- **Clean signals:** v2, v1, v2 mirrored, RTTY 100 baud 7N2, 50 baud 7N2 and 300 baud 8N2 each give at least 3 packets. The
  table ascent rate is 5.0 ± 0.6 m/s, and the RS41ng fields are checked.
- **In noise:**
  - v2 at -4 dB.
  - v2 at -2 dB with +2.3 kHz and +500 ppm.
  - v1 at -2 dB with -1.7 kHz and -500 ppm.
  - RTTY at 2 dB with +1.1 kHz and +300 ppm.
- **Block sizes:** blocks of 4096, 37 and 1 give the same packets.
- **Junk:** random input, NaN and a bare carrier do not panic.
- **Layer 2:** CRC, Golay and the frame round trip with 3 bit errors.
- **Sensitivity sweep** (`sweep`, ignored):
  - Binary v2 gets every packet after the first down to -6 dB.
  - RTTY 100 baud gets every packet at 0 dB and some at -2 dB.

## Not ported

- **Radiosonde:**
  - More than one sonde at a time. The C++ ran up to 8 channels, and this port follows the strongest carrier.
  - SondeHub upload, landing prediction, KML export, chase / car mode, launch site list and NMEA output.
  - RS92 position. It needs the GPS ephemeris, so RS92 frames give the serial and frame count only.
  - Audio.
- **Time signals:**
  - CHU (FSK time code), BPM, BPM coded and RWM.
  - RBU: the C++ app has no RBU either.
  - The DCF77 phase-modulated (PN) time code and the WWVB phase-modulated time code (`dcf77_phase.cpp`, `wwvb_phase.cpp`).
  - Comparing the computer clock and NTP against the station (`time_ntp.cpp`), propagation delay from a receiver location,
    the "Listen" audio, and the frame log file.
  - WWVH is decoded as WWV: the receiver does not tell WWV and WWVH apart by the tick tone, and the map shows WWV.
- **Horus:**
  - Horus Binary v3 (ASN.1 UPER packets, `horus_v3.cpp`).
  - Several balloons at once (the C++ wide-span detector and extra channels).
  - The editable custom-field JSON table. Only the built-in RS41ng format for 4FSKTEST-V2 is applied.
  - The results file, and the decoding of saved packets.

## C++ bugs fixed

- **LMS6:** the C++ shows the GPS time as a 1970 date. This port shows it as the time of day, corrected for the 18 s GPS-UTC
  offset.
- **iMet-54:** the C++ compared the whole CRC word, but the upper bits differ between units. This port compares the low 16
  bits.
