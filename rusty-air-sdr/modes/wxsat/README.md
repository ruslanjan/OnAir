# rusty-air-sdr-mode-wxsat

Weather satellite modes, ported from the C++ `core/src/wxsat`, `core/src/meteor`, `core/src/goes`
(and the parts of `core/src/ccsds`, `core/src/elektro/elektro_ggak.cpp` they use). Formats and
parameters of the wxsat links follow SatDump (GPL-3.0, Aang23 and contributors), as the C++ does.

## Modes

| id | what | input rate | output |
|---|---|---|---|
| `noaa_apt` | NOAA APT, FM, 2400 Hz AM sub-carrier | 128 k | picture (full, A, B), partial while receiving |
| `noaa_dsb` | NOAA DSB (TIP, HIRS) | 128 k | HIRS picture per channel / colour |
| `elektro_l_rdas`, `arktika_m_rdas` | MSU-GS discs, BPSK 30.72 M, NRZ-M | 45 M | IR (2:1) and visible (4:1) pictures |
| `arktika_m_ggak` | GGAK space weather, BPSK 5 k, CRC-16 frames (experimental in the C++ too) | 48 k | one decode per CRC-good frame |
| `noaa_hrpt` | NOAA HRPT, PM Manchester | 4 M | AVHRR / HIRS pictures, channel and false colour views |
| `noaa_gac` | NOAA GAC tape dump | 8 M | AVHRR GAC / HIRS pictures |
| `meteor_hrpt` | Meteor HRPT (MSU-MR), PM Manchester | 4 M | MSU-MR pictures |
| `aws_l_band` | AWS, QPSK, CCSDS (Viterbi, RS dual) | 6 M | MWR pictures |
| `msg_raw_data` | Meteosat SEVIRI raw, QPSK, CCSDS | 6 M | SEVIRI disc (2:1, HRV 3:1), decode per disc |
| `meteor_m_lrpt` | Meteor-M LRPT: OQPSK 72k (NRZ-M), QPSK 72k, OQPSK 80k interleaved, automatic | 288 k | MSU-MR channels, composites 123 / 125 / 124, vegetation, AVHRR 221 |
| `goes_hrit` | GOES-R HRIT, BPSK 927 k, G2 / NRZ-M / RS basis found out | 2.4 M | Rice and plain images (segments put together), relayed JPEG pictures, admin / EMWIN text (ZIP stored or deflated), one decode per product |
| `himawaricast`, `geonetcast` | C-band DVB-S2 file broadcasts | 6 M / 52 M | **status "needs DVB-S2" only** |

Every PSK mode has a generator; `himawaricast` and `geonetcast` have none.

Large pictures are bounded: RDAS IR is kept at 2:1, visible at 4:1; GOES images over 6000 x 6000 are
not kept, all GOES pictures together at most 80 MB (oldest dropped), published at most 2048 a side.

## Tests (`cargo test --release -p rusty-air-sdr-mode-wxsat`, about 10 s)

Generator + white noise (xorshift PRNG); SNR is Es/N0 in the symbol (chip) rate.

* APT: 25 dB error < 3 levels, 12 dB with 1500 Hz offset and 50 ppm < 10 levels (linear fit).
* HRPT 10 dB, 25 kHz, 30 ppm; GAC 9 dB, -40 kHz; DSB 12 dB, 300 Hz; Meteor HRPT 10 dB, 15 kHz,
  -40 ppm; Elektro RDAS 10 dB, 100 kHz; AWS 5 dB, 30 kHz, 20 ppm; MSG 5 dB, -20 kHz.
* LRPT: OQPSK 72k at 5 dB, 3 kHz, 30 ppm (>= 20 strips); QPSK 72k at 5 dB, -2 kHz, -20 ppm;
  automatic finds QPSK; OQPSK 80k interleaved at 9 dB (first frames after the 16.6 s de-interleaver).
  Frames still decode at 4 dB. Picture error < 8 levels (JPEG q80 alone costs about 5).
* GOES HRIT: 2 dB, 40 kHz, 40 ppm: every product rebuilt exactly (full disk pixels, meso pixels,
  JPEG 64 x 48, admin and EMWIN text), one decode per product; NRZ-M + plain G2 + conventional RS
  basis at 6 dB, -25 kHz.
* GGAK: 8 dB, 400 Hz, 50 ppm: increasing time stamps, magnetometer fields.
* Blocks of 1, 37 and 4096 samples give the same results (GAC, LRPT, GOES, GGAK, APT); random,
  NaN, infinite and empty input never panic.

## Not ported

* HimawariCast, GeoNetCast: need the DVB-S2 receiver (C++ `core/src/dvbs`; the `dvbs` crate), the
  IP / MPE / Fazzt layers and the HRIT segment joining. Registered with a "needs DVB-S2" status.
* GOES: the GK-2A and Elektro-L HRIT dialects (QPSK / OQPSK, KMA headers, DES, JPEG 2000), FengYun-4
  raw files, GIF products (kept as data, not shown), CADU import / export, saving files to a folder.
* LRPT: the C++ picture enhancement and projection, pass reports (`pass_report.cpp`).
* APT: the FM receiver's feedback loop of the C++; map overlays.
* Saving / loading results (`saveResults` / `loadResults`), logs, constellation and history plots.

## Fixes and differences

* GOES assembler: files are cut at 48 MB and pictures over 6000 x 6000 are refused (the C++ allowed
  12000 x 12000 per product, up to 80 products).
* GGAK: the C++ generator's Bz (41000) overflowed int16; the test uses 21000.
* LRPT: rows found from the on-board time as in the C++; the picture is kept at most 8000 lines.
* The relayed JPEG of the GOES test signal is the C++ HamDRM test picture (`src/goes/test_picture.rs`).
