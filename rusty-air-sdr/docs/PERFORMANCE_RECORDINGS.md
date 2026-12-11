# Receiver performance on off-air recordings

Made by `tools/perf_curves/recorded_report.py`; do not edit by hand.

[PERFORMANCE.md](PERFORMANCE.md) measures each receiver on its own generated test signal. Here the signal is a
recording made off the air by somebody else: the I/Q samples of the
[Signal Identification Wiki](https://www.sigidwiki.com). White noise is added to the recording, and the curve is
the fraction of what the receiver decodes from the recording as it is that it still decodes with the noise.
The recordings are not in this repository; `tools/perf_curves/recordings.py` downloads them.

## How to read the numbers

- **SNR** is in the channel width of the mode, as in PERFORMANCE.md, and is the SNR that the receiver sees:
  the added noise together with the noise that the recording already has. That own noise is an estimate from
  the spectrum of the recording ("own SNR"): in the pauses of a signal that has them, else beside the channel;
  where it cannot be seen, the SNR is of the added noise alone.
- **each message at its own level**: a recording often holds several stations of different strength. Where the
  rows say so, each message's curve is put on the SNR of that message (its level where it was decoded), and the
  curves are averaged: a recording of a strong and a weak ship is not read as a receiver that needs the
  strong ship's level. The level is the steady part of a burst, not the first milliseconds where a
  recorder's AGC may still be catching up.
- **against the test signal**: the 50 % point on the recording less the 50 % point on the generated signal.
  A real transmitter, a real receiver filter and frequency error cost something, so a few dB is expected;
  a large number says that the receiver leans on something only its own test signal has.
- A recording is short and holds what it holds: a handful of messages, often of different strength. The
  curves have steps, and a 50 % point from under ten decodes is good to a few dB.
- 31 recordings measured; 0 more decode but give no curve; 17 recordings of signals that the app has a mode for gave nothing to count.

## Thresholds

| Recording | Mode | Decodes | Own SNR, dB | 50 %, dB | 90 %, dB | Test signal 50 %, dB | Against the test signal, dB | Notes |
|---|---|---:|---:|---:|---:|---:|---:|---|
| 5G NR 10 MHz | 5G NR cells (`nr`) | 1 | 22.5 | -8.3 | -3.6 |  |  | only 1 decode in the recording |
| AIS | AIS (`ais`) | 9 | 13.9 | 3.7 | 6.1 | 4.3 | -0.6 | messages from 10 to 19 dB own SNR, each measured at its own level |
| APRS 145.070 MHz | APRS (`aprs`) | 4 | 15.8 | 4.1 | 8.5 | 4.4 | -0.3 | each message measured at its own level |
| Bluetooth LE | Bluetooth LE (`bluetooth_le`) | 1305 | 24.2 | 17.4 | 23.6 | 4.1 |  | the recording is 1250 kHz wide, the mode takes 2000 kHz: the SNR is not comparable with the test signal's; the recording is close to the threshold already: its own noise counts, and that estimate is rough; sweep cut short by the time limit |
| LTE 1.4 MHz | Cell towers (`lte`) | 1 |  | -23.7 | -21.8 |  |  | the recording is 1250 kHz wide, the mode takes 10000 kHz: the SNR is not comparable with the test signal's; own noise of the recording not visible: the SNR is of the added noise alone; only 1 decode in the recording |
| LTE 10 MHz | Cell towers (`lte`) | 1 | 14.2 | -14.0 | -12.8 |  |  | only 1 decode in the recording |
| DAB | DAB / DAB+ (`dab`) | 11 |  | 2.9 | 3.8 | 1.8 | +1.1 | each message measured at its own level; own noise of the recording not visible: the SNR is of the added noise alone |
| DECT | DECT cordless phones (`dect_cordless_phones`) | 1 | 25.6 | 5.0 |  | 0.6 |  | the recording is 1600 kHz wide, the mode takes 1728 kHz: the SNR is not comparable with the test signal's; only 1 decode in the recording |
| DMR | DMR (`dmr`) | 2 | 26.9 | -0.7 | 2.6 | 4.3 |  | only 2 decodes in the recording |
| DRM mode B | DRM (`drm`) | 1 | 36.3 | -5.8 | -5.2 | 11.3 |  | only 1 decode in the recording |
| ERMES | ERMES paging (`ermes`) | 2 |  | 13.8 | 18.8 | 3.6 |  | own noise of the recording not visible: the SNR is of the added noise alone; only 2 decodes in the recording |
| FLEX 929.613 MHz | FLEX (`flex`) | 45 | 21.9 | 7.2 | 20.1 | 0.3 | +6.9 |  |
| GOES-17 CDA | GOES CDA (`goes_cda`) | 210 | 6.1 | 2.5 | 3.1 | 2.3 | +0.2 | each message measured at its own level; the recording is close to the threshold already: its own noise counts, and that estimate is rough |
| GOES-17 HRIT | GOES HRIT (`goes_hrit`) | 5 | 0.8 | -1.4 | -0.4 | -1.6 | +0.2 | the recording is close to the threshold already: its own noise counts, and that estimate is rough; sweep cut short by the time limit |
| GSM BCCH | GSM-R (`gsmr`) | 1 |  | -6.0 | -2.8 |  |  | the recording is 300 kHz wide, the mode takes 4800 kHz: the SNR is not comparable with the test signal's; own noise of the recording not visible: the SNR is of the added noise alone; only 1 decode in the recording |
| Inmarsat Aero 10500 | Inmarsat Aero (`inmarsat_aero`) | 3 |  | -21.5 | -19.5 | -11.0 |  | the recording is 48 kHz wide, the mode takes 1200 kHz: the SNR is not comparable with the test signal's; own noise of the recording not visible: the SNR is of the added noise alone; only 3 decodes in the recording |
| Link-11 CLEW | Link 11 CLEW (`link_11_clew`) | 27 | 49.0 | 24.2 |  | 8.6 | +15.6 | messages from 42 to 46 dB own SNR, each measured at its own level; scored by the number of decodes |
| NB-IoT | NB-IoT cells (`nbiot`) | 1 | 20.7 | -15.0 | -14.2 |  |  | only 1 decode in the recording |
| NFC | NFC / RFID 13.56 MHz (`nfc_rfid_13_56_mhz`) | 10 | 20.6 | 19.1 | 20.1 | 23.7 |  | the recording is 250 kHz wide, the mode takes 2400 kHz: the SNR is not comparable with the test signal's; the recording is close to the threshold already: its own noise counts, and that estimate is rough |
| NXDN48 | NXDN (`nxdn`) | 1 | 18.9 | 7.2 | 8.4 | 5.2 |  | only 1 decode in the recording |
| NXDN96 | NXDN (`nxdn`) | 1 | 48.7 | 9.4 | 11.2 | 5.2 |  | only 1 decode in the recording |
| POCSAG | POCSAG (`pocsag`) | 6 | 39.5 | 1.2 | 1.8 | 1.4 | -0.2 | each message measured at its own level |
| DFM17 sonde | Radiosonde (`radiosonde`) | 6 |  | 2.2 | 3.4 | 2.6 | -0.4 | each message measured at its own level; own noise of the recording not visible: the SNR is of the added noise alone |
| M20 sonde | Radiosonde (`radiosonde`) | 1 | 18.5 | 10.8 |  | 2.6 |  | only 1 decode in the recording |
| RS41 sonde | Radiosonde (`radiosonde`) | 31 | 18.4 | 2.1 | 2.7 | 2.6 | -0.5 | each message measured at its own level |
| SSTV Scottie 1 | SSTV (`sstv`) | 1 | 25.4 | 20.0 | 22.7 | 2.8 |  | the recording lost samples every few seconds, and the decode counted is its one picture in one piece: the SNR is not comparable with the test signal's; the recording is close to the threshold already: its own noise counts, and that estimate is rough; only 1 decode in the recording |
| TETRA | TETRA (`tetra`) | 12 |  | 1.4 | 3.0 | 0.3 | +1.1 | each message measured at its own level; own noise of the recording not visible: the SNR is of the added noise alone |
| TETRAPOL | TETRAPOL (`tetrapol`) | 23 | 33.8 | 5.9 | 8.2 | 4.7 | +1.2 | each message measured at its own level |
| UMTS | UMTS cells (`umts`) | 1 |  | -10.5 | -9.4 |  |  | own noise of the recording not visible: the SNR is of the added noise alone; only 1 decode in the recording |
| VDL2 | VDL2 (`vdl2`) | 17 | 20.9 | 5.5 | 11.9 | -8.3 |  | the recording is 48 kHz wide, the mode takes 400 kHz: the SNR is not comparable with the test signal's; sweep cut short by the time limit |
| Wi-Fi | Wi-Fi networks (`wi_fi_networks`) | 26 | 18.2 | 10.3 | 17.1 | -4.0 |  | the recording is 18000 kHz wide, the mode takes 20000 kHz: the SNR is not comparable with the test signal's |

## Recordings that gave nothing to count

Each was tried at its centre, on its strongest carrier and with the spectrum mirrored. Some are faults of a
receiver, some are recordings too short or too narrow for it, some are modes that show a reading or a picture
and make no decodes.

| Archive on the wiki | Mode | What the receiver does |
|---|---|---|
| ACARS_IQ.zip | ACARS (`acars`) | 5 frames started, no block decoded. The receiver decoded 4 of its 5 messages before the soft-decision change (PR 77) |
| DPMR.zip | dPMR / PMR446 (`dpmr_pmr446`) | searching: no frame sync on a strong continuous signal |
| Gqrx_20180224_175841_162476000.wav.zip | DMR (`dmr`) | searching |
| AM_HD_Radio_iBiquity.zip | HD Radio (`hd_radio`) | searching (an AM-band HD Radio signal; the receiver is made for the FM band) |
| DVB-C.zip | DVB-C (`dvb_c`) | half a second of signal: the equaliser does not converge in that time |
| Inmarsat-C_TDM_EGC_IQ.zip | Inmarsat-C (`inmarsat_c`) | frames decode (station and frame number shown), but the recording holds no message to count |
| E084_radiosonde_raw.zip | Radiosonde (`radiosonde`) | searching (not a sonde type that the receiver knows) |
| 13.56MHz_RFID_roomlock.zip | NFC / RFID 13.56 MHz (`nfc_rfid_13_56_mhz`) | no frame |
| 125kHz_RFID_doorlock.zip | EM4100 LF RFID (125 kHz) (`em4100`) | carrier found, no tag read |
| Vor_IQ.zip | VOR (`vor`) | a radial is shown; the receiver gives a reading, not decodes to count |
| W-Mbus_Mode_S_68b.zip | Wireless M-Bus (meters) (`wireless_m_bus_meters`) | no telegram from the one burst of the recording |
| BLE_AndroidTV.zip | Bluetooth LE (`bluetooth_le`) | no packet (250 kS/s is too narrow for the 1 MHz signal) |
| PAL.zip | Analog TV (`analog_tv`) | the standard is recognised; a picture, not decodes to count |
| SECAM.zip | Analog TV (`analog_tv`) | the standard is recognised; a picture, not decodes to count |
| Ggak_l2_baseband.zip | Arktika-M GGAK (`arktika_m_ggak`) | no frame |
| Epirbsignal.zip | COSPAS-SARSAT 406 MHz (`cospas_sarsat_406_mhz`) | no beacon decoded from the one burst |
| MFSKIQ.zip | MFSK (`mfsk`) | no text, and none to be had: one tone at a time that steps down 877 Hz every 53 ms in a fixed staircase over 5 kHz at 130.9 kHz. No MFSK of the receiver (8 to 64 tones in 150 to 630 Hz), and no page of the wiki uses the file |

## Measure again

```text
python3 tools/perf_curves/recordings.py --dir /tmp/sigid
cargo run --profile ci -p rusty-air-sdr-cli --example perf_curves -- --recordings /tmp/sigid/list.tsv --out recorded.jsonl
python3 tools/perf_curves/recorded_report.py recorded.jsonl --levels /tmp/sigid/levels.json --out docs/perf
```
