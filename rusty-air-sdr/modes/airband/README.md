# rusty-air-sdr-mode-airband

Airband voice, aviation navaids and tone signalling, ported from `core/src/airband`, `core/src/vor`, `core/src/ndb`,
`core/src/dme`, `core/src/eloran`, `core/src/tones` and `core/src/selcal`. Every mode has a test-signal generator, and
its tests feed the generator's output, with noise from a seeded generator, into the receiver.

| id | C++ row | input rate | what it does |
|---|---|---|---|
| `airband` | Airband | 1.2 MHz | AM voice on a list of 25 kHz and 8.33 kHz channels at once (also the 225-400 MHz military band). It runs a squelch on each channel, mixes the audio of open channels, gives one decode per transmission (length, SNR, two carriers at once) and estimates the radio's tuning error. A band watch opens channels for carriers it finds on the raster. |
| `vor` | VOR | 50 kHz | The radial (phase of the 30 Hz AM against the 30 Hz FM of the 9960 Hz subcarrier, Doppler VOR too), the Morse ident and the voice. |
| `ils` | ILS | 50 kHz | Localizer / glide slope DDM (90 against 150 Hz), the Morse ident, marker beacons (400 / 1300 / 3000 Hz) and their keying. |
| `ndb` | NDB | 8 kHz | The Morse ident of a 400 Hz tone, a 1020 Hz tone or a keyed carrier (A1A). It follows a coarse and a fine carrier offset and drops the long dash. |
| `dme` | DME | 2.4 MHz | Pulse pairs (X 12 us, Y 30 us, Y interrogation 36 us), the pair rate, the channel from the dial frequency, the Morse ident (folded at 1350 pairs/s) and the TACAN radial (15 / 135 Hz with the reference bursts). |
| `eloran` | eLoran / Loran-C | 250 kHz | The GRI (scanned from 40000 to 99990 us), the chain name, master and secondaries with their arrival times, phase codes, levels and carrier offset. It also shows the averaged pulse as an image. |
| `selcal` | SELCAL (aircraft tone call) | 48 kHz | The tone receiver in SELCAL-only mode. It uses USB below 30 MHz and AM above, and names the aircraft from a user table (`aircraft` setting). |
| `tones` | Tone decoders (CTCSS, DCS, DTMF, selcall) | 48 kHz | CTCSS (with the measured frequency), DCS (all rotations, both polarities, aliases), DTMF strings, five-tone calls (ZVEI1/2, CCIR, EEA, EIA, DZVEI), SELCAL and two-tone pages. A gate opens the audio for any code, one CTCSS tone or one DCS code. |

## Tests (`cargo test --release -p rusty-air-sdr-mode-airband`, about 7 s on 8 cores)

* **VOR**: radial error < 1.5 degrees at 0, 135, 200, 271.5 and 300 degrees, 20-30 dB CNR (25 kHz). It also passes with
  a 3 kHz and a -1.5 kHz carrier offset, with a Doppler VOR, and with a subcarrier and 30 Hz running 0.5 % fast.
  The ident DXB is read.
- **ILS**: DDM error < 0.005 at 20 dB. The ident IDXB is read, and all three marker types have keying that fits the standard.
* **NDB**: the ident KTN is read at 10 dB (400 Hz) and at 15 dB in 1 kHz (1020 Hz tone, keyed carrier). It also passes
  with carrier offsets of +1200, -80 and +600 Hz, at 5, 7 and 10 WPM, and with a 2 s long dash.
- **DME**: idents are read on X, Y and Y-interrogation pairs at 15 dB (pulse peak over noise in 1 MHz). They are also read
  at 8 dB with a 20 kHz offset, and at 10 dB with a -15 kHz offset and a 30 ppm clock error. The channel is right and the
  pair rate is plausible. TACAN radial error is < 2 degrees (X and Y). A steady 1350 pairs/s train, and noise alone,
  give no ident.
* **Loran-C**: the clean TOA error is < 0.3 us, and the averaged pulse peaks near 65 us. The receiver locks with 3
  stations at 10 dB (peak over noise in 20 kHz) with an 80 Hz carrier offset, TOA error < 2 us. It also locks on
  GRI 7950 with 2 stations at 6 dB and a 1 ppm clock error, TOA error < 3 us. Noise alone finds no GRI.
* **Tones**: on the C++ demo scene over FM (25 dB, and 15 dB with a 2.5 kHz offset) it decodes CTCSS 123.0 Hz under
  speech, DCS D023N, DTMF 159#, ZVEI1 12345, SELCAL AM-CP and a two-tone page, with no extra decodes. It also decodes
  CCIR, EEA, CTCSS 254.1 Hz and DCS D754I (reported as its normal-polarity alias D116N). The gate follows the CTCSS tone.
  Eight seconds of speech, and noise alone, decode nothing.
- **SELCAL**: three calls with speech between them decode exactly: USB at 10 dB (audio over noise in 3 kHz), USB with a
  20 Hz mistuning, LSB with -15 Hz, and AM at 10 dB with a 300 Hz offset.
* **Airband**: the C++ five-channel layout (tower, 8.33 kHz approach, ground, continuous ATIS, tone) at 25 dB, and at
  12 dB (carrier over noise in 6.8 kHz) with a 2.5 kHz radio tuning error. Every transmission gives exactly one decode,
  the tower lengths are within 0.3 s, ATIS stays open, and the mixed audio flows. Two carriers on one channel are
  flagged. The band watch finds the ATIS and ground carriers by itself. Noise opens no channel.
- Every mode: blocks of 1, 37 and 4096 samples give the same decodes, and empty, NaN, infinite and random input do not panic.

## Fixes to the C++

* NDB: the keyed carrier (A1A) was gated off by the carrier-present test during its own gaps, so the first letter after
  a word gap was lost. The gate now releases over 6 s. The tone paths' depth is relative to that held carrier, so noise in
  a keyed carrier's gaps no longer looks like a keyed tone.
* Airband: AM sidebands (a 1 kHz tone, voice) were reported as a second carrier. Sideband pairs that mirror each other
  around the carrier are now ignored, and "two carriers" needs 3 or more blocks. A tuning-error step moves the open
  channels' carrier bins with it, so they no longer close.
* Tones: a slow DC tracker in the FM path takes out a carrier offset (the DTMF / SELCAL energy normalisation counted it).
  The USB / LSB sideband filter keeps 312.6 Hz (SELCAL A).
* DME generator: a floating-point edge case in the ident grid could repeat one time step forever (fixed in the port's
  generator; the C++ test generator differs).

## Not ported

* Airband: the full autonomous scanner (`airband_auto.cpp`: learning, continuous-carrier memory, a blacklist), hopping
  between capture windows, per-channel mute / solo / priority / scan, the clip writer, the "seen" list, and RNNoise.
  The tuning error comes from open channels only, not from the C++ 15 s line spectrum.
* VOR / ILS: the navaid database (`vor_db.cpp`, `navaid_list.cpp`) and the position fix from two VORs.
* NDB: the beacon census (`ndb_census.cpp`).
* DME: the C++ envelope pair decoder (`dme_rx.cpp`) apart from its TACAN part. This port uses the IQ detector only and
  leaves out its adaptive threshold and support rules.
* eLoran: the data channel (9th pulse, Eurofix) is not decoded, as in the C++ (the tables are not public). The 9th-pulse
  state delays are only a helper.
* Tones / SELCAL: sound-card audio input, the live spectrum image and the CTCSS power bars.
  The SELCAL aircraft table is a setting, not the `selcal_aircraft.tsv` file.

## Ids

The ids are `selcal`, `tones` and `eloran` (the C++ tuning ids), not the long names `PORT_STATUS.md` suggests.
