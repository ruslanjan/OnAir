# rusty-air-sdr-mode-satmisc

Satellite detectors and identifiers (`core/src/satmisc`), Orbcomm (`core/src/orbcomm`) and Fleet Broadcast
(`core/src/fbr`) of the C++ app, ported to Rust. Licence GPL-3.0-or-later. Based on OnAir by Kristijonas Adomaitis -
https://on-air.dev

## Modes

| C++ row | id | rate | what it does |
|---|---|---|---|
| Zombie satellites | `zombie_satellites` | 250 kHz | carriers followed over time, named from the list (AO-7, Transit 5B-5, LES-1, LES-5, IMAGE), matched to an orbit by Doppler when elements are loaded |
| What satellite is this? | `what_satellite_is_this` | 250 kHz | every carrier followed; after 30 s of track the satellite whose predicted Doppler curve fits is named |
| TDRS carriers | `tdrs_carriers` | 250 kHz | carriers near 2106.4 MHz |
| Tiangong / Shenzhou carriers | `tiangong_shenzhou_carriers` | 250 kHz | carriers named from the SatNOGS list, Doppler matched |
| Tsikada / Parus | `tsikada_parus` | 250 kHz | 150 / 400 MHz carriers, Doppler matched |
| Space station | `space_station` | 250 kHz | which ISS downlink is on (145.800, 145.825, 437.800, 437.550) |
| UHF SATCOM skimmer | `uhf_satcom_skimmer` | 2.4 MHz | 5 kHz channels: activity, width, SNR, duty, bursts |
| Thuraya GMR-1 channels | `thuraya_gmr_1_channels` | 2.4 MHz | 31.25 kHz channels, activity only |
| Gonets | `gonets` | 2.4 MHz | 25 kHz channels, bursts |
| Tiantong signalling | `tiantong_signalling` | 2.4 MHz | 25 kHz channels, energy only |
| Starlink detector | `starlink_detector` | 2.4 MHz | 750 Hz frame gap in the power envelope (and its harmonics, +-60 ppm) |
| OneWeb detector | `oneweb_detector` | 2.4 MHz | 1 ms repeated sequence (fold of x(t) x*(t - T), three lags) |
| Orbcomm | `orbcomm` | 1 MHz | full decoder: up to two 4800 bit/s SDPSK downlinks, sync, Fletcher checked packets, satellites, ephemeris positions (`Decode::at`), orbital elements, channel assignments, messages |
| Fleet Broadcast (UHF SATCOM) | `fleet_broadcast_uhf_satcom` | 76.8 kHz | 1200 Bd DBPSK modem, sync column found, 16 channels classified (sync / reversals / idle / random-looking), frame words; nothing decoded or decrypted |

Output: decodes (one per confirmed carrier, satellite identification, new channel, frame detection, Orbcomm message /
satellite / position / elements / channel plan, Fleet Broadcast clock lock and framing), tables (`carriers`,
`channels`, `frames`, Orbcomm `satellites` / `channels` / `types`, Fleet Broadcast `channels` / `modem` / `frames`),
running text (Orbcomm packet log, Fleet Broadcast events, each detector's note).

Settings: `threshold_db` (detectors); `tle_file`, `lat`, `lon`, `alt_m`, `start_utc` (carrier modes with Doppler
matching: elements are read from a TLE file, never from the network; `start_utc` is the unix time of the first sample of
a recording, 0 for live); `max_channels` (Orbcomm); `invert` (Fleet Broadcast).

Orbits: the pure-Rust `sgp4` crate (2.4, `alloc` + `libm`, no std features), TEME to earth-fixed with GMST, WGS84 observer.

## Tests (`cargo test --release -p rusty-air-sdr-mode-satmisc`, about 10 s)

Every row has a generated-signal test. Noise is white Gaussian from a deterministic xorshift PRNG.

* Carriers (all six carrier modes): an S-curve carrier at 18 dB SNR in 1 kHz is found within 7 s at the right offset
  (+-60 Hz), one decode each; 12 dB is still found in the test (6 dB was found in a probe); named "Tsikada / Parus 150 MHz"
  from 1.5 kHz off the channel; 10 s of noise gives no carrier.
* What satellite is this: a 300-satellite synthetic catalogue, the carrier generated from one satellite's SGP4 Doppler
  near its closest approach with an unknown 1200 Hz offset; after 52 s the receiver names the right NORAD number.
* Channels (all four channel modes): 30 dB, the three bursty channels at +3, -7, +12 widths found (3 .. 11 channels),
  again with a 2-channel frequency offset; noise gives fewer than 5. (15, 12 and 9 dB all found 3 channels in a probe.)
* Starlink at 2.4 MHz: detected at +3 dB SNR over the capture (750 Hz +-0.1 Hz), with a 40 ppm clock error; noise not
  detected. Threshold: +3 dB passes, 0 dB does not (the C++ ran at 20 MHz and reached -5 dB).
* OneWeb at 2.4 MHz: detected at 0 and -5 dB, with a 50 ppm clock error; -8 dB not; noise not detected.
* Orbcomm (from the C++ test): clean downlink at 250 kHz, every packet after lock, Doppler within 15 Hz, position within
  0.2 degree, elements, all packet types, whole messages; two downlinks with +-4 kHz Doppler ramps at 1 MHz; one decoder
  of two; Es/N0 10 dB > 70 % of packets; +150 ppm clock measured within 60 ppm; 10 % broken checksums counted, never
  decoded; noise claims nothing; the mode's own test signal gives messages from both satellites.
* Fleet Broadcast (from the C++ test): clean `[Sriir eeeeeeeeeee]` framing, idle hex, frame words follow the sync
  sequence; carrier offsets -4 .. +4 kHz; +-100 ppm clock measured within 60 ppm; 20 Hz/s drift; SNR 10 and 8 dB in
  1.2 kHz; 12 dB fading at 15 dB; 250 kHz input; sync+idle scenario; noise, a plain carrier and random data never framed;
  polarity switch.
* Every mode: random / NaN / infinite / empty input does not panic; blocks of 1, 37 and 4096 samples give the same
  decodes (carrier, OneWeb, channel, Orbcomm, Fleet Broadcast); each ModeDef generator through its receiver.

## Fixed C++ bugs

* Active carriers were never identified (`idTrack` was never set): now the two strongest carriers of 30 s or more are
  matched every 10 s of signal, and finished tracks once.
* Orbcomm messages were glued together across a missing part (a part with a bad checksum was skipped and the rest of
  the text joined): parts must now arrive in order, otherwise the message is dropped.
* Orbcomm: the part buffers grew without bound with broken messages; now capped.
* TLE loading deduplicated satellites in O(n^2); now a hash index, newest epoch wins.
* The detectors publish on sample counts, not on the caller's block size, so decodes do not depend on block size.

## Not ported

* `feed_hunter.cpp` (satellite TV feed hunter; it belongs to the DVB-S modes, not to these rows).
* The Doppler orbit refinement (`fitDopplerOrbit`, `core/src/geo/doppler_fit.cpp`) after identification, the bistatic
  (GRAVES) option, and pass prediction / scheduling (`core/src/geo/pass_sched.cpp`, `sat_plan.cpp`).
* The built-in TLE snapshot (`cubesat::tleSnapshotText()`) and the elements folder: elements come only from `tle_file`.
* The Space station mode's automatic retune between 145.8 and 437.8 MHz and "opening the decoder" (SSTV, APRS): the
  Rust receiver only reports which downlink is on.
* Spectrum strip of the carrier modes, Orbcomm constellation / eye diagram, satellite map tracks, and the
  save / load of Orbcomm results.
* Rates: the 10 MHz and 20 MHz captures of the channel and frame detectors are 2.4 MHz here (an RTL-SDR's rate), so the
  Starlink detector needs about 8 dB more SNR than the C++ one.
* Nothing is validated on real recordings (neither is the C++).
