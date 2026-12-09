# onair-ham

Amateur radio for OnAir: logbook (ADIF), DXCC, spots and contests, the CW keyer, the APRS board, the antenna designer, repeater lists,
Winlink, EchoLink and the map badges. This crate is logic only. The panels are in `crates/onair-app/src/panels/ham.rs` (menu "Ham"):
Logbook, Spots, APRS board, CW keyer, Antenna designer, Repeaters, Winlink and EchoLink. File and network work runs on worker threads;
the panels only poll for the results.

Platform package `ham` (number 8): see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md).

## Modules

| Module | What it does | C++ source |
|---|---|---|
| `adif` | ADIF read and write; unknown fields are kept for the round trip | `core/src/ham/ham_log.cpp` |
| `log` | Logbook: add, edit and delete with undo, dupe check, search, awards (DXCC, WAS, grids, CQ zones), statistics, worked-before index | `core/src/ham/ham_log.cpp` |
| `dxcc` | Call sign to DXCC entity, continent, zones and position; the built-in table; a `cty.dat` file that the user loads | `core/src/ham/ham_dxcc.cpp`, `ham_dxcc_data.inc` |
| `band` | Bands, call sign and locator checks, Maidenhead, great-circle distance and bearing | `core/src/ham/ham.cpp`, `core/src/geo/maidenhead.cpp` |
| `spots` | DX cluster and RBN lines, POTA and SOTA JSON, PSK Reporter XML, splits, the spot book | `core/src/ham/ham_spots.cpp` |
| `cluster` | DX cluster / RBN telnet client on a worker thread, bounded queue | `core/src/ham/ham_net.cpp` (cluster part) |
| `contest` | Contest exchanges, serial and cut numbers, the received exchange from decoded text, dupes, Cabrillo 3.0 | `core/src/ham/ham_contest.cpp` |
| `keyer` | CW keyer (straight, iambic A and B, Ultimatic, bug), keyed audio, text to key edges, the CW timing decoder | `core/src/ham/ham_keyer.cpp`, `core/src/cw/cw_morse.cpp` |
| `aprs_board` | APRS weather history, messages, acks and bulletins, stations, from the `aprs` mode decodes | `core/src/packet/aprs_board.cpp` |
| `antd` | Antenna designer: thin-wire method-of-moments solver, ground, loads, lines, far field, patterns, sweeps, calculators, 19 templates | `core/src/antd/` |
| `repeaters` | Repeater lists (CSV, Open Repeater JSON), nearest by mode | `core/src/ease/repeaters.cpp` |
| `winlink` | LZHUF, B2 messages, the B2F session (with resume), the mailbox on disk, the Telnet CMS link | `core/src/winlink/` |
| `echolink` | GSM 06.10 codec, RTP / RTCP and directory formats, the QSO session, the UDP client | `core/src/echolink/` |
| `badges` | Map badges: the session, the request parts and the server answers (no network) | `core/src/badges/badges_client.cpp` |

## Network

Nothing in this crate uses the network unless the user turns it on: the cluster client starts only on a click; Winlink Telnet
(`WinlinkSettings::telnet_enabled`) and EchoLink (`ClientConfig::network_enabled`) are off by default. Work that blocks runs on worker
threads. Queues are bounded and the drops are counted. Passwords never go into a log line, a status text or an error.

## Tests

`cargo test -p onair-ham`. All tests use known answers or local fakes on 127.0.0.1:

* ADIF round trip, logbook undo, dupes, search, awards and statistics.
* DXCC lookups of the built-in table and of a `cty.dat` text.
* Cluster, RBN, POTA, SOTA and PSK Reporter parsers; the cluster client against a loopback telnet fake.
* Contest exchanges, cut numbers, Cabrillo lines (the C++ `tests/ham/test_ham_keyer.cpp` values).
* Keyer: the element sequences of each keyer mode, timing and weight, text to edges and back at 12 to 40 WPM, audio without clicks
  (the C++ `tests/ham/test_ham_keyer.cpp` values).
* APRS board: weather, messages, acks, bulletins.
* Antenna designer: the feed resistance of all 19 templates within the C++ ranges (`tests/antd/test_antd_tools.cpp`), the helix beam,
  the calculators, a dipole and a Yagi against known values.
* Winlink: LZHUF byte for byte against the wl2k-go vectors, B2 messages, the MID and secure login, the B2F session with resume, the
  Telnet session against a loopback fake CMS.
* EchoLink: the GSM 06.10 decoder against FFmpeg vectors (from the C++ tests), RTP / RTCP / directory formats, a session and the UDP
  client against loopback fakes.
* Badges: the session file, request parts and server answers.

## Licences and credits

The crate is GPL-3.0-or-later. Code ported from third-party work keeps its credit (see the repository's `THIRD_PARTY.md`):

* LZHUF and the B2F protocol: wl2k-go (Pat's Winlink library, Martin Hebnes Pedersen LA5NTA and the Pat contributors, MIT) and
  JNOS 2 `lzhuf.c` (Haruhiko Okumura, Haruyasu Yoshizaki, Kenji Rikitake, Maiko Langelaar VE4KLM). The LZHUF test vectors and the
  Gettysburg text come from the wl2k-go tests.
* EchoLink packet layouts and timing: SvxLink echolib (Tobias Blomberg SM0SVX and the SvxLink contributors, GPL-2.0-or-later).
* GSM 06.10: written from ETSI EN 300 961; the decoder vectors were made with FFmpeg's GSM decoder (test data only).
* Country files: the `cty.dat` layout of Jim Reisert AD1C and country-files.com. The file is not bundled.

No new crates.io dependency was added.

## Not ported

* Keyer output to a transmitter: the keyer makes edges and audio only. The `tx` package can take them later.
* Antenna designer: NEC-2 card deck import and export (`antd_io.cpp`) and the Nelder-Mead optimiser (`antd_opt.cpp`). The trim of one
  parameter to resonance is ported.
* Winlink: the gzip proposals ("D" is recognised and deferred), the RF links (AX.25 connected mode, ARDOP ARQ, `wl_link.cpp`,
  `wl_modem.cpp`) and the external modems over TCP (ARDOP, VARA, Mercury: `wl_extmodem.cpp`).
* EchoLink: the proxy (relay) protocol, hosting a conference, and the audio helpers that connect to sound devices (the `audio` package
  owns the devices).
* Online services: callbook look-ups, LoTW / QRZ / Club Log uploads, the WSJT-X UDP server, the map feed, band-opening forecasts
  (`ham_callbook.cpp`, `ham_upload.cpp`, `ham_wsjtx_udp.cpp`, `ham_mapfeed.cpp`, `band_open.cpp`).
* Parts of `core/src/ham` that belong to modes or to transmit (`ham_tx.cpp`, `ham_voice.cpp`, `ham_sstv.cpp`, `ham_wspr.cpp`,
  `ham_js8.cpp`, `ham_safety.cpp`, `ham_sdr.cpp`).
* `core/src/ease` other than repeaters (NAVTEX station data, NIT, the EASE helpers).
