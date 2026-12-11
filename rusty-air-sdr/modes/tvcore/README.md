<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-tvcore

This crate has two jobs:

- It is the **shared TV library** for the TV receivers: DVB-T/T2, ATSC, ISDB-T, DVB-S/S2, DTMB, DVB-C and CMMB.
- It provides the **Internet TV (IPTV)** mode, id `iptv`.

It is ported from `core/src/tv` and `app/tv*`. MPEG-TS and SI parsing reuse `rust/rusty_air_sdr_ts`, and DVB text, teletext
and subtitle parsing reuse `rust/rusty_air_sdr_dvbsi`.

## Mode

| C++ row | id | What it does |
|---|---|---|
| Internet TV (IPTV) | `iptv` | Plays a stream read from the address given by `set_param("url", …)`. It ignores the IQ input except as a clock (48 kHz). The generator is silent. |

Addresses the `url` setting accepts:

- **M3U / M3U8 channel lists**, over HTTP(S) or as a local file. These are supported:
  - `#EXTINF` attributes, `#EXTGRP`, `#EXTVLCOPT` and `#EXTHTTP` headers, and Kodi `url|Header=v`.
  - `#KODIPROP` DRM detection: the stream is refused.
  - `url-tvg`, which loads an XMLTV guide.
  - Duplicate removal.
- **HLS**:
  - Master playlists: the variant is chosen by measured throughput, or forced with `variant`.
  - Live reload, starting at the live edge.
  - VOD.
  - `#EXT-X-BYTERANGE`.
  - Discontinuities, which reset the decoders.
  - AES-128 with an explicit IV or the IV from the sequence number.
  - Refused: DRM (SAMPLE-AES, KEYFORMAT), fMP4/CMAF, audio-only ID3 segments, nested masters and DASH. Each refusal
    gives a message that says why.
- **MPEG-TS over HTTP(S)**. A live stream plays as it arrives. A file with a Content-Length is paced by its PCR.
- **`udp://[@]host:port` and `rtp://…`**, unicast or multicast (IGMP join). RTP headers are removed, and a sequence
  gap counts as loss.
- **A local `.ts` file**, as `file://path` or a plain path. It is paced by its PCR.
- **`demo:`**, the built-in test multiplex.

HTTP uses `ureq` with rustls and the *ring* provider:

- It follows redirects and uses the proxy from the environment, except for loopback addresses.
- Every wait has a timeout of 15 s or less.
- The user agent, referer and per-channel headers can be set.

Failed attempts are retried with a growing pause, from 1 s up to 30 s. A reader runs in a background thread and sends
packets through a bounded channel (256 × 348 packets). `process()` never blocks. It plays each chunk at the pace of the
stream time the chunk covers, measured against the sample clock, so no wall-clock pacer thread is needed.

Settings:

- `url`, `channel` (1-based, in the list), `variant` (`auto` or 1–8), `user_agent`, `guide` (an XMLTV address).
- All the front-end settings: `service`, `audio`, `subtitles`, `teletext_page`, `video`, `record`, `record_service`,
  `stream_out`.

Outputs:

- Everything the front end gives (see below).
- A `channels` table: #, channel, group, now, next, address. Addresses are shown with passwords and tokens removed.
- Text on channel `stream` for each change of reader state, channel or guide.

## Library API (for the TV receivers)

```rust
use rusty_air_sdr_mode_tvcore::{TsSink, TvFrontEnd};
```

- **`ts::TsSink`**: the trait a demodulator pushes into. Methods:
  - `push_packet(&[u8; 188])`.
  - `push_packets(&[u8])`, which takes whole packets.
  - `mark_loss()`, to call after a resync or an FEC failure.

  Packets must start with 0x47. Send only packets that passed FEC. `Vec<[u8; 188]>` implements it too.
- **`frontend::TvFrontEnd`**: everything behind a demodulator. Create it with `TvFrontEnd::new(mode_id)`.
  - Feed it through `TsSink`.
  - Call `advance(dt_seconds)` once per block with the stream time, then `output(&mut RxOutput)`. The output holds:
    - one `Decode` per named service;
    - tables `services`, `epg` and `pids`, sent when they change and at most once per second;
    - an `AudioBlock` at 48 kHz, mono or stereo;
    - an `ImageOut` with key `video`, at most 960 px wide and about 10 fps, when the `video` feature is on;
    - an `ImageOut` with key `subtitles`, holding DVB bitmap subtitles (a 1×1 transparent image clears them);
    - `TextOut` on channels `captions`, `subtitles` (teletext subtitles) and `teletext`.
  - `status()` gives an `RxStatus`. `params()` and `set_param()` are meant to be listed next to the receiver's own
    settings.
  - Other methods: `set_text_encoding(Encoding)` (for example GB2312 on DTMB), `reset()` after a retune,
    `set_record(path, service_only)`, `set_stream_out(url)`, `set_error(msg)`, and `snapshot()`, `demux()`, `epg()`,
    `player()`.
- **`demux::TsDemux`**: PAT, PMT, SDT, NIT, EIT (p/f and schedule), TDT/TOT, ATSC PSIP (MGT, TVCT/CVCT, EIT, ETT and
  STT, with the Huffman text of A/65 in `psip`), CA and PID statistics. Bounds: 1024 services and 400 events per
  service. `snapshot()` returns a `TsSnapshot`: services, streams, subtitles, PIDs, rates and the UTC time.
- **`epg::EpgDb`**: the merged guide. Methods: `ingest_demux`, `now_next`, `events_between`, `search` and `prune`.
  Memory is bounded (`EpgLimits`).
- **`teletext::TeletextDecoder`**: pages and subpages, `render()` to text cells, and `subtitle_text()`.
- **`dvbsub::DvbSubDecoder`**: DVB subtitles (EN 300 743) composited to RGBA with `display_at(clock)`.
- **`captions::CaptionDecoder`**: CEA-608 and the 708 caption data carried in H.264/HEVC SEI or MPEG-2 user data.
- **`bbunpack::BbUnpacker`**: DVB-S2/T2 baseband frames to TS packets. It checks the header CRC-8 and handles UPL,
  SYNCD and DFL; NM and HEM are supported. `pack_bbframes` is the test encoder.
- **`player::Player`**: chooses the service and tracks (audio, subtitles, teletext page) and decodes audio and video.
- **`audio::AudioDecoder`**: MPEG-1/2 audio layers I–III and ADTS AAC-LC through symphonia. Output is down-mixed and
  resampled to 48 kHz.
- **`video::VideoDecoder`**: H.264 through `openh264`, only with the `video` feature.
- **`output::TsRecorder`**: a `.ts` recorder that never blocks. Its queue is bounded and it writes on a thread. It can
  record one service, with a rewritten PAT.
- **`output::UdpOut`**: UDP or RTP output with 7 packets per datagram (RTP payload type 33).
- **`ts`** helpers: `TsAligner`, `PesAssembler`, `ServiceFilter`, `rtp_payload`, `pcr_seconds`, and builders for
  packets, sections and PES.
- **`tsgen::TsGen`**, the test generator. It makes a valid multiplex: PAT, PMT, SDT, NIT, EIT p/f and schedule, and
  TDT. It has two services:
  - "RustyAirSDR One": MP2 400 Hz tone, H.264 (AUD + CEA-608 SEI; pictures with `video`), teletext page 100 and subtitle
    page 888, and DVB subtitles.
  - "RustyAirSDR Two": a 250 Hz radio service.

  The MP2 encoder is in `mp2enc`.
- **`iptv`**: `parse` (URLs, M3U, XMLTV, HLS, AES-128), `http` (`HttpClient`), `stream` (`Stream` and `StreamOptions`)
  and `IptvReceiver`.

## Tests

All tests are run with `cargo test --release -p rusty-air-sdr-mode-tvcore`: 34 tests in about 4 s. With
`--features video` there are 35. The registry test passes.

- The test multiplex goes through `TvFrontEnd`. It checks:
  - the two services are found;
  - the 400 Hz tone in the audio has amplitude > 0.02;
  - the EPG has 8 or more rows;
  - captions "CAPTION n", the teletext page, teletext subtitles, and DVB subtitles as a 720-wide image and its clear;
  - lock;
  - choosing the service.
- Unit tests cover each part:
  - the PSIP Huffman code (escape and end), multiple-string structures and EIT;
  - the teletext Hamming 8/4 table and a page round trip;
  - a DVB subtitle display set round trip;
  - CEA-608 pop-on captions in SEI, and 708 text;
  - a BB frame round trip;
  - the recorder and UDP output, and stream addresses;
  - MP2 decoding of the tone, MPEG audio headers, and junk audio;
  - the EPG store;
  - DVB text tables;
  - TS resync, PES and PCR round trips, and RTP;
  - parsing of the test multiplex;
  - picture scaling;
  - URL resolution, M3U, XMLTV times and time zones, HLS tags, variant choice, AES-128-CBC, PCR pacing and sniffing.
- IPTV runs against a small HTTP server and UDP sender on 127.0.0.1 only:
  - An M3U list leads to an HLS master. The AES-128 variant is chosen and plays the 400 Hz tone. The XMLTV now/next
    shows in the `channels` table.
  - Channel 2 is a TS file over HTTP.
  - Forcing variant 1 works.
  - UDP and RTP unicast play.
  - DRM, fMP4, an HTML page and 404 are refused with clear messages.
  - `ftp://` is refused.
- Block sizes 1, 37 and 4096 give the same decodes from a `.ts` file. PCR pacing gives 1–3 s of sound for 2 s of
  samples.
- NaN, empty and random input, a file of junk and bad settings cause no panic.

There is no SNR threshold: this crate starts after the demodulator.

## C++ bugs fixed

- A repeated packet with the same continuity counter (allowed once by ISO 13818-1) counted as a CC error.
- HLS ignored the explicit `IV=` of `#EXT-X-KEY` and always used the sequence number.
- The HLS reader's queue only waited on duration, so the memory it held had no fixed bound. Here the channel is
  bounded in packets.

## Not ported

- **Audio**: AC-3, E-AC-3, AC-4, DTS and DRA (symphonia has no decoders for them); AAC in LATM/LOAS; HE-AAC SBR and PS
  (symphonia decodes AAC-LC only).
- **Video**: MPEG-2, HEVC and AVS/AVS+. No pure-Rust decoder is workable, so the status says "pictures not decoded". H.264 needs the `video` feature.
- **Text**: GB2312, Big5 and EUC-KR text is not converted. The bytes are kept.
- **Teletext**: shown as text only. It is not drawn as an image with mosaic graphics.
- **Tables**: DSM-CC/OTA, RCS, MHEG/HbbTV, the CA system name table and the "TS data" classification.
- **EPG**: the guide-language preference.
- **IPTV**:
  - RTSP, DASH, fMP4/CMAF, SAMPLE-AES and any DRM.
  - gzip-compressed XMLTV (`.xml.gz`).
  - Separate HLS audio and subtitle renditions (only the muxed TS is played; the tracks are listed).
  - HLS from a local file.
  - Logos, favourites and search (these are app UI).
  - Timeshift.
  - Bitrate pacing of the UDP output.
  - SO_REUSEADDR on the UDP socket (std has no portable call for it).
  - Choosing the multicast interface by name (an IPv4 address works through `StreamOptions`).
