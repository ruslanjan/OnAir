<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# rusty-air-sdr-mode-dvbs

DVB-S / DVB-S2 satellite TV, DVB-NIP and the TV satellite beacon decoder, ported from `core/src/dvbs`,
`core/src/dvbnip` and `core/src/satbeacon`. It is also a DVB-S2 receiver library: complex samples go in, and
BBFRAMEs, transport stream packets or IP datagrams come out.

Based on OnAir by Kristijonas Adomaitis - https://on-air.dev (GPL-3.0-or-later). The GSE code keeps its DecSAT
attribution in `src/ip/mod.rs` and `src/ip/gse.rs`.

## Modes

| id | C++ row | What it does |
|---|---|---|
| `dvbs` | DVB-S/S2 | Finds the carrier and its symbol rate from the spectrum (or uses the rate you give). Then: Gardner timing, the DVB-S2 PL header hunt, or DVB-S QPSK with all five Viterbi rates, sync and Reed-Solomon. DVB-S2 decodes QPSK, 8PSK, 16APSK and 32APSK; normal and short frames; pilots on and off; CCM, VCM and ACM; dummy frames; an inverted spectrum; roll-off 0.35, 0.25 or 0.20 (and the S2X 0.15, 0.10 and 0.05 in the symbol-rate search). It uses the 7 PLS codes, LDPC (layered min-sum) and BCH, then BBFRAME, TS unpacking, ISI selection and GSE. The transport stream goes to `tvcore`'s `TvFrontEnd` (services, EPG, video and audio). GSE or MPE IP traffic is counted per flow. Outputs: a Signal decode, a signal table and a constellation image. |
| `dvbnip` | DVB-NIP | DVB-S2 to GSE / GSE-Lite to IPv4 UDP multicast, then FLUTE (ALC/LCT, FDT, Compact No-Code FEC and gzip, with the MD5 checked). It reads the announcement channel (NIF, SIF, DVB-I service list, the multicast gateway configuration) and receives every file of the sessions those name. Tables: services, files, networks. |
| `satbeacon` | TV sat beacon decoder | Finds the strongest narrow line (FFT, C/N0) and follows it with a PLL, giving the offset, level, C/N0 and drift per minute. It also lists the other lines. For phase-modulated telemetry, it finds the subcarrier (from the p² spectrum), runs a Costas loop, finds the chip rate and tells bi-phase from NRZ. A framer searches for sync words (FAF320, FE6B2840, EB90, 1ACFFC1D), learns the frame length from the repetition, checks that the last byte is the sum of the others, and finds the counter byte. Only frames whose checksum is good are decoded. |

Generators: `dvbs` sends a DVB-S2 QPSK 2/3 signal at 5 Msym/s and 20 dB, offset +25 kHz, carrying the tvcore test multiplex.
`dvbnip` sends a NIP carousel at 2 Msym/s and 15 dB, offset +40 kHz. `satbeacon` sends a beacon with a reference
carrier and bi-phase telemetry at 4800 bit/s on a 48 kHz subcarrier.

## Library API (for wxsat: HimawariCast, GeoNetCast)

```rust
use rusty_air_sdr_mode_dvbs::demod::{Demod, DemodSink, BbFrame, Standard};
use rusty_air_sdr_mode_dvbs::ip::{BbIp, MpeExtractor, UleExtractor};

struct Sink { mpe: MpeExtractor, ip: Vec<Vec<u8>> }
impl DemodSink for Sink {
    fn ts_packet(&mut self, p: &[u8; 188]) { self.mpe.packet(p, &mut self.ip) } // MPE sections -> IP datagrams
    fn bbframe(&mut self, _f: &BbFrame) {}   // every good BBFRAME (GS streams too)
    fn frame_lost(&mut self) {}
    fn ts_loss(&mut self) {}
}

let mut d = Demod::new(fs);                  // input sample rate; symbol rates up to max_symbol_rate(fs)
d.set_standard(Standard::DvbS2);             // Auto / DvbS / DvbS2
d.set_symbol_rate(Some(2.5e6));              // None = found from the spectrum (±0.5 % is tracked)
d.set_isi(None); d.set_pl_code(0);           // input stream, PL scrambling code
d.process(&iq, &mut sink);                   // any block size; the output does not depend on it
d.flush(&mut sink);
let st = d.status();                         // state, MODCOD, Es/N0, carrier, frames ok/bad, ISI...
```

* `demod::Demod`, `DemodSink`, `Collect` (keeps everything), `BbFrame { header: BbHeader, bytes, modulation, rate,
  short, pilots }` with `data_field()`, `DemodStatus`, `Standard`, `BLOCK`, `max_symbol_rate`.
* `s2::rx::S2SymbolRx`: DVB-S2 from symbols at 1 sample/symbol, giving `DecodedFrame`s.
* `ip::BbIp`: BBFRAME to IP datagrams (it picks GSE or GSE-Lite by score, and handles GSE-HEM). `ip::gse::{GseIp, GseDecoder,
  HemDeframer, GseEncapsulator}`. `ip::MpeExtractor` (EN 301 192, table 0x3E, LLC/SNAP, CRC checked, scrambled
  sections skipped). `ip::UleExtractor` (RFC 4326). `ip::IpStats` (flows). `ip::Reassembler` (IPv4 fragments,
  bounded).
* `nip::NipStack` (datagrams to announcements, files, NIF, service lists), `nip::flute::FluteReceiver`,
  `nip::meta::{parse_nif, parse_sif, parse_service_list, parse_gateway_config}`.

Every output has passed its check: BCH (with LDPC), the BBHEADER CRC-8, the GSE CRC-32, the section CRC-32, the IP
header checksum and the UDP checksum. All buffers are bounded. The library has no `unsafe` and never panics.

## Tests (`cargo test --release -p rusty-air-sdr-mode-dvbs`, about 6 s of tests, 26 s with the build on 4 vCPUs)

Every test runs a generator, adds AWGN at a stated Es/N0 and checks that the output is bit-exact: counter TS packets
with nothing missing, UDP datagrams, or files with MD5.

* DVB-S2, symbol level, at +15 kHz and 30 ppm. Es/N0 is the standard's QEF value + 1 dB, and at least 95 % of
  frames must decode. MODCODs: QPSK 1/4 short, 1/2 and 2/3; 8PSK 2/3 with pilots; 8PSK 3/5 short with pilots;
  16APSK 3/4 short; 32APSK 4/5 with pilots. An ignored sweep shows all normal and short MODCODs decode at QEF+0.7 dB,
  except a few low-rate QPSK codes, which need QEF+1 dB.
* DVB-S, symbol level: all five rates at 12 dB. The whole demodulator with rate 7/8 at 9 dB, the rate given, and 60 ppm.
* The whole demodulator:
  * S2 and S1 at 10 dB, +120 kHz;
  * VCM with 7 MODCODs and dummy frames, an inverted spectrum, roll-off 0.20, a 0.3 % symbol-rate error and 16 dB;
  * MIS (TS + GSE) at 9 dB, +80 kHz, +50 ppm.
* Block sizes 1, 37 and 4096 give identical output.
* Engine modes:
  * `dvbs` at 8 dB, +250 kHz, -40 ppm (services found);
  * `dvbnip` at 7 dB, +150 kHz, +35 ppm (every file bit-exact);
  * `satbeacon`:
    * bi-phase at C/N0 58 dB-Hz;
    * NRZ 2400 bit/s at C/N0 49 dB-Hz, -150 kHz, -40 ppm, no reference carrier;
    * carrier only, with drift.
* NaN, huge, random and empty input never cause a panic. `cargo test --release -p rusty-air-sdr-modes registry` passes.

Speed, steady state, on a loaded 4-vCPU machine, at 10 Msps and 5 Msym/s:

| Signal | CPU time per second of signal | Wall time per second |
|---|---|---|
| QPSK 2/3 | 0.88 s | 0.64 s |
| 16APSK 4/5 | 1.54 s | 1.06 s |

The front end and the LDPC decoding run in parallel (rayon). Run `bench_receiver` (ignored) to measure.

## Not ported

* DVB-S2X: its extra MODCODs, VL-SNR and superframes. DVB-CID. The GPU and SIMD paths of the C++.
* NIP and IP:
  * ROUTE sessions, IPv6 multicast, ROHC and other compressed headers;
  * AL-FEC (only Compact No-Code);
  * DASH playback, content protection;
  * GSE-HEM transmit;
  * PCAP export, SAP/SDP/RTP media analysis.
* Satellite beacon:
  * the word classification (constants, clock, commutated words, samples) and the decoded view with CSV/JSON export;
  * CCSDS frames;
  * the table of known beacons (estimating the satellite);
  * two-tone telemetry;
  * template learning of unknown frame layouts;
  * spectrum plots.

## C++ bugs fixed

* The GSE decoder passed a PDU with a bad CRC-32 on whenever its total length agreed. Such a PDU is now dropped.
