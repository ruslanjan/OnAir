// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-NIP (ETSI TS 103 876): a DVB-S2 carrier whose BB frames carry GSE-Lite (or GSE, or GSE-HEM) with IP multicast.
//! [`NipStack`] reads the announcement channel (FLUTE on 224.0.23.14:3937, TSI 0): the Network Information File, the
//! Service Information File, DVB-I service lists and the multicast gateway configuration; the FLUTE sessions the gateway
//! configuration names are received too and their files kept. [`NipReceiver`] is the engine mode on top of the
//! demodulator. Not covered: ROUTE sessions, IPv6 multicast, ROHC, AL-FEC other than FEC encoding id 0, DASH playback.

pub mod flute;
pub mod meta;

use crate::demod::{BbFrame, Demod, DemodSink};
use crate::ip::BbIp;
use crate::receiver::{constellation_image, describe, level_db};
use crate::s2::tx::{FieldSource, S2Tx, S2TxConfig};
use crate::signal::{Signal, SignalConfig};
use flute::{AlcFile, AlcParams, FluteFileInfo, FluteReceiver, FluteSender};
use meta::*;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::collections::BTreeMap;

pub const DVBNIP: ModeId = ModeId("dvbnip");
pub const ANNOUNCE_GROUP: [u8; 4] = [224, 0, 23, 14];
pub const ANNOUNCE_PORT: u16 = 3937;
const MAX_SESSIONS: usize = 64;

fn kind_of_type(ty: &str) -> &'static str {
    let t = ty.to_ascii_lowercase();
    if t.contains("dvb-nip-nif") {
        "nif"
    } else if t.contains("dvb-nip-sif") {
        "sif"
    } else if t.contains("dvbisl") {
        "servicelist"
    } else if t.contains("dvb-mabr-session-configuration") {
        "gateway"
    } else if t.contains("dvb-i-slep") {
        "slep"
    } else if t.contains("dash+xml") {
        "mpd"
    } else if t.contains("mp4") || t.contains("m4s") {
        "segment"
    } else {
        ""
    }
}

/// One FLUTE session being received.
pub struct Session {
    /// "announcement" or "group:port".
    pub name: String,
    pub group: String,
    pub source: String,
    pub port: u16,
    pub announcement: bool,
    pub flute: FluteReceiver,
}

/// Something the NIP layer found.
#[derive(Clone, Debug)]
pub enum NipEvent {
    /// The announcement channel appeared (or its source changed: another NIP stream).
    Announcement {
        source: String,
        changed: bool,
    },
    /// A complete file of a session; `kind` "nif", "sif", "servicelist", "gateway", "slep", "mpd", "segment" or "".
    File {
        session: String,
        info: FluteFileInfo,
        kind: &'static str,
        data: Vec<u8>,
    },
    Nif(Nif),
    ServiceList(DvbiServiceList),
}

/// IP packets in, the DVB-NIP documents and files out.
#[derive(Default)]
pub struct NipStack {
    pub sessions: BTreeMap<String, Session>,
    pub nif: Option<Nif>,
    pub sif: Option<Sif>,
    /// By Content-Location.
    pub lists: BTreeMap<String, DvbiServiceList>,
    pub gateway: GatewayConfig,
    pub announce_source: String,
    pub stream_changes: u64,
    pub udp: u64,
    /// Kinds of the complete files, by (session, TOI).
    pub kinds: BTreeMap<(String, u64), &'static str>,
    events: Vec<NipEvent>,
}

// ------------------------------------------------------------------ the test stream
fn noise_bytes(n: usize, seed: u32) -> Vec<u8> {
    let mut s = seed.wrapping_mul(2654435761).wrapping_add(1);
    (0..n)
        .map(|_| {
            s = s.wrapping_mul(1664525).wrapping_add(1013904223);
            (s >> 24) as u8
        })
        .collect()
}

/// A datagram of the carousel.
#[derive(Clone, Debug)]
pub struct NipDatagram {
    pub src: [u8; 4],
    pub dst: [u8; 4],
    pub sport: u16,
    pub dport: u16,
    pub payload: Vec<u8>,
}

/// The documents of a small NIP stream for tests: one network, two services, three FLUTE sessions: the announcement
/// channel (TSI 0), a gateway configuration session (TSI 1, named by the bootstrap document) whose file names the media
/// session (TSI 2) with a DASH manifest and segments.
pub struct NipTestStream {
    pub nif: Nif,
    pub sif: Sif,
    pub list: DvbiServiceList,
    pub bootstrap: GatewayConfig,
    pub config: GatewayConfig,
    pub announce: Vec<AlcFile>,
    pub config_files: Vec<AlcFile>,
    pub media_files: Vec<AlcFile>,
}

pub const ANN_SOURCE: [u8; 4] = [10, 20, 0, 1];
pub const CFG_SOURCE: [u8; 4] = [10, 20, 0, 2];
pub const CFG_GROUP: [u8; 4] = [232, 98, 1, 1];
pub const CFG_PORT: u16 = 9999;
pub const MEDIA_SOURCE: [u8; 4] = [10, 20, 0, 3];
pub const MEDIA_GROUP: [u8; 4] = [232, 98, 2, 1];
pub const MEDIA_PORT: u16 = 10000;

fn dotted(a: [u8; 4]) -> String {
    format!("{}.{}.{}.{}", a[0], a[1], a[2], a[3])
}

/// The datagrams of one cycle of the three sessions.
pub fn carousel_datagrams(t: &NipTestStream, fdt_first: bool) -> Vec<NipDatagram> {
    let mut out = Vec::new();
    let mut add = |files: &[AlcFile], tsi: u64, src: [u8; 4], dst: [u8; 4], port: u16| {
        let mut s = FluteSender::new(AlcParams {
            tsi,
            ..Default::default()
        });
        s.files = files.to_vec();
        for p in s.cycle(fdt_first) {
            out.push(NipDatagram {
                src,
                dst,
                sport: 4000,
                dport: port,
                payload: p,
            });
        }
    };
    add(&t.announce, 0, ANN_SOURCE, ANNOUNCE_GROUP, ANNOUNCE_PORT);
    add(&t.config_files, 1, CFG_SOURCE, CFG_GROUP, CFG_PORT);
    add(&t.media_files, 2, MEDIA_SOURCE, MEDIA_GROUP, MEDIA_PORT);
    out
}

/// Data fields of GSE-Lite (whole PDUs, no label, never fragmented) cycling through the datagrams for ever.
pub fn gse_lite_carousel(d: Vec<NipDatagram>) -> FieldSource {
    let ip: Vec<Vec<u8>> = d
        .iter()
        .map(|x| crate::ip::build_udp_v4(x.src, x.dst, x.sport, x.dport, &x.payload, true))
        .filter(|p| p.len() + 2 <= 4095)
        .collect();
    let mut pos = 0usize;
    Box::new(move |bytes| {
        let mut out = Vec::with_capacity(bytes);
        if ip.is_empty() {
            out.resize(bytes, 0);
            return out;
        }
        loop {
            let p = &ip[pos % ip.len()];
            let body = 2 + p.len();
            if out.len() + 2 + body > bytes {
                break;
            }
            let h: u16 = 0x8000 | 0x4000 | (2 << 12) | body as u16;
            out.extend_from_slice(&h.to_be_bytes());
            out.extend_from_slice(&[0x08, 0x00]);
            out.extend_from_slice(p);
            pos += 1;
        }
        out.resize(bytes, 0);
        out
    })
}

/// The DVB-NIP test signal: the test stream in GSE-Lite on DVB-S2 QPSK 2/3 at `symbol_rate`.
pub fn nip_signal(c: SignalConfig) -> Signal {
    let mut tx = S2Tx::new(
        S2TxConfig {
            roll_off: c.roll_off,
            ..Default::default()
        },
        None,
        Some(gse_lite_carousel(carousel_datagrams(
            &make_test_stream(),
            true,
        ))),
    );
    Signal::new(c, Box::new(move |o| tx.generate(o)))
}

pub struct NipGen {
    sig: Signal,
}

impl Generator for NipGen {
    fn mode(&self) -> ModeId {
        DVBNIP
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}

/// The mode's test signal: 2 Msym/s, Es/N0 15 dB, 40 kHz off the centre.
pub fn generator() -> Box<dyn Generator> {
    Box::new(NipGen {
        sig: nip_signal(SignalConfig {
            sample_rate: crate::receiver::RATE,
            symbol_rate: 2e6,
            esn0_db: 15.0,
            cfo_hz: 40e3,
            seed: 21,
            ..Default::default()
        }),
    })
}

// ------------------------------------------------------------------ the engine mode
struct Sink<'a> {
    ip: &'a mut BbIp,
    nip: &'a mut NipStack,
    scratch: Vec<Vec<u8>>,
}

impl DemodSink for Sink<'_> {
    fn bbframe(&mut self, f: &BbFrame) {
        self.scratch.clear();
        self.ip.frame(f, &mut self.scratch);
        for p in self.scratch.drain(..) {
            self.nip.ip(&p);
        }
    }
    fn frame_lost(&mut self) {
        self.ip.discontinuity();
    }
}

/// The DVB-NIP receiver.
pub struct NipReceiver {
    demod: Demod,
    ip: BbIp,
    nip: NipStack,
    level: f32,
    announced: String,
    decodes: u64,
    since_image: f64,
    since_table: f64,
    symbol_rate_k: f64,
    isi: i64,
    pl_code: i64,
}

impl Default for NipReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl NipReceiver {
    pub fn new() -> Self {
        let mut demod = Demod::new(crate::receiver::RATE);
        demod.set_standard(crate::demod::Standard::DvbS2);
        NipReceiver {
            demod,
            ip: BbIp::new(),
            nip: NipStack::new(),
            level: -120.0,
            announced: String::new(),
            decodes: 0,
            since_image: 0.0,
            since_table: 0.0,
            symbol_rate_k: 0.0,
            isi: -1,
            pl_code: 0,
        }
    }

    pub fn stack(&self) -> &NipStack {
        &self.nip
    }

    fn tables(&self) -> Vec<TableOut> {
        let n = &self.nip;
        let mut t = Vec::new();
        let mut rows = Vec::new();
        for l in n.lists.values() {
            for s in &l.services {
                rows.push(vec![
                    s.name.clone(),
                    s.provider.clone(),
                    l.name.clone(),
                    s.uri.clone(),
                ]);
            }
        }
        t.push(TableOut {
            key: "services".into(),
            title: "DVB-I services".into(),
            columns: vec![
                "Service".into(),
                "Provider".into(),
                "List".into(),
                "Manifest".into(),
            ],
            rows,
        });
        let mut rows = Vec::new();
        for s in n.sessions.values() {
            for f in s.flute.files().into_iter().take(256) {
                let kind = n.kinds.get(&(s.name.clone(), f.toi)).copied().unwrap_or("");
                rows.push(vec![
                    s.name.clone(),
                    f.toi.to_string(),
                    f.location.clone(),
                    f.ty.clone(),
                    kind.into(),
                    f.length.to_string(),
                    if f.complete {
                        "complete".into()
                    } else {
                        format!("{}/{}", f.symbols_have, f.symbols_total)
                    },
                ]);
            }
        }
        t.push(TableOut {
            key: "files".into(),
            title: "FLUTE files".into(),
            columns: [
                "Session", "TOI", "Location", "Type", "Kind", "Bytes", "State",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        if let Some(nif) = &n.nif {
            let mut rows = Vec::new();
            for w in &nif.networks {
                for s in &w.streams {
                    rows.push(vec![
                        format!("{}{}", w.name, if w.actual { " (this)" } else { "" }),
                        w.orbital_position.map_or(String::new(), |p| {
                            format!("{:.1}°{}", p.abs(), if p < 0.0 { "W" } else { "E" })
                        }),
                        s.link_layer.clone(),
                        format!("{:.0} kHz {}", s.frequency_khz, s.polarization),
                        format!("{} {} {:.0} ks/s", s.modulation, s.fec, s.symbol_rate_ks),
                        s.provider_name.clone(),
                    ]);
                }
            }
            t.push(TableOut {
                key: "networks".into(),
                title: "NIP networks".into(),
                columns: [
                    "Network",
                    "Position",
                    "Link layer",
                    "Frequency",
                    "Delivery",
                    "Provider",
                ]
                .iter()
                .map(|s| s.to_string())
                .collect(),
                rows,
            });
        }
        t
    }
}

mod make_test_stream;
mod nip_receiver;
pub use make_test_stream::*;

#[cfg(test)]
mod tests;
