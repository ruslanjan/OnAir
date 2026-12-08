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
use onair_core::{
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

impl NipStack {
    pub fn new() -> Self {
        Self::default()
    }

    /// What happened since the last call.
    pub fn take_events(&mut self) -> Vec<NipEvent> {
        std::mem::take(&mut self.events)
    }

    fn push_event(&mut self, e: NipEvent) {
        if self.events.len() < 1024 {
            self.events.push(e);
        }
    }

    fn clear_docs(&mut self) {
        self.sessions.clear();
        self.kinds.clear();
        self.lists.clear();
        self.nif = None;
        self.sif = None;
        self.gateway = GatewayConfig::default();
    }

    /// One whole IP packet.
    pub fn ip(&mut self, pkt: &[u8]) {
        let Some(info) = crate::ip::parse_ip(pkt) else {
            return;
        };
        if info.v6 {
            return;
        }
        let Some((_, dport, payload)) = crate::ip::udp_payload(pkt, &info) else {
            return;
        };
        self.udp += 1;
        let group = crate::ip::addr_string(&info.dst, false);
        let src = crate::ip::addr_string(&info.src, false);
        let name = if dport == ANNOUNCE_PORT && info.dst[..4] == ANNOUNCE_GROUP {
            if self.announce_source != src {
                let changed = !self.announce_source.is_empty();
                if changed {
                    self.stream_changes += 1;
                    self.clear_docs();
                }
                self.announce_source = src.clone();
                self.push_event(NipEvent::Announcement {
                    source: src.clone(),
                    changed,
                });
            }
            if !self.sessions.contains_key("announcement") {
                self.sessions.insert(
                    "announcement".into(),
                    Session {
                        name: "announcement".into(),
                        group: group.clone(),
                        source: src,
                        port: dport,
                        announcement: true,
                        flute: FluteReceiver::new(Some(0)),
                    },
                );
            }
            "announcement".to_string()
        } else {
            let Some(g) = self.gateway.sessions.iter().find(|g| {
                g.group == group && g.port == dport && g.protocol.eq_ignore_ascii_case("flute")
            }) else {
                return;
            };
            let name = format!("{group}:{dport}");
            if !self.sessions.contains_key(&name) {
                if self.sessions.len() >= MAX_SESSIONS {
                    return;
                }
                let tsi = g.tsi;
                self.sessions.insert(
                    name.clone(),
                    Session {
                        name: name.clone(),
                        group,
                        source: src,
                        port: dport,
                        announcement: false,
                        flute: FluteReceiver::new(tsi),
                    },
                );
            }
            name
        };
        let files = match self.sessions.get_mut(&name) {
            Some(s) => {
                s.flute.push(payload);
                s.flute.take_files()
            }
            None => return,
        };
        for f in files {
            self.file_done(&name, f.info, f.data);
        }
    }

    fn file_done(&mut self, session: &str, info: FluteFileInfo, data: Vec<u8>) {
        let mut kind = kind_of_type(&info.ty);
        let xml_type = info.ty.to_ascii_lowercase().contains("xml");
        let text = std::str::from_utf8(&data).ok();
        if (kind.is_empty() || xml_type)
            && kind != "mpd"
            && data.len() < (4 << 20)
            && let Some(k) = text.map(document_kind).filter(|k| !k.is_empty())
        {
            kind = k;
        }
        if self.kinds.len() < 4096 {
            self.kinds.insert((session.to_string(), info.toi), kind);
        }
        let text = text.unwrap_or("");
        match kind {
            "nif" => {
                if let Some(x) = parse_nif(text) {
                    if self.nif.as_ref() != Some(&x) {
                        self.push_event(NipEvent::Nif(x.clone()));
                    }
                    self.nif = Some(x);
                }
            }
            "sif" => self.sif = parse_sif(text).or(self.sif.take()),
            "servicelist" => {
                if let Some(x) = parse_service_list(text) {
                    let key = if info.location.is_empty() {
                        x.name.clone()
                    } else {
                        info.location.clone()
                    };
                    if self.lists.get(&key) != Some(&x) {
                        self.push_event(NipEvent::ServiceList(x.clone()));
                    }
                    if self.lists.len() < 64 || self.lists.contains_key(&key) {
                        self.lists.insert(key, x);
                    }
                }
            }
            "gateway" => {
                if let Some(x) = parse_gateway_config(text) {
                    for g in x.sessions {
                        let ss = &mut self.gateway.sessions;
                        match ss
                            .iter()
                            .position(|o| o.group == g.group && o.port == g.port)
                        {
                            Some(i) => ss[i] = g,
                            None if ss.len() < MAX_SESSIONS => ss.push(g),
                            None => {}
                        }
                    }
                }
            }
            _ => {}
        }
        self.push_event(NipEvent::File {
            session: session.to_string(),
            info,
            kind,
            data,
        });
    }

    /// The latest complete file of that Content-Location, any session.
    pub fn file_data(&self, location: &str) -> Option<&[u8]> {
        self.sessions
            .values()
            .find_map(|s| s.flute.file_data(location))
    }

    /// Services in all the service lists.
    pub fn service_count(&self) -> usize {
        self.lists.values().map(|l| l.services.len()).sum()
    }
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

pub fn make_test_stream() -> NipTestStream {
    let stream = |link: &str, prov: &str, carrier: i64, svc: i64| NifStream {
        link_layer: link.into(),
        provider_name: prov.into(),
        carrier_id: carrier,
        link_id: 0,
        service_id: svc,
        isi: 0,
        ..Default::default()
    };
    let mut a = stream("GSE-Lite", "Test A", 1021, 0);
    a.s2x = true;
    a.receiver_profiles = "Broadcast services".into();
    a.s2x_mode = "S2X".into();
    a.frequency_khz = 1152300.0;
    a.polarization = "horizontal".into();
    a.roll_off = 0.25;
    a.symbol_rate_ks = 22000.0;
    let mut b = stream("TS", "Test B", 1028, 100);
    b.bootstrap = true;
    b.bootstrap_type = "Physical Network".into();
    b.bootstrap_status = "Active".into();
    b.frequency_khz = 1162700.0;
    b.polarization = "vertical".into();
    b.modulation = "8PSK".into();
    b.roll_off = 0.25;
    b.symbol_rate_ks = 30000.0;
    b.fec = "5/6".into();
    let mut c = stream("GSE-Lite", "", 500, 0);
    c.frequency_khz = 1000000.0;
    c.polarization = "horizontal".into();
    c.modulation = "QPSK".into();
    c.fec = "3/4".into();
    c.symbol_rate_ks = 27500.0;
    c.isi = -1;
    let nif = Nif {
        version: "2024-09-01T10:00:00Z".into(),
        ty: "Physical Network".into(),
        networks: vec![
            NifNetwork {
                actual: true,
                ty: "Satellite".into(),
                name: "TestSat".into(),
                provider_name: "OnAir Test".into(),
                orbital_position: Some(19.2),
                network_id: 1,
                streams: vec![a, b],
            },
            NifNetwork {
                actual: false,
                ty: "Satellite".into(),
                name: "Other".into(),
                provider_name: "Other Op".into(),
                orbital_position: Some(-13.0),
                network_id: 318,
                streams: vec![c],
            },
        ],
    };
    let sif = Sif {
        version: "2024-09-01T10:00:00Z".into(),
        provider_name: "OnAir Test".into(),
        streams: vec![SifStream {
            network_id: 1,
            carrier_id: 1021,
            link_id: 0,
            service_id: 0,
            uris: vec![
                "https://dvb.gw/test.example/list.xml".into(),
                "https://dvb.gw/test.example/one.mpd".into(),
            ],
            applications: vec!["https://dvb.gw/test.example/app.xml".into()],
        }],
    };
    let list = DvbiServiceList {
        name: "Test FTA".into(),
        provider: "OnAir Test".into(),
        version: "1".into(),
        services: (1..=2)
            .map(|i| DvbiService {
                unique_id: format!("tag:test.example,2024:svc{i}"),
                name: if i == 1 { "Test One HD" } else { "Test Two" }.into(),
                display_name: if i == 1 { "Test One HD" } else { "Test Two" }.into(),
                provider: "Test Provider".into(),
                source_type: "urn:dvb:metadata:source:dvb-dash".into(),
                uri: format!(
                    "https://dvb.gw/test.example/{}.mpd",
                    if i == 1 { "one" } else { "two" }
                ),
                service_type: "urn:dvb:metadata:cs:ServiceTypeCS:2019:linear".into(),
            })
            .collect(),
    };
    let cfg = GwSession {
        protocol: "FLUTE".into(),
        source: dotted(CFG_SOURCE),
        group: dotted(CFG_GROUP),
        port: CFG_PORT,
        tsi: Some(1),
        max_bitrate: 200_000,
        gateway_config: true,
    };
    let med = GwSession {
        protocol: "FLUTE".into(),
        source: dotted(MEDIA_SOURCE),
        group: dotted(MEDIA_GROUP),
        port: MEDIA_PORT,
        tsi: Some(2),
        max_bitrate: 3_000_000,
        gateway_config: false,
    };
    let bootstrap = GatewayConfig {
        sessions: vec![cfg.clone()],
    };
    let config = GatewayConfig {
        sessions: vec![cfg, med],
    };
    let file = |v: &Vec<AlcFile>, loc: &str, ty: &str, data: Vec<u8>, e: u32, b: u32| AlcFile {
        location: loc.into(),
        ty: ty.into(),
        toi: v.len() as u64 + 1,
        data,
        e,
        b,
        md5: true,
    };
    let mut announce = Vec::new();
    for (loc, ty, data) in [
        (
            "urn:dvb:metadata:cs:NativeIPMulticastTransportObjectTypeCS:2023:bootstrap",
            TYPE_GATEWAY_CONFIG,
            build_gateway_config(&bootstrap),
        ),
        (
            "urn:dvb:metadata:nativeip:NetworkInformationFile",
            TYPE_NIF,
            build_nif(&nif),
        ),
        (
            "urn:dvb:metadata:nativeip:ServiceInformationFile",
            TYPE_SIF,
            build_sif(&sif),
        ),
        (
            "https://dvb.gw/test.example/list.xml",
            TYPE_SERVICE_LIST,
            build_service_list(&list),
        ),
    ] {
        let f = file(&announce, loc, ty, data.into_bytes(), 0, 0);
        announce.push(f);
    }
    let mut config_files = Vec::new();
    let f = file(
        &config_files,
        "urn:dvb:metadata:cs:MulticastTransportObjectTypeCS:2021:gateway-configuration",
        TYPE_GATEWAY_CONFIG,
        build_gateway_config(&config).into_bytes(),
        0,
        0,
    );
    config_files.push(f);
    let mut media_files = Vec::new();
    let f = file(
        &media_files,
        "https://dvb.gw/test.example/one.mpd",
        "application/dash+xml",
        b"<?xml version=\"1.0\"?>\n<MPD xmlns=\"urn:mpeg:dash:schema:mpd:2011\" type=\"dynamic\" profiles=\"urn:dvb:dash:profile:dvb-dash:2014\"><Period id=\"1\"><AdaptationSet mimeType=\"video/mp4\"/></Period></MPD>\n".to_vec(),
        0,
        0,
    );
    media_files.push(f);
    let f = file(
        &media_files,
        "https://dvb.gw/test.example/one/init.mp4",
        "video/mp4",
        noise_bytes(6100, 11),
        0,
        0,
    );
    media_files.push(f);
    // three source blocks
    let f = file(
        &media_files,
        "https://dvb.gw/test.example/one/seg1.m4s",
        "video/mp4",
        noise_bytes(26000, 12),
        1000,
        9,
    );
    media_files.push(f);
    NipTestStream {
        nif,
        sif,
        list,
        bootstrap,
        config,
        announce,
        config_files,
        media_files,
    }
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

impl Receiver for NipReceiver {
    fn mode(&self) -> ModeId {
        DVBNIP
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let db = level_db(iq);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        let mut sink = Sink {
            ip: &mut self.ip,
            nip: &mut self.nip,
            scratch: Vec::new(),
        };
        self.demod.process(iq, &mut sink);
        let s = self.demod.status();
        let d = describe(&s);
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            self.decodes += 1;
            out.decodes.push(
                Decode::new(DVBNIP, format!("Signal: {d}"))
                    .field("symbol_rate", format!("{:.0}", s.symbol_rate))
                    .field("modcod", &s.modcod),
            );
        }
        for e in self.nip.take_events() {
            let dec = match e {
                NipEvent::Announcement { source, changed } => Decode::new(
                    DVBNIP,
                    if changed {
                        format!(
                            "Announcement channel source changed to {source} (another NIP stream)"
                        )
                    } else {
                        format!("Announcement channel found, source {source}")
                    },
                )
                .field("source", source),
                NipEvent::File {
                    session,
                    info,
                    kind,
                    ..
                } => Decode::new(
                    DVBNIP,
                    format!(
                        "File {} ({}, {} bytes)",
                        if info.location.is_empty() {
                            format!("TOI {}", info.toi)
                        } else {
                            info.location.clone()
                        },
                        if kind.is_empty() {
                            info.ty.as_str()
                        } else {
                            kind
                        },
                        info.length
                    ),
                )
                .field("session", session)
                .field("toi", info.toi)
                .field("location", &info.location)
                .field("type", &info.ty)
                .field("kind", kind)
                .field("bytes", info.length)
                .field(
                    "md5",
                    match info.md5 {
                        Some(true) => "ok",
                        Some(false) => "bad",
                        None => "none",
                    },
                ),
                NipEvent::Nif(n) => Decode::new(
                    DVBNIP,
                    format!(
                        "Network information: {}",
                        n.networks
                            .iter()
                            .map(|w| format!("{} ({} streams)", w.name, w.streams.len()))
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                )
                .field("version", &n.version),
                NipEvent::ServiceList(l) => Decode::new(
                    DVBNIP,
                    format!(
                        "Service list {}: {}",
                        l.name,
                        l.services
                            .iter()
                            .map(|s| s.name.as_str())
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                )
                .field("provider", &l.provider)
                .field("services", l.services.len()),
            };
            self.decodes += 1;
            out.decodes.push(dec);
        }
        let dt = iq.len() as f64 / crate::receiver::RATE;
        self.since_image += dt;
        self.since_table += dt;
        if self.since_image >= 0.5 && !self.demod.cells().is_empty() {
            self.since_image = 0.0;
            out.images
                .push(constellation_image(self.demod.cells(), "Constellation"));
        }
        if self.since_table >= 1.0 {
            self.since_table = 0.0;
            out.tables.extend(self.tables());
        }
    }

    fn status(&self) -> RxStatus {
        let s = self.demod.status();
        let n = &self.nip;
        let text = format!(
            "DVB-NIP: {}  {:.3} Msym/s  IP packets {}  files {}  services {}",
            if !n.announce_source.is_empty() {
                "announcement found"
            } else if s.locked {
                "locked, no announcement yet"
            } else {
                "searching"
            },
            s.symbol_rate / 1e6,
            self.ip.stats.packets,
            n.sessions
                .values()
                .map(|x| x.flute.stats().files_complete)
                .sum::<u64>(),
            n.service_count()
        );
        RxStatus {
            locked: s.locked,
            level_db: self.level,
            snr_db: s.snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.demod.reset();
        self.ip = BbIp::new();
        self.nip = NipStack::new();
        self.announced.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "symbol_rate",
                "Symbol rate, ksym/s (0: automatic)",
                self.symbol_rate_k,
                0.0,
                10_000.0,
            ),
            Param::int("isi", "Input stream (-1: the first)", self.isi, -1, 255),
            Param::int("pl_code", "PL scrambling code", self.pl_code, 0, 262_142),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let Some(p) = self.params().into_iter().find(|p| p.key == key) else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        };
        p.kind.check(value)?;
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| Error::Format(value.into()))?;
        match key {
            "symbol_rate" => {
                self.symbol_rate_k = v;
                self.demod.set_symbol_rate((v > 0.0).then_some(v * 1e3));
            }
            "isi" => {
                self.isi = v as i64;
                self.demod
                    .set_isi((self.isi >= 0).then_some(self.isi as u8));
            }
            _ => {
                self.pl_code = v as i64;
                self.demod.set_pl_code(self.pl_code as u32);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn documents_round_trip() {
        let t = make_test_stream();
        assert_eq!(parse_nif(&build_nif(&t.nif)), Some(t.nif.clone()));
        assert_eq!(parse_sif(&build_sif(&t.sif)), Some(t.sif.clone()));
        assert_eq!(
            parse_service_list(&build_service_list(&t.list)),
            Some(t.list.clone())
        );
        assert_eq!(
            parse_gateway_config(&build_gateway_config(&t.config)),
            Some(t.config.clone())
        );
        assert_eq!(document_kind(&build_nif(&t.nif)), "nif");
        assert_eq!(document_kind("<x"), "");
        assert!(parse_nif("<!DOCTYPE a [<!ENTITY b \"c\">]><NetworkInformationFile/>").is_none());
    }

    /// The IP layer alone: two carousel cycles (the first one losing every fifth datagram) give every file of the
    /// three sessions, the NIF and the service list.
    #[test]
    fn stack_from_datagrams() {
        let t = make_test_stream();
        let dg = carousel_datagrams(&t, false);
        let mut n = NipStack::new();
        for cycle in 0..3 {
            for (i, d) in dg.iter().enumerate() {
                if cycle == 0 && i % 5 == 0 {
                    continue;
                }
                n.ip(&crate::ip::build_udp_v4(
                    d.src, d.dst, d.sport, d.dport, &d.payload, true,
                ));
            }
        }
        let ev = n.take_events();
        let files: Vec<String> = ev
            .iter()
            .filter_map(|e| match e {
                NipEvent::File { info, .. } => Some(info.location.clone()),
                _ => None,
            })
            .collect();
        assert_eq!(files.len(), 4 + 1 + 3, "{files:?}");
        assert_eq!(n.nif.as_ref(), Some(&t.nif));
        assert_eq!(n.service_count(), 2);
        for f in t
            .media_files
            .iter()
            .chain(&t.announce)
            .chain(&t.config_files)
        {
            assert_eq!(
                n.file_data(&f.location),
                Some(&f.data[..]),
                "{}",
                f.location
            );
        }
    }
}
