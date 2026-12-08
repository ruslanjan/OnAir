// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ATSC 3.0 receiver: synchronisation, frame decoding, the convolutional time de-interleaver and FEC blocks that
//! straddle two frames, baseband packets, ALP, IPv4/UDP, the low level signalling (SLT, AEAT), the ROUTE service
//! layer of the chosen service, and its media remuxed to an MPEG-2 transport stream for the TV front end (services,
//! player, recording). After `core/src/atsc3/atsc3_receiver.cpp` and `atsc3_rx.cpp`.

use crate::alp::{
    ALP_COMPRESSED_IP, ALP_IPV4, ALP_SIGNALING, ALP_TS, AlpPacket, AlpReassembler, parse_lmt,
};
use crate::bb::parse_bb_header;
use crate::bicm::{Bicm, bicm_for};
use crate::bootstrap::Bootstrap;
use crate::frame::{FramePlp, FrameResult, PlpResult, decode_frame, plp_bicm};
use crate::ip::{
    AeatAlert, IpReceiver, LLS_ADDRESS, LLS_PORT, SltService, UdpDatagram, ip_to_string,
    parse_aeat, parse_lls_all,
};
use crate::remux::Remux;
use crate::route::{RouteComponent, RouteObject, RouteService};
use crate::sync::{CutFrame, Sync};
use crate::ti::CtiDeinterleaver;
use crate::util::{C32, c32};
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, ParamKind, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use onair_mode_tvcore::TvFrontEnd;
use onair_mode_tvcore::ts::{TS_PACKET, TsSink};
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

pub const ATSC3: ModeId = ModeId("atsc_3_0");
/// 6.912 Msamples/s: the post-bootstrap rate of a 6 MHz channel (bsr coefficient 2).
pub const RATE: f64 = 6_912_000.0;

struct CtiPlp {
    rows: usize,
    cfg: FramePlp,
    deint: CtiDeinterleaver,
    deint_w: CtiDeinterleaver,
    bicm: Arc<Bicm>,
    pushed: i64,
    out_pos: i64,
    next_block: i64,
    buf: Vec<C32>,
    buf_w: Vec<f32>,
}

#[derive(Clone, Debug, Default)]
pub struct PlpInfo {
    pub id: u32,
    pub modulation: u32,
    pub cod: u32,
    pub fec_type: u32,
    pub ti: &'static str,
    pub blocks: usize,
    pub blocks_ok: usize,
}

#[derive(Clone, Debug, Default)]
pub struct FrameInfo {
    pub fft: usize,
    pub guard: usize,
    pub sp_pattern: usize,
    pub symbols: usize,
    pub preamble_symbols: usize,
    pub bsid: u32,
    pub minor_version: u32,
    pub plps: Vec<PlpInfo>,
}

/// Counters.
#[derive(Clone, Debug, Default)]
pub struct RxStats {
    pub frames: u64,
    pub frames_failed: u64,
    pub blocks: u64,
    pub blocks_bad: u64,
    pub bb_packets: u64,
    pub alp_packets: u64,
    pub alp_ts: u64,
    pub udp: u64,
    pub lls_tables: u64,
    pub lmt_tables: u64,
    pub route_objects: u64,
    pub ts_packets: u64,
}

/// What the tests read: the objects and tables as they came out.
#[derive(Default)]
pub struct RxLog {
    pub objects: Vec<RouteObject>,
    pub lls: Vec<(u8, String)>,
    pub alp: Vec<AlpPacket>,
}

pub struct Atsc3Receiver {
    rate: f64,
    sync: Sync,
    fe: TvFrontEnd,
    cti: HashMap<u32, CtiPlp>,
    straddle: HashMap<u32, (Vec<C32>, Vec<f32>)>,
    reasm: HashMap<u32, AlpReassembler>,
    ip: IpReceiver,
    lls: BTreeMap<u8, Vec<SltService>>,
    services: Vec<SltService>,
    alerts: Vec<AeatAlert>,
    want: u32,
    selected: Option<u32>,
    route: Option<RouteService>,
    remux: Option<Remux>,
    last_init: HashMap<u32, Vec<u8>>,
    comp_ids: HashMap<(u32, u16, u32), u32>,
    ts_seen: u32,
    saw_ts: bool,
    pub stats: RxStats,
    info: FrameInfo,
    snr_db: Option<f32>,
    level: f32,
    announced: BTreeMap<String, String>,
    pending: Vec<Decode>,
    since_tables: f64,
    last_tables: Vec<TableOut>,
    decodes: u64,
    log: Option<RxLog>,
    clean: Vec<C32>,
}

impl Atsc3Receiver {
    pub fn new(rate: f64) -> Self {
        Atsc3Receiver {
            rate,
            sync: Sync::new(rate),
            fe: TvFrontEnd::new(ATSC3),
            cti: HashMap::new(),
            straddle: HashMap::new(),
            reasm: HashMap::new(),
            ip: IpReceiver::default(),
            lls: BTreeMap::new(),
            services: Vec::new(),
            alerts: Vec::new(),
            want: 0,
            selected: None,
            route: None,
            remux: None,
            last_init: HashMap::new(),
            comp_ids: HashMap::new(),
            ts_seen: 0,
            saw_ts: false,
            stats: RxStats::default(),
            info: FrameInfo::default(),
            snr_db: None,
            level: -120.0,
            announced: BTreeMap::new(),
            pending: Vec::new(),
            since_tables: 1.0,
            last_tables: Vec::new(),
            decodes: 0,
            log: None,
            clean: Vec::new(),
        }
    }

    /// Keep what comes out for the tests ([`Atsc3Receiver::take_log`]).
    pub fn set_logging(&mut self, on: bool) {
        self.log = on.then(RxLog::default);
    }

    pub fn take_log(&mut self) -> RxLog {
        self.log.as_mut().map(std::mem::take).unwrap_or_default()
    }

    pub fn services(&self) -> &[SltService] {
        &self.services
    }

    pub fn selected(&self) -> Option<u32> {
        self.selected
    }

    pub fn components(&self) -> Vec<RouteComponent> {
        self.route
            .as_ref()
            .map(|r| r.components.clone())
            .unwrap_or_default()
    }

    pub fn sync_stats(&self) -> crate::sync::SyncStats {
        self.sync.stats
    }

    pub fn frontend(&self) -> &TvFrontEnd {
        &self.fe
    }

    pub fn alerts(&self) -> &[AeatAlert] {
        &self.alerts
    }

    fn announce(&mut self, key: String, d: Decode, sig: String) {
        if self.announced.get(&key) == Some(&sig) || self.announced.len() > 4096 {
            return;
        }
        self.announced.insert(key, sig);
        self.decodes += 1;
        self.pending.push(d);
    }

    // ---- physical layer to baseband packets

    fn lost_samples(&mut self) {
        self.cti.clear();
        self.straddle.clear();
        for r in self.reasm.values_mut() {
            r.reset();
        }
        self.fe.mark_loss();
    }

    fn run_cti(&mut self, p: &PlpResult) -> PlpResult {
        let mut out = PlpResult {
            id: p.id,
            cfg: p.cfg.clone(),
            noise: p.noise,
            ..Default::default()
        };
        let Some(ci) = &p.cti else { return out };
        if ci.rows <= 1 || ci.cells.is_empty() {
            return out;
        }
        let have_w = ci.weights.len() == ci.cells.len();
        let fresh = match self.cti.get(&p.id) {
            Some(c) => {
                c.rows != ci.rows || c.cfg != p.cfg || c.deint.row() != ci.start_row % c.rows
            }
            None => true,
        };
        if fresh {
            let Some(bicm) = plp_bicm(&p.cfg).and_then(bicm_for) else {
                return out;
            };
            self.cti.insert(
                p.id,
                CtiPlp {
                    rows: ci.rows,
                    cfg: p.cfg.clone(),
                    deint: CtiDeinterleaver::new(ci.rows, ci.start_row),
                    deint_w: CtiDeinterleaver::new(ci.rows, ci.start_row),
                    bicm,
                    pushed: 0,
                    out_pos: 0,
                    next_block: -1,
                    buf: Vec::new(),
                    buf_w: Vec::new(),
                },
            );
        }
        let Some(c) = self.cti.get_mut(&p.id) else {
            return out;
        };
        let cb = c.bicm.cells() as i64;
        let lat = c.deint.latency() as i64;
        let rows = c.rows as i64;
        let fbs = ci.fec_block_start as i64;
        let row0 = ci.start_row as i64 % rows;
        let c_start = fbs - rows * ((row0 + fbs % rows) % rows);
        if c_start >= 0 {
            let pos = c.pushed + c_start + lat;
            if c.next_block < 0 || (pos - c.next_block) % cb != 0 {
                c.next_block = pos;
            }
        }
        let pmax = c
            .bicm
            .constellation()
            .iter()
            .map(|v| v.norm_sqr())
            .fold(0f32, f32::max);
        let reach = pmax.sqrt() + 3.0 * p.noise.max(0.0).sqrt();
        let lim = (2.0 * pmax).max(reach * reach);
        for (i, &x) in ci.cells.iter().enumerate() {
            let x = if x.norm_sqr() <= lim {
                x
            } else {
                c32(0.0, 0.0)
            };
            c.buf.push(c.deint.push(x));
            let w = if x == c32(0.0, 0.0) || !have_w {
                if have_w { 0.0 } else { 1.0 }
            } else {
                ci.weights[i]
            };
            c.buf_w.push(c.deint_w.push(c32(w, 0.0)).re);
        }
        c.pushed += ci.cells.len() as i64;
        let mut blocks = Vec::new();
        while c.next_block >= 0 && c.next_block + cb <= c.out_pos + c.buf.len() as i64 {
            if c.next_block >= c.out_pos {
                let o = (c.next_block - c.out_pos) as usize;
                blocks.push((
                    c.buf[o..o + cb as usize].to_vec(),
                    c.buf_w[o..o + cb as usize].to_vec(),
                ));
            }
            c.next_block += cb;
        }
        let drop = if c.next_block > c.out_pos {
            ((c.next_block - c.out_pos) as usize).min(c.buf.len())
        } else if c.next_block < 0 && c.buf.len() > 4 << 20 {
            c.buf.len() - (1 << 20)
        } else {
            0
        };
        if drop > 0 {
            c.buf.drain(..drop);
            c.buf_w.drain(..drop.min(c.buf_w.len()));
            c.out_pos += drop as i64;
        }
        let cfg = *c.bicm.config();
        crate::frame::decode_blocks(cfg, &blocks, p.noise, &mut out);
        out
    }

    fn join_straddle(&mut self, p: &PlpResult) -> PlpResult {
        let mut out = p.clone();
        out.head.clear();
        out.tail.clear();
        let prev = self.straddle.remove(&p.id);
        if !p.head.is_empty()
            && let Some(cfg) = plp_bicm(&p.cfg)
            && let Some(bicm) = bicm_for(cfg)
        {
            let mut first = PlpResult::default();
            match prev {
                Some((t, tw)) if !t.is_empty() && t.len() + p.head.len() == bicm.cells() => {
                    let mut cells = t;
                    cells.extend_from_slice(&p.head);
                    let mut w = tw;
                    w.extend_from_slice(&p.head_w);
                    if w.len() != cells.len() {
                        w = vec![1.0; cells.len()];
                    }
                    crate::frame::decode_blocks(cfg, &[(cells, w)], p.noise, &mut first);
                }
                _ => first.ok.push(false),
            }
            out.ok.splice(0..0, first.ok);
            out.packets.splice(0..0, first.packets);
        }
        if !p.tail.is_empty() {
            self.straddle
                .insert(p.id, (p.tail.clone(), p.tail_w.clone()));
        }
        out
    }

    fn commit_frame(&mut self, fr: FrameResult, bs: &Bootstrap) {
        self.stats.frames += 1;
        if !fr.ok {
            self.stats.frames_failed += 1;
            self.cti.clear();
            self.straddle.clear();
            return;
        }
        if fr.noise_var > 0.0 {
            let s = -10.0 * fr.noise_var.log10();
            self.snr_db = Some(match self.snr_db {
                Some(o) => o + 0.3 * (s - o),
                None => s,
            });
        }
        let mut info = FrameInfo {
            preamble_symbols: fr.preamble.num_symbols,
            minor_version: bs.minor_version,
            bsid: fr.preamble.detail.as_ref().map(|d| d.bsid).unwrap_or(0),
            ..Default::default()
        };
        if let Some(s) = &fr.subframe {
            info.fft = s.fft_size;
            info.guard = s.guard;
            info.sp_pattern = s.sp_pattern;
            info.symbols = s.num_symbols;
        }
        let mut done = Vec::new();
        for p in &fr.plps {
            let q = if p.cti.is_some() {
                self.run_cti(p)
            } else if !p.head.is_empty() || !p.tail.is_empty() || self.straddle.contains_key(&p.id)
            {
                self.join_straddle(p)
            } else {
                p.clone()
            };
            info.plps.push(PlpInfo {
                id: p.id,
                modulation: p.cfg.modulation,
                cod: p.cfg.cod,
                fec_type: p.cfg.fec_type,
                ti: if p.cti.is_some() { "CTI" } else { "none/HTI" },
                blocks: q.ok.len(),
                blocks_ok: q.ok.iter().filter(|&&o| o).count(),
            });
            done.push(q);
        }
        self.info = info;
        for p in done {
            self.stats.blocks += p.ok.len() as u64;
            let mut run = Vec::new();
            let mut j = 0;
            let mut gap = false;
            for &ok in &p.ok {
                if ok {
                    if let Some(pk) = p.packets.get(j) {
                        run.push(pk.clone());
                    }
                    j += 1;
                    continue;
                }
                self.stats.blocks_bad += 1;
                if !run.is_empty() || gap {
                    self.push_bb(p.id, &run, gap);
                    run.clear();
                }
                gap = true;
            }
            if !run.is_empty() || gap {
                self.push_bb(p.id, &run, gap);
            }
        }
    }

    fn push_bb(&mut self, plp: u32, packets: &[Vec<u8>], gap: bool) {
        if !self.reasm.contains_key(&plp) && self.reasm.len() >= 64 {
            return;
        }
        let r = self.reasm.entry(plp).or_default();
        if gap {
            r.reset();
        }
        let mut out = Vec::new();
        for pk in packets {
            self.stats.bb_packets += 1;
            match parse_bb_header(pk) {
                Some(h) if h.header_bytes <= pk.len() => {
                    r.push(&pk[h.header_bytes..], h.pointer, &mut out);
                }
                _ => r.reset(),
            }
        }
        for a in out {
            self.on_alp(a, plp);
        }
    }

    // ---- link layer and up

    fn on_alp(&mut self, a: AlpPacket, plp: u32) {
        self.stats.alp_packets += 1;
        if let Some(l) = &mut self.log
            && l.alp.len() < 100_000
        {
            l.alp.push(a.clone());
        }
        match a.ptype {
            ALP_SIGNALING
                if a.signaling_type == 1
                    && a.signaling_format == 0
                    && a.signaling_encoding == 0 =>
            {
                if parse_lmt(&a.data).is_some() {
                    self.stats.lmt_tables += 1;
                }
            }
            ALP_IPV4 => {
                if !self.saw_ts {
                    self.ts_seen = 0;
                }
                if let Some(d) = self.ip.push(&a.data) {
                    self.stats.udp += 1;
                    self.on_udp(d, plp);
                }
            }
            ALP_TS => {
                self.stats.alp_ts += 1;
                if !self.saw_ts {
                    self.ts_seen += 1;
                    if self.ts_seen >= 16 && self.remux.as_ref().is_none_or(|r| r.samples == 0) {
                        self.saw_ts = true;
                    }
                }
                if self.saw_ts {
                    for p in a.data.chunks_exact(TS_PACKET) {
                        if let Ok(pk) = <&[u8; TS_PACKET]>::try_from(p) {
                            self.fe.push_packet(pk);
                            self.stats.ts_packets += 1;
                        }
                    }
                }
            }
            ALP_COMPRESSED_IP => {}
            _ => {}
        }
    }

    fn on_udp(&mut self, d: UdpDatagram, _plp: u32) {
        if d.dst_ip == LLS_ADDRESS && d.dst_port == LLS_PORT {
            for t in parse_lls_all(&d.payload) {
                self.stats.lls_tables += 1;
                if let Some(l) = &mut self.log
                    && l.lls.len() < 10_000
                {
                    l.lls.push((t.table_id, t.xml.clone()));
                }
                if t.table_id == 4 {
                    self.alerts = parse_aeat(&t.xml);
                    for a in self.alerts.clone() {
                        let d = Decode::new(
                            ATSC3,
                            format!("Emergency alert {}: {} {}", a.id, a.event_desc, a.text),
                        )
                        .field("id", &a.id)
                        .field("issuer", &a.issuer)
                        .field("type", &a.kind)
                        .field("priority", &a.priority)
                        .field("event", &a.event_code)
                        .field("location", &a.location)
                        .field("text", &a.text);
                        self.announce(format!("aeat {}", a.id), d, format!("{a:?}"));
                    }
                    continue;
                }
                let Some(slt) = t.slt else { continue };
                self.lls.insert(t.group_id, slt.services);
                if self.lls.len() > 32 {
                    self.lls.pop_first();
                }
                self.services = self.lls.values().flatten().cloned().collect();
                self.services.truncate(256);
                for s in self.services.clone() {
                    let d = Decode::new(
                        ATSC3,
                        format!(
                            "Service {} {}.{}: {} ({})",
                            s.service_id,
                            s.major,
                            s.minor,
                            s.short_name,
                            category(s.category)
                        ),
                    )
                    .field("service_id", s.service_id)
                    .field("channel", format!("{}.{}", s.major, s.minor))
                    .field("name", &s.short_name)
                    .field("category", category(s.category))
                    .field("protocol", protocol(s.sls_protocol))
                    .field(
                        "sls",
                        format!("{}:{}", ip_to_string(s.sls_dst_ip), s.sls_dst_port),
                    )
                    .field("hidden", s.hidden)
                    .field("protected", s.protected);
                    self.announce(format!("svc {}", s.service_id), d, format!("{s:?}"));
                }
                self.choose_service();
            }
            return;
        }
        let Some(r) = &mut self.route else { return };
        let had = r.have_stsid;
        let Some(objs) = r.push(&d) else { return };
        if r.have_stsid && !had {
            let comps: Vec<String> = r
                .components
                .iter()
                .map(|c| format!("{} tsi {} ({})", c.content_type, c.tsi, c.rep_id))
                .collect();
            let sid = self.selected.unwrap_or(0);
            let d = Decode::new(
                ATSC3,
                format!("Service {sid}: {} ROUTE components", comps.len()),
            )
            .field("service_id", sid)
            .field("components", comps.join(", "));
            self.announce(format!("stsid {sid}"), d, comps.join(","));
        }
        for (c, o) in objs {
            self.on_object(&c, o);
        }
    }

    fn choose_service(&mut self) {
        let pick = if self.want != 0 {
            self.services.iter().find(|s| s.service_id == self.want)
        } else {
            let ok = |s: &&SltService| !s.hidden && s.sls_protocol == 1;
            self.services
                .iter()
                .filter(ok)
                .find(|s| s.category == 1)
                .or_else(|| self.services.iter().filter(ok).find(|s| s.category == 2))
        };
        let Some(s) = pick.cloned() else { return };
        if self.selected == Some(s.service_id) && self.route.is_some() {
            return;
        }
        self.selected = Some(s.service_id);
        self.route = None;
        self.remux = None;
        self.last_init.clear();
        self.comp_ids.clear();
        if s.sls_protocol != 1 {
            return;
        }
        self.route = Some(RouteService::new(s.sls_dst_ip, s.sls_dst_port));
        self.remux = Some(Remux::new(
            s.service_id.min(65535) as u16,
            &s.short_name,
            "ATSC 3.0",
        ));
        self.fe.reset();
    }

    fn on_object(&mut self, c: &RouteComponent, o: RouteObject) {
        self.stats.route_objects += 1;
        let key = (c.dst_ip, c.dst_port, c.tsi);
        let n = self.comp_ids.len() as u32 + 1;
        let id = *self.comp_ids.entry(key).or_insert(n);
        let box_init = o.data.len() >= 8 && (&o.data[4..8] == b"ftyp" || &o.data[4..8] == b"moov");
        let init = (5..=7).contains(&o.code_point) || box_init;
        let deliver = if init {
            if self.last_init.get(&id) == Some(&o.data) {
                false
            } else {
                self.last_init.insert(id, o.data.clone());
                true
            }
        } else {
            self.last_init.contains_key(&id)
        };
        if deliver && let Some(rm) = &mut self.remux {
            rm.push(id, &o.data);
            let pk = rm.take();
            if !self.saw_ts {
                for p in &pk {
                    self.fe.push_packet(p);
                }
                self.stats.ts_packets += pk.len() as u64;
            }
        }
        if let Some(l) = &mut self.log
            && l.objects.len() < 10_000
        {
            l.objects.push(o);
        }
    }

    fn tables(&self) -> Vec<TableOut> {
        let mut t = Vec::new();
        t.push(TableOut {
            key: "atsc3_services".into(),
            title: "ATSC 3.0 services (SLT)".into(),
            columns: [
                "Service", "Channel", "Name", "Category", "Protocol", "SLS", "Playing",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .services
                .iter()
                .map(|s| {
                    vec![
                        s.service_id.to_string(),
                        format!("{}.{}", s.major, s.minor),
                        s.short_name.clone(),
                        category(s.category).into(),
                        protocol(s.sls_protocol).into(),
                        format!("{}:{}", ip_to_string(s.sls_dst_ip), s.sls_dst_port),
                        if self.selected == Some(s.service_id) {
                            "yes"
                        } else {
                            ""
                        }
                        .into(),
                    ]
                })
                .collect(),
        });
        if let Some(r) = &self.route {
            t.push(TableOut {
                key: "atsc3_components".into(),
                title: "ROUTE components of the service played".into(),
                columns: [
                    "TSI",
                    "Type",
                    "Representation",
                    "Language",
                    "Session",
                    "PLP",
                ]
                .iter()
                .map(|s| s.to_string())
                .collect(),
                rows: r
                    .components
                    .iter()
                    .map(|c| {
                        vec![
                            c.tsi.to_string(),
                            c.content_type.clone(),
                            c.rep_id.clone(),
                            c.lang.clone(),
                            format!("{}:{}", ip_to_string(c.dst_ip), c.dst_port),
                            c.plp.map(|p| p.to_string()).unwrap_or_default(),
                        ]
                    })
                    .collect(),
            });
        }
        if self.info.fft > 0 {
            const MODS: [&str; 6] = ["QPSK", "16QAM", "64QAM", "256QAM", "1024QAM", "4096QAM"];
            let i = &self.info;
            let mut rows = vec![vec![
                "frame".into(),
                format!(
                    "{}K FFT, guard {} samples, pilots SP{}",
                    i.fft / 1024,
                    i.guard,
                    i.sp_pattern
                ),
                format!(
                    "{} symbols + {} preamble, BSID {}",
                    i.symbols, i.preamble_symbols, i.bsid
                ),
            ]];
            for p in &i.plps {
                rows.push(vec![
                    format!("PLP {}", p.id),
                    format!(
                        "{} {}/15 {}K, TI {}",
                        MODS.get(p.modulation as usize).unwrap_or(&"?"),
                        p.cod + 2,
                        if p.fec_type & 1 == 1 { 64 } else { 16 },
                        p.ti
                    ),
                    format!("{} of {} FEC blocks decoded", p.blocks_ok, p.blocks),
                ]);
            }
            t.push(TableOut {
                key: "atsc3_frame".into(),
                title: "ATSC 3.0 physical layer".into(),
                columns: vec!["Item".into(), "Setting".into(), "State".into()],
                rows,
            });
        }
        t
    }
}

fn category(c: u32) -> &'static str {
    match c {
        1 => "linear A/V",
        2 => "audio only",
        3 => "app based",
        4 => "ESG",
        5 => "EAS",
        6 => "DRM data",
        _ => "other",
    }
}

fn protocol(p: u32) -> &'static str {
    match p {
        1 => "ROUTE",
        2 => "MMTP (not supported)",
        _ => "?",
    }
}

impl Receiver for Atsc3Receiver {
    fn mode(&self) -> ModeId {
        ATSC3
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.clean.clear();
        self.clean.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e9 && v.im.abs() < 1e9 {
                *v
            } else {
                c32(0.0, 0.0)
            }
        }));
        let p =
            self.clean.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / self.clean.len() as f64;
        let db = (10.0 * p.max(1e-12).log10()) as f32;
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.05 * (db - self.level)
        };
        let mut frames: Vec<CutFrame> = Vec::new();
        let clean = std::mem::take(&mut self.clean);
        self.sync.push(&clean, &mut frames);
        self.clean = clean;
        for f in frames {
            if f.gap_before {
                self.lost_samples();
            }
            let fr = decode_frame(&f.samples, &f.bs);
            self.commit_frame(fr, &f.bs);
        }
        let dt = iq.len() as f64 / self.rate.max(1.0);
        self.fe.advance(dt);
        self.fe.output(out);
        out.decodes.append(&mut self.pending);
        self.since_tables += dt;
        if self.since_tables >= 1.0 {
            self.since_tables = 0.0;
            for t in self.tables() {
                if !self.last_tables.contains(&t) {
                    self.last_tables.retain(|o| o.key != t.key);
                    self.last_tables.push(t.clone());
                    out.tables.push(t);
                }
            }
        }
    }

    fn status(&self) -> RxStatus {
        let fe = self.fe.status();
        let s = &self.sync.stats;
        let locked = s.locked && self.stats.frames > self.stats.frames_failed;
        let text = if !locked {
            if s.bootstraps > 0 {
                format!("bootstrap found ({}), reading the preamble", s.bootstraps)
            } else {
                "searching for the ATSC 3.0 bootstrap".into()
            }
        } else {
            let svc = self
                .selected
                .and_then(|id| self.services.iter().find(|s| s.service_id == id))
                .map(|s| format!("{} {}.{}", s.short_name, s.major, s.minor))
                .unwrap_or_else(|| "no service yet".into());
            format!(
                "ATSC 3.0 {}K | SNR {:.1} dB | CFO {:.0} Hz | {} | {}",
                self.info.fft / 1024,
                self.snr_db.unwrap_or(0.0),
                s.cfo_hz,
                svc,
                fe.text
            )
        };
        RxStatus {
            locked,
            level_db: self.level,
            snr_db: self.snr_db,
            text,
            decodes: self.decodes + fe.decodes,
        }
    }

    fn reset(&mut self) {
        let want = self.want;
        let log = self.log.is_some();
        *self = Atsc3Receiver::new(self.rate);
        self.want = want;
        self.set_logging(log);
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![Param::new(
            "atsc3_service",
            "ATSC 3.0 service id (0: automatic)",
            self.want,
            ParamKind::Int { min: 0, max: 65535 },
        )];
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key == "atsc3_service" {
            let v: u32 = value
                .trim()
                .parse()
                .map_err(|_| Error::Format(format!("not a service id: {value}")))?;
            if v > 65535 {
                return Err(Error::Format(format!("not a service id: {value}")));
            }
            self.want = v;
            self.route = None;
            self.choose_service();
            return Ok(());
        }
        self.fe.set_param(key, value)
    }
}
