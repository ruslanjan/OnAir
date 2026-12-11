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
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, ParamKind, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_mode_tvcore::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::{TS_PACKET, TsSink};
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

mod run_cti;
mod tables;
