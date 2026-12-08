// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CMMB receiver: the front end, the FEC chain, the framing of the payload (MPEG-TS packets or GY/T 220.2
//! multiplex frames, which are remuxed to TS) and the TV front end of `onair-mode-tvcore`.
//!
//! The physical layer configuration (constellation, LDPC rate, RS code, scrambler) is not signalled on the
//! physical layer, so each can be set or left on "auto": the receiver then tries the candidates (the
//! scrambler from the coherence of the scattered pilots, the constellation and rate from the LDPC, the RS code
//! from the byte interleaver blocks). The C++ app had no detection.

use crate::chain::{Chain, ChainOut};
use crate::defs::*;
use crate::mfs::{MfsToTs, parse_mf_header};
use crate::ofdm::{FrontEnd, SlotOut};
use crate::signal::{Signal, SignalConfig};
use crate::tx::PayloadSource;
use onair_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use onair_mode_tvcore::frontend::TvFrontEnd;
use onair_mode_tvcore::ts::{TS_PACKET, TsSink};
use onair_mode_tvcore::tsgen::{TsGen, TsGenConfig};

pub const ID: ModeId = ModeId("cmmb");

const MAX_FRAME: usize = 1 << 21;

/// The payload byte stream to TS packets and multiplex frames.
#[derive(Default)]
pub struct Framer {
    buf: Vec<u8>,
}

pub enum Framed {
    Ts([u8; TS_PACKET]),
    Mf(Vec<u8>),
}

impl Framer {
    pub fn clear(&mut self) {
        self.buf.clear();
    }

    pub fn push(&mut self, d: &[u8], out: &mut Vec<Framed>) {
        self.buf.extend_from_slice(d);
        let mut pos = 0;
        loop {
            let b = &self.buf[pos..];
            if b.len() < TS_PACKET {
                break;
            }
            // the fast path: a packet in place
            if b[0] == 0x47 && (b.len() < 2 * TS_PACKET || b[TS_PACKET] == 0x47) {
                let mut p = [0u8; TS_PACKET];
                p.copy_from_slice(&b[..TS_PACKET]);
                out.push(Framed::Ts(p));
                pos += TS_PACKET;
                continue;
            }
            let mut mf = None;
            let mut ts = None;
            for i in 0..b.len().saturating_sub(8) {
                if mf.is_none()
                    && b[i..i + 4] == [0, 0, 0, 1]
                    && let Some(h) = parse_mf_header(&b[i..])
                {
                    mf = Some((i, h.total + h.payload()));
                }
                if ts.is_none()
                    && b[i] == 0x47
                    && i + TS_PACKET < b.len()
                    && b[i + TS_PACKET] == 0x47
                {
                    ts = Some(i);
                }
                if mf.is_some() || ts.is_some() {
                    break;
                }
            }
            match (mf, ts) {
                (Some((i, len)), _) => {
                    if len > MAX_FRAME {
                        pos += i + 4;
                        continue;
                    }
                    if i + len > b.len() {
                        pos += i;
                        break;
                    }
                    out.push(Framed::Mf(b[i..i + len].to_vec()));
                    pos += i + len;
                }
                (None, Some(i)) => pos += i,
                (None, None) => {
                    // keep a tail that may hold the start of something
                    pos += b.len().saturating_sub(TS_PACKET);
                    break;
                }
            }
        }
        self.buf.drain(..pos.min(self.buf.len()));
        if self.buf.len() > MAX_FRAME {
            self.buf.clear();
        }
    }
}

const MODS: [&str; 4] = ["auto", "BPSK", "QPSK", "16QAM"];
const RATES: [&str; 3] = ["auto", "1/2", "3/4"];
const RSS: [&str; 5] = ["auto", "240", "224", "192", "176"];
const SCRAMBLERS: [&str; 9] = ["auto", "0", "1", "2", "3", "4", "5", "6", "7"];
/// The order the RS codes are tried in. The generators share their roots (alpha^1 ..), so a codeword of a
/// stronger code is also a codeword of every weaker one: the strongest is tried first, RS(240,240), which
/// has no check at all, last.
const RS_TRY: [RsCode; 4] = [RsCode::R176, RsCode::R192, RsCode::R224, RsCode::R240];

pub struct CmmbReceiver {
    fe: FrontEnd,
    chain: Chain,
    tv: TvFrontEnd,
    framer: Framer,
    remux: MfsToTs,
    // the settings: None = auto
    set_mod: Option<Modulation>,
    set_rate: Option<LdpcRate>,
    set_rs: Option<RsCode>,
    set_scr: Option<usize>,
    rs_try: usize,
    clean: Vec<Complex32>,
    slots: Vec<SlotOut>,
    chain_out: Vec<ChainOut>,
    framed: Vec<Framed>,
    ts_out: Vec<[u8; TS_PACKET]>,
    // the state
    level: f32,
    locked: bool,
    bad_slots: u32,
    slot_number: Option<u8>,
    mer: f32,
    cfo: f64,
    drift: f64,
    announced: String,
    decodes: u64,
    since_table: f64,
    since_image: f64,
    cells: Vec<Complex32>,
    last_table: Option<TableOut>,
    control_announced: bool,
    ts_packets: u64,
    capture: Option<Vec<[u8; TS_PACKET]>>,
}

impl Default for CmmbReceiver {
    fn default() -> Self {
        Self::new()
    }
}

/// The MER of the equalised data carriers: the median of the squared decision errors over ln 2.
fn slot_mer(carriers: &[Complex32], m: Modulation, cells: &mut Vec<Complex32>) -> f32 {
    let map = carrier_map();
    let pts = m.points();
    let mut errs = Vec::with_capacity(PAYLOAD_CARRIERS / 16 + 1);
    cells.clear();
    let mut p = 0usize;
    for s in 0..SYMBOLS {
        for i in 0..VALID {
            if map.kind[s % 2][i] != 0 || p >= PAYLOAD_CARRIERS {
                continue;
            }
            if p.is_multiple_of(16) {
                let v = carriers[s * VALID + i];
                let e = pts
                    .iter()
                    .map(|q| (v - q).norm_sqr())
                    .fold(f32::MAX, f32::min);
                if e.is_finite() {
                    errs.push(e);
                }
            }
            if p.is_multiple_of(67) && cells.len() < 2048 {
                cells.push(carriers[s * VALID + i]);
            }
            p += 1;
        }
    }
    if errs.is_empty() {
        return 0.0;
    }
    let mid = errs.len() / 2;
    errs.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
    let mean = (errs[mid] / std::f32::consts::LN_2).max(1e-6);
    -10.0 * mean.log10()
}

impl CmmbReceiver {
    pub fn new() -> Self {
        CmmbReceiver {
            fe: {
                let mut f = FrontEnd::new();
                f.search_scrambler = true;
                f
            },
            chain: Chain::new(TxConfig {
                rs: RS_TRY[0],
                ..TxConfig::default()
            }),
            tv: TvFrontEnd::new(ID),
            framer: Framer::default(),
            remux: MfsToTs::new(),
            set_mod: None,
            set_rate: None,
            set_rs: None,
            set_scr: None,
            rs_try: 0,
            clean: Vec::new(),
            slots: Vec::new(),
            chain_out: Vec::new(),
            framed: Vec::new(),
            ts_out: Vec::new(),
            level: -120.0,
            locked: false,
            bad_slots: 0,
            slot_number: None,
            mer: 0.0,
            cfo: 0.0,
            drift: 0.0,
            announced: String::new(),
            decodes: 0,
            since_table: 0.0,
            since_image: 0.0,
            cells: Vec::new(),
            last_table: None,
            control_announced: false,
            ts_packets: 0,
            capture: None,
        }
    }

    /// The configuration the chain runs in now.
    pub fn config(&self) -> TxConfig {
        self.chain.cfg
    }

    pub fn locked(&self) -> bool {
        self.locked
    }

    pub fn ts_packets(&self) -> u64 {
        self.ts_packets
    }

    /// Keeps a copy of every TS packet handed to the TV front end (tests and tools; at most 2^20 kept).
    pub fn set_capture(&mut self, on: bool) {
        self.capture = on.then(Vec::new);
    }

    /// The packets captured since the last call.
    pub fn take_captured(&mut self) -> Vec<[u8; TS_PACKET]> {
        self.capture
            .as_mut()
            .map(std::mem::take)
            .unwrap_or_default()
    }

    fn deliver(&mut self, p: &[u8; TS_PACKET]) {
        self.ts_packets += 1;
        self.tv.push_packet(p);
        if let Some(c) = &mut self.capture
            && c.len() < 1 << 20
        {
            c.push(*p);
        }
    }

    pub fn remux(&self) -> &MfsToTs {
        &self.remux
    }

    pub fn tv(&self) -> &TvFrontEnd {
        &self.tv
    }

    fn set_config(&mut self, cfg: TxConfig) {
        if cfg != self.chain.cfg {
            self.chain = Chain::new(cfg);
            self.framer.clear();
            self.tv.mark_loss();
        }
    }

    fn apply_settings(&mut self) {
        let mut c = self.chain.cfg;
        if let Some(m) = self.set_mod {
            c.modulation = m;
        }
        if let Some(r) = self.set_rate {
            c.rate = r;
        }
        c.rs = self.set_rs.unwrap_or(RS_TRY[self.rs_try % RS_TRY.len()]);
        if let Some(s) = self.set_scr {
            self.fe.scrambler = s;
        }
        self.fe.search_scrambler = self.set_scr.is_none();
        c.scrambler = self.fe.scrambler;
        self.set_config(c);
        self.locked = false;
    }

    /// Unlocked with something on "auto": the constellation and the rate whose first codewords decode.
    fn detect(&mut self, s: &SlotOut) {
        if self.set_mod.is_some() && self.set_rate.is_some() {
            return;
        }
        let mods: Vec<Modulation> = self.set_mod.map_or(Modulation::ALL.to_vec(), |m| vec![m]);
        let rates: Vec<LdpcRate> = self
            .set_rate
            .map_or(vec![LdpcRate::Half, LdpcRate::ThreeQuarters], |r| vec![r]);
        let mut dec = crate::ldpc::LdpcDecoder::new();
        let mut bits = vec![0u8; LDPC_N];
        for &m in &mods {
            for &r in &rates {
                let cfg = TxConfig {
                    modulation: m,
                    rate: r,
                    ..self.chain.cfg
                };
                let llr = Chain::new(cfg).soft_bits(&s.carriers, &s.reliability);
                let code = crate::ldpc::LdpcCode::get(r);
                let ok = (0..2)
                    .all(|c| dec.decode(code, &llr[c * LDPC_N..(c + 1) * LDPC_N], &mut bits, 20));
                if ok {
                    self.set_config(cfg);
                    return;
                }
            }
        }
    }

    fn slot(&mut self, s: SlotOut, out: &mut RxOutput) {
        self.slot_number = Some(s.txinfo.slot_number);
        self.cfo = s.cfo_hz;
        self.drift = s.drift;
        if self.fe.scrambler != self.chain.cfg.scrambler {
            let mut c = self.chain.cfg;
            c.scrambler = self.fe.scrambler;
            self.set_config(c);
            self.locked = false;
        }
        if !self.locked {
            self.detect(&s);
        }
        self.mer = slot_mer(&s.carriers, self.chain.cfg.modulation, &mut self.cells);
        let before = self.chain.stats;
        self.chain_out.clear();
        self.chain.push_slot(
            &s.carriers,
            &s.reliability,
            s.txinfo.byte_interleaver_sync,
            &mut self.chain_out,
        );
        let after = self.chain.stats;
        let ok = after.codewords_ok - before.codewords_ok;
        let bad = after.codewords_bad - before.codewords_bad;
        if ok > bad {
            self.bad_slots = 0;
            self.locked = true;
        } else {
            self.bad_slots += 1;
            if self.bad_slots >= 4 {
                self.locked = false;
            }
        }
        // RS on auto: a block lost with every codeword good means the RS code is wrong
        if self.set_rs.is_none()
            && bad == 0
            && after.blocks_bad > before.blocks_bad
            && after.blocks_ok == before.blocks_ok
        {
            self.rs_try = (self.rs_try + 1) % RS_TRY.len();
            let mut c = self.chain.cfg;
            c.rs = RS_TRY[self.rs_try];
            self.set_config(c);
        }
        let outs = std::mem::take(&mut self.chain_out);
        for o in &outs {
            match o {
                ChainOut::Loss => {
                    self.framer.clear();
                    self.tv.mark_loss();
                }
                ChainOut::Payload(p) => {
                    self.framed.clear();
                    self.framer.push(p, &mut self.framed);
                    for f in std::mem::take(&mut self.framed) {
                        match f {
                            Framed::Ts(p) => self.deliver(&p),
                            Framed::Mf(f) => {
                                self.ts_out.clear();
                                self.remux.feed(&f, &mut self.ts_out);
                                for p in std::mem::take(&mut self.ts_out) {
                                    self.deliver(&p);
                                }
                            }
                        }
                    }
                }
            }
        }
        self.chain_out = outs;
        if self.locked && self.chain.stats.blocks_ok > 0 {
            let d = format!("CMMB {}", self.chain.cfg.describe());
            if d != self.announced {
                self.announced = d.clone();
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(ID, format!("{d}, slot {}", s.txinfo.slot_number))
                        .field("modulation", self.chain.cfg.modulation.name())
                        .field("ldpc_rate", self.chain.cfg.rate.name())
                        .field("rs", format!("RS(240,{})", self.chain.cfg.rs.info_bytes()))
                        .field("scrambler", self.chain.cfg.scrambler)
                        .field(
                            "net_kbps",
                            format!("{:.1}", self.chain.cfg.net_bitrate() / 1000.0),
                        )
                        .field("slot", s.txinfo.slot_number)
                        .field("cfo_hz", format!("{:.0}", s.cfo_hz))
                        .field("mer_db", format!("{:.1}", self.mer)),
                );
            }
        }
        if self.remux.control_seen && !self.control_announced {
            self.control_announced = true;
            let c = &self.remux.control;
            self.decodes += 1;
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "CMMB network {}: {} services, {} multiplex frames",
                        c.network_name.clone().unwrap_or_default(),
                        c.services.len(),
                        c.multiplex.len()
                    ),
                )
                .field("network_id", c.network_id.unwrap_or(0))
                .field("frequency_hz", c.frequency_hz.unwrap_or(0))
                .field(
                    "services",
                    c.services
                        .iter()
                        .map(|s| format!("{s:#06x}"))
                        .collect::<Vec<_>>()
                        .join(" "),
                ),
            );
        }
    }

    fn multiplex_table(&self) -> Option<TableOut> {
        let r = &self.remux;
        let mut rows = Vec::new();
        for (mf, st) in r.stats.iter().enumerate() {
            let cm = r.control.multiplex.iter().find(|e| e.mf_id as usize == mf);
            if st.frames == 0 && cm.is_none() {
                continue;
            }
            let algo = |a: Option<u8>, names: &[&str]| {
                a.map_or("-".to_owned(), |a| {
                    names.get(a as usize).copied().unwrap_or("?").to_owned()
                })
            };
            rows.push(vec![
                mf.to_string(),
                if mf == 0 {
                    "control".into()
                } else {
                    "service".into()
                },
                st.frames.to_string(),
                format!("{:.1}", st.bytes as f64 / 1000.0),
                algo(st.vid_algo, &["AVS", "H.264", "?", "?", "?", "?", "?", "?"]),
                algo(st.aud_algo, &["DRA", "HE-AAC", "AAC"]),
                cm.map_or("-".into(), |e| {
                    e.service_ids
                        .iter()
                        .map(|s| format!("{s:#06x}"))
                        .collect::<Vec<_>>()
                        .join(" ")
                }),
                cm.map_or("-".into(), |e| {
                    format!(
                        "{} {} {} slots",
                        ["BPSK", "QPSK", "16QAM", "?"][e.modulation as usize & 3],
                        ["1/2", "3/4", "?", "?"][e.ldpc as usize & 3],
                        e.slots.len()
                    )
                }),
            ]);
        }
        if rows.is_empty() {
            return None;
        }
        let net = r.control.network_name.clone().unwrap_or_default();
        Some(TableOut {
            key: "cmmb_multiplex".into(),
            title: if net.is_empty() {
                "CMMB multiplex frames".into()
            } else {
                format!("CMMB multiplex: {net}")
            },
            columns: [
                "MF",
                "kind",
                "frames",
                "kB",
                "video",
                "audio",
                "services",
                "configuration",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        })
    }

    /// The signal and decoder statistics.
    fn signal_table(&self) -> TableOut {
        let st = &self.chain.stats;
        let c = self.chain.cfg;
        let row = |k: &str, v: String| vec![k.to_owned(), v];
        TableOut {
            key: "cmmb_signal".into(),
            title: "CMMB signal".into(),
            columns: vec!["".into(), "value".into()],
            rows: vec![
                row("lock", if self.locked { "decoding".into() } else { "no lock".into() }),
                row("configuration", c.describe()),
                row("net rate", format!("{:.3} Mbit/s", c.net_bitrate() / 1e6)),
                row("slot", self.slot_number.map_or("-".into(), |n| n.to_string())),
                row("MER", format!("{:.1} dB", self.mer)),
                row("carrier offset", format!("{:.0} Hz", self.cfo)),
                row("clock offset", format!("{:.1} ppm", self.drift / SLOT_SAMPLES as f64 * 1e6)),
                row("LDPC codewords ok / failed", format!("{} / {}", st.codewords_ok, st.codewords_bad)),
                row("LDPC iterations (last)", st.iterations.to_string()),
                row("RS codewords ok / failed", format!("{} / {}", st.rs_ok, st.rs_bad)),
                row("RS bytes corrected", st.rs_corrected.to_string()),
                row("TS packets", self.ts_packets.to_string()),
            ],
        }
    }

    fn constellation(&self) -> ImageOut {
        const W: usize = 160;
        let mut rgba = vec![0u8; W * W * 4];
        for p in rgba.chunks_exact_mut(4) {
            p.copy_from_slice(&[16, 16, 24, 255]);
        }
        for c in &self.cells {
            let x = ((c.re / 1.6 + 1.0) * 0.5 * W as f32) as isize;
            let y = ((1.0 - c.im / 1.6) * 0.5 * W as f32) as isize;
            if (0..W as isize).contains(&x) && (0..W as isize).contains(&y) {
                let i = (y as usize * W + x as usize) * 4;
                rgba[i..i + 4].copy_from_slice(&[120, 220, 140, 255]);
            }
        }
        ImageOut {
            key: "constellation".into(),
            title: format!("CMMB {} data carriers", self.chain.cfg.modulation.name()),
            width: W as u32,
            height: W as u32,
            rgba,
            partial: false,
        }
    }
}

impl Receiver for CmmbReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.clean.clear();
        let mut pow = 0f64;
        self.clean.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e6 && v.im.abs() < 1e6 {
                pow += v.norm_sqr() as f64;
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        let db = (10.0 * (pow / iq.len() as f64).max(1e-12).log10()) as f32;
        let a = (iq.len() as f32 / 100_000.0).min(1.0);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + a * (db - self.level)
        };
        let x = std::mem::take(&mut self.clean);
        let mut slots = std::mem::take(&mut self.slots);
        self.fe.process(&x, |s| slots.push(s));
        self.clean = x;
        for s in slots.drain(..) {
            self.slot(s, out);
        }
        self.slots = slots;
        let dt = iq.len() as f64 / SAMPLE_RATE;
        self.since_table += dt;
        self.since_image += dt;
        if self.since_table >= 0.25 {
            self.since_table = 0.0;
            if let Some(t) = self.multiplex_table()
                && self.last_table.as_ref() != Some(&t)
            {
                self.last_table = Some(t.clone());
                out.tables.push(t);
            }
        }
        if self.since_image >= 0.5 && !self.cells.is_empty() {
            self.since_image = 0.0;
            out.images.push(self.constellation());
            out.tables.push(self.signal_table());
        }
        self.tv.advance(dt);
        self.tv.output(out);
    }

    fn status(&self) -> RxStatus {
        let tv = self.tv.status();
        let text = if self.locked {
            format!(
                "CMMB {} | slot {} | MER {:.1} dB | CFO {:.0} Hz | {:.2} Mbit/s | {}",
                self.chain.cfg.describe(),
                self.slot_number.map_or("-".into(), |n| n.to_string()),
                self.mer,
                self.cfo,
                self.chain.cfg.net_bitrate() / 1e6,
                tv.text
            )
        } else {
            "no lock".into()
        };
        RxStatus {
            locked: self.locked,
            level_db: self.level,
            snr_db: self.locked.then_some(self.mer),
            text,
            decodes: self.decodes + tv.decodes,
        }
    }

    fn reset(&mut self) {
        self.fe.reset();
        self.chain.reset();
        self.framer.clear();
        self.remux.reset();
        self.tv.reset();
        self.locked = false;
        self.bad_slots = 0;
        self.slot_number = None;
        self.announced.clear();
        self.control_announced = false;
        self.last_table = None;
        self.cells.clear();
    }

    fn params(&self) -> Vec<Param> {
        let c = self.chain.cfg;
        let mut v = vec![
            Param::choice(
                "modulation",
                "Constellation",
                self.set_mod.map_or("auto", |m| MODS[m.index() + 1]),
                &MODS,
            ),
            Param::choice(
                "ldpc_rate",
                "LDPC rate",
                match self.set_rate {
                    None => "auto",
                    Some(LdpcRate::Half) => "1/2",
                    Some(LdpcRate::ThreeQuarters) => "3/4",
                },
                &RATES,
            ),
            Param::choice(
                "rs",
                "Reed-Solomon RS(240,K)",
                self.set_rs.map_or("auto", |r| RSS[r as usize + 1]),
                &RSS,
            ),
            Param::choice(
                "scrambler",
                "Scrambler option",
                self.set_scr.map_or("auto", |s| SCRAMBLERS[s + 1]),
                &SCRAMBLERS,
            ),
        ];
        let _ = c;
        v.extend(self.tv.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || {
            Err(Error::Format(format!(
                "\"{value}\" is not a choice of {key}"
            )))
        };
        match key {
            "modulation" => {
                let Some(i) = MODS.iter().position(|m| *m == value) else {
                    return bad();
                };
                self.set_mod = (i > 0).then(|| Modulation::ALL[i - 1]);
            }
            "ldpc_rate" => {
                self.set_rate = match value {
                    "auto" => None,
                    "1/2" => Some(LdpcRate::Half),
                    "3/4" => Some(LdpcRate::ThreeQuarters),
                    _ => return bad(),
                };
            }
            "rs" => {
                let Some(i) = RSS.iter().position(|m| *m == value) else {
                    return bad();
                };
                self.set_rs = (i > 0).then(|| RsCode::ALL[i - 1]);
            }
            "scrambler" => {
                let Some(i) = SCRAMBLERS.iter().position(|m| *m == value) else {
                    return bad();
                };
                self.set_scr = (i > 0).then_some(i - 1);
            }
            _ => return self.tv.set_param(key, value),
        }
        self.apply_settings();
        Ok(())
    }
}

/// The generator of the mode: QPSK 1/2 RS(240,224), the TV test multiplex at the net rate.
pub struct CmmbGen {
    sig: Signal,
}

impl CmmbGen {
    pub fn new(cfg: SignalConfig, src: PayloadSource) -> Self {
        CmmbGen {
            sig: Signal::new(cfg, src),
        }
    }

    pub fn generate_into(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}

impl Generator for CmmbGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}

/// The TV test multiplex as a payload source at the net rate of `cfg`.
pub fn tv_source(cfg: &TxConfig) -> PayloadSource {
    let mut g = TsGen::new(TsGenConfig {
        mux_rate: cfg.net_bitrate(),
        ..TsGenConfig::default()
    });
    Box::new(move |v: &mut Vec<u8>| v.extend_from_slice(&g.next_packet()))
}

pub fn generator() -> Box<dyn Generator> {
    let cfg = SignalConfig {
        snr_db: 30.0,
        ..SignalConfig::default()
    };
    let src = tv_source(&cfg.tx);
    Box::new(CmmbGen::new(cfg, src))
}
