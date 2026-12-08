// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-S2 links (port of the GRB / UHRIT part of core/src/sd3/sd3_rx.cpp, sd3_proto.cpp and sd3_gen.cpp): GOES-R GRB on
//! 1686.6 MHz and GK-2A UHRIT on 8070 MHz. The DVB-S2 receiver of the dvbs crate hands over the data fields of the generic stream;
//! a byte-aligned sync search cuts the 2048-byte CADUs out of them; AOS M_PDUs carry space packets (CRC-32 checked).
//!
//! * GRB: virtual channels 5 and 6 (the two polarisations), the GRB payloads of each APID (sequence flags), ABI picture blocks in
//!   JPEG 2000 (decoded with hayro-jpeg2000) placed on a reduced full-disk / CONUS / mesoscale canvas per APID, SUVI and GLM
//!   products and metadata named.
//! * UHRIT: every CADU's CRC-16, packets per virtual channel and APID, reassembled into xRIT files (named from their annotation).
//!
//! Formats from SatDump's goes_support and gk2a_support plugins (GPL-3.0, Copyright Aang23 and contributors).

use crate::j2kenc;
use crate::links::{ASM, Profile};
use crate::proto::*;
use onair_core::{
    Complex32, Decode, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use onair_mode_dvbs::demod::{BbFrame, Demod, DemodSink, Standard};
use onair_mode_dvbs::s2::tx::{FieldSource, S2Tx, S2TxConfig, Step};
use onair_mode_dvbs::signal::{Signal, SignalConfig};
use std::collections::{BTreeMap, VecDeque};

pub const CADU: usize = 2048;
pub const MPDU: usize = 2034;

// ------------------------------------------------------------------ CADUs in the data fields

/// Byte-aligned sync search: a CADU is taken when the sync word is at its start and at the start of the next one.
#[derive(Default)]
pub struct CaduStream {
    buf: Vec<u8>,
}

impl CaduStream {
    pub fn push(&mut self, p: &[u8], out: &mut Vec<Vec<u8>>) {
        self.buf.extend_from_slice(p);
        let n = CADU;
        let sync = ASM.to_be_bytes();
        let mut at = 0;
        while self.buf.len() - at >= n + 4 {
            if self.buf[at..at + 4] == sync && self.buf[at + n..at + n + 2] == sync[..2] {
                out.push(self.buf[at..at + n].to_vec());
                at += n;
            } else {
                at += 1;
            }
        }
        self.buf.drain(..at);
        if self.buf.len() > 8 * n {
            let cut = self.buf.len() - 2 * n;
            self.buf.drain(..cut);
        }
    }
}

// ------------------------------------------------------------------ GRB

const ABI_BASES: [(u16, usize); 10] = [
    (0x90, 0),
    (0xB0, 1),
    (0xD0, 2),
    (0xF0, 3),
    (0x110, 0),
    (0x130, 1),
    (0x150, 2),
    (0x170, 3),
    (0x190, 0),
    (0x1A0, 1),
];
const ABI_RES: [f64; 16] = [
    1.0, 0.5, 1.0, 2.0, 1.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0,
];

/// The ABI channel (1..16) and zone (0 full disk, 1 CONUS, 2 / 3 mesoscale) of a picture APID.
pub fn abi_channel(apid: u16) -> Option<(usize, usize)> {
    ABI_BASES
        .iter()
        .find(|(b, _)| apid >= *b && apid < b + 16)
        .map(|&(b, z)| ((apid - b) as usize + 1, z))
}

pub fn product_name(apid: u16) -> String {
    const Z: [&str; 4] = ["Full disk", "CONUS", "Mesoscale 1", "Mesoscale 2"];
    if let Some((ch, z)) = abi_channel(apid) {
        return format!("ABI {} channel {ch}", Z[z]);
    }
    const SUVI: [&str; 6] = ["Fe094", "Fe132", "Fe171", "Fe195", "Fe284", "Fe304"];
    match apid {
        0x486..=0x48B => format!("SUVI {}", SUVI[(apid - 0x486) as usize]),
        0x301 => "GLM events".into(),
        0x302 => "GLM flashes".into(),
        0x303 => "GLM groups".into(),
        0x300 => "GLM metadata".into(),
        0x580 => "GRB information".into(),
        0x80..=0x19F => "ABI metadata".into(),
        0x480..=0x485 => "SUVI metadata".into(),
        _ => String::new(),
    }
}

struct Canvas {
    f: usize,
    w: usize,
    h: usize,
    px: Vec<u8>,
    dirty: bool,
    touched: u64,
}

#[derive(Default)]
struct Wip {
    active: bool,
    valid: bool,
    sec: Vec<u8>,
    data: Vec<u8>,
}

const MAX_PAYLOAD: usize = 8 << 20;

/// Decodes a JPEG 2000 codestream to 8-bit grey (None when it cannot, or when it is too big).
pub fn j2k_decode(d: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    use hayro_jpeg2000::{DecodeSettings, DecoderContext, Image};
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let img = Image::new(d, &DecodeSettings::default()).ok()?;
        let (w, h) = (img.width() as usize, img.height() as usize);
        if w == 0 || h == 0 || w * h > 16 << 20 {
            return None;
        }
        let mut ctx = DecoderContext::default();
        let dec = img.decode(&mut ctx).ok()?;
        let comps = dec.components().len().max(1);
        let all = dec.data_u8().ok()?;
        let px: Vec<u8> = all.iter().step_by(comps).copied().collect();
        (px.len() == w * h).then_some((w, h, px))
    }))
    .ok()
    .flatten()
}

/// GRB packets -> products.
#[derive(Default)]
pub struct GrbDecoder {
    dem: Option<[AosDemux; 2]>,
    wip: [BTreeMap<u16, Wip>; 2],
    canvas: BTreeMap<u16, Canvas>,
    names: BTreeMap<u16, String>,
    clock: u64,
    pub crc_bad: u64,
    pub packets: u64,
    pub payloads: u64,
    pub blocks: u64,
    pub j2k_bad: u64,
    pub apids: BTreeMap<u16, u64>,
    events: Vec<Decode>,
}

impl GrbDecoder {
    pub fn push_cadu(&mut self, c: &[u8], id: ModeId) {
        if c.len() < CADU {
            return;
        }
        let vcid = c[5] & 0x3F;
        if vcid != 5 && vcid != 6 {
            return;
        }
        let pol = (vcid == 6) as usize;
        let dem = self
            .dem
            .get_or_insert_with(|| [AosDemux::new(MPDU, false), AosDemux::new(MPDU, false)]);
        let mut pk = Vec::new();
        dem[pol].push(c, &mut pk);
        for p in pk {
            self.packet(pol, &p, id);
        }
    }

    fn packet(&mut self, pol: usize, p: &Packet, id: ModeId) {
        self.packets += 1;
        *self.apids.entry(p.apid).or_default() += 1;
        if p.raw.len() < 6 + 8 + 4 {
            return;
        }
        let n = p.raw.len();
        let crc_ok = crc32_hdlc(&p.raw[..n - 4]) == be32_at(&p.raw, n - 4);
        let payload = &p.raw[6..n - 4];
        let w = self.wip[pol].entry(p.apid).or_default();
        if p.seq_flag == 1 || p.seq_flag == 3 {
            let old = std::mem::take(w);
            if old.active && old.valid {
                self.finish(p.apid, old, id);
            }
            if !crc_ok {
                self.crc_bad += 1;
                return;
            }
            let mut nw = Wip {
                active: true,
                valid: true,
                sec: payload[..8].to_vec(),
                data: payload[8..].to_vec(),
            };
            if p.seq_flag == 3 {
                self.finish(p.apid, std::mem::take(&mut nw), id);
            } else {
                *self.wip[pol].entry(p.apid).or_default() = nw;
            }
        } else {
            if !crc_ok {
                self.crc_bad += 1;
                w.active = false;
                w.valid = false;
                return;
            }
            if w.active {
                if w.data.len() + payload.len() > MAX_PAYLOAD {
                    w.active = false;
                    w.valid = false;
                    return;
                }
                w.data.extend_from_slice(&payload[8..]);
            }
            if p.seq_flag == 2 && w.active {
                let done = std::mem::take(w);
                if done.valid {
                    self.finish(p.apid, done, id);
                }
            }
        }
    }

    fn finish(&mut self, apid: u16, w: Wip, id: ModeId) {
        if w.sec.len() < 8 {
            return;
        }
        let variant = ((w.sec[6] & 7) << 2) | (w.sec[7] >> 6);
        self.payloads += 1;
        let d = &w.data;
        let name = product_name(apid);
        if !name.is_empty() {
            self.names.insert(apid, name.clone());
        }
        if variant == 2 || variant == 3 {
            // 1: JPEG 2000 (the others are not used on GRB)
            if d.len() < 34 || d[0] != 1 {
                return;
            }
            let row = (d[11] as usize) << 16 | (d[12] as usize) << 8 | d[13] as usize;
            let (lx, ly) = (be32_at(d, 14) as usize, be32_at(d, 18) as usize);
            let (bh, bw) = (be32_at(d, 22) as usize, be32_at(d, 26) as usize);
            let size = (be32_at(d, 30) as usize).min(d.len() - 34);
            let Some((iw, ih, px)) = j2k_decode(&d[34..34 + size]) else {
                self.j2k_bad += 1;
                return;
            };
            self.blocks += 1;
            self.clock += 1;
            let clock = self.clock;
            let cv = self.canvas.entry(apid).or_insert_with(|| {
                let (fw, fh, f) = match abi_channel(apid) {
                    Some((ch, zone)) => {
                        let res = ABI_RES[ch - 1];
                        let base = [10848.0, 5000.0, 1000.0, 1000.0][zone];
                        let base_h = [10848.0, 3000.0, 1000.0, 1000.0][zone];
                        (
                            (base / res) as usize,
                            (base_h / res) as usize,
                            ((4.0 / res + 0.5) as usize).max(1),
                        )
                    }
                    None => (bw, bh.max(ih), 1),
                };
                let (w, h) = (fw / f, fh / f);
                let ok = w > 0 && h > 0 && w <= 30000 && h <= 30000;
                Canvas {
                    f,
                    w: if ok { w } else { 0 },
                    h: if ok { h } else { 0 },
                    px: if ok { vec![0; w * h] } else { Vec::new() },
                    dirty: false,
                    touched: 0,
                }
            });
            if cv.px.is_empty() {
                return;
            }
            let y0 = ly + row;
            for y in 0..ih {
                let fy = y0 + y;
                if !fy.is_multiple_of(cv.f) {
                    continue;
                }
                let ry = fy / cv.f;
                if ry >= cv.h {
                    break;
                }
                for x in 0..iw {
                    let fx = lx + x;
                    if !fx.is_multiple_of(cv.f) {
                        continue;
                    }
                    let rx = fx / cv.f;
                    if rx >= cv.w {
                        break;
                    }
                    cv.px[ry * cv.w + rx] = px[y * iw + x];
                }
            }
            cv.dirty = true;
            cv.touched = clock;
            self.events.push(
                Decode::new(id, format!("{name}: block at line {y0}, {iw} x {ih}"))
                    .field("apid", format!("0x{apid:03X}"))
                    .field("product", &name)
                    .field("line", y0)
                    .field("x", lx)
                    .field("width", iw)
                    .field("height", ih),
            );
        } else if variant == 0 {
            if d.len() < 21 {
                return;
            }
            let ext = if (0x301..=0x303).contains(&apid) {
                "bin"
            } else {
                "xml"
            };
            let file = format!("{apid:03X}_{}.{ext}", be32_at(d, 1));
            let body = &d[21..];
            let mut dec = Decode::new(
                id,
                format!(
                    "{}: {file}, {} bytes",
                    if name.is_empty() { "GRB" } else { &name },
                    body.len()
                ),
            )
            .field("apid", format!("0x{apid:03X}"))
            .field("file", &file)
            .field("bytes", body.len());
            if ext == "xml" {
                let text: String = body
                    .iter()
                    .take(200)
                    .map(|&b| {
                        if (32..127).contains(&b) {
                            b as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                dec = dec.field("text", text);
            }
            self.events.push(dec);
        }
    }

    fn images(&mut self, out: &mut RxOutput) {
        for (apid, cv) in self.canvas.iter_mut() {
            if !cv.dirty || cv.px.is_empty() {
                continue;
            }
            cv.dirty = false;
            let mut rgba = Vec::with_capacity(cv.px.len() * 4);
            for &v in &cv.px {
                rgba.extend_from_slice(&[v, v, v, 255]);
            }
            out.images.push(ImageOut {
                key: format!("grb_{apid:03x}"),
                title: format!("GOES GRB {}", product_name(*apid)),
                width: cv.w as u32,
                height: cv.h as u32,
                rgba,
                partial: true,
            });
        }
    }
}

// ------------------------------------------------------------------ UHRIT

/// UHRIT CADUs -> xRIT files.
#[derive(Default)]
pub struct UhritDecoder {
    dem: BTreeMap<u8, AosDemux>,
    wip: BTreeMap<(u8, u16), Vec<u8>>,
    pub crc_bad: u64,
    pub frame_crc_bad: u64,
    pub packets: u64,
    pub files: u64,
    pub apids: BTreeMap<u16, u64>,
    done: Vec<(Vec<u8>, u8, u16)>,
}

/// The file name record (type 4) of an xRIT header.
pub fn xrit_annotation(f: &[u8]) -> Option<String> {
    if f.len() < 16 || f[0] != 0 {
        return None;
    }
    let total = be32_at(f, 4) as usize;
    if total > f.len() {
        return None;
    }
    let mut at = 0;
    while at + 3 <= total {
        let ty = f[at];
        let len = (f[at + 1] as usize) << 8 | f[at + 2] as usize;
        if len < 3 || at + len > total {
            return None;
        }
        if ty == 4 {
            return Some(String::from_utf8_lossy(&f[at + 3..at + len]).into_owned());
        }
        at += len;
    }
    None
}

impl UhritDecoder {
    pub fn push_cadu(&mut self, c: &[u8]) {
        if c.len() < CADU {
            return;
        }
        let have = (c[2046] as u16) << 8 | c[2047] as u16;
        if crc16_ccitt(&c[4..2046], 0xFFFF) != have {
            self.frame_crc_bad += 1;
            return;
        }
        let vc = c[5] & 0x3F;
        if vc == 63 {
            return;
        }
        if self.dem.len() >= 64 && !self.dem.contains_key(&vc) {
            return;
        }
        let mut pk = Vec::new();
        self.dem
            .entry(vc)
            .or_insert_with(|| AosDemux::new(MPDU, true))
            .push(c, &mut pk);
        for p in pk {
            self.packet(vc, &p);
        }
    }

    fn finish(&mut self, key: (u8, u16)) {
        if let Some(f) = self.wip.remove(&key)
            && f.len() >= 10
        {
            self.files += 1;
            self.done.push((f[10..].to_vec(), key.0, key.1));
        }
    }

    fn packet(&mut self, vc: u8, p: &Packet) {
        self.packets += 1;
        *self.apids.entry(p.apid).or_default() += 1;
        if p.raw.len() < 6 + 4 {
            return;
        }
        let key = (vc, p.apid);
        let n = p.raw.len();
        if crc32_hdlc(&p.raw[..n - 4]) != be32_at(&p.raw, n - 4) {
            self.crc_bad += 1;
            self.wip.remove(&key);
            return;
        }
        let plen = n - 6;
        let body = || p.raw[6 + 8.min(plen)..n - 4].to_vec();
        match p.seq_flag {
            1 | 3 => {
                if self.wip.get(&key).is_some_and(|f| !f.is_empty()) {
                    self.finish(key);
                }
                if plen >= 12 {
                    self.wip.insert(key, body());
                }
                if p.seq_flag == 3 {
                    self.finish(key);
                }
            }
            _ => {
                if let Some(f) = self.wip.get_mut(&key)
                    && !f.is_empty()
                    && plen >= 12
                {
                    if f.len() + plen > MAX_PAYLOAD {
                        self.wip.remove(&key);
                        return;
                    }
                    f.extend_from_slice(&p.raw[14..n - 4]);
                }
                if p.seq_flag == 2 && self.wip.get(&key).is_some_and(|f| !f.is_empty()) {
                    self.finish(key);
                }
            }
        }
        if self.wip.len() > 256 {
            self.wip.clear();
        }
    }
}

// ------------------------------------------------------------------ receiver

#[derive(Default)]
struct Sink {
    cadu: CaduStream,
    out: Vec<Vec<u8>>,
    frames: u64,
}

impl DemodSink for Sink {
    fn bbframe(&mut self, f: &BbFrame) {
        self.frames += 1;
        self.cadu.push(f.data_field(), &mut self.out);
    }
}

pub struct S2Receiver {
    id: ModeId,
    profile: Profile,
    rate: f64,
    sym: f64,
    dem: Demod,
    sink: Sink,
    grb: GrbDecoder,
    uhrit: UhritDecoder,
    cadus: u64,
    vcid: [u64; 64],
    last: Option<(u32, u32)>,
    n_in: u64,
    last_good: f64,
    next_img: f64,
    next_tab: f64,
    budget: f64,
    budget_t: f64,
    skipped: u64,
    log: VecDeque<String>,
}

impl S2Receiver {
    pub fn new(id: ModeId, profile: Profile, rate: f64) -> Self {
        Self::with_symbol_rate(id, profile, rate, profile.link(0).sym)
    }

    /// A receiver for a slower copy of the link (the tests).
    pub fn with_symbol_rate(id: ModeId, profile: Profile, rate: f64, sym: f64) -> Self {
        let l = profile.link(0);
        let mut dem = Demod::new(rate);
        dem.set_standard(Standard::DvbS2);
        dem.set_symbol_rate(Some(sym));
        dem.set_roll_off(Some(l.rrc));
        S2Receiver {
            id,
            profile,
            rate,
            sym,
            dem,
            sink: Sink::default(),
            grb: GrbDecoder::default(),
            uhrit: UhritDecoder::default(),
            cadus: 0,
            vcid: [0; 64],
            last: None,
            n_in: 0,
            last_good: -1e9,
            next_img: 0.0,
            next_tab: 0.0,
            budget: 20.0,
            budget_t: 0.0,
            skipped: 0,
            log: VecDeque::new(),
        }
    }

    pub fn cadus(&self) -> u64 {
        self.cadus
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn take_budget(&mut self) -> bool {
        let now = self.now();
        self.budget = (self.budget + (now - self.budget_t) * 20.0).min(20.0);
        self.budget_t = now;
        if self.budget >= 1.0 {
            self.budget -= 1.0;
            true
        } else {
            self.skipped += 1;
            false
        }
    }
}

impl Receiver for S2Receiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.dem.process(iq, &mut self.sink);
        self.n_in += iq.len() as u64;
        let cadus = std::mem::take(&mut self.sink.out);
        for c in &cadus {
            self.cadus += 1;
            self.last_good = self.now();
            if let Some((s, v)) = frame_ids(c) {
                self.vcid[v as usize & 63] += 1;
                self.last = Some((s, v));
            }
            if self.profile == Profile::Grb {
                self.grb.push_cadu(c, self.id);
            } else {
                self.uhrit.push_cadu(c);
            }
        }
        for d in std::mem::take(&mut self.grb.events) {
            // a data product is always listed; picture blocks within the budget
            if d.summary.contains("block at") && !self.take_budget() {
                continue;
            }
            out.decodes.push(d);
        }
        for (f, vc, apid) in std::mem::take(&mut self.uhrit.done) {
            let name = xrit_annotation(&f)
                .unwrap_or_else(|| format!("vc{vc}_apid{apid}_{}.lrit", self.uhrit.files));
            let name: String = name
                .chars()
                .map(|c| {
                    if c == '/' || c == '\\' || c == ':' || (c as u32) < 32 {
                        '_'
                    } else {
                        c
                    }
                })
                .collect();
            self.log.push_back(format!("{name} ({} bytes)", f.len()));
            while self.log.len() > 32 {
                self.log.pop_front();
            }
            out.decodes.push(
                Decode::new(self.id, format!("xRIT file {name}, {} bytes", f.len()))
                    .field("file", &name)
                    .field("bytes", f.len())
                    .field("vcid", vc)
                    .field("apid", apid)
                    .field("file_type", f.get(3).copied().unwrap_or(0)),
            );
        }
        let now = self.now();
        if now >= self.next_img {
            self.next_img = now + 1.0;
            self.grb.images(out);
        }
        if now >= self.next_tab && self.cadus > 0 {
            self.next_tab = now + 1.0;
            let apids = if self.profile == Profile::Grb {
                &self.grb.apids
            } else {
                &self.uhrit.apids
            };
            let mut rows: Vec<(u16, u64)> = apids.iter().map(|(&a, &n)| (a, n)).collect();
            rows.sort_by_key(|r| std::cmp::Reverse(r.1));
            rows.truncate(32);
            out.tables.push(TableOut {
                key: "apids".into(),
                title: "APIDs".into(),
                columns: vec!["APID".into(), "product".into(), "packets".into()],
                rows: rows
                    .iter()
                    .map(|(a, n)| vec![format!("0x{a:03X}"), product_name(*a), n.to_string()])
                    .collect(),
            });
            out.tables.push(TableOut {
                key: "vcids".into(),
                title: "Virtual channels".into(),
                columns: vec!["VCID".into(), "frames".into()],
                rows: self
                    .vcid
                    .iter()
                    .enumerate()
                    .filter(|(_, n)| **n > 0)
                    .map(|(v, n)| vec![v.to_string(), n.to_string()])
                    .collect(),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let st = self.dem.status();
        let locked = self.cadus > 0 && self.now() - self.last_good < 3.0;
        let name = if self.profile == Profile::Grb {
            "GOES GRB"
        } else {
            "GK-2A UHRIT"
        };
        let text = if locked {
            if self.profile == Profile::Grb {
                format!(
                    "{name}, {} frames, {} packets, {} picture blocks{}{} ({})",
                    self.cadus,
                    self.grb.packets,
                    self.grb.blocks,
                    if self.grb.crc_bad > 0 {
                        format!(", {} packet CRC failed", self.grb.crc_bad)
                    } else {
                        String::new()
                    },
                    if self.grb.j2k_bad > 0 {
                        format!(", {} JPEG 2000 blocks failed", self.grb.j2k_bad)
                    } else {
                        String::new()
                    },
                    st.modcod
                )
            } else {
                format!(
                    "{name}, {} frames ({} CRC failed), {} packets, {} files ({})",
                    self.cadus,
                    self.uhrit.frame_crc_bad,
                    self.uhrit.packets,
                    self.uhrit.files,
                    st.modcod
                )
            }
        } else {
            format!("{name}, DVB-S2 {}", st.state)
        };
        RxStatus {
            locked,
            level_db: -200.0,
            snr_db: st.snr_db,
            text,
            decodes: self.cadus,
        }
    }

    fn reset(&mut self) {
        *self = S2Receiver::with_symbol_rate(self.id, self.profile, self.rate, self.sym);
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(onair_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
}

// ------------------------------------------------------------------ test signal

fn split(apid: u16, seq: &mut u16, variant: u8, payload: &[u8], chunk: usize) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut at = 0;
    let mut first = true;
    loop {
        let n = chunk.min(payload.len() - at);
        let last = at + n == payload.len();
        let flag = match (first, last) {
            (true, true) => 3,
            (true, false) => 1,
            (false, true) => 2,
            _ => 0,
        };
        let mut raw = vec![0u8; 14];
        raw[0] = 0x08 | (apid >> 8) as u8;
        raw[1] = apid as u8;
        raw[2] = (flag << 6) | ((*seq >> 8) & 0x3F) as u8;
        raw[3] = *seq as u8;
        *seq = (*seq + 1) & 0x3FFF;
        raw[12] = (variant >> 2) & 7;
        raw[13] = (variant & 3) << 6;
        raw.extend_from_slice(&payload[at..at + n]);
        let len = raw.len() + 4 - 7;
        raw[4] = (len >> 8) as u8;
        raw[5] = len as u8;
        let crc = crc32_hdlc(&raw);
        raw.extend_from_slice(&crc.to_be_bytes());
        out.push(raw);
        at += n;
        first = false;
        if at >= payload.len() {
            break;
        }
    }
    out
}

/// The packets of one GRB image block.
#[allow(clippy::too_many_arguments)]
pub fn grb_image_packets(
    apid: u16,
    seq: &mut u16,
    secs: u32,
    code: &[u8],
    lx: u32,
    ly: u32,
    row: u32,
    h: u32,
    w: u32,
) -> Vec<Vec<u8>> {
    let mut p = vec![1u8];
    p.extend_from_slice(&secs.to_be_bytes());
    p.extend_from_slice(&[0; 4]);
    p.extend_from_slice(&[0, 0]);
    p.extend_from_slice(&[(row >> 16) as u8, (row >> 8) as u8, row as u8]);
    for v in [lx, ly, h, w, code.len() as u32] {
        p.extend_from_slice(&v.to_be_bytes());
    }
    p.extend_from_slice(code);
    split(apid, seq, 2, &p, 7000)
}

/// The packets of a generic GRB payload.
pub fn grb_generic_packets(apid: u16, seq: &mut u16, secs: u32, data: &[u8]) -> Vec<Vec<u8>> {
    let mut p = vec![0u8; 21];
    p[1..5].copy_from_slice(&secs.to_be_bytes());
    p.extend_from_slice(data);
    split(apid, seq, 0, &p, 7000)
}

/// CADU bytes of the test signal (GRB or UHRIT).
struct CaduSource {
    profile: Profile,
    stream: VecDeque<u8>,
    counter: u32,
    seq: u16,
    line: u32,
}

impl CaduSource {
    fn add_packets(&mut self, pkts: &[Vec<u8>], vcid: u32) {
        let mut ps = Vec::new();
        let mut starts = Vec::new();
        for p in pkts {
            starts.push(ps.len());
            ps.extend_from_slice(p);
        }
        let mut pos = 0;
        let mut cadu = vec![0u8; CADU];
        while pos < ps.len() {
            build_aos_frame(
                0x12,
                vcid,
                self.counter,
                MPDU,
                &ps,
                &mut pos,
                &mut cadu,
                &starts,
            );
            self.counter = (self.counter + 1) & 0xFF_FFFF;
            if self.profile == Profile::Uhrit {
                let crc = crc16_ccitt(&cadu[4..2046], 0xFFFF);
                cadu[2046] = (crc >> 8) as u8;
                cadu[2047] = crc as u8;
            }
            self.stream.extend(cadu.iter());
        }
    }

    fn grb_next(&mut self) {
        // a CONUS block of ABI channel 13 and a metadata payload, a new block row each time
        let (apid, w, h) = (0xBCu16, 64usize, 16usize);
        let px: Vec<u16> = (0..w * h)
            .map(|i| {
                let (x, y) = (i % w, i / w);
                (((x ^ (y + self.line as usize)) * 91) & 0xFFF) as u16
            })
            .collect();
        let code = j2kenc::encode_lossless(&px, w, h, 12, 3);
        let mut pk = grb_image_packets(
            apid,
            &mut self.seq,
            123_456,
            &code,
            0,
            0,
            self.line * h as u32,
            h as u32,
            w as u32,
        );
        let meta = b"<grb>GOES-R test product</grb>".repeat(2);
        pk.extend(grb_generic_packets(0x580, &mut self.seq, 123_456, &meta));
        self.add_packets(&pk, 5);
        self.line = (self.line + 1) % 40;
    }

    fn uhrit_next(&mut self) {
        // one small xRIT file: primary header + annotation, then data
        let ann = format!("IMG_TEST_{:04}", self.line);
        let hdr = 16 + 3 + ann.len() as u32;
        let mut xrit = vec![0u8, 0, 16, 0];
        xrit.extend_from_slice(&hdr.to_be_bytes());
        xrit.extend_from_slice(&[0; 8]);
        xrit.extend_from_slice(&[4, 0, (3 + ann.len()) as u8]);
        xrit.extend_from_slice(ann.as_bytes());
        for i in 0..6000u32 {
            xrit.push((i * 37 + self.line) as u8);
        }
        let mut file = vec![0u8; 10];
        file.extend_from_slice(&xrit);
        let mut pk = Vec::new();
        let mut at = 0;
        let mut first = true;
        while at < file.len() {
            let n = 3000.min(file.len() - at);
            let last = at + n == file.len();
            let flag: u8 = match (first, last) {
                (true, true) => 3,
                (true, false) => 1,
                (false, true) => 2,
                _ => 0,
            };
            let mut r = vec![0u8; 14];
            r[0] = 0x08;
            r[1] = 0x20;
            r[2] = flag << 6 | ((self.seq >> 8) & 0x3F) as u8;
            r[3] = self.seq as u8;
            self.seq = (self.seq + 1) & 0x3FFF;
            r.extend_from_slice(&file[at..at + n]);
            // the secondary header flag extends the length by 8 on this link
            let len = r.len() + 4 - 6 - 8 - 1;
            r[0] |= 0x08;
            r[4] = (len >> 8) as u8;
            r[5] = len as u8;
            let crc = crc32_hdlc(&r);
            r.extend_from_slice(&crc.to_be_bytes());
            pk.push(r);
            at += n;
            first = false;
        }
        self.add_packets(&pk, 7);
        self.line += 1;
    }

    fn bytes(&mut self, n: usize) -> Vec<u8> {
        while self.stream.len() < n {
            if self.profile == Profile::Grb {
                self.grb_next();
            } else {
                self.uhrit_next();
            }
        }
        self.stream.drain(..n).collect()
    }
}

/// The test signal of GRB (QPSK 9/10) or UHRIT (8PSK 2/3, pilots).
pub struct S2Gen {
    id: ModeId,
    sig: Signal,
}

impl S2Gen {
    pub fn new(id: ModeId, profile: Profile, rate: f64) -> Self {
        Self::with(id, profile, rate, profile.link(0).sym, 12.0, 0.0, 0.0)
    }

    /// `sym` symbols a second at `esn0_db`, `cfo_hz` off and the symbol clock `clock_ppm` fast.
    pub fn with(
        id: ModeId,
        profile: Profile,
        rate: f64,
        sym: f64,
        esn0_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
    ) -> Self {
        let l = profile.link(0);
        let step = if profile == Profile::Grb {
            Step {
                modulation: 0,
                rate: 10,
                short: false,
                pilots: false,
            }
        } else {
            Step {
                modulation: 1,
                rate: 5,
                short: false,
                pilots: true,
            }
        };
        let mut src = CaduSource {
            profile,
            stream: VecDeque::new(),
            counter: 0,
            seq: 0,
            line: 0,
        };
        let field: FieldSource = Box::new(move |n| src.bytes(n));
        let mut tx = S2Tx::new(
            S2TxConfig {
                step,
                roll_off: l.rrc,
                ..Default::default()
            },
            None,
            Some(field),
        );
        let sig = Signal::new(
            SignalConfig {
                sample_rate: rate,
                symbol_rate: sym,
                roll_off: l.rrc,
                esn0_db,
                cfo_hz,
                clock_ppm,
                level: 0.2,
                ..Default::default()
            },
            Box::new(move |o| tx.generate(o)),
        );
        S2Gen { id, sig }
    }
}

impl Generator for S2Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}
