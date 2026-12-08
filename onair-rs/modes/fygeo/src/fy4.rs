// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FengYun-4 LRIT (FY-4A: DVB-S2 QPSK 2/5 at 90 ksym/s; FY-4B: QPSK 8/9 at 120 ksym/s) and FY-4A
//! HRIT-II/III (QPSK 5/6 at 1 Msym/s): port of the FY-4 parts of core/src/fygeo (fygeo_proto.cpp,
//! fygeo_rx.cpp, fygeo_gen.cpp; the layouts follow SatDump, GPL-3.0, see THIRD_PARTY.md).
//!
//! The DVB-S2 baseband frames carry MPEG transport stream packets; on one PID a payload of about 1064
//! bytes holds a 40 byte IP/UDP style header and a 1024 byte CADU (1ACFFC1D, then a CCSDS AOS VCDU of
//! 1020 bytes: 6 byte header, 2 byte M_PDU header, 1012 bytes of packet zone; no Reed-Solomon). CP_PDUs
//! and files are the LRIT transport layer (xrit/proto.rs, raw mode, no packet CRC). The file headers are
//! FY-4's dialect: primary header, image information (type 1: satellite and instrument name, channel
//! and segment numbers), navigation (2, floats), annotation (4: the product's file name), time stamp
//! (5), key (7: non-zero = encrypted; such files are kept as they came, as in the C++). Pictures are
//! JPEG 2000 codestreams, one file for each segment, put together per channel and region.
//!
//! The DVB-S2 demodulator, LDPC and BCH are the `onair-mode-dvbs` library.

use crate::xrit::proto::{Assembler, FileOut, Mux};
use onair_core::{
    Complex32, Decode, Error, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut, TextOut,
};
use onair_mode_dvbs::demod::{Demod, DemodSink, Standard};
use onair_mode_dvbs::s2::tx::{S2Tx, S2TxConfig, Step};
use onair_mode_dvbs::signal::{Signal, SignalConfig};
use std::collections::{HashMap, VecDeque};

pub const LRIT_ID: ModeId = ModeId("fy_4_lrit");
pub const HRIT_ID: ModeId = ModeId("fy_4a_hrit_ii_iii");
pub const LRIT_RATE: f64 = 500_000.0;
pub const HRIT_RATE: f64 = 2_400_000.0;
pub const ZONE: usize = 1012;
pub const CADU: usize = 1024;
pub const ASM: u32 = 0x1ACF_FC1D;
pub const PID: u16 = 3004;
const SCID: u32 = 0x64;
const MAX_PRODUCTS: usize = 60;
const PIXEL_BUDGET: usize = 120_000_000;
const MAX_SIDE: usize = 2048;

/// The FY-4 links of the C++ (fygeo_tel.h).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Link {
    Fy4aLrit,
    Fy4bLrit,
    Fy4aHrit,
}

impl Link {
    pub fn name(self) -> &'static str {
        match self {
            Link::Fy4aLrit => "FY-4A LRIT",
            Link::Fy4bLrit => "FY-4B LRIT",
            Link::Fy4aHrit => "FY-4A HRIT-II/III",
        }
    }
    pub fn symbol_rate(self) -> f64 {
        match self {
            Link::Fy4aLrit => 90e3,
            Link::Fy4bLrit => 120e3,
            Link::Fy4aHrit => 1e6,
        }
    }
    /// The DVB-S2 code rate index (onair-mode-dvbs: 2 = 2/5, 9 = 8/9, 8 = 5/6).
    pub fn code_rate(self) -> usize {
        match self {
            Link::Fy4aLrit => 2,
            Link::Fy4bLrit => 9,
            Link::Fy4aHrit => 8,
        }
    }
    pub fn id(self) -> ModeId {
        if self == Link::Fy4aHrit {
            HRIT_ID
        } else {
            LRIT_ID
        }
    }
    pub fn rate(self) -> f64 {
        if self == Link::Fy4aHrit {
            HRIT_RATE
        } else {
            LRIT_RATE
        }
    }
}

// ------------------------------------------------------------------------------- file headers

fn be16(p: &[u8]) -> u32 {
    (p[0] as u32) << 8 | p[1] as u32
}
fn be32(p: &[u8]) -> u32 {
    be16(p) << 16 | be16(&p[2..])
}
fn text(p: &[u8]) -> String {
    String::from_utf8_lossy(p)
        .trim_end_matches(['\0', ' '])
        .to_string()
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Fy4Headers {
    pub file_type: i32,
    pub header_length: u32,
    pub data_bits: u64,
    pub has_image: bool,
    pub sat_name: String,
    pub inst_name: String,
    pub bpp: i32,
    pub columns: i32,
    pub lines: i32,
    pub compression: i32,
    pub channel: i32,
    pub total_seg: i32,
    pub seg_no: i32,
    pub seg_pos: i32,
    pub seg_line: i32,
    pub algo: i32,
    pub lossless: i32,
    pub level: i32,
    pub has_nav: bool,
    pub projection: String,
    pub cfac: f32,
    pub lfac: f32,
    pub coff: f32,
    pub loff: f32,
    pub annotation: String,
    pub has_time: bool,
    pub days: i32,
    pub ms_of_day: u32,
    pub has_key: bool,
    pub key: u32,
}

pub fn parse_headers(p: &[u8]) -> Option<Fy4Headers> {
    if p.len() < 16 || p[0] != 0 || be16(&p[1..]) != 16 {
        return None;
    }
    let mut h = Fy4Headers {
        file_type: p[3] as i32,
        header_length: be32(&p[4..]),
        data_bits: (be32(&p[8..]) as u64) << 32 | be32(&p[12..]) as u64,
        ..Default::default()
    };
    let hl = h.header_length as usize;
    if hl < 16 || hl > p.len() {
        return None;
    }
    let mut i = 16;
    while i + 3 <= hl {
        let ty = p[i];
        let len = be16(&p[i + 1..]) as usize;
        if len < 3 || i + len > hl {
            return None;
        }
        let r = &p[i + 3..i + len];
        let f32_ = |o: usize| f32::from_bits(be32(&r[o..]));
        match ty {
            1 if r.len() >= 29 => {
                h.has_image = true;
                h.sat_name = text(&r[..9]);
                h.inst_name = text(&r[9..16]);
                h.bpp = r[16] as i32;
                h.columns = be16(&r[17..]) as i32;
                h.lines = be16(&r[19..]) as i32;
                h.compression = r[21] as i32;
                h.channel = r[22] as i32;
                h.total_seg = r[23] as i32;
                h.seg_no = r[24] as i32;
                h.seg_pos = r[25] as i32;
                h.seg_line = be16(&r[26..]) as i32;
                h.algo = (r[28] >> 7) as i32;
                h.lossless = (r[28] >> 6 & 1) as i32;
                h.level = (r[28] & 63) as i32;
            }
            2 if r.len() >= 48 => {
                h.has_nav = true;
                h.projection = text(&r[..32]);
                h.cfac = f32_(32);
                h.lfac = f32_(36);
                h.coff = f32_(40);
                h.loff = f32_(44);
            }
            4 => h.annotation = text(r),
            5 if r.len() >= 7 => {
                h.has_time = true;
                h.days = be16(&r[1..]) as i32;
                h.ms_of_day = be32(&r[3..]);
            }
            7 if r.len() >= 4 => {
                h.has_key = true;
                h.key = be32(r);
            }
            _ => {}
        }
        i += len;
    }
    Some(h)
}

pub fn build_headers(h: &Fy4Headers) -> Vec<u8> {
    let mut s = Vec::new();
    let rec = |s: &mut Vec<u8>, ty: u8, b: &[u8]| {
        s.push(ty);
        s.extend_from_slice(&(b.len() as u16 + 3).to_be_bytes());
        s.extend_from_slice(b);
    };
    let pad = |t: &str, n: usize| {
        let mut b = t.as_bytes().to_vec();
        b.resize(n, b' ');
        b
    };
    if h.has_image {
        let mut b = pad(&h.sat_name, 9);
        b.extend_from_slice(&pad(&h.inst_name, 7));
        b.push(h.bpp as u8);
        b.extend_from_slice(&(h.columns as u16).to_be_bytes());
        b.extend_from_slice(&(h.lines as u16).to_be_bytes());
        b.extend_from_slice(&[
            h.compression as u8,
            h.channel as u8,
            h.total_seg as u8,
            h.seg_no as u8,
            h.seg_pos as u8,
        ]);
        b.extend_from_slice(&(h.seg_line as u16).to_be_bytes());
        b.push(((h.algo & 1) << 7 | (h.lossless & 1) << 6 | (h.level & 63)) as u8);
        rec(&mut s, 1, &b);
    }
    if h.has_nav {
        let mut b = pad(&h.projection, 32);
        for v in [h.cfac, h.lfac, h.coff, h.loff] {
            b.extend_from_slice(&v.to_bits().to_be_bytes());
        }
        rec(&mut s, 2, &b);
    }
    if !h.annotation.is_empty() {
        rec(&mut s, 4, h.annotation.as_bytes());
    }
    if h.has_time {
        let mut b = vec![0x40];
        b.extend_from_slice(&(h.days as u16).to_be_bytes());
        b.extend_from_slice(&h.ms_of_day.to_be_bytes());
        rec(&mut s, 5, &b);
    }
    if h.has_key {
        rec(&mut s, 7, &h.key.to_be_bytes());
    }
    let mut out = vec![0, 0, 16, h.file_type as u8];
    out.extend_from_slice(&(16 + s.len() as u32).to_be_bytes());
    out.extend_from_slice(&h.data_bits.to_be_bytes());
    out.extend_from_slice(&s);
    out
}

/// Unix seconds of the time stamp (None: none).
pub fn header_time(h: &Fy4Headers) -> Option<f64> {
    h.has_time
        .then(|| (h.days as f64 - 4383.0) * 86400.0 + h.ms_of_day as f64 / 1000.0)
}

/// Days since 1970-01-01 of a civil date.
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// "YYYY-MM-DD HH:MMZ" of unix seconds.
fn utc_text(t: f64) -> String {
    let s = t.floor() as i64;
    let (days, sod) = (s.div_euclid(86400), s.rem_euclid(86400));
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + (m <= 2) as i64;
    format!(
        "{y:04}-{m:02}-{d:02} {:02}:{:02}Z",
        sod / 3600,
        sod / 60 % 60
    )
}

/// The pieces of a FY-4 file name
/// `FY4A-_AGRI--_N_DISK_1047E_L1-_FDI-_MULT_NOM_20230101000000_20230101001459_4000M_V0001.HDF`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Fy4Name {
    pub sat: String,
    pub instrument: String,
    pub region: String,
    pub channel: String,
    pub start_sec: f64,
    /// sat/region/start: the segments of one picture have the same.
    pub group: String,
}

pub fn parse_name(a: &str) -> Option<Fy4Name> {
    let parts: Vec<&str> = a.split('_').collect();
    if parts.len() != 13 || parts[0].len() != 5 || !parts[0].starts_with("FY4") {
        return None;
    }
    let t = parts[9];
    if t.len() < 14 || !t.as_bytes()[..14].iter().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let n = |a: usize, b: usize| t[a..b].parse::<i64>().unwrap_or(0);
    let start = days_from_civil(n(0, 4), n(4, 6), n(6, 8)) * 86400
        + n(8, 10) * 3600
        + n(10, 12) * 60
        + n(12, 14);
    let sat = format!("FY-4{}", &parts[0][3..4]);
    let instrument = parts[1].replace('-', " ").trim_end().to_string();
    Some(Fy4Name {
        group: format!("{sat}/{}/{}", parts[3], parts[9]),
        sat,
        instrument,
        region: parts[3].to_string(),
        channel: parts[7].to_string(),
        start_sec: start as f64,
    })
}

// ------------------------------------------------------------------------------- CADUs in TS

/// Wraps a CADU as the DVB-S2 stream carries it: a 40 byte header, then the CADU, over 188 byte TS
/// packets of `pid` (PUSI on the first, pointer field 0). `cc` is the continuity counter.
pub fn cadu_to_ts(cadu: &[u8], pid: u16, cc: &mut u8, out: &mut Vec<u8>) {
    let mut pay = vec![0u8; 40];
    pay[0] = 0x45;
    pay[9] = 17;
    pay.extend_from_slice(cadu);
    let mut pos = 0;
    let mut first = true;
    while pos < pay.len() {
        let mut t = [0xFFu8; 188];
        t[0] = 0x47;
        t[1] = (if first { 0x40 } else { 0 }) | (pid >> 8 & 0x1F) as u8;
        t[2] = pid as u8;
        t[3] = 0x10 | (*cc & 15);
        *cc = (*cc + 1) & 15;
        let mut o = 4;
        if first {
            t[o] = 0;
            o += 1;
        }
        let k = (pay.len() - pos).min(188 - o);
        t[o..o + k].copy_from_slice(&pay[pos..pos + k]);
        pos += k;
        first = false;
        out.extend_from_slice(&t);
    }
}

/// TS packets in, CADUs out (any PID whose reassembled payload holds the sync word in its first 128
/// bytes).
#[derive(Default)]
pub struct TsCadus {
    pids: HashMap<u16, (Vec<u8>, bool, u64)>,
    pub packets: u64,
    pub cadus: u64,
    pub ts_errors: u64,
}

impl TsCadus {
    pub fn push(&mut self, t: &[u8; 188], out: &mut Vec<Vec<u8>>) {
        self.packets += 1;
        if t[0] != 0x47 || t[1] & 0x80 != 0 {
            self.ts_errors += 1;
            return;
        }
        let pid = ((t[1] & 0x1F) as u16) << 8 | t[2] as u16;
        if pid == 0x1FFF {
            return;
        }
        let afc = t[3] >> 4 & 3;
        if afc == 0 || afc == 2 {
            return;
        }
        let mut off = 4;
        if afc == 3 {
            off += 1 + t[4] as usize;
        }
        if off >= 188 {
            return;
        }
        if self.pids.len() > 64 && !self.pids.contains_key(&pid) {
            return;
        }
        let e = self.pids.entry(pid).or_insert((Vec::new(), false, 0));
        e.2 += 1;
        let emit = |cur: &[u8], cadus: &mut u64, out: &mut Vec<Vec<u8>>| {
            if cur.len() < 40 + CADU {
                return;
            }
            let lim = (cur.len() - CADU).min(128);
            for k in 0..=lim {
                if be32(&cur[k..]) == ASM {
                    *cadus += 1;
                    out.push(cur[k..k + CADU].to_vec());
                    break;
                }
            }
        };
        if t[1] & 0x40 != 0 {
            let ptr = t[off] as usize;
            if off + 1 + ptr > 188 {
                e.1 = false;
                return;
            }
            if e.1 {
                e.0.extend_from_slice(&t[off + 1..off + 1 + ptr]);
                emit(&e.0, &mut self.cadus, out);
            }
            e.0.clear();
            e.0.extend_from_slice(&t[off + 1 + ptr..]);
            e.1 = true;
        } else if e.1 {
            e.0.extend_from_slice(&t[off..]);
            if e.0.len() > 8192 {
                e.1 = false;
            }
        }
    }

    /// PIDs seen and their packet counts, busiest first.
    pub fn pid_list(&self) -> Vec<(u16, u64)> {
        let mut v: Vec<(u16, u64)> = self.pids.iter().map(|(&p, e)| (p, e.2)).collect();
        v.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        v
    }
}

// ------------------------------------------------------------------------------- products

#[derive(Clone, Debug)]
pub struct Product {
    pub id: u64,
    pub name: String,
    pub kind: &'static str,
    pub vcid: usize,
    pub apid: u16,
    pub w: usize,
    pub h: usize,
    pub pix: Vec<u8>,
    pub row_done: Vec<bool>,
    pub rows_done: usize,
    pub segs_done: i32,
    pub segs_total: i32,
    pub data: Vec<u8>,
    pub text: String,
    pub note: String,
    pub bytes: u64,
    pub complete: bool,
    pub errors: bool,
    dirty: bool,
    group: String,
}

fn printable(d: &[u8]) -> bool {
    !d.is_empty()
        && d.iter()
            .filter(|&&c| c < 9 || (c > 13 && c < 32) || c > 126)
            .count()
            * 20
            < d.len()
}

fn region_name(r: &str) -> Option<&'static str> {
    match r {
        "DISK" => Some("full disk"),
        "REGC" => Some("China"),
        "REGE" => Some("East Asia"),
        _ => None,
    }
}

/// Signal-level DVB-S2 sink: TS -> CADUs -> VCDUs -> whole files.
struct Chain {
    ts: TsCadus,
    asmb: Assembler,
    cadus: Vec<Vec<u8>>,
}

impl DemodSink for Chain {
    fn ts_packet(&mut self, p: &[u8; 188]) {
        self.ts.push(p, &mut self.cadus);
        for c in std::mem::take(&mut self.cadus) {
            self.asmb.push(&c[4..]);
        }
    }
}

pub struct Fy4Receiver {
    link: Link,
    rate: f64,
    sym_override: Option<f64>,
    dem: Demod,
    chain: Chain,
    products: VecDeque<Product>,
    next_id: u64,
    pub image_segments: u64,
    pub images_done: u64,
    pub encrypted: u64,
    pub header_errors: u64,
    n_in: u64,
    next_pub: u64,
    pending: Vec<Decode>,
    texts: Vec<TextOut>,
}

impl Fy4Receiver {
    pub fn new(link: Link) -> Self {
        let mut asmb = Assembler::new(ZONE, crate::xrit::proto::Dialect::Goes);
        asmb.set_raw(true, false);
        let rate = link.rate();
        let mut r = Fy4Receiver {
            link,
            rate,
            sym_override: None,
            dem: Demod::new(rate),
            chain: Chain {
                ts: TsCadus::default(),
                asmb,
                cadus: Vec::new(),
            },
            products: VecDeque::new(),
            next_id: 1,
            image_segments: 0,
            images_done: 0,
            encrypted: 0,
            header_errors: 0,
            n_in: 0,
            next_pub: 0,
            pending: Vec::new(),
            texts: Vec::new(),
        };
        r.setup_demod();
        r
    }

    fn setup_demod(&mut self) {
        self.dem = Demod::new(self.rate);
        self.dem.set_standard(Standard::DvbS2);
        self.dem
            .set_symbol_rate(Some(self.sym_override.unwrap_or(self.link.symbol_rate())));
        self.dem.set_roll_off(Some(0.25));
    }

    pub fn products(&self) -> impl Iterator<Item = &Product> {
        self.products.iter()
    }

    fn add_product(&mut self, mut p: Product) -> u64 {
        p.id = self.next_id;
        self.next_id += 1;
        let id = p.id;
        self.products.push_front(p);
        self.products.truncate(MAX_PRODUCTS);
        let mut total = 0;
        let mut cut = self.products.len();
        for (i, q) in self.products.iter().enumerate() {
            total += q.pix.len();
            if total > PIXEL_BUDGET && i > 0 {
                cut = i;
                break;
            }
        }
        self.products.truncate(cut);
        id
    }

    fn files(&mut self) {
        for f in std::mem::take(&mut self.chain.asmb.raw_files) {
            self.file(&f.file, f.vcid, f.apid, f.errors);
        }
    }

    fn file(&mut self, f: &[u8], vcid: usize, apid: u16, errors: bool) {
        let Some(h) = parse_headers(f) else {
            self.header_errors += 1;
            return;
        };
        let hl = h.header_length as usize;
        let len = (f.len() - hl).min(h.data_bits.div_ceil(8).min(usize::MAX as u64) as usize);
        let body = &f[hl..hl + len];
        let fname = parse_name(&h.annotation);
        let blank = |name: String, kind: &'static str| Product {
            id: 0,
            name,
            kind,
            vcid,
            apid,
            w: 0,
            h: 0,
            pix: Vec::new(),
            row_done: Vec::new(),
            rows_done: 0,
            segs_done: 1,
            segs_total: 1,
            data: body.to_vec(),
            text: String::new(),
            note: String::new(),
            bytes: f.len() as u64,
            complete: true,
            errors,
            dirty: true,
            group: String::new(),
        };
        if h.has_key && h.key != 0 {
            self.encrypted += 1;
            let mut p = blank(
                if h.annotation.is_empty() {
                    "encrypted file".into()
                } else {
                    h.annotation.clone()
                },
                "Encrypted",
            );
            p.errors = true;
            p.note = format!(
                "Encrypted file (key {}): kept as it came, it can not be decoded here.",
                h.key
            );
            let id = self.add_product(p);
            self.report(id);
            return;
        }
        if h.file_type == 0 && h.has_image {
            self.image_segment(&h, fname.as_ref(), body, vcid, apid, f.len(), errors);
            return;
        }
        let pr = printable(body);
        let mut p = blank(
            if h.annotation.is_empty() {
                "file".into()
            } else {
                h.annotation.clone()
            },
            if pr { "Text" } else { "Other" },
        );
        if pr {
            p.text = String::from_utf8_lossy(body).into_owned();
        }
        let id = self.add_product(p);
        self.report(id);
    }

    fn seg_line0(h: &Fy4Headers, seg_h: i32, total_h: i32) -> i32 {
        if h.seg_line > 0 && h.seg_line + seg_h <= total_h + 1 {
            h.seg_line
        } else if h.seg_pos >= 1 {
            (h.seg_pos - 1) * seg_h
        } else {
            ((h.seg_no - 1) * seg_h).max(0)
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn image_segment(
        &mut self,
        h: &Fy4Headers,
        fname: Option<&Fy4Name>,
        body: &[u8],
        vcid: usize,
        apid: u16,
        bytes: usize,
        errors: bool,
    ) {
        self.image_segments += 1;
        let mut im = crate::j2k::decode(body);
        if im.is_none()
            && crate::j2k::find_codestream(body).is_none()
            && h.bpp == 8
            && h.columns > 0
            && h.lines > 0
            && body.len() >= (h.columns * h.lines) as usize
        {
            let n = (h.columns * h.lines) as usize;
            im = Some(crate::j2k::Picture {
                width: h.columns as usize,
                height: h.lines as usize,
                precision: 8,
                pix: body[..n].iter().map(|&v| v as u16).collect(),
            });
        }
        let segs = h.total_seg.max(1);
        let group = format!(
            "{}#{}#{}",
            fname.map_or(format!("{}/{}", h.sat_name, h.inst_name), |f| f
                .group
                .clone()),
            h.channel,
            segs
        );
        let (seg_w, seg_h) = match &im {
            Some(p) => (p.width as i32, p.height as i32),
            None => (h.columns, h.lines),
        };
        // the picture this segment belongs to (a segment that is already in starts the next picture)
        let existing = self.products.iter().position(|p| {
            p.group == group && !p.complete && p.w as i32 == seg_w && {
                let y0 = Self::seg_line0(h, seg_h, p.h as i32);
                !(y0 >= 0 && (y0 as usize) < p.h && p.row_done[y0 as usize])
            }
        });
        let idx = match existing {
            Some(i) => i,
            None => {
                let t = fname.map(|f| f.start_sec).or_else(|| header_time(h));
                let region = fname.and_then(|f| region_name(&f.region));
                let name = format!(
                    "{} {} C{:02}{}{}",
                    if h.sat_name.is_empty() {
                        "FY-4"
                    } else {
                        &h.sat_name
                    },
                    if h.inst_name.is_empty() {
                        "AGRI"
                    } else {
                        &h.inst_name
                    },
                    h.channel,
                    region.map_or(String::new(), |r| format!(" {r}")),
                    t.map_or(String::new(), |t| format!(" {}", utc_text(t)))
                );
                let kind = match fname.map(|f| f.region.as_str()) {
                    Some("DISK") => "Full disk",
                    Some("REGC") | Some("REGE") => "Region",
                    _ => "Image",
                };
                let (w, hh) = (
                    seg_w.max(0) as usize,
                    (seg_h.max(0) as usize) * segs as usize,
                );
                let ok = w > 0 && hh > 0 && w * hh <= 64_000_000;
                let p = Product {
                    id: 0,
                    name,
                    kind,
                    vcid,
                    apid,
                    w: if ok { w } else { 0 },
                    h: if ok { hh } else { 0 },
                    pix: if ok { vec![0; w * hh] } else { Vec::new() },
                    row_done: if ok { vec![false; hh] } else { Vec::new() },
                    rows_done: 0,
                    segs_done: 0,
                    segs_total: segs,
                    data: Vec::new(),
                    text: String::new(),
                    note: String::new(),
                    bytes: 0,
                    complete: false,
                    errors: false,
                    dirty: true,
                    group: group.clone(),
                };
                self.add_product(p);
                0
            }
        };
        let p = &mut self.products[idx];
        p.bytes += bytes as u64;
        p.segs_done += 1;
        p.errors |= errors;
        p.dirty = true;
        match &im {
            None => {
                p.errors = true;
                p.note = format!("a picture segment could not be decoded ({})", h.annotation);
            }
            Some(im) if p.w > 0 => {
                let y0 = Self::seg_line0(h, seg_h, p.h as i32).max(0) as usize;
                let shift = im.precision.saturating_sub(8);
                for r in 0..im.height {
                    let y = y0 + r;
                    if y >= p.h {
                        break;
                    }
                    for x in 0..p.w.min(im.width) {
                        p.pix[y * p.w + x] = (im.pix[r * im.width + x] >> shift).min(255) as u8;
                    }
                    if !p.row_done[y] {
                        p.row_done[y] = true;
                        p.rows_done += 1;
                    }
                }
            }
            Some(_) => {}
        }
        if p.segs_done >= p.segs_total {
            p.complete = true;
            self.images_done += 1;
            let id = p.id;
            self.report(id);
        }
    }

    fn report(&mut self, id: u64) {
        let Some(p) = self.products.iter().find(|p| p.id == id) else {
            return;
        };
        let mut d = Decode::new(self.link.id(), format!("{}: {}", p.kind, p.name))
            .field("link", self.link.name())
            .field("kind", p.kind)
            .field("name", &p.name)
            .field("vcid", p.vcid)
            .field("apid", p.apid)
            .field("bytes", p.bytes)
            .field("errors", p.errors);
        if p.w > 0 {
            d = d
                .field("size", format!("{} x {}", p.w, p.h))
                .field("segments", p.segs_done);
        }
        if !p.note.is_empty() {
            d = d.field("note", &p.note);
        }
        if !p.text.is_empty() {
            let t: String = p.text.chars().take(300).collect();
            d = d.field("text", t.trim());
            self.texts.push(TextOut {
                channel: self.link.id().0.into(),
                text: format!("--- {}\n{}\n", p.name, p.text.trim_end()),
            });
        }
        self.pending.push(d);
    }

    fn publish(&mut self, out: &mut RxOutput, all: bool) {
        out.decodes.append(&mut self.pending);
        out.text.append(&mut self.texts);
        let id = self.link.id();
        for p in self.products.iter_mut() {
            if p.w == 0 || !(p.dirty || all) {
                continue;
            }
            p.dirty = false;
            let step = p.w.max(p.h).div_ceil(MAX_SIDE).max(1);
            let (w, h) = (p.w.div_ceil(step), p.h.div_ceil(step));
            let mut rgba = Vec::with_capacity(w * h * 4);
            for y in 0..h {
                for x in 0..w {
                    let v = p.pix[y * step * p.w + x * step];
                    rgba.extend_from_slice(&[v, v, v, 255]);
                }
            }
            out.images.push(ImageOut {
                key: format!("{}_{}", id.0, p.id),
                title: format!("{}: {}", p.kind, p.name),
                width: w as u32,
                height: h as u32,
                rgba,
                partial: !p.complete,
            });
        }
        let st = self.dem.status();
        let mut rows = vec![
            vec!["link".into(), self.link.name().into()],
            vec!["state".into(), st.state.into()],
            vec!["MODCOD".into(), st.modcod.clone()],
            vec![
                "symbol rate".into(),
                format!("{:.1} ksym/s", st.symbol_rate / 1e3),
            ],
            vec![
                "LDPC frames".into(),
                format!("{} ok, {} bad", st.frames_ok, st.frames_bad),
            ],
            vec![
                "TS packets".into(),
                format!(
                    "{} ({} errors)",
                    self.chain.ts.packets, self.chain.ts.ts_errors
                ),
            ],
            vec!["CADUs".into(), self.chain.ts.cadus.to_string()],
            vec![
                "VCDUs".into(),
                format!(
                    "{} ({} fill, {} gaps)",
                    self.chain.asmb.vcdus, self.chain.asmb.fill_vcdus, self.chain.asmb.vcdu_gaps
                ),
            ],
            vec![
                "files".into(),
                format!(
                    "{} ({} with errors, {} encrypted)",
                    self.chain.asmb.files_done, self.chain.asmb.file_errors, self.encrypted
                ),
            ],
            vec![
                "picture segments".into(),
                format!(
                    "{} ({} pictures done)",
                    self.image_segments, self.images_done
                ),
            ],
        ];
        let pids: Vec<String> = self
            .chain
            .ts
            .pid_list()
            .iter()
            .take(6)
            .map(|(p, n)| format!("{p}: {n}"))
            .collect();
        rows.push(vec!["PIDs".into(), pids.join(", ")]);
        out.tables.push(TableOut {
            key: format!("{}_link", id.0),
            title: format!("{} link", self.link.name()),
            columns: vec!["item".into(), "value".into()],
            rows,
        });
    }

    fn hint(&self) -> &'static str {
        let st = self.dem.status();
        if self.rate < 1.4 * self.link.symbol_rate() {
            return "the sample rate is too low for this link";
        }
        if st.state == "searching" {
            return "no carrier yet: point a dish (about 1 m or more) at the satellite, check the LNA / filter power and the 1.7 GHz band";
        }
        if st.frames_ok == 0 {
            return "carrier found but no DVB-S2 frames: wrong symbol rate for this link, or the signal is too weak";
        }
        if self.chain.ts.cadus == 0 {
            return "DVB-S2 frames decode, but no LRIT / HRIT data units are in the transport stream";
        }
        if self.products.is_empty() {
            return "data units arrive; waiting for the first complete file";
        }
        ""
    }

    pub fn flush(&mut self, out: &mut RxOutput) {
        self.dem.flush(&mut self.chain);
        self.files();
        self.publish(out, true);
    }
}

impl Receiver for Fy4Receiver {
    fn mode(&self) -> ModeId {
        self.link.id()
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for chunk in iq.chunks(16384) {
            self.dem.process(chunk, &mut self.chain);
            self.files();
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + (0.5 * self.rate) as u64;
                self.publish(out, false);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let st = self.dem.status();
        let mut text = format!(
            "{}: {} {}, {} LDPC frames ({} bad), {} CADUs, {} products, carrier {:+.0} Hz",
            self.link.name(),
            st.state,
            st.modcod,
            st.frames_ok,
            st.frames_bad,
            self.chain.ts.cadus,
            self.products.len(),
            st.carrier_hz
        );
        let h = self.hint();
        if !h.is_empty() {
            text.push_str("; ");
            text.push_str(h);
        }
        RxStatus {
            locked: st.locked && self.chain.ts.cadus > 0,
            level_db: 0.0,
            snr_db: st.snr_db,
            text,
            decodes: self.chain.asmb.files_done,
        }
    }
    fn reset(&mut self) {
        self.setup_demod();
        self.chain.asmb.reset();
        self.chain.ts = TsCadus::default();
    }
    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        if self.link != Link::Fy4aHrit {
            v.push(Param::choice(
                "satellite",
                "Satellite",
                if self.link == Link::Fy4bLrit {
                    "FY-4B"
                } else {
                    "FY-4A"
                },
                &["FY-4A", "FY-4B"],
            ));
        }
        v.push(Param::float(
            "symbol_rate",
            "Symbol rate override (Hz, 0 = the link's)",
            self.sym_override.unwrap_or(0.0),
            0.0,
            5e6,
        ));
        v.push(Param::bool("clear", "Clear products", false));
        v
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "satellite" if self.link != Link::Fy4aHrit => {
                let l = match value {
                    "FY-4A" => Link::Fy4aLrit,
                    "FY-4B" => Link::Fy4bLrit,
                    _ => return Err(Error::Format(format!("\"{value}\": FY-4A or FY-4B"))),
                };
                if l != self.link {
                    self.link = l;
                    self.reset();
                }
                Ok(())
            }
            "symbol_rate" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !v.is_finite() || !(0.0..=5e6).contains(&v) {
                    return Err(Error::Format(format!("\"{value}\": not in 0 ..= 5e6")));
                }
                self.sym_override = (v > 1000.0).then_some(v);
                self.reset();
                Ok(())
            }
            "clear" => {
                if crate::parse_bool(value)? {
                    self.products.clear();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

// ------------------------------------------------------------------------------- test signal

pub const TEST_W: usize = 96;
pub const TEST_H: usize = 48;
pub const TEST_SEGS: usize = 2;
pub const TEST_TEXT: &str = "OnAir FY-4 test signal\r\nThis is a synthetic FengYun-4 LRIT message made by OnAir; nothing is transmitted.\r\n";

/// The 12 bit test picture of channel `ch` (TEST_W x TEST_H * TEST_SEGS).
pub fn test_picture(ch: usize) -> Vec<u16> {
    let (w, h) = (TEST_W, TEST_H * TEST_SEGS);
    let mut p = vec![0u16; w * h];
    for y in 0..h {
        for x in 0..w {
            let dx = (x as f64 - w as f64 / 2.0) / (h as f64 / 2.0 - 1.0);
            let dy = (y as f64 - h as f64 / 2.0) / (h as f64 / 2.0 - 1.0);
            let r = (dx * dx + dy * dy).sqrt();
            let mut v = if r > 1.0 {
                0.03
            } else {
                0.2 + 0.6
                    * (1.0 - r * r).sqrt()
                    * (1.0 + 0.15 * (x as f64 * 0.3 + ch as f64).sin() * (y as f64 * 0.2).cos())
            };
            if ch > 2 && y > 40 && y < 56 && x > 30 && x < 70 {
                v = 0.98;
            }
            let noise = ((x * 7 + y * 13 + ch * 31) % 5) as i32 - 2;
            p[y * w + x] = ((v * 4095.0) as i32 + noise).clamp(0, 4095) as u16;
        }
    }
    p
}

pub struct Fy4TestFile {
    pub vcid: usize,
    pub apid: u16,
    pub h: Fy4Headers,
    pub chunks: Vec<Vec<u8>>,
    pub file: Vec<u8>,
}

pub fn test_image_headers(round: usize, ch: usize, seg: usize, sat: &str) -> Fy4Headers {
    let minute = round % 60;
    let tag = format!("FY4{}-", sat.chars().nth(4).unwrap_or('A'));
    Fy4Headers {
        file_type: 0,
        has_image: true,
        sat_name: sat.into(),
        inst_name: "AGRI".into(),
        bpp: 12,
        columns: TEST_W as i32,
        lines: TEST_H as i32,
        compression: 2,
        channel: ch as i32,
        total_seg: TEST_SEGS as i32,
        seg_no: seg as i32 + 1,
        seg_pos: seg as i32 + 1,
        seg_line: (seg * TEST_H) as i32,
        algo: 1,
        lossless: 1,
        has_nav: true,
        projection: "GEOS(104.7)".into(),
        cfac: 40932548.0,
        lfac: 40932548.0,
        coff: 1374.5,
        loff: 1374.5,
        annotation: format!(
            "{tag}_AGRI--_N_DISK_1047E_L1-_FDI-_C{ch:03}_NOM_2026110112{minute:02}00_2026110112{minute:02}17_4000M_V0001.HDF"
        ),
        has_time: true,
        days: 25141,
        ms_of_day: 43_200_000 + minute as u32 * 60_000,
        ..Default::default()
    }
}

/// The test files of one round: channels 2 and 12 in two JPEG 2000 segments each, and a text.
pub fn test_files(round: usize, sat: &str) -> Vec<Fy4TestFile> {
    static CACHE: std::sync::OnceLock<Vec<Vec<u8>>> = std::sync::OnceLock::new();
    let cache = CACHE.get_or_init(|| {
        let mut v = Vec::new();
        for ch in [2usize, 12] {
            let pic = test_picture(ch);
            for s in 0..TEST_SEGS {
                v.push(crate::j2k::encode_lossless(
                    &pic[s * TEST_W * TEST_H..(s + 1) * TEST_W * TEST_H],
                    TEST_W,
                    TEST_H,
                    12,
                    2,
                ));
            }
        }
        v
    });
    let mut v = Vec::new();
    for (ci, ch) in [2usize, 12].into_iter().enumerate() {
        for s in 0..TEST_SEGS {
            let mut h = test_image_headers(round, ch, s, sat);
            // a few bytes of other data in front of the code stream, as the real files have
            let mut body = vec![0u8; 6];
            body.extend_from_slice(&cache[ci * TEST_SEGS + s]);
            h.data_bits = body.len() as u64 * 8;
            let mut file = build_headers(&h);
            file.extend_from_slice(&body);
            v.push(Fy4TestFile {
                vcid: 1,
                apid: 0x101 + ch as u16,
                h,
                chunks: body.chunks(900).map(|c| c.to_vec()).collect(),
                file,
            });
        }
    }
    let t = TEST_TEXT.as_bytes();
    let h = Fy4Headers {
        file_type: 2,
        annotation: "FY4_MESSAGE.TXT".into(),
        has_time: true,
        days: 25141,
        ms_of_day: 43_200_000,
        data_bits: t.len() as u64 * 8,
        ..Default::default()
    };
    let mut file = build_headers(&h);
    file.extend_from_slice(t);
    v.push(Fy4TestFile {
        vcid: 2,
        apid: 0x200,
        h,
        chunks: vec![t.to_vec()],
        file,
    });
    v
}

pub fn file_out(f: &Fy4TestFile, counter: u16) -> FileOut {
    let mut first = counter.to_be_bytes().to_vec();
    first.extend_from_slice(&(f.file.len() as u64 * 8).to_be_bytes());
    first.extend_from_slice(&build_headers(&f.h));
    let mut chunks = vec![first];
    chunks.extend(f.chunks.iter().cloned());
    FileOut {
        apid: f.apid,
        chunks,
    }
}

/// The transport stream of the test signal.
struct TsSource {
    mux: Mux,
    sat: &'static str,
    counter: u16,
    round: usize,
    fill: usize,
    fill_left: usize,
    cc: u8,
    q: Vec<u8>,
    qpos: usize,
}

impl TsSource {
    fn add_round(&mut self) {
        for f in test_files(self.round, self.sat) {
            let fo = file_out(&f, self.counter);
            self.counter = self.counter.wrapping_add(1);
            self.mux.add_file(f.vcid, &fo);
        }
        self.round += 1;
    }
    fn next_cadu(&mut self) {
        let v = match self.mux.next() {
            Some(v) => v,
            None if self.fill_left > 0 => {
                self.fill_left -= 1;
                self.mux.fill()
            }
            None => {
                self.add_round();
                self.fill_left = self.fill;
                self.mux.next().unwrap_or_else(|| self.mux.fill())
            }
        };
        let mut cadu = ASM.to_be_bytes().to_vec();
        cadu.extend_from_slice(&v);
        self.q.clear();
        self.qpos = 0;
        cadu_to_ts(&cadu, PID, &mut self.cc, &mut self.q);
    }
    fn packet(&mut self) -> [u8; 188] {
        if self.qpos >= self.q.len() {
            self.next_cadu();
        }
        let mut p = [0u8; 188];
        p.copy_from_slice(&self.q[self.qpos..self.qpos + 188]);
        self.qpos += 188;
        p
    }
}

/// The FY-4 test signal: DVB-S2 QPSK (normal frames, no pilots, roll-off 0.25) of the link.
pub struct Fy4Gen {
    id: ModeId,
    sig: Signal,
}

impl Fy4Gen {
    pub fn new(
        link: Link,
        rate: f64,
        snr_db: f64,
        cfo_hz: f64,
        ppm: f64,
        seed: u64,
        fill: usize,
    ) -> Self {
        let mut src = TsSource {
            mux: Mux::new(SCID, ZONE),
            sat: if link == Link::Fy4bLrit {
                "FY-4B"
            } else {
                "FY-4A"
            },
            counter: 0,
            round: 0,
            fill,
            fill_left: fill,
            cc: 0,
            q: Vec::new(),
            qpos: 0,
        };
        src.add_round();
        let mut tx = S2Tx::new(
            S2TxConfig {
                step: Step {
                    modulation: 0,
                    rate: link.code_rate(),
                    short: false,
                    pilots: false,
                },
                roll_off: 0.25,
                ..Default::default()
            },
            Some(Box::new(move || src.packet())),
            None,
        );
        let sig = Signal::new(
            SignalConfig {
                sample_rate: rate,
                symbol_rate: link.symbol_rate(),
                roll_off: 0.25,
                esn0_db: if snr_db >= 99.0 { 200.0 } else { snr_db },
                cfo_hz,
                clock_ppm: ppm,
                seed,
                ..Default::default()
            },
            Box::new(move |s| tx.generate(s)),
        );
        Fy4Gen { id: link.id(), sig }
    }
}

impl Generator for Fy4Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}

pub fn lrit_gen() -> Box<dyn Generator> {
    Box::new(Fy4Gen::new(
        Link::Fy4aLrit,
        LRIT_RATE,
        10.0,
        0.0,
        0.0,
        1,
        40,
    ))
}
pub fn hrit_gen() -> Box<dyn Generator> {
    Box::new(Fy4Gen::new(
        Link::Fy4aHrit,
        HRIT_RATE,
        12.0,
        0.0,
        0.0,
        1,
        40,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn headers_and_names() {
        let mut h = test_image_headers(3, 12, 1, "FY-4A");
        h.has_key = true;
        h.key = 0;
        h.data_bits = 800;
        let b = build_headers(&h);
        let mut p = parse_headers(&b).unwrap();
        assert_eq!(p.header_length as usize, b.len());
        p.header_length = 0;
        assert_eq!(p, h);
        let n = parse_name(&h.annotation).unwrap();
        assert_eq!(
            (n.sat.as_str(), n.region.as_str(), n.channel.as_str()),
            ("FY-4A", "DISK", "C012")
        );
        assert_eq!(utc_text(n.start_sec), "2026-11-01 12:03Z");
        assert_eq!(utc_text(header_time(&h).unwrap()), "2026-11-01 12:03Z");
        assert!(parse_name("FY4A_x").is_none());
        assert!(parse_headers(&b[..10]).is_none());
    }

    #[test]
    fn ts_round_trip() {
        let mut cadu = ASM.to_be_bytes().to_vec();
        cadu.extend((0..1020).map(|i| i as u8));
        let mut ts = Vec::new();
        let mut cc = 0;
        for _ in 0..3 {
            cadu_to_ts(&cadu, PID, &mut cc, &mut ts);
        }
        let mut x = TsCadus::default();
        let mut out = Vec::new();
        for p in ts.chunks(188) {
            x.push(p.try_into().unwrap(), &mut out);
        }
        // the last one waits for the next start
        assert_eq!(out.len(), 2);
        assert!(out.iter().all(|c| c == &cadu));
        assert_eq!(x.pid_list()[0].0, PID);
    }

    fn run(g: &mut Fy4Gen, rx: &mut Fy4Receiver, sec: f64, block: usize) -> RxOutput {
        let mut out = RxOutput::default();
        let mut buf = vec![Complex32::default(); block];
        let mut left = (sec * rx.rate) as usize;
        while left > 0 {
            let n = left.min(block);
            g.generate(&mut buf[..n]);
            rx.process(&buf[..n], &mut out);
            left -= n;
        }
        rx.flush(&mut out);
        out
    }

    fn check(rx: &Fy4Receiver, out: &RxOutput, sat: &str) {
        for ch in [2usize, 12] {
            let want = test_picture(ch);
            let p = rx
                .products()
                .find(|p| p.complete && p.name.contains(&format!("C{ch:02}")))
                .unwrap_or_else(|| panic!("no channel {ch} picture: {}", rx.status().text));
            assert_eq!((p.w, p.h), (TEST_W, TEST_H * TEST_SEGS));
            assert!(p.name.starts_with(sat), "{}", p.name);
            for i in 0..p.pix.len() {
                assert_eq!(p.pix[i], (want[i] >> 4) as u8, "C{ch} pixel {i}");
            }
        }
        assert!(
            out.text
                .iter()
                .any(|t| t.text.contains("synthetic FengYun-4"))
        );
        assert!(out.images.iter().any(|i| i.is_valid() && !i.partial));
    }

    #[test]
    fn fy4a_lrit() {
        let mut g = Fy4Gen::new(Link::Fy4aLrit, LRIT_RATE, 1.5, 2000.0, 20.0, 2, 2);
        let mut rx = Fy4Receiver::new(Link::Fy4aLrit);
        let out = run(&mut g, &mut rx, 9.0, 16384);
        check(&rx, &out, "FY-4A");
    }

    #[test]
    fn fy4b_lrit() {
        let mut g = Fy4Gen::new(Link::Fy4bLrit, LRIT_RATE, 8.0, -1500.0, -20.0, 3, 2);
        let mut rx = Fy4Receiver::new(Link::Fy4aLrit);
        rx.set_param("satellite", "FY-4B").unwrap();
        let out = run(&mut g, &mut rx, 6.0, 4096);
        check(&rx, &out, "FY-4B");
    }

    #[test]
    fn fy4a_hrit() {
        let mut g = Fy4Gen::new(Link::Fy4aHrit, HRIT_RATE, 7.0, 10_000.0, 30.0, 4, 2);
        let mut rx = Fy4Receiver::new(Link::Fy4aHrit);
        let out = run(&mut g, &mut rx, 1.5, 4096);
        check(&rx, &out, "FY-4A");
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for block in [1usize, 37, 4096] {
            let mut g = Fy4Gen::new(Link::Fy4aHrit, HRIT_RATE, 12.0, 0.0, 0.0, 5, 2);
            let mut rx = Fy4Receiver::new(Link::Fy4aHrit);
            let out = run(&mut g, &mut rx, 1.0, block);
            let mut s: Vec<String> = out.decodes.iter().map(|d| d.summary.clone()).collect();
            s.sort();
            assert!(s.len() >= 3, "{s:?} {}", rx.status().text);
            res.push(s);
        }
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }

    #[test]
    fn junk_does_not_panic() {
        let mut rx = Fy4Receiver::new(Link::Fy4aLrit);
        let mut out = RxOutput::default();
        let mut r = crate::util::Rng::new(3);
        let mut v: Vec<Complex32> = (0..200_000).map(|_| r.cgauss(1.0)).collect();
        v[7] = Complex32::new(f32::NAN, f32::INFINITY);
        rx.process(&v, &mut out);
        rx.process(&[], &mut out);
        rx.flush(&mut out);
        let _ = rx.status();
        // damaged files
        rx.file(
            &[0, 0, 16, 0, 0, 0, 0, 40, 0, 0, 0, 0, 0, 0, 1, 0],
            1,
            1,
            true,
        );
        rx.file(&[], 1, 1, true);
        let mut f = build_headers(&test_image_headers(0, 2, 0, "FY-4A"));
        f.extend_from_slice(&[0xFF, 0x4F, 0xFF, 0x51, 1, 2, 3]);
        rx.file(&f, 1, 1, false);
    }
}
