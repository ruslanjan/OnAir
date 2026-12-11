// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FengYun-4 LRIT (FY-4A: DVB-S2 QPSK 2/5 at 90 ksym/s; FY-4B: QPSK 8/9 at 120 ksym/s) and FY-4A
// HRIT-II/III (QPSK 5/6 at 1 Msym/s): port of the FY-4 parts of core/src/fygeo (fygeo_proto.cpp,
// fygeo_rx.cpp, fygeo_gen.cpp; the layouts follow SatDump, GPL-3.0, see THIRD_PARTY.md).

use super::*;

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
    /// The DVB-S2 code rate index (rusty-air-sdr-mode-dvbs: 2 = 2/5, 9 = 8/9, 8 = 5/6).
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

pub(super) fn be16(p: &[u8]) -> u32 {
    (p[0] as u32) << 8 | p[1] as u32
}

pub(super) fn be32(p: &[u8]) -> u32 {
    be16(p) << 16 | be16(&p[2..])
}

pub(super) fn text(p: &[u8]) -> String {
    String::from_utf8_lossy(p)
        .trim_end_matches(['\0', ' '])
        .to_string()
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
pub(super) fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// "YYYY-MM-DD HH:MMZ" of unix seconds.
pub(super) fn utc_text(t: f64) -> String {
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

pub(super) fn printable(d: &[u8]) -> bool {
    !d.is_empty()
        && d.iter()
            .filter(|&&c| c < 9 || (c > 13 && c < 32) || c > 126)
            .count()
            * 20
            < d.len()
}

pub(super) fn region_name(r: &str) -> Option<&'static str> {
    match r {
        "DISK" => Some("full disk"),
        "REGC" => Some("China"),
        "REGE" => Some("East Asia"),
        _ => None,
    }
}

impl DemodSink for Chain {
    fn ts_packet(&mut self, p: &[u8; 188]) {
        self.ts.push(p, &mut self.cadus);
        for c in std::mem::take(&mut self.cadus) {
            self.asmb.push(&c[4..]);
        }
    }
}
