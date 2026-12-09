// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Formats from SatDump's goes_support and gk2a_support plugins (GPL-3.0, Copyright Aang23 and contributors).

use super::*;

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

    pub(super) fn packet(&mut self, pol: usize, p: &Packet, id: ModeId) {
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

    pub(super) fn finish(&mut self, apid: u16, w: Wip, id: ModeId) {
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

    pub(super) fn images(&mut self, out: &mut RxOutput) {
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

    pub(super) fn finish(&mut self, key: (u8, u16)) {
        if let Some(f) = self.wip.remove(&key)
            && f.len() >= 10
        {
            self.files += 1;
            self.done.push((f[10..].to_vec(), key.0, key.1));
        }
    }

    pub(super) fn packet(&mut self, vc: u8, p: &Packet) {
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

impl DemodSink for Sink {
    fn bbframe(&mut self, f: &BbFrame) {
        self.frames += 1;
        self.cadu.push(f.data_field(), &mut self.out);
    }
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

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    pub(super) fn take_budget(&mut self) -> bool {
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
