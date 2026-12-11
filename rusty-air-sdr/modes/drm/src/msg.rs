// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DRM signalling and message formats, the building side (FAC, SDC data entities, text message, AAC audio super frame) and the text message
//! reassembly. The parsing of FAC, SDC, text segments and the super frame is in `rusty_air_sdr_drm`.

use rusty_air_sdr_drm::bits::{crc8, crc16};
use rusty_air_sdr_drm::fac::FacInfo;
use rusty_air_sdr_drm::sdc::{SdcAudio, SdcMux, SdcTime};

/// CRC-8 of ES 201 980 annex D over bytes (G8, all ones at the start, complemented).
pub fn crc8_bytes(d: &[u8]) -> u8 {
    let mut r: u32 = 0xFF;
    for &b in d {
        for k in (0..8).rev() {
            let fb = ((r >> 7) & 1) ^ ((b >> k) & 1) as u32;
            r = (r << 1) & 0xFF;
            if fb != 0 {
                r ^= 0x1D;
            }
        }
    }
    (r ^ 0xFF) as u8
}

/// CRC-16 of the byte oriented layers (the DAB CRC-16).
pub fn crc16_bytes(d: &[u8]) -> u16 {
    rusty_air_sdr_dab::crc::crc16(d)
}

fn put(bits: &mut Vec<u8>, v: u32, n: u32) {
    for i in (0..n).rev() {
        bits.push(((v >> i) & 1) as u8);
    }
}

/// Bits of a FAC block with its CRC (72, mode E 116).
pub fn fac_build(f: &FacInfo) -> Vec<u8> {
    let mut b = Vec::with_capacity(116);
    put(&mut b, f.enhancement as u32, 1);
    put(&mut b, f.identity as u32, 2);
    put(&mut b, f.mode_e as u32, 1);
    put(&mut b, f.occupancy as u32, 3);
    put(&mut b, f.interleaver as u32, 1);
    put(&mut b, f.msc_mode as u32, 2);
    put(&mut b, f.sdc_mode as u32, 1);
    put(&mut b, f.num_services_code as u32, 4);
    put(&mut b, f.reconfig as u32, 3);
    put(&mut b, f.toggle as u32, 1);
    put(&mut b, 0, 1);
    let sets = if f.mode_e != 0 { 2 } else { 1 };
    for s in &f.svc[..sets] {
        put(&mut b, s.id, 24);
        put(&mut b, s.short_id as u32, 2);
        put(&mut b, s.audio_ca as u32, 1);
        put(&mut b, s.language as u32, 4);
        put(&mut b, s.data as u32, 1);
        put(&mut b, s.descriptor as u32, 5);
        put(&mut b, s.data_ca as u32, 1);
        put(&mut b, 0, 6);
    }
    let mut tmp = b.clone();
    if f.mode_e != 0 {
        tmp.extend_from_slice(&[0; 4]);
    }
    let c = crc8(&tmp);
    put(&mut b, c, 8);
    b
}

/// Append an SDC entity: header (length, version, type, the first nibble of the body), then the rest of the body.
pub fn sdc_put_entity(field: &mut Vec<u8>, typ: u8, version: u8, body: &[u8]) {
    let len = body.len().saturating_sub(1).min(127) as u8;
    field.push((len << 1) | (version & 1));
    field.push(((typ & 15) << 4) | body.first().map(|b| b >> 4).unwrap_or(0));
    field.extend_from_slice(body.get(1..).unwrap_or(&[]));
}

pub fn sdc_entity_mux(m: &SdcMux) -> Vec<u8> {
    let mut b = vec![((((m.prot_a & 3) << 2) | (m.prot_b & 3)) << 4) as u8];
    for s in &m.stream[..m.n_streams.clamp(0, 4) as usize] {
        b.push((s.len_a >> 4) as u8);
        b.push((((s.len_a & 15) << 4) | ((s.len_b >> 8) & 15)) as u8);
        b.push(s.len_b as u8);
    }
    b
}

pub fn sdc_entity_audio(a: &SdcAudio) -> Vec<u8> {
    let mut b = vec![
        ((((a.short_id & 3) << 2) | (a.stream_id & 3)) << 4) as u8,
        (((a.coding & 3) << 6) | ((a.sbr & 1) << 5) | ((a.mode & 3) << 3) | (a.rate_code & 7))
            as u8,
        ((a.text << 7) | (a.enhancement << 6) | (((a.mps & 7) as u8) << 3)),
    ];
    b.extend_from_slice(&a.config[..(a.n_config as usize).min(a.config.len())]);
    b
}

/// Application information (type 5), packet mode.
pub fn sdc_entity_app_packet(
    short_id: u8,
    stream_id: u8,
    data_unit: bool,
    packet_id: u8,
    packet_len: u8,
    domain: u8,
    app_data: &[u8],
) -> Vec<u8> {
    let mut b = vec![
        (((short_id & 3) << 2) | (stream_id & 3)) << 4,
        0x80 | ((data_unit as u8) << 6) | ((packet_id & 3) << 4) | (domain & 7),
        packet_len,
    ];
    b.extend_from_slice(app_data);
    b
}

pub fn sdc_entity_label(short_id: u8, text: &str) -> Vec<u8> {
    let mut b = vec![(short_id & 3) << 6];
    b.extend(text.bytes().take(64));
    b
}

pub fn sdc_entity_lang(short_id: u8, lang: &str, country: &str) -> Vec<u8> {
    let mut b = vec![(short_id & 3) << 6];
    let l = lang.as_bytes();
    let c = country.as_bytes();
    b.extend((0..3).map(|i| l.get(i).copied().unwrap_or(b'-')));
    b.extend((0..2).map(|i| c.get(i).copied().unwrap_or(b'-')));
    b
}

pub fn sdc_entity_time(t: &SdcTime) -> Vec<u8> {
    let mut bits = Vec::new();
    put(&mut bits, t.mjd as u32, 17);
    put(&mut bits, t.hour as u32, 5);
    put(&mut bits, t.minute as u32, 6);
    if t.has_offset != 0 {
        put(&mut bits, 0, 2);
        put(&mut bits, (t.offset_half_hours < 0) as u32, 1);
        put(&mut bits, t.offset_half_hours.unsigned_abs(), 5);
    }
    let mut b = vec![0u8; 1 + (bits.len() - 4) / 8];
    b[0] = (bits[0] << 7) | (bits[1] << 6) | (bits[2] << 5) | (bits[3] << 4);
    for i in 4..bits.len() {
        b[1 + (i - 4) / 8] |= bits[i] << (7 - (i - 4) % 8);
    }
    b
}

/// The bits of an SDC block: AFS index (4), the data field padded to `field_bytes`, CRC-16 (over 4 zero bits, the index and the field).
pub fn sdc_build_bits(afs: u8, field: &[u8], field_bytes: usize) -> Vec<u8> {
    let mut bits = Vec::new();
    put(&mut bits, afs as u32, 4);
    for i in 0..field_bytes {
        put(&mut bits, field.get(i).copied().unwrap_or(0) as u32, 8);
    }
    let mut crc_in = vec![0u8; 4];
    crc_in.extend_from_slice(&bits);
    let c = crc16(&crc_in);
    put(&mut bits, c, 16);
    bits
}

/// The text message transmitter (clause 6.5): segments of up to 16 bytes, each after a 4 byte 0xFF marker, sent 4 bytes per logical frame.
#[derive(Default)]
pub struct TextEncoder {
    stream: Vec<u8>,
    pos: usize,
    toggle: bool,
}

impl TextEncoder {
    pub fn set(&mut self, message: &str) {
        self.stream.clear();
        self.pos = 0;
        if message.is_empty() {
            return;
        }
        self.toggle = !self.toggle;
        let m = message.as_bytes();
        let nseg = m.len().div_ceil(16).min(8);
        for s in 0..nseg {
            let body = &m[s * 16..(s * 16 + 16).min(m.len())];
            let (first, last) = (s == 0, s == nseg - 1);
            let mut seg = vec![
                (if self.toggle { 0x80 } else { 0 })
                    | (if first { 0x40 } else { 0 })
                    | (if last { 0x20 } else { 0 })
                    | (body.len() as u8 - 1),
                if first { 0xF0 } else { ((s & 7) << 4) as u8 },
            ];
            seg.extend_from_slice(body);
            let c = crc16_bytes(&seg);
            seg.extend_from_slice(&c.to_be_bytes());
            while seg.len() % 4 != 0 {
                seg.push(0);
            }
            self.stream.extend_from_slice(&[0xFF; 4]);
            self.stream.extend_from_slice(&seg);
        }
    }

    pub fn next_unit(&mut self) -> [u8; 4] {
        if self.stream.len() < 4 {
            return [0; 4];
        }
        let f = [
            self.stream[self.pos],
            self.stream[self.pos + 1],
            self.stream[self.pos + 2],
            self.stream[self.pos + 3],
        ];
        self.pos += 4;
        if self.pos >= self.stream.len() {
            self.pos = 0;
        }
        f
    }
}

/// The text message receiver: 4 byte units in, the whole message out when all its segments have come.
#[derive(Default)]
pub struct TextDecoder {
    seg: Vec<u8>,
    need: i32,
    have_toggle: bool,
    toggle: bool,
    parts: [Vec<u8>; 8],
    got: u8,
    last: i32,
    text: String,
    pub ok: u64,
    pub bad: u64,
}

/// The text message is UTF-8 with control codes 0x0A (line feed), 0x0B (end of headline), 0x1F (hyphenation point): the line breaks are kept, the
/// other control codes dropped, bytes that are not UTF-8 replaced.
pub fn clean_text(b: &[u8]) -> String {
    let s = String::from_utf8_lossy(b);
    let mut out = String::new();
    for c in s.chars() {
        if c == '\n' || c == '\u{0b}' {
            if !out.is_empty() && !out.ends_with('\n') {
                out.push('\n');
            }
        } else if !c.is_control() {
            out.push(c);
        }
    }
    while out.ends_with('\n') {
        out.pop();
    }
    out
}

impl TextDecoder {
    pub fn new() -> Self {
        TextDecoder {
            need: -1,
            last: -1,
            ..Default::default()
        }
    }

    pub fn text(&self) -> &str {
        &self.text
    }

    /// One 4 byte unit; true when the message changed.
    pub fn feed(&mut self, four: &[u8]) -> bool {
        if four.len() < 4 {
            return false;
        }
        if four[..4] == [0xFF; 4] {
            self.seg.clear();
            self.need = -1;
            return false;
        }
        if self.need == 0 {
            return false;
        }
        self.seg.extend_from_slice(&four[..4]);
        if self.need < 0 && self.seg.len() >= 2 {
            self.need = rusty_air_sdr_drm::text::segment_need(self.seg[0]);
        }
        let mut changed = false;
        if self.need > 0 && self.seg.len() as i32 >= self.need {
            changed = self.finish();
            self.need = 0;
            self.seg.clear();
        } else if self.seg.len() > 40 {
            self.need = 0;
            self.seg.clear();
            self.bad += 1;
        }
        changed
    }

    fn finish(&mut self) -> bool {
        let s = rusty_air_sdr_drm::text::segment_parse(&self.seg, self.need);
        if s.crc_ok == 0 {
            self.bad += 1;
            return false;
        }
        self.ok += 1;
        if s.command != 0 {
            if s.cmd == 1 && !self.text.is_empty() {
                self.text.clear();
                return true;
            }
            return false;
        }
        if !self.have_toggle || (s.toggle != 0) != self.toggle {
            self.have_toggle = true;
            self.toggle = s.toggle != 0;
            self.got = 0;
            self.last = -1;
            for p in &mut self.parts {
                p.clear();
            }
        }
        let n = s.segnum as usize & 7;
        self.parts[n] = self.seg[2..2 + s.n as usize].to_vec();
        self.got |= 1 << n;
        if s.last != 0 {
            self.last = n as i32;
        }
        if self.last >= 0 {
            let mask = ((1u32 << (self.last + 1)) - 1) as u8;
            if self.got & mask == mask {
                let all: Vec<u8> = self.parts[..=self.last as usize].concat();
                let t = clean_text(&all);
                if t != self.text {
                    self.text = t;
                    return true;
                }
            }
        }
        false
    }
}

/// Build an AAC audio super frame of `len` bytes (clause 5.4): frame border header, the higher protected bytes and CRC of every frame, then the rest.
pub fn aac_super_frame_build(
    frames: &[Vec<u8>],
    crc: &[u8],
    hp: usize,
    len: usize,
) -> Option<Vec<u8>> {
    let n = frames.len();
    if n == 0 {
        return None;
    }
    let hdr = rusty_air_sdr_drm::aac::header_bytes(n as i32) as usize;
    let total: usize = frames.iter().map(|f| f.len()).sum();
    if frames.iter().any(|f| f.len() < hp) || hdr + n + total > len {
        return None;
    }
    let mut lf = vec![0u8; len];
    let mut bits = Vec::new();
    let mut acc = 0usize;
    for f in &frames[..n - 1] {
        acc += f.len();
        put(&mut bits, acc as u32 & 0xFFF, 12);
    }
    if n == 10 {
        put(&mut bits, 0, 4);
    }
    for (i, b) in bits.iter().enumerate() {
        lf[i / 8] |= b << (7 - i % 8);
    }
    let (mut hp_pos, mut lp_pos) = (hdr, hdr + n * (hp + 1));
    for (i, f) in frames.iter().enumerate() {
        lf[hp_pos..hp_pos + hp].copy_from_slice(&f[..hp]);
        hp_pos += hp;
        lf[hp_pos] = crc.get(i).copied().unwrap_or(0);
        hp_pos += 1;
        lf[lp_pos..lp_pos + f.len() - hp].copy_from_slice(&f[hp..]);
        lp_pos += f.len() - hp;
    }
    Some(lf)
}
