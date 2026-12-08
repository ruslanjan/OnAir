// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CEA-608 and CEA-708 closed captions from the cc_data triplets of the video user data (ATSC A/53): port of
//! `CaptionDecoder` (`core/src/tv/cc_decode.cpp`). CEA-608 channel CC1 (pop-on, roll-up, paint-on) and CEA-708
//! service 1 as a text stream. Also the extraction of cc_data from the video elementary stream (H.264 / HEVC SEI
//! "GA94" user data, MPEG-2 picture user data), which the C++ got from FFmpeg.

/// One caption with its time span (seconds of the presentation clock).
#[derive(Clone, Debug, PartialEq)]
pub struct Cue {
    pub start: f64,
    pub end: f64,
    /// Lines separated by '\n'.
    pub text: String,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Mode {
    Pop,
    Roll,
    Paint,
}

/// Most cues kept.
const MAX_CUES: usize = 512;

/// The caption decoder.
#[derive(Clone, Debug)]
pub struct CaptionDecoder {
    nd: String,
    disp: String,
    cur: String,
    mode: Mode,
    disp_start: f64,
    row_start: f64,
    last: (u8, u8),
    pkt: Vec<u8>,
    pkt_need: usize,
    line708: String,
    line708_start: f64,
    text708: bool,
    cues: Vec<Cue>,
    shown608: Vec<(Cue, bool)>,
    shown708: Vec<Cue>,
    roll_end: bool,
    pairs: u64,
    pkts: u64,
}

impl Default for CaptionDecoder {
    fn default() -> Self {
        CaptionDecoder {
            nd: String::new(),
            disp: String::new(),
            cur: String::new(),
            mode: Mode::Pop,
            disp_start: -1.0,
            row_start: -1.0,
            last: (0, 0),
            pkt: Vec::new(),
            pkt_need: 0,
            line708: String::new(),
            line708_start: -1.0,
            text708: false,
            cues: Vec::new(),
            shown608: Vec::new(),
            shown708: Vec::new(),
            roll_end: false,
            pairs: 0,
            pkts: 0,
        }
    }
}

fn map608(c: u8) -> char {
    match c {
        0x2A => 'á',
        0x5C => 'é',
        0x5E => 'í',
        0x5F => 'ó',
        0x60 => 'ú',
        0x7B => 'ç',
        0x7C => '÷',
        0x7D => 'Ñ',
        0x7E => 'ñ',
        0x7F => '■',
        c => c as char,
    }
}

fn special608(c: u8) -> char {
    const T: [char; 16] = [
        '®', '°', '½', '¿', '™', '¢', '£', '♪', 'à', ' ', 'è', 'â', 'ê', 'î', 'ô', 'û',
    ];
    T[(c.wrapping_sub(0x30) & 15) as usize]
}

fn parity_ok(b: u8) -> bool {
    b.count_ones() % 2 == 1
}

fn push_bounded(s: &mut String, c: char) {
    if s.len() < 2048 {
        s.push(c);
    }
}

impl CaptionDecoder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Caption data has been seen.
    pub fn any(&self) -> bool {
        self.pairs > 0 || self.pkts > 0
    }

    pub fn cc608_pairs(&self) -> u64 {
        self.pairs
    }

    pub fn cc708_packets(&self) -> u64 {
        self.pkts
    }

    /// All cues so far (bounded).
    pub fn cues(&self) -> &[Cue] {
        &self.cues
    }

    fn emit(&mut self, text: &str, start: f64, end: f64, is708: bool) {
        let t = text.trim_end_matches([' ', '\n']).trim_start_matches(' ');
        if t.is_empty() {
            return;
        }
        let c = Cue {
            start,
            end,
            text: t.to_owned(),
        };
        if is708 {
            self.shown708.push(c.clone());
            if self.shown708.len() > MAX_CUES {
                self.shown708.remove(0);
            }
        } else {
            self.shown608.push((c.clone(), self.roll_end));
            if self.shown608.len() > MAX_CUES {
                self.shown608.remove(0);
            }
        }
        self.cues.push(c);
        if self.cues.len() > MAX_CUES {
            self.cues.remove(0);
        }
    }

    fn flush_row(&mut self, t: f64) {
        if !self.cur.is_empty() && self.row_start >= 0.0 {
            let c = std::mem::take(&mut self.cur);
            self.emit(&c, self.row_start, t, false);
        }
        self.cur.clear();
        self.row_start = -1.0;
    }

    /// Close what is showing (the end of the stream).
    pub fn finish(&mut self) {
        let t = if self.disp_start >= 0.0 {
            self.disp_start + 3.0
        } else {
            0.0
        };
        if self.disp_start >= 0.0 && !self.disp.is_empty() {
            let d = std::mem::take(&mut self.disp);
            self.emit(&d, self.disp_start, t, false);
            self.disp_start = -1.0;
        }
        if !self.cur.is_empty() {
            self.flush_row(self.row_start + 3.0);
        }
        if !self.line708.is_empty() {
            let l = std::mem::take(&mut self.line708);
            self.emit(&l, self.line708_start, self.line708_start + 3.0, true);
        }
    }

    fn target(&mut self, t: f64) -> &mut String {
        if self.mode == Mode::Pop {
            &mut self.nd
        } else {
            if self.cur.is_empty() {
                self.row_start = t;
            }
            &mut self.cur
        }
    }

    fn pair608(&mut self, b1: u8, b2: u8, t: f64) {
        self.pairs += 1;
        if b1 == 0 && b2 == 0 {
            return;
        }
        if (b1, b2) == self.last && (0x10..=0x1F).contains(&b1) {
            self.last = (0, 0); // control codes are sent twice
            return;
        }
        self.last = if (0x10..=0x1F).contains(&b1) {
            (b1, b2)
        } else {
            (0, 0)
        };
        if b1 >= 0x20 {
            let to = self.target(t);
            push_bounded(to, map608(b1));
            if b2 >= 0x20 {
                push_bounded(to, map608(b2));
            }
            return;
        }
        if b1 & 0x08 != 0 {
            return; // channel 2
        }
        let c1 = b1 & 0xF7;
        if c1 == 0x11 && (0x30..=0x3F).contains(&b2) {
            let to = self.target(t);
            push_bounded(to, special608(b2));
            return;
        }
        if c1 == 0x14 {
            match b2 {
                0x20 => self.mode = Mode::Pop,
                0x25..=0x27 => {
                    self.roll_end = self.mode == Mode::Roll;
                    self.flush_row(t);
                    self.roll_end = false;
                    self.mode = Mode::Roll;
                }
                0x29 => {
                    self.flush_row(t);
                    self.mode = Mode::Paint;
                }
                0x2C => {
                    if self.disp_start >= 0.0 {
                        let d = std::mem::take(&mut self.disp);
                        self.emit(&d, self.disp_start, t, false);
                        self.disp_start = -1.0;
                    }
                    self.flush_row(t);
                }
                0x2D => {
                    if self.mode != Mode::Pop {
                        self.roll_end = true;
                        self.flush_row(t);
                        self.roll_end = false;
                    }
                }
                0x2E => self.nd.clear(),
                0x2F => {
                    if self.disp_start >= 0.0 {
                        let d = self.disp.clone();
                        self.emit(&d, self.disp_start, t, false);
                    }
                    self.disp = std::mem::take(&mut self.nd);
                    self.disp_start = t;
                    if self.mode == Mode::Roll {
                        self.mode = Mode::Pop;
                    }
                }
                0x21 => {
                    let to = if self.mode == Mode::Pop {
                        &mut self.nd
                    } else {
                        &mut self.cur
                    };
                    to.pop();
                }
                _ => {}
            }
            return;
        }
        // preamble address codes: a new position starts a new line
        if (0x10..=0x17).contains(&b1) && (0x40..=0x7F).contains(&b2) {
            let pop = self.mode == Mode::Pop;
            let to = if pop { &mut self.nd } else { &mut self.cur };
            if !to.is_empty() && !to.ends_with('\n') {
                to.push(if pop { '\n' } else { ' ' });
            }
        }
    }

    fn text708(&mut self, c: char, t: f64) {
        if self.line708.is_empty() {
            self.line708_start = t;
        }
        push_bounded(&mut self.line708, c);
        self.text708 = true;
    }

    fn end708(&mut self, t: f64) {
        if !self.line708.is_empty() {
            let l = std::mem::take(&mut self.line708);
            self.emit(&l, self.line708_start, t, true);
        }
    }

    fn packet708(&mut self, p: &[u8], t: f64) {
        self.pkts += 1;
        let mut i = 1;
        while i < p.len() {
            let mut svc = (p[i] >> 5) as usize;
            let blk = (p[i] & 31) as usize;
            i += 1;
            if svc == 7 && blk > 0 && i < p.len() {
                svc = (p[i] & 63) as usize;
                i += 1;
            }
            if svc == 0 && blk == 0 {
                break;
            }
            let end = p.len().min(i + blk);
            if svc != 1 {
                i = end;
                continue;
            }
            let mut q = i;
            while q < end {
                let c = p[q];
                q += 1;
                match c {
                    0x10 => {
                        if q < end {
                            let e = p[q];
                            q += 1;
                            if (0x20..0x80).contains(&e) && e != 0x7F {
                                self.text708(' ', t);
                            }
                        }
                    }
                    0x18 => q += 2,
                    0x0D | 0x03 | 0x0C | 0x0E => self.end708(t),
                    0x08 => {
                        self.line708.pop();
                    }
                    0x11..=0x17 => q += 1,
                    0x19..=0x1F => q += 2,
                    0x00..=0x1F => {}
                    0x80..=0x9F => {
                        const ARGS: [usize; 32] = [
                            0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 0, 0, 2, 3, 2, 0, 0, 0, 0, 4,
                            6, 6, 6, 6, 6, 6, 6, 6,
                        ];
                        q += ARGS[(c - 0x80) as usize];
                        if c == 0x89 || c >= 0x98 {
                            self.end708(t);
                        }
                    }
                    0x7F => self.text708('♪', t),
                    0x20..=0x7E => self.text708(c as char, t),
                    _ => self.text708(c as char, t),
                }
            }
            i = end;
        }
    }

    /// cc_data triplets (cc_valid / cc_type byte, two data bytes) of one picture presented at `t` seconds.
    pub fn feed(&mut self, cc: &[u8], t: f64) {
        for d in cc.chunks_exact(3) {
            if d[0] & 4 == 0 {
                continue;
            }
            match d[0] & 3 {
                0 => {
                    if parity_ok(d[1]) && parity_ok(d[2]) {
                        self.pair608(d[1] & 0x7F, d[2] & 0x7F, t);
                    }
                }
                1 => {}
                typ => {
                    if typ == 3 {
                        let code = (d[1] & 63) as usize;
                        self.pkt_need = if code == 0 { 127 } else { code * 2 - 1 };
                        self.pkt.clear();
                        self.pkt.extend_from_slice(&d[1..3]);
                    } else if !self.pkt.is_empty() {
                        self.pkt.extend_from_slice(&d[1..3]);
                    }
                    if !self.pkt.is_empty() && self.pkt.len() > self.pkt_need {
                        let p = std::mem::take(&mut self.pkt);
                        self.packet708(&p, t);
                    }
                }
            }
        }
    }

    /// What is on screen at time `t`: lines separated by '\n', empty when nothing shows. One format only: CEA-608
    /// once the stream has sent any, else 708.
    pub fn at(&self, t: f64) -> String {
        let use608 = !self.shown608.is_empty() || !self.disp.is_empty() || !self.cur.is_empty();
        if !use608 {
            for c in self.shown708.iter().rev() {
                if c.end < t - 30.0 {
                    break;
                }
                if c.start <= t && t < c.end {
                    return c.text.clone();
                }
            }
            return if self.line708_start >= 0.0 && self.line708_start <= t {
                self.line708.clone()
            } else {
                String::new()
            };
        }
        let cues = &self.shown608;
        let rolled_up = |k: usize| cues[k].1 && cues[k].0.end <= t && t - cues[k].0.end < 10.0;
        let above = |k: usize| -> Option<&Cue> {
            if k == 0 || !cues[k - 1].1 {
                return None;
            }
            let p = &cues[k - 1].0;
            (p.end <= cues[k].0.start && cues[k].0.start - p.end < 2.0).then_some(p)
        };
        if self.disp_start >= 0.0 && self.disp_start <= t && !self.disp.is_empty() {
            let mut newer = false;
            for c in cues.iter().rev() {
                if c.0.start < self.disp_start || newer {
                    break;
                }
                newer = c.0.start <= t;
            }
            if !newer {
                return self.disp.clone();
            }
        }
        let mut j = cues.len();
        for i in (0..cues.len()).rev() {
            if cues[i].0.end < t - 30.0 {
                break;
            }
            if cues[i].0.start <= t {
                j = i;
                break;
            }
        }
        let building = self.row_start >= 0.0 && self.row_start <= t && !self.cur.is_empty();
        if building && (j == cues.len() || cues[j].0.end <= self.row_start) {
            if j < cues.len() && rolled_up(j) && self.row_start - cues[j].0.end < 2.0 {
                return format!("{}\n{}", cues[j].0.text, self.cur);
            }
            return self.cur.clone();
        }
        if j == cues.len() {
            return String::new();
        }
        let c = &cues[j].0;
        if t < c.end || rolled_up(j) {
            return match above(j) {
                Some(p) => format!("{}\n{}", p.text, c.text),
                None => c.text.clone(),
            };
        }
        String::new()
    }
}

/// Remove the emulation prevention bytes (00 00 03) of a NAL unit payload.
pub fn unescape_rbsp(d: &[u8]) -> Vec<u8> {
    let mut o = Vec::with_capacity(d.len());
    let mut zeros = 0;
    for &b in d {
        if zeros >= 2 && b == 3 {
            zeros = 0;
            continue;
        }
        zeros = if b == 0 { zeros + 1 } else { 0 };
        o.push(b);
    }
    o
}

/// The NAL units of an Annex B byte stream (start codes removed).
pub fn nal_units(es: &[u8]) -> Vec<&[u8]> {
    let mut starts = Vec::new();
    let mut i = 0;
    while i + 3 <= es.len() {
        if es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1 {
            starts.push(i + 3);
            i += 3;
        } else {
            i += 1;
        }
    }
    let mut out = Vec::new();
    for (k, &s) in starts.iter().enumerate() {
        let mut e = if k + 1 < starts.len() {
            starts[k + 1] - 3
        } else {
            es.len()
        };
        while e > s && es[e - 1] == 0 {
            e -= 1;
        }
        out.push(&es[s..e]);
    }
    out
}

/// The cc_data of an ATSC A/53 "GA94" user data structure (after the country / provider codes for SEI, or after
/// the 0x000001B2 start code for MPEG-2): user_identifier "GA94", type 3, then the triplets.
fn ga94(d: &[u8], out: &mut Vec<u8>) {
    if d.len() < 7 || &d[..4] != b"GA94" || d[4] != 3 {
        return;
    }
    let n = (d[5] & 31) as usize;
    let tr = &d[7..];
    let n = n.min(tr.len() / 3);
    out.extend_from_slice(&tr[..n * 3]);
}

/// cc_data triplets carried in one access unit of an H.264 (`hevc` false) or HEVC video elementary stream.
pub fn cc_from_avc(es: &[u8], hevc: bool) -> Vec<u8> {
    let mut out = Vec::new();
    for nal in nal_units(es) {
        let (is_sei, hdr) = if hevc {
            (nal.len() > 2 && ((nal[0] >> 1) & 0x3F) == 39, 2)
        } else {
            (!nal.is_empty() && nal[0] & 0x1F == 6, 1)
        };
        if !is_sei {
            continue;
        }
        let p = unescape_rbsp(&nal[hdr..]);
        let mut i = 0;
        while i < p.len() && p[i] != 0x80 {
            let mut typ = 0usize;
            while i < p.len() && p[i] == 0xFF {
                typ += 255;
                i += 1;
            }
            if i >= p.len() {
                break;
            }
            typ += p[i] as usize;
            i += 1;
            let mut size = 0usize;
            while i < p.len() && p[i] == 0xFF {
                size += 255;
                i += 1;
            }
            if i >= p.len() {
                break;
            }
            size += p[i] as usize;
            i += 1;
            let end = (i + size).min(p.len());
            // user_data_registered_itu_t_t35: country 0xB5 (USA), provider 0x0031 (ATSC)
            if typ == 4 && end - i >= 3 && p[i] == 0xB5 && p[i + 1] == 0x00 && p[i + 2] == 0x31 {
                ga94(&p[i + 3..end], &mut out);
            }
            i = end;
        }
    }
    out
}

/// cc_data triplets of the picture user data (start code 0x000001B2) of an MPEG-2 video elementary stream.
pub fn cc_from_mpeg2(es: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut i = 0;
    while i + 4 <= es.len() {
        if es[i] == 0 && es[i + 1] == 0 && es[i + 2] == 1 && es[i + 3] == 0xB2 {
            let s = i + 4;
            let mut e = s;
            while e + 3 <= es.len() && !(es[e] == 0 && es[e + 1] == 0 && es[e + 2] == 1) {
                e += 1;
            }
            ga94(&es[s..e.min(es.len())], &mut out);
            i = e;
        } else {
            i += 1;
        }
    }
    out
}

/// cc_data triplets of CEA-608 field 1 pairs (for test signals): bytes with odd parity.
pub fn cc608_triplets(pairs: &[(u8, u8)]) -> Vec<u8> {
    let par = |b: u8| {
        if (b & 0x7F).count_ones().is_multiple_of(2) {
            (b & 0x7F) | 0x80
        } else {
            b & 0x7F
        }
    };
    pairs
        .iter()
        .flat_map(|&(a, b)| [0xFC, par(a), par(b)])
        .collect()
}

/// An H.264 SEI NAL unit (with start code) carrying cc_data triplets as A/53 user data.
pub fn cc_sei_nal(cc: &[u8]) -> Vec<u8> {
    let n = cc.len() / 3;
    let mut payload = vec![
        0xB5,
        0x00,
        0x31,
        b'G',
        b'A',
        b'9',
        b'4',
        3,
        0x40 | n as u8,
        0xFF,
    ];
    payload.extend_from_slice(&cc[..n * 3]);
    payload.push(0xFF);
    let mut rbsp = vec![4u8];
    let mut s = payload.len();
    while s >= 255 {
        rbsp.push(255);
        s -= 255;
    }
    rbsp.push(s as u8);
    rbsp.extend_from_slice(&payload);
    rbsp.push(0x80);
    // emulation prevention
    let mut nal = vec![0, 0, 0, 1, 0x06];
    let mut zeros = 0;
    for b in rbsp {
        if zeros >= 2 && b <= 3 {
            nal.push(3);
            zeros = 0;
        }
        zeros = if b == 0 { zeros + 1 } else { 0 };
        nal.push(b);
    }
    nal
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pop_on_and_sei() {
        let mut d = CaptionDecoder::new();
        let mut pairs = vec![(0x14, 0x20), (0x14, 0x20), (0x14, 0x2E), (0x14, 0x2E)];
        for ch in b"HELLO WORLD".chunks(2) {
            pairs.push((ch[0], *ch.get(1).unwrap_or(&0)));
        }
        pairs.push((0x14, 0x2F));
        pairs.push((0x14, 0x2F));
        let tr = cc608_triplets(&pairs);
        let nal = cc_sei_nal(&tr);
        let back = cc_from_avc(&nal, false);
        assert_eq!(back, tr);
        for (k, t) in back.chunks(3).enumerate() {
            d.feed(t, k as f64 * 0.04);
        }
        assert_eq!(d.at(1.0), "HELLO WORLD");
        d.feed(&cc608_triplets(&[(0x14, 0x2C)]), 4.0);
        assert_eq!(d.at(4.5), "");
        assert_eq!(d.cues().len(), 1);
    }

    #[test]
    fn caption_708_text() {
        let mut d = CaptionDecoder::new();
        // packet: header (seq 0, size code 3 = 6 bytes), service 1 block of 4: "Hi!" CR
        let pkt = [0x03u8, 0x24, b'H', b'i', b'!', 0x0D];
        let mut tr = vec![0xFF, pkt[0], pkt[1]];
        tr.extend_from_slice(&[0xFE, pkt[2], pkt[3], 0xFE, pkt[4], pkt[5]]);
        d.feed(&tr, 1.0);
        assert_eq!(d.cc708_packets(), 1);
        assert_eq!(d.cues()[0].text, "Hi!");
    }
}
