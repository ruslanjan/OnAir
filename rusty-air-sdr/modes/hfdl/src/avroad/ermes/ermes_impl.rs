// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn rem30(mut w: u32) -> u32 {
    for i in (12..=29).rev() {
        if (w >> i) & 1 != 0 {
            w ^= GEN << (i - 12);
        }
    }
    w & 0xFFF
}

/// The 30 bit codeword of 18 information bits.
pub fn ermes_encode(m: u32) -> u32 {
    let w = (m & 0x3FFFF) << 12;
    w | rem30(w)
}

/// Decodes a codeword, repairing up to two errors: (information, bits repaired).
pub fn ermes_decode(mut w: u32) -> Option<(u32, u32)> {
    w &= 0x3FFF_FFFF;
    let s = rem30(w);
    let mut fixed = 0;
    if s != 0 {
        let e = *TABLE.get(&s)?;
        w ^= e;
        fixed = e.count_ones();
    }
    Some((w >> 12, fixed))
}

pub fn ermes_system(a: u32, b: u32, c: u32) -> ErmesSystem {
    ErmesSystem {
        country: (a >> 11) & 0x7F,
        oper: (a >> 8) & 7,
        area: (a >> 2) & 0x3F,
        eti: (a >> 1) & 1,
        bai: a & 1,
        fsi: (b >> 13) & 0x1F,
        cycle: (b >> 7) & 0x3F,
        subseq: (b >> 4) & 7,
        batch: b & 0xF,
        ssit: (c >> 14) & 0xF,
        ssif: c & 0x3FFF,
    }
}

pub fn ermes_system_text(s: &ErmesSystem) -> String {
    let mut t = format!(
        "country {} operator {} area {}, cycle {} subsequence {} batch {}",
        s.country,
        s.oper,
        s.area,
        s.cycle,
        s.subseq,
        (b'A' + s.batch as u8) as char
    );
    if s.ssit == 0 {
        t += &format!(
            ", zone {} hour {} day {}",
            s.ssif >> 11,
            (s.ssif >> 6) & 0x1F,
            (s.ssif >> 1) & 0x1F
        );
    }
    t
}

/// The text of a message: category 0 tone, 1 numeric, 2 alphanumeric, 3 transparent.
pub fn ermes_message_text(cat: u32, d: &[u32]) -> String {
    if cat == 0 {
        return "tone".into();
    }
    let bits: Vec<u8> = d
        .iter()
        .flat_map(|&w| (0..18).rev().map(move |i| ((w >> i) & 1) as u8))
        .collect();
    let mut s = String::new();
    match cat {
        1 => {
            for c in bits.chunks_exact(4) {
                let v = (c[0] << 3) | (c[1] << 2) | (c[2] << 1) | c[3];
                // the codes above 9 (ETS 300 133-2 annex B) are shown as hexadecimal digits
                s.push(if v < 10 {
                    (b'0' + v) as char
                } else {
                    (b'A' + v - 10) as char
                });
            }
            while s.ends_with('C') || s.ends_with('F') {
                s.pop();
            }
        }
        2 => {
            for c in bits.chunks_exact(7) {
                let v = c.iter().fold(0u8, |a, &b| (a << 1) | b);
                if v == 0x11 {
                    break; // EOM
                }
                s.push(if (32..127).contains(&v) {
                    v as char
                } else {
                    '.'
                });
            }
        }
        _ => {
            for w in d {
                s += &format!("{w:05X} ");
            }
        }
    }
    s
}

/// Gray: +4687 -> 10, +1562 -> 11, -1562 -> 01, -4687 -> 00
pub(super) fn sym2bits(v: f32) -> u32 {
    if v > 0.0 {
        if v > (OUTER + INNER) / 2.0 { 2 } else { 3 }
    } else if v < -(OUTER + INNER) / 2.0 {
        0
    } else {
        1
    }
}

impl Default for Ermes {
    fn default() -> Self {
        Self::new()
    }
}

impl Ermes {
    pub fn new() -> Ermes {
        Ermes {
            lp: lowpass(RATE, 6500.0, 9500.0),
            prev: Complex32::new(1.0, 0.0),
            n: 0,
            integ: 0.0,
            buf: [0.0; SPS],
            hist: [0.0; 5],
            ph: vec![Ph::default(); SPS],
            act: None,
            wait: 0,
            terr: 0.0,
            tn: 0,
            batches: 0,
            addresses: 0,
            messages: 0,
            repaired: 0,
            syncs: 0,
            net: String::new(),
        }
    }

    pub(super) fn tracked(&mut self, s: &mut Sink) {
        let (mid, early, late) = (self.hist[2], self.hist[4], self.hist[0]);
        let Some(a) = self.act else { return };
        self.symbol(a, mid, s);
        // the symbol integrator peaks at the centre: late above early means the peak is yet to come
        let dc = self.ph[a].dc;
        let e = (late - early) * if mid - dc > 0.0 { 1.0 } else { -1.0 };
        self.terr += e;
        self.tn += 1;
        if self.tn >= 16 {
            let m = self.terr / self.tn as f32;
            self.tn = 0;
            self.terr = 0.0;
            if m > TRACK {
                self.wait += 1;
            } else if m < -TRACK {
                self.wait -= 1;
            }
        }
        if !self.ph[a].active {
            self.act = None;
        }
    }

    pub(super) fn symbol(&mut self, pi: usize, v: f32, s: &mut Sink) {
        if self.ph[pi].active {
            let p = &mut self.ph[pi];
            p.cur = (p.cur << 2) | sym2bits(p.sign * (v - p.dc));
            p.nsym += 1;
            if p.nsym == WORD_SYMS {
                p.nsym = 0;
                let w = p.cur & 0x3FFF_FFFF;
                p.cur = 0;
                self.word(pi, w, s);
            }
            return;
        }
        let p = &mut self.ph[pi];
        p.hist[p.hi % 30] = v;
        p.hi += 1;
        if p.hi < 30 {
            return;
        }
        // the preamble (eight -4687 and seven +4687 Hz symbols) measures the carrier offset, then the 30 symbols are
        // compared; as they are and turned over (a mirrored spectrum, I and Q swapped, turns the frequencies round)
        let m: f32 = (0..15).map(|i| p.hist[(p.hi + i) % 30]).sum();
        let want_all = ((PREAMBLE as u64) << 30) | SYNC as u64;
        for sign in [1.0f32, -1.0] {
            let dc = m / 15.0 + sign * 312.5;
            let mut errs = 0;
            let mut rd = 0.0f32;
            for i in 0..30 {
                if errs > 2 {
                    break;
                }
                let want = ((want_all >> (2 * (29 - i))) & 3) as u32;
                let v = sign * (p.hist[(p.hi + i) % 30] - dc);
                rd += v.abs();
                if sym2bits(v) != want {
                    errs += 1;
                }
            }
            if errs <= 2 && rd / 30.0 > 1800.0 {
                self.begin(pi, dc, sign, s);
                return;
            }
        }
    }

    /// A batch found on phase `pi`; `sign` -1: its spectrum is mirrored.
    pub(super) fn begin(&mut self, pi: usize, dc: f32, sign: f32, s: &mut Sink) {
        self.act = Some(pi);
        self.wait = SPS as i32;
        self.terr = 0.0;
        self.tn = 0;
        for (i, q) in self.ph.iter_mut().enumerate() {
            if i != pi {
                q.hi = 0;
            }
        }
        let p = &mut self.ph[pi];
        p.dc = dc;
        p.sign = sign;
        p.active = true;
        p.stage = 0;
        p.nsym = 0;
        p.cur = 0;
        p.words_done = 2;
        p.addrs.clear();
        p.apt_seen = 0;
        p.bad_in_block = 0;
        p.block.clear();
        p.mstate = 0;
        p.mdata.clear();
        s.energy();
        self.syncs += 1;
    }

    pub(super) fn word(&mut self, pi: usize, w: u32, s: &mut Sink) {
        self.ph[pi].words_done += 1;
        let dec = ermes_decode(w);
        if let Some((_, f)) = dec
            && f > 0
        {
            self.repaired += 1;
        }
        let p = &mut self.ph[pi];
        if p.stage == 0 {
            // SI, SI, SSI
            let i = (p.words_done - 3).clamp(0, 2) as usize;
            let Some((info, _)) = dec else {
                self.fail(pi, s);
                return;
            };
            p.si[i] = info;
            if i == 2 {
                p.sys = ermes_system(p.si[0], p.si[1], p.si[2]);
                p.stage = 1;
                p.total = if p.sys.batch == 15 { BATCH_LAST } else { BATCH };
            }
            return;
        }
        if p.stage == 1 {
            // addresses, then terminators up to the codeblock boundary
            if (w ^ APT).count_ones() <= 2 {
                p.apt_seen += 1;
            }
            if p.apt_seen > 0 {
                if (p.words_done - 1) % 9 == 0 {
                    self.start_messages(pi, s); // 5 + I + J - 1 is a multiple of 9 (Table 1)
                }
                return;
            }
            match dec {
                None => {
                    p.bad_in_block += 1;
                    if p.bad_in_block > 4 {
                        self.fail(pi, s);
                    }
                }
                Some((info, _)) => {
                    p.addrs.push(info);
                    if p.words_done >= 145 {
                        self.finish(pi);
                    }
                }
            }
            return;
        }
        // stage 2: codeblocks, nine by thirty, column by column: collect then undo
        p.block.push(w);
        if p.block.len() == 9 {
            self.codeblock(pi, s);
            let p = &mut self.ph[pi];
            p.block.clear();
            p.blocks_left -= 1;
            if p.blocks_left <= 0 {
                self.finish(pi);
            }
        }
    }

    pub(super) fn start_messages(&mut self, pi: usize, s: &mut Sink) {
        let p = &mut self.ph[pi];
        p.stage = 2;
        p.blocks_left = (p.total - p.words_done) / 9;
        p.block.clear();
        self.batches += 1;
        self.net = ermes_system_text(&p.sys);
        if !p.addrs.is_empty() {
            self.addresses += p.addrs.len() as u64;
            let a: String = p.addrs.iter().map(|v| format!("{v} ")).collect();
            let id = format!("batch {}", (b'A' + p.sys.batch as u8) as char);
            s.row("Addresses", &id, &a, 0.0, None);
        }
        s.good(0.0, 0.0);
        if self.ph[pi].blocks_left <= 0 {
            self.finish(pi);
        }
    }

    pub(super) fn codeblock(&mut self, pi: usize, s: &mut Sink) {
        let mut w = [0u32; 9];
        // 270 received bits in transmit order, column by column; "block" holds them in received 30 bit groups
        let mut bit = 0usize;
        for &rx in &self.ph[pi].block {
            for i in (0..30).rev() {
                let (col, row) = (bit / 9, bit % 9);
                w[row] |= ((rx >> i) & 1) << (29 - col);
                bit += 1;
            }
        }
        for c in w {
            if (c ^ DELIM).count_ones() <= 2 {
                self.end_message(pi, s);
                continue;
            }
            let Some((info, fx)) = ermes_decode(c) else {
                self.ph[pi].mstate = 3; // a damaged word: the rest of this message is skipped
                continue;
            };
            if fx > 0 {
                self.repaired += 1;
            }
            let p = &mut self.ph[pi];
            match p.mstate {
                0 => {
                    p.hdr0 = info;
                    p.mstate = 1;
                }
                1 => {
                    // 22 bit local address, then number, external, AII, VIF
                    p.addr = ((p.hdr0 << 4) | (info >> 14)) & 0x3FFFFF;
                    p.aii = (info >> 7) & 1;
                    p.cat = (info >> 3) & 3;
                    p.mstate = 2;
                    p.mdata.clear();
                }
                2 if p.mdata.len() < 64 => p.mdata.push(info),
                _ => {}
            }
        }
    }

    pub(super) fn end_message(&mut self, pi: usize, s: &mut Sink) {
        let p = &mut self.ph[pi];
        if p.mstate == 1 || p.mstate == 2 {
            self.messages += 1;
            let txt = if p.aii != 0 {
                "(additional information, not read)".to_owned()
            } else {
                ermes_message_text(p.cat, &p.mdata)
            };
            s.row("Message", &p.addr.to_string(), &txt, 0.0, None);
        }
        p.mstate = 0;
        p.mdata.clear();
    }

    pub(super) fn fail(&mut self, pi: usize, s: &mut Sink) {
        self.ph[pi].active = false;
        self.ph[pi].hi = 0;
        s.bad();
    }
    pub(super) fn finish(&mut self, pi: usize) {
        self.ph[pi].active = false;
        self.ph[pi].hi = 0;
    }
}
