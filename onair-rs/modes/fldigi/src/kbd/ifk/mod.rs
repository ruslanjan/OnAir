// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! DominoEX and THOR (fldigi's src/dominoex and src/thor), after core/src/hfdig/hfdig_kbd_ifk.cpp.
//!   tones     18 tones fs * ds / symlen apart, one tone per symbol, centred on the audio frequency
//!   IFK+      each symbol moves the tone by 2 + the 4 bit symbol (modulo 18): only the steps matter, not the tuning
//!   DominoEX  the nibbles of the DominoEX varicode, no FEC
//!   THOR      IZ8BLY varicode, K = 7 (K = 15 for THOR 25x4 .. 100) convolutional code, 4 x 4 x depth interleaver
//!   receiver  sliding DFT bank over the tones and nine on each side at 3 or 5 sub-bin offsets, symbol clock from the peak
//!             sharpness at 16 hop phases, the tone step between decisions

use super::dsp::{Bank, ConvEnc, Interleaver, RateConv, Viterbi, decay_avg, fsk_soft_bits};
use super::mfsk::varidec;
use super::tables::{DOMINO_VARICODE, MFSK_VARICODE};
use super::{Engine, EngineOut, Family, KbdConfig, Modulator, TextFilter, TextSrc};
use std::f64::consts::PI;
use std::sync::OnceLock;

#[derive(Clone, Copy)]
struct IfkP {
    thor: bool,
    fs: usize,
    symlen: usize,
    ds: usize,
    depth: usize,
    k15: bool,
}

const fn p(thor: bool, fs: usize, symlen: usize, ds: usize, depth: usize, k15: bool) -> IfkP {
    IfkP {
        thor,
        fs,
        symlen,
        ds,
        depth,
        k15,
    }
}
const DOMINO: [IfkP; 6] = [
    p(false, 8000, 2048, 2, 0, false),
    p(false, 11025, 2048, 2, 0, false),
    p(false, 8000, 1024, 2, 0, false),
    p(false, 11025, 1024, 1, 0, false),
    p(false, 8000, 512, 1, 0, false),
    p(false, 11025, 512, 1, 0, false),
];
const THOR: [IfkP; 10] = [
    p(true, 8000, 2048, 2, 10, false),
    p(true, 11025, 2048, 2, 10, false),
    p(true, 8000, 1024, 2, 10, false),
    p(true, 11025, 1024, 1, 10, false),
    p(true, 8000, 512, 1, 10, false),
    p(true, 11025, 512, 1, 10, false),
    p(true, 8000, 320, 4, 50, true),
    p(true, 8000, 160, 1, 50, true),
    p(true, 8000, 160, 2, 50, true),
    p(true, 8000, 80, 1, 50, true),
];
const TONES: usize = 18;
const K7A: u32 = 0x6d;
const K7B: u32 = 0x4f;
const K15A: u32 = 0o44735;
const K15B: u32 = 0o63057;

fn params(c: &KbdConfig) -> IfkP {
    if c.family == Family::Thor {
        THOR[c.variant.min(9)]
    } else {
        DOMINO[c.variant.min(5)]
    }
}

fn code(p: &IfkP) -> (u32, u32, u32) {
    if p.k15 {
        (15, K15A, K15B)
    } else {
        (7, K7A, K7B)
    }
}

/// DominoEX: the nibbles of a character as one key (last nibble lowest), -1 when none.
fn domino_decode(key: u32) -> i32 {
    static TAB: OnceLock<Vec<i16>> = OnceLock::new();
    let t = TAB.get_or_init(|| {
        let mut t = vec![-1i16; 4096];
        for (c, n) in DOMINO_VARICODE.iter().enumerate() {
            let mut len = 1;
            while len < 3 && n[len] & 8 != 0 {
                len += 1;
            }
            let mut k = 0u32;
            for i in 0..len {
                k |= (n[len - 1 - i] as u32) << (4 * i);
            }
            t[k as usize] = c as i16;
        }
        t
    });
    if key < 4096 {
        t[key as usize] as i32
    } else {
        -1
    }
}

pub struct IfkMod {
    p: IfkP,
    enc: ConvEnc,
    inl: Interleaver,
    rs: Option<RateConv>,
    spacing: f64,
    f0: f64,
    ph: f64,
    bitsh: u32,
    bitstate: usize,
    prev_tone: usize,
    pending: Vec<f32>,
}

impl IfkMod {
    pub fn new(c: &KbdConfig, centre: f64) -> Self {
        let p = params(c);
        let (k, a, b) = code(&p);
        let spacing = (p.fs * p.ds) as f64 / p.symlen as f64;
        let mut m = IfkMod {
            p,
            enc: ConvEnc::new(k, a, b),
            inl: Interleaver::new(4, p.depth.max(1), true),
            rs: (p.fs != 8000).then(|| RateConv::new(p.fs as f64, 8000.0)),
            spacing,
            f0: centre - TONES as f64 * spacing / 2.0,
            ph: 0.0,
            bitsh: 0,
            bitstate: 0,
            prev_tone: 0,
            pending: Vec::new(),
        };
        if p.thor {
            let data = m.enc.encode(0);
            for _ in 0..1400 {
                for i in 0..2 {
                    m.bitsh = (m.bitsh << 1) | ((data >> i) & 1);
                    m.bitstate += 1;
                    if m.bitstate == 4 {
                        m.inl.bits(&mut m.bitsh);
                        m.bitstate = 0;
                        m.bitsh = 0;
                    }
                }
            }
            m.enc.reset();
            for _ in 0..16 {
                m.send_symbol(0);
            }
        }
        m.send_char(0);
        for c in [13, 2, 13] {
            m.send_char(c);
        }
        m
    }
    fn send_char(&mut self, c: u32) {
        let c = (c & 255) as usize;
        if !self.p.thor {
            let n = DOMINO_VARICODE[c];
            self.send_symbol(n[0] as usize);
            for &ni in &n[1..] {
                if ni & 8 != 0 {
                    self.send_symbol(ni as usize);
                } else {
                    break;
                }
            }
            return;
        }
        for b in MFSK_VARICODE[c].bytes() {
            let data = self.enc.encode((b - b'0') as u32);
            for i in 0..2 {
                self.bitsh = (self.bitsh << 1) | ((data >> i) & 1);
                self.bitstate += 1;
                if self.bitstate == 4 {
                    self.inl.bits(&mut self.bitsh);
                    self.send_symbol(self.bitsh as usize);
                    self.bitstate = 0;
                    self.bitsh = 0;
                }
            }
        }
    }
    fn send_symbol(&mut self, sym: usize) {
        self.prev_tone = (self.prev_tone + 2 + sym) % TONES;
        let w =
            2.0 * PI * (self.f0 + (self.prev_tone as f64 + 0.5) * self.spacing) / self.p.fs as f64;
        for _ in 0..self.p.symlen {
            self.pending.push(self.ph.cos() as f32);
            self.ph += w;
            if self.ph > 2.0 * PI {
                self.ph -= 2.0 * PI;
            }
        }
    }
}

impl Modulator for IfkMod {
    fn next(&mut self, out: &mut Vec<f32>, src: &mut TextSrc) {
        if self.pending.is_empty() {
            let c = src.next_char();
            self.send_char(c);
        }
        let v = std::mem::take(&mut self.pending);
        match self.rs.as_mut() {
            Some(r) => r.process(&v, out),
            None => out.extend_from_slice(&v),
        }
    }
}

const HOPS: usize = 16;
const EXTRA: usize = 9;
const LOCK_RATIO: f64 = 4.0;
const SOFT_GAIN: f64 = 32.0;
const SNR_CAP: f64 = 0.1;
const LOCK_CONF: i32 = 40;

pub struct IfkEngine {
    p: IfkP,
    st: EngineOut,
    spacing: f64,
    centre: f64,
    ratio: f64,
    paths: usize,
    hop: usize,
    m: usize,
    count: usize,
    prev_pos: i64,
    symcounter: u8,
    conf: i32,
    nib: usize,
    hop_idx: u64,
    next_dec: u64,
    rs: Option<RateConv>,
    tmp: Vec<f32>,
    ph: Vec<f32>,
    bank: Bank,
    inl: Interleaver,
    vit: Viterbi,
    pair: [u8; 2],
    symbuf: [u8; 4],
    shreg: u32,
    sig2: f64,
    amp2: f64,
    ref_pos: i64,
    tf: TextFilter,
}

impl IfkEngine {
    pub fn new(c: &KbdConfig) -> Self {
        let p = params(c);
        let (k, a, b) = code(&p);
        let mut e = IfkEngine {
            p,
            st: EngineOut::default(),
            spacing: (p.fs * p.ds) as f64 / p.symlen as f64,
            centre: c.centre_hz,
            ratio: 1.0,
            paths: if p.ds == 1 { 5 } else { 3 },
            hop: (p.symlen / HOPS).max(1),
            m: 0,
            count: 0,
            prev_pos: -1,
            symcounter: 0,
            conf: 0,
            nib: 0,
            hop_idx: 0,
            next_dec: 0,
            rs: (p.fs != 8000).then(|| RateConv::new(8000.0, p.fs as f64)),
            tmp: Vec::new(),
            ph: Vec::new(),
            bank: Bank::default(),
            inl: Interleaver::new(4, 1, false),
            vit: Viterbi::new(k, a, b, if p.k15 { 15 * 12 } else { 45 }),
            pair: [0; 2],
            symbuf: [0; 4],
            shreg: 1,
            sig2: 0.0,
            amp2: 0.0,
            ref_pos: 0,
            tf: TextFilter::default(),
        };
        e.build();
        e
    }

    fn build(&mut self) {
        let p = self.p;
        let bin_w = p.fs as f64 / p.symlen as f64;
        let f_start = self.centre - TONES as f64 * self.spacing / 2.0 - EXTRA as f64 * self.spacing;
        let total = ((TONES + 2 * EXTRA) * p.ds * self.paths) as f64;
        let f: Vec<f64> = (0..total.round() as usize)
            .map(|m| f_start + m as f64 * bin_w / self.paths as f64)
            .filter(|&fm| fm > 80.0 && fm < 3900.0)
            .collect();
        self.m = f.len();
        self.bank.init(p.symlen, p.fs as f64, &f);
        self.ph = vec![0.0; HOPS];
        self.count = 0;
        self.hop_idx = 0;
        self.next_dec = HOPS as u64;
        self.prev_pos = -1;
        self.ratio = 1.0;
        let (k, a, b) = code(&p);
        self.inl = Interleaver::new(4, if p.thor { p.depth.max(1) } else { 1 }, false);
        self.vit = Viterbi::new(k, a, b, if p.k15 { 15 * 12 } else { 45 });
        self.pair = [0; 2];
        self.symcounter = 0;
        self.shreg = 1;
        self.conf = 0;
        self.nib = 0;
        self.symbuf = [0; 4];
        self.st.locked = false;
        self.st.snr_db = 0.0;
        self.st.offset_hz = 0.0;
        self.sig2 = 0.0;
        self.amp2 = 0.0;
        self.ref_pos = 0;
        self.tf = TextFilter::default();
    }

    fn sample(&mut self, v: f32) {
        self.bank.feed(v as f64);
        self.count += 1;
        if self.count >= self.hop {
            self.count = 0;
            self.hop_step();
        }
    }

    fn peak(&self) -> (i64, f64, f64) {
        let (mut mx, mut sum, mut pos) = (0.0, 0.0, 0);
        for m in 0..self.m {
            let a = self.bank.mag(m);
            sum += a;
            if a > mx {
                mx = a;
                pos = m;
            }
        }
        (pos as i64, mx, sum)
    }

    fn hop_step(&mut self) {
        self.hop_idx += 1;
        let phase = (self.hop_idx % HOPS as u64) as usize;
        let (pos, mx, sum) = self.peak();
        let pk = if sum > 1e-12 { (mx / sum) as f32 } else { 0.0 };
        self.ph[phase] += 0.1 * (pk - self.ph[phase]);
        if self.hop_idx < self.next_dec {
            return;
        }
        self.decide(pos, mx, sum);
        let mut best = 0;
        for i in 1..HOPS {
            if self.ph[i] > self.ph[best] {
                best = i;
            }
        }
        let cur = (self.next_dec % HOPS as u64) as i64;
        let mut d = best as i64 - cur;
        if d > HOPS as i64 / 2 {
            d -= HOPS as i64;
        }
        if d < -(HOPS as i64) / 2 {
            d += HOPS as i64;
        }
        let mut adj = 0;
        if d != 0 && self.ph[best] > self.ph[cur as usize] * 1.03 + 1e-5 {
            adj = d.signum();
        }
        self.next_dec = (self.next_dec as i64 + HOPS as i64 + adj) as u64;
    }

    fn decide(&mut self, pos: i64, mx: f64, sum: f64) {
        let mm = self.m.max(1);
        let others = (sum - mx) / (mm - 1).max(1) as f64;
        let r = if others > 1e-12 { mx / others } else { 1.0 };
        self.ratio = decay_avg(self.ratio, r, 12.0);
        if !self.ratio.is_finite() {
            self.ratio = 1.0;
        }
        self.st.snr_db = (20.0 * self.ratio.max(1.0).log10()) as f32;
        let burst = mx < 1.2 * (sum / mm as f64);
        if self.prev_pos < 0 || sum < 1e-9 {
            self.prev_pos = pos;
            return;
        }
        let fdiff = (pos - self.prev_pos) as f64 / self.paths as f64 / self.p.ds as f64;
        self.ref_pos = self.prev_pos;
        self.prev_pos = pos;
        let mut c = (fdiff + 0.5).floor() as i64;
        let out_of_range = fdiff.abs() > 17.5 || c == 0 || c == 1 || !(-16..=17).contains(&c);
        c -= 2;
        if c < 0 {
            c += TONES as i64;
        }
        let sig = self.ratio >= LOCK_RATIO;
        if self.p.thor {
            let mut s = [0u8; 4];
            self.thor_soft(&mut s);
            self.inl.symbols(&mut s);
            for v in s {
                self.pairs(v);
            }
        } else {
            self.st.locked = sig;
            if c & 8 == 0 {
                if self.nib > 0 && self.nib <= 3 {
                    let mut key = 0u32;
                    for i in 0..self.nib {
                        key |= (self.symbuf[i] as u32) << (4 * i);
                    }
                    let ch = domino_decode(key);
                    if ch > 0 && sig && !burst && !out_of_range {
                        self.tf.put(&mut self.st.out, ch as u32);
                    }
                }
                self.nib = 0;
            }
            for i in (1..4).rev() {
                self.symbuf[i] = self.symbuf[i - 1];
            }
            self.symbuf[0] = if out_of_range || c > 15 { 0 } else { c as u8 };
            self.nib = (self.nib + 1).min(4);
        }
    }

    fn thor_soft(&mut self, s: &mut [u8; 4]) {
        let mut a = [0.0f64; 16];
        let (mut e2, mut mx) = (0.0, 0.0f64);
        let step = (self.paths * self.p.ds) as i64;
        for m in 0..self.m {
            let v = self.bank.mag(m);
            e2 += v * v;
            mx = mx.max(v);
        }
        for (c, ac) in a.iter_mut().enumerate() {
            let mut v = 0.0f64;
            for d in [c as i64 + 2, c as i64 + 2 - TONES as i64] {
                let j = self.ref_pos + d * step;
                if j >= 0 && (j as usize) < self.m {
                    v = v.max(self.bank.mag(j as usize));
                }
            }
            *ac = v;
        }
        let noise = (e2 - mx * mx) / (self.m.max(2) - 1) as f64;
        self.sig2 = if self.sig2 > 0.0 {
            decay_avg(self.sig2, noise, 32.0)
        } else {
            noise
        };
        self.amp2 = decay_avg(self.amp2, (mx * mx - self.sig2).max(0.0), 32.0);
        if !(self.sig2.is_finite() && self.amp2.is_finite()) {
            self.sig2 = 0.0;
            self.amp2 = 0.0;
        }
        const LABEL: [u32; 16] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15];
        fsk_soft_bits(
            &a,
            &LABEL,
            4,
            self.amp2.sqrt(),
            self.sig2.max(SNR_CAP * self.amp2),
            SOFT_GAIN,
            s,
        );
    }

    fn pairs(&mut self, s: u8) {
        self.pair[0] = self.pair[1];
        self.pair[1] = s;
        self.symcounter ^= 1;
        if self.symcounter != 0 {
            return;
        }
        let (bit, met) = self.vit.decode(self.pair);
        if met < 255 / 2 {
            self.conf -= 2 + self.conf / 2;
        } else {
            self.conf += 2;
        }
        self.conf = self.conf.clamp(0, 100);
        self.st.locked = self.conf >= LOCK_CONF;
        if !self.st.locked {
            self.shreg = 1;
            return;
        }
        self.shreg = (self.shreg << 1) | bit;
        if self.shreg & 7 == 1 {
            let code = self.shreg >> 1;
            if code < 0xB80 {
                let ch = varidec(code);
                if ch > 0 {
                    self.tf.put(&mut self.st.out, ch as u32);
                }
            }
            self.shreg = 1;
        }
        if self.shreg > 1 << 20 {
            self.shreg = 1;
        }
    }
}

impl Engine for IfkEngine {
    fn feed(&mut self, x: &[f32]) {
        let clean = |v: f32| {
            if v.is_finite() {
                v.clamp(-1e3, 1e3)
            } else {
                0.0
            }
        };
        let mut tmp = std::mem::take(&mut self.tmp);
        if let Some(r) = self.rs.as_mut() {
            tmp.clear();
            let c: Vec<f32> = x.iter().map(|&v| clean(v)).collect();
            r.process(&c, &mut tmp);
            for &v in &tmp {
                self.sample(v);
            }
        } else {
            for &v in x {
                self.sample(clean(v));
            }
        }
        self.tmp = tmp;
    }
    fn reset(&mut self) {
        self.build();
    }
    fn set_centre(&mut self, hz: f64) {
        self.centre = hz;
        self.build();
    }
    fn bandwidth(&self) -> f64 {
        TONES as f64 * self.spacing
    }
    fn st(&mut self) -> &mut EngineOut {
        &mut self.st
    }
    fn st_ref(&self) -> &EngineOut {
        &self.st
    }
}
