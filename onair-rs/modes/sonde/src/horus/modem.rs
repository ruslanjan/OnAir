// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Project Horus demodulators: the tone estimator (an averaged spectrum), sliding tone correlators, the non-coherent 4FSK
//! demodulator with its symbol clock, the binary deframer (preamble + unique word, layer 2 decode, CRC) and the RTTY demodulator
//! (two-tone correlators; asynchronous framers for 50 / 100 / 300 baud, 7 and 8 data bits, both polarities).

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

use num_complex::Complex64;
use onair_core::Complex32;
use rustfft::{Fft, FftPlanner};

use super::proto::*;

/// Averaged power spectrum (Hann, 50 % overlap, about 3 s memory) and the tone search on it.
pub struct ToneEstimator {
    fs: f64,
    n: usize,
    hop: usize,
    frames: u32,
    buf: Vec<Complex32>,
    win: Vec<f32>,
    avg: Vec<f32>,
    fft: Arc<dyn Fft<f32>>,
}

impl ToneEstimator {
    pub fn new(fs: f64) -> ToneEstimator {
        let mut n = 1;
        while (n as f64) < fs / 10.0 {
            n <<= 1;
        }
        let win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        ToneEstimator {
            fs,
            n,
            hop: n / 2,
            frames: 0,
            buf: Vec::new(),
            win,
            avg: vec![0.0; n],
            fft: FftPlanner::new().plan_fft_forward(n),
        }
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.avg.iter_mut().for_each(|v| *v = 0.0);
        self.frames = 0;
    }
    pub fn bin_hz(&self) -> f64 {
        self.fs / self.n as f64
    }
    pub fn primed(&self) -> bool {
        self.frames >= 4
    }
    pub fn push(&mut self, x: &[Complex32]) {
        self.buf.extend_from_slice(x);
        let a = (self.hop as f64 / self.fs / 3.0).min(1.0) as f32;
        let mut start = 0;
        let mut v = vec![Complex32::new(0.0, 0.0); self.n];
        while self.buf.len() - start >= self.n {
            for i in 0..self.n {
                v[i] = self.buf[start + i] * self.win[i];
            }
            self.fft.process(&mut v);
            let aa = if self.frames < 4 {
                1.0 / (self.frames as f32 + 1.0)
            } else {
                a
            };
            for i in 0..self.n {
                let k = (i + self.n / 2) % self.n;
                self.avg[i] += aa * (v[k].norm_sqr() - self.avg[i]);
            }
            self.frames = self.frames.saturating_add(1);
            start += self.hop;
        }
        self.buf.drain(..start);
    }

    /// The k strongest peaks at least `min_sep` Hz apart inside +-`max_hz`, 1.8 dB over the floor of the spectrum smoothed over
    /// 90 Hz (a 10 ms symbol spreads each tone that wide); ascending frequency.
    pub fn peaks(&self, k: usize, min_sep: f64, max_hz: f64) -> Vec<f64> {
        let n = self.n as i64;
        let bin = self.bin_hz();
        let lo = (n / 2 - (max_hz / bin) as i64).max(1);
        let hi = (n / 2 + (max_hz / bin) as i64).min(n - 2);
        let h = ((45.0 / bin).round() as i64).max(1);
        let mut sm = vec![0.0f32; self.n];
        let mut run = 0.0f64;
        for i in 0..n {
            run += f64::from(self.avg[i as usize]);
            if i - 2 * h > 0 {
                run -= f64::from(self.avg[(i - 2 * h - 1) as usize]);
            }
            if i - h >= 0 {
                sm[(i - h) as usize] = (run / (2 * h + 1) as f64) as f32;
            }
        }
        if hi - lo < 8 {
            return Vec::new();
        }
        let mut p: Vec<f32> = sm[lo as usize..=hi as usize].to_vec();
        p.sort_by(|a, b| a.total_cmp(b));
        let floor = p[p.len() / 2];
        let thr = floor * 1.5;
        let mut cand: Vec<usize> = (lo as usize..=hi as usize)
            .filter(|&i| sm[i] > thr && sm[i] > sm[i - 1] && sm[i] >= sm[i + 1])
            .collect();
        cand.sort_by(|&a, &b| sm[b].total_cmp(&sm[a]));
        let sep = ((min_sep / bin).round() as usize).max(2);
        let mut pick: Vec<usize> = Vec::new();
        for c in cand {
            if pick.iter().all(|&q| q.abs_diff(c) >= sep) {
                pick.push(c);
            }
            if pick.len() == k {
                break;
            }
        }
        pick.sort_unstable();
        pick.iter()
            .map(|&c| {
                let (a, b, d) = (f64::from(sm[c - 1]), f64::from(sm[c]), f64::from(sm[c + 1]));
                let den = a - 2.0 * b + d;
                let off = if den != 0.0 {
                    (0.5 * (a - d) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                (c as f64 + off - (self.n / 2) as f64) * bin
            })
            .collect()
    }

    /// SNR in 3 kHz of what lies between lo and hi Hz: the power above the floor against the floor.
    pub fn snr_db(&self, lo: f64, hi: f64) -> Option<f32> {
        if !self.primed() {
            return None;
        }
        let mut s = self.avg.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let floor = f64::from(s[s.len() / 2]);
        if !(floor > 0.0) {
            return None;
        }
        let n = self.n as f64;
        let a = (n / 2.0 + lo / self.bin_hz()).floor().clamp(0.0, n - 1.0) as usize;
        let b = (n / 2.0 + hi / self.bin_hz()).ceil().clamp(0.0, n - 1.0) as usize;
        let sum: f64 = self.avg[a..=b.max(a)]
            .iter()
            .map(|&p| (f64::from(p) - floor).max(0.0))
            .sum();
        let r = sum / (n * floor) * self.fs / 3000.0;
        (r > 0.0).then(|| (10.0 * r.log10()) as f32)
    }
}

/// Sliding correlators: the energy of the last L samples at a few tone frequencies.
pub struct ToneBank {
    l: usize,
    pos: usize,
    since_exact: usize,
    raw: Vec<Complex32>,
    mixed: Vec<Vec<Complex32>>,
    sum: Vec<Complex64>,
    w: Vec<f64>,
    ph: Vec<f64>,
}

impl ToneBank {
    pub fn new(l: usize, tones: usize) -> ToneBank {
        let l = l.max(1);
        ToneBank {
            l,
            pos: 0,
            since_exact: 0,
            raw: vec![Complex32::new(0.0, 0.0); l],
            mixed: vec![vec![Complex32::new(0.0, 0.0); l]; tones],
            sum: vec![Complex64::new(0.0, 0.0); tones],
            w: vec![0.0; tones],
            ph: vec![0.0; tones],
        }
    }
    pub fn reset(&mut self) {
        let k = self.w.len();
        let w = std::mem::take(&mut self.w);
        *self = ToneBank::new(self.l, k);
        self.w = w;
    }
    /// Tone frequencies in cycles per sample; the stored window is mixed again so it stays consistent.
    pub fn set_freqs(&mut self, f: &[f64]) {
        for (k, &fk) in f.iter().enumerate().take(self.w.len()) {
            self.w[k] = 2.0 * PI * fk;
            let mut s = Complex64::new(0.0, 0.0);
            let mut ph = 0.0;
            for i in 0..self.l {
                let at = (self.pos + i) % self.l;
                let m = self.raw[at] * Complex32::from_polar(1.0, -ph as f32);
                self.mixed[k][at] = m;
                s += Complex64::new(f64::from(m.re), f64::from(m.im));
                ph = (ph + self.w[k]) % (2.0 * PI);
            }
            self.sum[k] = s;
            self.ph[k] = ph;
        }
    }
    pub fn push(&mut self, x: Complex32, e: &mut [f32]) {
        self.raw[self.pos] = x;
        for k in 0..self.w.len() {
            let slot = &mut self.mixed[k][self.pos];
            let m = x * Complex32::from_polar(1.0, -self.ph[k] as f32);
            self.sum[k] += Complex64::new(f64::from(m.re - slot.re), f64::from(m.im - slot.im));
            *slot = m;
            self.ph[k] = (self.ph[k] + self.w[k]) % (2.0 * PI);
        }
        self.pos += 1;
        if self.pos == self.l {
            self.pos = 0;
        }
        self.since_exact += 1;
        if self.since_exact >= 4 * self.l {
            self.since_exact = 0;
            for k in 0..self.w.len() {
                self.sum[k] = self.mixed[k]
                    .iter()
                    .map(|v| Complex64::new(f64::from(v.re), f64::from(v.im)))
                    .sum();
            }
        }
        for (k, ek) in e.iter_mut().enumerate().take(self.w.len()) {
            *ek = self.sum[k].norm_sqr() as f32;
        }
    }
}

/// Non-coherent 4FSK: four correlators one symbol long, the symbol clock where the strongest tone stands out most.
pub struct Fsk4Demod {
    fs: f64,
    hz: [f64; 4],
    have: bool,
    l: usize,
    phase: usize,
    best: usize,
    since_emit: usize,
    bank: ToneBank,
    timing: Vec<f32>,
}

impl Fsk4Demod {
    pub fn new(fs: f64, baud: f64) -> Fsk4Demod {
        let l = ((fs / baud).round() as usize).max(4);
        Fsk4Demod {
            fs,
            hz: [0.0; 4],
            have: false,
            l,
            phase: 0,
            best: 0,
            since_emit: 0,
            bank: ToneBank::new(l, 4),
            timing: vec![0.0; l],
        }
    }
    pub fn reset(&mut self) {
        self.bank.reset();
        self.timing.iter_mut().for_each(|v| *v = 0.0);
        self.phase = 0;
        self.best = 0;
        self.since_emit = 0;
        self.have = false;
    }
    pub fn set_tones(&mut self, hz: [f64; 4]) {
        self.hz = hz;
        let c: Vec<f64> = hz.iter().map(|h| h / self.fs).collect();
        self.bank.set_freqs(&c);
        self.have = true;
    }
    pub fn has_tones(&self) -> bool {
        self.have
    }
    pub fn tones(&self) -> [f64; 4] {
        self.hz
    }
    /// Symbols (0..3, lowest tone first) with the four energies of each.
    pub fn process(&mut self, x: &[Complex32], mut on_symbol: impl FnMut(u8, &[f32; 4])) {
        let mut e = [0.0f32; 4];
        let a = 1.0 / 24.0;
        for &v in x {
            self.bank.push(v, &mut e);
            if !self.have {
                continue;
            }
            let mut m = 0;
            for k in 1..4 {
                if e[k] > e[m] {
                    m = k;
                }
            }
            let tot: f32 = e.iter().sum();
            let metric = if tot > 0.0 {
                (e[m] - (tot - e[m]) / 3.0) / tot
            } else {
                0.0
            };
            let tm = &mut self.timing[self.phase];
            *tm += a * (metric - *tm);
            if self.timing[self.phase] > self.timing[self.best] {
                self.best = self.phase;
            }
            self.since_emit += 1;
            if self.phase == self.best && self.since_emit > self.l / 2 {
                self.since_emit = 0;
                on_symbol(m as u8, &e);
            }
            self.phase += 1;
            if self.phase == self.l {
                self.phase = 0;
            }
        }
    }
}

struct Pend {
    variant: usize,
    start: i64,
    stage: usize,
}

const SIZES: [usize; 2] = [V1_BYTES, V2_BYTES];

/// Binary frames from the symbol stream: four mappings of tones to bits (mirrored spectrum, swapped bit order) are watched
/// for the last preamble byte and the unique word, three bit errors allowed.
#[derive(Default)]
pub struct Deframer {
    reg: [u32; 4],
    syms: VecDeque<u8>,
    sig: VecDeque<[f32; 2]>,
    base: i64,
    nbits: i64,
    pend: Vec<Pend>,
    pub syncs: u64,
    pub fails: u64,
}

impl Deframer {
    pub fn reset(&mut self) {
        let (s, f) = (self.syncs, self.fails);
        *self = Deframer::default();
        self.syncs = s;
        self.fails = f;
    }

    fn bit_of(&self, v: usize, bit: i64) -> u8 {
        let si = bit / 2 - self.base;
        if si < 0 || si >= self.syms.len() as i64 {
            return 0;
        }
        let mut s = self.syms[si as usize];
        if v & 1 != 0 {
            s = 3 - s;
        }
        let (first, second) = if v & 2 != 0 {
            (s & 1, s >> 1)
        } else {
            (s >> 1, s & 1)
        };
        if bit & 1 != 0 { second } else { first }
    }

    fn try_decode(&self, p: &Pend, n: usize, t: &Tables) -> Option<Packet> {
        let bytes = frame_bytes(n) - 2;
        for lsb in [false, true] {
            let mut body = vec![0u8; bytes];
            for i in 0..bytes * 8 {
                if self.bit_of(p.variant, p.start + i as i64) != 0 {
                    body[i >> 3] |= if lsb { 1 << (i & 7) } else { 0x80 >> (i & 7) };
                }
            }
            let (pl, fx) = decode_frame(&body, n)?;
            if let Some(mut k) = parse_binary(&pl, t) {
                k.corrected = fx;
                let s0 = p.start / 2 - self.base;
                let s1 = (p.start + (bytes * 8) as i64) / 2 - self.base;
                let (mut s, mut nn) = (0.0f64, 0.0f64);
                for q in s0.max(0)..s1.min(self.sig.len() as i64) {
                    s += f64::from(self.sig[q as usize][0]);
                    nn += f64::from(self.sig[q as usize][1]);
                }
                if nn > 0.0 {
                    k.snr_db = (10.0 * ((s - nn) / nn).max(1e-6).log10()
                        + 10.0 * (100.0f64 / 3000.0).log10()) as f32;
                }
                return Some(k);
            }
        }
        None
    }

    pub fn push(&mut self, sym: u8, e: &[f32; 4], t: &Tables, out: &mut Vec<Packet>) {
        self.syms.push_back(sym & 3);
        let mx = e[usize::from(sym & 3)];
        let others: f32 = e.iter().sum::<f32>() - mx;
        self.sig.push_back([mx, others / 3.0]);
        const SYNC: u32 = 0x1B2424;
        for b in 0..2 {
            let bit = (self.base + self.syms.len() as i64 - 1) * 2 + b;
            for v in 0..4 {
                self.reg[v] = ((self.reg[v] << 1) | u32::from(self.bit_of(v, bit))) & 0xFF_FFFF;
                if (self.reg[v] ^ SYNC).count_ones() <= 3
                    && !self.pend.iter().any(|p| p.start == bit + 1)
                {
                    self.pend.push(Pend {
                        variant: v,
                        start: bit + 1,
                        stage: 0,
                    });
                    self.syncs += 1;
                }
            }
            self.nbits = bit + 1;
        }
        let mut i = 0;
        while i < self.pend.len() {
            let have = self.nbits - self.pend[i].start;
            let mut done = false;
            let mut decoded = None;
            while !done
                && self.pend[i].stage < SIZES.len()
                && have >= ((frame_bytes(SIZES[self.pend[i].stage]) - 2) * 8) as i64
            {
                let n = SIZES[self.pend[i].stage];
                self.pend[i].stage += 1;
                if let Some(k) = self.try_decode(&self.pend[i], n, t) {
                    out.push(k);
                    done = true;
                    decoded = Some(n);
                }
            }
            if !done && self.pend[i].stage >= SIZES.len() {
                self.fails += 1;
                done = true;
            }
            if done {
                let start = self.pend[i].start;
                self.pend.remove(i);
                if let Some(n) = decoded {
                    // the other syncs inside a decoded frame were its own bits
                    let end = start + ((frame_bytes(n) - 2) * 8) as i64;
                    self.pend
                        .retain(|q| !(q.start > start - 24 && q.start < end));
                    i = 0;
                }
            } else {
                i += 1;
            }
        }
        while self.syms.len() > 2200 {
            self.syms.pop_front();
            self.sig.pop_front();
            self.base += 1;
        }
        if self.pend.len() > 64 {
            self.pend.drain(..32);
        }
    }
}

struct Framer {
    baud: u32,
    rate: usize,
    nbits: u32,
    pol: f32,
    state: u8,
    k: u32,
    ch: u32,
    ts: f64,
    lb: f64,
    prev: f32,
    line: String,
}

struct Rate {
    bank: ToneBank,
    d: f32,
    s_acc: f64,
    n_acc: f64,
}

/// RTTY: two tones, framers for 50 / 100 / 300 baud, 7 or 8 data bits and both polarities; whole sentences with a good CRC.
pub struct RttyDemod {
    fs: f64,
    lo: f64,
    hi: f64,
    have: bool,
    n: u64,
    rates: Vec<Rate>,
    framers: Vec<Framer>,
}

const BAUDS: [u32; 3] = [50, 100, 300];

impl RttyDemod {
    pub fn new(fs: f64) -> RttyDemod {
        let rates = BAUDS
            .iter()
            .map(|&b| Rate {
                bank: ToneBank::new(((fs / f64::from(b)).round() as usize).max(4), 2),
                d: 0.0,
                s_acc: 0.0,
                n_acc: 0.0,
            })
            .collect();
        let mut framers = Vec::new();
        for (ri, &baud) in BAUDS.iter().enumerate() {
            for nbits in [7, 8] {
                for pol in [1.0, -1.0] {
                    framers.push(Framer {
                        baud,
                        rate: ri,
                        nbits,
                        pol,
                        state: 0,
                        k: 0,
                        ch: 0,
                        ts: 0.0,
                        lb: fs / f64::from(baud),
                        prev: 0.0,
                        line: String::new(),
                    });
                }
            }
        }
        RttyDemod {
            fs,
            lo: 0.0,
            hi: 0.0,
            have: false,
            n: 0,
            rates,
            framers,
        }
    }
    pub fn reset(&mut self) {
        for r in &mut self.rates {
            r.bank.reset();
            r.d = 0.0;
            r.s_acc = 0.0;
            r.n_acc = 0.0;
        }
        for f in &mut self.framers {
            f.state = 0;
            f.prev = 0.0;
            f.line.clear();
        }
        self.n = 0;
        self.have = false;
    }
    pub fn has_tones(&self) -> bool {
        self.have
    }
    pub fn tones(&self) -> (f64, f64) {
        (self.lo, self.hi)
    }
    pub fn set_tones(&mut self, lo: f64, hi: f64) {
        self.lo = lo;
        self.hi = hi;
        self.have = true;
        let c = [lo / self.fs, hi / self.fs];
        for r in &mut self.rates {
            r.bank.set_freqs(&c);
        }
    }

    fn on_char(f: &mut Framer, c: u32, r: &Rate, out: &mut Vec<Packet>) {
        if c == u32::from(b'\n')
            || c == u32::from(b'\r')
            || f.line.len() > 400
            || !(32..=126).contains(&c)
        {
            f.line.clear();
            return;
        }
        f.line.push(c as u8 as char);
        let b = f.line.as_bytes();
        let n = b.len();
        if n >= 10 && b[n - 5] == b'*' && b[n - 4..].iter().all(|c| c.is_ascii_hexdigit()) {
            let Some(d) = f.line.rfind("$$") else {
                return;
            };
            if let Some(mut k) = parse_sentence(&f.line[d..]) {
                k.baud = f.baud;
                k.rtty_bits = f.nbits;
                if r.n_acc > 0.0 {
                    k.snr_db = (10.0
                        * (((r.s_acc - r.n_acc) / r.n_acc).max(1e-6) * f64::from(f.baud) / 3000.0)
                            .log10()) as f32;
                }
                out.push(k);
                f.line.clear();
            }
        }
    }

    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Packet>) {
        let mut e = [0.0f32; 2];
        let a = 1.0 / (self.fs * 2.0);
        for &v in x {
            for r in &mut self.rates {
                r.bank.push(v, &mut e);
                let tot = e[0] + e[1];
                r.d = if tot > 0.0 { (e[1] - e[0]) / tot } else { 0.0 };
                r.s_acc += a * (f64::from(e[0].max(e[1])) - r.s_acc);
                r.n_acc += a * (f64::from(e[0].min(e[1])) - r.n_acc);
            }
            let now = self.n as f64;
            self.n += 1;
            if !self.have {
                continue;
            }
            for f in &mut self.framers {
                let r = &self.rates[f.rate];
                let s = f.pol * r.d;
                if f.state == 0 {
                    if f.prev > 0.0 && s <= 0.0 {
                        // mark to space: a start bit; sample half a bit into it
                        let tc = now - 1.0 + f64::from(f.prev / (f.prev - s));
                        f.ts = tc + 0.5 * f.lb;
                        f.k = 0;
                        f.ch = 0;
                        f.state = 1;
                    }
                } else if now >= f.ts {
                    let bit = u32::from(s > 0.0);
                    if f.k == 0 {
                        if bit == 1 {
                            f.state = 0;
                        }
                    } else if f.k <= f.nbits {
                        f.ch |= bit << (f.k - 1);
                    } else {
                        f.state = 0;
                        if bit == 1 {
                            let ch = f.ch;
                            Self::on_char(f, ch, r, out);
                        }
                    }
                    f.k += 1;
                    f.ts += f.lb;
                }
                f.prev = s;
            }
        }
    }
}
