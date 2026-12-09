// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Deframer {
    pub fn reset(&mut self) {
        let (s, f) = (self.syncs, self.fails);
        *self = Deframer::default();
        self.syncs = s;
        self.fails = f;
    }

    pub(super) fn bit_of(&self, v: usize, bit: i64) -> u8 {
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

    pub(super) fn try_decode(&self, p: &Pend, n: usize, t: &Tables) -> Option<Packet> {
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

    pub(super) fn on_char(f: &mut Framer, c: u32, r: &Rate, out: &mut Vec<Packet>) {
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
