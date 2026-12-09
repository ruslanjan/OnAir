// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HamdrmDecoder {
    pub fn new() -> Self {
        let lp = kaiser_lowpass(LP_TAPS, 1450.0 / RATE, 7.0)
            .into_iter()
            .map(|v| v as f32)
            .collect();
        let mut d = HamdrmDecoder {
            lp,
            lp_hist: Vec::new(),
            lp_pos: 0,
            n_mix: 0,
            bb: Vec::new(),
            bb_base: 0,
            state: 0,
            mode: 0,
            g: Geometry::new(1, 1),
            ffts: (0..MODES)
                .map(|m| crate::common::FftC::new(Geometry::new(m, 1).tu))
                .collect(),
            sym_start: 0,
            cfo: 0.0,
            sym_idx: 0,
            sync_tries: 0,
            misses: 0,
            frame: Vec::new(),
            cp_acc: [Complex32::default(); 5],
            lock_no: 0,
            heard_this_lock: false,
            layouts: HashMap::new(),
            tel: Tel::default(),
            files: BTreeMap::new(),
            cur: None,
            order: 0,
            next_file_id: 1,
            log: Vec::new(),
            finished: Vec::new(),
        };
        d.reset_signal();
        d
    }

    pub(super) fn reset_signal(&mut self) {
        self.lp_hist = vec![Complex32::default(); 2 * LP_TAPS];
        self.lp_pos = 0;
        self.n_mix = 0;
        self.bb.clear();
        self.bb_base = 0;
        self.state = 0;
        self.misses = 0;
    }

    pub fn reset(&mut self) {
        self.reset_signal();
        self.tel.state = 0;
        self.heard_this_lock = false;
    }

    pub(super) fn layout_of(
        &mut self,
        m: usize,
        occ: usize,
        qam: usize,
        prot: usize,
    ) -> Arc<Layout> {
        let key = ((m * 2 + occ) * 3 + qam) * 2 + prot;
        self.layouts
            .entry(key)
            .or_insert_with(|| Arc::new(Layout::new(m, occ, qam, prot)))
            .clone()
    }

    /// Complex baseband at 12 kHz, the dial frequency at 0 Hz.
    pub fn feed(&mut self, iq: &[Complex32]) {
        let w = 2.0 * PI * CENTRE_HZ / RATE;
        for &v in iq {
            let v = if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                v
            } else {
                Complex32::default()
            };
            let ph = (w * self.n_mix as f64) % (2.0 * PI);
            self.n_mix += 1;
            let m = v * Complex32::new(ph.cos() as f32, -ph.sin() as f32);
            self.lp_hist[self.lp_pos] = m;
            self.lp_hist[self.lp_pos + LP_TAPS] = m;
            self.lp_pos += 1;
            if self.lp_pos >= LP_TAPS {
                self.lp_pos = 0;
            }
            let hv = &self.lp_hist[self.lp_pos..self.lp_pos + LP_TAPS];
            let mut s = Complex32::default();
            for (x, &t) in hv.iter().zip(self.lp.iter().rev()) {
                s += x * t;
            }
            self.bb.push(s);
        }
        self.run();
        let keep = if self.state == 0 {
            0
        } else {
            self.sym_start - self.bb_base - 400
        };
        if keep > 8192 {
            self.bb.drain(..keep as usize);
            self.bb_base += keep;
        }
    }

    pub(super) fn at(&self, a: i64) -> Complex32 {
        self.bb
            .get((a - self.bb_base) as usize)
            .copied()
            .unwrap_or_default()
    }
    pub(super) fn bb_end(&self) -> i64 {
        self.bb_base + self.bb.len() as i64
    }

    pub(super) fn cp_corr(&self, a: i64) -> Complex32 {
        let g = self.g;
        (0..g.tg as i64)
            .map(|i| self.at(a + i) * self.at(a + i + g.tu as i64).conj())
            .sum()
    }

    /// False when there is not enough signal buffered to look.
    pub(super) fn search(&mut self) -> bool {
        let max_l = (0..MODES)
            .map(|m| Geometry::new(m, 1).symbol_len())
            .max()
            .unwrap_or(320);
        let need = (SEARCH_SYMBOLS + 1) * max_l + 8;
        if self.bb.len() < need {
            return false;
        }
        let mut best = 0f32;
        let mut found: Option<(usize, usize, Complex32)> = None;
        let (mut p, mut e) = (Vec::new(), Vec::new());
        for m in 0..MODES {
            let gg = Geometry::new(m, 1);
            let lm = gg.symbol_len();
            let span = SEARCH_SYMBOLS * lm + gg.tg;
            p.clear();
            e.clear();
            p.push(Complex32::default());
            e.push(0f32);
            for i in 0..span {
                let (a, b) = (self.bb[i], self.bb[i + gg.tu]);
                p.push(p[i] + a * b.conj());
                e.push(e[i] + 0.5 * (a.norm_sqr() + b.norm_sqr()));
            }
            for d in 0..lm {
                let mut s = Complex32::default();
                let mut en = 0f32;
                for k in 0..SEARCH_SYMBOLS - 1 {
                    let a = d + k * lm;
                    s += p[a + gg.tg] - p[a];
                    en += e[a + gg.tg] - e[a];
                }
                if en.is_nan() || en <= 1e-12 {
                    continue;
                }
                let c = s.norm() / en;
                if c > best {
                    best = c;
                    found = Some((m, d, s));
                }
            }
        }
        if let Some((m, d, s)) = found.filter(|_| best > SEARCH_MIN) {
            self.mode = m;
            self.g = Geometry::new(m, 1);
            self.sym_start = self.bb_base + d as i64;
            self.cfo = -s.arg() as f64 * RATE / (2.0 * PI * self.g.tu as f64);
            self.state = 1;
            self.sync_tries = 0;
            self.frame = vec![Vec::new(); self.g.ns];
            return true;
        }
        let drop = (4 * max_l).min(self.bb.len());
        self.bb.drain(..drop);
        self.bb_base += drop as i64;
        true
    }

    /// Carriers kmin .. kmax of the symbol starting at `a`, the frequency error taken out.
    pub(super) fn symbol(&mut self, a: i64) -> Vec<Complex32> {
        let g = self.g;
        let back = g.tg / 4;
        let w0 = a + (g.tg - back) as i64;
        let dw = -2.0 * PI * self.cfo / RATE;
        let mut x: Vec<Complex32> = (0..g.tu as i64)
            .map(|i| {
                let ph = (dw * (w0 + i) as f64) % (2.0 * PI);
                self.at(w0 + i) * Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        self.ffts[self.mode].forward(&mut x);
        (g.kmin..=g.kmax)
            .map(|k| {
                // the window starts `back` samples early: undo its phase slope
                let sp = 2.0 * PI * k as f64 * back as f64 / g.tu as f64;
                x[(k + g.tu as i32) as usize % g.tu]
                    * Complex32::new(sp.cos() as f32, sp.sin() as f32)
            })
            .collect()
    }

    /// How well the symbol matches the reference symbol moved by q carriers (differential: a timing slope does not matter).
    pub(super) fn ref_corr(&self, y: &[Complex32], q: i32) -> f32 {
        let g = self.g;
        let mut s = Complex32::default();
        let mut e = 0f32;
        for k in g.fmin..g.fmax {
            let i0 = k + q - g.kmin;
            let i1 = i0 + 1;
            if i0 < 0 || i1 as usize >= y.len() {
                continue;
            }
            let d = y[i0 as usize] * y[i1 as usize].conj();
            s += d * (ref_cell(k) * ref_cell(k + 1).conj()).conj();
            e += d.norm();
        }
        if e > 1e-20 { s.norm() / e } else { 0.0 }
    }

    pub(super) fn lost(&mut self) {
        if self.heard_this_lock
            && let Some(f) = self.cur.and_then(|c| self.files.get(&c))
            && !f.done
        {
            if f.last.is_some_and(|l| f.have_n == l + 1) && f.header.is_none() {
                // the header never came: the body alone
                let c = self.cur.unwrap_or(0);
                self.finish(c);
            } else {
                let mut miss = Vec::new();
                for (i, s) in f.segs.iter().enumerate() {
                    if s.is_none() {
                        miss.push(i.to_string());
                    }
                }
                let listed = miss.len();
                miss.truncate(24);
                let name = f
                    .header
                    .as_ref()
                    .map(|h| h.name.as_str())
                    .filter(|n| !n.is_empty())
                    .unwrap_or("file");
                let mut m = format!(
                    "transmission ended, {name}: {} of {} segments",
                    f.have_n,
                    f.last.map_or("?".to_string(), |l| (l + 1).to_string())
                );
                if listed > 0 {
                    m += &format!(
                        ", missing {}{} (a repeat fills them in)",
                        miss.join(", "),
                        if listed > 24 { ", ..." } else { "" }
                    );
                }
                self.log.push(m);
            }
        }
        self.state = 0;
        // the search goes on from here (the C++ searched the buffer from its start again, found the frame it had just
        // decoded and decoded it again, for ever)
        let drop = (self.sym_start - self.bb_base).clamp(0, self.bb.len() as i64);
        self.bb.drain(..drop as usize);
        self.bb_base += drop;
        self.tel.state = if self.heard_this_lock || self.tel.state == 2 {
            2
        } else {
            0
        };
        self.heard_this_lock = false;
    }

    pub(super) fn run(&mut self) {
        loop {
            if self.state == 0 {
                if !self.search() {
                    return;
                }
                if self.state == 0 {
                    continue;
                }
            }
            let l = self.g.symbol_len() as i64;
            if self.sym_start + l + 4 > self.bb_end() || self.sym_start - 4 < self.bb_base {
                if self.sym_start - 4 < self.bb_base {
                    self.sym_start += l; // only at the very start of the buffer
                    continue;
                }
                return;
            }
            if self.state == 1 {
                let y = self.symbol(self.sym_start);
                let (mut best, mut bq) = (0f32, 0);
                for q in -3..=3 {
                    let c = self.ref_corr(&y, q);
                    if c > best {
                        best = c;
                        bq = q;
                    }
                }
                if best > REF_MIN {
                    self.cfo += bq as f64 * self.g.spacing;
                    let y = self.symbol(self.sym_start);
                    self.state = 2;
                    self.sym_idx = 0;
                    self.misses = 0;
                    self.frame[0] = y;
                    self.cp_acc = [Complex32::default(); 5];
                    self.lock_no += 1;
                    self.tel.state = 1;
                    self.tel.mode = Some(self.mode);
                } else {
                    self.sync_tries += 1;
                    if self.sync_tries > 2 * self.g.ns + 4 {
                        // the search starts again from here
                        self.state = 0;
                        let drop = (self.sym_start - self.bb_base).clamp(0, self.bb.len() as i64);
                        self.bb.drain(..drop as usize);
                        self.bb_base += drop;
                        continue;
                    }
                }
                self.sym_start += l;
                continue;
            }
            // locked
            if self.sym_idx + 1 == self.g.ns {
                // the next symbol should be the reference symbol: first the timing and the frequency from the frame just done
                let mut bd = 2;
                for d in 0..5 {
                    if self.cp_acc[d].norm() > self.cp_acc[bd].norm() * 1.05 {
                        bd = d;
                    }
                }
                let meas = -self.cp_acc[2].arg() as f64 * RATE / (2.0 * PI * self.g.tu as f64);
                let sp = self.g.spacing;
                let mut r = meas - self.cfo;
                r -= sp * (r / sp).round();
                if self.cp_acc[2].norm() > 0.0 && r.is_finite() {
                    self.cfo += 0.5 * r;
                }
                if bd != 2 {
                    self.sym_start += if bd < 2 { -1 } else { 1 };
                }
                self.cp_acc = [Complex32::default(); 5];
                if self.sym_start + l + 4 > self.bb_end() {
                    return;
                }
                let y = self.symbol(self.sym_start);
                if self.ref_corr(&y, 0) < REF_KEEP {
                    self.misses += 1;
                    if self.misses >= 2 {
                        self.lost();
                        continue;
                    }
                } else {
                    self.misses = 0;
                }
                self.sym_idx = 0;
                self.frame[0] = y;
            } else {
                let y = self.symbol(self.sym_start);
                self.sym_idx += 1;
                self.frame[self.sym_idx] = y;
                for d in 0..5 {
                    self.cp_acc[d] += self.cp_corr(self.sym_start + d as i64 - 2);
                }
                if self.sym_idx + 1 == self.g.ns {
                    self.decode_frame();
                }
            }
            self.sym_start += l;
        }
    }

    /// The channel of symbol s on carriers lo .. hi: the reference symbol's estimate times the pilot correction.
    pub(super) fn channel(
        &self,
        h: &[Complex32],
        s: usize,
        lo: i32,
        hi: i32,
        out: &mut Vec<Complex32>,
    ) {
        let g = self.g;
        let y = &self.frame[s];
        let mut pk = Vec::new();
        let mut pg = Vec::new();
        for k in lo..=hi {
            if !is_pilot(s, k) {
                continue;
            }
            let i = (k - g.kmin) as usize;
            let r = h[i] * pilot_value(s, k);
            let n = r.norm_sqr();
            pk.push(k);
            pg.push(if n > 1e-20 {
                y[i] * r.conj() / n
            } else {
                Complex32::new(1.0, 0.0)
            });
        }
        out.clear();
        out.resize(g.width(), Complex32::default());
        let mut j = 0;
        for k in lo..=hi {
            let c = if pk.is_empty() {
                Complex32::new(1.0, 0.0)
            } else {
                while j < pk.len() && pk[j] < k {
                    j += 1;
                }
                if j == 0 {
                    pg[0]
                } else if j == pk.len() {
                    pg[pk.len() - 1]
                } else {
                    let t = (k - pk[j - 1]) as f32 / (pk[j] - pk[j - 1]) as f32;
                    pg[j - 1] * (1.0 - t) + pg[j] * t
                }
            };
            let i = (k - g.kmin) as usize;
            out[i] = h[i] * c;
        }
    }

    pub(super) fn equalised(&self, hs: &[Complex32], s: usize, k: i32) -> (Complex32, f32) {
        let i = (k - self.g.kmin) as usize;
        let h = hs[i];
        let n = h.norm_sqr();
        if n > 1e-20 && n.is_finite() {
            (self.frame[s][i] * h.conj() / n, n)
        } else {
            (Complex32::default(), 0.0)
        }
    }
}
