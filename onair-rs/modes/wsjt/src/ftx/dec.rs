// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Dec<'_> {
    pub(super) fn deep_on(&self) -> bool {
        self.s.mode != Mode::Wspr
    }

    pub(super) fn run(&mut self) -> Vec<FtxDecode> {
        let mut out: Vec<FtxDecode> = Vec::new();
        let mut raw: Vec<[u8; 7]> = Vec::new();
        let mut seen: HashSet<String> = HashSet::new();
        let sym_sec = spec(self.s.mode).sym_sec;
        let stages = if self.deep_on() { 2 } else { 1 };
        for stage in 0..stages {
            self.deep = stage == 1;
            for pass in 0..self.l.passes {
                self.big_fft();
                self.spectrogram();
                self.tone_sums();
                let mut found = 0;
                for mir in 0..if self.s.mirrored && self.s.mode != Mode::Wspr {
                    2
                } else {
                    1
                } {
                    let mir = mir == 1;
                    let cands = self.candidates(mir);
                    for c in cands {
                        if self.deep && self.near_decoded(&c, mir, &out) {
                            continue;
                        }
                        let tries = if self.deep && self.l.nt == 4 {
                            NUDGES
                        } else {
                            1
                        };
                        let mut got = None;
                        for k in 0..tries {
                            self.nudge = if k == 0 {
                                0.0
                            } else {
                                (k.div_ceil(2)) as f64
                                    * NUDGE_STEP
                                    * if k % 2 == 1 { 1.0 } else { -1.0 }
                            };
                            got = self.try_candidate(&c, mir);
                            if got.is_some() {
                                break;
                            }
                        }
                        self.nudge = 0.0;
                        let Some(f) = got else { continue };
                        let same = seen.contains(&f.d.msg)
                            || out.iter().any(|o| {
                                o.mirrored == f.d.mirrored
                                    && f64::from((o.hz - f.d.hz).abs()) < 1.5 * self.l.sp
                                    && f64::from((o.dt - f.d.dt).abs()) < 2.0 * sym_sec
                            });
                        self.subtract(&f.tones, f.f0, f.start, mir);
                        if same {
                            continue;
                        }
                        seen.insert(f.d.msg.clone());
                        let mut d = f.d;
                        d.pass = (pass + stage * self.l.passes) as u32;
                        out.push(d);
                        raw.push(f.raw);
                        found += 1;
                    }
                }
                if found == 0 && (stage == 0 || pass > 0) {
                    break;
                }
            }
        }
        // hashed calls heard later in the slot
        if self.s.mode == Mode::Wspr {
            for (d, r) in out.iter_mut().zip(&raw) {
                if d.msg.starts_with("<...>")
                    && let Some((m, _)) = wsprmsg::unpack(r, &mut self.st.wspr_hash)
                {
                    let (c, g) = wsprmsg::call_grid(&m);
                    d.msg = m;
                    d.call = c;
                    d.grid = g;
                }
            }
        }
        out
    }

    pub(super) fn near_decoded(&self, c: &Cand, mir: bool, out: &[FtxDecode]) -> bool {
        let sp = spec(self.s.mode);
        let hz = c.bin as f64 * self.bin_hz;
        let dt = self.x0 + (c.frame * (self.l.nsps / 4)) as f64 / self.l.rate - sp.t0;
        out.iter().any(|o| {
            o.mirrored == mir
                && (f64::from(o.hz) - hz).abs() < 0.75 * self.l.sp
                && (f64::from(o.dt) - dt).abs() < 1.5 * sp.sym_sec
        })
    }

    pub(super) fn big_fft(&mut self) {
        let n = self.x.len().next_power_of_two();
        self.n_big = n;
        self.big.clear();
        self.big
            .extend(self.x.iter().map(|&v| Complex32::new(v, 0.0)));
        self.big.resize(n, Complex32::default());
        dsp::fft(&mut self.big);
        self.df = self.l.rate / n as f64;
    }

    pub(super) fn spectrogram(&mut self) {
        let nfft = 2 * self.l.nsps;
        let hop = self.l.nsps / 4;
        self.bin_hz = self.l.rate / nfft as f64;
        self.b_lo = (150.0 / self.bin_hz).floor() as i64;
        let b_hi = ((3000.0 + self.l.nt as f64 * self.l.sp) / self.bin_hz).ceil() as i64;
        let sg = dsp::spectrogram(&self.x, nfft, hop, self.b_lo, b_hi + 1, false);
        self.nb = sg.n_bins;
        self.nf = sg.frames;
        self.p = sg.p;
    }

    pub(super) fn tone_sums(&mut self) {
        for m in 0..2 {
            self.a[m] = vec![0.0; self.nf * self.nb];
            if self.s.mode == Mode::Wspr {
                continue;
            }
            let st: i64 = if m == 1 { -2 } else { 2 };
            for f in 0..self.nf {
                let row = &self.p[f * self.nb..(f + 1) * self.nb];
                for b in 0..self.nb {
                    let mut a = 0.0;
                    for t in 0..self.l.nt as i64 {
                        let bb = b as i64 + st * t;
                        if bb >= 0 && (bb as usize) < self.nb {
                            a += row[bb as usize];
                        }
                    }
                    self.a[m][f * self.nb + b] = a;
                }
            }
        }
    }

    pub(super) fn pw(&self, fr: usize, b: i64) -> f32 {
        if fr >= self.nf || b < 0 || b as usize >= self.nb {
            0.0
        } else {
            self.p[fr * self.nb + b as usize]
        }
    }

    /// Sync score of a transmission starting at frame fr with tone 0 at (relative) bin b.
    pub(super) fn score(&self, fr: usize, b: i64, mir: bool) -> f32 {
        let s: i64 = if mir { -2 } else { 2 };
        if self.s.mode == Mode::Wspr {
            let (mut good, mut all) = (0f64, 0f64);
            for &(k, t) in &self.l.sync {
                let f = fr + 4 * k;
                if f >= self.nf {
                    break;
                }
                let p0 = f64::from(self.pw(f, b));
                let p1 = f64::from(self.pw(f, b + s));
                let p2 = f64::from(self.pw(f, b + 2 * s));
                let p3 = f64::from(self.pw(f, b + 3 * s));
                let (on, off) = if t != 0 {
                    (p1 + p3, p0 + p2)
                } else {
                    (p0 + p2, p1 + p3)
                };
                good += on - off;
                all += on + off;
            }
            return if all > 0.0 { (good / all) as f32 } else { 0.0 };
        }
        let a = &self.a[usize::from(mir)];
        let (mut syn, mut all, mut n) = (0f64, 0f64, 0usize);
        // the power of each Costas group: a start where only some groups fall on the signal (the others on silence or a
        // weak noise floor) is a partial match, however clean (fix: strong FT4 signals were found seconds off and lost)
        let groups = if self.l.nt == 8 { 3 } else { 4 };
        let per = (self.l.sync.len() / groups).max(1);
        let mut g_all = [0f64; 4];
        for (i, &(k, t)) in self.l.sync.iter().enumerate() {
            let f = fr + 4 * k;
            if f >= self.nf {
                continue;
            }
            let v = if b < 0 || b as usize >= self.nb {
                0.0
            } else {
                f64::from(a[f * self.nb + b as usize])
            };
            all += v;
            g_all[(i / per).min(3)] += v;
            syn += f64::from(self.pw(f, b + s * t as i64));
            n += 1;
        }
        if n < self.l.sync.len() / 2 || all <= syn {
            return 0.0;
        }
        let g_max = g_all[..groups].iter().fold(0f64, |m, &v| m.max(v));
        let present = g_all[..groups]
            .iter()
            .filter(|&&v| v >= 0.25 * g_max)
            .count() as f64
            / groups as f64;
        (syn / ((all - syn) / (self.l.nt - 1) as f64) * present * present) as f32
    }

    pub(super) fn candidates(&self, mir: bool) -> Vec<Cand> {
        let hop = (self.l.nsps / 4) as f64;
        let sp = spec(self.s.mode);
        let t_nom = sp.t0 - self.x0;
        if self.nf == 0 {
            return Vec::new();
        }
        let f0 = ((t_nom + self.s.dt_min) * self.l.rate / hop)
            .floor()
            .max(0.0) as i64;
        let f1 =
            (((t_nom + self.s.dt_max) * self.l.rate / hop).ceil() as i64).min(self.nf as i64 - 1);
        let width = (self.l.nt - 1) as f64 * self.l.sp;
        let low_hz = if mir {
            self.s.f_lo + width
        } else {
            self.s.f_lo
        };
        let high_hz = self.s.f_hi;
        let b0 = ((low_hz / self.bin_hz).ceil() as i64 - self.b_lo).max(0);
        let b1 = ((high_hz / self.bin_hz).floor() as i64 - self.b_lo).min(self.nb as i64 - 1);
        if f1 < f0 || b1 < b0 {
            return Vec::new();
        }
        let nbs = (b1 - b0 + 1) as usize;
        let mut best = vec![0f32; nbs];
        let mut best_f = vec![f0 as usize; nbs];
        for b in b0..=b1 {
            for f in f0..=f1 {
                let s = self.score(f as usize, b, mir);
                if s > best[(b - b0) as usize] {
                    best[(b - b0) as usize] = s;
                    best_f[(b - b0) as usize] = f as usize;
                }
            }
        }
        let mut srt = best.clone();
        let h = srt.len() / 2;
        srt.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
        let med = srt[h];
        let thr = if self.s.mode == Mode::Wspr {
            (med + 0.08).max(0.12)
        } else {
            (med * 1.15).max(SYNC_MIN)
        };
        // greedy suppression, strongest first: a bin within a tone of a stronger candidate at about the same start is the
        // same signal. (Fix: the plain +-2 bin peak test let a side lobe at another start hide the real signal next to
        // it, a chain of suppressions that lost about one FT4 decode in twenty at -10 dB.)
        let mut order: Vec<i64> = (b0..=b1)
            .filter(|&b| best[(b - b0) as usize].is_finite() && best[(b - b0) as usize] >= thr)
            .collect();
        order.sort_by(|&x, &y| {
            best[(y - b0) as usize]
                .total_cmp(&best[(x - b0) as usize])
                .then(x.cmp(&y))
        });
        let mut c: Vec<Cand> = Vec::new();
        for b in order {
            if c.len() >= self.l.max_cand {
                break;
            }
            let fr = best_f[(b - b0) as usize];
            let near = c.iter().any(|k| {
                (k.bin - self.b_lo - b).abs() <= 2 && (k.frame as i64 - fr as i64).abs() <= 6
            });
            if !near {
                c.push(Cand {
                    frame: fr,
                    bin: b + self.b_lo,
                    score: best[(b - b0) as usize],
                });
            }
        }
        c.sort_by(|a, b| b.score.total_cmp(&a.score));
        c.truncate(self.l.max_cand);
        c
    }

    /// The complex baseband around tone 0 at f0 (mirrored: conjugated, so that the tones go up), at rate / ndown.
    pub(super) fn baseband(&self, f0: f64, mir: bool) -> (Vec<Complex32>, i64) {
        let s = if mir { -1.0 } else { 1.0 };
        let fc = f0 + s * (self.l.nt - 1) as f64 * 0.5 * self.l.sp;
        let kc = (fc / self.df).round() as i64;
        let n2 = self.n_big / self.l.ndown;
        let mut y = vec![Complex32::default(); n2];
        let w1 = (self.l.nt as f64 * 0.5 + 1.0) * self.l.sp;
        let w2 = w1 + 1.5 * self.l.sp;
        let h = n2 as i64 / 2;
        for j in -h..h {
            let k = kc + j;
            if k < 0 || k >= self.n_big as i64 / 2 {
                continue;
            }
            let f = (j as f64 * self.df).abs();
            if f >= w2 {
                continue;
            }
            let tap = if f <= w1 {
                1.0
            } else {
                0.5 * (1.0 + (PI * (f - w1) / (w2 - w1)).cos())
            };
            y[((j + n2 as i64) % n2 as i64) as usize] = self.big[k as usize] * tap as f32;
        }
        dsp::ifft(&mut y);
        let g = 1.0 / self.n_big as f32;
        for v in &mut y {
            *v = if mir { v.conj() } else { *v } * g;
        }
        (y, kc)
    }

    pub(super) fn symbol(&self, y: &[Complex32], i: i64, w: &[Cd], nspsb: usize, z: &mut [Cd; 8]) {
        z.fill(Cd::new(0.0, 0.0));
        for n in 0..nspsb {
            let k = i + n as i64;
            if k < 0 || k as usize >= y.len() {
                continue;
            }
            let v = Cd::new(f64::from(y[k as usize].re), f64::from(y[k as usize].im));
            for c in 0..self.l.nt {
                z[c] += v * w[c * nspsb + n];
            }
        }
    }

    pub(super) fn twiddles(&self, base: f64, dfr: f64, nspsb: usize, fsb: f64) -> Vec<Cd> {
        let mut w = Vec::with_capacity(self.l.nt * nspsb);
        for c in 0..self.l.nt {
            for n in 0..nspsb {
                let ph = -2.0 * PI * (c as f64 * self.l.sp + base + dfr) * n as f64 / fsb;
                w.push(Cd::new(ph.cos(), ph.sin()));
            }
        }
        w
    }

    pub(super) fn sync_metric(&self, y: &[Complex32], tt: i64, w: &[Cd], nspsb: usize) -> f64 {
        let mut z = [Cd::new(0.0, 0.0); 8];
        let mut m = 0.0;
        for &(k, t) in &self.l.sync {
            self.symbol(y, tt + (k * nspsb) as i64, w, nspsb, &mut z);
            if self.s.mode == Mode::Wspr {
                m += z[t].norm_sqr() + z[t + 2].norm_sqr()
                    - z[1 - t].norm_sqr()
                    - z[3 - t].norm_sqr();
            } else {
                m += z[t].norm_sqr();
            }
        }
        m
    }

    /// LLRs from groups of n neighbouring data symbols added coherently (WSJT-X's nsym 2 / 3 metrics).
    pub(super) fn coherent_llr(&self, n: usize) -> [f32; LN] {
        let gray: &[u8] = if self.l.nt == 8 { &FT8_GRAY } else { &FT4_GRAY };
        let nd = self.l.data.len();
        let mut out = [0f32; LN];
        let mut bi = 0;
        let (mut sum, mut sum2) = (0f64, 0f64);
        let mut i = 0;
        while i < nd {
            let mut g = 1;
            while g < n && i + g < nd && self.l.data[i + g] == self.l.data[i + g - 1] + 1 {
                g += 1;
            }
            let nbits = g * self.l.bits;
            let combos = 1usize << nbits;
            let mut m1 = [-1e300f64; 12];
            let mut m0 = [-1e300f64; 12];
            for cmb in 0..combos {
                let mut acc = Cd::new(0.0, 0.0);
                for q in 0..g {
                    let v = (cmb >> ((g - 1 - q) * self.l.bits)) & (self.l.nt - 1);
                    acc += self.zc[self.l.data[i + q] * self.l.nt + gray[v] as usize];
                }
                let m = acc.norm();
                for b in 0..nbits {
                    let r = if (cmb >> (nbits - 1 - b)) & 1 != 0 {
                        &mut m1[b]
                    } else {
                        &mut m0[b]
                    };
                    if m > *r {
                        *r = m;
                    }
                }
            }
            for b in 0..nbits {
                let l = m1[b] - m0[b];
                if bi < LN {
                    out[bi] = l as f32;
                    bi += 1;
                }
                sum += l;
                sum2 += l * l;
            }
            i += g;
        }
        let bi_f = bi.max(1) as f64;
        let mean = sum / bi_f;
        let sd = (sum2 / bi_f - mean * mean).max(1e-30).sqrt();
        for v in out.iter_mut().take(bi) {
            *v = (2.83 * f64::from(*v) / sd).clamp(-25.0, 25.0) as f32;
        }
        out
    }

    pub(super) fn xor_rvec(&self, cw: &[u8]) -> [u8; 77] {
        let mut b = [0u8; 77];
        for i in 0..77 {
            b[i] = cw[i]
                ^ if self.s.mode == Mode::Ft8 {
                    0
                } else {
                    FT4_RVEC[i]
                };
        }
        b
    }

    /// A codeword found by OSD or with a-priori bits: only the plain QSO message types with no unknown hashed call.
    pub(super) fn plausible(&self, cw: &[u8], cq: bool) -> bool {
        let b = self.xor_rvec(cw);
        let i3 = (b[74] << 2) | (b[75] << 1) | b[76];
        if !(i3 == 1 || i3 == 2 || i3 == 4) {
            return false;
        }
        let m = crate::msg77::unpack77_with(&b, Some(&self.st.hash)).0;
        !m.is_empty() && !m.contains("<...>") && (!cq || m.starts_with("CQ "))
    }

    /// What a noise word decoded with the CQ bits assumed looks like, and a calling station never sends.
    pub(super) fn cq_shape_ok(&self, cw: &[u8]) -> bool {
        let b = self.xor_rvec(cw);
        if b[57] != 0 || b[58] != 0 {
            return false;
        }
        let g15 = b[59..74].iter().fold(0u32, |a, &v| (a << 1) | u32::from(v));
        if g15 >= 32400 {
            return false;
        }
        let m = unpack77(&b, None);
        if m.len() < 4 {
            return false;
        }
        let call = m[3..].split(' ').next().unwrap_or("");
        !call.is_empty() && !call.starts_with(['0', '1', 'Q']) && !call.contains('/')
    }
}
