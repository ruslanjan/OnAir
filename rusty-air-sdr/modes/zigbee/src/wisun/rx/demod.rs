// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Wi-SUN FAN monitor. Port of core/src/wisun/wisun_rx.cpp.
//
// A polyphase filter bank cuts the input into bins of about 300 kHz (each at twice the bin rate). A burst detector per bin
// (smoothed power against a slow floor) collects each burst with some look-back; at its end the burst is demodulated on every
// band-plan channel of that bin, at every FSK mode the channel carries (fastest first): mixed to the channel, low-pass filtered,
// FM-discriminated, the 0101 preamble and the start-of-frame delimiter searched at eight sample phases, then the PHR and the
// PSDU sliced with a decision-directed level and timing. PN9 de-whitening, the FCS (a 4-octet FCS with up to 14 weak bits
// flipped by syndrome search) and the MAC / Wi-SUN IE parser (rust/rusty_air_sdr_wisun). One decode per frame; tables of frames, PANs,
// nodes and links. Everything runs in input order (no worker thread), so any block split gives the same decodes.

use super::*;

pub(super) fn check32(p: &[u8]) -> u32 {
    let n = p.len();
    phy::crc32(&p[..n - 4]) ^ u32::from_le_bytes([p[n - 4], p[n - 3], p[n - 2], p[n - 1]])
}

/// Up to CHASE of the least reliable bits flipped: the combination whose CRC syndrome cancels the frame's.
pub(super) fn chase(p: &mut [u8], rel: &[f32]) -> bool {
    if p.len() < 5 {
        return false;
    }
    let s0 = check32(p);
    let mut idx: Vec<usize> = (0..rel.len()).collect();
    idx.sort_by(|&a, &b| rel[a].total_cmp(&rel[b]));
    let k = CHASE.min(idx.len());
    let mut e = [0u32; CHASE];
    for j in 0..k {
        let q = idx[j];
        p[q >> 3] ^= 1 << (q & 7);
        e[j] = check32(p) ^ s0;
        p[q >> 3] ^= 1 << (q & 7);
    }
    let mut acc = s0;
    let mut mask = 0u32;
    for gc in 1u32..(1 << k) {
        let j = gc.trailing_zeros() as usize;
        acc ^= e[j];
        mask ^= 1 << j;
        if acc == 0 {
            for (i, &q) in idx.iter().enumerate().take(k) {
                if mask >> i & 1 != 0 {
                    p[q >> 3] ^= 1 << (q & 7);
                }
            }
            return true;
        }
    }
    false
}

pub(super) fn at(g: &[f32], t: f64) -> f32 {
    if g.is_empty() {
        return 0.0;
    }
    if t < 0.0 {
        return g[0];
    }
    let i = t as usize;
    if i + 1 >= g.len() {
        return g[g.len() - 1];
    }
    let fr = (t - i as f64) as f32;
    g[i] * (1.0 - fr) + g[i + 1] * fr
}

/// g: f smoothed over L samples (trailing), from index `from` on.
pub(super) fn smooth(f: &[f32], g: &mut Vec<f32>, l: usize, from: usize) {
    g.resize(f.len(), 0.0);
    for i in from..f.len() {
        let a = (i + 1).saturating_sub(l);
        let s: f64 = f[a..=i].iter().map(|&v| v as f64).sum();
        g[i] = (s / l as f64) as f32;
    }
}

pub(super) fn extend(d: &mut Demod, r: &RateDef, buf: &[C32], to_out: usize) {
    let l = r.lp.len();
    while d.f.len() < to_out {
        let i = d.f.len() * r.decim;
        if i >= buf.len() {
            break;
        }
        while d.mixed.len() <= i {
            let x = buf[d.mixed.len()];
            let m = C64::new(x.re as f64, x.im as f64) * d.lo;
            d.mixed.push(C32::new(m.re as f32, m.im as f32));
            d.lo *= d.step;
            if d.mixed.len() & 1023 == 0 {
                d.lo /= d.lo.norm();
            }
        }
        let (mut re, mut im) = (0f32, 0f32);
        for k in 0..l.min(i + 1) {
            let x = d.mixed[i - k];
            re += r.lp[k] * x.re;
            im += r.lp[k] * x.im;
        }
        let z = C32::new(re, im);
        if d.have_prev {
            let w = z * d.z_prev.conj();
            d.f.push(w.im.atan2(w.re));
        } else {
            d.f.push(0.0);
        }
        d.z_prev = z;
        d.have_prev = true;
    }
}

pub(super) fn popc(v: u32) -> u32 {
    v.count_ones()
}

impl WisunReceiver {
    pub(super) fn sig_sec(&self) -> f64 {
        if self.rate > 0.0 {
            self.n_in as f64 / self.rate
        } else {
            0.0
        }
    }

    // ---------------------------------------------------------------- channeliser

    pub(super) fn pfb_frame(&mut self) {
        let m = self.m;
        for r in 0..m {
            let mut ur = 0f32;
            let mut ui = 0f32;
            for q in 0..TAPS_PER_BRANCH {
                let h = self.proto[q * m + r];
                ur += h * self.xr[self.x_pos + q * m + r];
                ui += h * self.xi[self.x_pos + q * m + r];
            }
            self.fb[r] = C32::new(ur, ui);
        }
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fb, &mut self.scratch);
        }
        let odd = self.frame & 1 == 1;
        let slot = (self.frame as usize % LOOK) * m;
        let primed = self.frame > 64;
        let learn = self.frame > 65;
        for k in 0..m {
            let sgn = if odd && k & 1 == 1 { -1.0 } else { 1.0 };
            let y = self.fb[k] * sgn;
            self.ring[slot + k] = y;
            let p = y.norm_sqr();
            let pa = &mut self.h_pavg[k];
            *pa += (p - *pa) * (1.0 / 16.0);
            let pa = *pa;
            let fl = self.h_floor[k];
            let f0 = if learn {
                fl + (pa - fl) * if pa < fl { 1.0 / 512.0 } else { 1.0 / 65536.0 }
            } else {
                pa
            };
            if !self.h_act[k] {
                self.h_floor[k] = f0;
            }
            let flag = self.h_act[k] || (primed && pa > self.h_floor[k].max(FLOOR_MIN) * 5.0);
            if flag && self.bins[k].used {
                self.bin_sample(k, y);
            }
        }
        self.frame += 1;
    }

    pub(super) fn bin_sample(&mut self, k: usize, y: C32) {
        let m = self.m;
        let frame = self.frame;
        if !self.bins[k].active {
            let mut buf = Vec::with_capacity(4096);
            for i in 0..LOOK as i64 {
                let idx = frame - (LOOK as i64 - 1) + i;
                if idx < 0 || idx <= self.bins[k].zero_up_to {
                    buf.push(C32::new(0.0, 0.0));
                } else {
                    buf.push(self.ring[(idx as usize % LOOK) * m + k]);
                }
            }
            let b = &mut self.bins[k];
            b.active = true;
            b.quiet = 0;
            b.buf = buf;
            b.start = frame - LOOK as i64 + 1;
            self.h_act[k] = true;
            return;
        }
        let quiet = self.h_pavg[k] < self.h_floor[k].max(FLOOR_MIN) * 2.5;
        let max_len = MAX_BURST_SEC * self.out_rate;
        let b = &mut self.bins[k];
        b.buf.push(y);
        if quiet {
            b.quiet += 1;
        } else {
            b.quiet = 0;
        }
        if b.quiet >= HANG || b.buf.len() as f64 > max_len {
            b.active = false;
            b.zero_up_to = frame;
            let job = Job {
                buf: std::mem::take(&mut b.buf),
                start: b.start,
                chans: b.chans.clone(),
            };
            self.h_act[k] = false;
            self.bursts += 1;
            self.decode(&job);
        }
    }

    // ---------------------------------------------------------------- demodulator

    pub(super) fn decode(&mut self, b: &Job) {
        for &ci in &b.chans {
            let rates = self.chans[ci].rates.clone();
            for pr in rates {
                if (b.buf.len() as f64) < 120.0 * self.out_rate / pr.bit_rate as f64 {
                    continue;
                }
                let Some(ri) = self
                    .rate_defs
                    .iter()
                    .position(|x| x.br == pr.bit_rate && x.h == pr.mod_index)
                else {
                    continue;
                };
                let mut d = Demod {
                    ri,
                    mixed: Vec::new(),
                    f: Vec::new(),
                    z_prev: C32::new(0.0, 0.0),
                    have_prev: false,
                    lo: C64::new(1.0, 0.0),
                    step: C64::from_polar(1.0, -2.0 * PI * self.chans[ci].off_hz / self.out_rate),
                };
                if self.try_rate(&mut d, b, ci) {
                    return;
                }
            }
        }
    }

    pub(super) fn try_rate(&mut self, d: &mut Demod, b: &Job, ci: usize) -> bool {
        let r = &self.rate_defs[d.ri];
        let sps = self.out_rate / r.decim as f64 / r.br as f64;
        extend(
            d,
            r,
            &b.buf,
            ((SEARCH_BITS + 40) as f64 * sps) as usize + r.lp.len() / r.decim + 1,
        );
        let l = (sps.floor() as usize).max(1);
        let mut g = Vec::new();
        smooth(&d.f, &mut g, l, 0);
        let mut best: Option<(f64, f64, bool)> = None;
        let win = 16.0 * sps;
        let mut cum = vec![0f64; g.len() + 1];
        for i in 0..g.len() {
            cum[i + 1] = cum[i] + g[i] as f64;
        }
        let mean_before = |t: f64| {
            let e = (t.max(0.0) as usize).min(g.len());
            let s = (t - win).max(0.0) as usize;
            if e > s {
                (cum[e] - cum[s]) / (e - s) as f64
            } else {
                0.0
            }
        };
        for ph in 0..PHASES {
            let mut reg = 0u64;
            let mut nb = 0;
            let mut t = (l as f64 - 1.0) / 2.0 + ph as f64 * sps / PHASES as f64;
            while t + 1.0 < g.len() as f64 && nb < SEARCH_BITS {
                let m = mean_before(t);
                reg = reg << 1 | (g[t as usize] as f64 > m) as u64;
                let this_t = t;
                t += sps;
                nb += 1;
                if nb <= 40 {
                    continue;
                }
                let pre = popc(((reg >> 16) & 0xFF_FFFF) as u32 ^ 0x55_5555) <= 1;
                if !pre {
                    continue;
                }
                let u = popc((reg & 0xFFFF) as u32 ^ SFD_UNCODED as u32) <= 1;
                let c = popc((reg & 0xFFFF) as u32 ^ SFD_CODED as u32) <= 1;
                if !u && !c {
                    continue;
                }
                let score: f64 = (0..32)
                    .map(|k| (at(&g, this_t - k as f64 * sps) as f64 - m).abs())
                    .sum();
                let better = match best {
                    None => true,
                    Some((bt, bs, _)) => {
                        this_t < bt - sps / 2.0 || ((this_t - bt).abs() <= sps / 2.0 && score > bs)
                    }
                };
                if better {
                    best = Some((this_t, score, c && !u));
                }
                break;
            }
        }
        let Some((t_sfd, _, coded)) = best else {
            return false;
        };
        if coded {
            self.fec += 1;
            return true;
        }
        self.frame_at(d, b, ci, g, sps, l, t_sfd)
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn frame_at(
        &mut self,
        d: &mut Demod,
        b: &Job,
        ci: usize,
        mut g: Vec<f32>,
        sps: f64,
        l: usize,
        t_sfd: f64,
    ) -> bool {
        let r = &self.rate_defs[d.ri];
        let br = r.br;
        let dec = r.decim;
        let mut off: f64 = (16..32)
            .map(|k| at(&g, t_sfd - k as f64 * sps) as f64)
            .sum::<f64>()
            / 16.0;
        let mut dev: f64 = (0..32)
            .map(|k| (at(&g, t_sfd - k as f64 * sps) as f64 - off).abs())
            .sum::<f64>()
            / 32.0;
        if dev <= 1e-6 || !dev.is_finite() {
            return false;
        }
        let more = |d: &mut Demod, g: &mut Vec<f32>, bits: usize, t: f64| {
            let to = (t + (bits + 4) as f64 * sps) as usize + r.lp.len() / dec + 1;
            if to <= g.len() {
                return;
            }
            let old = d.f.len();
            extend(d, r, &b.buf, to);
            smooth(&d.f, g, l, old);
        };
        let mut t = t_sfd;
        let mut prev = (SFD_UNCODED & 1) as i32;
        let mut err2 = 0.0;
        let mut nerr = 0;
        let mut read_bit = |g: &[f32], t: &mut f64, off: &mut f64, dev: &mut f64| -> (u8, f32) {
            *t += sps;
            let s = at(g, *t) as f64 - *off;
            let bit = (s > 0.0) as i32;
            if bit != prev {
                let mid = (at(g, *t - sps / 2.0) as f64 - *off) / *dev;
                let e = mid.clamp(-1.0, 1.0) * if bit == 1 { 1.0 } else { -1.0 };
                *t -= 0.12 * e * sps / 2.0;
            }
            let rr = s.abs() - *dev;
            err2 += rr * rr;
            nerr += 1;
            *off += 0.01 * (s - if bit == 1 { *dev } else { -*dev });
            *dev += 0.01 * (s.abs() - *dev);
            prev = bit;
            (bit as u8, (s.abs() / *dev) as f32)
        };
        more(d, &mut g, 16, t);
        let mut phr_bits = 0u16;
        for _ in 0..16 {
            phr_bits = phr_bits << 1 | read_bit(&g, &mut t, &mut off, &mut dev).0 as u16;
        }
        let phr = phy::parse_phr(phr_bits);
        let fcs2 = phr.fcs2 != 0;
        let fcs_len = if fcs2 { 2 } else { 4 };
        let ms = phr.mode_switch != 0;
        if phr.length < fcs_len + 3 {
            if ms {
                self.mode_switches += 1;
            }
            return ms;
        }
        let len = phr.length as usize;
        more(d, &mut g, len * 8, t);
        if (t + (len * 8 + 1) as f64 * sps) as usize > g.len() {
            if ms {
                self.mode_switches += 1;
            }
            return ms;
        }
        let mut psdu = vec![0u8; len];
        let mut rel = vec![0f32; len * 8];
        for k in 0..len * 8 {
            let (bit, rl) = read_bit(&g, &mut t, &mut off, &mut dev);
            psdu[k >> 3] |= bit << (k & 7);
            rel[k] = rl;
        }
        if phr.whitened != 0 {
            phy::whiten(&mut psdu);
        }
        if !phy::fcs_ok(&psdu, fcs2) {
            if fcs2 || !chase(&mut psdu, &rel) {
                if ms {
                    self.mode_switches += 1;
                    return true;
                }
                self.bad += 1;
                return false;
            }
            self.corrected += 1;
        }
        let i0 = (t_sfd - 48.0 * sps) * dec as f64;
        let i1 = t * dec as f64;
        let (mut pw, mut np) = (0.0, 0usize);
        let lo = i0.max(0.0) as usize;
        let hi = (i1.max(0.0) as usize).min(b.buf.len());
        for x in b.buf.iter().take(hi).skip(lo) {
            pw += x.norm_sqr() as f64;
            np += 1;
        }
        let rssi = (10.0 * (pw / np.max(1) as f64 + 1e-20).log10()) as f32;
        let snr = if nerr > 0 && err2 > 0.0 {
            10.0 * (dev * dev / (err2 / nerr as f64)).log10()
        } else {
            40.0
        };
        let cfo = off * self.out_rate / dec as f64 / (2.0 * PI);
        let sec = (b.start as f64 + i0) / self.out_rate;
        let crc = phy::crc32(&psdu);
        if self
            .recent
            .iter()
            .any(|&(s, c)| c == crc && (s - sec).abs() < 0.003)
        {
            return true;
        }
        self.recent.push((sec, crc));
        if self.recent.len() > 64 {
            self.recent.remove(0);
        }
        self.snr_avg = if self.ok == 0 {
            snr
        } else {
            0.8 * self.snr_avg + 0.2 * snr
        };
        self.accept(&psdu, fcs2, ci, br, rssi, snr as f32, sec, cfo);
        true
    }
}
