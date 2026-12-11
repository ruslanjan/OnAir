// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Vdl2Rx {
    pub fn new() -> Vdl2Rx {
        let h2 = lowpass_taps_with((15e3 / FS1) as f32, (6e3 / FS1) as f32, Window::Blackman);
        let h3 = lowpass_taps_with((6.5e3 / FS1) as f32, (4e3 / FS1) as f32, Window::Blackman);
        // first stage: pass 15 kHz, stop where the alias of a neighbour would fall into the channel (105 - 15 kHz)
        let dec_taps = lowpass_taps_with(
            (52.5e3 / RATE) as f32,
            (75e3 / RATE) as f32,
            Window::Kaiser { atten_db: 60.0 },
        );
        Vdl2Rx {
            center: DEFAULT_CENTER,
            offset: 0.0,
            tune_err: 0.0,
            pending_tune: None,
            track: true,
            want: europe(),
            rebuild: true,
            ch: Vec::new(),
            h2,
            h3,
            dec_taps,
            n_in: 0,
            scratch: Vec::new(),
            reasm: Reassembler::default(),
            aircraft: Vec::new(),
            stations: Vec::new(),
            decodes: 0,
            fcs_bad: 0,
            rs_fixed: 0,
            last_good: -1e9,
            last_snr: 0.0,
            next_table: 0.0,
            dirty: false,
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    pub(super) fn setup(&mut self) {
        self.rebuild = false;
        let c = self.center + self.offset;
        let half = RATE * 0.4 - 12.5e3;
        self.ch = self
            .want
            .iter()
            .map(|&f| {
                let off = f - c;
                let in_band = off.abs() < half;
                Chan {
                    freq: f,
                    off,
                    in_band,
                    cz: Channelizer::new(
                        RATE,
                        FS1,
                        off + self.tune_err,
                        Some(self.dec_taps.clone()),
                    ),
                    x1: if in_band {
                        vec![Complex32::default(); RING]
                    } else {
                        Vec::new()
                    },
                    x2: if in_band {
                        vec![Complex32::default(); RING]
                    } else {
                        Vec::new()
                    },
                    n1: 0,
                    n2: 0,
                    floor: 0.0,
                    blk: 0.0,
                    blk_n: 0,
                    search_at: 0,
                    peak_on: false,
                    peak_m: 0.0,
                    peak_at: 0,
                    peak_end: 0,
                    peak_d: (0.0, 0.0),
                    peak_mirror: false,
                    state: 0,
                    b_at: 0,
                    b_cfo: 0.0,
                    b_mirror: false,
                    b_need: 0,
                    b_syms: 0,
                    info: ChanInfo::default(),
                }
            })
            .collect();
    }

    pub(super) fn retune(&mut self) {
        for k in &mut self.ch {
            let x1 = std::mem::take(&mut k.x1);
            let x2 = std::mem::take(&mut k.x2);
            let n = k.n1;
            k.cz = Channelizer::new(
                RATE,
                FS1,
                k.off + self.tune_err,
                Some(self.dec_taps.clone()),
            );
            k.x1 = x1;
            k.x2 = x2;
            k.n1 = n;
        }
    }

    // ---------------------------------------------------------------- sample path

    pub(super) fn push(k: &mut Chan, h2: &[f32], v: Complex32) {
        k.x1[(k.n1 & MASK) as usize] = v;
        k.n1 += 1;
        let l = h2.len() as u64;
        if k.n1 >= l {
            let i = k.n1 - 1 - l / 2;
            let b0 = k.n1 - l;
            let mut a2 = Complex32::default();
            for (j, &h) in h2.iter().enumerate() {
                a2 += k.x1[((b0 + j as u64) & MASK) as usize] * h;
            }
            k.x2[(i & MASK) as usize] = a2;
            k.n2 = i + 1;
            k.blk += a2.norm_sqr() as f64;
            k.blk_n += 1;
            if k.blk_n == 512 {
                let m = (k.blk / 512.0) as f32;
                if k.floor <= 0.0 {
                    k.floor = m;
                } else if m < k.floor {
                    k.floor = 0.7 * k.floor + 0.3 * m;
                } else {
                    k.floor *= 1.003;
                }
                k.blk = 0.0;
                k.blk_n = 0;
            }
        }
    }

    // ---------------------------------------------------------------- burst search

    pub(super) fn search(k: &mut Chan, h3_len: usize) {
        let span = (15.0 * T).ceil() as u64 + 1;
        const DET_THR: f32 = 0.56;
        while k.state == 0 && k.search_at + span < k.n2 {
            let t = k.search_at;
            if (t as f64) < 10.0 * T + h3_len as f64 {
                k.search_at += 1;
                continue;
            }
            if k.n2 - t > RING as u64 - 4096 {
                k.search_at = k.n2 - 1024;
                k.peak_on = false;
                continue;
            }
            let mut s = [Complex32::default(); PRE];
            let mut e = 0.0f64;
            for (q, sq) in s.iter_mut().enumerate() {
                *sq = k.x2[((t + (q as f64 * T).round() as u64) & MASK) as usize];
                e += sq.norm_sqr() as f64;
            }
            e /= PRE as f64;
            let (mut eh, mut et) = (0.0f64, 0.0f64);
            for q in 0..4 {
                eh += s[q].norm_sqr() as f64;
                et += s[PRE - 1 - q].norm_sqr() as f64;
            }
            let ener = k.floor > 0.0 && e > 3.0 * k.floor as f64 && eh.min(et) > 4.0 * 0.45 * e;
            let (m, d, mirror) = if ener {
                preamble_fit(&s, e)
            } else {
                (0.0, (0.0, 0.0), false)
            };
            if ener && m >= DET_THR && (!k.peak_on || m >= k.peak_m) {
                if !k.peak_on {
                    k.peak_end = t + ((PRE as f64 + 2.0) * T).ceil() as u64;
                }
                k.peak_on = true;
                k.peak_m = m;
                k.peak_at = t;
                k.peak_d = d;
                k.peak_mirror = mirror;
            }
            // the whole window is searched: a burst's own training sequence can follow a weaker find on its ramp or in the noise
            // before it (the C++ ended the window early when the metric dropped, and so kept the false find)
            if k.peak_on && t + 1 >= k.peak_end {
                k.peak_on = false;
                if k.peak_m >= DET_THR {
                    k.state = 1;
                    k.b_at = k.peak_at;
                    k.b_cfo = k.peak_d.1.atan2(k.peak_d.0) * SYMBOL_RATE / (2.0 * PI);
                    k.b_mirror = k.peak_mirror;
                    k.b_need = k.b_at + ((PRE as f64 + 10.0) * T).ceil() as u64 + h3_len as u64 + 8;
                    k.info.bursts += 1;
                }
            }
            k.search_at += 1;
        }
    }

    // ---------------------------------------------------------------- demodulation

    /// `n` samples from `a` on, filtered, with the carrier offset `cfo` taken off; mirrored when the burst is
    /// (`cfo` is then of the mirrored signal).
    pub(super) fn segment(k: &Chan, h3: &[f32], a: u64, n: usize, cfo: f64) -> Vec<Complex32> {
        let l = h3.len();
        let m = l / 2;
        let w = -2.0 * PI * cfo / FS1;
        let z: Vec<Complex32> = (0..n + l)
            .map(|i| {
                let idx = (a + i as u64).wrapping_sub(m as u64);
                let ph = w * (i as f64 - m as f64);
                let x = k.x1[(idx & MASK) as usize];
                let x = if k.b_mirror { x.conj() } else { x };
                x * Complex32::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        (0..n)
            .map(|i| {
                let mut acc = Complex32::default();
                for (j, &h) in h3.iter().enumerate() {
                    acc += z[i + j] * h;
                }
                acc
            })
            .collect()
    }

    pub(super) fn interp(y: &[Complex32], t: f64) -> Complex32 {
        let i = t.floor() as i64;
        let f = (t - i as f64) as f32;
        if i < 1 || i + 2 >= y.len() as i64 {
            return Complex32::default();
        }
        let i = i as usize;
        let (a, b, c, d) = (y[i - 1], y[i], y[i + 1], y[i + 2]);
        let c0 = -f * (f - 1.0) * (f - 2.0) / 6.0;
        let c1 = (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0;
        let c2 = -(f + 1.0) * f * (f - 2.0) / 2.0;
        let c3 = (f + 1.0) * f * (f - 1.0) / 6.0;
        a * c0 + b * c1 + c * c2 + d * c3
    }

    /// Demodulates `nsym` symbols after the training sequence; None when the training sequence does not fit well enough.
    pub(super) fn demod(k: &Chan, h3: &[f32], nsym: usize) -> Option<DemodOut> {
        let pre = 6.0;
        let a = k.b_at.checked_sub((pre * T).ceil() as u64)?;
        let n = ((pre + PRE as f64 + nsym as f64 + 3.0) * T).ceil() as usize;
        let y = Self::segment(k, h3, a, n, k.b_cfo);
        let t0 = (k.b_at - a) as f64;
        let refs: Vec<Complex32> = PREAMBLE
            .iter()
            .map(|&p| {
                let ph = p as f64 * PI / 4.0;
                Complex32::new(ph.cos() as f32, -ph.sin() as f32)
            })
            .collect();
        let (mut best_t, mut best_v) = (t0, -1.0f32);
        let mut d = -3.0;
        while d <= 3.0001 {
            let mut acc = Complex32::default();
            for (q, r) in refs.iter().enumerate() {
                acc += Self::interp(&y, t0 + d + q as f64 * T) * r;
            }
            if acc.norm_sqr() > best_v {
                best_v = acc.norm_sqr();
                best_t = t0 + d;
            }
            d += 0.125;
        }
        let mut z = [(0.0f64, 0.0f64); PRE];
        let mut e = 0.0;
        for (q, r) in refs.iter().enumerate() {
            let v = Self::interp(&y, best_t + q as f64 * T) * r;
            z[q] = (v.re as f64, v.im as f64);
            e += z[q].0 * z[q].0 + z[q].1 * z[q].1;
        }
        let mut dd = (0.0, 0.0);
        for q in 0..PRE - 1 {
            let p = cmul(z[q + 1], (z[q].0, -z[q].1));
            dd.0 += p.0;
            dd.1 += p.1;
        }
        let dr = dd.1.atan2(dd.0);
        let mut pp = (0.0, 0.0);
        for (q, zq) in z.iter().enumerate() {
            let p = cmul(*zq, ((-dr * q as f64).cos(), (-dr * q as f64).sin()));
            pp.0 += p.0;
            pp.1 += p.1;
        }
        if (dd.0 * dd.0 + dd.1 * dd.1).sqrt() < 0.5 * e {
            return None;
        }
        let amp = (pp.0 * pp.0 + pp.1 * pp.1).sqrt() / PRE as f64;
        let mut out = DemodOut {
            bits: Vec::with_capacity(nsym * 3),
            snr_db: 0.0,
            level_db: 0.0,
            cfo_hz: k.b_cfo + dr * SYMBOL_RATE / (2.0 * PI),
        };
        let (mut th, mut om, mut tau) = (pp.1.atan2(pp.0), dr, best_t);
        let (ka, kb, kt) = (0.12, 0.004, 0.02);
        let mut prev_idx = 0i32;
        let (mut sig, mut err2) = (0.0, 0.0);
        let mut prev_s = Self::interp(&y, tau - T);
        for q in 0..PRE + nsym {
            let tq = tau + q as f64 * T;
            let sv = Self::interp(&y, tq);
            let r = cmul((sv.re as f64, sv.im as f64), (th.cos(), -th.sin()));
            let idx = if q < PRE {
                PREAMBLE[q] as i32
            } else {
                ((r.1.atan2(r.0) / (PI / 4.0)).round() as i32).rem_euclid(8)
            };
            let dec = ((idx as f64 * PI / 4.0).cos(), (idx as f64 * PI / 4.0).sin());
            let c = cmul(r, (dec.0, -dec.1));
            let pe = c.1.atan2(c.0);
            om += kb * pe;
            th += om + ka * pe;
            sig += r.0 * r.0 + r.1 * r.1;
            err2 += (r.0 - amp * dec.0).powi(2) + (r.1 - amp * dec.1).powi(2);
            let mid = Self::interp(&y, tq - T * 0.5);
            let diff = prev_s - sv;
            let ge = (diff * mid.conj()).re as f64;
            if q > 2 {
                tau += (kt * ge / (amp * amp).max(1e-12)).clamp(-0.05, 0.05) * T * 0.1;
            }
            prev_s = sv;
            if q >= PRE {
                let stp = (idx - prev_idx).rem_euclid(8) as usize;
                let b = GRAY_BITS[stp];
                out.bits
                    .extend_from_slice(&[(b >> 2) & 1, (b >> 1) & 1, b & 1]);
            }
            prev_idx = idx;
        }
        if k.b_mirror {
            out.cfo_hz = -out.cfo_hz; // of the signal as received
        }
        out.snr_db = (10.0 * (sig.max(1e-12) / err2.max(1e-12)).log10()) as f32;
        out.level_db = (10.0 * (amp * amp).max(1e-20).log10()) as f32;
        Some(out)
    }

    pub(super) fn header(bits: &[u8]) -> Option<(u32, bool, rusty_air_sdr_vdl2::bits::Layout)> {
        if bits.len() < HEADER_BITS {
            return None;
        }
        let mut b = bits[..HEADER_BITS].to_vec();
        scramble(&mut b);
        let w = b.iter().fold(0u32, |w, &x| (w << 1) | x as u32);
        let h = header_decode(w);
        if !h.ok {
            return None;
        }
        let (l, ok) = layout(h.len);
        if !ok || l.blocks as usize > rusty_air_sdr_vdl2::burst::MAX_BLOCKS {
            return None;
        }
        Some((h.len, h.corrected, l))
    }

    pub(super) fn fail(k: &mut Chan, counted: bool) {
        if counted {
            k.info.bad += 1;
        }
        k.state = 0;
        k.search_at = k
            .search_at
            .max(k.b_at + ((PRE as f64 + 4.0) * T).ceil() as u64);
        k.peak_on = false;
    }

    /// The channel's state machine; returns the decoded messages of a finished burst.
    pub(super) fn step(&mut self, ci: usize, out: &mut Vec<(Msg, f64, f32, f32, f64, f64)>) {
        let h3 = std::mem::take(&mut self.h3);
        let k = &mut self.ch[ci];
        Self::search(k, h3.len());
        if k.state == 1 && k.n1 >= k.b_need {
            let hdr = Self::demod(k, &h3, 9).and_then(|o| Self::header(&o.bits));
            match hdr {
                None => Self::fail(k, false),
                Some((_, _, l)) => {
                    let bits = HEADER_BITS + 8 * (l.data_oct + l.fec_oct) as usize;
                    k.b_syms = bits.div_ceil(3);
                    k.b_need = k.b_at
                        + ((PRE + k.b_syms + 4) as f64 * T).ceil() as u64
                        + h3.len() as u64
                        + 8;
                    if (k.b_need - k.b_at) as f64 > RING as f64 - 8192.0 {
                        Self::fail(k, false);
                    } else {
                        k.state = 2;
                    }
                }
            }
        }
        if k.state == 2 && k.n1 >= k.b_need {
            let t_sec = k.b_at as f64 / FS1;
            let result = Self::demod(k, &h3, k.b_syms).and_then(|o| {
                let (len, corr, l) = Self::header(&o.bits)?;
                let mut b = o.bits.clone();
                scramble(&mut b);
                let body = b.get(HEADER_BITS..)?;
                if body.len() < 8 * (l.data_oct + l.fec_oct) as usize {
                    return None;
                }
                let mut data = vec![0u8; len as usize];
                let (n, fixed) = rusty_air_sdr_vdl2::burst::burst_data(body, &l, len, &mut data);
                let n = n?;
                data.truncate(n);
                Some((o, corr, fixed, data))
            });
            let Some((o, _corr, fixed, data)) = result else {
                Self::fail(k, true);
                self.h3 = h3;
                return;
            };
            let mut good = 0;
            let mut bad = 0;
            for f in crate::common::hdlc_frames(&data) {
                if f.len() < 11 || !rusty_air_sdr_vdl2::burst::fcs_ok(&f) {
                    bad += 1;
                    continue;
                }
                match parse_frame(&f[..f.len() - 2]) {
                    Some(m) => {
                        good += 1;
                        out.push((
                            m,
                            k.freq,
                            o.level_db,
                            o.snr_db,
                            o.cfo_hz + self.tune_err,
                            t_sec,
                        ));
                    }
                    None => bad += 1,
                }
            }
            self.fcs_bad += bad;
            if good == 0 {
                Self::fail(k, true);
                self.h3 = h3;
                return;
            }
            self.rs_fixed += fixed.max(0) as u64;
            k.info.good += 1;
            k.info.frames += good;
            k.info.last_heard = t_sec;
            k.info.level_db = o.level_db;
            k.info.snr_db = o.snr_db;
            k.info.cfo_hz = (o.cfo_hz + self.tune_err) as f32;
            self.last_good = t_sec;
            self.last_snr = o.snr_db;
            if self.track {
                self.pending_tune = Some(self.tune_err + 0.3 * o.cfo_hz.clamp(-6000.0, 6000.0));
            }
            k.state = 0;
            k.search_at = k.b_at + ((PRE + k.b_syms) as f64 * T).floor() as u64;
            k.peak_on = false;
        }
        self.h3 = h3;
    }

    // ---------------------------------------------------------------- bookkeeping

    pub(super) fn add_message(
        &mut self,
        m: Msg,
        freq: f64,
        lvl: f32,
        snr: f32,
        cfo: f64,
        t: f64,
        out: &mut RxOutput,
    ) {
        if m.acars && m.acars_crc_ok {
            match self.reasm.feed(m, t) {
                Fed::Held => {}
                Fed::Single(m) | Fed::Joined(m) => self.finish(*m, freq, lvl, snr, cfo, t, out),
            }
            return;
        }
        self.finish(m, freq, lvl, snr, cfo, t, out);
    }
}
