// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// IEEE 802.11-2020 clause 19 (HT, "802.11n") mixed-format PHY, one spatial stream, 20 MHz, BCC: what wfb-ng and OpenHD
// transmit. Reads L-SIG and HT-SIG and decodes MCS 0 - 7, long or short guard interval, at 20 Msps. Not decoded (counted as
// unsupported, never guessed): two or more streams, STBC, LDPC, 40 MHz, greenfield, A-MPDU. Port of core/src/xlink/ht_phy.cpp
// (the code, scrambler and Viterbi are the HaLow ones, the same clause 17 / 19 BCC).

use super::*;

impl HtRx {
    pub(super) fn feed_one(&mut self, x: Complex32) -> Option<()> {
        self.b.push(x);
        let m = self.n;
        self.n += 1;
        self.p += f64::from(x.norm_sqr());
        if m >= LAG {
            self.c += Self::c64(self.at(m - LAG)) * Self::c64(x).conj();
        }
        if m >= W {
            self.p -= f64::from(self.at(m - W).norm_sqr());
        }
        if m >= W + LAG {
            let (u, v) = (self.at(m - W - LAG), self.at(m - W));
            self.c -= Self::c64(u) * Self::c64(v).conj();
        }
        // the sliding sums are re-summed exactly now and then (they drift in floating point)
        self.since_resum += 1;
        if self.since_resum >= 1 << 16 && m >= W + LAG {
            self.since_resum = 0;
            self.p = (m - W + 1..=m)
                .map(|i| f64::from(self.at(i).norm_sqr()))
                .sum();
            self.c = (m - W + 1..=m)
                .map(|i| Self::c64(self.at(i - LAG)) * Self::c64(self.at(i)).conj())
                .sum();
        }
        if m < W + LAG + 2 || m < self.skip_until || self.pending || self.trig >= 0 {
            if self.trig < 0 {
                self.run = 0;
            }
            return None;
        }
        let met = if self.p > 1e-12 {
            self.c.norm_sqr() / (self.p * self.p)
        } else {
            0.0
        };
        self.floor_p = (self.floor_p * 1.0001).min(self.p);
        if met > THRESH && self.p > 2.5 * self.floor_p {
            if met > self.best_m {
                self.best_m = met;
                self.best_c = self.c;
            }
            self.run += 1;
            if self.run >= MIN_RUN {
                self.trig = m;
                self.st.triggers += 1;
                self.cfo_coarse = -self.best_c.arg() * RATE / (2.0 * PI * LAG as f64);
            }
        } else {
            self.run = 0;
            self.best_m = 0.0;
        }
        Some(())
    }

    pub(super) fn legacy_sym(&self, s: i64, pol_index: usize, quad: bool) -> [f32; 48] {
        let y = self.carriers(s + CP as i64, self.pcfo, self.pd, 26);
        let pol = pilot_polarity(pol_index);
        let mut acc = Complex64::default();
        for i in 0..4 {
            let j = (PILOT_K[i] + 26) as usize;
            acc += Self::c64(y[j] / self.h[j]) * f64::from(PILOT_BASE[i] * pol);
        }
        let a = acc.arg();
        let mut soft = [0f32; 48];
        for (j, &k) in legacy_data().iter().enumerate() {
            let i = (k + 26) as usize;
            let e = Self::c64(y[i] / self.h[i]) * Complex64::from_polar(1.0, -a);
            let w = self.h[i].norm_sqr() / self.havg;
            soft[j] = (if quad { e.im } else { e.re }) as f32 * w;
        }
        soft
    }

    pub(super) fn sync(&mut self) -> bool {
        let r0 = self.base.max(self.trig - 260);
        let r_end = (self.n - (N as i64 * 2 + 4)).min(r0 + SEARCH);
        if r_end <= r0 {
            self.st.no_sync += 1;
            return false;
        }
        let cnt = (r_end - r0) as usize + 2 * N + 4;
        let y: Vec<Complex32> = (0..cnt as i64)
            .map(|i| {
                if r0 + i < self.n {
                    self.rot(r0 + i, self.cfo_coarse, r0)
                } else {
                    Complex32::default()
                }
            })
            .collect();
        let nm = (r_end - r0) as usize;
        let mut mm = vec![0f32; nm];
        let mut mean = 0f64;
        for d in 0..nm {
            let mut a = Complex32::default();
            for i in 0..N {
                a += y[d + i] * self.ltf[i].conj();
            }
            mm[d] = a.norm();
            mean += f64::from(mm[d]);
        }
        mean /= nm as f64;
        let (mut bd, mut bv) = (0usize, 0f32);
        for d in 0..nm.saturating_sub(N) {
            let v = mm[d] + mm[d + N];
            if v > bv {
                bv = v;
                bd = d;
            }
        }
        if f64::from(bv) < 6.0 * mean {
            self.st.no_sync += 1;
            return false;
        }
        let mut cc = Complex64::default();
        for i in 0..N {
            cc += Self::c64(y[bd + i]) * Self::c64(y[bd + N + i]).conj();
        }
        let f = self.cfo_coarse - cc.arg() * RATE / (2.0 * PI * N as f64);
        let d0 = r0 + bd as i64;
        if d0 < self.base || d0 + OFF_DATA + 4 > self.n {
            self.st.no_sync += 1;
            return false;
        }
        self.pcfo = f;
        self.pd = d0;
        let a = self.carriers(d0, f, d0, 26);
        let b = self.carriers(d0 + N as i64, f, d0, 26);
        self.h = vec![Complex32::default(); 53];
        let mut hp = 0f64;
        for k in -26..=26i32 {
            if k == 0 {
                continue;
            }
            let i = (k + 26) as usize;
            self.h[i] = (a[i] + b[i]) * 0.5 * f32::from(LTF[i]);
            hp += f64::from(self.h[i].norm_sqr());
        }
        self.havg = (hp / 52.0) as f32;
        if self.havg.is_nan() || self.havg < 1e-12 {
            self.st.no_sync += 1;
            return false;
        }
        // L-SIG: 6 Mbit/s with even parity
        let ls = self.legacy_sym(d0 + OFF_LSIG, 0, false);
        let de: Vec<f32> = (0..48).map(|k| ls[3 * (k % 16) + k / 16]).collect();
        let lb = viterbi(&de);
        let par = lb[..18].iter().fold(0, |a, b| a ^ b);
        let rate = lb[0] | lb[1] << 1 | lb[2] << 2 | lb[3] << 3;
        if par != 0 || rate != 0xB {
            self.st.non_ht += 1;
            self.skip_until = d0 + OFF_LSIG + 80;
            return false;
        }
        // HT-SIG: both symbols on the Q axis
        let s1 = self.legacy_sym(d0 + OFF_HTSIG, 1, true);
        let s2 = self.legacy_sym(d0 + OFF_HTSIG + 80, 2, true);
        let s1i = self.legacy_sym(d0 + OFF_HTSIG, 1, false);
        let qe: f64 = s1.iter().map(|v| f64::from(v.abs())).sum();
        let ie: f64 = s1i.iter().map(|v| f64::from(v.abs())).sum();
        if qe < 1.3 * ie {
            self.st.non_ht += 1;
            return false;
        }
        let mut c = vec![0f32; 96];
        for k in 0..48 {
            c[k] = s1[3 * (k % 16) + k / 16];
            c[48 + k] = s2[3 * (k % 16) + k / 16];
        }
        let h = viterbi(&c);
        let crc = h[34..42].iter().fold(0u8, |a, &b| a << 1 | b);
        let tail = h[42..48].iter().fold(0, |a, b| a | b);
        if tail != 0 || crc != ht_sig_crc(&h) {
            self.st.sig_bad += 1;
            return false;
        }
        let mcs = (0..7).fold(0usize, |a, i| a | usize::from(h[i]) << i);
        let len = (0..16).fold(0usize, |a, i| a | usize::from(h[8 + i]) << i);
        let (cbw40, agg, ldpc, sgi) = (h[7], h[27], h[30], h[31] != 0);
        let (stbc, ness) = (h[28] | h[29] << 1, h[32] | h[33] << 1);
        if mcs > 7 || cbw40 != 0 || agg != 0 || ldpc != 0 || stbc != 0 || ness != 0 {
            self.st.unsupported += 1;
            return false;
        }
        if len < 14 {
            self.st.sig_bad += 1;
            return false;
        }
        let m = mcs_params(mcs);
        self.pmcs = mcs;
        self.psgi = sgi;
        self.plen = len;
        self.pnsym = (8 * len + 16 + 6).div_ceil(m.dbps);
        self.pend = d0 + OFF_DATA + self.pnsym as i64 * if sgi { 72 } else { 80 };
        true
    }

    pub(super) fn decode_data(&mut self) -> Option<HtFrame> {
        let y = self.carriers(self.pd + OFF_HTLTF + CP as i64, self.pcfo, self.pd, 28);
        let mut ht = vec![Complex32::default(); 57];
        let mut hp = 0f64;
        for k in -28..=28i32 {
            if k == 0 {
                continue;
            }
            let i = (k + 28) as usize;
            ht[i] = y[i] * ht_ltf(k) as f32;
            hp += f64::from(ht[i].norm_sqr());
        }
        let htavg = (hp / 56.0) as f32;
        if htavg.is_nan() || htavg < 1e-12 {
            self.st.frames_bad += 1;
            return None;
        }
        let m = mcs_params(self.pmcs);
        let cps = if self.psgi { 8 } else { CP };
        let sym = (N + cps) as i64;
        let ncbps = 52 * m.bpsc;
        let dk = ht_data();
        let mut coded = vec![0f32; self.pnsym * ncbps];
        let mut tmp = vec![0f32; ncbps];
        let (mut err, mut n_err) = (0f64, 0usize);
        let kk = const_k(m.bpsc);
        let lim = match m.bpsc {
            2 => 1.0,
            4 => 3.0,
            _ => 7.0,
        };
        for s in 0..self.pnsym {
            let z = self.carriers(
                self.pd + OFF_DATA + s as i64 * sym + cps as i64,
                self.pcfo,
                self.pd,
                28,
            );
            let pol = pilot_polarity(s + 3);
            let e: Vec<Complex32> = (0..57)
                .map(|i| {
                    if i == 28 {
                        Complex32::default()
                    } else {
                        z[i] / ht[i]
                    }
                })
                .collect();
            let mut acc = Complex64::default();
            for i in 0..4 {
                acc += Self::c64(e[(PILOT_K[i] + 28) as usize]) * f64::from(PILOT_BASE[i] * pol);
            }
            let a = acc.arg();
            let (mut num, mut den) = (0f64, 0f64);
            for i in 0..4 {
                let v = Self::c64(e[(PILOT_K[i] + 28) as usize])
                    * f64::from(PILOT_BASE[i] * pol)
                    * Complex64::from_polar(1.0, -a);
                num += f64::from(PILOT_K[i]) * v.arg();
                den += f64::from(PILOT_K[i] * PILOT_K[i]);
            }
            let slope = if den > 0.0 { num / den } else { 0.0 };
            for (c, &k) in dk.iter().enumerate() {
                let i = (k + 28) as usize;
                let ev = Self::c64(e[i]) * Complex64::from_polar(1.0, -(a + slope * f64::from(k)));
                let w = ht[i].norm_sqr() / htavg;
                if m.bpsc == 1 {
                    tmp[c] = ev.re as f32 * w;
                    let dr = ev.re.abs() - 1.0;
                    err += dr * dr + ev.im * ev.im;
                } else {
                    let h2 = m.bpsc / 2;
                    soft_axis(
                        ev.re as f32 / kk,
                        h2,
                        w,
                        &mut tmp[c * m.bpsc..c * m.bpsc + h2],
                    );
                    soft_axis(
                        ev.im as f32 / kk,
                        h2,
                        w,
                        &mut tmp[c * m.bpsc + h2..c * m.bpsc + m.bpsc],
                    );
                    let k64 = f64::from(kk);
                    let q = |v: f64| (((v / k64 + lim) / 2.0).round() * 2.0 - lim).clamp(-lim, lim);
                    let (ri, rq) = (q(ev.re), q(ev.im));
                    err += ((ev.re / k64 - ri).powi(2) + (ev.im / k64 - rq).powi(2)) * k64 * k64;
                }
                n_err += 1;
            }
            for k in 0..ncbps {
                coded[s * ncbps + k] = tmp[il(k, m.bpsc)];
            }
        }
        // depuncture into the rate 1/2 stream
        let nb = 16 + 8 * self.plen + 6;
        let full = depuncture(&coded, m.rate.0, m.rate.1, 2 * nb);
        let bits = viterbi(&full);
        let sc = scrambler_from(&bits[..7], bits.len());
        let rest: Vec<u8> = bits.iter().zip(&sc).map(|(a, b)| a ^ b).collect();
        let mut f = vec![0u8; self.plen];
        for i in 0..self.plen {
            for k in 0..8 {
                f[i] |= rest[16 + 8 * i + k] << k;
            }
        }
        let nn = f.len() - 4;
        let got = u32::from_le_bytes([f[nn], f[nn + 1], f[nn + 2], f[nn + 3]]);
        if crc32(&f[..nn]) != got {
            self.st.frames_bad += 1;
            return None;
        }
        self.st.frames_ok += 1;
        let snr = if n_err > 0 {
            (-10.0 * (err / n_err as f64 + 1e-9).log10()) as f32
        } else {
            0.0
        };
        let (a, z) = (self.base.max(self.pd - 320), self.n.min(self.pend));
        let pw: f64 = (a..z).map(|i| f64::from(self.at(i).norm_sqr())).sum();
        f.truncate(nn);
        Some(HtFrame {
            mpdu: f,
            info: HtInfo {
                mcs: self.pmcs,
                short_gi: self.psgi,
                length: self.plen,
                cfo_hz: self.pcfo,
                snr_db: snr,
                rssi_db: (10.0 * (pw / (z - a).max(1) as f64 + 1e-20).log10()) as f32,
                at: self.pd,
            },
        })
    }

    pub(super) fn step(&mut self, out: &mut Vec<HtFrame>) {
        loop {
            if self.pending {
                if self.n < self.pend + 4 {
                    return;
                }
                if let Some(f) = self.decode_data() {
                    out.push(f);
                }
                self.pending = false;
                self.skip_until = self.pend;
                self.trig = -1;
                self.run = 0;
                self.best_m = 0.0;
                continue;
            }
            if self.trig >= 0 && self.n >= self.trig + SYNC_WAIT {
                let ok = self.sync();
                self.pending = ok;
                self.trig = -1;
                self.run = 0;
                self.best_m = 0.0;
                if ok {
                    continue;
                }
            }
            return;
        }
    }
}
