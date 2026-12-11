// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi OFDM PHY (IEEE 802.11-2020 clause 17, non-HT): the 6 Mbit/s BPSK 1/2 format every AP sends its 5 / 6 GHz beacons in, and 12 Mbit/s
// QPSK 1/2 when a mode asks for it. 20 Msps, 64-point FFT, 16-sample guard, 48 data and 4 pilot carriers. Port of wifi_ofdm.cpp and
// wifi_ofdm_rx.cpp: the receiver finds the short training by its lag-16 autocorrelation (rejecting narrowband signals that also repeat
// after 8 samples), takes the coarse offset from it, finds the long training by cross-correlation, refines the offset, estimates the
// channel, tracks the pilots' common phase and slope, decodes SIGNAL and DATA by soft Viterbi and checks the FCS. The convolutional code,
// Viterbi decoder, scrambler and pilot polarity are those of the HaLow crate (the same clause 17 code).

use super::*;

impl OfdmRx {
    pub(super) fn rot(&self, i: i64, f: f64, r: i64) -> Complex32 {
        let a = -2. * PI * f * (i - r) as f64 / RATE;
        let v = self.at64(i) * Complex64::from_polar(1., a);
        Complex32::new(v.re as f32, v.im as f32)
    }

    pub(super) fn carriers(&self, s: i64, f: f64, r: i64) -> [Complex32; 53] {
        let mut t: Vec<Complex32> = (0..FFT as i64).map(|i| self.rot(s + i, f, r)).collect();
        self.fft.process(&mut t);
        let mut o = [Complex32::new(0., 0.); 53];
        for k in -26..=26 {
            o[(k + 26) as usize] = t[bin(k)];
        }
        o
    }

    pub(super) fn sync(&mut self) -> bool {
        let l = ltf_symbol();
        let r0 = self.base.max(self.trig - 260);
        let r_end = (self.n - (FFT as i64 * 2 + 4)).min(r0 + SEARCH);
        if r_end <= r0 {
            self.stats.no_sync += 1;
            return false;
        }
        let cnt = (r_end - r0) as usize + 2 * FFT + 4;
        let y: Vec<Complex32> = (0..cnt)
            .map(|i| {
                let j = r0 + i as i64;
                if j < self.n {
                    self.rot(j, self.cfo_coarse, r0)
                } else {
                    Complex32::new(0., 0.)
                }
            })
            .collect();
        let nm = (r_end - r0) as usize;
        let mut mm = vec![0f32; nm];
        let mut mean = 0f64;
        for d in 0..nm {
            let mut a = Complex32::new(0., 0.);
            for i in 0..FFT {
                a += y[d + i] * l[i].conj();
            }
            mm[d] = a.norm();
            mean += mm[d] as f64;
        }
        mean /= nm as f64;
        let (mut bd, mut bv) = (0usize, 0f32);
        for d in 0..nm.saturating_sub(FFT) {
            let v = mm[d] + mm[d + FFT];
            if v > bv {
                bv = v;
                bd = d;
            }
        }
        if (bv as f64) < 6. * mean || bv.is_nan() || bv <= 0. {
            self.stats.no_sync += 1;
            return false;
        }
        let mut cc = Complex64::new(0., 0.);
        for i in 0..FFT {
            let a = y[bd + i];
            let b = y[bd + FFT + i];
            cc += Complex64::new(a.re as f64, a.im as f64)
                * Complex64::new(b.re as f64, -b.im as f64);
        }
        let f = self.cfo_coarse - cc.arg() * RATE / (2. * PI * FFT as f64);
        let d0 = r0 + bd as i64;
        if d0 < self.base || d0 + 128 + SYM + 4 > self.n {
            self.stats.no_sync += 1;
            return false;
        }
        self.pcfo = f;
        self.pd = d0;
        let a = self.carriers(d0, f, d0);
        let b = self.carriers(d0 + FFT as i64, f, d0);
        let mut hp = 0f64;
        for k in -26..=26i32 {
            let i = (k + 26) as usize;
            self.h[i] = if k == 0 {
                Complex32::new(0., 0.)
            } else {
                (a[i] + b[i]) * 0.5 * LTF[i] as f32
            };
            hp += self.h[i].norm_sqr() as f64;
        }
        self.havg = (hp / 52.) as f32;
        if self.havg.is_nan()
            || self.havg < 1e-12
            || self
                .h
                .iter()
                .enumerate()
                .any(|(i, v)| i != 26 && v.norm_sqr() == 0.)
        {
            self.stats.no_sync += 1;
            return false;
        }
        self.pqpsk = false;
        let mut soft = [0f32; 96];
        self.symbol(d0 + 128, 0, &mut soft);
        let de: Vec<f32> = (0..48).map(|k| soft[3 * (k % 16) + k / 16]).collect();
        let bits = viterbi(&de);
        let par = bits[..18].iter().fold(0, |a, b| a ^ b);
        let len = (0..12).fold(0usize, |a, i| a | (bits[5 + i] as usize) << i);
        let tail = bits[18..24].iter().fold(0, |a, b| a | b);
        if par != 0 || bits[4] != 0 || tail != 0 {
            self.stats.signal_bad += 1;
            return false;
        }
        let rate = (0..4).fold(0u32, |a, i| a | (bits[i] as u32) << i);
        self.pqpsk = self.allow_qpsk && rate == RATE12;
        if rate != RATE6 && !self.pqpsk {
            self.stats.other_rate += 1;
            self.stats.signal_ok += 1;
            self.skip_until = d0 + 208 + 80;
            return false;
        }
        if !(14..=4095).contains(&len) {
            self.stats.signal_bad += 1;
            return false;
        }
        self.stats.signal_ok += 1;
        self.plen = len;
        let dbps = if self.pqpsk { 48 } else { 24 };
        self.pnsym = (16 + 8 * len + 6).div_ceil(dbps);
        self.pend = d0 + 208 + SYM * self.pnsym as i64;
        true
    }

    pub(super) fn symbol(&mut self, s: i64, index: usize, soft: &mut [f32; 96]) {
        let y = self.carriers(s + CP, self.pcfo, self.pd);
        let pol = pilot_polarity(index) as f64;
        let mut e = [Complex64::new(0., 0.); 53];
        for i in 0..53 {
            if i != 26 {
                let v = y[i] / self.h[i];
                e[i] = Complex64::new(v.re as f64, v.im as f64);
            }
        }
        let mut acc = Complex64::new(0., 0.);
        for i in 0..4 {
            acc += e[(PILOT_K[i] + 26) as usize] * (PILOT_BASE[i] as f64 * pol);
        }
        let a = acc.arg();
        let (mut num, mut den) = (0., 0.);
        for i in 0..4 {
            let v = e[(PILOT_K[i] + 26) as usize]
                * (PILOT_BASE[i] as f64 * pol)
                * Complex64::from_polar(1., -a);
            num += PILOT_K[i] as f64 * v.arg();
            den += (PILOT_K[i] * PILOT_K[i]) as f64;
        }
        let slope = num / den;
        let r2 = std::f64::consts::SQRT_2;
        for (j, &k) in data_k().iter().enumerate() {
            let i = (k + 26) as usize;
            let v = e[i] * Complex64::from_polar(1., -(a + slope * k as f64));
            let w = self.h[i].norm_sqr() / self.havg;
            if self.pqpsk && index > 0 {
                soft[2 * j] = v.re as f32 * w;
                soft[2 * j + 1] = v.im as f32 * w;
                let dr = v.re.abs() * r2 - 1.;
                let di = v.im.abs() * r2 - 1.;
                self.err += (dr * dr + di * di) as f32;
            } else {
                soft[j] = v.re as f32 * w;
                let dr = v.re.abs() - 1.;
                self.err += (dr * dr + v.im * v.im) as f32;
            }
            self.n_err += 1;
        }
    }

    pub(super) fn decode_data(&mut self, out: &mut Vec<OfdmFrame>) {
        let cbps = if self.pqpsk { 96 } else { 48 };
        let mut coded = vec![0f32; self.pnsym * cbps];
        self.err = 0.;
        self.n_err = 0;
        for s in 0..self.pnsym {
            let mut soft = [0f32; 96];
            self.symbol(self.pd + 208 + SYM * s as i64, s + 1, &mut soft);
            for k in 0..cbps {
                coded[s * cbps + k] = soft[cbps / 16 * (k % 16) + k / 16];
            }
        }
        let nb = 16 + 8 * self.plen + 6;
        let bits = viterbi(&coded[..2 * nb]);
        let seq = scrambler_from(&bits[..7], nb);
        let mut f = vec![0u8; self.plen];
        for i in 0..self.plen {
            for k in 0..8 {
                let j = 16 + 8 * i + k;
                f[i] |= (bits[j] ^ seq[j]) << k;
            }
        }
        let nn = f.len() - 4;
        if crc32(&f[..nn]).to_le_bytes() != f[nn..] {
            self.stats.frames_bad += 1;
            return;
        }
        self.stats.frames_ok += 1;
        let snr = if self.n_err > 0 {
            -10. * (self.err / self.n_err as f32 + 1e-9).log10()
        } else {
            0.
        };
        let (a, z) = (self.base.max(self.pd - 320), self.n.min(self.pend));
        let pw: f64 = (a..z).map(|i| self.at64(i).norm_sqr()).sum();
        let rssi = (10. * (pw / (z - a).max(1) as f64 + 1e-20).log10()) as f32;
        out.push(OfdmFrame {
            data: f,
            info: Info {
                cfo_hz: self.pcfo,
                snr_db: snr,
                rssi_db: rssi,
                at: self.pd,
                length: self.plen,
                rate_mbps: if self.pqpsk { 12 } else { 6 },
            },
        });
    }
}
