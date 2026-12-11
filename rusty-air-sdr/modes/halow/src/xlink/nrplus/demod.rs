// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DECT NR+ (DECT-2020 NR, ETSI TS 103 636-3 / -4 V1.5.1): packets on a 1.728 MHz channel (mu = 1, beta = 1: 64-point FFT,
// 27 kHz subcarriers, 56 occupied), one transmit stream. Finds the STF, equalises on the DRS and decodes the Physical Control
// Channel: 98 QPSK resource elements, scrambling with 0x44454354, rate matching and the rate 1/3 turbo code (the LTE design),
// CRC-16, blind over the 40-bit (Type 1) and 80-bit (Type 2) physical layer control field: packet length, short network id,
// transmitter and receiver ids, MCS. The CRC masks 0x5555 and 0xAAAA are tried too. Not decoded: the data channel (MAC PDUs),
// wider channels, mu > 1, two or more streams. Port of core/src/xlink/nrplus.cpp.

use super::*;

pub(super) fn c64(v: Complex32) -> Complex64 {
    Complex64::new(f64::from(v.re), f64::from(v.im))
}

pub struct NrRx {
    pub(super) h: Vec<Complex32>,
    pub(super) y: Vec<Complex32>,
    pub(super) base: i64,
    pub(super) n: i64,
    pub(super) hold: i64,
    pub(super) es_s: f64,
    pub syncs: u64,
    pub(super) cand: Option<(i64, f64)>,
    pub(super) gold: Vec<u8>,
}

impl Default for NrRx {
    fn default() -> Self {
        NrRx {
            h: Vec::new(),
            y: Vec::new(),
            base: 0,
            n: 0,
            hold: 0,
            es_s: stf_base().iter().map(|v| f64::from(v.norm_sqr())).sum(),
            syncs: 0,
            cand: None,
            gold: gold_seq(0x4445_4354, PCC_BITS),
        }
    }
}

impl NrRx {
    pub(super) fn at(&self, i: i64) -> Complex32 {
        self.h
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default()
    }
    pub(super) fn yat(&self, i: i64) -> Complex32 {
        self.y
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default()
    }

    /// (metric, D, rho) of an STF starting at w.
    pub(super) fn metric(&self, w: i64) -> (f64, Complex64, f64) {
        let mut r = [Complex64::default(); 7];
        let mut e = 0.0;
        for k in 0..7 {
            r[k] = c64(self.yat(w + 16 * k as i64)) * f64::from(COVER[k]);
            e += r[k].norm_sqr();
        }
        let p: f64 = (0..STF).map(|i| f64::from(self.at(w + i).norm_sqr())).sum();
        let d: Complex64 = (1..7).map(|k| r[k] * r[k - 1].conj()).sum();
        let rho = if p > 0.0 { e / (p * self.es_s) } else { 0.0 };
        (
            if e > 0.0 {
                d.norm() / (e * 6.0 / 7.0)
            } else {
                0.0
            },
            d,
            rho,
        )
    }

    pub(super) fn process(&mut self, w: i64) -> Option<Header> {
        let (_, d, _) = self.metric(w);
        let mut cfo = d.arg() * RATE / (2.0 * PI * 16.0);
        let mut cp = Complex64::default();
        for l in 1..=4i64 {
            let s = w + STF + (l - 1) * SYM;
            for i in 0..CP as i64 {
                let ph = -2.0 * PI * cfo * (s + i - w) as f64 / RATE;
                let ph2 = -2.0 * PI * cfo * (s + i + FFT as i64 - w) as f64 / RATE;
                cp += c64(self.at(s + i))
                    * Complex64::from_polar(1.0, ph)
                    * (c64(self.at(s + i + FFT as i64)) * Complex64::from_polar(1.0, ph2)).conj();
            }
        }
        cfo += -cp.arg() * RATE / (2.0 * PI * FFT as f64);
        let fft_sym = |l: i64| -> Vec<Complex32> {
            let s = w + STF + (l - 1) * SYM + CP as i64 - 2;
            let mut t: Vec<Complex32> = (0..FFT as i64)
                .map(|i| {
                    let ph = -2.0 * PI * cfo * (s + i - w) as f64 / RATE;
                    self.at(s + i) * Complex32::new(ph.cos() as f32, ph.sin() as f32)
                })
                .collect();
            fft_plan(FFT, false).process(&mut t);
            t
        };
        let (y1, y2) = (fft_sym(1), fft_sym(2));
        let dk = drs_carriers(1);
        let hp: Vec<Complex64> = (0..14)
            .map(|i| c64(y1[bin(dk[i])]) / f64::from(DRS_SEQ[4 * i]))
            .collect();
        let hf = |k: i32| -> Complex64 {
            if k <= dk[0] {
                return hp[0];
            }
            if k >= dk[13] {
                return hp[13];
            }
            for i in 0..13 {
                if k >= dk[i] && k <= dk[i + 1] {
                    let a = f64::from(k - dk[i]) / f64::from(dk[i + 1] - dk[i]);
                    return hp[i] * (1.0 - a) + hp[i + 1] * a;
                }
            }
            hp[0]
        };
        let mut nz = 0.0;
        for k in [-32, -31, -30, -29, 0, 29, 30, 31] {
            nz += f64::from(y1[bin(k)].norm_sqr() + y2[bin(k)].norm_sqr());
        }
        nz = nz / 16.0 + 1e-12;
        let hpw = hp.iter().map(|v| v.norm_sqr()).sum::<f64>() / 14.0;
        let mut is_d = [false; FFT];
        for &k in &dk {
            is_d[bin(k)] = true;
        }
        let mut soft = Vec::with_capacity(PCC_BITS + 2);
        let sc2 = 2f64.sqrt() * 2.0 / nz;
        let add = |soft: &mut Vec<f32>, y: Complex32, k: i32| {
            let e = c64(y) * hf(k).conj();
            soft.push((-e.re * sc2) as f32);
            soft.push((-e.im * sc2) as f32);
        };
        for i in 0..56 {
            let k = occ(i);
            if !is_d[bin(k)] {
                add(&mut soft, y1[bin(k)], k);
            }
        }
        for i in 0..56 {
            if soft.len() >= PCC_BITS {
                break;
            }
            let k = occ(i);
            add(&mut soft, y2[bin(k)], k);
        }
        for i in 0..PCC_BITS {
            if self.gold[i] != 0 {
                soft[i] = -soft[i];
            }
        }
        let (bits, mask) = pcc_decode(&soft)?;
        let mut hd = parse_header(&bits);
        hd.crc_mask = mask;
        hd.cfo_hz = cfo;
        hd.snr_db = (10.0 * (hpw / nz + 1e-12).log10()) as f32;
        hd.at = w;
        self.hold = w + STF + 2 * SYM;
        Some(hd)
    }

    pub(super) fn feed_one(&mut self, x: Complex32, out: &mut Vec<Header>) {
        self.h.push(x);
        self.y.push(Complex32::default());
        let m = self.n;
        self.n += 1;
        if m >= 15 {
            let i = m - 15;
            let s = stf_base();
            let a: Complex64 = (0..16)
                .map(|j| c64(self.at(i + j as i64)) * c64(s[j]).conj())
                .sum();
            let ix = (i - self.base) as usize;
            if let Some(v) = self.y.get_mut(ix) {
                *v = Complex32::new(a.re as f32, a.im as f32);
            }
        }
        let w = m - 15 - 6 * 16;
        if w < self.base || w < self.hold {
            return;
        }
        let (mm, _, rho) = self.metric(w);
        if mm > 0.7 && rho > 0.45 {
            match self.cand {
                None => {
                    self.syncs += 1;
                    self.cand = Some((w, mm));
                }
                Some((_, cm)) if mm > cm => self.cand = Some((w, mm)),
                _ => {}
            }
        }
        if let Some((c, _)) = self.cand
            && w > c + 12
            && self.n >= c + STF + 4 * SYM + 4
        {
            self.cand = None;
            if c >= self.hold
                && let Some(h) = self.process(c)
            {
                out.push(h);
            }
        }
    }

    pub fn feed_headers(&mut self, x: &[Complex32], out: &mut Vec<Header>) {
        for &v in x {
            self.feed_one(
                if v.re.is_finite() && v.im.is_finite() {
                    v
                } else {
                    Complex32::default()
                },
                out,
            );
        }
        let keep = 4096;
        if self.n - self.base > 4 * keep {
            let mut cut = self.n - keep - self.base;
            if let Some((c, _)) = self.cand {
                cut = cut.min(c - self.base - 16);
            }
            if cut > 0 {
                self.h.drain(..cut as usize);
                self.y.drain(..cut as usize);
                self.base += cut;
            }
        }
    }

    pub fn feed(&mut self, x: &[Complex32], rows: &mut Vec<Row>) {
        let mut hs = Vec::new();
        self.feed_headers(x, &mut hs);
        for h in hs {
            rows.push(Row {
                proto: "DECT NR+",
                id: format!("network {:02X}, RD {:04X}", h.network_id, h.tx_id),
                kind: format!("control field type {}", h.kind),
                detail: describe(&h),
                cfo_hz: h.cfo_hz,
                snr_db: Some(h.snr_db),
                ..Row::default()
            });
        }
    }
}
