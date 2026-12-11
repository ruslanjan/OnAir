// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OFDM analyser of the CIS OFDM HDR modem (CIS-45, CIS-60, CIS-93) and CIS-128, identification only: the occupied band, the
//! useful symbol length from the guard's correlation, the symbol rate, the carrier spacing and count and the PSK order of the
//! carriers, then the variant named. Port of OfdmDecoder in core/src/cishf/cishf_dsp.cpp.

use crate::dsp::{
    Decoder, Moments, OCC_THR, Psd, RATE, Sink, Status, c64, kv, median, order_of, parabola,
    psk_name, snr_db_of,
};
use num_complex::Complex64;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_hfutil::common::FftC;
use std::f64::consts::PI;

const BLOCK: usize = 24000;
const NB: usize = 32768;

pub struct OfdmDecoder {
    hdr: bool,
    fft_b: FftC,
    psd: Psd,
    buf: Vec<Complex32>,
    st: Status,
    reported: bool,
}

impl OfdmDecoder {
    /// `hdr`: the CIS OFDM HDR modem; otherwise CIS-128.
    pub fn new(hdr: bool) -> Self {
        OfdmDecoder {
            hdr,
            fft_b: FftC::new(NB),
            psd: Psd::new(0.15),
            buf: Vec::with_capacity(BLOCK + 4096),
            st: Status::default(),
            reported: false,
        }
    }

    fn not_found(&mut self, s: Status) {
        self.st = s;
        self.reported = false;
    }

    fn analyse(&mut self, sink: &mut Sink) {
        let mut s = Status::default();
        // the occupied band, without a narrow pilot
        let occ = if self.psd.frames() >= 6 {
            self.psd.occupied(100.0, 5900.0, OCC_THR, 70.0, 300.0)
        } else {
            None
        };
        let Some((f0, f1)) = occ else {
            s.mode = "searching for an OFDM signal".into();
            return self.not_found(s);
        };
        let snr = snr_db_of(&self.psd, f0, f1);
        let buf = &self.buf;
        // useful symbol length from the guard's correlation: R(L) = |sum x[n] x*[n + L]|
        let (lmin, lmax) = (150usize, 800usize);
        let n = BLOCK - lmax - 2;
        let e: f64 = buf[..n]
            .iter()
            .map(|v| v.norm_sqr() as f64)
            .sum::<f64>()
            .max(1e-30);
        let mut r = vec![0f64; lmax + 2];
        let mut rc = vec![Complex64::default(); lmax + 2];
        for l in lmin - 1..=lmax + 1 {
            let mut acc = Complex64::default();
            for i in 0..n {
                acc += c64(buf[i] * buf[i + l].conj());
            }
            rc[l] = acc / e;
            r[l] = rc[l].norm();
        }
        let mut rv: Vec<f64> = r[lmin..lmax].to_vec();
        let med = median(&mut rv);
        let mut bl = lmin;
        for l in lmin..=lmax {
            if r[l] > r[bl] {
                bl = l;
            }
        }
        let pk = r[bl] - med;
        if pk < 0.06 {
            s.mode = format!("signal {:.0} Hz wide, no OFDM guard found", f1 - f0);
            s.params = vec![kv("band", format!("{f0:.0} .. {f1:.0} Hz"))];
            return self.not_found(s);
        }
        let tu = bl as f64 + parabola(r[bl - 1], r[bl], r[bl + 1]);
        // the symbol rate: the guard correlation, summed over Tu / 8, repeats once per symbol
        let g = (bl / 8).max(8);
        let c: Vec<Complex64> = (0..n).map(|i| c64(buf[i] * buf[i + bl].conj())).collect();
        let mut a = vec![0f64; n - g];
        let mut acc: Complex64 = c[..g].iter().sum();
        for i in 0..n - g {
            a[i] = acc.norm();
            acc += c[i + g] - c[i];
        }
        let mean = a.iter().sum::<f64>() / a.len() as f64;
        let mut v = vec![Complex32::default(); NB];
        for (i, x) in a.iter().enumerate().take(NB) {
            v[i] = Complex32::new((x - mean) as f32, 0.0);
        }
        self.fft_b.forward(&mut v);
        let bh = RATE / NB as f64;
        let (b0, b1) = ((8.0 / bh) as usize, (60.0 / bh) as usize);
        let nrm = |b: usize| v[b].norm_sqr() as f64;
        let mut bb = b0;
        for b in b0..=b1 {
            if nrm(b) > nrm(bb) {
                bb = b;
            }
        }
        // prefer the fundamental: a strong line at half the frequency wins
        if bb / 2 >= b0 {
            let h = bb / 2 - 3;
            let mut hb = h;
            for b in h..=bb / 2 + 3 {
                if nrm(b) > nrm(hb) {
                    hb = b;
                }
            }
            if nrm(hb) > 0.3 * nrm(bb) {
                bb = hb;
            }
        }
        let baud0 = (bb as f64 + parabola(nrm(bb - 1), nrm(bb), nrm(bb + 1))) * bh;
        let ts0 = RATE / baud0;
        // refine the symbol length by folding: the sharpest fold wins
        let (mut best_ts, mut best_pk, mut best_ph) = (ts0, 0.0, 0usize);
        for step in 0..=40 {
            let t = ts0 * (0.995 + 0.00025 * step as f64);
            let nb = (t.round() as usize).max(1);
            let mut fold = vec![0f64; nb];
            for (i, x) in a.iter().enumerate() {
                fold[((i as f64) % t) as usize % nb] += x;
            }
            let mut ib = 0;
            for i in 1..nb {
                if fold[i] > fold[ib] {
                    ib = i;
                }
            }
            let mf = fold.iter().sum::<f64>() / nb as f64;
            if mf > 0.0 && fold[ib] / mf > best_pk {
                best_pk = fold[ib] / mf;
                best_ts = t;
                best_ph = ib;
            }
        }
        let ts = best_ts;
        let baud = RATE / ts;
        let spacing = RATE / tu;
        let mut carriers = ((f1 - f0) / spacing).round() as i64 + 1;
        // PSK order: a DFT of the useful part of each symbol at the carriers, the change from symbol to symbol, per carrier
        let frac = (-rc[bl].arg() / (2.0 * PI) + 10.0) % 1.0;
        let tu_i = tu.round() as usize;
        let st0 = best_ph as f64 + g as f64 / 2.0; // start the DFT in the middle of the guard
        let mut fk = Vec::new();
        let mut k = (f0 / spacing - frac).ceil() as i64;
        while (k as f64 + frac) * spacing <= f1 && fk.len() < 400 {
            fk.push((k as f64 + frac) * spacing);
            k += 1;
        }
        let mut mm = vec![Moments::default(); fk.len()];
        let mut prev = vec![Complex64::default(); fk.len()];
        let mut carrier_pow = vec![0f64; fk.len()];
        let mut hp = false;
        let mut t0 = st0;
        while t0 + (tu_i as f64) < BLOCK as f64 {
            let s0 = t0.round() as usize;
            for (kk, &f) in fk.iter().enumerate() {
                let w = -2.0 * PI * f / RATE;
                let mut rr = Complex64::from_polar(1.0, (w * s0 as f64) % (2.0 * PI));
                let stp = Complex64::new(w.cos(), w.sin());
                let mut acc = Complex64::default();
                for &x in &buf[s0..s0 + tu_i] {
                    acc += c64(x) * rr;
                    rr *= stp;
                }
                if hp {
                    mm[kk].add(acc * prev[kk].conj());
                }
                prev[kk] = acc;
                carrier_pow[kk] += acc.norm_sqr();
            }
            hp = true;
            t0 += ts;
        }
        let (mut m2, mut m4, mut m8) = (0.0, 0.0, 0.0);
        let mut order = 0;
        let mut centre_gap = false;
        if !fk.is_empty() {
            for q in &mm {
                m2 += q.m2();
                m4 += q.m4();
                m8 += q.m8();
            }
            let nf = fk.len() as f64;
            m2 /= nf;
            m4 /= nf;
            m8 /= nf;
            order = order_of(m2, m4, m8);
            // a missing carrier in the middle of the band
            let mid = fk.len() / 2;
            let mut cp = carrier_pow.clone();
            let medp = median(&mut cp);
            for kk in mid.saturating_sub(3)..fk.len().min(mid + 4) {
                if carrier_pow[kk] < 0.2 * medp {
                    centre_gap = true;
                }
            }
            carriers = carrier_pow.iter().filter(|&&p| p > 0.2 * medp).count() as i64;
        }
        // which mode
        let mut name = String::new();
        if self.hdr {
            const REFS: [(&str, f64, f64); 4] = [
                ("CIS-45 (40 Bd)", 16.0, 40.0),
                ("CIS-45 (33.3 Bd)", 16.0, 33.333),
                ("CIS-60", 22.5, 35.555),
                ("CIS-93", 32.0, 22.222),
            ];
            for (nm, tu_ms, rb) in REFS {
                if (tu / RATE * 1000.0 - tu_ms).abs() < tu_ms * 0.03
                    && (baud - rb).abs() < rb * 0.03
                {
                    name = nm.into();
                }
            }
        } else if (110..=140).contains(&carriers) {
            if baud > 17.0 && baud < 25.0 {
                name = "CIS-128".into();
            }
            if baud > 36.0 && baud < 48.0 {
                name = "CIS-128 (6 kHz)".into();
            }
        }
        s.state = 1;
        s.snr_db = snr;
        s.mode = if !name.is_empty() {
            format!(
                "{name}: {carriers} carriers at {spacing:.2} Hz, {baud:.2} Bd, {}",
                psk_name(order)
            )
        } else {
            format!(
                "OFDM, {carriers} carriers at {spacing:.2} Hz, {baud:.2} Bd: no {} match",
                if self.hdr {
                    "CIS-45 / 60 / 93"
                } else {
                    "CIS-128"
                }
            )
        };
        s.params = vec![
            kv(
                "identified",
                if name.is_empty() {
                    "no".to_owned()
                } else {
                    name.clone()
                },
            ),
            kv("band", format!("{f0:.0} .. {f1:.0} Hz")),
            kv("carriers", carriers.to_string()),
            kv("spacing", format!("{spacing:.2} Hz")),
            kv("symbol rate", format!("{baud:.3} Bd")),
            kv(
                "useful / guard",
                format!(
                    "{:.2} / {:.2} ms",
                    tu / RATE * 1000.0,
                    (ts - tu) / RATE * 1000.0
                ),
            ),
            kv("carrier modulation", psk_name(order)),
            kv(
                "phase-step spread",
                format!("M2 {m2:.2}  M4 {m4:.2}  M8 {m8:.2}"),
            ),
            kv("centre carrier off", if centre_gap { "yes" } else { "no" }),
            kv(
                "pilot 3300 Hz",
                if self.psd.at(3300.0) > 20.0 * self.psd.noise() {
                    "present"
                } else {
                    "-"
                },
            ),
            kv("SNR", format!("{snr:.1} dB")),
        ];
        if !name.is_empty() && !self.reported {
            sink.event_with(s.mode.clone(), s.params.clone());
            self.reported = true;
        }
        if name.is_empty() {
            self.reported = false;
        }
        self.st = s;
    }
}

impl Decoder for OfdmDecoder {
    fn reset(&mut self) {
        self.buf.clear();
        self.st = Status::default();
        self.reported = false;
        self.psd.reset();
    }
    fn push(&mut self, x: &[Complex32], s: &mut Sink) {
        // cut at the block's end: the spectrum then holds the same samples whatever the input block size
        let mut x = x;
        while !x.is_empty() {
            let n = x.len().min(BLOCK.saturating_sub(self.buf.len()).max(1));
            let (piece, rest) = x.split_at(n);
            x = rest;
            self.psd.push(piece);
            self.buf.extend_from_slice(piece);
            if self.buf.len() >= BLOCK {
                self.analyse(s);
                self.buf.drain(..BLOCK / 2);
            }
        }
    }
    fn status(&self) -> Status {
        self.st.clone()
    }
}
