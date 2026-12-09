// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// e^{j pi n / 8}: +50 kHz at 800 ksps.
pub(super) fn lo16(n: usize) -> Complex32 {
    let a = std::f32::consts::PI * (n & 15) as f32 / 8.0;
    Complex32::new(a.cos(), a.sin())
}

impl Chan {
    pub(super) fn new(band: Band, offset: f64) -> Chan {
        let (pass, stop, sps) = match band {
            Band::M0 | Band::M1 => (85e3, 140e3, 8),
            Band::Ldr => (32e3, 60e3, 8),
            Band::Hdr => (130e3, 210e3, 4),
        };
        let work_rate = band.chip_rate() * sps as f64;
        let taps = lowpass_taps_with(
            ((pass + stop) / 2.0 / work_rate) as f32,
            ((stop - pass) / work_rate) as f32,
            Window::Kaiser { atten_db: 50.0 },
        );
        Chan {
            band,
            on: false,
            sps,
            work_rate,
            kd: (work_rate / (2.0 * std::f64::consts::PI * band.deviation())) as f32,
            chz: Channelizer::new(RATE, work_rate, offset, None),
            lp: ComplexFir::new(taps),
            buf: Vec::new(),
            buf2: Vec::new(),
            prev: Complex32::new(1.0, 0.0),
            n: 0,
            dring: [0.0; MAX_SPS],
            t1: [Complex32::default(); MAX_SPS],
            t0: [Complex32::default(); MAX_SPS],
            b1: Complex32::default(),
            b0: Complex32::default(),
            s: 0.0,
            soft: vec![0.0; sps * RING],
            pw: vec![0.0; RING],
            pw_acc: 0.0,
            reg: [[0; 2]; MAX_SPS],
            dc_sum: [0.0; MAX_SPS],
            blk_sum: 0.0,
            blk_n: 0,
            blocks: VecDeque::new(),
            nf: 0.0,
            grp_open: false,
            grp_n0: 0,
            best: Cand::default(),
            jobs: VecDeque::new(),
            done_k0: VecDeque::new(),
        }
    }

    pub(super) fn at(&self, p: usize, k: i64) -> f32 {
        self.soft[p * RING + (k.rem_euclid(RING as i64)) as usize]
    }

    pub(super) fn set(&mut self, p: usize, k: i64, v: f32) {
        self.soft[p * RING + (k.rem_euclid(RING as i64)) as usize] = v;
    }

    pub(super) fn chips_per_bit(&self) -> i64 {
        if self.band.manchester() { 2 } else { 1 }
    }

    pub(super) fn read_byte(&self, cd: &Cand, idx: usize, margin: Option<&mut [f32]>) -> u8 {
        let mut v = 0u8;
        let mut m = [0f32; 8];
        for i in 0..8 {
            let base = cd.k0 + 1 + (idx * 8 + i) as i64 * self.chips_per_bit();
            let (mut bit, mg) = if self.band.manchester() {
                let (a, b) = (self.at(cd.p, base), self.at(cd.p, base + 1));
                ((b > a) as u8, (b - a).abs())
            } else {
                let a = self.at(cd.p, base) - cd.dc;
                ((a > 0.0) as u8, a.abs())
            };
            if cd.inv {
                bit ^= 1;
            }
            v = v << 1 | bit;
            m[i] = mg;
        }
        if let Some(out) = margin {
            out[..8].copy_from_slice(&m);
        }
        v
    }

    pub(super) fn header_bytes(&self) -> usize {
        if self.band == Band::Ldr {
            LDR_HEADER.len()
        } else {
            1
        }
    }

    /// SNR of a packet in dB (power over the noise floor).
    pub(super) fn packet_level(&self, cd: &Cand, bytes: usize) -> f64 {
        let k_end = cd.k0 + (bytes * 8) as i64 * self.chips_per_bit();
        let (mut p, mut cnt) = (0.0, 0.0);
        let mut k = cd.k0 - 16;
        while k <= k_end {
            p += self.pw[k.rem_euclid(RING as i64) as usize] as f64;
            cnt += 1.0;
            k += 1;
        }
        p /= cnt * self.sps as f64;
        let nf = if self.nf > 0.0 { self.nf } else { 1e-12 };
        10.0 * ((p - nf).max(nf * 0.01) / nf).log10()
    }
}

impl Default for AdslRx {
    fn default() -> Self {
        Self::new()
    }
}
