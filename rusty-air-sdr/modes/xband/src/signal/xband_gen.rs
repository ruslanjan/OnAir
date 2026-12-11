// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The test signal of every link (port of core/src/xband/xband_gen.cpp): instrument packets of the test
// picture (`instr::test_pixel`) in CADUs, or the link's own frames (DMSP, Oceansat-2, Kanopus-V), coded,
// shaped with a root raised cosine and put on a carrier with an offset, a clock error, a phase ambiguity
// and white noise. Formats from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use super::*;

/// `frames` CADUs of the test signal, as a .cadu file holds them.
pub fn test_cadus(p: Profile, frames: usize) -> Vec<u8> {
    let mut f = Framer::new(p);
    let mut out = Vec::with_capacity(frames * p.link().cadu);
    for _ in 0..frames {
        f.next_cadu();
        out.extend_from_slice(&f.frame);
    }
    out
}

impl XbandGen {
    pub fn new(cfg: GenConfig) -> Self {
        let l = *cfg.profile.link();
        let rate = if cfg.rate.is_finite() && cfg.rate > l.symbol_rate {
            cfg.rate
        } else {
            l.sample_rate
        };
        let cfg = GenConfig { rate, ..cfg };
        let syms = if l.md == Mod::Bpsk { 1 } else { 2 };
        let pulse = PulseTable::new(l.alpha, SPAN);
        let mut poly = vec![0f32; PHASES * TAPS];
        for ph in 0..PHASES {
            for j in 0..TAPS {
                let d = ph as f64 / PHASES as f64 + (SPAN - 1) as f64 - j as f64;
                poly[ph * TAPS + j] = pulse.h(d);
            }
        }
        let mut grng = Rng::new(cfg.seed ^ 0x5EED);
        let gauss: Vec<f32> = (0..1 << 16).map(|_| grng.gauss()).collect();
        let scale = 1.0
            / (if syms == 2 {
                2.0 * pulse.energy
            } else {
                pulse.energy
            })
            .sqrt();
        let sigma = if cfg.snr_db < 99.0 {
            let n0 = 1.0 / (10f64.powf(cfg.snr_db / 10.0) * l.symbol_rate);
            (n0 * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        XbandGen {
            id: ModeId(l.id),
            l,
            framer: Framer::new(cfg.profile),
            bits: VecDeque::new(),
            poly,
            gauss,
            syms,
            i_ring: [0.0; 64],
            q_ring: [0.0; 64],
            sym_n: 0,
            s_time: 0.0,
            tstep: l.symbol_rate * (1.0 + cfg.clock_ppm * 1e-6) / rate,
            rot: (
                (cfg.phase_deg * PI / 180.0).cos(),
                (cfg.phase_deg * PI / 180.0).sin(),
            ),
            rot_n: 0,
            scale,
            sigma,
            rng: Rng::new(cfg.seed),

            cfg,
        }
    }

    pub(super) fn next_sym(&mut self) {
        let k = (self.sym_n & 63) as usize;
        if self.syms == 2 {
            while self.bits.len() < 2 {
                self.framer.push_bits(&mut self.bits);
            }
            let a = self.bits.pop_front().unwrap_or(0);
            let b = self.bits.pop_front().unwrap_or(0);
            let x = if a != 0 { 1.0 } else { -1.0 };
            let y = if b != 0 { 1.0 } else { -1.0 };
            self.i_ring[k] = x;
            self.q_ring[k] = y;
        } else {
            while self.bits.is_empty() {
                self.framer.push_bits(&mut self.bits);
            }
            let a = self.bits.pop_front().unwrap_or(0);
            self.i_ring[k] = if a != 0 { 1.0 } else { -1.0 };
            self.q_ring[k] = 0.0;
        }
        self.sym_n += 1;
    }

    /// One rail at symbol time `t`: the polyphase pulse of the nearest of `PHASES` fractions.
    #[inline]
    pub(super) fn rail(&self, ring: &[f32; 64], t: f64) -> f32 {
        let k0 = t.floor() as i64;
        let ph = (((t - k0 as f64) * PHASES as f64) as usize).min(PHASES - 1);
        let taps = &self.poly[ph * TAPS..(ph + 1) * TAPS];
        let first = k0 - SPAN + 1;
        let mut acc = 0f32;
        if first >= 0 {
            for (j, &h) in taps.iter().enumerate() {
                acc += ring[((first + j as i64) & 63) as usize] * h;
            }
        } else {
            for (j, &h) in taps.iter().enumerate() {
                let k = first + j as i64;
                if k >= 0 {
                    acc += ring[(k & 63) as usize] * h;
                }
            }
        }
        acc
    }

    #[inline]
    pub(super) fn noise(&mut self) -> Complex32 {
        let r = self.rng.next_u64();
        let g = &self.gauss;
        Complex32::new(
            g[(r & 0xFFFF) as usize] * self.sigma,
            g[(r >> 32 & 0xFFFF) as usize] * self.sigma,
        )
    }

    pub fn generate_into(&mut self, out: &mut [Complex32]) {
        let oq = if self.l.md == Mod::Oqpsk { 0.5 } else { 0.0 };
        let w = 2.0 * PI * self.cfg.cfo_hz / self.cfg.rate;
        let (ws, wc) = w.sin_cos();
        for o in out.iter_mut() {
            while self.sym_n - SPAN - 2 < self.s_time as i64 {
                self.next_sym();
            }
            let a = self.rail(&self.i_ring, self.s_time);
            let b = if self.syms == 2 {
                self.rail(&self.q_ring, self.s_time - oq)
            } else {
                0.0
            };
            // the phase ambiguity on the shaped signal (a rotation moves an OQPSK rail by half a symbol)
            let (a, mut b) = match self.cfg.ambiguity & 3 {
                0 => (a, b),
                1 => (-b, a),
                2 => (-a, -b),
                _ => (b, -a),
            };
            if self.cfg.ambiguity & 4 != 0 {
                b = -b;
            }
            let (c, s) = self.rot;
            let (a, b) = (a as f64 * self.scale, b as f64 * self.scale);
            let mut v = Complex32::new((a * c - b * s) as f32, (a * s + b * c) as f32);
            self.rot = (c * wc - s * ws, c * ws + s * wc);
            self.rot_n = self.rot_n.wrapping_add(1);
            if self.rot_n & 1023 == 0 {
                let n = (self.rot.0 * self.rot.0 + self.rot.1 * self.rot.1)
                    .sqrt()
                    .max(1e-9);
                self.rot = (self.rot.0 / n, self.rot.1 / n);
            }
            if self.sigma > 0.0 {
                v += self.noise();
            }
            *o = v;
            self.s_time += self.tstep;
            // keep the time small (the rings index by symbol)
            if self.s_time > 1e9 {
                let sh = 1_000_000_000i64 & !63;
                self.s_time -= sh as f64;
                self.sym_n -= sh;
            }
        }
    }
}

impl Generator for XbandGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.generate_into(out);
    }
}
